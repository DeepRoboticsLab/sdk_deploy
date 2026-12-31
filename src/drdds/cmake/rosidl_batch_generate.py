#!/usr/bin/env python3
"""
Parallel in-process ROSIDL batch codegen orchestrator for drdds (v5).

Invokes the exact official ROS 2 rosidl_* Python generator scripts/modules
installed in the active ROS 2 environment (Foxy / Humble / Jazzy):
  1. Pre-imports all rosidl_* modules BEFORE fork() so workers inherit via CoW.
  2. Parses the package IDLs (+ any transitive #include deps) in parallel once,
     then shares read-only IdlFile ASTs directly across workers via CoW.
  3. Uses lightweight raw os.fork() workers (zero multiprocessing.Pool manager /
     pickle / queue overhead) with static LPT load balancing across CPUs.
"""

import argparse
import json
import pickle
import os
import re
import runpy
import sys
import tempfile
import traceback


_AST_CACHE = {}


def _detect_workers(max_tasks):
    try:
        cpus = len(os.sched_getaffinity(0))
    except AttributeError:
        cpus = os.cpu_count() or 1
    return max(1, min(cpus, max_tasks))


def _locator_key(locator):
    base = os.path.realpath(str(locator.basepath))
    rel = os.path.normpath(str(locator.relative_path))
    return (base, rel)


def _parse_single_idl(args):
    basepath, relpath = args
    from rosidl_parser.definition import IdlLocator
    from rosidl_parser.parser import parse_idl_file
    loc = IdlLocator(basepath, relpath)
    key = _locator_key(loc)
    return key, parse_idl_file(loc)


def _prewarm_imports():
    mods = [
        "em",
        "lark",
        "rosidl_parser.parser",
        "rosidl_parser.definition",
        "rosidl_pycommon",
        "rosidl_generator_type_description",
        "rosidl_generator_c",
        "rosidl_generator_cpp",
        "rosidl_generator_py.generate_py_impl",
        "rosidl_typesupport_c",
        "rosidl_typesupport_cpp",
        "rosidl_typesupport_fastrtps_c",
        "rosidl_typesupport_fastrtps_cpp",
        "rosidl_typesupport_introspection_c",
        "rosidl_typesupport_introspection_cpp",
    ]
    try:
        __import__("rosidl_pycommon")
    except Exception:
        mods.append("rosidl_cmake")
    for mod_name in mods:
        try:
            __import__(mod_name)
        except Exception:
            pass
    try:
        import rosidl_parser.parser as _rp
        if hasattr(_rp, "get_idl_parser"):
            _rp.get_idl_parser()
    except Exception:
        pass


def _install_ast_cache(ast_cache):
    global _AST_CACHE
    _AST_CACHE = ast_cache
    import rosidl_parser.parser as rp_parser

    orig_parse = rp_parser.parse_idl_file

    def cached_parse_idl_file(locator, png_file=None):
        if png_file is None:
            key = _locator_key(locator)
            ast = _AST_CACHE.get(key)
            if ast is not None:
                return ast
            ast = orig_parse(locator, png_file=None)
            _AST_CACHE[key] = ast
            return ast
        return orig_parse(locator, png_file=png_file)

    rp_parser.parse_idl_file = cached_parse_idl_file

    mod_candidates = [
        "rosidl_pycommon",
        "rosidl_generator_type_description",
        "rosidl_generator_c",
        "rosidl_generator_cpp",
        "rosidl_generator_py.generate_py_impl",
        "rosidl_typesupport_c",
        "rosidl_typesupport_cpp",
        "rosidl_typesupport_fastrtps_c",
        "rosidl_typesupport_fastrtps_cpp",
        "rosidl_typesupport_introspection_c",
        "rosidl_typesupport_introspection_cpp",
    ]
    if "rosidl_pycommon" not in sys.modules:
        mod_candidates.append("rosidl_cmake")
    for mod_name in mod_candidates:
        mod = sys.modules.get(mod_name)
        if mod is not None and hasattr(mod, "parse_idl_file"):
            setattr(mod, "parse_idl_file", cached_parse_idl_file)


def _find_arg_file_idx(task_args):
    for i, a in enumerate(task_args):
        if a == "--generator-arguments-file" and i + 1 < len(task_args):
            return i + 1
    return -1


def _collect_needed_idl_tuples(tasks):
    seen = set()
    tuples = []
    dep_map = {}
    for task in tasks:
        args = task.get("args", [])
        idx = _find_arg_file_idx(args)
        if idx < 0 or not os.path.isfile(args[idx]):
            continue
        try:
            with open(args[idx], "r", encoding="utf-8") as f:
                data = json.load(f)
        except Exception:
            continue
        for item in data.get("ros_interface_dependencies", []):
            pos = item.find(":")
            if pos > 0:
                full = item[pos + 1:]
                if os.path.isfile(full):
                    bp = os.path.dirname(os.path.dirname(full))
                    rp = os.path.relpath(full, bp)
                    dep_map[rp.replace("\\", "/")] = (bp, rp)
        for item in data.get("idl_tuples", []):
            pos = item.rfind(":")
            if pos <= 0:
                continue
            bp, rp = item[:pos], item[pos + 1:]
            key = (os.path.realpath(bp), os.path.normpath(rp))
            if key not in seen:
                seen.add(key)
                tuples.append((bp, rp))

    queue = list(tuples)
    inc_re = re.compile(r'#include\s+"([^"]+\.idl)"')
    while queue:
        bp, rp = queue.pop()
        full = os.path.join(bp, rp)
        if not os.path.isfile(full):
            continue
        try:
            txt = open(full, "r", encoding="utf-8").read()
        except Exception:
            continue
        for m in inc_re.finditer(txt):
            inc = m.group(1)
            pair = dep_map.get(inc)
            if pair is not None:
                dbp, drp = pair
                key = (os.path.realpath(dbp), os.path.normpath(drp))
                if key not in seen:
                    seen.add(key)
                    tuples.append((dbp, drp))
                    queue.append((dbp, drp))
    return tuples


def _run_generator_task(task):
    kind = task.get("kind", "script")
    if kind == "py_shard":
        try:
            from rosidl_pycommon import generate_files
        except ImportError:
            from rosidl_cmake import generate_files
        mapping = {
            "_idl.py.em": "_%s.py",
            "_idl_support.c.em": "_%s_s.c",
        }
        res = generate_files(task["shard_file"], mapping)
        out_meta = task.get("out_meta")
        if out_meta:
            with open(out_meta, "w", encoding="utf-8") as f:
                json.dump(res, f)
        return res

    script = task["script"]
    args = task["args"]
    cwd = task.get("cwd")
    if cwd:
        os.chdir(cwd)
    old_argv = sys.argv
    sys.argv = [script] + list(args)
    try:
        if kind == "py_finalize":
            import rosidl_generator_py.generate_py_impl as gpi
            pre_generated = list(task["pre_generated"])
            orig_gf = gpi.generate_files
            gpi.generate_files = lambda *a, **kw: pre_generated
            try:
                runpy.run_path(script, run_name="__main__")
            finally:
                gpi.generate_files = orig_gf
        else:
            runpy.run_path(script, run_name="__main__")
    except SystemExit as exc:
        code = exc.code
        if code not in (None, 0):
            raise RuntimeError(f"Generator {script} exited with code {code}")
    finally:
        sys.argv = old_argv
    return script


def _maybe_shard_py_task(py_task, n_shards, tmp_dir):
    args = py_task.get("args", [])
    idx = _find_arg_file_idx(args)
    if idx < 0 or not os.path.isfile(args[idx]) or n_shards <= 1:
        return None, None
    try:
        import rosidl_generator_py.generate_py_impl as gpi
        if not hasattr(gpi, "generate_files"):
            return None, None
        with open(args[idx], "r", encoding="utf-8") as f:
            data = json.load(f)
        idl_tuples = data.get("idl_tuples", [])
        if len(idl_tuples) < n_shards * 2:
            return None, None
        shards = []
        for sidx in range(n_shards):
            sub_tuples = idl_tuples[sidx::n_shards]
            if not sub_tuples:
                continue
            sub_data = dict(data)
            sub_data["idl_tuples"] = sub_tuples
            sf = os.path.join(tmp_dir, f"py_shard_{sidx}.json")
            mf = os.path.join(tmp_dir, f"py_meta_{sidx}.json")
            with open(sf, "w", encoding="utf-8") as out:
                json.dump(sub_data, out)
            shards.append({"kind": "py_shard", "shard_file": sf, "out_meta": mf, "weight": 30})
        return shards, py_task
    except Exception:
        return None, None


def _maybe_shard_script_task(task, tag, weight, n_shards, tmp_dir):
    args = list(task.get("args", []))
    idx = _find_arg_file_idx(args)
    if idx < 0 or not os.path.isfile(args[idx]) or n_shards <= 1:
        return None
    try:
        with open(args[idx], "r", encoding="utf-8") as f:
            data = json.load(f)
        idl_tuples = data.get("idl_tuples", [])
        if len(idl_tuples) < n_shards * 2:
            return None
        shards = []
        for sidx in range(n_shards):
            sub_tuples = idl_tuples[sidx::n_shards]
            if not sub_tuples:
                continue
            sub_data = dict(data)
            sub_data["idl_tuples"] = sub_tuples
            sf = os.path.join(tmp_dir, f"{tag}_shard_{sidx}.json")
            with open(sf, "w", encoding="utf-8") as out:
                json.dump(sub_data, out)
            new_args = list(args)
            new_args[idx] = sf
            shards.append({
                "kind": "script",
                "script": task["script"],
                "args": new_args,
                "cwd": task.get("cwd"),
                "weight": max(10, weight // n_shards),
            })
        return shards
    except Exception:
        return None


def _run_fork_batches(tasks, n_workers):
    """Distribute tasks by LPT into n_workers buckets and run via raw os.fork()."""
    if n_workers <= 1 or len(tasks) <= 1:
        for t in tasks:
            _run_generator_task(t)
        return

    tasks_sorted = sorted(tasks, key=lambda t: -t.get("weight", 20))
    buckets = [[] for _ in range(n_workers)]
    loads = [0] * n_workers
    for t in tasks_sorted:
        i = min(range(n_workers), key=lambda idx: loads[idx])
        buckets[i].append(t)
        loads[i] += t.get("weight", 20)

    buckets = [b for b in buckets if b]
    pids = []
    # Run buckets[1:] in forked children, buckets[0] in parent!
    for b in buckets[1:]:
        pid = os.fork()
        if pid == 0:
            rc = 0
            try:
                for t in b:
                    _run_generator_task(t)
            except Exception:
                traceback.print_exc()
                rc = 1
            os._exit(rc)
        else:
            pids.append(pid)

    err = None
    try:
        for t in buckets[0]:
            _run_generator_task(t)
    except Exception as e:
        err = e

    failed = False
    for pid in pids:
        _, status = os.waitpid(pid, 0)
        if not os.WIFEXITED(status) or os.WEXITSTATUS(status) != 0:
            failed = True

    if err is not None:
        raise err
    if failed:
        raise RuntimeError("One or more forked ROSIDL generator workers failed")


def main():
    parser = argparse.ArgumentParser(description="Parallel ROSIDL batch generator")
    parser.add_argument("--manifest", required=True)
    parser.add_argument("--stamp", required=True)
    args = parser.parse_args()

    with open(args.manifest, "r", encoding="utf-8") as f:
        manifest = json.load(f)

    tasks = manifest.get("tasks", [])
    if not tasks:
        os.makedirs(os.path.dirname(args.stamp), exist_ok=True)
        with open(args.stamp, "w", encoding="utf-8") as f:
            f.write("empty\n")
        return 0

    _prewarm_imports()

    idl_tuples = _collect_needed_idl_tuples(tasks)
    ast_cache = {}
    avail_cpus = _detect_workers(16)
    if idl_tuples:
        n_parse = min(4, avail_cpus, len(idl_tuples))
        if n_parse > 1 and len(idl_tuples) >= 4:
            chunks = [idl_tuples[i::n_parse] for i in range(n_parse)]
            pipes = []
            pids = []
            for chunk in chunks[1:]:
                rfd, wfd = os.pipe()
                pid = os.fork()
                if pid == 0:
                    os.close(rfd)
                    rc = 0
                    try:
                        res = [_parse_single_idl(p) for p in chunk]
                        data = pickle.dumps(res, protocol=pickle.HIGHEST_PROTOCOL)
                        with os.fdopen(wfd, "wb") as wf:
                            wf.write(data)
                    except Exception:
                        traceback.print_exc()
                        rc = 1
                    os._exit(rc)
                else:
                    os.close(wfd)
                    pipes.append(rfd)
                    pids.append(pid)
            for pair in chunks[0]:
                key, ast = _parse_single_idl(pair)
                ast_cache[key] = ast
            for rfd, pid in zip(pipes, pids):
                with os.fdopen(rfd, "rb") as rf:
                    raw = rf.read()
                _, status = os.waitpid(pid, 0)
                if not os.WIFEXITED(status) or os.WEXITSTATUS(status) != 0:
                    raise RuntimeError("IDL parser worker failed")
                for key, ast in pickle.loads(raw):
                    ast_cache[key] = ast
        else:
            for pair in idl_tuples:
                key, ast = _parse_single_idl(pair)
                ast_cache[key] = ast

    _install_ast_cache(ast_cache)

    phase1 = []
    phase2 = []
    for t in tasks:
        s = os.path.basename(t["script"])
        if "type_description" in s:
            phase1.append(t)
        else:
            phase2.append(t)

    for t in phase1:
        _run_generator_task(t)

    tmp_dir = tempfile.mkdtemp(prefix="drdds_shards_")
    py_finalize_task = None
    py_meta_files = []
    expanded_phase2 = []
    py_shards_count = min(4, max(1, avail_cpus // 2)) if avail_cpus >= 4 else 1
    cc_shards_count = 2 if avail_cpus >= 4 else 1

    shardable_scripts = {
        "rosidl_generator_c": ("gen_c", 92),
        "rosidl_generator_cpp": ("gen_cpp", 62),
        "rosidl_typesupport_fastrtps_c": ("ft_c", 72),
        "rosidl_typesupport_fastrtps_cpp": ("ft_cpp", 64),
    }

    for t in phase2:
        base = os.path.basename(t["script"])
        if "generator_py" in base and py_shards_count > 1:
            shards, orig_py = _maybe_shard_py_task(t, py_shards_count, tmp_dir)
            if shards:
                expanded_phase2.extend(shards)
                py_meta_files.extend(s["out_meta"] for s in shards)
                py_finalize_task = orig_py
                continue
        if cc_shards_count > 1 and base in shardable_scripts:
            tag, w = shardable_scripts[base]
            shards = _maybe_shard_script_task(t, tag, w, cc_shards_count, tmp_dir)
            if shards:
                expanded_phase2.extend(shards)
                continue
        w = 34 if "introspection" in base else (15 if "typesupport" in base else 20)
        t_copy = dict(t)
        t_copy["weight"] = w
        expanded_phase2.append(t_copy)

    n_workers = min(6, _detect_workers(len(expanded_phase2)))
    _run_fork_batches(expanded_phase2, n_workers)

    if py_finalize_task is not None:
        py_generated_files = []
        for mf in py_meta_files:
            if os.path.isfile(mf):
                with open(mf, "r", encoding="utf-8") as f:
                    py_generated_files.extend(json.load(f))
        fin = dict(py_finalize_task)
        fin["kind"] = "py_finalize"
        fin["pre_generated"] = py_generated_files
        _run_generator_task(fin)

    try:
        for fn in os.listdir(tmp_dir):
            os.unlink(os.path.join(tmp_dir, fn))
        os.rmdir(tmp_dir)
    except Exception:
        pass

    os.makedirs(os.path.dirname(args.stamp), exist_ok=True)
    with open(args.stamp, "w", encoding="utf-8") as f:
        f.write("ok\n")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception:
        traceback.print_exc()
        sys.exit(1)
