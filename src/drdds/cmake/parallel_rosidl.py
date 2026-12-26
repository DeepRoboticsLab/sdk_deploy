#!/usr/bin/env python3
"""
Parallel ROSIDL codegen launcher for drdds (CMake RULE_LAUNCH_CUSTOM).

Accelerates upstream ROS 2 ROSIDL generators without omitting any interface or
generator target, delegating 100% of template & output-path resolution to the
installed upstream ROS 2 generator modules (Foxy / Humble / Iron / Jazzy):
  1. Parses all .idl files ONCE in parallel across available CPU cores via
     os.fork() + pickle (persisted only inside build_dir for the current build,
     wiped cleanly by `rm -rf build`).
  2. Intercepts expand_template() during upstream generate_*() collection to
     gather the exact distro-native EmPy template tasks.
  3. Executes all collected expand_template() tasks in parallel across
     available CPU cores via copy-on-write os.fork() workers.
  4. Transparently falls back to the exact original command for non-ROSIDL
     commands or any unrecognized/failing generator.
"""

import fcntl
import importlib
import json
import os
import pickle
import subprocess
import sys
import time


SUPPORTED_GENERATORS = {
    "rosidl_generator_c": (("rosidl_generator_c",), ("generate_c",), False),
    "rosidl_generator_cpp": (("rosidl_generator_cpp",), ("generate_cpp",), False),
    "rosidl_typesupport_fastrtps_c": (
        ("rosidl_typesupport_fastrtps_c",),
        ("generate_typesupport_fastrtps_c", "generate_c", "generate_fastrtps_c"),
        False,
    ),
    "rosidl_typesupport_fastrtps_cpp": (
        ("rosidl_typesupport_fastrtps_cpp",),
        ("generate_typesupport_fastrtps_cpp", "generate_cpp", "generate_fastrtps_cpp"),
        False,
    ),
    "rosidl_typesupport_introspection_c": (
        ("rosidl_typesupport_introspection_c",),
        ("generate_c", "generate_typesupport_introspection_c"),
        False,
    ),
    "rosidl_typesupport_introspection_cpp": (
        ("rosidl_typesupport_introspection_cpp",),
        ("generate_cpp", "generate_typesupport_introspection_cpp"),
        False,
    ),
    "rosidl_typesupport_c": (("rosidl_typesupport_c",), ("generate_c",), True),
    "rosidl_typesupport_cpp": (("rosidl_typesupport_cpp",), ("generate_cpp",), True),
    "rosidl_generator_py": (("rosidl_generator_py.generate_py_impl", "rosidl_generator_py"), ("generate_py",), True),
    "rosidl_generator_rs": (("rosidl_generator_rs",), ("generate_rs",), True),
}


def _exec_original(cmd):
    os.execvp(cmd[0], cmd)


def _available_cpus():
    try:
        return max(1, len(os.sched_getaffinity(0)))
    except AttributeError:
        return max(1, os.cpu_count() or 1)


def _is_rosidl_generator_cmd(cmd):
    if "--generator-arguments-file" not in cmd:
        return False
    joined = " ".join(cmd[:3])
    return ("rosidl_generator_" in joined) or ("rosidl_typesupport_" in joined)


def _get_arg_value(cmd, flag):
    try:
        idx = cmd.index(flag)
        return cmd[idx + 1]
    except (ValueError, IndexError):
        return None


def _compute_fingerprint(args_path, args_data):
    mtimes = [os.path.getmtime(args_path)]
    for idl_tuple in args_data.get("idl_tuples", []):
        base, rel = idl_tuple.rsplit(":", 1)
        p = os.path.join(base, rel)
        if os.path.exists(p):
            mtimes.append(os.path.getmtime(p))
    return [len(mtimes), max(mtimes) if mtimes else 0.0]


def _load_ts_impls(build_dir):
    cfg_ts_c = []
    cfg_ts_cpp = []
    ts_cfg_path = os.path.join(build_dir, ".drdds_ts_impls.txt")
    if os.path.isfile(ts_cfg_path):
        with open(ts_cfg_path, "r") as tf:
            for ln in tf:
                ln = ln.strip()
                if ln.startswith("c="):
                    cfg_ts_c = [s for s in ln[2:].split(",") if s]
                elif ln.startswith("cpp="):
                    cfg_ts_cpp = [s for s in ln[4:].split(",") if s]
    return cfg_ts_c, cfg_ts_cpp


def _resolve_ts_impls(gen_name, current_gen_name, current_ts_impls, cfg_ts_c, cfg_ts_cpp):
    if gen_name == current_gen_name and current_ts_impls:
        return list(current_ts_impls)
    if gen_name == "rosidl_typesupport_c":
        return list(cfg_ts_c) if cfg_ts_c else [
            "rosidl_typesupport_fastrtps_c",
            "rosidl_typesupport_introspection_c",
        ]
    if gen_name == "rosidl_typesupport_cpp":
        return list(cfg_ts_cpp) if cfg_ts_cpp else [
            "rosidl_typesupport_fastrtps_cpp",
            "rosidl_typesupport_introspection_cpp",
        ]
    if gen_name == "rosidl_generator_py":
        if cfg_ts_c:
            out = list(cfg_ts_c)
            if "rosidl_typesupport_c" not in out:
                out.append("rosidl_typesupport_c")
            return out
        return [
            "rosidl_typesupport_fastrtps_c",
            "rosidl_typesupport_introspection_c",
            "rosidl_typesupport_c",
        ]
    if gen_name == "rosidl_generator_rs":
        if gen_name == current_gen_name and current_ts_impls:
            return list(current_ts_impls)
        if cfg_ts_c:
            return list(cfg_ts_c)
        return [
            "rosidl_typesupport_fastrtps_c",
            "rosidl_typesupport_introspection_c",
        ]
    return []


def _patch_rosidl_modules(orig_parse, cached_parse, expand_originals, make_recorder):
    patched = []
    for mod_name, mod in list(sys.modules.items()):
        if mod is None or not mod_name.startswith("rosidl_"):
            continue
        if getattr(mod, "parse_idl_file", None) is orig_parse:
            setattr(mod, "parse_idl_file", cached_parse)
            patched.append((mod, "parse_idl_file", orig_parse))
        cur_expand = getattr(mod, "expand_template", None)
        if cur_expand in expand_originals:
            setattr(mod, "expand_template", make_recorder(cur_expand))
            patched.append((mod, "expand_template", cur_expand))
    return patched


def _restore_rosidl_modules(patched):
    for mod, attr, orig_val in patched:
        setattr(mod, attr, orig_val)


def _parallel_parse_idls(idl_keys, orig_parse, build_dir):
    """Parse unique (base, rel) IDL files in parallel across available CPU cores."""
    from rosidl_parser.definition import IdlLocator

    cache_path = os.path.join(build_dir, ".parallel_rosidl.idl_cache.pkl")
    idl_cache = {}
    if os.path.isfile(cache_path):
        try:
            with open(cache_path, "rb") as cf:
                saved = pickle.load(cf)
            if isinstance(saved, dict):
                idl_cache = saved
        except Exception:
            idl_cache = {}

    missing = []
    for base, rel in idl_keys:
        p = os.path.join(base, rel)
        mtime = os.path.getmtime(p) if os.path.exists(p) else 0.0
        entry = idl_cache.get((base, rel))
        if entry is None or entry[0] != mtime:
            missing.append((base, rel, mtime))

    if not missing:
        return {k: v[1] for k, v in idl_cache.items()}

    n_workers = min(_available_cpus(), len(missing))
    if n_workers <= 1 or len(missing) <= 2:
        for base, rel, mtime in missing:
            idl_cache[(base, rel)] = (mtime, orig_parse(IdlLocator(base, rel)))
    else:
        # Warm lark parser grammar once in parent before fork() so all children share it COW!
        first_base, first_rel, first_mtime = missing[0]
        idl_cache[(first_base, first_rel)] = (first_mtime, orig_parse(IdlLocator(first_base, first_rel)))
        rest = missing[1:]
        n_workers = min(n_workers, len(rest))
        shards = [rest[i::n_workers] for i in range(n_workers)]
        workers = []
        for shard in shards:
            if not shard:
                continue
            r_fd, w_fd = os.pipe()
            pid = os.fork()
            if pid == 0:
                os.close(r_fd)
                try:
                    out = {}
                    for base, rel, mtime in shard:
                        out[(base, rel)] = (mtime, orig_parse(IdlLocator(base, rel)))
                    payload = pickle.dumps(out, protocol=pickle.HIGHEST_PROTOCOL)
                    with os.fdopen(w_fd, "wb") as wf:
                        wf.write(payload)
                    os._exit(0)
                except Exception as exc:
                    sys.stderr.write(f"[parallel_rosidl] parse worker error: {exc}\n")
                    os._exit(1)
            else:
                os.close(w_fd)
                workers.append((pid, r_fd))

        for pid, r_fd in workers:
            with os.fdopen(r_fd, "rb") as rf:
                data = rf.read()
            _, status = os.waitpid(pid, 0)
            if os.WIFEXITED(status) and os.WEXITSTATUS(status) == 0 and data:
                idl_cache.update(pickle.loads(data))
            else:
                # Safe fallback: parse any still-missing IDLs in parent
                for base, rel, mtime in rest:
                    if (base, rel) not in idl_cache or idl_cache[(base, rel)][0] != mtime:
                        idl_cache[(base, rel)] = (mtime, orig_parse(IdlLocator(base, rel)))

    try:
        tmp_c = cache_path + ".tmp"
        with open(tmp_c, "wb") as cf:
            pickle.dump(idl_cache, cf, protocol=pickle.HIGHEST_PROTOCOL)
        os.replace(tmp_c, cache_path)
    except Exception:
        pass

    return {k: v[1] for k, v in idl_cache.items()}


def _run_parallel_batch(build_dir, current_gen_name, current_ts_impls, existing_manifest):
    t_start = time.monotonic()
    import rosidl_parser.parser

    orig_parse = rosidl_parser.parser.parse_idl_file
    expand_originals = []
    for mod_name in ("rosidl_cmake", "rosidl_pycommon"):
        try:
            m = importlib.import_module(mod_name)
            fn = getattr(m, "expand_template", None)
            if fn is not None and fn not in expand_originals:
                expand_originals.append(fn)
        except Exception:
            pass
    if not expand_originals:
        return {}

    cfg_ts_c, cfg_ts_cpp = _load_ts_impls(build_dir)

    discovered = []
    unique_idl_keys = []
    seen_idl = set()
    for fname in sorted(os.listdir(build_dir)):
        if not fname.endswith("__arguments.json"):
            continue
        gen_name = fname[: -len("__arguments.json")]
        if gen_name not in SUPPORTED_GENERATORS:
            continue
        args_path = os.path.abspath(os.path.join(build_dir, fname))
        try:
            with open(args_path, "r") as af:
                args_data = json.load(af)
            fp = _compute_fingerprint(args_path, args_data)
            if existing_manifest.get(args_path) == fp and os.path.isdir(args_data.get("output_dir", "")):
                continue
        except Exception:
            args_data = {}

        # Check ts_impls availability (e.g. rosidl_generator_rs waits for its exact CMake args)
        _, _, needs_ts = SUPPORTED_GENERATORS[gen_name]
        ts_impls = (
            _resolve_ts_impls(gen_name, current_gen_name, current_ts_impls, cfg_ts_c, cfg_ts_cpp)
            if needs_ts
            else []
        )
        if needs_ts and ts_impls is None:
            continue

        discovered.append((gen_name, args_path, ts_impls if needs_ts else None))
        for idl_tuple in args_data.get("idl_tuples", []):
            base, rel = idl_tuple.rsplit(":", 1)
            k = (base, rel)
            if k not in seen_idl:
                seen_idl.add(k)
                unique_idl_keys.append(k)

    if not discovered:
        return {}

    # 1. Parallel-parse all unique IDLs once (shared across all generators & build_dir cache)
    t_p0 = time.monotonic()
    idl_cache = _parallel_parse_idls(unique_idl_keys, orig_parse, build_dir)
    t_p1 = time.monotonic()

    expand_tasks = []

    def cached_parse_idl_file(locator, *args, **kwargs):
        key = (str(locator.basepath), str(locator.relative_path))
        if key not in idl_cache:
            idl_cache[key] = orig_parse(locator, *args, **kwargs)
        return idl_cache[key]

    def make_recorder(orig_fn):
        def _record_expand_template(*args, **kwargs):
            args_list = list(args)
            kwargs_copy = dict(kwargs)
            out_file = ""
            if len(args_list) >= 2 and isinstance(args_list[1], dict):
                args_list[1] = dict(args_list[1])
            elif "data" in kwargs_copy and isinstance(kwargs_copy["data"], dict):
                kwargs_copy["data"] = dict(kwargs_copy["data"])
            if len(args_list) >= 3:
                out_file = str(args_list[2])
            elif "output_file" in kwargs_copy:
                out_file = str(kwargs_copy["output_file"])
            if out_file and os.path.dirname(out_file):
                os.makedirs(os.path.dirname(out_file), exist_ok=True)
            expand_tasks.append((orig_fn, tuple(args_list), kwargs_copy, out_file))
        return _record_expand_template

    # 2. Import upstream generators and collect exact template tasks
    loaded_gens = []
    for gen_name, args_path, ts_impls in discovered:
        mod_candidates, fn_candidates, _ = SUPPORTED_GENERATORS[gen_name]
        fn = None
        for mod_name in mod_candidates:
            try:
                mod = importlib.import_module(mod_name)
                for fn_name in fn_candidates:
                    cand = getattr(mod, fn_name, None)
                    if cand is not None:
                        fn = cand
                        break
                if fn is not None:
                    break
            except Exception:
                continue
        if fn is not None:
            loaded_gens.append((gen_name, args_path, fn, ts_impls))

    if not loaded_gens:
        return {}

    patched = _patch_rosidl_modules(orig_parse, cached_parse_idl_file, expand_originals, make_recorder)
    succeeded_gens = []
    try:
        for gen_name, args_path, fn, ts_impls in loaded_gens:
            before_count = len(expand_tasks)
            try:
                if ts_impls is None:
                    fn(args_path)
                elif gen_name == "rosidl_generator_rs":
                    # rosidl_generator_rs expects a semicolon-delimited string on Humble
                    try:
                        fn(args_path, ";".join(ts_impls))
                    except TypeError:
                        fn(args_path, ts_impls)
                else:
                    fn(args_path, ts_impls)
                succeeded_gens.append((gen_name, args_path))
            except Exception as exc:
                del expand_tasks[before_count:]
                sys.stderr.write(f"[parallel_rosidl] skipping {gen_name} ({exc})\n")
    finally:
        _restore_rosidl_modules(patched)

    t_c1 = time.monotonic()

    if not expand_tasks:
        return {}

    # 3. Expand all templates in parallel via copy-on-write os.fork() workers
    n_workers = min(_available_cpus(), max(1, len(expand_tasks)))

    def _install_empy_token_cache():
        """Memoize EmPy 3.x Scanner token lists per template string inside each worker."""
        try:
            import em
            if not (hasattr(em, "Interpreter") and hasattr(em.Interpreter, "parse")):
                return
            orig_parse = em.Interpreter.parse
            token_cache = {}

            def _cached_parse(self, scanner, locals=None):
                buf = getattr(scanner, "buffer", None)
                ptr = getattr(scanner, "pointer", -1)
                prefix = getattr(scanner, "prefix", "@")
                if isinstance(buf, str) and ptr == 0:
                    key = (prefix, buf)
                    tokens = token_cache.get(key)
                    if tokens is None:
                        tokens = []
                        while True:
                            tok = scanner.one()
                            if tok is None:
                                break
                            tokens.append(tok)
                        token_cache[key] = tokens
                    self.invoke("atParse", scanner=scanner, locals=locals)
                    for tok in tokens:
                        self.invoke("atToken", token=tok)
                        tok.run(self, locals)
                    return
                return orig_parse(self, scanner, locals)

            em.Interpreter.parse = _cached_parse
        except Exception:
            pass

    def _run_slice(slice_tasks):
        _install_empy_token_cache()
        for orig_fn, args_tuple, kwargs_dict, _ in slice_tasks:
            orig_fn(*args_tuple, **kwargs_dict)

    if n_workers <= 1:
        _run_slice(expand_tasks)
    else:
        # Group tasks by template file and bin-pack whole template groups across workers
        # so each .em template is scanned by EmPy Scanner ONCE instead of N_workers times.
        groups = {}
        for task in expand_tasks:
            tpl_name = str(task[1][0]) if task[1] else str(task[2].get("template_name", ""))
            tpl_base = str(task[2].get("template_basepath", ""))
            groups.setdefault((tpl_base, tpl_name), []).append(task)
        sorted_groups = sorted(groups.values(), key=len, reverse=True)
        shards = [[] for _ in range(n_workers)]
        for grp in sorted_groups:
            min_idx = min(range(n_workers), key=lambda idx: len(shards[idx]))
            shards[min_idx].extend(grp)
        pids = []
        for shard in shards:
            if not shard:
                continue
            pid = os.fork()
            if pid == 0:
                try:
                    _run_slice(shard)
                    os._exit(0)
                except Exception as exc:
                    sys.stderr.write(f"[parallel_rosidl] worker error: {exc}\n")
                    os._exit(1)
            else:
                pids.append(pid)

        failed = False
        for pid in pids:
            _, status = os.waitpid(pid, 0)
            if not (os.WIFEXITED(status) and os.WEXITSTATUS(status) == 0):
                failed = True
        if failed:
            raise RuntimeError("One or more parallel ROSIDL worker processes failed")

    t_e1 = time.monotonic()
    if os.environ.get("PARALLEL_ROSIDL_PROFILE"):
        sys.stderr.write(
            f"[parallel_rosidl] gen={current_gen_name} batch={len(succeeded_gens)} "
            f"tasks={len(expand_tasks)} workers={n_workers} "
            f"parse={t_p1-t_p0:.3f}s collect={t_c1-t_p1:.3f}s expand={t_e1-t_c1:.3f}s "
            f"total={t_e1-t_start:.3f}s\n"
        )

    completed = {}
    for _, args_path in succeeded_gens:
        with open(args_path, "r") as af:
            args_data = json.load(af)
        completed[args_path] = _compute_fingerprint(args_path, args_data)
    return completed


def main():
    cmd = sys.argv[1:]
    if not cmd:
        sys.exit(0)

    if not _is_rosidl_generator_cmd(cmd):
        _exec_original(cmd)

    args_path = _get_arg_value(cmd, "--generator-arguments-file")
    if not args_path or not os.path.isfile(args_path):
        _exec_original(cmd)

    args_path = os.path.abspath(args_path)
    build_dir = os.path.dirname(args_path)
    fname = os.path.basename(args_path)
    if not fname.endswith("__arguments.json"):
        _exec_original(cmd)
    gen_name = fname[: -len("__arguments.json")]

    if gen_name not in SUPPORTED_GENERATORS:
        _exec_original(cmd)

    ts_raw = _get_arg_value(cmd, "--typesupport-impls")
    ts_impls = [s for s in ts_raw.split(";") if s] if ts_raw else []

    lock_path = os.path.join(build_dir, ".parallel_rosidl.lock")
    manifest_path = os.path.join(build_dir, ".parallel_rosidl.manifest.json")

    try:
        with open(lock_path, "w") as lock_f:
            fcntl.flock(lock_f, fcntl.LOCK_EX)

            with open(args_path, "r") as af:
                args_data = json.load(af)
            cur_fp = _compute_fingerprint(args_path, args_data)

            manifest = {}
            if os.path.isfile(manifest_path):
                try:
                    with open(manifest_path, "r") as mf:
                        manifest = json.load(mf)
                except Exception:
                    manifest = {}

            if manifest.get(args_path) == cur_fp and os.path.isdir(args_data.get("output_dir", "")):
                try:
                    open(args_path + ".parallel_done", "wb").close()
                except Exception:
                    pass
                sys.exit(0)

            completed = _run_parallel_batch(build_dir, gen_name, ts_impls, manifest)
            if args_path in completed:
                manifest.update(completed)
                tmp_m = manifest_path + ".tmp"
                with open(tmp_m, "w") as mf:
                    json.dump(manifest, mf)
                os.replace(tmp_m, manifest_path)
                for done_args_path in completed:
                    try:
                        open(done_args_path + ".parallel_done", "wb").close()
                    except Exception:
                        pass
                sys.exit(0)
    except Exception as exc:
        sys.stderr.write(f"[parallel_rosidl] fallback to upstream command ({exc})\n")

    rc = subprocess.call(cmd)
    sys.exit(rc)


if __name__ == "__main__":
    main()
