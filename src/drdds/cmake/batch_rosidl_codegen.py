#!/usr/bin/env python3
"""
Single-interpreter forked batch driver for ROS 2 ROSIDL code generation.
Imports empy/lark/rosidl_parser/rosidl_* ONCE, parses each .idl file ONCE,
overlaps Jazzy type_description generation with non-dependent generators, and
shards heavy generators (py 3-way + meta, c 2-way, cpp 2-way) across copy-on-write
forked workers — producing byte-identical outputs to upstream.
Any unexpected import/API error degrades gracefully so Make falls back to the
unmodified upstream rosidl_* custom commands automatically.
"""
import argparse
import json
import os
import pickle
import select
import sys
import time
from pathlib import Path


def _patch_rosidl_symbol(orig_fn, new_fn, attr_name):
    for mod_name, mod in list(sys.modules.items()):
        if mod is not None and mod_name.startswith("rosidl"):
            if getattr(mod, attr_name, None) is orig_fn:
                setattr(mod, attr_name, new_fn)


def _install_idl_parse_cache(build_dir: Path):
    import rosidl_parser.parser as rp_parser
    from rosidl_parser.definition import IdlLocator

    orig_parse = rp_parser.parse_idl_file
    cache = {}

    def cached_parse_idl_file(locator):
        key = (str(locator.basepath), str(locator.relative_path))
        val = cache.get(key)
        if val is None:
            val = orig_parse(locator)
            cache[key] = val
        return val

    # Collect all unique IDL tuples referenced by any __arguments.json
    unique_idls = []
    seen = set()
    for jf in sorted(build_dir.glob("rosidl_*__arguments.json")):
        try:
            data = json.loads(jf.read_text())
        except Exception:
            continue
        for item in data.get("idl_tuples", []):
            if ":" not in item:
                continue
            base_p, rel_p = item.rsplit(":", 1)
            key = (base_p, rel_p)
            if key not in seen:
                seen.add(key)
                unique_idls.append(key)

    if unique_idls:
        # Sort by file size: parse the smallest file first in parent to initialize the
        # shared Lark grammar once, then distribute the remaining files (largest first)
        # across short-lived forked parse workers to overlap Earley parsing.
        def _idl_size(key):
            try:
                return (Path(key[0]) / key[1]).stat().st_size
            except OSError:
                return 0

        by_size = sorted(unique_idls, key=_idl_size)
        first_key = by_size[0]
        cache[first_key] = orig_parse(IdlLocator(Path(first_key[0]), Path(first_key[1])))

        rest = list(reversed(by_size[1:]))
        n_workers = min(6, len(rest), max(1, os.cpu_count() or 4))
        if hasattr(os, "fork") and n_workers > 1:
            chunks = [rest[i::n_workers] for i in range(n_workers)]
            pipe_bufs = {}
            pids = []
            for ch in chunks:
                if not ch:
                    continue
                r_fd, w_fd = os.pipe()
                sys.stdout.flush()
                sys.stderr.flush()
                pid = os.fork()
                if pid == 0:
                    os.close(r_fd)
                    try:
                        out = {k: orig_parse(IdlLocator(Path(k[0]), Path(k[1]))) for k in ch}
                        payload = pickle.dumps(out, protocol=pickle.HIGHEST_PROTOCOL)
                        with os.fdopen(w_fd, "wb") as wf:
                            wf.write(payload)
                        os._exit(0)
                    except Exception:
                        os._exit(1)
                os.close(w_fd)
                pipe_bufs[r_fd] = bytearray()
                pids.append(pid)

            while pipe_bufs:
                ready, _, _ = select.select(list(pipe_bufs.keys()), [], [])
                for fd in ready:
                    chunk = os.read(fd, 65536)
                    if not chunk:
                        os.close(fd)
                        raw = bytes(pipe_bufs.pop(fd))
                        if raw:
                            try:
                                cache.update(pickle.loads(raw))
                            except Exception:
                                pass
                    else:
                        pipe_bufs[fd].extend(chunk)
            for pid in pids:
                os.waitpid(pid, 0)

        # Fill any missing entries serially (also handles non-fork platforms / failed workers)
        for key in unique_idls:
            if key not in cache:
                cache[key] = orig_parse(IdlLocator(Path(key[0]), Path(key[1])))

    rp_parser.parse_idl_file = cached_parse_idl_file
    _patch_rosidl_symbol(orig_parse, cached_parse_idl_file, "parse_idl_file")
    return len(unique_idls)


def _find_rosidl_common_module():
    for name in ("rosidl_pycommon", "rosidl_cmake"):
        mod = sys.modules.get(name)
        if mod is not None and hasattr(mod, "read_generator_arguments") and hasattr(mod, "generate_files"):
            return mod
    return None


def _run_sharded_read_args(common_mod, start: int, end: int):
    orig_read = common_mod.read_generator_arguments

    def sharded_read(input_file):
        data = orig_read(input_file)
        idls = data.get("idl_tuples")
        if isinstance(idls, list):
            data["idl_tuples"] = idls[start:end]
        return data

    _patch_rosidl_symbol(orig_read, sharded_read, "read_generator_arguments")


def _split_list(val: str):
    return [x for x in val.replace(";", ",").split(",") if x]


def _shard_ranges(n_items: int, n_shards: int):
    if n_items <= 1 or n_shards <= 1:
        return [(0, n_items)]
    n_shards = min(n_shards, n_items)
    base, rem = divmod(n_items, n_shards)
    ranges = []
    pos = 0
    for i in range(n_shards):
        sz = base + (1 if i < rem else 0)
        ranges.append((pos, pos + sz))
        pos += sz
    return ranges


def _fork_worker(name: str, fn):
    sys.stdout.flush()
    sys.stderr.flush()
    pid = os.fork()
    if pid == 0:
        try:
            fn()
            os._exit(0)
        except Exception as exc:
            sys.stderr.write(f"[drdds batch_codegen] worker {name} failed: {exc}\n")
            sys.stderr.flush()
            os._exit(1)
    return pid


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--build-dir", required=True)
    ap.add_argument("--typesupports-c", default="")
    ap.add_argument("--typesupports-cpp", default="")
    ap.add_argument("--typesupports-py", default="")
    ap.add_argument("--stamp", required=True)
    args = ap.parse_args()

    t0 = time.monotonic()
    bdir = Path(args.build_dir)
    stamp = Path(args.stamp)

    try:
        # 1. Import heavy shared modules ONCE before fork (compatible with Humble & Jazzy)
        import em  # noqa: F401
        import lark  # noqa: F401
        import rosidl_parser.parser  # noqa: F401
        try:
            import rosidl_pycommon  # noqa: F401  # Iron/Jazzy+
        except ImportError:
            pass
        try:
            import rosidl_cmake  # noqa: F401  # Humble
        except ImportError:
            pass

        from rosidl_generator_c import generate_c as gen_c
        from rosidl_generator_cpp import generate_cpp as gen_cpp
        from rosidl_typesupport_c import generate_c as gen_ts_c
        from rosidl_typesupport_cpp import generate_cpp as gen_ts_cpp
        from rosidl_typesupport_fastrtps_c import generate_typesupport_fastrtps_c as gen_fastrtps_c
        from rosidl_typesupport_fastrtps_cpp import generate_cpp as gen_fastrtps_cpp
        from rosidl_typesupport_introspection_c import generate_c as gen_intro_c
        from rosidl_typesupport_introspection_cpp import generate_cpp as gen_intro_cpp

        try:
            from rosidl_generator_py import generate_py as gen_py
        except ImportError:
            gen_py = None

        try:
            from rosidl_generator_type_description import generate_type_hash as gen_type_desc
        except ImportError:
            gen_type_desc = None

        # Install IDL AST cache after importing all rosidl modules
        n_idls = _install_idl_parse_cache(bdir)
        common_mod = _find_rosidl_common_module()

        ts_c = _split_list(args.typesupports_c)
        ts_cpp = _split_list(args.typesupports_cpp)
        ts_py = _split_list(args.typesupports_py)

        use_fork = hasattr(os, "fork")
        pids = {}
        task_count = 0

        def launch(name: str, fn):
            nonlocal task_count
            task_count += 1
            if use_fork:
                pids[_fork_worker(name, fn)] = name
            else:
                fn()

        def launch_maybe_sharded(name: str, fname: str, fn, n_shards: int):
            af = bdir / fname
            if not af.is_file():
                return
            af_str = str(af)
            if use_fork and common_mod is not None and n_shards > 1:
                g_data = common_mod.read_generator_arguments(af_str)
                g_idls = g_data.get("idl_tuples", [])
                if len(g_idls) >= 6:
                    g_out = Path(g_data["output_dir"])
                    for item in g_idls:
                        if ":" in item:
                            rel_parent = Path(item.rsplit(":", 1)[1]).parent
                            (g_out / rel_parent / "detail").mkdir(parents=True, exist_ok=True)
                            if name.startswith("fastrtps"):
                                (g_out / rel_parent / "detail" / "dds_fastrtps").mkdir(parents=True, exist_ok=True)
                    for idx, (s, e) in enumerate(_shard_ranges(len(g_idls), n_shards)):
                        def _make_gen_shard(fn=fn, af_str=af_str, s=s, e=e):
                            def _run():
                                _run_sharded_read_args(common_mod, s, e)
                                fn(af_str)
                            return _run
                        launch(f"{name}_s{idx}", _make_gen_shard())
                    return
            launch(name, lambda fn=fn, af_str=af_str: fn(af_str))

        # 2. Immediately launch generators that do NOT depend on Jazzy type_description
        py_args_path = bdir / "rosidl_generator_py__arguments.json"
        if gen_py is not None and py_args_path.is_file():
            py_arg_str = str(py_args_path)
            if use_fork and common_mod is not None and n_idls >= 6:
                # Pre-create output subdirectories before forking so py_meta never races
                # with py_shard_* on msg/__init__.py or srv/__init__.py creation.
                py_data = common_mod.read_generator_arguments(py_arg_str)
                py_idls = py_data.get("idl_tuples", [])
                py_out_dir = Path(py_data["output_dir"])
                for item in py_idls:
                    if ":" in item:
                        rel_parent = Path(item.rsplit(":", 1)[1]).parent
                        (py_out_dir / rel_parent).mkdir(parents=True, exist_ok=True)
                orig_gen_files = common_mod.generate_files
                # Shard Phase 1 (21 per-IDL _msg.py + _msg_s.c files) 3-way across cores
                for idx, (s, e) in enumerate(_shard_ranges(len(py_idls), 3)):
                    def _make_py_shard(s=s, e=e):
                        def _run():
                            _run_sharded_read_args(common_mod, s, e)

                            def _phase1_only(*a, **kw):
                                orig_gen_files(*a, **kw)
                                os._exit(0)

                            _patch_rosidl_symbol(orig_gen_files, _phase1_only, "generate_files")
                            gen_py(py_arg_str, ts_py)
                        return _run
                    launch(f"py_s{idx}", _make_py_shard())

                # Run Phase 2 (__init__.py + _drdds_s.ep.<ts>.c) in parallel with shards
                def _run_py_meta():
                    _patch_rosidl_symbol(orig_gen_files, lambda *a, **kw: [], "generate_files")
                    gen_py(py_arg_str, ts_py)
                launch("py_meta", _run_py_meta)
            else:
                launch("py", lambda: gen_py(py_arg_str, ts_py))

        for name, fname, fn, n_shards in (
            ("fastrtps_c", "rosidl_typesupport_fastrtps_c__arguments.json", gen_fastrtps_c, 2),
            ("fastrtps_cpp", "rosidl_typesupport_fastrtps_cpp__arguments.json", gen_fastrtps_cpp, 2),
            ("intro_c", "rosidl_typesupport_introspection_c__arguments.json", gen_intro_c, 1),
            ("intro_cpp", "rosidl_typesupport_introspection_cpp__arguments.json", gen_intro_cpp, 1),
        ):
            launch_maybe_sharded(name, fname, fn, n_shards)

        # Combine the two tiny typesupport dispatch generators into 1 worker (saves fork/slot)
        ts_c_af = bdir / "rosidl_typesupport_c__arguments.json"
        ts_cpp_af = bdir / "rosidl_typesupport_cpp__arguments.json"
        if (ts_c and ts_c_af.is_file()) or (ts_cpp and ts_cpp_af.is_file()):
            def _run_ts_dispatch():
                if ts_c and ts_c_af.is_file():
                    gen_ts_c(str(ts_c_af), ts_c)
                if ts_cpp and ts_cpp_af.is_file():
                    gen_ts_cpp(str(ts_cpp_af), ts_cpp)
            launch("ts_dispatch", _run_ts_dispatch)

        # 3. Run Jazzy type_description concurrently in parent while Group 1 renders!
        td_args = bdir / "rosidl_generator_type_description__arguments.json"
        if gen_type_desc is not None and td_args.is_file():
            gen_type_desc(str(td_args))

        # 4. Launch C & C++ generators (2-way sharded when fork + common_mod available)
        for name, fname, fn in (
            ("c", "rosidl_generator_c__arguments.json", gen_c),
            ("cpp", "rosidl_generator_cpp__arguments.json", gen_cpp),
        ):
            launch_maybe_sharded(name, fname, fn, 2)

        # 5. Reap all forked workers
        failed = []
        for pid, name in pids.items():
            _, status = os.waitpid(pid, 0)
            if not os.WIFEXITED(status) or os.WEXITSTATUS(status) != 0:
                failed.append(name)
        if failed:
            sys.stderr.write(
                f"[drdds batch_codegen] workers failed ({failed}); Make will fall back to upstream generators.\n"
            )

        stamp.write_text(f"ok {time.monotonic() - t0:.3f}s tasks={task_count}\n")
    except Exception as exc:
        # Graceful degradation: let Make invoke unmodified upstream custom commands
        sys.stderr.write(f"[drdds batch_codegen] fallback to upstream rosidl generators: {exc}\n")
        stamp.write_text(f"fallback: {exc}\n")


if __name__ == "__main__":
    main()
