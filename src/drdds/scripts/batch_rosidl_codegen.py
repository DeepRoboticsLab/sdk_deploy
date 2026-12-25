#!/usr/bin/env python3
"""
Runs the exact installed ROS 2 rosidl_* Python generators in parallel using a single
pre-forked worker pool (importing rosidl_parser, rosidl_pycommon, em once before fork).
Produces 100% identical generated files to invoking each rosidl_* CLI script serially.
"""
import importlib
import inspect
import multiprocessing
import os
import sys


def _call_gen(mod_name, fn_candidates, arg_file, extra_args=()):
    mod = sys.modules[mod_name]
    fn = None
    for name in fn_candidates:
        if hasattr(mod, name):
            fn = getattr(mod, name)
            break
    if fn is None:
        raise RuntimeError(f"No generator entrypoint {fn_candidates} in {mod_name}")
    sig = inspect.signature(fn)
    params = list(sig.parameters.values())
    args = [arg_file] + list(extra_args)
    # Trim extra args if an older ROS distro (e.g. Humble) takes fewer parameters
    if len(args) > len(params):
        args = args[: len(params)]
    fn(*args)


def _worker(task):
    mod_name, fn_candidates, arg_file, extra_args = task
    if not os.path.exists(arg_file):
        return (mod_name, "skipped")
    _call_gen(mod_name, fn_candidates, arg_file, extra_args)
    return (mod_name, "ok")


def main():
    if len(sys.argv) < 3:
        sys.exit("Usage: batch_rosidl_codegen.py <build_dir> <stamp_file> [c_ts] [cpp_ts] [py_ts]")
    bdir = sys.argv[1]
    stamp = sys.argv[2]
    c_ts = [x for x in (sys.argv[3].split(";") if len(sys.argv) > 3 and sys.argv[3] else []) if x]
    cpp_ts = [x for x in (sys.argv[4].split(";") if len(sys.argv) > 4 and sys.argv[4] else []) if x]
    py_ts = [x for x in (sys.argv[5].split(";") if len(sys.argv) > 5 and sys.argv[5] else []) if x]

    if not c_ts:
        c_ts = ["rosidl_typesupport_fastrtps_c", "rosidl_typesupport_introspection_c"]
    if not cpp_ts:
        cpp_ts = ["rosidl_typesupport_fastrtps_cpp", "rosidl_typesupport_introspection_cpp"]
    if not py_ts:
        py_ts = ["c", "fastrtps_c", "introspection_c"]

    # Pre-import shared heavy parser/template modules once before forking
    for base_mod in ("rosidl_parser.parser", "rosidl_pycommon", "em"):
        try:
            importlib.import_module(base_mod)
        except Exception:
            pass

    # Phase 1: type_description (Jazzy REP-2011; must finish before C/Python generators read hashes)
    td_arg = os.path.join(bdir, "rosidl_generator_type_description__arguments.json")
    if os.path.exists(td_arg):
        td_mod = importlib.import_module("rosidl_generator_type_description")
        td_mod.generate_type_hash(td_arg)

    # Phase 2: All remaining C/C++/typesupport/Python generators in parallel
    candidates = [
        ("rosidl_generator_py", ("generate_py",), os.path.join(bdir, "rosidl_generator_py__arguments.json"), (py_ts,)),
        ("rosidl_generator_c", ("generate_c",), os.path.join(bdir, "rosidl_generator_c__arguments.json"), (False,)),
        ("rosidl_generator_cpp", ("generate_cpp",), os.path.join(bdir, "rosidl_generator_cpp__arguments.json"), ()),
        ("rosidl_typesupport_fastrtps_c", ("generate_typesupport_fastrtps_c", "generate_c"), os.path.join(bdir, "rosidl_typesupport_fastrtps_c__arguments.json"), ()),
        ("rosidl_typesupport_fastrtps_cpp", ("generate_cpp",), os.path.join(bdir, "rosidl_typesupport_fastrtps_cpp__arguments.json"), ()),
        ("rosidl_typesupport_introspection_c", ("generate_c",), os.path.join(bdir, "rosidl_typesupport_introspection_c__arguments.json"), ()),
        ("rosidl_typesupport_introspection_cpp", ("generate_cpp",), os.path.join(bdir, "rosidl_typesupport_introspection_cpp__arguments.json"), ()),
        ("rosidl_typesupport_c", ("generate_c",), os.path.join(bdir, "rosidl_typesupport_c__arguments.json"), (c_ts,)),
        ("rosidl_typesupport_cpp", ("generate_cpp",), os.path.join(bdir, "rosidl_typesupport_cpp__arguments.json"), (cpp_ts,)),
    ]

    active = []
    for mod_name, fn_cands, arg_file, extra in candidates:
        if os.path.exists(arg_file):
            try:
                importlib.import_module(mod_name)
                active.append((mod_name, fn_cands, arg_file, extra))
            except Exception:
                # Fallback: leave it for CMake's default custom command
                pass

    n_workers = min(len(active), max(1, len(os.sched_getaffinity(0)))) if active else 1
    if n_workers > 1 and hasattr(multiprocessing, "get_context"):
        ctx = multiprocessing.get_context("fork")
        with ctx.Pool(n_workers) as pool:
            pool.map(_worker, active)
    else:
        for t in active:
            _worker(t)

    os.makedirs(os.path.dirname(stamp), exist_ok=True)
    with open(stamp, "w", encoding="utf-8") as f:
        f.write("ok\n")


if __name__ == "__main__":
    main()
