#!/usr/bin/env python3
"""
自研单解释器合批 rosidl 生成器（drdds 专用，Humble/Jazzy）v2。
思路自研：一次 Python 进程内完成 21 接口的 C/C++/Python/typesupport 生成，
省掉上游每接口每生成器一次的子进程启动与重复导入。
v2 新增：进程内 IDL 解析缓存——同一 .idl 文件只做一次 Lark 解析，
10 个生成器共享 AST（每次发放深拷贝副本，防生成器间相互污染）。
产物走上游标准生成函数；任何失败回退上游流程（exit 42）。
"""
import argparse
import copy
import importlib
import json
import os
import sys
import time
from pathlib import Path


def fail_fallback(msg):
    print(f"[batch_codegen] FALLBACK: {msg}", file=sys.stderr)
    sys.exit(42)


def install_parse_cache():
    """在导入任何生成器模块之前，给 rosidl_parser.parser.parse_idl_file 打缓存补丁。
    所有生成器都是 `from rosidl_parser.parser import parse_idl_file` 延迟导入，
    只要补丁先于生成器模块导入，全部命中缓存。"""
    import rosidl_parser.parser as rp
    _orig_parse = rp.parse_idl_file
    _cache = {}
    stats = {"hits": 0, "misses": 0, "deepcopy_s": 0.0}

    def caching_parse(locator, png_file=None):
        key = locator.get_absolute_path()
        obj = _cache.get(key)
        if obj is None:
            stats["misses"] += 1
            obj = _orig_parse(locator, png_file)
            _cache[key] = obj
        else:
            stats["hits"] += 1
        t0 = time.time()
        dup = copy.deepcopy(obj)
        stats["deepcopy_s"] += time.time() - t0
        return dup

    rp.parse_idl_file = caching_parse
    # rosidl_pycommon 可能已导入（generate_files 用自己模块里的绑定），须连它一起打补丁
    import rosidl_pycommon as rpc
    rpc.parse_idl_file = caching_parse
    return stats


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--build-dir", required=True)
    ap.add_argument("--package-name", required=True)
    ap.add_argument("--idl-tuples", nargs="*", default=[])
    ap.add_argument("--typesupports", nargs="+", default=[])
    ap.add_argument("--stamp", required=True)
    args = ap.parse_args()

    t0 = time.time()
    build_dir = Path(args.build_dir)

    try:
        import rosidl_cmake  # noqa: F401
        from rosidl_cmake import generate_files  # noqa: F401
    except Exception as e:  # pragma: no cover
        fail_fallback(f"rosidl_cmake import failed: {e}")

    # 关键：先打解析缓存补丁，再导入任何生成器模块
    stats = install_parse_cache()

    GENERATORS = [
        ("rosidl_generator_type_description", "generate_type_hash"),
        ("rosidl_generator_c", "generate_c"),
        ("rosidl_generator_cpp", "generate_cpp"),
        ("rosidl_generator_py", "generate_py"),
        ("rosidl_typesupport_c", "generate_c"),
        ("rosidl_typesupport_cpp", "generate_cpp"),
        ("rosidl_typesupport_fastrtps_c", "generate_typesupport_fastrtps_c"),
        ("rosidl_typesupport_fastrtps_cpp", "generate_cpp"),
        ("rosidl_typesupport_introspection_c", "generate_c"),
        ("rosidl_typesupport_introspection_cpp", "generate_cpp"),
    ]
    TS_IMPLS = ["rosidl_typesupport_introspection_c", "rosidl_typesupport_fastrtps_c"]
    results = []
    for mod_name, func_name in GENERATORS:
        arg_file = build_dir / f"{mod_name}__arguments.json"
        if not arg_file.exists():
            results.append((mod_name, "SKIP(no args)"))
            continue
        t1 = time.time()
        try:
            mod = importlib.import_module(mod_name)
        except Exception as e:
            fail_fallback(f"import {mod_name}: {e}")
        func = getattr(mod, func_name, None)
        if func is None:
            cands = [n for n in dir(mod) if n.startswith("generate_")]
            if not cands:
                fail_fallback(f"{mod_name} has no generate_* function")
            func = getattr(mod, cands[0])
        try:
            if mod_name == "rosidl_generator_py":
                ts_impls = ["rosidl_typesupport_fastrtps_c", "rosidl_typesupport_introspection_c", "rosidl_typesupport_c"]
                func(str(arg_file), ts_impls)
            elif mod_name in ("rosidl_typesupport_c", "rosidl_typesupport_cpp"):
                func(str(arg_file), TS_IMPLS if mod_name.endswith("_c") else
                     ["rosidl_typesupport_introspection_cpp", "rosidl_typesupport_fastrtps_cpp"])
            else:
                func(str(arg_file))
        except SystemExit as e:
            fail_fallback(f"{mod_name} exited {e}")
        except Exception as e:
            fail_fallback(f"{mod_name} failed: {e}")
        results.append((mod_name, round(time.time() - t1, 2)))

    stamp = Path(args.stamp)
    stamp.write_text(
        "\n".join(f"{n}={t}s" for n, t in results)
        + f"\nparse_cache: hits={stats['hits']} misses={stats['misses']} deepcopy={stats['deepcopy_s']:.2f}s"
        + f"\ntotal={time.time()-t0:.2f}s\n")
    print(f"[batch_codegen] OK: {results}")
    print(f"[batch_codegen] parse_cache: hits={stats['hits']} misses={stats['misses']} deepcopy={stats['deepcopy_s']:.2f}s")


if __name__ == "__main__":
    main()
