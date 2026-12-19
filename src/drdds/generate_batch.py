"""Batch the stock Humble generators for this colcon build directory."""
import copy
from functools import lru_cache
from pathlib import Path
import runpy
import sys

import rosidl_parser.parser as parser
sys.dont_write_bytecode = True
import template_cache


def generate(kind):
    name = 'rosidl_' + kind
    args = Path(name + '__arguments.json').resolve()
    if not args.is_file():
        return
    tool = Path('/opt/ros/humble/lib') / name / name
    sys.argv = [str(tool), '--generator-arguments-file', str(args)]
    if kind in ('generator_rs', 'generator_py'):
        sys.argv += ['--typesupport-impls',
                     'rosidl_typesupport_fastrtps_c;rosidl_typesupport_introspection_c;rosidl_typesupport_c']
    elif kind in ('typesupport_cpp', 'typesupport_c'):
        lang = kind.split('_')[-1]
        sys.argv += ['--typesupports', 'rosidl_typesupport_fastrtps_' + lang,
                     'rosidl_typesupport_introspection_' + lang]
    try:
        runpy.run_path(str(tool), run_name='__main__')
    except SystemExit as exc:
        if exc.code:
            raise


if __name__ == '__main__':
    template_cache.enable()
    # A generator may mutate its parsed definition. Never share mutable trees.
    parse = lru_cache(maxsize=64)(parser.parse_idl_string)
    parser.parse_idl_string = lambda *a, **kw: copy.deepcopy(parse(*a, **kw))
    for kind in ('generator_c', 'typesupport_c', 'typesupport_cpp',
                 'typesupport_fastrtps_c', 'typesupport_fastrtps_cpp',
                 'typesupport_introspection_cpp', 'typesupport_introspection_c',
                 'generator_rs', 'generator_py'):
        generate(kind)
