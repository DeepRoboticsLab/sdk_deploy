"""Generate an early copy of the sensor headers for the three S10 subscribers.

The regular ROSIDL targets still produce and install every binding. Before
linking, compare the two sets of headers byte for byte. No files from another
workspace or build may serve as inputs here.
"""
import json
import os
from pathlib import Path
import sys


def generate(source, work):
    manifest = work / 'headers.txt'
    inputs = sorted((source / 'msg').glob('*.msg'))
    if manifest.is_file():
        when = manifest.stat().st_mtime_ns
        deps = [Path(__file__), Path(__file__).with_name('expand.py'), source / 'msg', *inputs]
        if all(p.stat().st_mtime_ns <= when for p in deps) and all(
                (work / 'include' / name).is_file() for name in manifest.read_text().splitlines()):
            return
    from ament_index_python.packages import get_package_share_directory as share
    from expand import compile_empy, share_idl_parser
    from rosidl_adapter import convert_to_idl
    compile_empy()
    share_idl_parser()
    from rosidl_generator_cpp import generate_cpp

    adapter = work / 'adapter/drdds'
    files = [convert_to_idl(source, 'drdds', p.relative_to(source), adapter).relative_to(adapter)
             for p in inputs]
    args = dict(package_name='drdds', idl_tuples=[f'{adapter}:{f}' for f in files])
    config = work / 'input.json'
    if os.environ.get('ROS_DISTRO') == 'jazzy':
        from rosidl_generator_type_description import generate_type_hash
        descriptions = work / 'descriptions/drdds'
        packages = ['std_msgs', 'builtin_interfaces', 'geometry_msgs', 'sensor_msgs']
        config.write_text(json.dumps(dict(args, output_dir=str(descriptions),
            include_paths=[f'{pkg}:{share(pkg)}' for pkg in packages])))
        generate_type_hash(str(config))
        args['type_description_tuples'] = [
            f'{f}:{descriptions / f.with_suffix(".json")}' for f in files]
    args.update(output_dir=str(work / 'include/drdds'),
                template_dir=str(Path(share('rosidl_generator_cpp')) / 'resource'),
                target_dependencies=[str(p) for p in inputs], ros_interface_dependencies=[])
    config.write_text(json.dumps(args))
    files = generate_cpp(str(config))
    # rosidl_generator_cpp configures this additional header in CMake,
    # outside the Python generator. Use the installed package template.
    visibility = 'msg/rosidl_generator_cpp__visibility_control.hpp'
    template = Path(args['template_dir']) / (Path(visibility).name + '.in')
    header = Path(args['output_dir']) / visibility
    text = template.read_text().replace('@PROJECT_NAME@', 'drdds').replace('@PROJECT_NAME_UPPER@', 'DRDDS')
    if not header.exists() or header.read_text() != text:
        header.write_text(text)
    files.append(str(header))
    manifest = [str(Path(f).relative_to(work / 'include')) for f in files]
    if not manifest:
        raise RuntimeError('ROSIDL did not emit C++ sensor headers')
    (work / 'headers.txt').write_text('\n'.join(manifest) + '\n')


def verify(official, work):
    manifest = (work / 'headers.txt').read_text().splitlines()
    headers = {str(f.relative_to(official)) for f in (official / 'drdds/msg').rglob('*.hpp')}
    if not headers or set(manifest) != headers:
        raise RuntimeError('Incomplete ROSIDL sensor header set')
    for name in manifest:
        if (work / 'include' / name).read_bytes() != (official / name).read_bytes():
            raise RuntimeError(f'Header mismatch between S10 and drdds: {name}')


if __name__ == '__main__':
    action, source, work = sys.argv[1:]
    {'generate': generate, 'verify': verify}[action](Path(source), Path(work))
