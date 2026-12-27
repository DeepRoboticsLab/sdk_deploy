"""Generate an early copy of the sensor headers for the three S10 subscribers.

The regular ROSIDL targets still produce and install every binding. Before
linking, compare the two sets of headers byte for byte. No files from another
workspace or build may serve as inputs here.
"""
import os
from os.path import dirname, isfile, join, relpath
import sys


def current(source, work):
    """Check all inputs and outputs before importing the generator stack."""
    manifest = join(work, 'headers.txt')
    if not isfile(manifest):
        return False
    when = os.stat(manifest).st_mtime_ns
    msg = join(source, 'msg')
    deps = [__file__, join(dirname(__file__), 'expand.py'), msg]
    with os.scandir(msg) as files:
        deps.extend(f.path for f in files if f.name.endswith('.msg'))
    if any(os.stat(path).st_mtime_ns > when for path in deps):
        return False
    with open(manifest, encoding='utf-8') as names:
        return all(isfile(join(work, 'include', name.strip())) for name in names)


def generate(source, work):
    if current(source, work):
        return
    import json
    from pathlib import Path
    source, work = Path(source), Path(work)
    inputs = sorted((source / 'msg').glob('*.msg'))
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
    with open(join(work, 'headers.txt'), encoding='utf-8') as stream:
        manifest = stream.read().splitlines()
    headers = {relpath(join(root, f), official)
               for root, _, files in os.walk(join(official, 'drdds/msg'))
               for f in files if f.endswith('.hpp')}
    if not headers or len(manifest) != len(headers) or set(manifest) != headers:
        raise RuntimeError('Incomplete ROSIDL sensor header set')
    for name in manifest:
        with open(join(work, 'include', name), 'rb') as early, open(join(official, name), 'rb') as final:
            if early.read() != final.read():
                raise RuntimeError(f'Header mismatch between S10 and drdds: {name}')


if __name__ == '__main__':
    action, source, work = sys.argv[1:]
    {'generate': generate, 'verify': verify}[action](source, work)
