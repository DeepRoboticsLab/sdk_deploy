"""Track the completed, private Jazzy ROSIDL tree as a single dependency.

CMake still checks for regeneration. Run the normal Make rules after any
input or output change, and always compare the sensor headers. The SDK and
the final link have separate, unconditional Make dependency checks.
"""
import os
import sys


def dependencies(source, sdk_build):
    import shlex

    paths = {__file__, os.path.join(sdk_build, 'controller.id'),
             os.path.join(sdk_build, 'python.path'), os.path.join(sdk_build, 'manifest.id')}
    with open('rosidl-commands.txt', encoding='utf-8') as f:
        inputs, outputs, _ = f.read().split('\n\n', 2)
    paths.update(inputs.splitlines())
    paths.update(outputs.splitlines())

    def fail(exc):
        raise exc

    # Directory timestamps include additions and removals in the source tree.
    for folder, _, files in os.walk(source, onerror=fail):
        paths.add(folder)
        paths.update(os.path.join(folder, name) for name in files)
    objects = set()
    for folder, _, files in os.walk('.', onerror=fail):
        for name in files:
            if name in ('cmake.check_cache', 'install_manifest.txt') or name.startswith('progress.'):
                continue
            path = os.path.join(folder, name)
            paths.add(path)
            if name.endswith('.o.d'):
                with open(path, encoding='utf-8') as f:
                    target, deps = f.read().replace('\\\n', ' ').split(':', 1)
                if '\n' in deps.strip() or not os.path.isfile(target):
                    raise ValueError(path)
                objects.add(os.path.abspath(target))
                paths.update(shlex.split(deps) if '\\' in deps else deps.split())
            elif name == 'build.make' and not folder.endswith('/rl_deploy.dir'):
                # The link rules and the SDK XML parser have additional
                # prerequisites outside of the interface source directory.
                with open(path, encoding='utf-8') as f:
                    for line in f:
                        if line.startswith(('#', '\t')) or ': /' not in line:
                            continue
                        for item in shlex.split(line.split(': ', 1)[1]):
                            if os.path.isabs(item) and not item.startswith(os.getcwd() + '/'):
                                paths.add(item)
    paths = {os.path.abspath(p) for p in paths}
    if not objects or objects != {p for p in paths if p.endswith('.o') and '/CMakeFiles/' in p}:
        raise ValueError('missing compiler dependencies')
    return sorted(paths)


def state(path):
    info = os.stat(path)
    return f'{info.st_mtime_ns} {info.st_ctime_ns} {info.st_size} {info.st_ino} {info.st_dev}'


def unchanged(stamp):
    with open(stamp, encoding='utf-8') as f:
        n = int(f.readline())
        if n <= 0:
            return False
        for line in f:
            recorded, path = line.rstrip('\n').split('\t', 1)
            if recorded != state(path):
                return False
            n -= 1
        return n == 0 and line.endswith('\n')


def build(source, early, sdk_build, make):
    import subprocess
    import time

    # Honor forced builds, dry runs, touch and query modes. Only the first
    # MAKEFLAGS word can be a group of short options without a leading dash.
    flags = os.environ.get('MAKEFLAGS', '').partition(' ')[0]
    if not flags.startswith('-') and set('Bntq').intersection(flags):
        os.execvp(make, [make])

    stamp = os.path.join(os.path.dirname(early), 'ros.dependencies')
    if os.path.isfile(stamp):
        subprocess.run([make, 'cmake_check_build_system'], check=True, close_fds=False)
        try:
            if unchanged(stamp):
                from sensor_headers import verify
                verify(os.path.abspath('rosidl_generator_cpp'), early)
                print('ROSIDL dependencies unchanged, sensor headers verified')
                return
        except (OSError, ValueError):
            pass
        os.unlink(stamp)
    started = time.time_ns()
    subprocess.run([make], check=True, close_fds=False)
    try:
        paths = dependencies(source, sdk_build)
        with open(stamp + '.tmp', 'w', encoding='utf-8') as f:
            f.write(f'{len(paths)}\n')
            for path in paths:
                recorded = state(path)
                # Avoid recording a concurrent source edit as already built.
                if path.startswith(source + os.sep) and int(recorded.split()[1]) > started:
                    raise ValueError('source changed during build: ' + path)
                f.write(recorded + '\t' + path + '\n')
        os.replace(stamp + '.tmp', stamp)
    except (OSError, ValueError) as exc:
        print('Using normal ROSIDL Make rules:', exc)


if __name__ == '__main__':
    build(*sys.argv[1:])
