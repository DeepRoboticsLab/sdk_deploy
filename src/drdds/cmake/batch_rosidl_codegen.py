"""Run installed ROSIDL generator entry points with a shared IDL parse cache."""

from copy import deepcopy
from functools import partial, wraps
import hashlib
import importlib
import importlib.util
import json
import os
from pathlib import Path
import pickle
import re
import runpy
import shutil
import subprocess
import sys
import tempfile
import traceback


def entry_point(command):
    if command[1] == '-m':
        return command[2], 3
    return Path(command[1]).stem, 2


def _parse_locators(locators, parse):
    def parse_all(entries):
        return {path: parse(locator) for path, locator in entries}

    entries = list(locators.items())
    if len(entries) < 4 or not hasattr(os, 'fork'):
        return parse_all(entries)

    first_path, first_locator = entries[0]
    seed_cache = {first_path: parse(first_locator)}
    rest_entries = entries[1:]
    count = min(cpu_budget(), 8, len(rest_entries))
    children = []
    cache = dict(seed_cache)
    failed = False
    try:
        for i in range(count):
            rfd, wfd = os.pipe()
            try:
                pid = os.fork()
            except BaseException:
                os.close(rfd)
                os.close(wfd)
                raise
            if pid == 0:
                try:
                    os.close(rfd)
                    for _, reader in children:
                        reader.close()
                    with os.fdopen(wfd, 'wb') as writer:
                        writer.write(pickle.dumps(parse_all(rest_entries[i::count]), pickle.HIGHEST_PROTOCOL))
                except BaseException:
                    os._exit(1)
                os._exit(0)
            os.close(wfd)
            children.append((pid, os.fdopen(rfd, 'rb')))

        # Drain before waiting: a serialized AST can exceed the pipe capacity.
        for _, reader in children:
            cache.update(pickle.load(reader))
    except Exception:
        failed = True
    finally:
        for _, reader in children:
            reader.close()
        for pid, _ in children:
            if os.waitpid(pid, 0)[1] != 0:
                failed = True
    return {**seed_cache, **parse_all(rest_entries)} if failed else cache


def _load_parse_cache(locators, dependencies, parser, parse):
    try:
        import fcntl

        cache_dir = Path(os.getcwd()).resolve()
        if cache_dir.name.endswith('__py'):
            cache_dir = cache_dir.parent

        def digest(path):
            return hashlib.sha256(path.read_bytes()).hexdigest()

        paths = {path for path in locators if path.suffix == '.idl'}
        for cwd, entry in dependencies:
            path = Path(cwd) / entry
            if path.suffix == '.idl' and path.is_file():
                paths.add(path.resolve())
        parser_files = sorted(Path(parser.__file__).resolve().parent.glob('*.py'))
        try:
            lark_version = getattr(importlib.import_module('lark'), '__version__', None)
        except ImportError:
            lark_version = None
        fingerprint = (sys.version, digest(Path(__file__)),
                       [(path.name, digest(path)) for path in parser_files], lark_version,
                       [(str(path), digest(path)) for path in sorted(paths)])
        sig = hashlib.sha256(b'drdds_idl_v1' + json.dumps(fingerprint).encode('utf-8')).digest()

        pkl_path = cache_dir / '.drdds_idl_cache.pkl'
        lock_fd = os.open(str(cache_dir / '.drdds_idl_cache.lock'),
                          os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        with os.fdopen(lock_fd, 'rb') as lock:
            os.fchmod(lock.fileno(), 0o600)
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
            if pkl_path.is_file():
                with pkl_path.open('rb') as handle:
                    saved_sig, saved_cache = pickle.load(handle)
                if saved_sig == sig:
                    return saved_cache

            cache = _parse_locators(locators, parse)
            tmp_name = None
            try:
                with tempfile.NamedTemporaryFile(dir=str(cache_dir), prefix='.drdds_idl_',
                                                 delete=False) as handle:
                    tmp_name = handle.name
                    pickle.dump((sig, cache), handle, pickle.HIGHEST_PROTOCOL)
                os.chmod(tmp_name, 0o600)
                os.replace(tmp_name, pkl_path)
            except Exception:
                if tmp_name is not None:
                    os.unlink(tmp_name)
                raise
            return cache
    except Exception:
        return _parse_locators(locators, parse)


def install_parse_cache(jobs, *, persist=True):
    from rosidl_parser import parser
    from rosidl_parser.definition import IdlLocator

    parse = parser.parse_idl_file

    def key(locator):
        return locator.get_absolute_path().resolve()

    def parse_cached(locator):
        path = key(locator)
        if path not in cache:
            cache[path] = parse(locator)
        # Templates may mutate their AST; preserve the native per-call isolation.
        return deepcopy(cache[path])

    locators = {}
    dependencies = []
    for command, _, cwd in jobs:
        _, flag_index = entry_point(command)
        with (Path(cwd) / command[flag_index + 1]).open(encoding='utf-8') as handle:
            arguments = json.load(handle)
        for entry in arguments['idl_tuples']:
            base, relative = entry.rsplit(':', 1)
            locator = IdlLocator(str(Path(cwd) / base), relative)
            locators.setdefault(key(locator), locator)
        if persist:
            dependencies.extend((cwd, entry) for entry in arguments.get('target_dependencies', []))
    cache = (_load_parse_cache(locators, dependencies, parser, parse) if persist
             else _parse_locators(locators, parse))

    parser.parse_idl_file = parse_cached
    for name in ('rosidl_cmake', 'rosidl_pycommon', 'rosidl_generator_type_description'):
        if importlib.util.find_spec(name) is not None:
            module = importlib.import_module(name)
            if getattr(module, 'parse_idl_file', None) is parse:
                module.parse_idl_file = parse_cached


def _sharded_generate_files(orig, max_shards, owner, generator_arguments_file, mapping, *pos, **kw):
    def run(path):
        return orig(path, mapping, *pos, **kw)

    # A legacy entry point can delegate to the other patched ROSIDL module.
    if max_shards <= 1 or not hasattr(os, 'fork') or os.getpid() != owner:
        return run(generator_arguments_file)
    args = json.loads(Path(generator_arguments_file).read_text(encoding='utf-8'))
    idl_tuples = args.get('idl_tuples', [])
    if len(idl_tuples) < 4:
        return run(generator_arguments_file)

    for directory in {os.path.dirname(t.rsplit(':', 1)[1]) for t in idl_tuples}:
        os.makedirs(os.path.join(args['output_dir'], directory), exist_ok=True)

    n = min(max_shards, len(idl_tuples))
    with tempfile.TemporaryDirectory() as tmp:
        shards = []
        for i in range(n):
            shard = idl_tuples[i::n]
            path = Path(tmp, 'shard_{}.json'.format(i))
            path.write_text(json.dumps(dict(args, idl_tuples=shard)), encoding='utf-8')
            shards.append((path, len(shard)))

        children = []
        failed = False
        try:
            for path, size in shards:
                pid = os.fork()
                if pid == 0:
                    try:
                        files = run(str(path))
                        if len(files) != size * len(mapping):
                            os._exit(1)
                        path.with_suffix('.result').write_bytes(pickle.dumps(files))
                    except BaseException:
                        os._exit(1)
                    os._exit(0)
                children.append(pid)
        except OSError:
            failed = True
        finally:
            for pid in children:
                if os.waitpid(pid, 0)[1] != 0:
                    failed = True
        if not failed:
            # Native results retain the installed generator's case conversion and path types.
            results = [iter(pickle.loads(path.with_suffix('.result').read_bytes())) for path, _ in shards]
            return [next(results[i % n]) for i in range(len(idl_tuples)) for _ in mapping]
    return run(generator_arguments_file)


def install_parallel_generate_files(max_shards):
    wrappers = {}
    for name in ('rosidl_cmake', 'rosidl_pycommon'):
        try:
            module = importlib.import_module(name)
        except ImportError:
            continue
        orig = getattr(module, 'generate_files', None)
        if orig is not None and orig not in wrappers.values():
            if orig not in wrappers:
                wrappers[orig] = wraps(orig)(partial(_sharded_generate_files, orig, max_shards, os.getpid()))
            module.generate_files = wrappers[orig]


def install_template_token_cache(jobs=()):
    import em
    from io import StringIO

    if (not getattr(em, '__version__', '').startswith('3.') or
            not hasattr(em, 'Scanner') or not hasattr(em, 'SignificatorToken') or
            getattr(em.Scanner, '_drdds_cached', False)):
        return
    native = em.Scanner
    excluded = (em.SignificatorToken,)
    if hasattr(em, 'ContextLineToken'):
        excluded += (em.ContextLineToken,)
    tokens_by_input = {}
    text_by_path = {}
    eval_code_cache = {}
    exec_code_cache = {}
    hooks_active = False

    init = em.Interpreter.__init__
    orig_evaluate = em.Interpreter.evaluate
    orig_execute = em.Interpreter.execute

    @wraps(init)
    def track_interpreter(self, *args, **kwargs):
        nonlocal hooks_active
        init(self, *args, **kwargs)
        if getattr(self, 'hooks', None):
            hooks_active = True

    def track_hook(method):
        @wraps(method)
        def wrapped(self, *args, **kwargs):
            nonlocal hooks_active
            hooks_active = True
            return method(self, *args, **kwargs)
        return wrapped

    @wraps(orig_evaluate)
    def cached_evaluate(self, expression, locals=None):
        if expression in ('1', 'True'):
            return True
        if expression in ('0', 'False'):
            return False
        if hooks_active or getattr(self, 'hooks', None) or not isinstance(expression, str):
            return orig_evaluate(self, expression, locals)
        code = eval_code_cache.get(expression)
        if code is None:
            try:
                code = compile(expression.strip(), '<string>', 'eval')
            except SyntaxError:
                code = False
            eval_code_cache[expression] = code
        if code is False:
            return orig_evaluate(self, expression, locals)
        self.push()
        try:
            if locals is not None:
                return eval(code, self.globals, locals)
            return eval(code, self.globals)
        finally:
            self.pop()

    @wraps(orig_execute)
    def cached_execute(self, statements, locals=None):
        if hooks_active or getattr(self, 'hooks', None) or not isinstance(statements, str):
            return orig_execute(self, statements, locals)
        norm = statements.replace('\r', '') if '\r' in statements else statements
        if '\n' not in norm:
            norm = norm.strip()
        code = exec_code_cache.get(norm)
        if code is None:
            try:
                code = compile(norm + '\n', '<string>', 'exec')
            except SyntaxError:
                code = False
            exec_code_cache[norm] = code
        if code is False:
            return orig_execute(self, statements, locals)
        self.push()
        try:
            if locals is not None:
                exec(code, self.globals, locals)
            else:
                exec(code, self.globals)
        finally:
            self.pop()

    def reusable(token):
        return not isinstance(token, excluded) and all(
            reusable(t) for t in getattr(token, 'subtokens', ()))

    class ReplayScanner:
        def __init__(self, prefix, data, tokens):
            self._args = (prefix, data)
            self._tokens = tokens
            self._index = 0
            self._native = None

        def _restore(self):
            if self._native is None:
                self._native = native(*self._args)
                for _ in range(self._index):
                    self._native.one()
            return self._native

        def one(self):
            if self._native is not None or hooks_active:
                return self._restore().one()
            if self._index < len(self._tokens):
                self._index += 1
                return self._tokens[self._index - 1]
            return None

        def rest(self):
            if self._native is None and self._index == len(self._tokens):
                return ''
            return self._restore().rest()

        def __getattr__(self, name):
            return getattr(self._restore(), name)

        def __setattr__(self, name, value):
            if name.startswith('_'):
                object.__setattr__(self, name, value)
            else:
                setattr(self._restore(), name, value)

        def __len__(self):
            return len(self._restore())

        def __getitem__(self, key):
            return self._restore()[key]

    class CachedScanner(native):
        _drdds_cached = True

        def __new__(cls, prefix, data=''):
            if hooks_active or not isinstance(prefix, str) or not isinstance(data, str) or not data:
                return native(prefix, data)
            key = (prefix, data)
            if key not in tokens_by_input:
                scanner = native(prefix, data)
                try:
                    tokens = tuple(iter(scanner.one, None))
                    if scanner.prefix != prefix or not all(reusable(t) for t in tokens):
                        tokens = None
                except Exception:
                    # Streaming and incomplete markup need EmPy's own error recovery.
                    tokens = None
                tokens_by_input[key] = tokens
            tokens = tokens_by_input[key]
            return native(prefix, data) if tokens is None else ReplayScanner(prefix, data, tokens)

    class TemplatePath(type(Path())):
        def open(self, mode='r', *args, **kwargs):
            if mode != 'r' or args or kwargs:
                return super().open(mode, *args, **kwargs)
            key = self.absolute()
            stamp = self.stat()
            stamp = (stamp.st_mtime_ns, stamp.st_size)
            cached = text_by_path.get(key)
            if cached is None or cached[0] != stamp:
                with super().open(mode) as handle:
                    cached = text_by_path[key] = (stamp, handle.read())
            handle = StringIO(cached[1])
            handle.name = str(self)
            return handle

    def template_path(resolve, module, *args, **kwargs):
        path = resolve(*args, **kwargs)
        if path.suffix == '.em' and not getattr(getattr(module, 'interpreter', None), 'hooks', None):
            return TemplatePath(path)
        return path

    # Limit text caching to ROSIDL template lookup; never patch pathlib.open globally.
    em.Interpreter.__init__ = track_interpreter
    em.Interpreter.evaluate = cached_evaluate
    em.Interpreter.execute = cached_execute
    for attr in ('addHook', 'register'):
        if hasattr(em.Interpreter, attr):
            setattr(em.Interpreter, attr, track_hook(getattr(em.Interpreter, attr)))
    for name in ('rosidl_cmake', 'rosidl_pycommon'):
        try:
            module = importlib.import_module(name)
        except ImportError:
            continue
        resolve = getattr(module, 'get_template_path', None)
        if resolve is not None:
            module.get_template_path = partial(template_path, resolve, module)
    em.Scanner = CachedScanner

    if jobs:
        template_dirs = set()
        for command, _, cwd in jobs:
            _, flag_index = entry_point(command)
            try:
                with (Path(cwd) / command[flag_index + 1]).open(encoding='utf-8') as handle:
                    arguments = json.load(handle)
            except (OSError, ValueError, IndexError):
                continue
            template_dir = arguments.get('template_dir') if isinstance(arguments, dict) else None
            if isinstance(template_dir, str) and template_dir:
                template_dirs.add(Path(cwd) / template_dir)
        for template_dir in sorted(template_dirs):
            if template_dir.is_dir():
                for em_path in sorted(template_dir.rglob('*.em')):
                    try:
                        with TemplatePath(em_path).open('r') as handle:
                            source = handle.read()
                        CachedScanner('@', source)
                    except Exception:
                        continue


def validate_outputs(outputs):
    missing = [str(path) for path in outputs if not path.is_file() or path.stat().st_size == 0]
    if missing:
        raise RuntimeError('Missing or empty ROSIDL outputs:\n' + '\n'.join(missing))


def native(job):
    command, outputs, cwd = job
    subprocess.run(command, cwd=cwd, check=True)
    validate_outputs(outputs)


def generate(job):
    command, outputs, cwd = job
    os.chdir(cwd)
    try:
        if command[1] == '-m':
            sys.argv = command[2:]
            sys.path[0] = cwd
            runpy.run_module(command[2], run_name='__main__', alter_sys=True)
        else:
            sys.argv = command[1:]
            sys.path[0] = str(Path(command[1]).resolve().parent)
            runpy.run_path(command[1], run_name='__main__')
    except SystemExit as exc:
        if exc.code not in (None, 0):
            raise
    validate_outputs(outputs)


def cpu_budget():
    affinity = len(os.sched_getaffinity(0)) if hasattr(os, 'sched_getaffinity') else (os.cpu_count() or 4)
    explicit = os.environ.get('CMAKE_BUILD_PARALLEL_LEVEL', '')
    if explicit.isdecimal() and int(explicit) > 0:
        return max(1, min(int(explicit), affinity))
    make_jobs = re.search(r'(?:^|\s)-j(\d+)', os.environ.get('MAKEFLAGS', ''))
    detected = int(make_jobs.group(1)) if make_jobs else affinity
    return max(1, min(detected, affinity))


def run_jobs(jobs):
    order = (
        'rosidl_typesupport_fastrtps_cpp', 'rosidl_typesupport_fastrtps_c',
        'rosidl_generator_cpp', 'rosidl_generator_c',
        'rosidl_typesupport_introspection_cpp', 'rosidl_typesupport_introspection_c',
        'rosidl_typesupport_cpp', 'rosidl_typesupport_c',
    )
    budget = cpu_budget()
    pending = []
    for job in jobs:
        name = entry_point(job[0])[0]
        rank = order.index(name) if name in order else len(order)
        pending.append((rank, 2 if budget >= 6 and rank < 4 else 1, job))
    pending.sort(key=lambda item: item[0])

    if budget <= 1:
        available = 1
    elif len(jobs) <= 2:
        available = min(budget, 4)
    elif budget <= 4:
        available = max(2, budget - 1)
    else:
        available = max(2, budget - 2)
    children = {}
    failed = []
    while pending or children:
        # Each heavy job reserves both shard slots; lighter jobs may fill an odd slot.
        index = next((i for i, (_, slots, _) in enumerate(pending) if slots <= available), None)
        if index is None:
            pid, status = os.waitpid(-1, 0)
            job, slots = children.pop(pid)
            available += slots
            if status:
                failed.append(job)
            continue
        _, slots, job = pending.pop(index)
        try:
            pid = os.fork()
        except OSError:
            failed.append(job)
            continue
        if pid == 0:
            try:
                if slots == 2:
                    install_parallel_generate_files(2)
                generate(job)
            except BaseException:
                traceback.print_exc()
                os._exit(1)
            sys.stdout.flush()
            sys.stderr.flush()
            os._exit(0)
        children[pid] = (job, slots)
        available -= slots
    for job in failed:
        native(job)


def main():
    if sys.argv[1:2] == ['--single']:
        command = sys.argv[2:]
        job = (command, [], os.getcwd())
        try:
            ep_name = entry_point(command)[0]
            try:
                install_parse_cache([job])
            except ModuleNotFoundError as exc:
                if exc.name != 'rosidl_parser':
                    raise
            if ep_name != 'rosidl_generator_type_description':
                install_template_token_cache([job])
                install_parallel_generate_files(1 if cpu_budget() <= 4 else min(cpu_budget() // 3, 3))
            generate(job)
        except (Exception, SystemExit):
            native(job)
        return

    jobs = []
    sync = sys.argv[1:2] == ['--sync']
    for manifest in sys.argv[2 if sync else 1:]:
        contents = Path(manifest).read_text(encoding='utf-8')
        if sync:
            cwd, command = contents.split('\n', 1)
            jobs.append((command.splitlines(), [], os.path.abspath(cwd)))
        else:
            command, outputs = contents.split('\n\n', 1)
            jobs.append((command.splitlines(), [Path(path) for path in outputs.splitlines()], os.getcwd()))

    if not hasattr(os, 'fork') or not all(
        os.path.abspath(shutil.which(command[0]) or '') == os.path.abspath(sys.executable)
        for command, _, _ in jobs
    ):
        for job in jobs:
            native(job)
        return

    downstream = []
    for name in ('rosidl_adapter', 'rosidl_generator_type_description'):
        for job in jobs:
            if entry_point(job[0])[0] == name:
                native(job)
    for job in jobs:
        if entry_point(job[0])[0] not in ('rosidl_adapter', 'rosidl_generator_type_description'):
            downstream.append(job)
    if not downstream:
        return
    try:
        # Import the module only; template interpreters are created in each child.
        importlib.import_module('em')
        install_template_token_cache(downstream)
        install_parse_cache(downstream, persist=not sync)
    except Exception as exc:
        print('ROSIDL batch unavailable; using installed commands: {}'.format(exc), file=sys.stderr)
        for job in downstream:
            native(job)
        return
    run_jobs(downstream)


if __name__ == '__main__':
    main()
