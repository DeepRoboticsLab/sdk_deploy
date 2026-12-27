"""Run the installed ROS generators. Reuse only in-memory, per-invocation work."""
import os
import sys


def compile_empy():
    """Compile repeated EmPy 3 templates once; keep original evaluation contexts."""
    from functools import lru_cache
    import em
    if not getattr(em, '__version__', '').startswith('3.3.'):
        return
    original = em.Interpreter.parse

    @lru_cache(maxsize=256)
    def tokens(prefix, text):
        scanner = em.Scanner(prefix, text)
        return tuple(iter(scanner.one, None))

    def parse(self, scanner, locals=None):
        if scanner.pointer:
            return original(self, scanner, locals)
        try:
            program = tokens(scanner.prefix, scanner.buffer)
        except em.TransientParseError:
            return original(self, scanner, locals)
        self.invoke('atParse', scanner=scanner, locals=locals)
        for token in program:
            self.invoke('atToken', token=token)
            token.run(self, locals)
        scanner.pointer = len(scanner.buffer)

    @lru_cache(maxsize=4096)
    def code(text, mode):
        return compile(text.lstrip(' \t') if mode == 'eval' else text, '<string>', mode)

    def evaluate(text, globals, locals=None):
        return eval(code(text, 'eval') if isinstance(text, str) else text, globals, locals)

    def execute(text, globals, locals=None):
        exec(code(text, 'exec') if isinstance(text, str) else text, globals, locals)

    em.Interpreter.parse = parse
    em.eval = evaluate
    em._exec = execute


def share_idl_parser():
    from copy import deepcopy
    import rosidl_parser.parser as parser
    parse = parser.parse_idl_file
    files = {}

    def read(locator, *args, **kwargs):
        if args or kwargs:
            return parse(locator, *args, **kwargs)
        key = locator.get_absolute_path()
        if key not in files:
            files[key] = parse(locator)
        # Every generator owns a private copy of its parsed input.
        return deepcopy(files[key])

    parser.parse_idl_file = read


def run(argv):
    import runpy
    sys.argv = argv
    sys.path[0] = os.path.dirname(argv[0])
    try:
        runpy.run_path(argv[0], run_name='__main__')
    except SystemExit as result:
        if result.code:
            raise


def generate(plan):
    # CMake/Make emits one cmake -E touch_nocreate subprocess per secondary
    # OUTPUT. Use BYPRODUCTS and check the same dependencies in one process.
    with open(plan, encoding='utf-8') as stream:
        deps, outputs, commands = stream.read().strip().split('\n\n', 2)
    stamp = plan + '.stamp'
    outputs = outputs.splitlines()
    if os.path.exists(stamp):
        when = os.stat(stamp).st_mtime_ns
        required = [plan, __file__] + deps.splitlines()
        if (all(os.stat(f).st_mtime_ns <= when for f in required)
                and all(os.path.isfile(f) for f in outputs)):
            return
        os.unlink(stamp)
    print('Generating drdds bindings with the installed ROSIDL extensions', flush=True)
    compile_empy()
    share_idl_parser()
    for command in commands.split('\n\n'):
        run(command.splitlines())
    for f in outputs:
        if not os.path.isfile(f):
            raise FileNotFoundError(f)
    with open(stamp, 'w', encoding='utf-8'):
        pass


if __name__ == '__main__':
    if len(sys.argv) == 3:
        from pathlib import Path
        from sensor_headers import verify
        plan, early = sys.argv[1:]
        generate(plan)
        verify(Path(plan).parent / 'rosidl_generator_cpp', Path(early))
    else:
        generate(sys.argv[1])
