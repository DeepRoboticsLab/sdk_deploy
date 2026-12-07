"""Generate every ROSIDL backend in one process, with build-local input reuse."""
from pathlib import Path
import time
import fcntl
from copy import deepcopy
from functools import lru_cache
import json
import os
import runpy
import sys

manifest = Path(sys.argv[1])
inputs = [Path(p) for p in Path(sys.argv[2]).read_text().splitlines()]
outputs = [Path(p) for p in Path(sys.argv[3]).read_text().splitlines()]
stamp = manifest.with_suffix('.stamp')
# Also serialize independent Make invocations using the same binary directory.
lock = manifest.with_suffix('.lock').open('a')
fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
if stamp.exists():
    timestamp = stamp.stat().st_mtime_ns
    if (all(p.exists() for p in outputs) and
            all(p.exists() and p.stat().st_mtime_ns <= timestamp
                for p in [*inputs, manifest, Path(__file__), Path(__file__).with_name("fast_idl.py")])):
        sys.exit(0)
# A failed regeneration must remain dirty even if it has already recreated
# the last missing output before an error is raised.
stamp.unlink(missing_ok=True)
started = time.time_ns()

from fast_idl import install
install()
from rosidl_parser import parser
original_parse = parser.parse_idl_file
parsed = {}
def parse_once(locator, *args, **kwargs):
    if args or kwargs or not hasattr(locator, 'get_absolute_path'):
        return original_parse(locator, *args, **kwargs)
    key = str(locator.get_absolute_path())
    if key not in parsed:
        parsed[key] = original_parse(locator)
    return deepcopy(parsed[key])
parser.parse_idl_file = parse_once

import em
if getattr(em, '__version__', '') == '3.3.4':
    original_template = em.Interpreter.parse
    @lru_cache(maxsize=1024)
    def token(prefix, text):
        scanner = em.Scanner(prefix, text)
        result = scanner.one()
        return result, scanner.buffer
    def parse_template(interpreter, scanner, locals=None):
        if (interpreter.hooksEnabled or type(scanner) is not em.Scanner or
                scanner.lock or scanner.pointer or not interpreter.contexts or
                not str(interpreter.context().name).endswith('.em')):
            return original_template(interpreter, scanner, locals)
        while scanner.buffer:
            item, scanner.buffer = token(scanner.prefix, scanner.buffer)
            item.run(interpreter, locals)
            if interpreter.hooksEnabled:
                return original_template(interpreter, scanner, locals)
    em.Interpreter.parse = parse_template

    # Reuse Python bytecode only within this generator process. Values and
    # template namespaces are evaluated afresh on every expansion.
    import __future__
    future_flags = sum(getattr(__future__, name).compiler_flag
                       for name in __future__.all_feature_names)
    original_evaluate = em.Interpreter.evaluate
    original_execute = em.Interpreter.execute
    evaluate_flags = original_evaluate.__code__.co_flags & future_flags
    execute_flags = original_execute.__code__.co_flags & future_flags
    @lru_cache(maxsize=2048)
    def template_code(source, mode, flags):
        return compile(source, '<string>', mode, flags=flags, dont_inherit=True)
    def template_context(interpreter, source):
        return (type(interpreter) is em.Interpreter and type(source) is str and
                not interpreter.hooksEnabled and
                interpreter.contexts and
                str(interpreter.context().name).endswith('.em'))
    def evaluate_template(interpreter, expression, locals=None):
        if not template_context(interpreter, expression):
            return original_evaluate(interpreter, expression, locals)
        if expression in ('1', 'True'): return True
        if expression in ('0', 'False'): return False
        interpreter.push()
        try:
            interpreter.invoke('beforeEvaluate', expression=expression, locals=locals)
            code = template_code(expression.strip(' \t'), 'eval', evaluate_flags)
            result = eval(code, interpreter.globals, locals)
            interpreter.invoke('afterEvaluate', result=result)
            return result
        finally:
            interpreter.pop()
    def execute_template(interpreter, statements, locals=None):
        if not template_context(interpreter, statements):
            return original_execute(interpreter, statements, locals)
        if '\r' in statements:
            statements = statements.replace('\r', '')
        if '\n' not in statements:
            statements = statements.strip()
        interpreter.push()
        try:
            interpreter.invoke('beforeExecute', statements=statements, locals=locals)
            em._exec(template_code(statements, 'exec', execute_flags),
                     interpreter.globals, locals)
            interpreter.invoke('afterExecute')
        finally:
            interpreter.pop()
    em.Interpreter.evaluate = evaluate_template
    em.Interpreter.execute = execute_template


jobs = json.loads(manifest.read_text())
for command in jobs:
    sys.argv = command
    sys.path[0] = os.path.dirname(command[0])
    try:
        runpy.run_path(command[0], run_name='__main__')
    except SystemExit as result:
        if result.code:
            raise

# Publish success only after all backends complete. Inputs changed during the
# invocation remain newer and will cause the next build to regenerate.
temporary = stamp.with_suffix('.tmp')
temporary.touch()
os.utime(temporary, ns=(started, started))
os.replace(temporary, stamp)
