"""Reuse template tokens and code, never rendered values, within one generator."""
from functools import lru_cache

import em


@lru_cache(maxsize=128)
def scan(prefix, text):
    scanner = em.Scanner(prefix, text)
    return tuple(iter(scanner.one, None))


def render(self, scanner, locals=None):
    # The generators pass whole template strings. Every message still gets
    # its own interpreter, locals, hooks and rendered output.
    self.invoke('atParse', scanner=scanner, locals=locals)
    for token in scan(self.prefix, scanner.rest()):
        self.invoke('atToken', token=token)
        token.run(self, locals)


@lru_cache(maxsize=2048)
def compiled(source, mode):
    # As with eval(str), ignore leading spaces and tabs before an expression.
    if mode == 'eval':
        source = source.lstrip(' \t')
    return compile(source, '<string>', mode, dont_inherit=True)


def evaluate(source, context=None, local=None):
    return eval(compiled(source, 'eval'), vars(em) if context is None else context, local)


def execute(source, context, local=None):
    exec(compiled(source, 'exec') if isinstance(source, str) else source, context, local)


def enable():
    if getattr(em, '__version__', '').startswith('3.3.'):
        em.Interpreter.parse = render
        # Scope these to the generator's EmPy module. Builtins are unchanged.
        em.eval = evaluate
        em._exec = execute
