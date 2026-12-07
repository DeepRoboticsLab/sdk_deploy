"""Use an equivalent deterministic grammar for common IDL; retain original fallback."""
import hashlib

def install():
    from lark import Lark, __version__
    if __version__ != "0.12.0":
        return
    from rosidl_parser import parser
    original = parser.get_ast_from_idl_string
    grammar = parser.grammar
    # Only the audited installed Humble grammar is eligible. Other ROS versions
    # retain their own parser without modification.
    if hashlib.sha256(grammar.encode()).hexdigest() != '74fbcb06037699e88592c6795c066535dad2b40cf06414551c64416867343f65':
        return
    decimal = 'decimal_literal: DIGIT\n  | "1".."9" DIGIT+'
    assert decimal in grammar
    grammar = grammar.replace(decimal, 'decimal_literal: /(?:0|[1-9][0-9]*)/')
    # These forms require the original ambiguous lexer. They remain supported
    # by the fallback; the deterministic fast path accepts a strict subset.
    grammar = grammar.replace('  | octal_literal\n  | hexadecimal_literal', '')
    grammar = grammar.replace('  | fixed_pt_literal', '')
    try:
        fast = Lark(grammar, start='specification', parser='lalr', maybe_placeholders=False)
    except Exception:
        return
    def parse(text):
        try:
            return fast.parse(text)
        except Exception:
            return original(text)
    parser.get_ast_from_idl_string = parse
