import sys,pathlib
def files(folder):
    root=pathlib.Path(folder,'build/drdds')
    return {p.relative_to(root):p for p in root.glob('rosidl_*/drdds/**/*') if p.is_file() and p.suffix!='.so' and '__pycache__' not in p.parts}
a,b=map(files,sys.argv[1:])
print(len(a),len(b),'generated files')
assert a and a.keys()==b.keys(), a.keys() ^ b.keys()
diff=[str(p) for p in a if a[p].read_bytes()!=b[p].read_bytes()]
print('changed:',len(diff),diff[:8])
assert not diff
