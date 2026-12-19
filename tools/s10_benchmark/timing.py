"""Check a complete pair log without rounding or pooling different revisions."""
from pathlib import Path
import json
import re
import sys


def read_pair(path, *, require_metrics=False):
    data = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        m = re.fullmatch(r"(candidate|original) (clean|gains) (\d+) ms", line)
        if m:
            side, scenario, value = m.groups()
            if (side, scenario) in data or int(value) <= 0:
                raise ValueError(f"Invalid or duplicate timing in {path}")
            data[side, scenario] = int(value)
    if len(data) != 4:
        raise ValueError(f"Expected four timings in {path}")
    evidence = path.parent / 'evidence' if path.parent == Path('/tmp') else path.parent
    metrics = {key: evidence / key[0] / (key[1]+'.json') for key in data}
    scale = 1
    if require_metrics or any(p.exists() for p in metrics.values()):
        scale = 1_000_000
        for key, p in metrics.items():
            values = json.loads(p.read_text())
            ns = values['elapsed_ns']
            if type(ns) is not int or values['exit_code'] or ns // scale != data[key]:
                raise ValueError(f'Build status or elapsed time mismatch in {p}')
            data[key] = ns
    return data, scale


def report(path):
    data, scale = read_pair(path)
    result = True
    for scenario, limit in (("clean",20), ("gains",10)):
        a = data["original",scenario]
        b = data["candidate",scenario]
        passed = 100*b <= a*limit
        print(f"{path.parent.name} {scenario} {a/scale:.3f} -> {b/scale:.3f} ms, {100*b/a:.3f}% "
              f"(limit {limit}%) {'PASS' if passed else 'MISS'}")
        result &= passed
    return result


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit("Usage: python timing.py /path/to/pair.log ...")
    results = [report(Path(p)) for p in sys.argv[1:]]
    sys.exit(0 if all(results) else 1)
