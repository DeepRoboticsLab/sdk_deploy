"""Check a complete pair log without rounding or pooling different revisions."""
from pathlib import Path
import re
import sys


def report(path):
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
    result = True
    for scenario, limit in (("clean",20), ("gains",10)):
        a = data["original",scenario]
        b = data["candidate",scenario]
        passed = 100*b <= a*limit
        print(f"{path.parent.name} {scenario} {a} -> {b} ms, {100*b/a:.3f}% "
              f"(limit {limit}%) {'PASS' if passed else 'MISS'}")
        result &= passed
    return result


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit("Usage: python timing.py /path/to/pair.log ...")
    results = [report(Path(p)) for p in sys.argv[1:]]
    sys.exit(0 if all(results) else 1)
