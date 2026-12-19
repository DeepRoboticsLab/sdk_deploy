"""Score one declared series of paired comparisons. Exit 1 for any sponsor miss."""
import argparse
from collections import Counter
import json
from pathlib import Path
import re
import sys

from timing import read_pair

LIMITS = {'clean': (20, 15, 10), 'gains': (10, 2)}


def series(paths, expected):
    if expected < 2 or len(paths) != expected:
        raise ValueError(f'Expected {expected} pairs, received {len(paths)}')
    setup = None
    starts, orders = set(), set()
    totals = Counter()
    for path in paths:
        text = path.read_text(encoding='utf-8')
        header, sep, body = text.partition('Build order: ')
        order = body.splitlines()[0] if body else ''
        if not sep or order not in ('candidate original', 'original candidate'):
            raise ValueError(f'Missing build order in {path}')
        if not re.match(r'^[a-f0-9]{64}  /tmp/s10-build\.patch\n', header):
            raise ValueError(f'Missing patch identity in {path}')
        if setup is not None and header != setup:
            raise ValueError(f'Different patch or environment in {path}')
        setup = header
        data, _ = read_pair(path, require_metrics=True)
        if list(data) != [(side, mode) for side in order.split() for mode in LIMITS]:
            raise ValueError(f'Timing order mismatch in {path}')
        for side in order.split():
            for mode in LIMITS:
                meta = path.parent / side / (mode + '.json')
                start = json.loads(meta.read_text())['start_ns']
                if type(start) is not int or start <= 0 or start in starts:
                    raise ValueError(f'Invalid or duplicate run in {path}')
                starts.add(start)
        orders.add(order)
        for mode, limits in LIMITS.items():
            a, b = data['original', mode], data['candidate', mode]
            flags = []
            for limit in limits:
                passed = 100*b <= limit*a
                totals[mode, limit] += int(passed)
                flags.append(f'{100-limit}% {"PASS" if passed else "MISS"}')
            print(path.parent.name, mode, f'{100*(a-b)/a:.3f}% reduction', *flags)
    if len(orders) != 2:
        raise ValueError('The series needs both build orders')
    for (mode, limit), count in totals.items():
        print(f'{mode} reduction >= {100-limit}% in {count}/{expected}')
    return all(totals[mode, limits[0]] == expected for mode, limits in LIMITS.items())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--expect', type=int, required=True)
    parser.add_argument('logs', type=Path, nargs='+')
    args = parser.parse_args()
    try:
        sys.exit(0 if series(args.logs, args.expect) else 1)
    except (ValueError, KeyError, OSError, TypeError) as exc:
        sys.exit(f'Invalid series evidence. {exc}')
