"""Time the complete build process, including installation, in a fresh subprocess."""
import json
from pathlib import Path
import resource
import subprocess
import sys
import time


def counters():
    root = Path('/sys/fs/cgroup')
    values = {}
    for name in ('cpu.stat', 'memory.events'):
        for line in (root / name).read_text().splitlines():
            key, value = line.split()
            values[key] = int(value)
    for kind in ('cpu', 'memory', 'io'):
        pressure = root / (kind + '.pressure')
        if pressure.is_file():
            for line in pressure.read_text().splitlines():
                scope = line.split()[0]
                values[f'{kind}_{scope}_us'] = int(line.split('total=')[1])
    values['read_bytes'] = sum(int(field[7:]) for field in
                               (root / 'io.stat').read_text().split() if field.startswith('rbytes='))
    return values


if __name__ == '__main__':
    prefix = Path(sys.argv[1])
    before = counters()
    with prefix.with_suffix('.log').open('wb') as log:
        epoch = time.time_ns()
        start = time.monotonic_ns()
        result = subprocess.run(sys.argv[2:], stdout=log, stderr=subprocess.STDOUT)
        elapsed = time.monotonic_ns() - start
    usage = resource.getrusage(resource.RUSAGE_CHILDREN)
    metrics = {k: v - before[k] for k, v in counters().items()}
    metrics.update(start_ns=epoch, elapsed_ns=elapsed, user_s=usage.ru_utime,
                   system_s=usage.ru_stime, major_faults=usage.ru_majflt,
                   exit_code=result.returncode)
    prefix.with_suffix('.json').write_text(json.dumps(metrics, indent=2) + '\n')
    print(epoch, elapsed // 1_000_000)
    sys.exit(result.returncode)
