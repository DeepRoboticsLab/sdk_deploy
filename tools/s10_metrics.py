"""Per-invocation child CPU and optional Linux cgroup v2 counters."""
from pathlib import Path
import resource
import time


def counters():
    usage = resource.getrusage(resource.RUSAGE_CHILDREN)
    values = {key: getattr(usage, "ru_" + key) for key in
              ("utime", "stime", "majflt", "minflt", "nvcsw", "nivcsw", "inblock", "oublock")}
    group = Path("/sys/fs/cgroup")
    for kind in ("cpu", "io", "memory"):
        try:
            for line in (group / (kind + ".pressure")).read_text().splitlines():
                label = line.split()[0]
                values[f"{kind}_{label}_us"] = int(line.split("total=")[-1])
        except (OSError, ValueError):
            pass
    try:
        for line in (group / "cpu.stat").read_text().splitlines():
            key, value = line.split()
            if key in ("nr_throttled", "throttled_usec"):
                values[key] = int(value)
    except (OSError, ValueError):
        pass
    return values


def delta(before, started, duration):
    after = counters()
    result = {k: after[k] - v for k, v in before.items() if k in after and after[k] >= v}
    result["started_unix"] = started
    result["cpu_seconds"] = result["utime"] + result["stime"]
    result["average_cores"] = result["cpu_seconds"] / duration
    return result
