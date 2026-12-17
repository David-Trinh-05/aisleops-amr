"""Summarize 1 s diagnostic windows without treating windows as individual callbacks."""

import argparse
import csv
from collections import defaultdict
import math
from pathlib import Path


def aggregate(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[row["node"], row["callback"]].append(row)
    if not groups:
        raise ValueError("no diagnostic samples")
    for (node, callback), windows in sorted(groups.items()):
        seconds = busy = elapsed = maximum = 0.0
        peak_kib = calls = 0
        for row in windows:
            duration, cpu, total, longest = (float(row[key]) for key in ("window_s", "cpu_pct", "total_us", "max_us"))
            count, rss = int(row["calls"]), int(row["peak_rss_kib"])
            if (not all(math.isfinite(v) for v in (duration, cpu, total, longest)) or duration <= 0
                    or min(cpu, longest, count, rss) < 0 or longest > total or (not count and total)):
                raise ValueError(f"invalid diagnostics for {node}")
            seconds += duration
            busy += duration * cpu
            peak_kib = max(peak_kib, rss)
            calls += count
            elapsed += total
            maximum = max(maximum, longest)
        yield dict(node=node, callback=callback, windows=len(windows), wall_s=round(seconds, 2),
                   mean_cpu_pct=round(busy / seconds, 2), peak_rss_mib=round(peak_kib / 1024, 2),
                   calls=calls, mean_us=round(elapsed / calls, 2) if calls else None,
                   max_us=round(maximum, 2) if calls else None)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", type=Path, nargs="+")
    args = parser.parse_args()
    for path in args.files:
        with path.open(newline="") as stream:
            for result in aggregate(csv.DictReader(stream)):
                print(path.name, result)
