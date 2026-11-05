"""Compare baseline/optimized snapshots and warm timings (stdlib only)."""
import argparse
import json
import math
from pathlib import Path
import re
import statistics


def compare_snapshot(before, after):
    old = before.read_text(encoding="utf-8").splitlines()
    new = after.read_text(encoding="utf-8").splitlines()
    if len(old) != len(new):
        raise AssertionError(f"{before.name}: line count changed {len(old)} -> {len(new)}")
    maximum = 0.0
    for line_number, (first, second) in enumerate(zip(old, new), 1):
        if first == second:
            continue
        a, b = first.split(), second.split()
        if len(a) != len(b):
            raise AssertionError(f"{before.name}:{line_number}: structure changed")
        for x, y in zip(a, b):
            if x == y:
                continue
            try:
                left, right = float(x), float(y)
            except ValueError as error:
                raise AssertionError(f"{before.name}:{line_number}: {x} != {y}") from error
            if not math.isclose(left, right, rel_tol=1e-12, abs_tol=1e-9):
                raise AssertionError(f"{before.name}:{line_number}: {x} != {y}")
            maximum = max(maximum, abs(left - right))
    return {"lines": len(old), "byte_identical": before.read_bytes() == after.read_bytes(),
            "maximum_absolute_difference": maximum}


def read_log(path):
    runs, fixtures = [], {}
    current = dict(reconnectMs=0.0, detectionMs=0.0, searches=0,
                   allocations=0, candidateFits=0, uploadedBytes=0)
    for line in path.read_text(encoding="utf-8").splitlines():
        values = {k: float(v) for k, v in re.findall(r"(\w+)=([0-9.eE+-]+)(?= |$)", line)}
        if line.startswith("[findcircle_timing]"):
            current["reconnectMs"] += values["reconnectMs"]
            current["detectionMs"] += values["totalMs"]
        elif line.startswith("[arc_reconnect_timing]"):
            current["searches"] += int(values["searches"])
            current["allocations"] += int(values.get("allocations", 4 * values["searches"]))
            current["candidateFits"] += int(values.get("candidateFits", 0))
            current["uploadedBytes"] += int(values.get("uploadedBytes", 0))
        elif line.startswith("MEASUREMENT"):
            current.update(workflowMs=values["detectMs"], run=int(values["run"]))
            runs.append(current)
            current = dict(reconnectMs=0.0, detectionMs=0.0, searches=0,
                           allocations=0, candidateFits=0, uploadedBytes=0)
        elif line.startswith("SYNTHETIC"):
            name = re.search(r"name=(\S+)", line).group(1)
            fixtures[name] = values
    if len(runs) < 2:
        raise AssertionError("Need a cold run and at least one warm run")
    return {"runs": runs, "synthetic": fixtures}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("before", type=Path)
    parser.add_argument("after", type=Path)
    args = parser.parse_args()
    result = {"snapshots": {name: compare_snapshot(args.before / name, args.after / name)
                            for name in ("measurement.txt", "synthetic.txt")}}
    result["before"] = read_log(args.before / "benchmark.log")
    result["after"] = read_log(args.after / "benchmark.log")
    rows = []
    for field in ("workflowMs", "detectionMs", "reconnectMs", "searches", "allocations"):
        old = statistics.median(r[field] for r in result["before"]["runs"][1:])
        new = statistics.median(r[field] for r in result["after"]["runs"][1:])
        rows.append(dict(metric=field, before=old, after=new,
                         speedup=old / new if new else None,
                         reduction_percent=(1 - new / old) * 100 if old else 0))
    result["warm_medians"] = rows
    target = args.after.parent / "comparison.json"
    target.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({"snapshots": result["snapshots"], "warm_medians": rows}, indent=2))


if __name__ == "__main__":
    main()
