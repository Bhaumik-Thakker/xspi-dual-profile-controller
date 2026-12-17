#!/usr/bin/env python3
"""Summarise Verilator code coverage for the RTL only (src/): line, branch and toggle points,
then list every point that was never hit. Usage: cov_report.py build/coverage.dat"""
import collections, re, sys

points = []
for raw in open(sys.argv[1], encoding="latin-1"):
    m = re.match(r"C '(.*)' (\d+)", raw.strip())
    if not m:
        continue
    fields = dict(kv.split("\x02", 1) for kv in m.group(1).split("\x01") if "\x02" in kv)
    if "/src/" not in "/" + fields.get("f", ""):
        continue
    kind = fields.get("page", "?").split("/")[0].replace("v_", "")
    points.append((fields["f"].split("/")[-1], kind, int(fields.get("l", 0)), fields.get("o", ""), int(m.group(2))))

total, hit = collections.Counter(), collections.Counter()
for f, kind, _, _, count in points:
    total[f, kind] += 1
    hit[f, kind] += count > 0
print(f"{'file':22s} {'kind':8s} {'hit':>11s}")
for key in sorted(total):
    print(f"{key[0]:22s} {key[1]:8s} {hit[key]:5d}/{total[key]:<5d} {100.0 * hit[key] / total[key]:5.1f}%")
print("\nnever hit:")
for f, kind, line, what, count in sorted(points):
    if count == 0:
        print(f"  {f}:{line} {kind} {what}")
