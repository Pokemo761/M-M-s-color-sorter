#!/usr/bin/env python3
"""Build the colour table for color_classify.h from YOUR sensor readings.

Usage:
    python tools/make_color_table.py data/color_samples

Put one text file per colour in that folder: red.txt, orange.txt, yellow.txt,
green.txt, blue.txt, brown.txt and empty.txt (the empty pocket).
Each file holds the serial lines the firmware prints, e.g.
    MEAS C=455 R=115 G=170 B=157
Use at least 3 DIFFERENT candies per colour (2-3 lines each is enough).

The script prints:
  * the COL_REF[] block to paste into color_classify.h
  * the distance between every pair of colours, and a warning for pairs that are
    too close to tell apart reliably.
"""
import re
import sys
from itertools import combinations
from pathlib import Path

ORDER = ["red", "orange", "yellow", "green", "blue", "brown", "empty"]  # = color_t enum order
LINE = re.compile(r"C=(\d+)\s+R=(\d+)\s+G=(\d+)\s+B=(\d+)")
MIN_GOOD = 0.015      # centres closer than this are risky
MAX_SPREAD = 0.010    # a colour whose own samples spread wider than this is suspicious


def ratios(path):
    out = []
    for m in LINE.finditer(Path(path).read_text()):
        c, r, g, b = map(int, m.groups())
        if c > 0:
            out.append((r / c, g / c, b / c))
    return out


def main(folder):
    folder = Path(folder)
    centre, spread = {}, {}
    for name in ORDER:
        f = folder / f"{name}.txt"
        if not f.exists():
            sys.exit(f"missing {f}")
        rows = ratios(f)
        if not rows:
            sys.exit(f"no MEAS lines in {f}")
        centre[name] = tuple(sum(v[i] for v in rows) / len(rows) for i in range(3))
        spread[name] = max(
            max(abs(v[i] - centre[name][i]) for i in range(3)) for v in rows)

    print("/* paste into color_classify.h, order must match the color_t enum */")
    print("static const col_ref_t COL_REF[7] = {")
    for name in ORDER:
        r, g, b = centre[name]
        print(f"    {{ {r:.3f}f, {g:.3f}f, {b:.3f}f }},   /* {name} */")
    print("};\n")

    print("distance between colour centres (bigger is better):")
    bad = False
    for a, b in combinations(ORDER, 2):
        d = sum((centre[a][i] - centre[b][i]) ** 2 for i in range(3)) ** 0.5
        flag = "   <-- TOO CLOSE" if d < MIN_GOOD else ""
        bad |= bool(flag)
        print(f"  {a:>6} - {b:<6} {d:.3f}{flag}")
    print()
    for name in ORDER:
        if spread[name] > MAX_SPREAD:
            print(f"warning: {name} samples vary by {spread[name]:.3f}; re-measure or add more candies")
            bad = True
    print("Some colours are too close: darken the pocket/hood, fix the sensor distance, or "
          "re-measure." if bad else "All colours are well separated.")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "data/color_samples")
