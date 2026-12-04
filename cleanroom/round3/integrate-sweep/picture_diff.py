"""One case's plot figures side by side: each figure's items, and today's items the integrated run lacks.

    python cleanroom/round3/integrate-sweep/picture_diff.py <case stem> [integrated|graphics]
"""

import json
import sys
from pathlib import Path

from compare_runs import same_item

HERE = Path(__file__).resolve().parent


def main(name):
    a = json.loads((HERE / "runs" / "today" / f"{name}.json").read_text())["graphics"]
    other = sys.argv[2] if len(sys.argv) > 2 else "integrated"
    b = json.loads((HERE / "runs" / other / f"{name}.json").read_text())["graphics"]
    print("figures today", [len(p) for p in a["plots"]], "integrated", [len(p) for p in b["plots"]])
    pool = [tuple(i) for p in b["plots"] for i in p]
    for k, plot in enumerate(a["plots"]):
        for item in plot:
            hit = next((j for j, o in enumerate(pool) if same_item(tuple(item), o)), None)
            if hit is None:
                print(f"  today figure {k}: missing {item}")
            else:
                pool.pop(hit)
    for item in pool:
        print(f"  integrated only: {item}")


if __name__ == "__main__":
    main(sys.argv[1])
