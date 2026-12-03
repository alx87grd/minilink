"""The library's code lines today and at each point of the spectrum, from the area reports.

    python cleanroom/synthesis/totals.py

Today's numbers are measured with check-1's counter (``cleanroom/check-1/count.py``, code lines:
no blank, comment or docstring line); see ``library_lines.txt``. The points are the reviewers'
figures in code lines, with the checks' corrections applied where a check measured one:

- core: the two reviewers' figures side by side (A low, B high), each hard cut raised by about
  70 lines for ROADMAP §4.1 gate 1 (compile probes, the forgotten ``super().__init__()`` guard),
  which check-1 places in every point;
- trajectory optimization: +36 on the minimum and the middle (``judge.py`` grew after the count,
  check-1); +270 on the light trim (the one-body saving is 250 to 370, not 570, check-1);
- the other planners: the report's spectrum is in physical lines; converted here to code lines
  per module (the prototype's ratio for the hard cut, today's for the light trim, between them
  for the middle). Synthesis estimates, marked so in the report;
- control: +72 on the hard cut (the prototype's 724 leaves out its ``__init__``, check-2);
- graphics: as reported (the 4-line prototype drift is inside the estimate).
"""

TODAY = {"core": 11219, "simulation": 2072, "trajopt": 7665, "planners": 6079,
         "control": 4217, "graphics": 7306}
OUTSIDE = {"catalog plants": 6369, "graphics catalog skins": 1934, "planning/spatial": 999,
           "experimental": 1704, "interfaces": 221, "estimation": 206,
           "package __init__ and catalog index": 410}
LIBRARY = 50401

# planners: physical-line estimates per module converted to code lines
PLANNERS = {  # module: (hard, middle, light) in code lines
    "value iteration": (374, 650, 1690),
    "LQR planner": (69, 105, 175),
    "search": (190, 470, 1120),
    "MPPI": (214, 280, 360),
    "MPC block": (167, 270, 430),
    "learning": (380, 600, 1590),
}
planners = [sum(v[i] for v in PLANNERS.values()) for i in range(3)]

POINTS = {  # area: ((hard_low, hard_high), (middle_low, middle_high), (light_low, light_high))
    "core": ((2000 + 70, 3100 + 70), (2950, 4500), (7000, 8000)),
    "simulation": ((430, 430), (680, 680), (1400, 1400)),
    "trajopt": ((1840 + 36, 1840 + 36), (2440 + 36, 2440 + 36), (5550 + 270, 5550 + 270)),
    "planners": ((planners[0],) * 2, (planners[1],) * 2, (planners[2],) * 2),
    "control": ((1075 + 72,) * 2, (1900, 1900), (3860, 3860)),
    "graphics": ((1350, 1350), (1750, 1750), (6500, 6500)),
}

outside = sum(OUTSIDE.values())
assert sum(TODAY.values()) + outside == LIBRARY, (sum(TODAY.values()) + outside, LIBRARY)

print(f"{'area':12} {'today':>7} {'hard':>13} {'middle':>13} {'light':>13}")
for area, today in TODAY.items():
    cells = [f"{lo:>6}-{hi:<6}" if lo != hi else f"{lo:>13}" for lo, hi in POINTS[area]]
    print(f"{area:12} {today:>7} " + " ".join(cells))
areas_today = sum(TODAY.values())
for name, k in (("areas", None),):
    row = []
    for i in range(3):
        lo = sum(POINTS[a][i][0] for a in POINTS)
        hi = sum(POINTS[a][i][1] for a in POINTS)
        row.append((lo, hi))
    print(f"{'six areas':12} {areas_today:>7} " + " ".join(f"{lo:>6}-{hi:<6}" for lo, hi in row))
    print(f"{'outside run':12} {outside:>7}   (held constant)")
    print(f"{'library':12} {LIBRARY:>7} " + " ".join(f"{lo + outside:>6}-{hi + outside:<6}" for lo, hi in row))
    print("share of the six areas: " + ", ".join(f"{lo / areas_today:.0%}-{hi / areas_today:.0%}" for lo, hi in row))
print("planners per module (code):", PLANNERS, "totals", planners)
