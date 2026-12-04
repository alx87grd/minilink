"""The library at each point of the spectrum, restated on today's tree after round 3.

    python cleanroom/round3/final/totals_r3.py > cleanroom/round3/final/totals_r3.txt

Every figure is code lines (check-1's counter, ``cleanroom/check-1/count.py``) and carries its
mark: R recounted, M measured (a prototype's or a kept set's lines, counted), E estimate, A
arithmetic over the others. Each delta names its source.

How the round-2 area estimates are restated:

- Round 2's six-area figures (``cleanroom/round2/synthesis/totals_r2.txt``, E) are prototype
  counts as written plus reviewers' estimates. Stage E found the prototypes are not at the
  library's width: formatted at 88 columns, each round-1 prototype grows by its own factor
  (``cleanroom/round3/readability/prototype_lines_formatted.txt``, R). The lower end of each
  range keeps the figure as written; the upper end applies the area's factor (core: A's factor
  on A's low end, B's on B's high end) and a RULES section 5 pass of 5 to 10 percent (stage E,
  E). The light trim is today's code, already formatted: no factor.
- The outside row is no longer held constant: stage A1 (the workspace scene, estimation, the
  Gymnasium bridge, the C export) and stage A2 (the catalog plants and skins) give each point.
- Round-3 additions: the fixes stage D1 and D2 name and the small amendments of C2 and C3
  (about 100 lines, E); the wiring layer, carried apart because its rewrite is unmeasured
  (0 if rewritten at round 2's size, +1,389 if today's 1,689-line layer is kept: R, C1).
"""

TODAY = 49_086  # R, stage B1 (recount_lines.txt)
TODAY_SIX = 38_558  # R, stage B1
TODAY_OUTSIDE = {  # R, stage B1
    "catalog plants": 6_458,
    "catalog skins": 1_800,
    "planning/spatial": 999,
    "estimation": 206,
    "interfaces": 221,
    "experimental (c_export, outside the wheel)": 433,
    "package __init__ files": 411,
}

# Round 2 (E): (hard low, hard high), (middle low, middle high), (light low, light high)
ROUND2 = {
    "core": ((2_293, 3_343), (4_333, 4_893), (7_000, 8_000)),
    "simulation": ((446, 446), (666, 666), (1_400, 1_400)),
    "trajopt": ((1_960, 1_960), (2_640, 2_640), (5_820, 5_820)),
    "planners": ((1_415, 1_415), (2_576, 2_576), (5_370, 5_370)),
    "control": ((1_200, 1_200), (2_060, 2_060), (3_860, 3_860)),
    "graphics": ((1_350, 1_350), (2_010, 2_010), (6_500, 6_500)),
}

# Stage E (R): each round-1 prototype at 88 columns over as written
FACTOR = {
    "core": (1_147 / 969, 1_162 / 1_039),  # A on the low end, B on the high end
    "simulation": (426 / 416, 426 / 416),
    "trajopt": (1_016 / 771, 1_016 / 771),
    "planners": (986 / 986, 986 / 986),
    "control": (796 / 796, 796 / 796),
    "graphics": (1_466 / 978, 1_466 / 978),
}
STYLE = (1.05, 1.10)  # E, stage E: a RULES section 5 pass beyond the formatter

# Outside the six areas, per point (stages A1 and A2); (low, high)
OUTSIDE = {
    "hard": {
        "catalog plants and skins (A2, kept 4,393 M, trimmed E)": (4_150, 4_250),
        "spatial 245, estimation 110, Gym 90, C export 0 (A1, E)": (445, 445),
        "package __init__ files (held, R)": (411, 411),
    },
    "middle": {
        "catalog plants and skins (A2, kept 6,240 M, trimmed E)": (5_800, 6_000),
        "spatial 325, estimation 135 (M), Gym 100, C export 0 (A1)": (560, 560),
        "package __init__ files (held, R)": (411, 411),
    },
    "light": {
        "catalog plants and skins (A2, all kept, trimmed E)": (7_600, 7_900),
        "spatial 840, estimation 190, Gym 151 (M), C export 433 (A1)": (1_614, 1_614),
        "package __init__ files (held, R)": (411, 411),
    },
}

FIXES = (
    100  # E: D1's ten fixes (about 65), D2's four (about 30), C2's reference port (6)
)
WIRING = (
    0,
    1_689 - 300,
)  # R (C1): today's layer against round 2's assumed 300 at the middle
OPTIONAL_MIDDLE = {"tabular learning, on a yes": 250, "SAC, if kept": 260}  # E, round 2


def six_areas(point):
    """``(as written low, as written high, formatted and styled low, high)`` of the six areas."""
    i = {"hard": 0, "middle": 1, "light": 2}[point]
    low = sum(ROUND2[a][i][0] for a in ROUND2)
    high = sum(ROUND2[a][i][1] for a in ROUND2)
    if point == "light":
        return low, high, low, high
    fmt_low = sum(ROUND2[a][i][0] * FACTOR[a][0] for a in ROUND2)
    fmt_high = sum(ROUND2[a][i][1] * FACTOR[a][1] for a in ROUND2)
    return low, high, fmt_low * STYLE[0], fmt_high * STYLE[1]


def main():
    outside_today = sum(TODAY_OUTSIDE.values())
    assert outside_today + TODAY_SIX == TODAY
    print(
        f"today: library {TODAY:,} (R); six areas {TODAY_SIX:,}; outside {outside_today:,}"
    )
    print("today in the wheel (experimental excluded):", f"{TODAY - 433:,}")
    print()
    for a in ROUND2:
        f = FACTOR[a]
        print(f"factor at 88 columns, {a:<10} {f[0]:.3f} - {f[1]:.3f}")
    print()
    for point in ("hard", "middle", "light"):
        lo, hi, flo, fhi = six_areas(point)
        out_lo = sum(v[0] for v in OUTSIDE[point].values())
        out_hi = sum(v[1] for v in OUTSIDE[point].values())
        fixes = 0 if point == "light" else FIXES
        wiring = (0, 0) if point == "light" else WIRING
        print(f"== {point}")
        print(
            f"  six areas, as written (round 2, E)          {lo:>7,.0f} - {hi:>7,.0f}"
        )
        print(
            f"  six areas, at 88 columns and styled (E)     {flo:>7,.0f} - {fhi:>7,.0f}"
        )
        for name, (a, b) in OUTSIDE[point].items():
            print(f"  outside: {name:<56} {a:>6,} - {b:>6,}")
        print(
            f"  outside, all                                {out_lo:>7,} - {out_hi:>7,}"
        )
        print(f"  round-3 fixes (E)                           {fixes:>7,}")
        print(
            f"  wiring layer kept as today (R, C1)          {wiring[0]:>7,} - {wiring[1]:>7,}"
        )
        lib_written = (lo + out_lo + fixes, hi + out_hi + fixes)
        lib_styled = (flo + out_lo + fixes, fhi + out_hi + fixes + wiring[1])
        print(
            f"  library, as written, wiring rewritten (A)   {lib_written[0]:>7,.0f} - {lib_written[1]:>7,.0f}"
        )
        print(
            f"  library, house form, wiring either way (A)  {lib_styled[0]:>7,.0f} - {lib_styled[1]:>7,.0f}"
        )
        share = (lib_styled[0] / TODAY, lib_styled[1] / TODAY)
        print(
            f"  share of today (house form)                 {share[0]:>7.0%} - {share[1]:>7.0%}"
        )
        if point == "middle":
            print(f"  optional at the middle (E): {OPTIONAL_MIDDLE}")
        print()
    # Round 2's library figures restated on today's tree (B1): the outside row held at 10,528
    print(
        "round 2 restated by B1 (outside held at 10,528): hard 19,192-20,242; "
        "middle 24,813-25,373; light 40,478-41,478"
    )
    # The measured anchor: the integrated package, formatted, against the code it replaces
    rewritten_88 = (
        6_944 - 340 - 1_708
    )  # R (integrated_lines.txt): without activation, graphics
    replaced = 3_998 + 1_563 + 840 + 6_600  # R, C1; C2 (about 380 of the 6,600 E)
    print(
        f"anchor: integrated package at 88, without activation and graphics: {rewritten_88:,} (R)"
        f" for {replaced:,} of today's (R/E): {rewritten_88 / replaced:.0%}"
    )


if __name__ == "__main__":
    main()
