"""Revised line totals of the clean-room review after round 2.

Code lines, as round 1 (check-1's counter). Round 1's figures come from
cleanroom/SYNTHESIS.md §2.1; every delta is named with the batch report that sets it.
All deltas are estimates unless the batch measured them; the totals are estimates.

Core, middle: round 1's range used reviewer A's own blocks (290) and math objects
(1,000) at the low end, although round 1's decision 11 picked reviewer B's middle
(520 and 1,500). Round 2 confirms that pick, so both ends are built on B's figures
here, and A's linear and mechanical figure (240) is replaced by B's (450).
"""

OUTSIDE = 11_843

ROUND1 = {
    "core": {"hard": (2_070, 3_170), "middle": (2_950, 4_500), "light": (7_000, 8_000)},
    "simulation": {"hard": (430, 430), "middle": (680, 680), "light": (1_400, 1_400)},
    "trajopt": {"hard": (1_880, 1_880), "middle": (2_480, 2_480), "light": (5_820, 5_820)},
    "planners": {"hard": (1_390, 1_390), "middle": (2_380, 2_380), "light": (5_370, 5_370)},
    "control": {"hard": (1_150, 1_150), "middle": (1_900, 1_900), "light": (3_860, 3_860)},
    "graphics": {"hard": (1_350, 1_350), "middle": (1_750, 1_750), "light": (6_500, 6_500)},
}

SPINE = {  # core, at every point
    "canonical boundary and device snapshot (core-1, item 1)": 30,
    "per-tick host entry with a pluggable plant advance (rules-sim, S6)": 15,
    "one rate= hook for the running cost (core-1, item 5)": 20,
    "discretize substeps, each clocked block by its own solver (core-1, 3d)": 8,
}

DELTAS = {
    ("core", "hard"): (
        sum(SPINE.values()) + 150,  # A: invariant and path helpers, none before
        sum(SPINE.values()) + 100,  # B: invariant; its path helpers were counted
    ),
    ("core", "middle"): (
        sum(SPINE.values())
        + 140  # parameters: the shared-part invariant (core-1, 4b), A had no helpers
        + (520 - 290) + (1_500 - 1_000) + 50  # B's blocks and math objects, +50 (core-2, 11)
        + (450 - 240) + 70 + 30  # B's linear+mechanical, ruling-11 subclass, the child class
        + 20 + 40 + 20,  # facades per kind; closed_loop Sum and visible Demux; exact hold
        sum(SPINE.values())
        + 90  # parameters: the invariant over B's helpers
        + 50 + 70 + 30  # math objects, linear subclass, GeneralizedMechanicalSystem child
        + 20 + 40 + 20,  # facades; closed_loop and Demux; exact hold
    ),
    ("simulation", "hard"): (16, 16),  # live options +10 (S10), static branch records +6 (S5)
    ("simulation", "middle"): (-14, -14),  # scipy only -15, port= -15, last_debug +10, S5 +6
    ("trajopt", "hard"): (80, 80),  # single shooting and native Adam (trajopt report)
    ("trajopt", "middle"): (160, 160),  # face, multiple shooting, criterion, ... (trajopt)
    ("planners", "hard"): (25, 25),  # loop engine +20, refuse a finite horizon +5
    ("planners", "middle"): (196, 196),  # loop +20, JAX +110, finite +34, live search +32
    ("control", "hard"): (50, 50),  # control report
    ("control", "middle"): (160, 160),  # control report
    ("graphics", "middle"): (260, 260),  # Plotly line plots, pipelining, Rod, render
}

CONDITIONAL = {"tabular learning, on a yes to the demo": 250, "SAC, if the website keeps it": 260}


def totals():
    out = {}
    for point in ("hard", "middle", "light"):
        lo = hi = 0
        for area, figures in ROUND1.items():
            a, b = figures[point]
            da, db = DELTAS.get((area, point), (0, 0))
            out[(area, point)] = (a + da, b + db)
            lo, hi = lo + a + da, hi + b + db
        out[("six areas", point)] = (lo, hi)
        out[("library", point)] = (lo + OUTSIDE, hi + OUTSIDE)
    return out


if __name__ == "__main__":
    for (area, point), (lo, hi) in totals().items():
        r1 = ROUND1.get(area, {}).get(point)
        print(f"{point:7s} {area:11s} {lo:7,d} - {hi:7,d}   round 1: {r1}")
    print("conditional, middle:", CONDITIONAL)
