"""Join the sealed key with the blind scores: per pair, which side won, and the totals."""

import json
from pathlib import Path

HERE = Path(__file__).parent
key = json.loads((HERE / "sealed" / "key.json").read_text())
scores = json.loads((HERE / "scores.json").read_text())
CRITERIA = ("R5", "TB", "DP", "SIM")

rows = []
totals = {"today": [0, 0, 0, 0], "proposal": [0, 0, 0, 0]}
tally = {"today": 0, "proposal": 0, "tie": 0}
for pair, k in key.items():
    s = scores[pair]
    side_of = {"A": k["A"], "B": k["B"]}
    for letter in "AB":
        for i, v in enumerate(s[letter]):
            totals[side_of[letter]][i] += v
    verdict = s["verdict"]
    winner = "tie" if verdict == "tie" else side_of[verdict.split()[0]]
    strength = "" if verdict == "tie" else verdict.split()[1]
    tally[winner] += 1
    sources = {side: " + ".join(f"{p}:{q}" for p, q in k[side]) for side in ("today", "proposal")}
    today_letter = "A" if k["A"] == "today" else "B"
    prop_letter = "B" if today_letter == "A" else "A"
    rows.append((pair, today_letter, sum(s[today_letter]), sum(s[prop_letter]), winner, strength,
                 sources["proposal"]))

print("pair\ttoday_is\ttoday_sum\tproposal_sum\twinner\tstrength\tproposal_source")
for r in rows:
    print("\t".join(str(c) for c in r))
print()
print("totals by criterion", {s: dict(zip(CRITERIA, v)) for s, v in totals.items()})
print("wins", tally)
