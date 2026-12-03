# Round 2, control and analysis: journal

Batch: cleanroom/SYNTHESIS.md §5.4 "Control and analysis", items 1 to 14 (round-1 area control).

## Done
- Setup: worktree /home/user/cleanroom-wt/r2-control on claude/cleanroom-run (028f20560).

- usage2.py / usage2.txt: names and keywords across every place, jaxnet and pyro included.
- Item 3 (`minimal=`): jaxnet's minirig and trawl analysis notebooks pass `minimal=False` on
  purpose ("the map keeps every mode"); test_minimal_jaxnet.py: today's default crashes on the
  276-state rig (SVD does not converge), minimal=False works, the round-1 prototype drops 129 of
  276 poles. Verdict: rejected (keep the keyword); a defect found in the default.
- History read: the analysis family's one calling pattern (c9372a564, 2026-09-06); minimal=
  (a1ee89548, 2026-09-26); z tier dropped 2026-10-17, slice back R122 (2026-10-25, native
  optimizers' convergence) and R175 (2026-10-29, the loop grammar), root locus and step in z
  2026-11-07; linear-analysis rulings 2026-10-15 (R3: the matrix twins are a ruling).

## Next
- Items 1, 2, 4 to 14: history, users, pyro, tests where a reason is real.

## Decisions taken during the run
