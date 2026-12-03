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

- Item 12 (`place`): Ackermann was written (5dd1baed2) because the general solver refuses a
  pole repeated with one input; test_place_repeated.py: the round-1 prototype refuses GRO501's
  own worked exercise (Dorf P11.11, zeta = 1, poles -10, -10; K = [30, 96]). Keep, reason corrected.
- Item 5: R63 (2026-10-23) ruled joint and task impedance two plain classes, deleting a factory
  that merged them; the robotics notes teach them in two subsections. Merge rejected.
- Item 6: IntegralImpedance is the rate-measured PID (was PIDController, 2026-06-30), pyro's
  JointPID used by the GMC714 demo; ruling 9; ROADMAP's one family. Keep.
- Item 7: the display options were built for the UR5 RL-to-Bode showcase (809db6359),
  removed by the maintainer 2026-11-12; `squash` is SAC's (planner sets it). Amended.
- Item 8: the maintainer built method="simulation", several regions and basin= on 2026-11-15
  and folded their demo away on 2026-11-25. Drop confirmed, with the TODO basin row.

## Next
- Items 4 and 14 (test the merge), 10, 11, 13, then 1, 2, 9 write-ups.

## Decisions taken during the run
