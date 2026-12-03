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

- Item 4: test_one_trajectory_feedback.py: TrajectoryFeedback on a constant reference equals
  TimeVaryingFeedback to 1.6e-14 with the end gain held; after="stationary" (and LQRPlanner,
  which always sets K_after) needs a gain past the end on the merged class. Amended.
- Item 14: lqr_gain_schedule built 2026-09-15 for the course notebook's Euler-vs-exact cell
  (dropped 09-17, the import left); the arrays twin of lqr_finite_horizon (2026-10-15 arrays-tier
  decision); LQRPlanner's sweep. Keep at every point.
- Item 13: the maintainer wrote poles(closed_loop, x_bar=hover) into the drone flagship on
  2026-12-03, after round 1 (test_drone_analysis.py): poles is now a hard requirement; the
  prototype also fails to linearize that input-less loop with a y port. modal_analysis and
  linearize_matrices: drops confirmed; the matrix twins are ruling R3 of 2026-10-15.
- Item 11: the 2026-10-15 classical-family rulings R1 and R6 back four classes; R1's grammar
  names e_int_min / e_int_max, so their drop goes to the maintainer with R1 cited.
- Item 10: the robotics notes' vehicle-control chapter is pursuit, Stanley, line of sight. Keep.
- Items 1, 2, 9: histories read (one calling pattern 09-06; z tier dropped 10-17, back R122 and
  R175, root locus and step in z 11-07 with no user; the sensitivity functions 10-10).

## Next
- The report, returned in the result.

## Decisions taken during the run
