# Round 3, stage B1 (re-verify the numbers): journal

## Done
- Worktree at /home/user/cleanroom-wt/r3-verify-numbers (detached on claude/cleanroom-run, d46f43ed5).
- Read the round-3 brief, round-2 §1-2, run plan §1-2, both syntheses, check-1 and check-2 journals.

- recount_lines.py / recount_lines.txt: every line figure of both syntheses naming today's code or a
  prototype. Six areas unchanged (38,558); library 49,086 (was 50,401): experimental 1,704 -> 433,
  plants 6,369 -> 6,458, skins 1,934 -> 1,800, inits 410 -> 411. Outside 11,843 -> 10,528.
- totals.py and totals_r2.py rerun: identical to their stored outputs (arithmetic holds).
- Round-1 reruns: core-a 33/34 rows identical (only wall time differs); core-b 21/21 PASS, same as
  check-1; simulation comparison byte-identical to results.txt; trajopt every JSON row identical
  (times dropped). Control running.
- Round-2 batch running (run_round2.sh): core-1, core-2, rules-sim numbers identical so far; times move.
- planners_adapted.py: round 1's planners runner fails on today's examples (lap renamed traj_plant,
  drone_learns_to_fly.py renamed _with_PPO and keeps no traj); the wrapper patches only those.

- Control rerun: 55 rows identical. Graphics rerun (mirror tree): five JSONs identical, times dropped;
  Meshcat 98.0/11.2 commands and 20.03/2.17 kB a frame reproduced.
- Round-2 batch: every number identical; only times move (see reruns/round2/). Meshcat rig timings
  moved: today 35.0, unpipelined 94.3, pipelined 34.0, general packer 42.2 ms (was 65.7/131.4/54.5/47.7).
- verify_claims.py: swing-up 100 its, defect 0.0016, success False; maxiter 500: 179 its, J 9.97349.
  Open-loop score 41.2213 (None, 0.2), 42.1973 (0.05), 42.2003 (0.01, 0.002).
- planners: committed runner fails on racecar_kinematic_mppi (KeyError 'lap') and drone (file gone);
  adapted runner: the seven cases equal check-2's rerun; drone today == proto (RL not prototyped).

## Next
- Round-2 planners scripts (running), MPPI seeds 1-7 (running); then riccati_freeze, vi_time,
  measure_players; repeat the short timing scripts 3x on a quiet machine.
- Ledger (ledger.tsv) and report.

## Decisions taken during the run
- One counter: check-1's count.py, copied unchanged into this folder (code lines = token lines
  minus docstring lines; physical = splitlines). Both columns reported.
- Round-1 and round-2 scripts that write into their own folder run from a copy in the scratchpad,
  so no earlier folder is touched; their outputs are saved under reruns/.
- Runners that resolve ROOT from their own path (simulation, planners) run in place; they write
  only to an env-given scratch folder. graphics runs from a mirror tree (symlinks + a copy).
- Where an example changed after round 1 so that a runner cannot run it, the runner is run
  as committed (to record the break) and through a thin adapter (to get the numbers).
