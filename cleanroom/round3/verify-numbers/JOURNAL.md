# Round 3, stage B1 (re-verify the numbers): journal

## Done
- Worktree at /home/user/cleanroom-wt/r3-verify-numbers (detached on claude/cleanroom-run, d46f43ed5).
- Read the round-3 brief, round-2 §1-2, run plan §1-2, both syntheses, check-1 and check-2 journals.

## Next
- Rerun the seven round-1 run_requirements.py from scratch copies (they write into their folders),
  output to reruns/; then every round-2 test script; then compare; then recount the syntheses' lines.

## Decisions taken during the run
- One counter: check-1's count.py, copied unchanged into this folder (code lines = token lines
  minus docstring lines; physical = splitlines). Both columns reported.
- Round-1 and round-2 scripts that write into their own folder run from a copy in the scratchpad,
  so no earlier folder is touched; their outputs are saved under reruns/.
