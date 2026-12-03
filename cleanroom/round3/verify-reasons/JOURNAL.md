# Round 3, stage B2 (re-verify the reasons): journal

## Done
- Worktree set up at /home/user/cleanroom-wt/r3-verify-reasons (detached on claude/cleanroom-run).
- Read the round-3 brief, the round-2 plan §1-2, the round-1 plan §1-2, the round-2 synthesis,
  the seven batch reports.
- Re-read the primary sources of every batch: commits (messages and authors), deleted plan and
  review docs from history (compile-once.md at be9a23b0b, core-vision decisions before a7c55ad85,
  rulings session 1 at 24bf65fed, linear-analysis rulings at b9454cbde, consolidation run log at
  09bf4b711, plans-as-policies at 55e68480b, sampled-path.md at c612b7224, R147 at 19f46f0c9),
  DESIGN/RULES/ROADMAP/TODO/KNOWN_ISSUES today, jaxnet (dev), workbench and teaching
  (origin/dev-alex; teaching's local checkout is one commit behind, the style pass e5dbe80),
  the notes (dp-notes, notes-robotique-udes, notes-modelisationetcommande, gro501-guide), pyro.
- test_assignment_ruling.py (+ .txt): the 2026-12-01 ruling's case on today's library.
- ledger.py writes ledger.tsv (one row per round-2 verdict).

## Next
- Nothing: the ledger is pushed and the report returned to the orchestrator.

## Decisions taken during the run
- Teaching read at origin/dev-alex (git grep / git show), since the local checkout is behind by
  the style pass; file names cited are today's names.
- A verdict is "amended" here when its reason is wrong or incomplete even if the verdict itself
  stands; "refuted" only when the verdict cannot stand on the sources.
- Ledger result: 84 rows; 73 confirmed, 11 amended, 0 refuted. Missed real reasons (A): the
  frozen compiled form (the maintainer's ask, measured faster by B1), the parameter descriptors
  (the 2026-12-01 ruling's stated reason). Conveniences called reasons (B): autowire,
  last_debug, criterion=, lqr_gain_schedule's import. Corrections (C): 7. Stronger (S): 4.
