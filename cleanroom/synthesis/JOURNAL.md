# Synthesis journal

## Done
- Worktree set up; PLAN.md read.
- Read the four area reports on the branch (core A, core B, simulation, trajopt); planners,
  control, graphics and both checks read from the brief.
- Library counted with check-1's counter (`library_lines.txt`); totals per point computed
  (`totals.py`).

## Next
- Draft the synthesis and return it in report_markdown.

## Decisions taken during the run
- Code lines (check-1's counter) are the one unit of the synthesis. The planners report gives
  its spectrum in physical lines; converted per module to code lines (prototype ratio for the
  hard cut, today's for the light trim, between for the middle), marked as synthesis estimates.
- Core totals shown as a range (reviewer A low, reviewer B high) rather than picking one.
- Check corrections applied only where a check measured them (trajopt +36 and +270, control
  +72, core hard cuts +70 for ROADMAP §4.1 gate 1); the out-of-run code (catalog plants,
  skins, `planning/spatial`, `experimental`, `interfaces`, `estimation`, package inits, 11 843
  lines) is held constant at every point.
