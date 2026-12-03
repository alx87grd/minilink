# Synthesis journal

## Done
- Worktree set up; PLAN.md read.
- Read the four area reports on the branch (core A, core B, simulation, trajopt); planners,
  control, graphics and both checks read from the brief.
- Library counted with check-1's counter (`library_lines.txt`); totals per point computed
  (`totals.py`).

- Synthesis drafted: lines per point, shape per area, the two core reviewers, the decisions in
  order (fixes first, then the core, then the cross-area rules, then area by area), what the
  checks refuted, the gaps. Returned in report_markdown (the harness saves it).

## Next
- Nothing: the work is done; the orchestrating session saves SYNTHESIS.md from the result.

## Decisions taken during the run
- Code lines (check-1's counter) are the one unit of the synthesis. The planners report gives
  its spectrum in physical lines; converted per module to code lines (prototype ratio for the
  hard cut, today's for the light trim, between for the middle), marked as synthesis estimates.
- Core totals shown as a range (reviewer A low, reviewer B high) rather than picking one.
- Check corrections applied only where a check measured them (trajopt +36 and +270, control
  +72, core hard cuts +70 for ROADMAP §4.1 gate 1); the out-of-run code (catalog plants,
  skins, `planning/spatial`, `experimental`, `interfaces`, `estimation`, package inits, 11 843
  lines) is held constant at every point.
- Decision order: today's defects first (no cut needed, each moves a number), then the core
  (every other area builds on its compile), then the rules that cut across areas, then each
  area. Within an area, the reviewers' order.
- Where the reviewers' middle collides with a recorded ruling or the roadmap (Plotly, the DP
  engine ladder, `multiple_shooting`), a second middle row is given with a synthesis estimate.
- `planning/spatial` (999 code lines: tracks, scenes, clearance fields) was in no area of the
  plan; reported as a gap, held constant in the totals.
