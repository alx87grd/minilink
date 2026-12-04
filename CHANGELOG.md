# Changelog

What a user must change in their code from one release to the next. Each release has one
entry, written in the same change as the code it describes:

- **Breaking:** each public name or behaviour that changed, as `old` → `new`, with the line to
  write instead; a number that moved (a default, a score) says by how much.
- **Added:** new public names, one line each.
- **Fixed:** defects a user could hit, one line each.

The design behind a change is in its commit message; the contracts are in
[docs/dev/DESIGN.md](docs/dev/DESIGN.md).

## Unreleased (0.4.0)

**Breaking:** one vocabulary across the tools; many public names changed since `0.3.0`, with
no alias. The full list, old → new, was kept in the roadmap up to commit `47102b2a`:
`git show 47102b2a:docs/dev/ROADMAP.md`, section 2, "Breaking changes so far".
