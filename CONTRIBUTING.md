# Contributing to MechaLab

## Current project stage

MechaLab is in architecture and prototype planning. The first contributions should reduce technical risk and establish small vertical slices. Do not create empty crates simply to match the long-term architecture diagram.

## Branch strategy

- `main` is the protected integration baseline and must remain buildable.
- Work happens on a focused branch created from the latest `main`.
- Use the branch names in [the workstream map](docs/workstreams/README.md).
- One pull request should deliver one coherent capability or decision.
- Do not merge a branch whose API conflicts with an active workstream without resolving the conflict first.

Branch pattern: `work/<workstream-name>`  
Short-lived task pattern: `feat/<issue-number>-<short-name>` or `fix/<issue-number>-<short-name>`.

## Commit messages

Use conventional-style prefixes:

- `feat(scope): ...`
- `fix(scope): ...`
- `docs(scope): ...`
- `test(scope): ...`
- `refactor(scope): ...`
- `build(scope): ...`
- `perf(scope): ...`

Examples:
- `feat(viewport): add orbit camera controls`
- `test(kinematics): verify four-bar closure`
- `docs(plugin): define capability negotiation`

## Pull request requirements

Every PR must contain:
1. Problem and user-visible outcome.
2. Scope and explicit non-goals.
3. Related issue and workstream.
4. Design/API changes and migration impact.
5. Tests performed and results.
6. Performance observations when applicable.
7. Screenshots or a short recording for UI changes.
8. Documentation updates.
9. Known limitations.

Keep PRs focused and reviewable. Prefer small vertical slices over broad refactors.

## Definition of done

- [ ] Builds on the documented Linux toolchain.
- [ ] Formatting and lint checks pass.
- [ ] Relevant unit and integration tests pass.
- [ ] Errors are surfaced with actionable diagnostics.
- [ ] No undocumented API or schema breakage.
- [ ] Docs and examples reflect the actual behavior.
- [ ] Performance impact is measured for hot paths.
- [ ] New dependencies and licenses are reviewed.
- [ ] Feature status is updated only after evidence exists.

## Engineering rules

- Use SI units internally.
- Use stable IDs; never use display names as foreign keys.
- Document coordinate frames and transform direction.
- Do not pass Rust trait objects or Rust-owned containers across a C ABI.
- Do not let plugins mutate project state outside validated host commands.
- Keep CAD kinematics separate from dynamic physics.
- Never claim engineering validation from a visual check alone.
- Record model assumptions, validity ranges, and solver settings.
- Keep the default build free of optional OCCT system dependencies where practical.

## Testing commands

The exact workspace commands will be finalized when the first Rust workspace is committed. Expected baseline checks:

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

Do not add commands for crates that do not exist yet. Keep CI aligned with the real workspace.

## Security and plugin trust

An in-process native plugin executes with the host process's privileges. It is not sandboxed. Untrusted or crash-prone engines must run as external processes with explicit permissions and a versioned IPC contract.
