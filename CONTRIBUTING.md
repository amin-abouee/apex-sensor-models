# Contributing to apex-sensor-models

apex-sensor-models holds sensor-side math for robotics and SLAM: 12 camera projection models, IMU
preintegration, bias and factory-calibration rectification, and LiDAR point-cloud math (moments, plane
and edge features, voxel maps, closed-form registration). It has no dependency on an optimizer. It was
split out of the [apex-solver](https://github.com/amin-abouee/apex-solver) repository with its full history
(including the earlier `apex-camera-models` crate).

By taking part you agree to the [Code of Conduct](CODE_OF_CONDUCT.md). Report security problems
privately, as described in [SECURITY.md](SECURITY.md), not in a public issue.

## Quick start

```bash
cargo fmt --all -- --check
./scripts/check-conventions.sh
cargo clippy --all-targets --all-features -- -D warnings
cargo test --all-features --release
```

- Tests run under `[profile.test] inherits = "release"`; debug-only checks (`debug_assert!`, overflow)
  are **not** exercised by `cargo test`, use `cargo check`/`cargo run` for those paths.
- MSRV is 1.95 (enforced by the `msrv` CI job). Avoid newer std APIs.
- `apex-manifolds` comes from crates.io. For local work against an unreleased version, create a
  gitignored `.cargo/config.toml` with a `[patch.crates-io]` entry pointing `apex-manifolds` at your
  local checkout.

## Code rules (CI enforces all of them)

- `unsafe_code = "forbid"`. No new `unsafe` without discussion.
- No `unwrap()`, `expect()`, `panic!` or lint suppression (`#[allow]`, `#[expect]`, `#![allow]`) in
  library code, tests and doc examples. `scripts/check-conventions.sh` greps for them and clippy denies
  them. Fix the finding instead of silencing it.
- No `println!`/`eprintln!`; log through `tracing`.
- Errors are typed and layered: a module returns its own error type, converts upward with `?`/`#[from]`
  and keeps causes as `source()`. Enums that may grow are `#[non_exhaustive]`.
- Manifold derivatives come from `apex-manifolds` (`act`, `compose`, `log`, `right_plus`, ...); do not
  re-derive Jacobian blocks by hand.
- Numerical changes need a regression test with golden values or a finite-difference check at a
  perturbed point, not just thresholds. Never assert on wall-clock time. A flaky test is fixed, not retried.

## Features

| Feature | Default | Pulls in |
|---|:---:|---|
| `json` | off | `serde`, `serde_json`: `ImuRectification::parse` for Aria `calib_json` |

## Collaboration workflow

1. **Discuss first** for anything larger than a bug fix: open an issue with the problem and approach.
2. **Branch** from `main`: `feature/<topic>`, `fix/<topic>`, `docs/<topic>` or `chore/<topic>`.
3. **One concern per pull request**, surgical diffs, no unrelated refactors or formatting churn.
4. **Commit messages** are one line, `<type>: <description>`, type one of `feat`, `fix`, `perf`, `refactor`,
   `docs`, `test`, `chore`, `ci`. release-plz builds changelogs from them.
5. **Open the PR against `main`** using the template; state whether it is breaking.
6. **Review.** The code owner reviews every PR; one approval and green CI are required.
7. **Downstream crates.** A public API change lists the affected consumers (apex-solver, apex-io, apex-cv,
   apex-slam, apex-calibration) in the PR description and `CHANGELOG.md`.

## Pull requests

- Breaking changes go in `CHANGELOG.md` under `[Unreleased]` with a migration snippet.
- Update the docs you touch: rustdoc, README and the cookbook (`doc/cookbook`).
- CI must pass on Linux, macOS and Windows: fmt, conventions, clippy (`-D warnings`), tests, the MSRV
  build, `cargo audit` and `cargo deny`.
- Run every CI check locally on the final tree before pushing:

  ```bash
  cargo fmt --all -- --check
  ./scripts/check-conventions.sh
  cargo check --all-targets --all-features
  cargo clippy --all-targets --all-features -- -D warnings
  cargo clippy --all-targets --no-default-features -- -D warnings
  cargo test --all-features --release
  CARGO_TARGET_DIR=target/msrv cargo +1.95 check --all-targets --all-features
  cargo audit && cargo deny check      # when dependencies changed
  mdbook build doc/cookbook            # when the cookbook changed
  ```

## License

Contributions are licensed under the Apache License, Version 2.0 (see [LICENSE](LICENSE)).
