# Contributing

This is a solo project, but it follows the same workflow a team would. The
rules below keep the history easy to read and `main` always releasable.

## Workflow

1. **Open an issue** that describes the change.
2. **Create a branch from `main`** with a prefix that matches the change:

   | Prefix | Use for |
   |---|---|
   | `feat/` | New behaviour |
   | `fix/` | Bug fixes |
   | `refactor/` | Code changes that do not change behaviour |
   | `perf/` | Performance improvements |
   | `test/` | Test-only changes |
   | `docs/` | Documentation |
   | `build/` | Build system, dependencies and tooling |
   | `ci/` | CI workflows |
   | `chore/` | Repository housekeeping |

   Example: `feat/bvh-writer`
3. **Commit in small, focused steps** (see [Commit messages](#commit-messages)).
4. **Rebase on the latest `main`** before opening a pull request:

   ```bash
   git fetch origin
   git rebase origin/main
   ```

5. **Open a pull request** and fill in the template. CI must pass.
6. **Merge with a merge commit** (`git merge --no-ff`, or "Create a merge
   commit" on GitHub). The branch was rebased first, so the history stays
   linear except for one merge commit per branch. Each change can be read,
   and reverted, as one unit.
7. **Delete the branch** after it is merged.

## Commit messages

Commits follow [Conventional Commits](https://www.conventionalcommits.org/):

```text
<type>(<optional scope>): <summary in the imperative mood, lower case, no period>
```

- **Types:** `feat`, `fix`, `refactor`, `perf`, `test`, `docs`, `build`,
  `ci`, `chore`
- **Scopes used in this repository:** `core` (the library crate), `cli`, `py`, `wasm`, `github`
- Keep the summary under 72 characters. Use the body to explain *why* when it
  is not obvious.
- **Code and its tests go in separate commits:** first the `feat` or `fix`
  commit, then a `test` commit with the same scope.

Examples:

```text
feat(core): add axis-angle to quaternion conversion
test(core): cover rotation round trips for random inputs
fix(cli): report a clear error for unsupported input files
```

## Before you push

```bash
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo doc --workspace --no-deps
```

To measure conversion throughput (see
[docs/benchmarks.md](docs/benchmarks.md) for example numbers):

```bash
cargo bench -p motion-bridge
```

To check GLB output with the Khronos glTF Validator, as CI does (needs
Node.js):

```bash
npm ci --prefix tools/gltf-validator
cargo run -p motion-bridge --example sample_files -- target/samples
node tools/gltf-validator/validate.mjs target/samples/*.glb
```

To build and test the Python bindings (needs Python 3.10 or newer):

```bash
cd crates/motion-bridge-py
python -m venv .venv && . .venv/bin/activate   # .venv\Scripts\activate on Windows
pip install maturin numpy pytest mypy
maturin develop --release
pytest
python -m mypy.stubtest motion_bridge._motion_bridge
cargo fmt --check && cargo clippy --all-targets -- -D warnings
```

The bindings are a separate Cargo workspace with their own `Cargo.lock`;
run Cargo commands for them from their directory.

To build and check the browser previewer, install the WebAssembly target
and the `wasm-bindgen` CLI at the version in
`crates/motion-bridge-wasm/Cargo.lock`, then:

```bash
rustup target add wasm32-unknown-unknown
cargo install wasm-bindgen-cli --version 0.2.130
sh scripts/build_web.sh
node web/smoke-test.mjs target/wasm-smoke
python -m http.server --directory web   # then open http://localhost:8000
```

`crates/motion-bridge-wasm` is also its own workspace; its native tests run
with `cargo test` from its directory.

## Test fixtures

Small NumPy files under `crates/motion-bridge/tests/fixtures/numpy` are
written by NumPy itself, so that the reader is checked against the real
format. To regenerate them, install `numpy` and run:

```bash
python scripts/generate_npy_fixtures.py
```

Keep fixtures tiny and never commit real motion data or SMPL model files.

## Definition of done

- [ ] Tests cover the change, in their own `test:` commit
- [ ] Lint, type checks and tests pass locally and in CI
- [ ] Docs are updated if behaviour or setup changed (README, `docs/`, ADRs)
- [ ] `CHANGELOG.md` is updated under **Unreleased**

## Versioning

The project uses [Semantic Versioning](https://semver.org/) and records
changes in [CHANGELOG.md](CHANGELOG.md), following
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/).
Releases follow the checklist in [docs/releasing.md](docs/releasing.md).
