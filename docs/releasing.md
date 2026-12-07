# Releasing

This checklist covers a release of the Rust crates, the Python package and
the previewer. Nothing in the repository publishes on its own: every step
that uploads something is started by a maintainer.

## What gets released

| Artifact | Where | How |
|---|---|---|
| `motion-bridge` (library) | crates.io | `cargo publish` |
| `motion-bridge-cli` (binary `motion-bridge`) | crates.io | `cargo publish`, after the library |
| `motion-bridge` (Python wheels and sdist) | PyPI | `Python wheels` workflow, publish job |
| CLI archives, wheels and sdist | GitHub release | `Release` workflow, on the version tag |
| Previewer (`web/`) | GitHub Pages | `Deploy previewer` workflow, manual |

`motion-bridge-py` and `motion-bridge-wasm` are not published to
crates.io (`publish = false`).

## One-time setup

- **crates.io:** an API token for the publishing account
  (`cargo login`). The crate names `motion-bridge` and
  `motion-bridge-cli` were free on 2026-12-05.
- **PyPI:** a trusted publisher for this repository, workflow
  `python-wheels.yml` and environment `pypi`, then the repository variable
  `PYPI_PUBLISH_ENABLED` set to `true`. Without both, the publish job is
  skipped. The project name `motion-bridge` was free on 2026-12-05.
- **GitHub Pages:** enable Pages with "GitHub Actions" as the source, if
  the previewer should be hosted.

## Steps

1. **Version.** Set the version in `Cargo.toml` (`workspace.package` and
   the `motion-bridge` entry under `workspace.dependencies`) and in
   `crates/motion-bridge-py/Cargo.toml` and
   `crates/motion-bridge-wasm/Cargo.toml`. Run `cargo update -w` in the
   root and in both binding crates so that the lockfiles follow.
2. **Changelog.** Rename `## [Unreleased]` to `## [X.Y.Z] - YYYY-MM-DD`,
   add a new empty `## [Unreleased]` above it, and update the links at the
   bottom.
3. **Checks.** On a release branch, run the checks from
   [CONTRIBUTING.md](../CONTRIBUTING.md) and the package dry run:

   ```bash
   cargo publish --workspace --dry-run --locked
   ```

   Merge the branch once CI is green.
4. **Tag.** Tag the merge commit and push the tag:

   ```bash
   git tag -a vX.Y.Z -m "motion-bridge X.Y.Z"
   git push origin vX.Y.Z
   ```

   The tag starts two workflows. `Python wheels` builds and tests the
   wheels and the sdist and, if enabled, publishes them to PyPI.
   `Release` builds the CLI for Linux (x86-64, ARM64), macOS (ARM64,
   x86-64) and Windows (x64), waits for the wheels, and creates the GitHub
   release: the archives `motion-bridge-X.Y.Z-<target>.tar.gz` (`.zip` on
   Windows), the wheels, the sdist, `SHA256SUMS.txt`, and the changelog
   section as notes. To try the CLI builds before tagging, start `Release`
   by hand: it builds and runs every archive without creating a release.
5. **crates.io.** Publish the library and then the CLI:

   ```bash
   cargo publish --workspace --locked
   ```

6. **GitHub release.** Check the release that the `Release` workflow
   created. If a build failed, delete the tag, fix the cause and tag again.
7. **Previewer.** Optionally run the `Deploy previewer` workflow.
