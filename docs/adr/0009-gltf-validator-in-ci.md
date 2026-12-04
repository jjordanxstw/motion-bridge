# 9. Khronos glTF Validator in CI

- Status: Accepted
- Date: 2026-12-04

## Context

Unit tests read GLB output back with a small parser, but that only checks
what the tests know to look for. The Khronos glTF Validator is the reference
checker for the format. It is distributed in two ways:

- **Release binaries** on GitHub for Linux, macOS and Windows. The latest
  release, 2.0.0-dev.3.10, dates from October 2024.
- **The `gltf-validator` npm package**, the same validator compiled to
  JavaScript, with a JavaScript API but no command-line tool. Its latest
  version is also 2.0.0-dev.3.10, and it has no dependencies.

## Decision

- Use the npm package, pinned to exactly `2.0.0-dev.3.10` in
  `tools/gltf-validator/package.json`, with a committed lockfile that
  records its integrity hash.
- `tools/gltf-validator/validate.mjs` validates each file it is given and
  exits with an error if any file has a validation error or warning.
  Informational messages and hints are printed but allowed.
- A CI job writes sample files with the `sample_files` example (full SMPL
  layout, body-only layout and a single-frame, single-joint clip) and
  validates every GLB file.
- Dependabot watches `tools/gltf-validator` so that new validator versions
  arrive as reviewed pull requests.

## Alternatives considered

- **Release binaries.** No Node.js needed, but CI would have to download an
  archive and check its hash by hand, and Dependabot cannot update it.
- **Validate inside `cargo test`.** Faster feedback, but it would make the
  Rust tests depend on Node.js or a downloaded binary on every platform.

## Consequences

- Contributors need Node.js to run the validator locally (see
  `CONTRIBUTING.md`); the Rust tests do not.
- Warnings fail the build, so the writer must stay free of them, not only
  of errors.
- The only message today is an informational note that the skin is not
  used by a mesh, which is expected ([ADR 0008](0008-glb-writer.md)).
