# 3. Pure Rust core, bindings in separate crates

- Status: Accepted
- Date: 2026-12-04

## Context

The project targets three audiences: Rust users, Python users (most motion
researchers) and the browser. Bindings bring their own build tooling and
sometimes `unsafe` code.

## Decision

- The `motion-bridge` crate stays pure Rust, with no foreign function
  interface and no `unsafe` code (`unsafe_code = "deny"` in the workspace
  lints).
- Python and WebAssembly bindings live in their own crates
  (`motion-bridge-py`, `motion-bridge-wasm`) and depend on the core crate.
- The core crate does not depend on Blender, Python or any system library.

## Alternatives considered

- **Feature flags in one crate.** Fewer crates, but every user would compile
  binding code paths and their dependencies, and `unsafe` rules would have to
  be relaxed for the whole crate.
- **Write the core in Python with a Rust accelerator.** Familiar to
  researchers, but it would need a Python runtime and would rule out the
  WebAssembly target.

## Consequences

- The core crate can be audited and fuzzed on its own.
- Binding crates must override the workspace `unsafe_code` lint where their
  macros generate `unsafe` code.
- Releases need to keep the core, Python and WebAssembly versions in step.
