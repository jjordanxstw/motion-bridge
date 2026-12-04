# 6. Built-in NumPy reader

- Status: Accepted
- Date: 2026-12-04

## Context

Text-to-motion tools save their output with NumPy: `.npy` files hold one
array and `.npz` files are ZIP archives of several named arrays. The core
crate has to read both, while staying pure Rust (ADR 0003), building on the
minimum supported Rust version (1.85) and, later, compiling to WebAssembly.

The `npyz` crate was the first candidate. Its `npz` feature depends on an
old `zip` release with all compression methods enabled, which pulls in the
C libraries for bzip2 and zstd. That dependency tree also fails to build on
Rust 1.85.

## Decision

- Parse `.npy` files with a small reader in `motion_bridge::npy`. It
  supports format versions 1 to 3, booleans, integers and floats in either
  byte order, any number of dimensions, and Fortran order. Elements are
  converted to `f64`.
- Open `.npz` archives with the `zip` crate, with default features off and
  only the pure-Rust `zlib-rs` deflate backend enabled. NumPy writes
  archives that are either stored or deflated, so no other method is
  needed.
- Check the reader against files written by NumPy itself. They are produced
  by `scripts/generate_npy_fixtures.py` and committed; they are a few
  hundred bytes each.

## Alternatives considered

- **npyz with the `npz` feature.** Feature-complete, but brings C code and
  breaks the MSRV build.
- **npyz for `.npy` plus `zip` for archives.** Avoids the C code, but npyz
  still pulls in a parser generator to read a header with three fields.
- **A hand-written ZIP reader.** Fewer dependencies, but NumPy writes ZIP64
  records and archives can be deflated, so it would repeat much of the
  `zip` crate.

## Consequences

- The NumPy reader is about 600 lines, with documentation, that this
  project must maintain and test, including malformed headers and arbitrary
  input.
- Structured arrays, strings and Python objects are rejected with a clear
  error. Motion data never needs them, and other arrays in the same archive
  can still be read.
- The `zip` crate is pinned to a release that supports Rust 1.85. Its
  newer versions require a newer compiler.
