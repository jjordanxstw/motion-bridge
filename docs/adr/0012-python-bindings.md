# 12. Python bindings

- Status: Accepted
- Date: 2026-12-05

## Context

Most text-to-motion research code is Python, and its output lives in NumPy
arrays before it is ever saved. Phase 4 makes motion-bridge usable from
there without a subprocess: arrays in, clips out, BVH and GLB files saved
directly. ADR 0003 already decided that bindings live in their own crates
on top of the pure-Rust core.

Constraints:

- One wheel should serve as many Python versions as possible.
- The core crates' CI, MSRV check and `cargo test --workspace` must keep
  working without a Python installation.
- The API should feel like Python (keyword arguments, NumPy arrays,
  exceptions) while mapping one to one onto the Rust API.

## Decision

- **Tooling.** `crates/motion-bridge-py` uses PyO3 0.30 and maturin. The
  wheel targets the stable ABI (`abi3-py310`), so one wheel per platform
  works on CPython 3.10 and newer. PyO3 links an extension module without
  `libpython` because maturin sets `PYO3_BUILD_EXTENSION_MODULE`; no Cargo
  feature is needed.
- **Separate workspace.** The crate is excluded from the root workspace and
  has its own `Cargo.lock`. Building it needs Python headers and, on macOS,
  special linker settings; keeping it out of the root workspace means the
  core CI never needs them. It declares the same MSRV, 1.85, which PyO3
  0.30 also requires, and the same lints (`clippy::all` and
  `clippy::pedantic`) except `needless_pass_by_value`, because PyO3 extracts
  function arguments by value. Its own CI job runs rustfmt and Clippy.
- **Package layout.** A mixed maturin project: the extension module
  `motion_bridge._motion_bridge` and a small pure-Python package
  `motion_bridge` that re-exports it, with type stubs (`.pyi`) and a
  `py.typed` marker. The distribution is named `motion-bridge`.
- **API.**
  - `read_smpl(path, ...)`, `from_smpl(poses, trans, ...)`,
    `read_joints(path, ...)` and `from_joints(positions, ...)` return a
    `Clip`. Options are keyword-only and use the CLI's spellings
    (`layout="body22"`, `up="z"`, `twist="minimal"`, ...).
  - `Clip` exposes `fps`, `frame_count`, `joint_names`, `skeleton`,
    `root_translations` `(frames, 3)`, `rotations` `(frames, joints, 4)`,
    `joint_positions()` `(frames, joints, 3)` and, for clips made from
    positions, `position_error`. It writes with `to_bvh`, `save_bvh`,
    `to_glb`, `save_glb` and `save` (by extension), and renames with
    `rename_joints("mixamo" | "unreal" | dict)`.
  - `Skeleton` wraps skeleton JSON and the default SMPL skeletons.
  - Quaternions are `(x, y, z, w)`, the order of glam, glTF and SciPy's
    `Rotation.from_quat`.
- **Arrays.** Inputs accept any array-like of numbers (`float32`, integer
  arrays, nested lists); they are converted to `float64` and copied. Outputs
  are new `float64` arrays. Clips are small, so copies cost little and keep
  ownership simple.
- **Errors.** I/O failures raise the matching `OSError` subclass, such as
  `FileNotFoundError`; everything else raises `ValueError` with the core's
  message.
- **Threads.** Conversions release the GIL. Classes are immutable, and the
  module declares that it supports free-threaded Python.
- **Checks.** pytest tests, `mypy.stubtest` to keep the stubs in line with
  the module, and `mypy --strict` over the package and tests.
- **Distribution.** A wheel workflow (maturin-action) builds wheels and an
  sdist only on version tags and manual runs. The PyPI job uses trusted
  publishing but is disabled; enabling it is a maintainer decision.

## Alternatives considered

- **A C ABI with cffi or ctypes.** No PyO3 dependency, but every type would
  need manual marshalling and memory management on both sides.
- **One wheel per Python version.** Allows newer CPython APIs, but
  multiplies build time and artifacts for no feature this module needs.
- **Zero-copy array views.** Avoids copies, but ties the lifetime of NumPy
  arrays to Rust data and complicates the API for clips that are a few
  megabytes at most.
- **A workspace member.** Simpler layout, but `cargo test --workspace` and
  the MSRV job would then need Python on every runner.

## Consequences

- Python users get the same conversions as the CLI, with the same messages.
- The bindings have a second lockfile, which Dependabot watches separately.
- The abi3 wheel does not cover free-threaded CPython builds, which need
  version-specific wheels; that can be added to the wheel matrix later.
- Publishing to PyPI needs a trusted publisher configured on PyPI and the
  job enabled in the workflow.
