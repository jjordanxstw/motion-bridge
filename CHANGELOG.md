# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

Planned as **0.1.0**, the first release. When it is released, this heading
becomes `## [0.1.0] - YYYY-MM-DD` (see [docs/releasing.md](docs/releasing.md)).

### Highlights

motion-bridge turns the output of text-to-motion models into animation
files without Blender or Python:

- **Inputs:** SMPL-family pose parameters (SMPL, AMASS SMPL-H and SMPL-X,
  HumanML3D-style output) and joint positions of shape
  `[frames, joints, 3]`, read from `.npy` and `.npz` files by a pure-Rust
  NumPy reader.
- **Outputs:** BVH and binary glTF (GLB), checked with the Khronos glTF
  Validator in CI.
- **Joint positions** are turned into rotations with inverse kinematics
  that keeps knees and elbows bending about their hinge axes and reports
  how closely the result follows the input.
- **Rig naming:** joints can be renamed for Mixamo and Unreal Engine
  rigs, or with a JSON map, so that retargeting tools recognize them.
- **Interfaces:** a Rust library, the `motion-bridge` command-line tool,
  Python bindings and a browser previewer built on WebAssembly.

The default skeleton is hand-authored and approximate; no data from the
SMPL body model is included. The minimum supported Rust version is 1.85.

### Added

Library (`motion-bridge`):

- `Skeleton` and `MotionClip`, the canonical motion representation, with
  validation, forward kinematics and skeleton definitions in JSON
  (`Skeleton::from_json`, `Skeleton::to_json`).
- Rotation conversions between unit quaternions, axis-angle vectors,
  rotation matrices and Euler angles in all six orders, with helpers that
  keep Euler angles and quaternion signs continuous across frames;
  `rotation::align_vectors` (best-fit rotation, Horn's method) and
  `rotation::swing_twist`.
- NumPy reader for numeric `.npy` arrays and `.npz` archives (`npy`
  module), including `NpyArray::new` for arrays already in memory.
- SMPL joint layouts (24 joints and the 22-joint body subset) with an
  approximate default skeleton, and the SMPL-family parameter reader
  (`smpl::read_file`, `SmplParams`) with layout, frame rate, up-axis and
  skeleton options.
- Joint-position reader (`joints::read_file`, `JointPositions`) for
  `[frames, joints, 3]` arrays, with layout, skeleton, up-axis, frame rate,
  bone length and twist options.
- Inverse kinematics (`ik` module): `ik::fit_skeleton` builds a T-pose rest
  skeleton with the bone lengths of the data, `ik::solve` recovers the
  rotations with knee and elbow hinges (`SmplLayout::hinges`) and spine
  twist spread along the chain, and `ik::position_error` measures the fit.
  Bones aim from where their joint landed (`BoneAim::Reach`), so bone
  lengths that change from frame to frame, as in generated motion, do not
  add up along the limbs; `BoneAim::Direction` copies the data's bone
  directions instead, and is used with the skeleton's own bone lengths
  ([ADR 0014](docs/adr/0014-aim-bones-from-where-their-joint-landed.md)).
- Joint renaming (`retarget` module): `JointMap`, read from JSON or built
  in for Mixamo and Unreal Engine mannequin names (`RigNaming`).
- BVH writer (`bvh` module) with a configurable rotation order, length unit
  and precision, continuous Euler angles and deterministic output.
- GLB writer (`gltf` module): joints as nodes with a skin, and one
  animation with a root translation channel and a rotation channel per
  joint.
- `sample_files` example that writes sample BVH and GLB files, and
  criterion benchmarks for conversion throughput
  ([docs/benchmarks.md](docs/benchmarks.md)).

Command-line tool (`motion-bridge-cli`, binary `motion-bridge`):

- `convert` turns SMPL-family parameters (`--from smpl`, the default) or
  joint positions (`--from joints`) into BVH or GLB, with options for frame
  rate, joint layout, up axis, skeleton, bone lengths, twist, joint names
  (`--joint-names`, `--joint-map`) and BVH rotation order, units and
  precision, and clear error messages.
- `skeleton` prints a default skeleton as JSON, and `joint-map` prints a
  built-in joint map, as starting points for your own files.

Python bindings (`crates/motion-bridge-py`, published as the
`motion-bridge` wheel):

- `read_smpl`, `from_smpl`, `read_joints` and `from_joints` return a `Clip`
  with NumPy array accessors, BVH and GLB output and joint renaming, with
  type stubs. One abi3 wheel per platform serves CPython 3.10 and newer.

Browser previewer (`crates/motion-bridge-wasm`, `web/`):

- A static page that converts `.npy` and `.npz` files in the browser with
  the WebAssembly build and plays them with three.js, with GLB and BVH
  downloads. Files are not uploaded.

Project:

- CI on Linux, macOS and Windows: formatting, Clippy, tests, docs, the MSRV
  check, a package dry run for crates.io, the Khronos glTF Validator on
  sample files, the Python bindings on Python 3.10 and 3.14, and the
  WebAssembly build with a Node smoke test. Dependabot keeps dependencies
  and actions current.
- Workflows that build Python wheels on version tags and deploy the
  previewer to GitHub Pages on manual runs. Publishing to PyPI is gated
  off until a maintainer enables it.
- A release workflow: for a version tag, it builds the CLI for Linux
  (x86-64 and ARM64), macOS (ARM64 and x86-64) and Windows, waits for the
  Python wheels, and creates a GitHub release with the archives, the wheels,
  the sdist, their SHA-256 sums and the changelog section as notes.
- README, architecture overview, decision records (ADR 0001 to 0013),
  contributing guide and release checklist.

[Unreleased]: https://github.com/jjordanxstw/motion-bridge/commits/main
