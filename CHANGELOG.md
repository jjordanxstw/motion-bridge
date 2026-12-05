# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Cargo workspace with shared metadata and lints.
- `motion-bridge` library crate skeleton.
- `motion-bridge` command-line tool with `--help` and `--version`.
- CI for formatting, Clippy, tests on Linux, macOS and Windows, docs and the
  minimum supported Rust version (1.85), plus Dependabot.
- README, architecture overview, decision records and contributing guide.
- Rotation conversions between unit quaternions, axis-angle vectors,
  rotation matrices and Euler angles in all six orders, with helpers that
  keep Euler angles and quaternion signs continuous across frames.
- `Skeleton` and `MotionClip`, the canonical motion representation, with
  validation and forward kinematics.
- Skeleton definitions in JSON (`Skeleton::from_json`, `Skeleton::to_json`).
- SMPL joint layouts (24 joints, and the 22-joint body subset) with an
  approximate, hand-authored default skeleton.
- NumPy reader for numeric `.npy` arrays and `.npz` archives, in pure Rust,
  and `NpyArray::new` for arrays that are already in memory.
- SMPL-family parameter reader (`smpl::read_file`, `SmplParams`) for `.npz`
  and `.npy` files from SMPL tools, AMASS (SMPL-H, SMPL-X) and
  HumanML3D-style models, with layout, frame rate, up-axis and skeleton
  options.
- BVH writer (`bvh::write`, `bvh::write_file`, `bvh::to_string`) with a
  configurable rotation order, length unit and precision, continuous Euler
  angles and deterministic output.
- `motion-bridge convert` converts SMPL-family parameters to BVH, with
  options for frame rate, joint layout, up axis, skeleton, rotation order,
  units and precision, and clear error messages.
- `motion-bridge skeleton` prints the default skeleton as JSON, as a
  starting point for `convert --skeleton`.
- GLB writer (`gltf::to_glb`, `gltf::write_glb`, `gltf::write_glb_file`):
  joints as nodes with a skin, and one animation with a root translation
  channel and a rotation channel per joint.
- `motion-bridge convert` writes `.glb` files.
- `sample_files` example that writes sample BVH and GLB files from a
  procedural walk cycle.
- CI job that checks generated GLB files with the Khronos glTF Validator
  (2.0.0-dev.3.10), plus Dependabot updates for it.
- `rotation::align_vectors`, the rotation that best maps one set of vectors
  onto another (Horn's method), and `rotation::swing_twist`.
- Inverse kinematics (`ik` module) that recovers joint rotations from joint
  positions: `ik::fit_skeleton` builds a T-pose rest skeleton with the bone
  lengths of the data, `ik::solve` finds the rotations, with knee and elbow
  hinges (`SmplLayout::hinges`) and spine twist spread along the chain, and
  `ik::position_error` reports how closely the result follows the input.
- Joint-position reader (`joints::read_file`, `JointPositions`) for
  `[frames, joints, 3]` arrays in `.npy` and `.npz` files, such as
  HumanML3D-style 22-joint output, with layout, skeleton, up-axis, frame
  rate, bone length and twist options.
- `motion-bridge convert --from joints` converts joint positions to BVH and
  GLB, with `--bone-lengths` and `--twist` options, and reports the
  remaining position error.
- The `sample_files` example also writes a walk recovered from joint
  positions, and the same walk with Mixamo joint names, which CI checks
  with the glTF Validator.
- Joint renaming for common rigs (`retarget` module): `JointMap`, read from
  JSON or built in for Mixamo and Unreal Engine mannequin names
  (`RigNaming`).
- `motion-bridge convert --joint-names` and `--joint-map` rename joints
  before writing, and `motion-bridge joint-map` prints a built-in map.
- Python bindings (`crates/motion-bridge-py`, the `motion-bridge` wheel):
  `read_smpl`, `from_smpl`, `read_joints`, `from_joints`, a `Clip` with
  NumPy array accessors, BVH and GLB output and joint renaming, with type
  stubs. One abi3 wheel per platform for CPython 3.10 and newer.
- CI for the Python bindings on Linux, macOS and Windows, and a wheel
  workflow for version tags and manual runs (PyPI publishing is gated off).
- WebAssembly bindings (`crates/motion-bridge-wasm`) and a browser
  previewer in `web/` that converts `.npy` and `.npz` files locally and
  plays them with three.js, with GLB and BVH downloads. CI builds the
  module, smoke-tests it in Node and validates its GLB output. A Pages
  workflow can deploy the previewer when started by hand.
- criterion benchmarks for conversion throughput
  (`cargo bench -p motion-bridge`), with example numbers in
  `docs/benchmarks.md`.
