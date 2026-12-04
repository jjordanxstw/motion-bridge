# 4. glam with double precision for rotation math

- Status: Accepted
- Date: 2026-12-04

## Context

The core needs vectors, quaternions and rotation matrices, plus conversions
to and from axis-angle vectors (SMPL) and Euler angles (BVH). Two details
matter more than usual:

- **Determinism.** Golden-file tests compare BVH text byte for byte on
  Linux, macOS and Windows. Each platform's math library may round
  `sin`, `atan2` and friends differently in the last bit. In single
  precision, one unit in the last place of a 100° angle is about 7.6e-6°,
  enough to change the sixth decimal that BVH files usually print.
- **Euler conventions.** Libraries disagree on what an order such as `XYZ`
  means (intrinsic or extrinsic, matrix product left to right or right to
  left), and some have changed their naming between versions.

## Decision

- Use [glam](https://crates.io/crates/glam) and its double-precision types
  (`DVec3`, `DQuat`, `DMat3`) throughout the core. Convert to single
  precision only where a format requires it (glTF accessors).
- Re-export `glam` from the crate root so that users get the matching
  version.
- Implement Euler decomposition in `motion_bridge::rotation` instead of
  using `glam::EulerRot`. The convention is fixed and documented: an order
  lists the axes in the order the angles are stored, and the rotation is
  their product in that order, `R = R_A(a) * R_B(b) * R_C(c)`. This is the
  convention BVH channel lists use.

## Alternatives considered

- **glam in single precision.** Faster and SIMD-friendly, but the rounding
  differences above would make golden files flaky across platforms, and
  forward kinematics over long chains would drift more.
- **nalgebra.** Very complete, but heavier to compile, and its generic API is
  more than this crate needs.
- **Hand-written math types.** No dependency, but more code to test and no
  interop with the many crates that already use glam.
- **`glam::EulerRot`.** Less code, but it ties the BVH convention to the
  naming of a dependency that is still below 1.0.

## Consequences

- glam types appear in the public API, so a glam release with breaking
  changes is a breaking change for this crate too. The re-export keeps
  user code working across such updates.
- Every rotation conversion, including all six Euler orders and gimbal
  lock, is covered by unit and property tests in this repository.
- Memory use doubles compared with `f32`, which is negligible for motion
  clips of a few thousand frames.
