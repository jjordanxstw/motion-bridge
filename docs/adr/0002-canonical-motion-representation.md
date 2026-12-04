# 2. Canonical motion representation

- Status: Accepted
- Date: 2026-12-04

## Context

Inputs arrive in different shapes (axis-angle SMPL parameters, global joint
positions) and outputs need different encodings (Euler angles in BVH,
quaternions in glTF). Converting each input directly to each output would
multiply code and bugs. We need one internal representation that every
reader produces and every writer consumes.

## Decision

- A `Skeleton` stores joint names, parent indices and rest-pose offsets.
- A `MotionClip` stores the frame rate, the root translation per frame and the
  **local rotation of each joint per frame as a unit quaternion**.
- The canonical coordinate system is right-handed, Y-up, with distances in
  meters.

Details settled during implementation:

- Joints are stored in an array in which every parent comes before its
  children, with the root first. This makes the tree valid by construction
  and lets forward kinematics run in a single pass.
- In the rest pose every joint has the identity rotation, so rest offsets
  are expressed along the world axes. This matches SMPL, BVH and glTF.
- The root's position at a frame is its rest offset plus that frame's root
  translation.
- `MotionClip::new` normalizes rotations and makes their signs continuous
  per joint, so writers can rely on both.

## Alternatives considered

- **Global joint positions.** Easy to visualise, but they lose bone twist and
  every rotation-based output would need inverse kinematics.
- **Euler angles.** Compact and close to BVH, but they suffer from gimbal lock
  and each tool uses a different rotation order.
- **Rotation matrices.** Unambiguous, but larger, and numerical drift breaks
  orthonormality over long clips.

## Consequences

- Readers for position-only inputs must solve inverse kinematics (Phase 3).
- The BVH writer converts quaternions to Euler angles in a configurable
  rotation order.
- Quaternion sign flips between frames must be normalised so interpolation in
  downstream tools stays smooth.
