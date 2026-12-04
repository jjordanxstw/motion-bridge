# 5. SMPL rest offsets without the body model

- Status: Accepted
- Date: 2026-12-04

## Context

SMPL pose parameters are joint rotations only. To turn them into a skeleton
that BVH or glTF can show, each joint needs a rest offset from its parent.
The exact offsets come from the SMPL body model: a regressor matrix applied
to the template mesh, adjusted by the body shape parameters.

The SMPL model files are licensed by the Max Planck Institute and may not be
redistributed. Joint positions computed from them are derived data, so this
repository must not contain them either. The kinematic tree itself, the
joint names and parent indices, is widely published and is not model data.

## Decision

- The `smpl` module ships the joint names and parent indices of the 24-joint
  SMPL layout and of the 22-joint body subset shared by SMPL-H, SMPL-X and
  HumanML3D.
- `SmplLayout::default_skeleton` returns a **hand-authored, approximate**
  humanoid: round-number offsets for an adult of about 1.7 m in a T-pose,
  oriented like SMPL (facing +Z, Y up, left side towards +X). Its pelvis
  offset is zero, so the root follows the SMPL translation exactly.
- Users who need exact proportions supply their own skeleton as JSON
  (`Skeleton::from_json`), for example one they computed from their own copy
  of the SMPL model. `Skeleton::to_json` writes the same format, so the
  default skeleton can serve as a template.

## Alternatives considered

- **Embed the joint positions of the neutral SMPL model.** Exact for the
  mean shape, but it redistributes derived model data.
- **Read the user's SMPL model file and compute offsets at runtime.** Exact
  for any body shape, but the original model files are Python pickles that
  depend on third-party classes, and supporting them is a project of its
  own. It can be added later as another way to build a `Skeleton`.
- **Always require a user-supplied skeleton.** Exact, but it makes the
  common case, a quick preview of generated motion, needlessly hard.

## Consequences

- Conversions work out of the box, with plausible but not exact limb
  proportions.
- With the default skeleton the pelvis is placed at the SMPL translation.
  With a real SMPL body it sits at a shape-dependent offset from it, so
  characters may appear slightly higher or lower than in SMPL renderings.
- Documentation must state clearly that the default skeleton is approximate.
