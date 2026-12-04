# 8. GLB writer

- Status: Accepted
- Date: 2026-12-04

## Context

Phase 2 adds glTF 2.0 output, so that clips open in Blender, three.js,
Unity and Unreal. motion-bridge only moves skeletons and animation; there is
no mesh. Choices to make:

- how to produce the glTF JSON;
- how to make importers treat the joints as a skeleton rather than as
  unrelated empty nodes;
- how to store the animation.

## Decision

- Write binary glTF (GLB) only: one file with a JSON chunk and a binary
  chunk. Build the JSON with `serde_json`, which the crate already uses,
  rather than adding a glTF crate.
- Create one node per joint, named after the joint, with its rest offset as
  the node translation, in the skeleton's hierarchy.
- Add a skin that lists every joint with its inverse bind matrix. A skin
  without a mesh is allowed; it tells importers such as Blender's that the
  nodes form an armature. The Khronos glTF Validator reports this as an
  informational "unused object" message, not as a warning or error.
- Store one animation with a sampler per joint, keyed at every frame time,
  with `LINEAR` interpolation: a translation channel for the root (rest
  offset plus translation, matching the node's rest translation) and a
  rotation channel for every joint. Quaternion signs are already continuous
  in `MotionClip`, so linear interpolation takes the short way.
- Store all values as 32-bit floats, as glTF requires, renormalizing
  quaternions after rounding. Write accessor bounds for the time input, as
  the specification requires.
- Keep output deterministic: objects are written with sorted keys and no
  timestamps.

## Alternatives considered

- **The `gltf-json` crate.** Typed and complete, but another dependency
  for a document with a fixed, small structure.
- **No skin.** Simpler and free of informational messages, but importers
  would create plain nodes instead of bones, which makes retargeting harder.
- **`.gltf` with a separate `.bin` file, or an embedded base64 buffer.**
  Possible later; a single binary file is what most users want.

## Consequences

- GLB files are checked with the Khronos glTF Validator, which accepts them
  with no errors or warnings.
- The rest pose in the file is the skeleton's rest pose (identity
  rotations), and every joint is animated, even joints that never move.
- The generator string includes the crate version, so files written by
  different versions differ in that field.
