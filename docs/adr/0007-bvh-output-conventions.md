# 7. BVH output conventions

- Status: Accepted
- Date: 2026-12-04

## Context

BVH has no formal specification, and importers read some parts of it
differently:

- **Root position.** Some tools add the root's position channels to its
  `OFFSET`; others, Blender among them, treat the channels as the absolute
  position and use `OFFSET` only for the rest pose.
- **Leaf joints** need an `End Site` with an offset, which the canonical
  skeleton does not have.
- **Units and rotation order** are not stored in the file. Most BVH files
  use centimeters and `Zrotation Xrotation Yrotation`.
- **Euler angles** have two solutions per rotation and wrap at ±180°, so a
  naive conversion makes curves jump between frames.

## Decision

- Write the root `OFFSET` as zero and put the root's full position (rest
  offset plus translation) in its position channels. Both readings of the
  root position then give the same result.
- Give every leaf joint an `End Site` that continues its bone by half the
  bone's length; a root without children gets a zero end site.
- Default to centimeters and the `ZXY` order, both configurable
  (`BvhOptions`).
- Convert each frame's rotation to the Euler angles closest to the previous
  frame's (`rotation::quat_to_euler_near`), so no channel jumps by 360°.
  Angles may therefore leave the range ±180°.
- Print numbers with a fixed number of decimals (6 by default), never print
  `-0`, write the frame time in its shortest exact form and use `\n` line
  endings, so that output is byte-for-byte reproducible.
- Reject joint names that contain whitespace, control characters or braces,
  which BVH readers would split or misread.

## Alternatives considered

- **Root offset in `OFFSET`, translation in the channels.** Matches the
  original Biovision reading, but makes characters appear at twice the
  offset in tools that treat the channels as absolute.
- **Zero-length end sites.** Simpler, but some viewers then draw leaf bones
  with no length or a guessed direction.
- **Angles normalized to ±180° in every frame.** Easier to read, but
  interpolating tools would spin joints the long way around.

## Consequences

- In the rest pose stored in the hierarchy, the root sits at the origin;
  the motion data still places it correctly in every frame.
- End sites are cosmetic and do not affect the animation.
- Golden files can be compared byte for byte on every platform.
