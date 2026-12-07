# 10. Recovering rotations from joint positions

- Status: Accepted
- Date: 2026-12-04
- Amended by [ADR 0014](0014-aim-bones-from-where-their-joint-landed.md): bones aim from where their joint landed when bone lengths come from the data

## Context

HumanML3D and the text-to-motion models trained on it describe a motion
by the world position of each of 22 joints in every frame (Guo et al.,
"Generating Diverse and Natural 3D Human Motions From Text", CVPR 2022).
The canonical form ([ADR 0002](0002-canonical-motion-representation.md))
needs a skeleton with fixed rest offsets and a local rotation per joint and
frame. Positions do not determine those directly:

- **There is no rest pose in the data**, only posed frames.
- **Bone lengths vary.** Generated positions are not produced by a rigid
  skeleton, so the length of a bone changes slightly from frame to frame,
  while a skeleton has one length per bone.
- **Twist is missing.** A position fixes the direction of each bone but
  not how far the bone is turned about its own length. A joint whose
  children do not lie on one line, such as the pelvis with both hips and
  the spine, is fully determined. A joint with one child, such as a hip
  with its knee, has one free twist angle. A joint with no children, such
  as the head, is not constrained at all.

The result has to open cleanly in animation tools and, after renaming, in
retargeting tools, which expect a T-pose-like rest pose and joints that
bend in anatomically plausible ways.

## Decision

The generic `ik` module works on any skeleton. Readers supply a template
skeleton and hinges; for SMPL layouts these come from the `smpl` module.

**Rest skeleton** (`ik::fit_skeleton`):

- Bones point the way they do in a template skeleton: the approximate SMPL
  default skeleton, a T-pose
  ([ADR 0005](0005-smpl-rest-offsets-without-the-body-model.md)), or one
  supplied by the user.
- Bone lengths come from the data: the mean length of each bone over all
  frames.
- The children of a joint with several children keep the shape they have
  in the data: in every frame, the observed bone vectors are turned to best
  match the template's offsets, and the turned vectors are averaged over
  all frames. For data from a rigid skeleton with the same tree, this gives
  rest offsets that reproduce the positions exactly.
- The root keeps the template's offset. Callers who want the template's
  proportions as they are skip fitting and solve with the template.

**Rotations** (`ik::solve`), frame by frame, from the root outwards:

- A joint with **several children** gets the rotation that best maps the
  rest offsets of its children onto the observed bone vectors in the
  least-squares sense: Wahba's problem (G. Wahba, SIAM Review 7(3), 1965),
  solved in closed form with Horn's quaternion method (B. K. P. Horn,
  JOSA A 4(4), 1987).
- A joint with **one child** gets the smallest rotation, relative to its
  parent, that points its bone at the child (the swing), followed by a twist
  about the bone (see below). The split follows the usual swing-twist
  decomposition (for example P. Dobrowolski, "Swing-twist decomposition in
  Clifford algebra", arXiv:1506.05481, 2015).
- A joint with **no children** keeps its parent's orientation.
- The root translation places the root at its observed position.

**Twist**, with the default `TwistMode::Natural`:

- **Hinges.** Knees bend about the left-right axis (X) and elbows about the
  vertical axis (Y) in the T-pose. The twist of the bone above a hinge, the
  thigh or the upper arm, is chosen so that the hinge bends only about its
  axis, and the hinge itself gets no twist. The sign of the axis is
  ignored, so a knee that is slightly overstretched does not turn the thigh
  half a turn; of the two possible twists the smaller one is used.
- **Straight limbs.** Below 5° between the two bones of a hinge the twist
  cannot be measured and the previous frame's twist is kept. Between 5° and
  15° the twist moves smoothly from the kept value to the measured one.
- **Chains.** The twist of a joint with several children relative to its
  parent is shared evenly with the chain of one-child joints above it: the
  twist of the chest is spread over the three spine joints instead of
  appearing all at once in the top one.

`TwistMode::Minimal` gives every one-child joint the swing only. It is
kept for comparison and for skeletons without known hinges.

`ik::position_error` reports the mean and largest distance between the
solved joints and the input, so users can see how much of the data the
rigid skeleton could not follow.

## Alternatives considered

- **The first frame as the rest pose.** No fitting needed and positions
  are reproduced, but the rest pose would be an arbitrary pose rather than
  a T-pose, which confuses importers and retargeting tools, and every
  rotation would be relative to it.
- **The template's offsets without fitting.** Simpler, but positions are
  reproduced only when the data happens to have the template's proportions.
  It remains available by not calling `fit_skeleton`.
- **Per-frame bone lengths.** Would follow the data exactly, but neither
  the canonical form nor BVH and glTF bones can stretch.
- **Swing only (minimal twist) everywhere.** The simplest approach, but
  when a thigh or upper arm is turned, the knee or elbow then bends about a
  tilted axis, which looks wrong on a skinned character.
- **Numerical optimization over all joints** (for example damped least
  squares with joint limits and temporal smoothness). More flexible, but
  iterative, slower, sensitive to tuning and harder to make bit-for-bit
  reproducible. The closed-form solution is exact for rigid data and
  deterministic.
- **Fitting a body model** (as SMPLify-style methods do). Gives real SMPL
  parameters, but needs the licensed SMPL model, which this project does
  not ship.

## Consequences

- Positions from a rigid skeleton are reproduced to rounding error, which
  property tests check for random poses and proportions.
- Some twists cannot be recovered from 22 joints and stay at their parent's
  twist: turning the head about the neck, turning the forearm about its
  length, and turning the feet about the ankle-to-toe bone and the wrists.
- The twist of a hip or shoulder is unknown until the limb first bends;
  until then it is the minimal twist.
- Twists of more than a quarter turn from the minimal swing are reported as
  the equivalent smaller twist with the hinge bending the other way.
- A bone that points exactly opposite to its rest direction, relative to
  its parent, has no unique smallest swing; this needs extreme poses.
- Recovered rotations can differ from the rotations a model used
  internally even when the positions match, because the missing twist is
  chosen by the rules above.
