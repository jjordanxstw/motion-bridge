# 11. Joint renaming for common rigs

- Status: Accepted
- Date: 2026-12-05

## Context

The roadmap asks for retargeting to common rig naming. Clips read from
SMPL parameters or joint positions carry SMPL joint names (`pelvis`,
`left_hip`, `spine3`, ...). Retargeting tools, such as Blender add-ons,
Unity's humanoid avatars and Unreal Engine's IK Retargeter, first match the
bones of the source and target skeletons, and most of them match by name.
SMPL names are rarely recognized, so users rename bones by hand before
they can transfer a motion.

Full retargeting, mapping a motion onto a skeleton with a different joint
set, rest pose and proportions, is a larger problem that these tools
already solve well. What they need from motion-bridge is a skeleton whose
names they recognize.

## Decision

- Add a `retarget` module with a `JointMap`, a list of `(name, new name)`
  pairs. Renaming changes only joint names: offsets, the tree and the
  motion stay as they are.
- Build in two maps from the 24 SMPL names (`RigNaming`):
  - **Mixamo** (`Hips`, `Spine`, `Spine1`, `Spine2`, `LeftUpLeg`,
    `LeftLeg`, `LeftFoot`, `LeftToeBase`, `LeftShoulder`, `LeftArm`,
    `LeftForeArm`, `LeftHand`, ...), without the `mixamorig:` prefix that
    Mixamo's own files add. The SMPL hand joint becomes `LeftHandMiddle1`.
  - **Unreal Engine 4 mannequin** (`pelvis`, `spine_01` to `spine_03`,
    `neck_01`, `head`, `clavicle_l`, `upperarm_l`, `lowerarm_l`, `hand_l`,
    `thigh_l`, `calf_l`, `foot_l`, `ball_l`, ...). The SMPL hand joint
    becomes `middle_01_l`.
- Read other maps from JSON, `{"joints": {"pelvis": "Hips", ...}}`, keeping
  the order of the file. Duplicate names, two names with the same new name
  and empty names are errors, and so is a map that renames none of the
  skeleton's joints, which usually means it was made for other names.
  Joints that the map does not mention keep their names.
- In the CLI, `convert --joint-names mixamo|unreal` and
  `convert --joint-map FILE` rename the clip after it is read and before it
  is written, for both input formats. `motion-bridge joint-map` prints a
  built-in map as a template, like `motion-bridge skeleton` does for
  skeletons.

## Alternatives considered

- **Keep the `mixamorig:` prefix.** It matches files downloaded from
  Mixamo, but most tools strip or ignore it, and a JSON map can add it.
- **UE5 Manny names.** The Unreal Engine 5 mannequin has five spine joints
  and two neck joints; the SMPL spine has three joints and one neck joint,
  which match the UE4 mannequin one to one. UE5 names can be supplied with
  a JSON map.
- **Full retargeting** to a target skeleton with its own rest pose and
  proportions. Much larger, and dedicated tools do it better once names
  match.
- **Ignore unmatched names silently.** Friendlier for partial maps, but a
  map made for other names would leave a clip unchanged without warning.
  The CLI instead notes the names in a map file that the skeleton lacks.

## Consequences

- Renamed clips keep SMPL's joint set and T-pose, so they are not
  identical to a Mixamo or mannequin skeleton (for example, there are no
  finger or end bones); retargeting tools still have to map the rest pose.
- The built-in names are an editorial choice that users may want to
  change; the `joint-map` command makes that a matter of editing a file.
