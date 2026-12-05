# Architecture

Parts marked *(planned)* do not exist yet. Open decisions are tracked as
proposed ADRs in [adr/](adr/).

## Goals

1. Convert text-to-motion output into BVH and glTF without Blender or Python.
2. Produce output that standard tools accept: validated glTF, BVH that opens
   in common animation software.
3. Make every conversion testable: deterministic output, golden files and
   round-trip tests.
4. Run anywhere: native, Python (via bindings) and the browser (via
   WebAssembly).

## Non-goals

- Mesh skinning or rendering. motion-bridge moves skeletons and animation,
  not body meshes.
- Training or running motion-generation models.
- Being a full DCC tool. Editing, blending and cleanup belong in other tools.

## Pipeline

```text
  reader                canonical form                transforms                writer
+---------+         +-------------------+         +-----------------+         +--------+
| SMPL    |  ---->  | Skeleton          |  ---->  | resample        |  ---->  | BVH    |
| joints  |         | MotionClip        |         | change axes and |         | glTF   |
| (more)  |         |  - fps            |         |   units         |         | (more) |
+---------+         |  - root path      |         | retarget        |         +--------+
                    |  - local rotations|         +-----------------+
                    +-------------------+
```

Every reader produces the canonical form, and every writer consumes it. New
formats are added by writing one reader or one writer, never a
format-to-format converter.

Today the SMPL and joint-position readers and the BVH and glTF writers
exist. Up-axis and unit changes currently
happen inside the reader (`SmplOptions::up_axis`) and writer
(`BvhOptions::unit`). Renaming joints for common rigs is a separate
transform (`retarget`); resampling is *(planned)*.

## Canonical representation

Described in
[ADR 0002](adr/0002-canonical-motion-representation.md).

- **`Skeleton`:** joint names, parent indices (a tree stored as an array in
  which parents come before their children) and rest-pose offsets.
  Construction checks that the joints form a valid tree with unique names.
- **`MotionClip`:** frame rate, root translation per frame and the local
  rotation of every joint per frame, stored as unit quaternions with
  continuous signs. Construction validates the data, and `joint_positions`
  computes world positions with forward kinematics.
- **Conventions:** right-handed, Y-up, meters. Readers and writers convert
  from and to each format's own conventions (up axis, units, Euler order).

## SMPL layouts and skeletons

The `smpl` module knows the SMPL joint names and kinematic tree for two
layouts: all 24 SMPL joints, and the 22-joint body subset shared by SMPL-H,
SMPL-X and HumanML3D. It contains no data from the SMPL body model
([ADR 0005](adr/0005-smpl-rest-offsets-without-the-body-model.md)). Rest
offsets come from an approximate, hand-authored default skeleton or from a
skeleton definition in JSON:

```json
{
  "joints": [
    { "name": "pelvis", "parent": null, "offset": [0.0, 0.0, 0.0] },
    { "name": "left_hip", "parent": "pelvis", "offset": [0.09, -0.08, 0.0] }
  ]
}
```

Joints are listed root first, parents are given by name and offsets are in
meters.

## Readers

### SMPL parameters

`smpl::SmplParams` reads `.npz` archives and `.npy` arrays. In an archive it
looks for the array names that SMPL tools, AMASS and HumanML3D-style models
use: `poses` (or `global_orient` with `body_pose`) for the axis-angle joint
rotations, `trans` for the root translation and `mocap_framerate` for the
frame rate, plus common variants. The format is detected from the file's
signature, not its extension.

Data with 24 joints keeps the full SMPL layout; data with 22, 52 (SMPL-H)
or 55 (SMPL-X) joints keeps the 22 body joints. `SmplParams::to_clip` then
applies the options:

- **layout:** keep all 24 joints or only the 22 body joints;
- **frame rate:** from the options, else from the file, else 20 fps (the
  rate of HumanML3D);
- **up axis:** Z-up data such as AMASS is rotated to Y-up by turning the
  root rotation and translation;
- **skeleton:** the default approximate skeleton or one with the same tree.

### Joint positions

`joints::JointPositions` reads the world positions of every joint in every
frame, as written by HumanML3D-style models: a `.npy` array of shape
`[frames, joints, 3]` or `[frames, joints * 3]` (a leading dimension of
length 1 is dropped), or a `.npz` archive with an array named `joints`,
`joint_positions` or `positions` and an optional frame rate. Arrays with
several motions, or with time as the last dimension as some tools write
them, are rejected with a message that says how to fix them.

`JointPositions::to_clip` picks a template skeleton and recovers the
rotations with inverse kinematics (below):

- **joints:** 22 joints are read as the HumanML3D (SMPL body) layout and 24
  as full SMPL; a chosen layout keeps the first 22 or 24 joints of larger
  sets such as SMPL-H; a supplied skeleton may have any tree, with one
  joint per joint in the data;
- **bone lengths:** measured in the data by default, or taken from the
  skeleton;
- **up axis, frame rate and twist** as for the other options.

`to_clip_with_error` also returns how far the clip's joints are from the
data, which the CLI prints.

## Inverse kinematics

The `ik` module turns joint positions into the canonical form for any
skeleton ([ADR 0010](adr/0010-rotations-from-joint-positions.md)):

- `ik::fit_skeleton` builds the rest skeleton from a template and the data.
  Bones keep the template's directions, so the rest pose stays a T-pose,
  and take their mean lengths from the data. The children of a joint with
  several children keep the shape they have in the data.
- `ik::solve` finds each frame's rotations from the root outwards. A joint
  with several children gets the best-fit rotation for the directions to
  its children (`rotation::align_vectors`); a joint with one child gets the
  smallest swing that points its bone at the child plus a twist; a joint
  with no children keeps its parent's orientation.
- The twist of one-child joints follows `TwistMode`. `Natural`, the
  default, turns the thigh and upper arm so that knees and elbows bend
  about their hinge axes (`SmplLayout::hinges`), keeps that twist while a
  limb is straight, and spreads the chest's twist along the spine.
  `Minimal` uses the swing alone.
- `ik::position_error` measures how far the solved joints are from the
  input. Data from a rigid skeleton is reproduced exactly; generated data,
  whose bone lengths vary, shows a small error.

## Joint renaming

Retargeting tools match bones by name, and rarely recognize SMPL names.
`retarget::JointMap` renames the joints of a skeleton or clip without
changing offsets, tree or motion
([ADR 0011](adr/0011-joint-renaming-for-common-rigs.md)):

- `RigNaming::Mixamo` and `RigNaming::Unreal` map the 24 SMPL names to
  Mixamo names (`Hips`, `LeftUpLeg`, ...) and Unreal Engine 4 mannequin
  names (`pelvis`, `thigh_l`, ...);
- other maps are read from JSON, `{"joints": {"pelvis": "Hips"}}`, with
  checks for empty and repeated names and for maps that match none of the
  skeleton's joints.

The CLI applies a map between reading and writing (`--joint-names`,
`--joint-map`), and `motion-bridge joint-map` prints a built-in map as a
template.

## Writers

### BVH

`bvh::write` turns a clip into a `HIERARCHY` section, with joints in
depth-first order, and a `MOTION` section with one line per frame. The root
has six channels (position, then rotation) and every other joint three. The
conventions, chosen so that common importers agree on the result, are
recorded in [ADR 0007](adr/0007-bvh-output-conventions.md):

- the root `OFFSET` is zero and its position channels hold its full
  position;
- leaf joints get an `End Site` that continues the bone by half its length;
- lengths are in centimeters and rotations in `ZXY` order by default;
- Euler angles stay continuous across frames instead of wrapping at ±180°;
- numbers have a fixed number of decimals, so output is reproducible byte
  for byte.

### glTF

`gltf::to_glb` writes binary glTF 2.0
([ADR 0008](adr/0008-glb-writer.md)):

- one node per joint, named after it, with the rest offset as its
  translation;
- a skin listing the joints with their inverse bind matrices, so that
  importers build an armature even though there is no mesh;
- one animation with a sampler per joint, keyed at every frame with linear
  interpolation: translation for the root, rotation for every joint.

glTF shares the canonical conventions (right-handed, Y-up, meters), so no
conversion is needed. Values are stored as 32-bit floats.

## Crates

| Crate | Purpose | Status |
|---|---|---|
| `motion-bridge` | Core types, rotation math, inverse kinematics, readers and writers | SMPL and joint-position readers, BVH and GLB writers done |
| `motion-bridge-cli` | `motion-bridge` command-line tool: `convert`, `skeleton`, `joint-map` | SMPL and joint positions to BVH and GLB, joint renaming done |
| `motion-bridge-py` | Python bindings (PyO3, maturin), published as the `motion-bridge` wheel | Done; separate workspace |
| `motion-bridge-wasm` | WebAssembly bindings for the browser previewer in `web/` | Done; separate workspace |

Dependencies of the core crate, all pure Rust:

| Crate | Used for | Decision |
|---|---|---|
| `glam` | Vector, quaternion and matrix math in double precision | [ADR 0004](adr/0004-glam-double-precision-math.md) |
| `zip` | Opening `.npz` archives (deflate only, pure-Rust backend) | [ADR 0006](adr/0006-built-in-numpy-reader.md) |
| `serde`, `serde_json` | Skeleton definitions in JSON | |
| `thiserror` | Error types | |

`.npy` arrays are parsed by a small built-in reader in `motion_bridge::npy`
rather than a NumPy crate ([ADR 0006](adr/0006-built-in-numpy-reader.md)).

## Python bindings

`crates/motion-bridge-py` wraps the core for Python with PyO3 and maturin
([ADR 0012](adr/0012-python-bindings.md)). It is a separate Cargo
workspace, so the core CI never needs Python. The `motion_bridge` package
offers `read_smpl`, `from_smpl`, `read_joints` and `from_joints`, which
return a `Clip` that exposes its data as NumPy arrays, writes BVH and GLB
and renames joints. One abi3 wheel per platform covers CPython 3.10 and
newer, with type stubs checked by `mypy.stubtest`.

## WebAssembly previewer

`crates/motion-bridge-wasm` compiles the core to WebAssembly with
wasm-bindgen ([ADR 0013](adr/0013-webassembly-previewer.md)). Its
`convert` function turns the bytes of a `.npy` or `.npz` file into GLB or
BVH. The static page in `web/` uses it to convert a file in the browser and
plays the GLB with three.js (pinned to 0.187.0 through an import map). CI
builds the module with `scripts/build_web.sh`, runs a Node smoke test and
validates the GLB output.

## Rotation math

`motion_bridge::rotation` converts unit quaternions to and from axis-angle
vectors (SMPL), rotation matrices and Euler angles (BVH). An Euler order
lists the axes in the order the angles are stored, and the rotation is their
product in that order: `ZXY` means `R = R_Z * R_X * R_Y`, which matches BVH
channel lists. Helpers keep Euler angles and quaternion signs continuous
across frames so that animation curves have no jumps.

Two helpers serve inverse kinematics: `swing_twist` splits a rotation into
a twist about an axis and a swing that tilts the axis, and `align_vectors`
finds the rotation that best maps one set of vectors onto another, in the
least-squares sense, with Horn's closed-form quaternion method.

## Testing strategy

| Kind | What it checks |
|---|---|
| Unit tests | Rotation conversions, skeleton traversal, format parsing |
| Reference files | The NumPy reader reads files written by NumPy itself (`scripts/generate_npy_fixtures.py`) |
| Property tests | Conversions round-trip within tolerance for random rotations (`proptest`) |
| Golden files | Writers produce byte-for-byte stable output for known clips |
| Round trips | Write BVH, read it back with a test-only parser, compare with the original clip |
| External validation | The Khronos glTF Validator checks generated GLB files in CI and fails on errors or warnings ([ADR 0009](adr/0009-gltf-validator-in-ci.md)) |
| Benchmarks | `criterion` benchmarks for reading, converting and writing a 600-frame clip ([example numbers](benchmarks.md)) |
