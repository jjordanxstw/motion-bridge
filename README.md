# motion-bridge

[![CI](https://github.com/jjordanxstw/motion-bridge/actions/workflows/ci.yml/badge.svg)](https://github.com/jjordanxstw/motion-bridge/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](#license)
[![MSRV: 1.85](https://img.shields.io/badge/MSRV-1.85-orange.svg)](Cargo.toml)

Turn the output of text-to-motion models into animation files you can
actually use. motion-bridge is a Rust library and command-line tool that
converts SMPL pose parameters and joint positions into **BVH** and
**glTF/GLB**, with no Blender and no Python environment required.

> **Status:** ready for a first release, not yet published. SMPL
> parameters and joint positions convert to BVH and GLB from Rust, the
> command line, Python and the browser ([Phases 1 to 5](#roadmap)). The
> API may still change before 1.0.

## Why

Text-to-motion models produce research formats: NumPy arrays of SMPL pose
parameters or raw joint positions. Getting that into a game engine, a 3D tool
or a web viewer usually means a fragile chain of Python scripts and a headless
Blender install. motion-bridge aims to make it a single, fast, dependency-free
step:

- **One binary or one crate.** No Blender, no Python runtime.
- **Correct by construction.** One canonical motion representation in the
  middle, with every reader and writer tested against it.
- **Usable everywhere.** A Rust crate, a CLI, Python bindings and a WebAssembly
  build for previewing animations in the browser.

## Usage

Install the command-line tool from the repository:

```bash
cargo install --git https://github.com/jjordanxstw/motion-bridge motion-bridge-cli
```

Convert SMPL-family pose parameters (`.npz` or `.npy`) to BVH or GLB:

```bash
# SMPL or HumanML3D-style output (Y-up); the extension picks the format
motion-bridge convert walk.npz -o walk.bvh
motion-bridge convert walk.npz -o walk.glb

# AMASS data is Z-up; keep the 22 body joints and write meters
motion-bridge convert amass.npz -o amass.bvh --up z --layout body22 --units m

# Use your own bone lengths: start from the default skeleton and edit it
motion-bridge skeleton --layout body22 -o skeleton.json
motion-bridge convert walk.npz -o walk.bvh --skeleton skeleton.json
```

Convert joint positions (`[frames, joints, 3]`, for example the 22-joint
output of HumanML3D-style models). Rotations are recovered with inverse
kinematics, and the summary reports how closely the result follows the
input:

```bash
motion-bridge convert dance.npy --from joints -o dance.bvh

# SMPL-H joint output: keep the 22 body joints
motion-bridge convert hands.npy --from joints --layout body22 -o hands.glb
```

Positions do not show how far a bone is turned about its own length, so
some twist is inferred: knees and elbows bend about their hinge axes, and
the chest's twist is spread along the spine. Turning the head about the
neck and turning the forearms and feet cannot be recovered from 22 joints.
See [ADR 0010](docs/adr/0010-rotations-from-joint-positions.md) for the
details and `--twist` and `--bone-lengths` for the alternatives.

Rename joints so that retargeting tools recognize them, with the Mixamo or
Unreal Engine mannequin names or with your own map:

```bash
motion-bridge convert walk.npz -o walk.glb --joint-names mixamo

# Start from a built-in map and edit it
motion-bridge joint-map --names unreal -o names.json
motion-bridge convert dance.npy --from joints -o dance.bvh --joint-map names.json
```

Run `motion-bridge convert --help` for all options: frame rate, joint
layout, up axis, skeleton, joint names, for joint positions the bone
lengths and twist, and for BVH the rotation order, units and precision.

From Rust:

```rust
use motion_bridge::bvh::{self, BvhOptions};
use motion_bridge::gltf::{self, GltfOptions};
use motion_bridge::joints::{self, JointsOptions};
use motion_bridge::smpl::{self, SmplOptions};

let clip = smpl::read_file("walk.npz", &SmplOptions::default())?;
bvh::write_file(&clip, "walk.bvh", &BvhOptions::default())?;
gltf::write_glb_file(&clip, "walk.glb", &GltfOptions::default())?;

let clip = joints::read_file("dance.npy", &JointsOptions::default())?;
gltf::write_glb_file(&clip, "dance.glb", &GltfOptions::default())?;
```

From Python (the `motion-bridge` package, built from
[crates/motion-bridge-py](crates/motion-bridge-py)):

```python
import motion_bridge as mb

clip = mb.from_smpl(poses, trans, fps=20)     # NumPy arrays in
clip.save("walk.glb")

clip = mb.read_joints("dance.npy")             # joint positions
print(clip.position_error, clip.rotations.shape)
clip.rename_joints("mixamo").save_bvh("dance.bvh")
```

Until wheels are published, build it locally with
[maturin](https://www.maturin.rs/): `pip install maturin`, then
`pip install ./crates/motion-bridge-py`.

In the browser: the previewer in [web/](web) converts a file with the
WebAssembly build and plays it with three.js; nothing is uploaded. Build
it with `scripts/build_web.sh` (see [CONTRIBUTING.md](CONTRIBUTING.md))
and serve `web/` with any static file server.

## Formats

| Direction | Format | Notes | Status |
|---|---|---|---|
| Input | SMPL-family pose parameters (`.npz` / `.npy`) | Axis-angle joint rotations plus root translation, from SMPL tools, AMASS (SMPL-H, SMPL-X) and HumanML3D-style models | Available |
| Input | Joint positions (`.npy` / `.npz`, shape `[frames, joints, 3]`) | For example HumanML3D-style 22-joint output; rotations are recovered with inverse kinematics | Available |
| Output | BVH | Widely supported by animation tools | Available |
| Output | glTF 2.0 / GLB | Skeleton and animation; opens in Blender, three.js, Unity and Unreal | Available |

## Roadmap

- [x] **Phase 0 - Foundations:** Cargo workspace, CLI skeleton, CI on Linux,
      macOS and Windows, MSRV check, docs
- [x] **Phase 1 - Core and BVH:** skeleton and motion clip types, rotation
      math (axis-angle, quaternions, Euler), SMPL parameter reader, BVH writer
- [x] **Phase 2 - glTF:** GLB writer for skeleton and animation, checked with
      the Khronos glTF Validator in CI
- [x] **Phase 3 - Joint positions:** inverse kinematics to recover rotations
      from position-only output, retargeting to common rig naming
- [x] **Phase 4 - Python bindings:** PyO3 and maturin, type stubs, tests on
      Linux, macOS and Windows, wheels built in CI
- [x] **Phase 5 - WebAssembly previewer:** wasm-bindgen build and a three.js
      page that previews a converted clip in the browser
- [ ] **Release:** benchmarks (criterion), docs.rs metadata and a crates.io
      package dry run are done; publishing to crates.io and PyPI and
      hosting the previewer wait for the first release
      ([checklist](docs/releasing.md))

## Repository layout

```text
crates/motion-bridge/       Library: motion types, readers and writers
crates/motion-bridge-cli/   Command-line tool (binary name: motion-bridge)
crates/motion-bridge-py/    Python bindings (PyO3, maturin; own workspace)
crates/motion-bridge-wasm/  WebAssembly bindings (wasm-bindgen; own workspace)
web/                        Browser previewer (three.js)
docs/                       Architecture overview and decision records
scripts/                    Fixture generator (NumPy), previewer build
tools/gltf-validator/       Runs the Khronos glTF Validator on sample files
```

## Development

Requires stable Rust 1.85 or newer, installed with
[rustup](https://rustup.rs/).

```bash
cargo build --workspace
cargo test --workspace
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo run -p motion-bridge-cli -- convert --help
```

See [docs/architecture.md](docs/architecture.md) for the design and
[CONTRIBUTING.md](CONTRIBUTING.md) for the workflow and commit conventions.

## A note on SMPL

motion-bridge does not include SMPL body model files or any data derived
from them. Those models are distributed by the Max Planck Institute under
their own license. Only the joint names and the kinematic tree are built in.

Bone lengths come from a hand-authored default skeleton that is
**approximate**: plausible human proportions, not the exact SMPL ones. When
proportions matter, supply your own skeleton as a JSON file, for example one
you computed from your own copy of the SMPL model.

Joint positions need no body model at all: bone lengths are measured in the
data, and the default skeleton only gives the T-pose directions of the
bones.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.

Unless you explicitly state otherwise, any contribution intentionally
submitted for inclusion in this project by you, as defined in the Apache-2.0
license, shall be dual licensed as above, without any additional terms or
conditions.
