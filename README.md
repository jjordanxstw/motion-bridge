# motion-bridge

[![CI](https://github.com/jjordanxstw/motion-bridge/actions/workflows/ci.yml/badge.svg)](https://github.com/jjordanxstw/motion-bridge/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](#license)
[![MSRV: 1.85](https://img.shields.io/badge/MSRV-1.85-orange.svg)](Cargo.toml)

Turn the output of text-to-motion models into animation files you can
actually use. motion-bridge is a Rust library and command-line tool that
converts SMPL pose parameters and joint positions into **BVH** and
**glTF/GLB**, with no Blender and no Python environment required.

> **Status:** early development. The workspace, CLI skeleton and CI are in
> place; work starts at [Phase 1](#roadmap). Code samples below show the
> planned API, which may change.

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
  build for previewing animations in the browser (planned).

## Planned usage

```bash
# Command line
motion-bridge convert walk.npz --from smpl --to glb -o walk.glb
motion-bridge convert dance.npy --from joints --skeleton humanml3d --to bvh -o dance.bvh
```

```rust
// Rust
let clip = motion_bridge::read::smpl("walk.npz")?;
motion_bridge::write::glb(&clip, "walk.glb")?;
```

```python
# Python (bindings planned for Phase 4)
import motion_bridge

clip = motion_bridge.from_smpl(poses, trans, fps=20)
clip.save("walk.glb")
```

## Formats

| Direction | Format | Notes | Planned for |
|---|---|---|---|
| Input | SMPL-family pose parameters (`.npz` / `.npy`) | Axis-angle joint rotations plus root translation | Phase 1 |
| Input | Joint positions (`.npy`, shape `[frames, joints, 3]`) | For example HumanML3D-style 22-joint output; rotations are recovered with inverse kinematics | Phase 3 |
| Output | BVH | Widely supported by animation tools | Phase 1 |
| Output | glTF 2.0 / GLB | Skeleton and animation; opens in Blender, three.js, Unity and Unreal | Phase 2 |

## Roadmap

- [x] **Phase 0 - Foundations:** Cargo workspace, CLI skeleton, CI on Linux,
      macOS and Windows, MSRV check, docs
- [ ] **Phase 1 - Core and BVH:** skeleton and motion clip types, rotation
      math (axis-angle, quaternions, Euler), SMPL parameter reader, BVH writer
- [ ] **Phase 2 - glTF:** GLB writer for skeleton and animation, checked with
      the Khronos glTF Validator in CI
- [ ] **Phase 3 - Joint positions:** inverse kinematics to recover rotations
      from position-only output, retargeting to common rig naming
- [ ] **Phase 4 - Python bindings:** PyO3 and maturin, published to PyPI
- [ ] **Phase 5 - WebAssembly previewer:** wasm-bindgen build and a three.js
      page that previews a converted clip in the browser
- [ ] **Release:** benchmarks (criterion), docs on docs.rs, publish to
      crates.io

## Repository layout

```text
crates/motion-bridge/       Library: motion types, readers and writers
crates/motion-bridge-cli/   Command-line tool (binary name: motion-bridge)
docs/                       Architecture overview and decision records
```

## Development

Requires stable Rust 1.85 or newer, installed with
[rustup](https://rustup.rs/).

```bash
cargo build --workspace
cargo test --workspace
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo run -p motion-bridge-cli -- --help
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

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.

Unless you explicitly state otherwise, any contribution intentionally
submitted for inclusion in this project by you, as defined in the Apache-2.0
license, shall be dual licensed as above, without any additional terms or
conditions.
