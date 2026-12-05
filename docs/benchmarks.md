# Benchmarks

`crates/motion-bridge/benches/conversion.rs` measures conversion
throughput with [criterion](https://crates.io/crates/criterion). Every
benchmark processes the same synthetic clip: a walk cycle of 600 frames
(30 seconds at 20 fps, the rate of HumanML3D) on the 22-joint body layout.
Throughput is in frames per second of processing.

Run them with:

```bash
cargo bench -p motion-bridge
```

## Example results

These numbers are an example from one machine, not a guarantee. Expect
different results on other hardware, operating systems and compiler
versions.

- **Machine:** laptop with a 12th Gen Intel Core i5-12500H, Windows 11,
  benchmarks run in a Linux container under Docker Desktop (WSL 2) with 4
  CPUs
- **Toolchain:** rustc 1.100.1, release profile, criterion 0.7.0
- **Date:** 2026-12-05

| Benchmark | What it does | Time for 600 frames | Throughput |
|---|---|---|---|
| `read/smpl_npz` | Read a compressed `.npz` with poses, translations and frame rate | 272 µs | 2.2 M frames/s |
| `convert/smpl_to_clip` | SMPL axis-angle parameters to a clip | 160 µs | 3.7 M frames/s |
| `convert/joints_to_clip` | Joint positions to a clip: fit the skeleton, then inverse kinematics | 2.0 ms | 298 K frames/s |
| `convert/forward_kinematics` | World positions of all joints in every frame | 104 µs | 5.8 M frames/s |
| `write/bvh` | Clip to BVH text (6 decimals) | 2.0 ms | 295 K frames/s |
| `write/glb` | Clip to binary glTF | 124 µs | 4.8 M frames/s |

Times are criterion's middle estimate.

## Reading the numbers

- A typical generated clip, up to about 200 frames, converts from joint
  positions to GLB in about 1 ms.
- Inverse kinematics is the most expensive step: per frame it fits two
  rotations with an eigen solver and solves every other joint in closed
  form.
- BVH output is dominated by formatting numbers as fixed-point text; GLB
  stores binary floats and is about 16 times faster.
- Everything runs on one thread. Clips are short, so parallelism has not
  been needed.
