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

## Canonical representation *(planned)*

Described in
[ADR 0002](adr/0002-canonical-motion-representation.md).

- **`Skeleton`:** joint names, parent indices (a tree stored as an array) and
  rest-pose offsets.
- **`MotionClip`:** frame rate, root translation per frame and the local
  rotation of every joint per frame, stored as unit quaternions.
- **Conventions:** right-handed, Y-up, meters. Readers and writers convert
  from and to each format's own conventions (up axis, units, Euler order).

## Crates

| Crate | Purpose | Status |
|---|---|---|
| `motion-bridge` | Core types, rotation math, readers and writers | Skeleton |
| `motion-bridge-cli` | `motion-bridge` command-line tool | Skeleton |
| `motion-bridge-py` | Python bindings (PyO3, maturin) | *(planned, Phase 4)* |
| `motion-bridge-wasm` | WebAssembly bindings and browser previewer | *(planned, Phase 5)* |

Candidate dependencies for the core crate: `glam` for vector and quaternion
math, `npyz` for reading NumPy files, and `gltf-json` for writing glTF. Each
will be confirmed when its phase starts.

## Testing strategy

| Kind | What it checks |
|---|---|
| Unit tests | Rotation conversions, skeleton traversal, format parsing |
| Property tests *(planned)* | Conversions round-trip within tolerance for random rotations (`proptest`) |
| Golden files *(planned)* | Writers produce byte-for-byte stable output for known clips |
| Round trips *(planned)* | Write BVH, read it back, compare with the original clip |
| External validation *(planned)* | Khronos glTF Validator runs on generated GLB files in CI |
| Benchmarks *(planned)* | `criterion` benchmarks for conversion throughput |
