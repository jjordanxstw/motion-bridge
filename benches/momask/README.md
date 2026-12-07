# Comparison with MoMask's converter

These scripts compare motion-bridge with the converter that
[MoMask](https://github.com/EricGuo5513/momask-codes) (MIT license) uses to
turn its generated joint positions into BVH files: `Joint2BVHConvertor`,
an iterative IK on a fixed skeleton. Both convert the same clips, which
MoMask itself generates. The results are in
[docs/benchmarks.md](../../docs/benchmarks.md#against-momasks-converter).

Nothing here is needed to build or use motion-bridge, and no MoMask code is
copied: `generate.py` imports it from your own checkout.

## Steps

1. **MoMask.** Clone momask-codes, set up its Python environment and download
   its pretrained checkpoints as its README describes. A CUDA GPU makes
   generation fast, but a CPU works.
2. **Generate.** With MoMask's environment, generate 80 clips (40 prompts,
   two seeds, 40 to 196 frames at 20 fps) and convert each with MoMask's
   converter at 10 and 100 iterations, its default:

   ```bash
   python benches/momask/generate.py PATH/TO/momask-codes --out data
   ```

3. **Build motion-bridge** in release mode:

   ```bash
   cargo build --release -p motion-bridge-cli
   ```

4. **Evaluate.** With any Python that has NumPy and SciPy:

   ```bash
   python benches/momask/evaluate.py --exe target/release/motion-bridge --data data
   python benches/momask/summarize.py data/results.json
   ```

   `evaluate.py` converts every clip with the CLI to BVH and GLB, timing
   each as the median of five whole CLI runs (process start-up included).
   It then reads every BVH file, motion-bridge's and MoMask's, back with one
   BVH reader and forward kinematics, and measures each joint's distance
   from the generated input. As a check of that reader, it compares
   MoMask's BVH files with the joint positions MoMask's converter
   reconstructs itself.

The generated clips are not committed: they come from a model trained on
HumanML3D, whose motion data has its own license terms.

## What is measured

- **MPJPE:** mean distance between each joint of the converted clip and
  the generated input, over all joints and frames, in millimeters. A BVH
  skeleton is rigid while generated motion changes its bone lengths from
  frame to frame, so no converter reaches zero.
- **Bone-length wobble:** how much the generated bone lengths change within
  a clip: each bone's mean distance from its own mean length, averaged over
  the bones.
- **Time:** motion-bridge as a command-line process per clip; MoMask's
  converter as one Python call per clip, with Python's start-up and model
  loading excluded.
