# motion-bridge for Python

Convert the output of text-to-motion models, SMPL pose parameters or joint
positions, into **BVH** and **glTF/GLB** files, without Blender. This is the
Python interface to the [motion-bridge](https://github.com/jjordanxstw/motion-bridge)
Rust library.

```python
import numpy as np
import motion_bridge as mb

# SMPL-family parameters from a file, or from arrays
clip = mb.read_smpl("walk.npz")
clip = mb.from_smpl(poses, trans, fps=30)          # poses: (frames, 72)

# Joint positions, (frames, 22, 3) as in HumanML3D; rotations are recovered
clip = mb.read_joints("dance.npy")
clip = mb.from_joints(positions, fps=20)
print(clip.position_error)                         # how closely it follows the input

# Rename joints for Mixamo or Unreal Engine, then save
clip.rename_joints("mixamo").save("dance.glb")
clip.save_bvh("dance.bvh", units="cm", rotation_order="zxy")

# Inspect the data as NumPy arrays
clip.rotations         # (frames, joints, 4) quaternions (x, y, z, w)
clip.joint_positions() # (frames, joints, 3) in meters
```

Coordinates are right-handed and Y-up, in meters. Pass `up="z"` for Z-up
data such as AMASS.

The default skeleton is hand-authored and approximate; it contains no data
from the SMPL body model. See the repository for details and the license
(MIT or Apache-2.0).
