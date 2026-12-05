"""Convert text-to-motion model output into BVH and glTF.

Read SMPL-family pose parameters with :func:`read_smpl` or
:func:`from_smpl`, or joint positions with :func:`read_joints` or
:func:`from_joints`, and save the resulting :class:`Clip` as BVH or GLB.
"""

from motion_bridge._motion_bridge import (
    Clip,
    PositionError,
    Skeleton,
    __version__,
    from_joints,
    from_smpl,
    joint_map,
    read_joints,
    read_smpl,
)

__all__ = [
    "Clip",
    "PositionError",
    "Skeleton",
    "__version__",
    "from_joints",
    "from_smpl",
    "joint_map",
    "read_joints",
    "read_smpl",
]
