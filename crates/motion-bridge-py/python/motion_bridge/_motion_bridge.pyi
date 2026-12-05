"""Type stubs for the motion_bridge extension module."""

import os
from typing import Literal, final

import numpy as np
import numpy.typing as npt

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
__version__: str

_Layout = Literal["smpl24", "body22"]
_UpAxis = Literal["y", "z", "Y", "Z"]
_BoneLengths = Literal["data", "skeleton"]
_Twist = Literal["natural", "minimal"]
_RigNaming = Literal["mixamo", "unreal"]
_RotationOrder = Literal[
    "xyz", "xzy", "yxz", "yzx", "zxy", "zyx", "XYZ", "XZY", "YXZ", "YZX", "ZXY", "ZYX"
]
_Units = Literal["m", "cm", "mm"]
_StrPath = str | os.PathLike[str]

@final
class Skeleton:
    """Joint names, parents and rest offsets (meters, Y up)."""

    @staticmethod
    def from_json(json: str) -> Skeleton:
        """Parses a skeleton from JSON, in the format of :meth:`to_json`."""

    @staticmethod
    def default(layout: _Layout = "smpl24") -> Skeleton:
        """Returns the approximate default skeleton of an SMPL layout."""

    def to_json(self) -> str:
        """Serializes the skeleton to JSON."""

    @property
    def joint_names(self) -> list[str]:
        """The joint names, root first."""

    @property
    def parents(self) -> list[int | None]:
        """The parent index of every joint, ``None`` for the root."""

    @property
    def offsets(self) -> npt.NDArray[np.float64]:
        """The rest offsets, shape ``(joints, 3)``, in meters."""

    def __len__(self) -> int: ...

@final
class PositionError:
    """How far a clip's joints are from the joint positions it was made from."""

    @property
    def mean(self) -> float:
        """Mean distance over all joints and frames, in meters."""

    @property
    def max(self) -> float:
        """Largest distance, in meters."""

    @property
    def frame(self) -> int:
        """Frame of the largest distance."""

    @property
    def joint(self) -> str:
        """Name of the joint with the largest distance."""

@final
class Clip:
    """An animation: skeleton, frame rate, root translations and joint rotations."""

    @property
    def fps(self) -> float:
        """Frames per second."""

    @property
    def frame_count(self) -> int:
        """Number of frames."""

    @property
    def joint_count(self) -> int:
        """Number of joints."""

    @property
    def joint_names(self) -> list[str]:
        """The joint names, root first."""

    @property
    def skeleton(self) -> Skeleton:
        """The skeleton."""

    @property
    def root_translations(self) -> npt.NDArray[np.float64]:
        """Root translation of every frame, shape ``(frames, 3)``, in meters."""

    @property
    def rotations(self) -> npt.NDArray[np.float64]:
        """Local joint rotations, shape ``(frames, joints, 4)``, as ``(x, y, z, w)``."""

    @property
    def position_error(self) -> PositionError | None:
        """For clips made from joint positions, how closely they are followed."""

    def joint_positions(self) -> npt.NDArray[np.float64]:
        """World position of every joint, shape ``(frames, joints, 3)``, in meters."""

    def to_bvh(
        self,
        *,
        rotation_order: _RotationOrder = "zxy",
        units: _Units = "cm",
        precision: int = 6,
    ) -> str:
        """Returns the clip as BVH text."""

    def save_bvh(
        self,
        path: _StrPath,
        *,
        rotation_order: _RotationOrder = "zxy",
        units: _Units = "cm",
        precision: int = 6,
    ) -> None:
        """Writes the clip as a BVH file."""

    def to_glb(self, *, animation_name: str = "motion") -> bytes:
        """Returns the clip as the bytes of a binary glTF (GLB) file."""

    def save_glb(self, path: _StrPath, *, animation_name: str | None = None) -> None:
        """Writes the clip as a GLB file; the animation is named after the file by default."""

    def save(self, path: _StrPath) -> None:
        """Writes the clip as BVH or GLB, chosen by the file extension."""

    def rename_joints(self, names: _RigNaming | dict[str, str]) -> Clip:
        """Returns a copy with joints renamed for a rig, or by a dict of names."""

def read_smpl(
    path: _StrPath,
    *,
    layout: _Layout | None = None,
    fps: float | None = None,
    up: _UpAxis = "y",
    skeleton: Skeleton | None = None,
) -> Clip:
    """Reads SMPL-family pose parameters from a ``.npz`` or ``.npy`` file."""

def from_smpl(
    poses: npt.ArrayLike,
    trans: npt.ArrayLike | None = None,
    *,
    fps: float | None = None,
    layout: _Layout | None = None,
    up: _UpAxis = "y",
    skeleton: Skeleton | None = None,
) -> Clip:
    """Converts axis-angle poses, ``(frames, joints * 3)`` or ``(frames, joints, 3)``."""

def read_joints(
    path: _StrPath,
    *,
    layout: _Layout | None = None,
    fps: float | None = None,
    up: _UpAxis = "y",
    skeleton: Skeleton | None = None,
    bone_lengths: _BoneLengths = "data",
    twist: _Twist = "natural",
) -> Clip:
    """Reads joint positions from a ``.npy`` or ``.npz`` file and recovers rotations."""

def from_joints(
    positions: npt.ArrayLike,
    *,
    fps: float | None = None,
    layout: _Layout | None = None,
    up: _UpAxis = "y",
    skeleton: Skeleton | None = None,
    bone_lengths: _BoneLengths = "data",
    twist: _Twist = "natural",
) -> Clip:
    """Recovers rotations from positions, ``(frames, joints, 3)`` or ``(frames, joints * 3)``."""

def joint_map(names: _RigNaming) -> list[tuple[str, str]]:
    """Returns a built-in joint map as ``(name, new name)`` pairs."""
