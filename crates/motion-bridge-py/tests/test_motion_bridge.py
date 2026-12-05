"""Tests for the motion_bridge Python package."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

import motion_bridge as mb


def walk_poses(frames: int = 4, joints: int = 24) -> tuple[np.ndarray, np.ndarray]:
    """Axis-angle poses with a swinging, bending left leg, and a translation."""
    poses = np.zeros((frames, joints, 3))
    t = np.linspace(0.0, 1.0, frames)
    poses[:, 1, 0] = -0.6 * t  # left hip swings forward
    poses[:, 4, 0] = 1.0 * t  # left knee bends
    poses[:, 0, 1] = 0.3 * t  # pelvis turns
    trans = np.stack([np.zeros(frames), np.full(frames, 0.9), 0.5 * t], axis=1)
    return poses.reshape(frames, joints * 3), trans


def test_version_matches_the_crate() -> None:
    assert mb.__version__ == "0.1.0"


def test_from_smpl_builds_a_clip() -> None:
    poses, trans = walk_poses()
    clip = mb.from_smpl(poses, trans, fps=30)
    assert clip.frame_count == 4
    assert clip.fps == 30.0
    assert clip.joint_count == 24
    assert clip.joint_names[:3] == ["pelvis", "left_hip", "right_hip"]
    assert clip.root_translations.shape == (4, 3)
    np.testing.assert_allclose(clip.root_translations, trans, atol=1e-12)
    assert clip.rotations.shape == (4, 24, 4)
    assert clip.position_error is None
    assert repr(clip) == "Clip(frames=4, fps=30, joints=24)"


def test_rotations_are_unit_quaternions_with_w_last() -> None:
    clip = mb.from_smpl(np.zeros((2, 66)))
    np.testing.assert_allclose(np.linalg.norm(clip.rotations, axis=-1), 1.0)
    np.testing.assert_allclose(clip.rotations[..., 3], 1.0)
    assert clip.fps == 20.0
    assert clip.joint_count == 22


def test_from_smpl_accepts_other_dtypes_and_shapes() -> None:
    poses, _ = walk_poses(joints=22)
    reference = mb.from_smpl(poses).rotations
    as_float32 = mb.from_smpl(poses.astype(np.float32)).rotations
    np.testing.assert_allclose(as_float32, reference, atol=1e-6)
    nested = mb.from_smpl(poses.reshape(4, 22, 3).tolist()).rotations
    np.testing.assert_allclose(nested, reference)


def test_read_smpl_reads_archives(tmp_path: Path) -> None:
    poses, trans = walk_poses()
    path = tmp_path / "walk.npz"
    np.savez(path, poses=poses, trans=trans, mocap_framerate=np.array(60.0))
    clip = mb.read_smpl(path)
    assert clip.fps == 60.0
    assert clip.frame_count == 4
    body = mb.read_smpl(str(path), layout="body22", fps=12.5)
    assert body.joint_count == 22
    assert body.fps == 12.5


def test_z_up_data_is_turned_to_y_up() -> None:
    poses = np.zeros((1, 72))
    trans = np.array([[0.0, 0.0, 1.0]])
    clip = mb.from_smpl(poses, trans, up="z")
    np.testing.assert_allclose(clip.root_translations[0], [0.0, 1.0, 0.0], atol=1e-12)


def test_joint_positions_round_trip_through_inverse_kinematics() -> None:
    poses, trans = walk_poses(frames=6, joints=22)
    original = mb.from_smpl(poses, trans, fps=30)
    positions = original.joint_positions()
    assert positions.shape == (6, 22, 3)

    clip = mb.from_joints(positions, fps=30)
    np.testing.assert_allclose(clip.joint_positions(), positions, atol=1e-9)
    error = clip.position_error
    assert error is not None
    assert error.max < 1e-9 and error.mean < 1e-9
    assert error.joint in clip.joint_names
    assert 0 <= error.frame < 6

    flat = mb.from_joints(positions.reshape(6, 66), fps=30)
    np.testing.assert_allclose(flat.joint_positions(), positions, atol=1e-9)


def test_read_joints_reads_npy_files(tmp_path: Path) -> None:
    poses, trans = walk_poses(joints=22)
    positions = mb.from_smpl(poses, trans).joint_positions()
    path = tmp_path / "dance.npy"
    np.save(path, positions)
    clip = mb.read_joints(path)
    assert clip.fps == 20.0
    np.testing.assert_allclose(clip.joint_positions(), positions, atol=1e-9)
    minimal = mb.read_joints(path, twist="minimal", bone_lengths="skeleton")
    assert minimal.frame_count == 4


def test_joint_options_are_checked() -> None:
    positions = np.zeros((2, 22, 3))
    positions[:, :, 1] = np.arange(22) * 0.1
    with pytest.raises(ValueError, match="invalid twist"):
        mb.from_joints(positions, twist="maximal")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="invalid bone_lengths"):
        mb.from_joints(positions, bone_lengths="guess")  # type: ignore[arg-type]


def test_writes_bvh() -> None:
    clip = mb.from_smpl(*walk_poses())
    text = clip.to_bvh()
    assert text.startswith("HIERARCHY\nROOT pelvis\n")
    assert "Frames: 4\n" in text
    metric = clip.to_bvh(units="m", rotation_order="xyz", precision=3)
    assert "CHANNELS 3 Xrotation Yrotation Zrotation" in metric


def test_saves_files_by_extension(tmp_path: Path) -> None:
    clip = mb.from_smpl(*walk_poses())
    clip.save(tmp_path / "walk.bvh")
    clip.save(tmp_path / "walk.glb")
    assert (tmp_path / "walk.bvh").read_text().startswith("HIERARCHY")
    glb = (tmp_path / "walk.glb").read_bytes()
    assert glb[:4] == b"glTF"
    # The animation is named after the file.
    assert b'"name":"walk"' in glb
    with pytest.raises(ValueError, match="use a .bvh or .glb file name"):
        clip.save(tmp_path / "walk.fbx")


def test_glb_bytes_and_options(tmp_path: Path) -> None:
    clip = mb.from_smpl(*walk_poses())
    glb = clip.to_glb(animation_name="stride")
    assert isinstance(glb, bytes)
    assert glb[:4] == b"glTF"
    assert b'"name":"stride"' in glb
    clip.save_glb(tmp_path / "a.glb", animation_name="custom")
    assert b'"name":"custom"' in (tmp_path / "a.glb").read_bytes()
    clip.save_bvh(tmp_path / "a.bvh", units="mm")
    assert (tmp_path / "a.bvh").exists()


def test_renames_joints() -> None:
    clip = mb.from_smpl(*walk_poses())
    mixamo = clip.rename_joints("mixamo")
    assert mixamo.joint_names[:2] == ["Hips", "LeftUpLeg"]
    np.testing.assert_array_equal(mixamo.rotations, clip.rotations)
    unreal = clip.rename_joints("unreal")
    assert unreal.joint_names[1] == "thigh_l"
    custom = clip.rename_joints({"pelvis": "Root", "head": "Skull"})
    assert custom.joint_names[0] == "Root"
    assert custom.joint_names[15] == "Skull"
    with pytest.raises(ValueError, match="invalid names"):
        clip.rename_joints("blender")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="none of the skeleton's joint names"):
        clip.rename_joints({"Hips": "Root"})
    with pytest.raises(ValueError):
        clip.rename_joints(42)  # type: ignore[arg-type]


def test_renaming_keeps_the_position_error() -> None:
    positions = mb.from_smpl(*walk_poses(joints=22)).joint_positions()
    clip = mb.from_joints(positions).rename_joints("mixamo")
    assert clip.position_error is not None
    assert clip.position_error.joint in clip.joint_names


def test_joint_map_lists_built_in_names() -> None:
    pairs = mb.joint_map("mixamo")
    assert len(pairs) == 24
    assert pairs[0] == ("pelvis", "Hips")
    assert dict(mb.joint_map("unreal"))["left_elbow"] == "lowerarm_l"


def test_skeletons() -> None:
    skeleton = mb.Skeleton.default("body22")
    assert len(skeleton) == 22
    assert skeleton.joint_names[0] == "pelvis"
    assert skeleton.parents[:3] == [None, 0, 0]
    assert skeleton.offsets.shape == (22, 3)
    assert repr(skeleton) == "Skeleton(joints=22)"
    copy = mb.Skeleton.from_json(skeleton.to_json())
    np.testing.assert_array_equal(copy.offsets, skeleton.offsets)
    assert len(mb.Skeleton.default()) == 24


def test_a_custom_skeleton_sets_offsets() -> None:
    skeleton = mb.Skeleton.default("body22")
    json = skeleton.to_json().replace("[0.09, -0.08, 0.0]", "[0.12, -0.1, 0.0]")
    custom = mb.Skeleton.from_json(json)
    clip = mb.from_smpl(np.zeros((1, 66)), skeleton=custom)
    np.testing.assert_allclose(clip.skeleton.offsets[1], [0.12, -0.1, 0.0])


def test_reports_invalid_input() -> None:
    with pytest.raises(ValueError, match="70"):
        mb.from_smpl(np.zeros((2, 70)))
    with pytest.raises(ValueError, match="trans"):
        mb.from_smpl(np.zeros((2, 72)), np.zeros((2, 2)))
    with pytest.raises(ValueError, match="frames"):
        mb.from_smpl(np.zeros((2, 72)), np.zeros((3, 3)))
    with pytest.raises(ValueError, match="looks like"):
        mb.from_joints(np.zeros((22, 3, 10)))
    with pytest.raises(ValueError, match="invalid up"):
        mb.from_smpl(np.zeros((1, 72)), up="x")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="invalid layout"):
        mb.from_smpl(np.zeros((1, 72)), layout="smpl22")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="invalid skeleton JSON"):
        mb.Skeleton.from_json("{")
    with pytest.raises(ValueError, match="invalid Euler order"):
        mb.from_smpl(np.zeros((1, 72))).to_bvh(rotation_order="abc")  # type: ignore[arg-type]


def test_missing_files_raise_file_not_found(tmp_path: Path) -> None:
    with pytest.raises(FileNotFoundError):
        mb.read_smpl(tmp_path / "missing.npz")
    with pytest.raises(FileNotFoundError):
        mb.read_joints(tmp_path / "missing.npy")
