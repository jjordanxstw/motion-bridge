"""Convert the clips of generate.py with motion-bridge and score both converters.

    python evaluate.py --exe target/release/motion-bridge --data data

Needs NumPy and SciPy. For every clip in <data>/clips.json:

- converts the generated joint positions with the motion-bridge CLI to BVH
  (bone lengths measured in the data), to GLB, and to BVH with the default
  skeleton's own bone lengths, timing each run end to end: the median of
  several whole CLI runs, process start-up included;
- reads every BVH file back, motion-bridge's and MoMask's, with the same
  BVH reader and forward kinematics, and measures the distance of every
  joint from the generated input.

Writes <data>/results.json; summarize.py turns it into the tables of
docs/benchmarks.md.
"""

from __future__ import annotations

import argparse
import json
import statistics
import subprocess
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

SMPL22 = [
    "pelvis", "left_hip", "right_hip", "spine1", "left_knee", "right_knee", "spine2",
    "left_ankle", "right_ankle", "spine3", "left_foot", "right_foot", "neck",
    "left_collar", "right_collar", "head", "left_shoulder", "right_shoulder",
    "left_elbow", "right_elbow", "left_wrist", "right_wrist",
]  # fmt: skip
SMPL22_PARENTS = [
    -1,
    0,
    0,
    0,
    1,
    2,
    3,
    4,
    5,
    6,
    7,
    8,
    9,
    9,
    9,
    12,
    13,
    14,
    16,
    17,
    18,
    19,
]
# MoMask's Joint2BVHConvertor writes joint i of its BVH from SMPL joint
# MOMASK_ORDER[i].
MOMASK_ORDER = [
    0,
    1,
    4,
    7,
    10,
    2,
    5,
    8,
    11,
    3,
    6,
    9,
    12,
    15,
    13,
    16,
    18,
    20,
    14,
    17,
    19,
    21,
]
METHODS = ["motion_bridge", "motion_bridge_template", "momask_it10", "momask_it100"]


def read_bvh(path: Path) -> tuple[list[str], np.ndarray]:
    """Return the joint names and world joint positions [frames, joints, 3]."""
    tokens = path.read_text().split()
    names: list[str] = []
    parents: list[int] = []
    offsets: list[list[float]] = []
    channels: list[list[str]] = []
    stack: list[int] = []
    i, end_site = 0, False
    while tokens[i] != "MOTION":
        token = tokens[i]
        if token in ("ROOT", "JOINT"):
            names.append(tokens[i + 1])
            parents.append(stack[-1] if stack else -1)
            i += 2
        elif token == "End":
            end_site = True
            i += 2
        elif token == "{":
            stack.append(-2 if end_site else len(names) - 1)
            i += 1
        elif token == "}":
            if stack.pop() == -2:
                end_site = False
            i += 1
        elif token == "OFFSET":
            if not end_site:
                offsets.append([float(x) for x in tokens[i + 1 : i + 4]])
            i += 4
        elif token == "CHANNELS":
            count = int(tokens[i + 1])
            channels.append(tokens[i + 2 : i + 2 + count])
            i += 2 + count
        else:
            i += 1
    # MOTION Frames: <n> Frame Time: <t> <values...>
    frames = int(tokens[i + 2])
    values = np.array(tokens[i + 6 :], dtype=np.float64).reshape(frames, -1)
    rest = np.array(offsets)
    positions = np.zeros((frames, len(names), 3))
    rotations: list[Rotation] = []
    column = 0
    for joint, joint_channels in enumerate(channels):
        block = values[:, column : column + len(joint_channels)]
        column += len(joint_channels)
        local = np.tile(rest[joint], (frames, 1))
        for k, channel in enumerate(joint_channels):
            if channel.endswith("position"):
                local[:, "XYZ".index(channel[0])] = block[:, k]
        axes = "".join(c[0] for c in joint_channels if c.endswith("rotation"))
        angles = block[:, [k for k, c in enumerate(joint_channels) if c.endswith("rotation")]]
        rotation = Rotation.from_euler(axes, angles, degrees=True)
        parent = parents[joint]
        if parent < 0:
            positions[:, joint] = local
            rotations.append(rotation)
        else:
            positions[:, joint] = positions[:, parent] + rotations[parent].apply(local)
            rotations.append(rotations[parent] * rotation)
    return names, positions


def timed(exe: str, args: list[str], repeats: int) -> float:
    """Return the median wall time of running the CLI ``repeats`` times."""
    times = []
    for _ in range(repeats):
        start = time.perf_counter()
        done = subprocess.run([exe, *args], capture_output=True, text=True, check=False)
        times.append(time.perf_counter() - start)
        if done.returncode != 0:
            raise RuntimeError(done.stderr)
    return statistics.median(times)


def errors_mm(predicted: np.ndarray, target: np.ndarray) -> np.ndarray:
    """Distance of every joint in every frame, in millimeters."""
    return np.linalg.norm(predicted - target, axis=-1) * 1000.0


def bone_wobble_mm(joints: np.ndarray) -> float:
    """Mean distance of each bone's length from its mean over the clip, in mm."""
    lengths = np.stack(
        [
            np.linalg.norm(joints[:, j] - joints[:, SMPL22_PARENTS[j]], axis=-1)
            for j in range(1, len(SMPL22))
        ],
        axis=1,
    )
    return float(np.abs(lengths - lengths.mean(axis=0)).mean() * 1000.0)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--exe", required=True, help="path to the motion-bridge CLI")
    parser.add_argument("--data", type=Path, default=Path("data"), help="folder of generate.py")
    parser.add_argument("--repeats", type=int, default=5, help="CLI runs per timing")
    args = parser.parse_args()
    data: Path = args.data
    exe = str(Path(args.exe).resolve())
    version = subprocess.run(
        [exe, "--version"], capture_output=True, text=True, check=True
    ).stdout.strip()

    clips = json.loads((data / "clips.json").read_text(encoding="utf-8"))
    out = data / "motion_bridge"
    out.mkdir(exist_ok=True)
    startup = statistics.median(timed(exe, ["--version"], 1) for _ in range(2 * args.repeats))
    per_joint: dict[str, list[np.ndarray]] = {method: [] for method in METHODS}
    for clip in clips:
        name = clip["name"]
        source = data / "joints" / f"{name}.npy"
        target = np.load(source).astype(np.float64)
        common = ["convert", str(source), "--from", "joints", "--fps", "20"]
        bvh = out / f"{name}.bvh"
        template_bvh = out / f"{name}_template.bvh"
        clip["motion_bridge_bvh_seconds"] = timed(
            exe, [*common, "-o", str(bvh), "--units", "m"], args.repeats
        )
        clip["motion_bridge_glb_seconds"] = timed(
            exe, [*common, "-o", str(out / f"{name}.glb")], args.repeats
        )
        clip["motion_bridge_template_seconds"] = timed(
            exe,
            [
                *common,
                "-o",
                str(template_bvh),
                "--units",
                "m",
                "--bone-lengths",
                "skeleton",
            ],
            args.repeats,
        )
        clip["bone_wobble_mm"] = bone_wobble_mm(target)

        for method, path in (
            ("motion_bridge", bvh),
            ("motion_bridge_template", template_bvh),
        ):
            names, positions = read_bvh(path)
            order = [names.index(joint) for joint in SMPL22]
            error = errors_mm(positions[:, order], target)
            clip[f"{method}_mpjpe_mm"] = float(error.mean())
            clip[f"{method}_max_mm"] = float(error.max())
            per_joint[method].append(error.mean(axis=0))
        for iterations in (10, 100):
            method = f"momask_it{iterations}"
            _, positions = read_bvh(data / "momask" / f"{name}_it{iterations}.bvh")
            smpl = np.empty_like(positions)
            smpl[:, MOMASK_ORDER] = positions
            error = errors_mm(smpl, target)
            clip[f"{method}_mpjpe_mm"] = float(error.mean())
            clip[f"{method}_max_mm"] = float(error.max())
            per_joint[method].append(error.mean(axis=0))
            # The shared reader must agree with MoMask's own reconstruction.
            own = np.load(data / "momask" / f"{name}_it{iterations}_glb.npy")
            clip[f"{method}_reader_check_mm"] = float(errors_mm(smpl, own).max())
        print(
            f"{name} {clip['frames']:3d} frames  motion-bridge "
            f"{clip['motion_bridge_bvh_seconds'] * 1000:6.1f} ms "
            f"{clip['motion_bridge_mpjpe_mm']:6.2f} mm | MoMask (100 iterations) "
            f"{clip['momask_it100_seconds']:.2f} s {clip['momask_it100_mpjpe_mm']:6.2f} mm",
            flush=True,
        )

    result = {
        "motion_bridge_version": version,
        "startup_seconds": startup,
        "joints": SMPL22,
        "per_joint_mm": {
            method: np.mean(values, axis=0).round(3).tolist()
            for method, values in per_joint.items()
        },
        "clips": clips,
    }
    (data / "results.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    print(f"wrote {data / 'results.json'}")


if __name__ == "__main__":
    main()
