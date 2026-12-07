"""Print the tables of docs/benchmarks.md from the results of evaluate.py.

    python summarize.py data/results.json

Needs NumPy.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

LABELS = {
    "motion_bridge": "motion-bridge",
    "motion_bridge_template": "motion-bridge, template bone lengths",
    "momask_it10": "MoMask converter, 10 iterations",
    "momask_it100": "MoMask converter, 100 iterations (its default)",
}


def table(header: list[str], rows: list[list[str]]) -> str:
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    lines += ["| " + " | ".join(row) + " |" for row in rows]
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("results", type=Path, help="results.json of evaluate.py")
    args = parser.parse_args()
    result = json.loads(args.results.read_text(encoding="utf-8"))
    clips = result["clips"]

    def column(key: str) -> np.ndarray:
        return np.array([clip[key] for clip in clips], dtype=np.float64)

    frames = column("frames")
    startup_ms = result["startup_seconds"] * 1000
    print(
        f"{len(clips)} clips, {int(frames.min())} to {int(frames.max())} frames; "
        f"{result['motion_bridge_version']}; process start-up {startup_ms:.1f} ms\n"
    )

    speed = [
        ("motion-bridge CLI, joints to BVH", column("motion_bridge_bvh_seconds")),
        ("motion-bridge CLI, joints to GLB", column("motion_bridge_glb_seconds")),
        ("MoMask converter, 10 iterations", column("momask_it10_seconds")),
        ("MoMask converter, 100 iterations", column("momask_it100_seconds")),
    ]
    reference = np.median(column("momask_it100_seconds"))
    print(
        table(
            [
                "Conversion",
                "Median per clip",
                "Slowest clip",
                "Speed-up over MoMask (100)",
            ],
            [
                [
                    name,
                    f"{np.median(s) * 1000:.1f} ms",
                    f"{s.max() * 1000:.1f} ms",
                    f"{reference / np.median(s):.0f}x",
                ]
                for name, s in speed
            ],
        )
    )
    print(f"\nmotion-bridge times include about {startup_ms:.0f} ms of process start-up.\n")

    rows = []
    for method, label in LABELS.items():
        error = column(f"{method}_mpjpe_mm")
        worst = column(f"{method}_max_mm")
        rows.append(
            [
                label,
                f"{np.median(error):.1f}",
                f"{error.mean():.1f}",
                f"{np.percentile(error, 90):.1f}",
                f"{worst.max():.0f}",
            ]
        )
    print(
        table(
            [
                "Converter",
                "Median MPJPE (mm)",
                "Mean MPJPE (mm)",
                "90th percentile (mm)",
                "Largest joint error (mm)",
            ],
            rows,
        )
    )
    ours = column("motion_bridge_mpjpe_mm")
    theirs = column("momask_it100_mpjpe_mm")
    print(f"\nmotion-bridge is more accurate on {(ours < theirs).sum()} of {len(clips)} clips.")
    wobble = column("bone_wobble_mm")
    print(
        f"Correlation of motion-bridge's MPJPE with bone-length wobble: "
        f"{np.corrcoef(ours, wobble)[0, 1]:.2f}; MoMask (100): "
        f"{np.corrcoef(theirs, wobble)[0, 1]:.2f}"
    )
    checks = [clip[f"momask_it{n}_reader_check_mm"] for clip in clips for n in (10, 100)]
    print(f"BVH reader against MoMask's own positions: at most {max(checks):.4f} mm\n")

    worst = sorted(clips, key=lambda clip: -clip["motion_bridge_mpjpe_mm"])[:5]
    print(
        table(
            [
                "Clip",
                "Prompt",
                "Bone wobble (mm)",
                "motion-bridge (mm)",
                "MoMask, 100 (mm)",
            ],
            [
                [
                    clip["name"],
                    clip["prompt"],
                    f"{clip['bone_wobble_mm']:.1f}",
                    f"{clip['motion_bridge_mpjpe_mm']:.1f}",
                    f"{clip['momask_it100_mpjpe_mm']:.1f}",
                ]
                for clip in worst
            ],
        )
    )


if __name__ == "__main__":
    main()
