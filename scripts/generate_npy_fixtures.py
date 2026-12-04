"""Generate the small NumPy files that the motion-bridge tests read.

The files check the built-in .npy/.npz reader against what NumPy itself
writes. Run from anywhere (requires numpy):

    python scripts/generate_npy_fixtures.py
"""

from pathlib import Path

import numpy as np

OUT = (
    Path(__file__).resolve().parent.parent
    / "crates"
    / "motion-bridge"
    / "tests"
    / "fixtures"
    / "numpy"
)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)

    grid = (np.arange(6, dtype="<f4") / 4).reshape(2, 3)
    np.save(OUT / "f4_c.npy", grid)
    np.save(
        OUT / "f8_be_fortran.npy",
        np.asfortranarray(np.arange(6, dtype=">f8").reshape(2, 3)),
    )
    np.save(OUT / "i2_3d.npy", np.arange(-12, 12, dtype="<i2").reshape(2, 3, 4))
    np.save(OUT / "scalar.npy", np.array(30.0))
    np.save(OUT / "bool.npy", np.array([True, False, True]))
    for major in (2, 3):
        with open(OUT / f"f4_v{major}.npy", "wb") as file:
            np.lib.format.write_array(file, grid, version=(major, 0))

    # A string array sits next to the numeric ones, as in real motion files.
    arrays = {"poses": grid, "fps": np.array(20), "name": np.array("walk")}
    np.savez(OUT / "arrays.npz", **arrays)
    np.savez_compressed(OUT / "arrays_compressed.npz", **arrays)


if __name__ == "__main__":
    main()
