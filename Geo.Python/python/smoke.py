"""Verify that an installed CamberCAD wheel can build and export a solid."""

import math
from pathlib import Path
from tempfile import TemporaryDirectory

from camber import Part


def build():
    part = Part((-10, -10, -10), (10, 10, 10), tolerance=0.01)
    return part, part.cuboid((0, 0, 0), (2, 3, 4), name="smoke")


if __name__ == "__main__":
    part, solid = build()
    if not solid.is_watertight() or not math.isclose(solid.volume(), 24, abs_tol=0.001):
        raise RuntimeError("The smoke-test cuboid has unexpected geometry")
    with TemporaryDirectory() as output:
        path = Path(output) / "smoke.stl"
        solid.save_stl(str(path))
        if path.stat().st_size != 84 + 12 * 50:
            raise RuntimeError("The smoke-test STL does not contain 12 triangles")
    print("CamberCAD native geometry and STL export passed.")
