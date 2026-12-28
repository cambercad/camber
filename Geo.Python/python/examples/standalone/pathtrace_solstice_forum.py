"""Solstice Forum: rising copper crescents around a sky-lit public court."""

import argparse
from math import cos, radians, sin, tau
from pathlib import Path

import numpy as np

from camber import Frame, Part
from camber.render import (
    MaterialRecipe, RenderCamera, RenderEnvironment, RenderMaterial, RenderMesh, RenderScene,
    get_backend, scene_from_obj,
)


CAMERA = RenderCamera((25700, -33100, 15200), (0, 0, 3650), fov_deg=43)
SKY = RenderEnvironment(
    sun_direction=(-0.45, -0.5, 0.74), grayscale=0, haze=0.025, saturation=1.22,
    horizon_blur=0.25, red_blue_shift=-0.16, exposure=0.77, contrast=1.08,
)
MATERIALS = {
    "court": RenderMaterial("court", (1, 1, 1), roughness=0.83, checker_tiles=(1, 1), checker_scale=0.58),
    "concrete": RenderMaterial("concrete", (0.72, 0.72, 0.72), recipe=MaterialRecipe("Concrete034", seed=11)),
    "marble": RenderMaterial("marble", (0.81, 0.82, 0.83), recipe=MaterialRecipe("Marble012", seed=23)),
    "timber": RenderMaterial("timber", (0.63, 0.38, 0.19), recipe=MaterialRecipe("WoodFloor071", seed=37)),
    "copper": RenderMaterial("copper", (0.88, 0.51, 0.28),
                             recipe=MaterialRecipe("metal/copper", seed=41, parameters={"finish": "brushed"})),
    "dark": RenderMaterial("dark", (0.12, 0.15, 0.17), roughness=0.31, metallic=0.54),
    "glass": RenderMaterial("glass", (0.93, 0.98, 1), roughness=0.012, transmission=1, ior=1.52),
    "water": RenderMaterial("water", (0.23, 0.50, 0.54), roughness=0.022, transmission=0.83, ior=1.33),
    "light": RenderMaterial("light", (0.99, 0.88, 0.68), emissive=(1.9, 1.15, 0.52)),
}
REPEAT_MM = {"concrete": 3100, "marble": 2400, "timber": 1800, "copper": 4600}


def build_forum():
    """Create the structure from CAD lofts, extrusions, cylinders and booleans."""
    part = Part((-23000, -19500, -1000), (23000, 19500, 13000), tolerance=3)
    groups = {}

    def add(material, solid):
        if material not in groups:
            groups[material] = part.assembly(name=material)
        groups[material].add_part(solid)

    def cylinder(x, y, z, radius, height, name):
        return part.cylinder((x, y, z), radius, height, name=name, max_deviation=9)

    def ring(material, name, outer, inner, z, height):
        a = cylinder(0, 0, z, outer, height, name + "_blank")
        b = cylinder(0, 0, z - 10, inner, height + 20, name + "_void")
        solid = part.subtract(a, b, name=name)
        expected = np.pi * (outer**2 - inner**2) * height
        if abs(solid.volume() - expected) > 0.015 * expected:
            raise RuntimeError(f"Incorrect CAD volume for {name}")
        add(material, solid)

    def beam(material, start, end, radius, name):
        axis = np.subtract(end, start)
        length = np.linalg.norm(axis)
        z = axis / length
        x = np.cross((1, 0, 0), z)
        x /= np.linalg.norm(x)
        add(material, part.cylinder(Frame(start, x=x, y=np.cross(z, x), z=z),
                                    radius, length, name=name, max_deviation=7))

    # A sequence of descending circular seats contains the reflecting oculus.
    ring("concrete", "outer_terrace", 15400, 7650, 0, 1080)
    ring("marble", "seat_1", 7670, 6960, 0, 810)
    ring("marble", "seat_2", 6970, 6260, 0, 545)
    ring("marble", "seat_3", 6270, 5560, 0, 295)
    add("dark", cylinder(0, 0, 5, 5560, 40, "oculus_pool_bed"))
    add("water", cylinder(0, 0, 47, 5557, 147, "oculus_water"))
    add("marble", cylinder(0, 0, 50, 2150, 285, "island_stage"))
    add("copper", cylinder(0, 0, 335, 170, 3170, "solar_gnomon"))
    add("marble", part.cuboid((1950, -730, 295), (5710, 730, 338), name="stage_bridge"))

    # Broad stairs in the two gaps make the raised forum publicly accessible.
    for sign in (-1, 1):
        for i in range(6):
            outer, half_width = 18820 - i * 570, 3350 - i * 120
            x0, x1 = sorted((sign * 14850, sign * outer))
            step = part.cuboid((x0, -half_width, 0), (x1, half_width, 154 * (i + 1)),
                               name=f"approach_{sign}_{i}")
            add("marble", step)

    # Each wing opens low towards an entrance and rises in a smooth sweep.
    # Lofted sections are radial, so every panel twists as well as climbs.
    for wing, (start, end, rise) in enumerate(((12, 172, 4900), (192, 348, 3600))):
        a, b = radians(start), radians(end)

        def form(t):
            lifting = t if wing == 0 else 1 - t
            crown = sin(np.pi * t)
            return (a + (b - a) * t, 6550 + 1000 * crown,
                    13900 + 1250 * crown, 4150 + rise * lifting + 420 * crown)

        def section(t, offset, depth, width=1.0):
            angle, inner, outer, z = form(t)
            ca, sa = cos(angle), sin(angle)
            pose = Frame(x=(ca, sa, 0), y=(0, 0, 1), z=(sa, -ca, 0))
            sketch = part.sketch(frame=pose)
            outer = inner + (outer - inner) * width
            flare = (outer - inner) * (0.21 + 0.08 * sin(tau * t))
            points = ((inner, z + offset), (outer, z + offset + flare),
                      (outer, z + offset + flare + depth), (inner, z + offset + depth))
            for p, q in zip(points, points[1:] + points[:1]):
                sketch.add_line(p, q)
            return sketch

        spans = 10
        for i in range(spans):
            # Narrow shadow joints reveal the individually formed panels.
            low, high = (i + 0.002) / spans, (i + 0.998) / spans
            ts = np.linspace(low, high, 4)
            shell = part.loft([section(t, 0, 285) for t in ts],
                              name=f"copper_wing_{wing}_{i:02}", max_deviation=24)
            liner = part.loft([section(t, -155, 140, 0.94) for t in ts],
                               name=f"timber_soffit_{wing}_{i:02}", max_deviation=24)
            if shell.volume() <= 0 or liner.volume() <= 0:
                raise RuntimeError("The canopy loft did not produce two closed solids")
            add("copper", shell)
            add("timber", liner)
            # A continuous thin light line traces the edge facing the water.
            add("light", part.loft([section(t, -182, 24, 0.011) for t in ts],
                                  name=f"edge_light_{wing}_{i:02}", max_deviation=28))

        for i, t in enumerate(np.linspace(0.10, 0.90, 8)):
            angle, inner, outer, z = form(t)
            xy = lambda r, delta=0: (r * cos(angle + delta), r * sin(angle + delta))
            beam("dark", (*xy(11150), 1075), (*xy(10400, -0.028), z + 585),
                 150, f"strut_{wing}_{i:02}_a")
            beam("dark", (*xy(11150), 1075), (*xy(12200, 0.033), z + 930),
                 115, f"strut_{wing}_{i:02}_b")

        # A low curved wind screen preserves long views through the forum.
        glaziers = np.linspace(a + 0.15, b - 0.15, 17)
        for i, (left, right) in enumerate(zip(glaziers, glaziers[1:])):
            p = 13000 * np.array((cos(left), sin(left)))
            q = 13000 * np.array((cos(right), sin(right)))
            chord = q - p
            length = np.linalg.norm(chord)
            ux, uy = chord / length
            center = (*((p + q) / 2), 1080)
            pose = Frame(center, x=(ux, uy, 0), y=(-uy, ux, 0))
            add("glass", part.cuboid(pose, (length - 35, 38, 2900), name=f"windscreen_{wing}_{i:02}"))
            add("dark", cylinder(*p, 1080, 45, 2960, f"mullion_{wing}_{i:02}"))
    return groups


def textured_mesh(meshes, material):
    offsets = np.cumsum([0] + [len(mesh.positions) for mesh in meshes[:-1]], dtype=np.uint32)
    positions = np.concatenate([mesh.positions for mesh in meshes])
    indices = np.concatenate([mesh.indices + offset for mesh, offset in zip(meshes, offsets)])
    normals = np.concatenate([mesh.normals for mesh in meshes])
    if material not in REPEAT_MM:
        return RenderMesh(positions, indices, normals, material=material)

    # Project each CAD triangle on its dominant plane in world units so the
    # same marble/concrete scale survives across differently sized CAD faces.
    points = positions[indices]
    facing = np.cross(points[:, 1] - points[:, 0], points[:, 2] - points[:, 0])
    dominant = np.argmax(abs(facing), axis=1)
    uv = np.empty(points.shape[:2] + (2,), dtype=np.float32)
    for axis, (u, v) in enumerate(((1, 2), (2, 0), (0, 1))):
        mask = dominant == axis
        uv[mask, :, 0] = points[mask, :, u] * np.where(facing[mask, axis] < 0, -1, 1)[:, None]
        uv[mask, :, 1] = points[mask, :, v]
    return RenderMesh(points.reshape(-1, 3), np.arange(indices.size, dtype=np.uint32).reshape(-1, 3),
                      normals[indices].reshape(-1, 3), uv.reshape(-1, 2) / REPEAT_MM[material],
                      material=material)


def build_scene():
    scene = RenderScene(materials=MATERIALS, environment=SKY)
    for material, assembly in build_forum().items():
        scene.meshes.append(textured_mesh(scene_from_obj(assembly).meshes, material))
    # A 2 km ground plane with exactly one UV unit (one checker) per metre.
    xy = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], dtype=np.float32) * 1_000_000
    positions = np.column_stack((xy, np.full(4, -2, dtype=np.float32)))
    scene.meshes.append(RenderMesh(
        positions, np.array(((0, 1, 2), (0, 2, 3)), dtype=np.uint32),
        np.tile(np.array((0, 0, 1), dtype=np.float32), (4, 1)), xy / 1000, material="court",
    ))
    return scene


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--still", type=Path, help="Write a PNG instead of opening the live viewer.")
    parser.add_argument("--denoiser", choices=("dlss", "auto", "optix", "none"), default="dlss")
    args = parser.parse_args()
    backend = get_backend("pathtrace", size=(1440, 900), samples=96 if args.still else 3,
                          max_bounces=8, denoiser=args.denoiser)
    try:
        backend.set_scene(build_scene())
        if args.still:
            from PIL import Image
            args.still.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(backend.render(CAMERA)).save(args.still)
            print(args.still.resolve())
        else:
            backend.run_viewer(CAMERA, title="Camber | Solstice Forum | OptiX")
    finally:
        backend.close()


if __name__ == "__main__":
    main()
