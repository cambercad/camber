"""Tidal Court: a CAD-modelled gallery pavilion with an OptiX live walkthrough."""

import argparse
from math import cos, sin, pi, tau
from pathlib import Path

import numpy as np

from camber import Frame, Part
from camber.render import RenderCamera, RenderMaterial, RenderMesh, RenderScene, get_backend, scene_from_obj


CAMERA = RenderCamera((23500, -30600, 10400), (0, -1800, 3300), fov_deg=40)
MATERIALS = {
    "court": RenderMaterial("court", (1.0, 1.0, 1.0), roughness=0.8,
                            checker_tiles=(1, 1), checker_scale=0.58),
    "porcelain": RenderMaterial("porcelain", (0.95, 0.96, 0.97), roughness=0.29, metallic=0.14),
    "oak": RenderMaterial("oak", (0.57, 0.32, 0.16), roughness=0.47),
    "bronze": RenderMaterial("bronze", (0.57, 0.39, 0.23), roughness=0.24, metallic=0.85),
    "stone": RenderMaterial("stone", (0.56, 0.58, 0.59), roughness=0.79),
    "basalt": RenderMaterial("basalt", (0.20, 0.25, 0.26), roughness=0.75),
    "glass": RenderMaterial("glass", (0.92, 0.97, 0.99), roughness=0.016, transmission=1, ior=1.52),
    "water": RenderMaterial("water", (0.18, 0.36, 0.40), roughness=0.035, transmission=0.62, ior=1.33),
    "lantern": RenderMaterial("lantern", (1, 0.94, 0.84), emissive=(1.6, 1.0, 0.50)),
}


def build_pavilion():
    """Return one Camber CAD assembly per render material, in millimetres."""
    part = Part((-24000, -20000, -1500), (24000, 16000, 13000), tolerance=3)
    assemblies = {}

    def add(material, solid):
        if material not in assemblies:
            assemblies[material] = part.assembly(name=material)
        assemblies[material].add_part(solid)

    def box(material, name, low, high):
        add(material, part.cuboid(low, high, name=name))

    def beam(material, name, start, end, radius):
        axis = np.subtract(end, start)
        length = np.linalg.norm(axis)
        z = axis / length
        x = np.cross((0, 1, 0), z)
        x /= np.linalg.norm(x)
        add(material, part.cylinder(Frame(start, x=x, y=np.cross(z, x), z=z),
                                    radius, length, name=name, max_deviation=5))

    def roof_height(u, v):
        return 5040 + 2340 * u * u + 1250 * u + 680 * sin(pi * u) + v * (420 + 1050 * u)

    def section(y, offset):
        v = y / 7800
        return [(11600 * u * (1 - 0.055 * v) + 850 * v, roof_height(u, v) + offset)
                for u in np.linspace(-1, 1, 11)]

    def roof_profile(y, thickness, offset=0):
        # Local profile axes are X and Z; the extrusion axis points towards the front.
        pose = Frame((0, y, 0), y=(0, 0, 1), z=(0, -1, 0))
        profile = part.sketch(frame=pose)
        upper = section(y, offset)
        lower = [(x, z - thickness) for x, z in upper]
        profile.add_spline(lower)
        profile.add_line(lower[-1], upper[-1])
        profile.add_spline(upper[::-1])
        profile.add_line(upper[0], lower[0])
        return profile

    stations = np.linspace(7800, -7800, 7)
    canopy = part.loft([roof_profile(y, 220) for y in stations], name="porcelain_canopy", max_deviation=22)
    if canopy.volume() <= 0:
        raise RuntimeError("The canopy loft did not produce a solid")
    add("porcelain", canopy)

    for i, y in enumerate(np.linspace(-7660, 7800, 22)):
        material = "bronze" if i in (0, 21) else "oak"
        rib = roof_profile(y, 520, -95).extrude(135, name=f"canopy_rib_{i:02}", max_deviation=18)
        add(material, rib)

    box("stone", "pavilion_podium", (-12300, -7550, 0), (12300, 8250, 430))
    for i in range(3):
        box("stone", f"entry_step_{i}", (-3250, -9220 + 510 * i, 0),
            (3250, -7570, 118 + 110 * i))
    # Oblique forked steel supports give the long overhangs a legible load path.
    for sign in (-1, 1):
        for i, y in enumerate((-5360, 350, 6170)):
            root = (sign * 6400, y, 420)
            fork = (sign * 6600, y, 2940)
            beam("bronze", f"column_{sign}_{i}", root, fork, 150)
            for j, (x, yy) in enumerate(((7900, y - 690), (5650, y + 710))):
                xx = sign * x
                v = yy / 7800
                u = (xx - 850 * v) / (11600 * (1 - 0.055 * v))
                z = roof_height(u, v) - 320
                beam("bronze", f"branch_{sign}_{i}_{j}", fork, (xx, yy, z), 110)

    # Curved gallery: each chord is its own closed glass solid in a bronze frame.
    bays = 32
    boundary = [(5100 * cos(tau*i/bays), 4930 * sin(tau*i/bays) + 810) for i in range(bays)]
    for i, p in enumerate(boundary):
        if 21 <= i <= 25:  # south-facing entrance
            continue
        q = boundary[(i + 1) % bays]
        vector = np.subtract(q, p)
        length = np.linalg.norm(vector)
        ux, uy = vector / length
        center = (*((np.asarray(p) + q) / 2), 445)
        pose = Frame(center, x=(ux, uy, 0), y=(-uy, ux, 0))
        add("glass", part.cuboid(pose, (length - 27, 44, 2970), name=f"gallery_glass_{i:02}"))
        for z, kind in ((420, "sill"), (3415, "head")):
            rail = pose.offset((0, 0, z - center[2]))
            add("bronze", part.cuboid(rail, (length, 114, 55), name=f"gallery_{kind}_{i:02}"))
        add("bronze", part.cylinder((*p, 432), 44, 3010, name=f"mullion_{i:02}", max_deviation=4))
    # A lit soffit and two stone display plinths can be seen through the glazing.
    add("oak", part.cylinder((0, 810, 3424), 4170, 120, name="gallery_ceiling", max_deviation=12))
    for i, x in enumerate((-2410, 0, 2410)):
        box("lantern", f"ceiling_light_{i}", (x - 20, -1550, 3412), (x + 20, 3150, 3424))
    box("basalt", "exhibit_01", (-2600, 400, 430), (-1370, 1830, 1510))
    box("stone", "exhibit_02", (1350, 2300, 430), (2920, 3480, 1190))

    # Reflecting pool: CAD boolean coping ring, dark lining, and closed water volume.
    outer = part.cuboid((-7700, -15100, 0), (7700, -10300, 280), name="pool_blank")
    inner = part.cuboid((-7340, -14740, -20), (7340, -10660, 300), name="pool_void")
    coping = part.subtract(outer, inner, name="pool_coping")
    expected_volume = (15400 * 4800 - 14680 * 4080) * 280
    if abs(coping.volume() - expected_volume) > expected_volume * 0.001:
        raise RuntimeError("The reflecting pool opening did not cut through the coping")
    add("stone", coping)
    box("basalt", "pool_bed", (-7340, -14740, 4), (7340, -10660, 46))
    box("water", "reflecting_water", (-7338, -14738, 48), (7338, -10662, 215))
    return assemblies


def build_scene():
    scene = RenderScene(materials=MATERIALS)
    for material, assembly in build_pavilion().items():
        meshes = scene_from_obj(assembly).meshes
        offsets = np.cumsum([0] + [len(mesh.positions) for mesh in meshes[:-1]], dtype=np.uint32)
        scene.meshes.append(RenderMesh(
            np.concatenate([mesh.positions for mesh in meshes]),
            np.concatenate([mesh.indices + offset for mesh, offset in zip(meshes, offsets)]),
            np.concatenate([mesh.normals for mesh in meshes]),
            material=material, name=material,
        ))
    # A 2 km ground plane, only two triangles. In metre UVs each checker is one metre.
    edge = 1_000_000
    xy = np.array([[-edge, -edge], [edge, -edge], [edge, edge], [-edge, edge]], dtype=np.float32)
    scene.meshes.append(RenderMesh(
        np.column_stack((xy, np.full(4, -2, dtype=np.float32))),
        np.array(((0, 1, 2), (0, 2, 3)), dtype=np.uint32),
        np.tile(np.array((0, 0, 1), dtype=np.float32), (4, 1)),
        xy / 1000, material="court", name="court",
    ))
    return scene


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--still", type=Path, help="Write a PNG instead of opening the live viewer.")
    parser.add_argument("--max-frames", type=int, help="Close the live viewer after this many frames.")
    parser.add_argument("--denoiser", choices=("dlss", "auto", "optix", "none"), default="dlss")
    args = parser.parse_args()
    if args.max_frames is not None and (args.still or args.max_frames < 1):
        parser.error("--max-frames needs a positive count and cannot be used with --still")
    backend = get_backend("pathtrace", size=(1400, 850), samples=64 if args.still else 2,
                          max_bounces=8, denoiser=args.denoiser, dlss_quality="balanced")
    try:
        backend.set_scene(build_scene())
        if args.still:
            from PIL import Image
            args.still.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(backend.render(CAMERA)).save(args.still)
            print(args.still.resolve())
        else:
            backend.run_viewer(CAMERA, title="Camber | Tidal Court | OptiX", max_frames=args.max_frames)
    finally:
        backend.close()


if __name__ == "__main__":
    main()
