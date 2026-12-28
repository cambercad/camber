"""Halo Pavilion: a glass drum, a thin white roof and an off-axis sky court."""

import argparse
from dataclasses import replace
from math import cos, sin, tau
from pathlib import Path

import numpy as np

from camber import Frame, Part
from camber.render import (
    MaterialRecipe, RenderCamera, RenderEnvironment, RenderMaterial, RenderMesh, RenderScene,
    get_backend, scene_from_obj,
)

from _halo_exhibit import build_exhibit


EXTERIOR = RenderCamera((22600, -33100, 10400), (0, 0, 2750), fov_deg=44)
INTERIOR = RenderCamera((4280, -7950, 2710), (2180, -1040, 2520), fov_deg=49)
DETAIL = RenderCamera((4320, -5510, 2570), (2600, -3930, 2070), fov_deg=45)
DAYLIGHT = RenderEnvironment(
    sun_direction=(-0.53, -0.55, 0.65), grayscale=0, haze=0.015, saturation=1.22,
    horizon_blur=0.24, red_blue_shift=-0.08, exposure=0.78,
)
OCULUS = (-3850, 2260)
MATERIALS = {
    "court": RenderMaterial("court", (1, 1, 1), roughness=0.84, checker_tiles=(1, 1), checker_scale=0.60),
    "stone": RenderMaterial("stone", (0.77, 0.77, 0.77), recipe=MaterialRecipe("Concrete034", seed=11)),
    "floor": RenderMaterial("floor", (0.84, 0.83, 0.80), recipe=MaterialRecipe("Terrazzo004", seed=5)),
    "roof": RenderMaterial("roof", (0.98, 0.98, 0.98),
                           recipe=MaterialRecipe("plastic/satin", seed=7,
                                                 parameters={"color": (0.98, 0.98, 0.98), "roughness": 0.43})),
    "glass": RenderMaterial("glass", (0.986, 0.994, 1), roughness=0.005, transmission=1, ior=1.50),
    "joint": RenderMaterial("joint", (0.18, 0.20, 0.21), roughness=0.31, metallic=0.55),
    "water": RenderMaterial("water", (0.65, 0.79, 0.81), roughness=0.026, transmission=0.93, ior=1.333),
    "basalt": RenderMaterial("basalt", (0.15, 0.18, 0.19), roughness=0.46),
    "light": RenderMaterial("light", (0.97, 0.96, 0.92), emissive=(1.15, 1.06, 0.85)),
}
TILE_MM = {"stone": 2200, "floor": 1450, "roof": 1360}


def build_pavilion():
    part = Part((-21000, -24000, -1500), (21000, 21000, 9000), tolerance=2)
    groups = {}

    def add(material, solid):
        if material not in groups:
            groups[material] = part.assembly(name=material)
        groups[material].add_part(solid)

    def disk(center, z, radius, depth, name):
        return part.cylinder((*center, z), radius, depth, name=name, max_deviation=5)

    def annulus(center, bottom, outer, inner, depth, name):
        blank = disk(center, bottom, outer, depth, name + "_blank")
        bore = disk(center, bottom - 10, inner, depth + 20, name + "_bore")
        return part.subtract(blank, bore, name=name)

    def band(start, end, outer, inner, bottom, depth, name):
        """A CAD extrusion of two exact concentric arcs and radial ends."""
        sketch = part.sketch(frame=Frame((0, 0, bottom)))
        mid = (start + end) / 2
        out_a, out_m, out_b = [(outer * cos(t), outer * sin(t)) for t in (start, mid, end)]
        in_a, in_m, in_b = [(inner * cos(t), inner * sin(t)) for t in (start, mid, end)]
        sketch.add_arc(out_a, out_m, out_b)
        sketch.add_line(out_b, in_b)
        sketch.add_arc(in_b, in_m, in_a)
        sketch.add_line(in_a, out_a)
        return sketch.extrude(depth, name=name, max_deviation=4)

    # Three broad stone terraces lead to a deck excavated around the light court.
    for i, (radius, bottom, height) in enumerate(((15600, 0, 155), (15150, 155, 155), (14700, 310, 155))):
        add("stone", disk((0, 0), bottom, radius, height, f"entry_terrace_{i}"))
    add("stone", annulus((0, 0), 463, 14250, 12600, 620, "exterior_promenade"))
    deck = disk((0, 0), 463, 12600, 620, "lobby_blank")
    void = disk(OCULUS, 460, 3740, 650, "excavate_sky_court")
    add("floor", part.subtract(deck, void, name="terrazzo_lobby"))
    for i, (radius, width, height) in enumerate(((3740, 500, 449), (3240, 500, 278), (2740, 470, 107))):
        add("stone", annulus(OCULUS, 634, radius, radius - width, height, f"sky_court_seat_{i}"))
    add("basalt", disk(OCULUS, 470, 2268, 24, "water_basin"))
    add("water", disk(OCULUS, 495, 2267, 86, "water_mirror"))

    # The roof is a single smooth, lens-shaped CAD loft. An eccentric oculus
    # cuts straight through it and lines up with the court below.
    profiles = []
    for z, radius in ((6330, 14400), (6450, 15620), (6610, 16400),
                      (6790, 16550), (6990, 16050), (7140, 14850)):
        sketch = part.sketch(frame=Frame((0, 0, z)))
        for i in range(4):
            angles = [(i + fraction) * tau / 4 for fraction in (0, 0.5, 1)]
            sketch.add_arc(*(tuple(radius * f(a) for f in (cos, sin)) for a in angles))
        profiles.append(sketch)
    shell = part.loft(profiles, name="roof_lens", max_deviation=18)
    skylight = disk(OCULUS, 6250, 3160, 1000, "roof_oculus_tool")
    roof = part.subtract(shell, skylight, name="roof_with_oculus")
    if not 0 < roof.volume() < shell.volume():
        raise RuntimeError("The oculus did not open the roof lens")
    add("roof", roof)
    add("roof", annulus(OCULUS, 7000, 3305, 3160, 230, "oculus_upstand"))
    add("light", annulus(OCULUS, 6316, 3558, 3534, 17, "recessed_oculus_light"))
    add("light", annulus((0, 0), 6320, 11160, 11138, 13, "continuous_soffit_light"))

    # The glazed envelope is physically thick, smooth curved glass, not a
    # translucent shader on a single sheet. Narrow channels frame only the joints.
    bays = 56
    for i in range(bays):
        if i in (13, 14, 41, 42):  # opposed pairs of entry doors
            continue
        a, b = i * tau / bays, (i + 1) * tau / bays
        add("glass", band(a + 0.00055, b - 0.00055, 12538, 12478, 1090, 5238, f"curved_glass_{i:02}"))
        for z, label in ((1080, "sill"), (6290, "head")):
            add("joint", band(a + 0.00025, b - 0.00025, 12567, 12449, z, 48, f"{label}_{i:02}"))
    for i in (2, 9, 17, 24, 31, 38, 45, 52):
        a = i * tau / bays
        pose = Frame((12180 * cos(a), 12180 * sin(a), 1110),
                     x=(cos(a), sin(a), 0), y=(-sin(a), cos(a), 0))
        add("glass", part.cuboid(pose, (620, 55, 5218), name=f"structural_glass_fin_{i:02}"))

    # Two low, continuous stone benches leave the circular interior uncluttered.
    for i, (a, b) in enumerate(((0.12, 0.92), (2.18, 2.96))):
        add("stone", band(a, b, 10480, 9700, 1083, 425, f"cantilevered_bench_{i}"))
    return groups


def build_scene(*, interior=False):
    lighting = replace(DAYLIGHT, exposure=0.94, red_blue_shift=-0.035) if interior else DAYLIGHT
    scene = RenderScene(materials=dict(MATERIALS), environment=lighting)
    for material, assembly in build_pavilion().items():
        pieces = scene_from_obj(assembly).meshes
        offsets = np.cumsum([0] + [len(piece.positions) for piece in pieces[:-1]], dtype=np.uint32)
        positions = np.concatenate([piece.positions for piece in pieces])
        indices = np.concatenate([piece.indices + offset for piece, offset in zip(pieces, offsets)])
        normals = np.concatenate([piece.normals for piece in pieces])
        uvs = None
        if material in TILE_MM:
            # Circular terraces, roof and soffit use physical-scale planar UVs.
            uvs = np.ascontiguousarray(positions[:, :2] / TILE_MM[material])
        scene.meshes.append(RenderMesh(positions, indices, normals, uvs, material=material))
    xy = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], dtype=np.float32) * 1_000_000
    scene.meshes.append(RenderMesh(
        np.column_stack((xy, np.full(4, -2, dtype=np.float32))),
        np.array(((0, 1, 2), (0, 2, 3)), dtype=np.uint32),
        np.tile(np.array((0, 0, 1), dtype=np.float32), (4, 1)), xy / 1000, material="court",
    ))
    build_exhibit(scene)
    return scene


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--still", type=Path, help="Write a PNG instead of opening the live viewer.")
    views = parser.add_mutually_exclusive_group()
    views.add_argument("--interior", action="store_true", help="Start in the product exhibit.")
    views.add_argument("--detail", action="store_true", help="Start close to the notebook table.")
    parser.add_argument("--denoiser", choices=("dlss", "auto", "optix", "none"), default="dlss")
    args = parser.parse_args()
    camera = DETAIL if args.detail else INTERIOR if args.interior else EXTERIOR
    backend = get_backend("pathtrace", size=(1600, 1000), samples=160 if args.still else 3,
                          max_bounces=10, denoiser=args.denoiser,
                          dlss_quality="dlaa" if args.still else "balanced")
    try:
        backend.set_scene(build_scene(interior=args.interior or args.detail))
        if args.still:
            from PIL import Image
            args.still.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(backend.render(camera)).save(args.still)
            print(args.still.resolve())
        else:
            backend.run_viewer(camera, title="Camber | Halo Pavilion | OptiX")
    finally:
        backend.close()


if __name__ == "__main__":
    main()
