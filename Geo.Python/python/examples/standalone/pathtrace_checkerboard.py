"""Render a glass-and-metal sculpture garden over 1 m square tiles."""

import argparse
from pathlib import Path

import numpy as np

from camber.display import DisplayScene
from camber.render import RenderCamera, RenderMaterial, get_backend, render_image, scene_from_obj


CAMERA = RenderCamera((5000, -7600, 3380), (0, 200, 1250), fov_deg=40)
MATERIALS = {
    "white": RenderMaterial("white", (1.0, 1.0, 1.0), roughness=0.76),
    "mist": RenderMaterial("mist", (0.66, 0.66, 0.66), roughness=0.76),
    "glass": RenderMaterial("glass", (0.91, 0.97, 1.0), roughness=0.012,
                            transmission=1.0, ior=1.52),
    "copper": RenderMaterial("copper", (0.94, 0.66, 0.48), roughness=0.16, metallic=1.0),
    "chrome": RenderMaterial("chrome", (0.89, 0.92, 0.95), roughness=0.075, metallic=1.0),
    "enamel": RenderMaterial("enamel", (0.035, 0.16, 0.22), roughness=0.28),
}


def _unit(vectors):
    return vectors / np.linalg.norm(vectors, axis=-1, keepdims=True)


def _rotation(tilt, yaw):
    s, c = np.sin(np.deg2rad(tilt)), np.cos(np.deg2rad(tilt))
    u, v = np.sin(np.deg2rad(yaw)), np.cos(np.deg2rad(yaw))
    return np.array(((v, -u * c, u * s), (u, v * c, -v * s), (0, s, c)))


def _tube(path, radius, sides=32):
    tangent = _unit(np.roll(path, -1, axis=0) - np.roll(path, 1, axis=0))
    radial = _unit(np.cross(tangent, (0, 0, 1)))
    binormal = np.cross(tangent, radial)
    angle = np.linspace(0, 2 * np.pi, sides, endpoint=False)
    normals = radial[:, None] * np.cos(angle)[None, :, None]
    normals += binormal[:, None] * np.sin(angle)[None, :, None]
    faces = []
    for i in range(len(path)):
        for j in range(sides):
            ii, jj = (i + 1) % len(path), (j + 1) % sides
            a, b, c, d = i * sides + j, i * sides + jj, ii * sides + jj, ii * sides + j
            faces.extend(((a, b, c), (a, c, d)))
    return path[:, None] + radius * normals, normals, faces


def _sphere(radius, segments=64, rings=32):
    azimuth = np.linspace(0, 2 * np.pi, segments, endpoint=False)
    polar = np.linspace(0, np.pi, rings + 1)[1:-1]
    x = np.sin(polar[:, None]) * np.cos(azimuth)
    y = np.sin(polar[:, None]) * np.sin(azimuth)
    z = np.broadcast_to(np.cos(polar[:, None]), x.shape)
    normals = np.vstack(((0, 0, 1), np.stack((x, y, z), axis=-1).reshape(-1, 3), (0, 0, -1)))
    faces = []
    last_ring = 1 + (rings - 2) * segments
    for j in range(segments):
        k = (j + 1) % segments
        faces.extend(((0, 1 + j, 1 + k), (len(normals) - 1, last_ring + k, last_ring + j)))
        for i in range(rings - 2):
            a, b = 1 + i * segments + j, 1 + i * segments + k
            faces.extend(((a, a + segments, b + segments), (a, b + segments, b)))
    return radius * normals, normals, faces


def build_scene():
    scene = DisplayScene()

    def quad(material, label, vertices, normal):
        scene.patches.append({
            "name": f"{material}__{label}",
            "color_name": material,
            "vertices": vertices,
            "normals": [normal] * 4,
            "faces": [(0, 1, 2), (0, 2, 3)],
        })

    # Camber uses millimetres. Each checker is exactly 1000 mm square.
    tile = 1000
    for row in range(-5, 5):
        for column in range(-5, 5):
            x, y = column * tile, row * tile
            material = "white" if (row + column) % 2 == 0 else "mist"
            quad(material, f"tile_{column + 5}_{row + 5}",
                 [(x, y, 0), (x + tile, y, 0), (x + tile, y + tile, 0), (x, y + tile, 0)],
                 (0, 0, 1))

    def sculpture(material, label, mesh, location, tilt=0, yaw=0):
        vertices, normals, triangles = mesh
        rotation = _rotation(tilt, yaw)
        scene.patches.append({
            "name": f"{material}__{label}", "color_name": material,
            "vertices": (vertices.reshape(-1, 3) @ rotation.T + location).tolist(),
            "normals": (normals.reshape(-1, 3) @ rotation.T).tolist(),
            "faces": triangles,
        })

    t = np.linspace(0, 2 * np.pi, 320, endpoint=False)
    radial = 1010 + 365 * np.cos(3 * t)
    knot = np.stack((radial * np.cos(2 * t), radial * np.sin(2 * t), 365 * np.sin(3 * t)), axis=-1)
    sculpture("glass", "trefoil", _tube(knot, 180), (0, 100, 1450), tilt=74, yaw=23)
    circle = 805 * np.stack((np.cos(t), np.sin(t), np.zeros_like(t)), axis=-1)
    sculpture("copper", "rising_ring", _tube(circle, 130), (-2300, 470, 860), tilt=63, yaw=-26)
    sculpture("chrome", "mirror_orb", _sphere(600), (1620, 1030, 600))
    sculpture("enamel", "teal_orb", _sphere(300), (-460, -1450, 300))
    return scene


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", nargs="?", type=Path, default=Path("checkerboard.png"))
    parser.add_argument("--live", action="store_true", help="Open the interactive Warp-OptiX viewer.")
    parser.add_argument("--max-frames", type=int, help="Close the live viewer after this many frames.")
    parser.add_argument("--denoiser", choices=("dlss", "auto", "optix", "none"), default="dlss",
                        help="DLSS Ray Reconstruction by default; use auto on unsupported systems.")
    parser.add_argument("--dlss-quality", default="balanced", help="DLSS quality mode (default: balanced).")
    args = parser.parse_args()
    if args.max_frames is not None and (not args.live or args.max_frames < 1):
        parser.error("--max-frames needs --live and a positive frame count")
    scene = build_scene()
    options = dict(size=(1280, 800), max_bounces=8, denoiser=args.denoiser,
                   dlss_quality=args.dlss_quality)
    if args.live:
        backend = get_backend("pathtrace", samples=2, **options)
        try:
            backend.set_scene(scene_from_obj(scene, materials=MATERIALS))
            backend.run_viewer(CAMERA, title="Camber | Glass & Metal | OptiX", max_frames=args.max_frames)
        finally:
            backend.close()
        return
    # No environment override: use the path tracer's default sky.
    output = render_image(scene, args.output, CAMERA, materials=MATERIALS,
                          backend="pathtrace", samples=64, **options)
    print(output.resolve())


if __name__ == "__main__":
    main()
