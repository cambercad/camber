"""Furniture, device solids and original screen artwork for the Halo exhibit."""

from math import cos, radians, sin, sqrt

import numpy as np

from camber import Frame, Part
from camber.render import MaterialRecipe, RenderMaterial, RenderMesh, RenderSphereLight, scene_from_obj


FLOOR = 1083
TABLE_TOP = FLOOR + 890
OAK = "exhibit_oak"
ALUMINUM = "device_aluminum"
DARK = "device_graphite"
BLACK = "device_black_glass"
PORCELAIN = "device_ceramic"


def build_exhibit(scene):
    part = Part((-12000, -13000, 0), (12000, 12000, 6000), tolerance=0.15)
    groups = {}
    scene.materials.update({
        OAK: RenderMaterial(OAK, (0.74, 0.62, 0.47), recipe=MaterialRecipe("Wood097", seed=19)),
        ALUMINUM: RenderMaterial(ALUMINUM, (0.80, 0.81, 0.83), metallic=0.94, roughness=0.30),
        DARK: RenderMaterial(DARK, (0.24, 0.25, 0.27), metallic=0.88, roughness=0.35),
        BLACK: RenderMaterial(BLACK, (0.041, 0.046, 0.052), roughness=0.22, ior=1.49),
        PORCELAIN: RenderMaterial(PORCELAIN, (0.96, 0.96, 0.95), roughness=0.23),
    })

    def add(material, solid):
        if material not in groups:
            groups[material] = part.assembly(name=material)
        groups[material].add_part(solid)

    def box(material, name, center, size):
        half = np.array(size) / 2
        add(material, part.cuboid(np.subtract(center, half), np.add(center, half), name=name))

    def cylinder(material, name, origin, axis, radius, length):
        z = np.asarray(axis, dtype=float)
        reference = (0, 1, 0) if abs(z[1]) < 0.9 else (0, 0, 1)
        x = np.cross(reference, z)
        x /= np.linalg.norm(x)
        add(material, part.cylinder(Frame(origin, x=x, y=np.cross(z, x), z=z),
                                    radius, length, name=name, max_deviation=0.25))

    def rounded(material, name, center, size, radius, u=(1, 0, 0), v=(0, 1, 0)):
        w, h, depth = size
        u, v = np.asarray(u), np.asarray(v)
        n = np.cross(u, v)
        corner = np.asarray(center) - w / 2 * u - h / 2 * v - depth / 2 * n
        sketch = part.sketch(frame=Frame(corner, x=u, y=v, z=n))
        r, q = radius, radius / sqrt(2)
        for start, tangent, mid, stop in (
            ((r, 0), (w-r, 0), (w-r+q, r-q), (w, r)),
            ((w, r), (w, h-r), (w-r+q, h-r+q), (w-r, h)),
            ((w-r, h), (r, h), (r-q, h-r+q), (0, h-r)),
            ((0, h-r), (0, r), (r-q, r-q), (r, 0)),
        ):
            sketch.add_line(start, tangent)
            sketch.add_arc(tangent, mid, stop)
        add(material, sketch.extrude(depth, name=name, max_deviation=0.8))

    def screen(name, center, width, height, image, u=(1, 0, 0), v=(0, 0, 1), strength=0.95):
        u, v = np.asarray(u), np.asarray(v)
        a = width / 2 * u
        b = height / 2 * v
        n = np.cross(u, v)
        scene.materials[name] = RenderMaterial(name, (0.016, 0.018, 0.024), roughness=0.27,
                                               emissive=(strength,) * 3, emissive_image=np.asarray(image))
        origin = np.asarray(center)
        scene.meshes.append(RenderMesh(
            np.asarray([origin-a-b, origin+a-b, origin+a+b, origin-a+b], dtype=np.float32),
            np.array(((0, 1, 2), (0, 2, 3)), dtype=np.uint32),
            np.tile(n.astype(np.float32), (4, 1)),
            np.array(((0, 0), (1, 0), (1, 1), (0, 1)), dtype=np.float32), material=name, name=name,
        ))

    def table(label, x, y, width, depth):
        rounded(OAK, label+"_top", (x, y, TABLE_TOP-39), (width, depth, 78), 40)
        for sign in (-1, 1):
            xx = x+sign*(width/2-270)
            rounded(OAK, f"{label}_leg_{sign}", (xx, y, FLOOR+410), (110, depth-225, 820), 23)
            box(DARK, f"{label}_leveler_{sign}", (xx, y, FLOOR+10), (96, depth-252, 22))
        box(OAK, label+"_central_rail", (x, y, TABLE_TOP-121), (width-425, 360, 92))

    def note(label, title, caption, x, y):
        v = (0, 0.85, 0.5267826876)
        n = np.cross((1, 0, 0), v)
        p = np.array((x, y, TABLE_TOP+29))
        rounded(PORCELAIN, label+"_card", p, (152, 74, 5), 4, v=v)
        screen(label+"_card_print", p+3*n, 144, 68, sign_art(title, caption, 512, 220), v=v, strength=0.63)

    def laptop(label, x, y, dark, variation):
        material = DARK if dark else ALUMINUM
        z = TABLE_TOP
        rounded(material, label+"_unibody", (x, y, z+9), (313, 222, 15), 10)
        rounded(BLACK, label+"_keyboard_recess", (x, y+37, z+17), (280, 100, 1.7), 6)
        for row in range(5):
            for col in range(14):
                box(BLACK, f"{label}_key_{row}_{col}", (x-126+col*19.4, y+row*18, z+19.2), (16.5, 15, 2.2))
        rounded(material, label+"_trackpad", (x, y-56, z+17.25), (130, 73, 1), 6)
        # The glass panel is tipped back 15° from vertical on the hinge line.
        v = np.array((0, sin(radians(15)), cos(radians(15))))
        n = np.cross((1, 0, 0), v)
        center = np.array((x, y+105, z+18)) + 102*v
        cylinder(material, label+"_hinge", (x-140, y+105, z+16), (1, 0, 0), 4, 280)
        for i, yy in enumerate((y+43, y+67)):
            rounded(BLACK, f"{label}_usb_c_{i}", (x-156.6, yy, z+8), (9, 3.2, 0.7),
                    1.4, u=(0, -1, 0), v=(0, 0, 1))
        rounded(material, label+"_lid", center, (312, 204, 5), 10, v=v)
        rounded(BLACK, label+"_front_glass", center+2.7*n, (307, 199, 1.3), 9, v=v)
        screen(label+"_display", center+3.45*n-2*v, 293, 182, wallpaper(variation), v=v)
        note(label, "MacBook", "Notebook", x, y-224)

    def tablet(label, x, y, phone=False, variation=0):
        width, height, thickness = (76, 158, 8) if phone else (244, 177, 6)
        v = np.array((0, sin(radians(23)), cos(radians(23))))
        n = np.cross((1, 0, 0), v)
        base = np.array((x, y, TABLE_TOP+16))
        center = base + v*height/2
        rounded(PORCELAIN, label+"_stand", (x, y+31, TABLE_TOP+6), (0.61*width, 100, 12), 10)
        rounded(ALUMINUM if not phone else DARK, label+"_chassis", center, (width, height, thickness), 10, v=v)
        rounded(BLACK, label+"_glass", center+(thickness/2+0.5)*n, (width-2, height-2, 1), 9, v=v)
        screen(label+"_display", center+(thickness/2+1.08)*n, width-9, height-10,
               wallpaper(variation, tall=phone), v=v, strength=1.15)
        if phone:
            # Left in a rear view is right as seen through the front face.
            bump = center + np.array((17, 0, 0)) + 53*v - 5.2*n
            rounded(DARK, label+"_camera_island", bump, (35, 38, 3), 9, v=v)
            for i, (dx, dy) in enumerate(((8, 8), (-7, 0), (8, -9))):
                lens = bump + np.array((dx, 0, 0)) + dy*v - 1.45*n
                cylinder(ALUMINUM, f"{label}_lens_ring_{i}", lens, -n, 6.7, 1.8)
                cylinder(BLACK, f"{label}_sapphire_lens_{i}", lens-1.82*n, -n, 5.5, 0.6)
            cylinder(PORCELAIN, label+"_flash", bump - np.array((7, 0, 0)) + 11*v - 1.55*n, -n, 2.4, 0.4)
        else:
            cylinder(PORCELAIN, label+"_pencil", (x+151, y-82, TABLE_TOP+5), (0, 1, 0), 4.5, 155)
            cylinder(ALUMINUM, label+"_pencil_tip", (x+151, y-89, TABLE_TOP+5), (0, 1, 0), 2.4, 8)
        note(label, "iPhone" if phone else "iPad", "Explore the display", x, y-180)

    def desktop(label, x, y):
        z = TABLE_TOP
        rounded(ALUMINUM, label+"_foot", (x, y+55, z+6), (183, 162, 12), 13)
        rounded(ALUMINUM, label+"_stand", (x, y+87, z+142), (95, 235, 16), 10, v=(0, 0, 1))
        center = np.array((x, y+65, z+324))
        rounded(ALUMINUM, label+"_body", center, (549, 390, 13), 12, v=(0, 0, 1))
        rounded(BLACK, label+"_front", center+(0, -6.8, 24), (532, 326, 1), 10, v=(0, 0, 1))
        screen(label+"_display", center+(0, -7.4, 24), 513, 304, wallpaper(2))
        rounded(PORCELAIN, label+"_keyboard", (x-30, y-183, z+5), (278, 114, 10), 8)
        rounded(PORCELAIN, label+"_mouse", (x+183, y-175, z+12), (59, 104, 24), 25)
        note(label, "iMac", "All-in-one desktop", x, y-295)

    def wearables(label, x, y):
        for i in range(3):
            xx = x + (i-1)*205
            rounded(PORCELAIN, f"{label}_display_plinth_{i}", (xx, y, TABLE_TOP+20), (106, 132, 40), 13)
            rounded(DARK, f"{label}_strap_{i}", (xx, y, TABLE_TOP+44), (25, 108, 6), 8)
            rounded(ALUMINUM, f"{label}_case_{i}", (xx, y, TABLE_TOP+52), (40, 46, 11), 9)
            cylinder(ALUMINUM, f"{label}_crown_{i}", (xx+20, y+10, TABLE_TOP+52), (1, 0, 0), 4, 3)
            screen(f"{label}_face_{i}", (xx, y, TABLE_TOP+58.2), 34, 39,
                   sign_art("09:41", "", 256, 280, dark=True), v=(0, 1, 0))
        note(label, "Apple Watch", "Wearables", x, y-168)

    def earbuds(label, x, y):
        for i in range(3):
            xx = x+(i-1)*175
            rounded(PORCELAIN, f"{label}_case_{i}", (xx, y, TABLE_TOP+27), (61, 43, 53), 16)
            rounded(BLACK, f"{label}_seam_{i}", (xx, y, TABLE_TOP+38), (61.2, 43.2, 0.6), 16)
            cylinder("light", f"{label}_pairing_led_{i}", (xx, y-21.42, TABLE_TOP+25),
                     (0, -1, 0), 1.25, 0.28)
            for sign in (-1, 1):
                rounded(PORCELAIN, f"{label}_bud_{i}_{sign}", (xx+sign*17, y-64, TABLE_TOP+8),
                        (10, 28, 16), 4)
        note(label, "AirPods", "Personal audio", x, y-159)

    table("notebook_table", 2780, -3910, 3550, 1170)
    laptop("macbook_silver", 1790, -4040, False, 0)
    laptop("macbook_graphite", 2640, -3980, True, 1)
    tablet("ipad_front", 3520, -3990, variation=2)
    tablet("iphone_front", 4100, -4060, phone=True, variation=3)

    table("phone_table", 6310, -1100, 2810, 1080)
    for i in range(4):
        tablet(f"iphone_{i}", 5310+i*320, -1210, phone=True, variation=i)
    earbuds("audio", 7250, -1160)

    table("desktop_table", 2860, 850, 3600, 1220)
    desktop("imac_silver", 1810, 770)
    desktop("imac_blue_screen", 2780, 770)
    wearables("watches", 4090, 770)

    # One low-glare wayfinding panel, set away from the glass perimeter.
    rounded(PORCELAIN, "product_wall", (3700, 3495, 2460), (5750, 2840, 155), 150, v=(0, 0, 1))
    rounded(ALUMINUM, "product_wall_foot", (3700, 3500, FLOOR+45), (5560, 250, 90), 78)
    screen("exhibit_title", (3700, 3416, 2790), 4910, 1325,
           sign_art("Designed to be explored.", "Mac     iPhone     iPad     Watch     AirPods", 1400, 396),
           strength=0.73)

    # Physical ceiling trims and analytic soft sources give the displays
    # neutral-white task lighting without flooding the whole glass lobby.
    for i, (x, y) in enumerate(((1330, -4120), (2790, -4120), (4250, -4120),
                                (2110, 760), (3620, 760), (6070, -1240), (7400, -1240))):
        add(ALUMINUM, part.cylinder((x, y, 6240), 115, 93, name=f"downlight_trim_{i}", max_deviation=2))
        add("light", part.cylinder((x, y, 6237), 96, 4, name=f"downlight_lens_{i}", max_deviation=2))
        scene.lights.append(RenderSphereLight((x, y, 6060), 175, (1.0, 0.96, 0.90), intensity=66))

    for material, assembly in groups.items():
        meshes = scene_from_obj(assembly).meshes
        offsets = np.cumsum([0]+[len(mesh.positions) for mesh in meshes[:-1]], dtype=np.uint32)
        positions = np.concatenate([mesh.positions for mesh in meshes])
        indices = np.concatenate([mesh.indices+offset for mesh, offset in zip(meshes, offsets)])
        normals = np.concatenate([mesh.normals for mesh in meshes])
        # Longitudinal grain on the main horizontal timber surfaces.
        uvs = np.ascontiguousarray(positions[:, :2]/(1600, 570), dtype=np.float32) if material == OAK else None
        scene.meshes.append(RenderMesh(positions, indices, normals, uvs, material=material))


def _font(size):
    from PIL import ImageFont

    for font in ("arial.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(font, size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)


def sign_art(title, caption, width, height, dark=False):
    from PIL import Image, ImageDraw

    image = Image.new("RGB", (width, height), (14, 17, 24) if dark else (242, 242, 239))
    draw = ImageDraw.Draw(image)
    base = (244, 245, 248) if dark else (25, 27, 30)
    draw.text((width/2, height*(0.39 if caption else 0.5)), title, fill=base,
              font=_font(round(height*0.25)), anchor="mm")
    if caption:
        draw.text((width/2, height*0.68), caption, fill=(87, 91, 96),
                  font=_font(round(height*0.105)), anchor="mm")
    return image


def wallpaper(variation, *, tall=False):
    """Original generated display art; no downloaded product photos."""
    from PIL import Image, ImageDraw

    width, height = (360, 720) if tall else (720, 456)
    yy, xx = np.mgrid[0:height, 0:width].astype(np.float32)
    xx /= width
    yy /= height
    palettes = (
        ((16, 29, 65), (65, 156, 255), (196, 241, 252)),
        ((24, 23, 50), (103, 70, 193), (243, 163, 226)),
        ((13, 51, 52), (28, 137, 125), (169, 236, 191)),
        ((37, 22, 38), (180, 77, 116), (252, 195, 154)),
    )
    a, b, c = np.array(palettes[variation % len(palettes)], dtype=np.float32)
    ridge = yy - 0.29 - 0.29*np.sin(4.5*xx + 0.94*variation)
    glow = np.exp(-5.4*abs(ridge))[..., None]
    light = np.exp(-36*(ridge-0.09)**2)[..., None]
    pixels = np.clip(a + glow*(b-a) + light*glow*(c-b), 0, 255).astype(np.uint8)
    image = Image.fromarray(pixels)
    draw = ImageDraw.Draw(image, "RGBA")
    if tall:
        draw.text((width/2, height*0.20), "9:41", font=_font(60), fill=(248, 249, 253), anchor="mm")
        draw.rounded_rectangle((width/2-39, 13, width/2+39, 31), 10, fill=(10, 11, 15))
        for i in range(2):
            x = 56+i*(width-112)
            draw.ellipse((x-19, height-71, x+19, height-33), fill=(248, 249, 253, 65))
        draw.rounded_rectangle((width*0.35, height-16, width*0.65, height-12), 2, fill=(242, 245, 248))
    else:
        draw.rectangle((0, 0, width, 16), fill=(18, 19, 26, 160))
        draw.rounded_rectangle((width/2-119, height-44, width/2+119, height-7), 10, fill=(230, 239, 251, 94))
        for i in range(8):
            x = int(width/2-107+28*i)
            color = palettes[i % len(palettes)][2]
            draw.rounded_rectangle((x, height-38, x+21, height-15), 5, fill=(*color, 245))
    return image
