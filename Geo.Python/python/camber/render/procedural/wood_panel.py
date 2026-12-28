"""Procedural room and ceiling paneling in ordinary construction timber.

Boards run with the grain. Each board keeps its own tone, growth rings and
occasional small knots. The default joint is a narrow V-groove, matching
typical spruce Täfer.
"""

import warp as wp

from .._warp_materials.relief import _rgba8, _write_normals
from .._warp_materials.sampling import texel_uv, wrap_index, wrap_uv


_MAPS = ("color", "normal", "roughness", "displacement", "occlusion")
_CHANNELS = {name: index for index, name in enumerate(_MAPS)}
_NORMAL_STRENGTH = 0.016


@wp.func
def _noise(uv: wp.vec2, seed: int, nx: int, ny: int):
    wrapped = wrap_uv(uv)
    return wp.pnoise(wp.rand_init(seed), wp.vec2(float(nx) * wrapped[0], float(ny) * wrapped[1]), nx, ny)


@wp.func
def _srgb_to_linear(value: float) -> float:
    if value <= 0.04045:
        return value / 12.92
    return wp.pow((value + 0.055) / 1.055, 2.4)


@wp.func
def _linear_color(color: wp.vec3) -> wp.vec3:
    return wp.vec3(
        _srgb_to_linear(wp.clamp(color[0], 0.0, 1.0)),
        _srgb_to_linear(wp.clamp(color[1], 0.0, 1.0)),
        _srgb_to_linear(wp.clamp(color[2], 0.0, 1.0)),
    )


@wp.func
def wood_panel(uv: wp.vec2, seed: int, resolution: float, species: int, tone: int, profile: int,
               finish: int, boards: int, direction: int, groove: float, end_joints: int):
    """Return sRGB color, height, roughness and occlusion."""
    uv = wrap_uv(uv)
    if direction == 90:
        uv = wp.vec2(uv[1], uv[0])

    across = float(boards) * uv[1]
    board = wrap_index(int(wp.floor(across)), boards)
    local_y = across - wp.floor(across)
    local_x = uv[0]
    state = wp.rand_init(seed + 19, board)
    shade = wp.randf(state, -0.040, 0.036)
    warmth = wp.randf(state, -0.018, 0.022)
    phase = wp.randf(state)
    ring_count = wp.randf(state, 5.2, 8.6)
    figure = wp.randf(state, -0.08, 0.08)

    along = local_x
    end_joint = float(0.0)
    if end_joints == 1:
        stagger = wp.randf(state)
        span = 2.0 * local_x + stagger
        segment = wp.floor(span)
        along = span - segment
        state = wp.rand_init(seed + 23, board + 32 * wrap_index(int(segment), 2))
        shade = shade + wp.randf(state, -0.018, 0.018)
        phase = wp.randf(state)
        end_distance = wp.min(along, 1.0 - along) / 2.0
        end_joint = 1.0 - wp.smoothstep(0.0012, 0.0045 + float(boards) / resolution, end_distance)

    bend = float(0.0)
    knot_cover = float(0.0)
    knot_ring = float(0.0)
    knot_collar = float(0.0)
    knot_pith = float(0.0)
    knot_crack = float(0.0)
    knot_dead = float(0.0)
    for index in range(3):
        knot_state = wp.rand_init(seed + 41, board * 5 + index)
        present = wp.randf(knot_state)
        center = wp.vec2(wp.randf(knot_state, 0.06, 0.94), wp.randf(knot_state, 0.20, 0.80))
        delta = wp.vec2(along - center[0], local_y - center[1])
        delta = wp.vec2(delta[0] - wp.floor(delta[0] + 0.5), delta[1])
        spike = wp.smoothstep(0.70, 0.84, wp.randf(knot_state))
        radius_u = wp.randf(knot_state, 0.010, 0.018) + 0.016 * spike
        radius_v = wp.randf(knot_state, 0.055, 0.095)
        local = wp.vec2(delta[0] / radius_u, delta[1] / radius_v)
        wobble = _noise(wp.vec2(along, local_y) + center, seed + 70 + index, 14, 11)
        radius = wp.length(local) + 0.22 * wobble
        alive = wp.smoothstep(0.46, 0.58, present)
        # Fibres part around the branch and close again along the board.
        reach = 1.0 - wp.smoothstep(0.25, 4.2, wp.length(wp.vec2(0.55 * local[0], local[1])))
        bend = bend - 2.4 * radius_v * reach * local[1] / (0.55 + wp.abs(local[1])) * alive
        cover = (1.0 - wp.smoothstep(0.72, 1.05, radius)) * alive
        ring_wave = wp.abs(radius * 4.2 + 0.45 * wobble - wp.floor(radius * 4.2 + 0.45 * wobble + 0.5))
        rings = (1.0 - wp.smoothstep(0.04, 0.18, ring_wave)) * cover
        collar = wp.smoothstep(0.58, 0.80, radius) * (1.0 - wp.smoothstep(0.94, 1.18, radius)) * alive
        pith = (1.0 - wp.smoothstep(0.02, 0.16, radius)) * alive
        dead = wp.smoothstep(0.62, 0.78, wp.randf(knot_state)) * alive
        crack = dead * cover * (1.0 - wp.smoothstep(0.010, 0.038, wp.abs(local[1] + 0.12 * local[0])))
        crack = crack * (1.0 - wp.smoothstep(0.10, 1.15, wp.abs(local[0])))
        if cover > knot_cover:
            knot_cover = cover
            knot_ring = rings
            knot_collar = collar
            knot_pith = pith
            knot_crack = crack
            knot_dead = dead

    cut = wp.rand_init(seed + 29, board)
    pith = wp.randf(cut, -1.45, -0.20)
    if wp.randf(cut) > 0.48:
        pith = wp.randf(cut, 1.20, 2.45)
    cathedral = 0.10 + 0.38 * wp.randf(cut)
    if wp.randf(cut) < 0.55:
        cathedral = cathedral * 0.28

    grain_uv = wp.vec2(along, local_y + phase + bend)
    curl = _noise(grain_uv, seed + 5, 3, 4)
    drift = _noise(wp.vec2(along, 0.31 * float(board)), seed + 7, 3, 2)
    wander = 0.070 * curl + 0.045 * drift + 0.020 * figure
    # Slice a curved ring stack. The pith sits outside the board, and the
    # figure wanders with noise so the face does not repeat a drawn arch.
    radial = local_y - pith + wander + 0.70 * bend
    sweep = cathedral * _noise(wp.vec2(along, 0.19 * float(board)), seed + 8, 2, 2)
    sweep = sweep + 0.45 * cathedral * _noise(wp.vec2(along, 0.37 * float(board)), seed + 10, 3, 2)
    ring_coord = radial + 0.55 * sweep * sweep / (0.55 + wp.abs(radial))
    if pith > 0.5:
        ring_coord = -ring_coord
    spacing = 0.84 + 0.32 * _noise(grain_uv, seed + 9, 2, 2)
    annual = ring_count * spacing * ring_coord + 0.45 * drift
    band = 0.5 + 0.5 * wp.cos(2.0 * wp.PI * annual)
    fade = 0.45 + 0.55 * wp.smoothstep(-0.50, 0.55, _noise(grain_uv, seed + 11, 2, 4))
    latewood = wp.smoothstep(0.22, 0.78, band) * fade * wp.smoothstep(36.0, 150.0, resolution)
    fiber = _noise(wp.vec2(along, local_y + bend), seed + 13, 2, 18)
    fine = _noise(wp.vec2(along, local_y + bend), seed + 17, 3, 42) * wp.smoothstep(180.0, 700.0, resolution)
    strand = wp.smoothstep(0.15, 0.70, fiber) * wp.smoothstep(140.0, 560.0, resolution)

    base = wp.vec3(0.838, 0.748, 0.592)
    late = wp.vec3(0.672, 0.548, 0.378)
    knot_wood = wp.vec3(0.545, 0.400, 0.250)
    resin = wp.vec3(0.275, 0.175, 0.095)
    if species == 1:
        base = wp.vec3(0.790, 0.690, 0.520)
        late = wp.vec3(0.610, 0.470, 0.310)
    elif species == 2:
        base = wp.vec3(0.735, 0.575, 0.385)
        late = wp.vec3(0.545, 0.375, 0.215)
        knot_wood = wp.vec3(0.455, 0.305, 0.175)
    if tone == 1:
        base = wp.vec3(0.905, 0.888, 0.845)
        late = wp.vec3(0.790, 0.755, 0.690)
        knot_wood = wp.vec3(0.640, 0.545, 0.430)
        resin = wp.vec3(0.455, 0.375, 0.290)
    elif tone == 2:
        base = wp.vec3(0.655, 0.500, 0.335)
        late = wp.vec3(0.455, 0.315, 0.185)
        knot_wood = wp.vec3(0.355, 0.225, 0.125)
        resin = wp.vec3(0.175, 0.100, 0.055)
    early = base + wp.vec3(shade + warmth, shade + 0.35 * warmth, shade - 0.10 * warmth)
    early = early + wp.vec3(0.014 * curl + 0.028 * fiber + 0.018 * fine - 0.012 * strand)
    color = wp.lerp(early, late, 0.20 * latewood + 0.05 * wp.max(fiber, 0.0))
    # Keep the board colour inside the knot, then darken pith, rings and bark.
    knot_shade = 0.22 * knot_cover + 0.28 * knot_ring + 0.55 * knot_collar + 0.70 * knot_pith + 0.45 * knot_crack
    knot_shade = knot_shade + 0.12 * knot_dead * knot_cover
    color = wp.lerp(color, wp.lerp(knot_wood, resin, 0.45 * knot_collar + 0.55 * knot_pith), wp.clamp(knot_shade, 0.0, 0.92))

    edge = wp.min(local_y, 1.0 - local_y)
    pixel = float(boards) / resolution
    half = 0.5 * groove
    joint = 1.0 - wp.smoothstep(half - 0.65 * pixel, half + 0.65 * pixel, edge)
    shoulder = 1.0 - wp.smoothstep(half, half + 0.10, edge)
    depth = joint
    if profile == 0:
        depth = joint * wp.clamp(1.0 - edge / wp.max(half, 1.0e-4), 0.0, 1.0)
    elif profile == 2:
        half = 0.012
        joint = 1.0 - wp.smoothstep(half - 0.65 * pixel, half + 0.65 * pixel, edge)
        shoulder = joint
        depth = 0.35 * joint
    joint = wp.max(joint, end_joint)
    depth = wp.max(depth, 0.55 * end_joint)
    shadow = wp.lerp(late, resin, 0.35)
    lip = shoulder * (1.0 - joint)
    color = color + wp.vec3(0.022, 0.018, 0.012) * lip
    color = wp.lerp(color, shadow, 0.42 * joint + 0.06 * shoulder)

    roughness = 0.66
    if finish == 1:
        color = wp.cw_mul(color, wp.vec3(0.97, 0.95, 0.92))
        roughness = 0.46
    elif finish == 2:
        roughness = 0.32
    roughness = roughness + 0.035 * latewood + 0.04 * knot_collar + 0.05 * joint - 0.015 * fiber

    height = 0.64 + 0.007 * curl + 0.006 * fiber - 0.008 * latewood - 0.004 * strand
    height = height - 0.018 * knot_cover - 0.022 * knot_collar - 0.016 * knot_crack
    height = height - 0.095 * depth - 0.018 * shoulder + 0.008 * lip
    occlusion = 0.995 - 0.32 * joint - 0.07 * shoulder - 0.10 * knot_collar - 0.05 * knot_crack
    return color, height, roughness, occlusion


@wp.kernel(enable_backward=False)
def _bake_panel(
    seed: int,
    resolution: float,
    species: int,
    tone: int,
    profile: int,
    finish: int,
    boards: int,
    direction: int,
    groove: float,
    end_joints: int,
    channel: int,
    image: wp.array2d(dtype=wp.vec3),
    relief: wp.array2d(dtype=float),
    packed: wp.array3d(dtype=wp.vec4ub),
):
    row, col = wp.tid()
    height, width = wp.max(image.shape[0], relief.shape[0]), wp.max(image.shape[1], relief.shape[1])
    color, relief_height, roughness, occlusion = wood_panel(
        texel_uv(row, col, height, width), seed, resolution, species, tone, profile, finish,
        boards, direction, groove, end_joints,
    )
    if relief.shape[0] > 0:
        relief[row, col] = wp.clamp(relief_height, 0.0, 1.0)
    if packed.shape[0] > 0:
        packed[0, row, col] = _rgba8(_linear_color(color), 1.0)
        packed[2, row, col] = _rgba8(wp.vec3(wp.clamp(occlusion, 0.0, 1.0), wp.clamp(roughness, 0.0, 1.0), 0.0), 1.0)
        return
    if channel == 1:
        return
    result = wp.vec3(relief_height)
    if channel == 0:
        result = _linear_color(color)
    elif channel == 2:
        result = wp.vec3(roughness)
    elif channel == 4:
        result = wp.vec3(occlusion)
    image[row, col] = wp.vec3(
        wp.clamp(result[0], 0.0, 1.0), wp.clamp(result[1], 0.0, 1.0), wp.clamp(result[2], 0.0, 1.0)
    )


def _seed(seed):
    return 173 if seed is None else int(seed)


def _inputs(settings, seed, shape):
    return [
        _seed(seed), float(min(shape)), settings["species"], settings["tone"], settings["profile"], settings["finish"],
        settings["boards"], settings["direction"], settings["groove"], settings["end_joints"],
    ]


def bake_panel_map(settings, shape, map_type, seed, device):
    if map_type not in _CHANNELS:
        raise KeyError(f"Unknown map {map_type!r}. Available maps: {', '.join(_MAPS)}.")
    channel = _CHANNELS[map_type]
    image = wp.empty(shape, dtype=wp.vec3, device=device)
    device = image.device
    relief = wp.empty(shape if channel == 1 else (0, 0), dtype=float, device=device)
    unused = wp.empty((0, 0, 0), dtype=wp.vec4ub, device=device)
    wp.launch(
        _bake_panel, dim=shape,
        inputs=[*_inputs(settings, seed, shape), channel],
        outputs=[image, relief, unused], device=device,
    )
    if channel == 1:
        wp.launch(_write_normals, dim=shape, inputs=[relief, _NORMAL_STRENGTH], outputs=[image, unused], device=device)
    return image


def bake_panel_gltf(settings, shape, seed, device):
    packed = wp.empty((3, *shape), dtype=wp.vec4ub, device=device)
    device = packed.device
    relief = wp.empty(shape, dtype=float, device=device)
    unused = wp.empty((0, 0), dtype=wp.vec3, device=device)
    wp.launch(
        _bake_panel, dim=shape,
        inputs=[*_inputs(settings, seed, shape), 1],
        outputs=[unused, relief, packed], device=device,
    )
    wp.launch(_write_normals, dim=shape, inputs=[relief, _NORMAL_STRENGTH], outputs=[unused, packed], device=device)
    options = {
        "base_color_texture": {"index": 0},
        "normal_texture": {"index": 1},
        "metallic_roughness_texture": {"index": 2},
        "occlusion_texture": {"index": 2},
    }
    return list(packed.numpy()), options
