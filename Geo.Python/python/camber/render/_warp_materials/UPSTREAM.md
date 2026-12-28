# Vendored Warp-OptiX procedural materials

The Python files in this directory are the unmodified
`warp_optix/warp_optix/_src/procedural_materials` subtree from
[NVIDIA Warp-OptiX PR #49](https://github.com/NVIDIA/warp-optix/pull/49), commit
`88fbc8243840555e1e576bfb293c3f3d50207958`. They are copyright NVIDIA
CORPORATION & AFFILIATES and licensed under Apache-2.0; see `LICENSE.txt`.
The procedural recipes were informed by ambientCG CC0 textures; no texture
assets are included.

Camber's adapters and disk cache are in `../procedural/`, outside the
vendored subtree. Update `_BAKER_VERSION` there when updating the source.
