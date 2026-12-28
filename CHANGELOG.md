# Changelog

## Unreleased

- Added headless `floor_plan` sections with drawing dimensions, annotations,
  and print-scale SVG export.
- Faster exact arithmetic and Boolean processing, including intersection and
  face-lineage classification.
- Improved loft tessellation, closed seams and end caps.
- Expanded SVG sketch import and PNG export.
- Added display-scene caching, selection inspection improvements and OpenGL
  perspective stills. The optional viewer does not require CUDA.
- Added optional headless OptiX path tracing for perspective stills. The
  OpenGL viewer uses pyglet 2.1 so both rendering extras can be installed together.
- Added procedural wood paneling recipes for room and ceiling Täfer, including
  whitish and brown variants.
