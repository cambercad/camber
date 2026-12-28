# camber

AI-ready CAD for people and agents: the same Python API, a small dependency footprint, and an optional OpenGL viewer.

![PTO shaft assembly modeled in Camber](assets/pto-shaft-hero.png)

The [PTO shaft example](Geo.Python/python/examples/pto_shaft/README.md) builds the assembly from Python parts and mates.

Parts are **triangle meshes**, ideally watertight for solid operations. Camber uses constrained sketches and analytic curves or NURBS surfaces to construct geometry; exact-rational CSG operates on the resulting meshes. You can also import and edit STL and OBJ meshes.

Camber is an independent mesh kernel. `camber.cqcompat` offers a CadQuery-style API; it does not use OpenCascade.

Status: Camber is alpha software. APIs and file formats may change, and some
modeling operations are still incomplete.

## API design

This guideline applies throughout Camber: the kernel, language bindings,
modelling and verification tools, rendering, diagnostics, and examples.

Camber's tools should serve engineers, Python users, and AI agents through the
same API. Prefer familiar CAD operations, constrained sketches, explicit part
interfaces, and inspectable assembly relationships. Keep roles clear: geometry
constructs parts, mates locate occurrences, and inspection reports model state.

Add public methods for recurring modelling or verification tasks, reuse existing
kernel and renderer capabilities, and avoid parallel APIs for humans and agents.
Return structured results that can also be displayed, state units and tolerances,
and identify affected components in errors. Inspection should not silently alter
the model or treat a failed calculation as a successful check.

## Install

Install **`cambercad`** from PyPI and import it as **`camber`**.

Wheels support CPython **3.10+** on Windows x86-64 and Linux x86-64. The Linux wheel's platform tag indicates its minimum glibc version. There is no macOS wheel.

```text
pip install cambercad
```

The kernel requires `cffi`, which pip installs automatically. For the OpenGL
viewer, interactive sketching, or image rendering, install the `view` extra
(`pyglet>=2.1,<3` and `numpy`). These features need a working OpenGL context.

```text
pip install "cambercad[view]"
```

```python
import camber
```

See the [Python guide](Geo.Python/README.md)
for examples, viewer controls, and the experimental modeling workspace.

For headless NVIDIA OptiX stills, install the optional extra in a Python 3.12+
environment on Windows x64 or Linux x86-64 with a supported NVIDIA GPU and driver:

```text
pip install "cambercad[pathtracing]"
```

Use `render_image(..., backend="pathtrace", samples=32)`. The default renderer
and interactive viewer are unchanged. Install `cambercad[view,pathtracing]`
for both features. See the [path tracing example](Geo.Python/README.md#path-traced-stills).

## Tests

From the repo root, after a local wheel is installed in `.venv` (or `Geo.Python/.venv`):

```powershell
.\run-tests.ps1
```

```bash
./run-tests.sh
```

The scripts run the C# solution tests and Python `unittest` against the
checkout's Python code and the wheel's native library. Install the `view`
extra for viewer tests; OpenGL integration tests also require `CAMBER_TEST_GL=1`.
To include the OptiX GPU smoke test, install the `pathtracing` extra and set
`CAMBER_TEST_OPTIX=1`.
For C# only: `dotnet test GeoTests/GeoTests.csproj -c Release`.
See the [C# test guide](GeoTests/README.md) for details.

## What you get

- Sketch → extrude / revolve / loft / boolean
- Load / edit triangle meshes from outside camber
- Named topology for picking and scripting
- Export: STL, OBJ, STEP, IGES, USDA
- Optional viewer: pyglet

## Wheels output (`dist/`)

The Windows and Linux build scripts put Camber wheels in the repository root's `dist/` folder:

```text
camber/
  dist/
    cambercad-<version>-py3-none-win_amd64.whl
    cambercad-<version>-py3-none-manylinux_<glibc>_x86_64.whl
```

Dependency wheels are not copied to `dist/`. The build scripts use platform
tags for the native libraries; auditwheel checks and tags the Linux wheel.
The glibc requirement for a new build depends on its toolchain.

## Build the wheel (Windows)

Needs: Python 3.10+, a current servicing release of the .NET 10 SDK, and VS
**Desktop development with C++** (for Native AOT publish).

From the repository root:

```powershell
cd Geo.Python
python -m venv .venv
.\.venv\Scripts\Activate.ps1
.\publish-wheel.ps1
python -m pip install "..\dist\<wheel-filename>"
python python\smoke.py
```

For viewer support, append `[view]` to the wheel filename inside the quotes.

## Build the wheel (Linux / WSL Ubuntu 24.04)

Native AOT must be compiled **on Linux** (WSL is fine). Cross-compiling a Linux wheel from Windows is not supported here.

The script needs a .NET 10 SDK, a C/C++ toolchain, and Python 3.10+ with headers
and venv support. On Ubuntu, `--bootstrap` installs system dependencies and
installs the .NET SDK if not already present. On WSL, first install `rsync`
if building from a Windows drive; the script copies the checkout to the Linux
filesystem for Native AOT.

```bash
cd Geo.Python                     # from the repository root
bash publish-wheel.sh --bootstrap # omit --bootstrap on subsequent builds
cd ..
python3 -m venv .venv
.venv/bin/python -m pip install "dist/<wheel-filename>"
.venv/bin/python Geo.Python/python/smoke.py
```

Replace `<wheel-filename>` with the filename printed by the build script.
Append `[view]` to it inside the quotes for viewer support.

## Cache expensive viewer scenes

`cached_scene` stores versioned display data. A cache hit skips the builder;
named selection and measurements in `show()` still work. The result is a
`DisplayScene`, not editable geometry.

```python
from camber import Part, cached_scene, show

length = 30

def build():
    part = Part((-100, -100, -100), (100, 100, 100))
    return part.cuboid((0, 0, 0), (length, 10, 5), name="blank")

show(cached_scene(build, sources=[__file__], params={"length": length}))
```

List every source file or asset that influences the model and put changing
non-file inputs in JSON-serializable `params`. Changes to these inputs, the
Camber implementation, or the cache format invalidate the cache. It lives
in `.camber-cache/` beside the first source (git-ignored); `refresh=True`
forces a rebuild. An unreadable or unwritable cache file does not prevent a
freshly built scene from opening.

## C# solution

Open [`camber.sln`](camber.sln). Key projects:

| Project | Role |
|---------|------|
| `Geo.Python` | Native AOT + DotWrap FFI |
| `GeoTests` | C# unit tests (`dotnet test`) |
| `Geo` | Public CAD API, mesh construction, export |
| `GeoMeta` | Naming / metadata |
| `CSG` | Boolean / mesh CSG |
| `Curves` | 2D curves, NACA, gears, sketcher helpers |
| `GeoCore` | Vectors, meshes, adjacency |
| `GeoSolver` | Sketch / constraint solver |
| `NURBS` | NURBS + Clipper-based tessellation |
| `Remeshing` | Mesh cleanup |
| `Triangulation` | Constrained triangulation |
| `RationalNumbers` | Exact rationals (`BigRational` et al.) |

## Third-party code

See the [vendored Clipper license](third_party/Boost-Software-License-1.0-Clipper.txt).

| Component | License | Where | Notes |
|-----------|---------|--------|--------|
| **Clipper** 6.4.2 C# (Angus Johnson) | Boost Software License 1.0 | `NURBS/Triangulator/Clipper.cs` | Polygon clipping / offsets |
| **DotWrap** 0.3.0 (NuGet, build-time) | MIT | `Geo.Python/Geo.Python.csproj` | Generates the Python native module |