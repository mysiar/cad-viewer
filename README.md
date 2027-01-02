# cad-viewer

Simple cross-platform CAD viewer written in Rust (`eframe/egui` + OpenGL via `glow`).

![doc/img2.png](doc/img2.png)

## Features

- **CAD and 3D models:** open binary or ASCII STL files, 3MF packages (including external `.model` parts and build transforms), Wavefront OBJ files, Autodesk 3DS binary files, Rhino models (`.3dm`), AMF XML files, OpenCASCADE BREP shapes (`.brep`/`.brp`), COLLADA DAE files, AutoCAD DWG drawings, ASCII DXF drawings, Autodesk Fusion 360 designs (`.f3d`) and archives with linked designs (`.f3z`), binary FBX files, FreeCAD FCStd documents, glTF (GLTF) files, binary glTF (GLB) files, IGES (`.igs`/`.iges`) files, Autodesk Inventor IPT parts and IAM assemblies, Siemens JT models (`.jt`), Geomview OFF and Stanford PLY meshes, ACIS SAT files, OpenSCAD models (`.scad`), SketchUp SKP models, SOLIDWORKS SLDPRT parts and SLDASM assemblies, Solid Edge parts and sheet metal (`.par`/`.psm`), STEP (`.step`/`.stp`) files, USD scenes (`.usdc`/`.usdz`), VRML scenes (`.wrl`), X3D scenes (`.x3d`/`.x3dv`), and Parasolid (`.x_t`/`.x_b`) files; units are converted to millimetres where the format defines them
- **Vector graphics:** open CGM drawings and SVG images (`.svg`/`.svgz`) in their colours, on the background of the file or on white
- Interactive orbit / pan / zoom camera with perspective and orthographic projection
- Wireframe display of 2D and 3D drawing curves; flat drawings open in a top view
- Solid model with optional shading, triangle wireframe, and ground grid; shading, grid, and orthographic projection are switched off for vector graphics, and come back with the next model
- Open a model via dialog, CLI argument, drag & drop, or `Ctrl/Cmd+O`
- Reload the current file from disk (`Ctrl/Cmd+R`)
- Files load in the background, with an indicator; the window stays responsive
- Recent files list, with configurable limit and option to remember the last folder
- Built-in third-party license viewer (generated at compile time from `Cargo.lock`)
- Settings and window state persisted between runs
- Keyboard: `Ctrl/Cmd+O` open, `Ctrl/Cmd+R` reload, `Home` reset view, `W` wireframe, `S` shading, `G` grid, `F` flip
- Mouse: left-drag orbit, right/middle-drag pan, scroll/pinch zoom, double-click reset view
- Runs on Linux, macOS, and Windows (same codebase)

## Quick start (Linux x64)

```bash
make deps-ubuntu        # system build packages (Ubuntu/Debian)
make install-rust-unix  # Rust via rustup
source "$HOME/.cargo/env"
make build
make run CAD=tests/fixtures/example.stl
```

`CAD` can be any CAD or 3D model: `.stl`, `.3mf`, `.obj`, `.3ds`, `.3dm`, `.amf`, `.brep`, `.brp`, `.dae`, `.dwg`, `.dxf`, `.f3d`, `.f3z`, `.fbx`, `.fcstd`, `.gltf`, `.glb`, `.iam`, `.igs`, `.iges`, `.ipt`, `.jt`, `.off`, `.ply`, `.sat`, `.sab`, `.scad`, `.skp`, `.sldasm`, `.sldprt`, `.par`, `.psm`, `.step`, `.stp`, `.usd`, `.usdc`, `.usdz`, `.wrl`, `.wrz`, `.x3d`, `.x3dv`, `.x3dz`, `.x_t`, or `.x_b`; or a vector graphics file: `.cgm`, `.svg`, or `.svgz` (extensions are matched case-insensitively).

## Prerequisites

### 1) Rust toolchain

Install Rust via rustup (Linux/macOS):

```bash
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
source "$HOME/.cargo/env"
```

Windows (PowerShell, install rustup from https://rustup.rs first) or:

```powershell
winget install Rustlang.Rustup
```

Verify:

```bash
cargo --version
rustc --version
```

### 2) System build dependencies (Linux only)

`eframe` (glutin/winit + OpenGL) needs common X11/Wayland/GL dev packages. On Debian/Ubuntu:

```bash
sudo apt-get update
sudo apt-get install -y \
  build-essential pkg-config \
  libxkbcommon-dev libwayland-dev \
  libx11-dev libxcursor-dev libxrandr-dev libxi-dev \
  libgl1-mesa-dev libegl1-mesa-dev \
  libfontconfig1-dev
```

(Other distros: install the equivalent `libxkbcommon`, `wayland`, `X11`, `OpenGL`, `fontconfig` dev packages. Or run `make deps-ubuntu`.)

macOS: Xcode Command Line Tools (`xcode-select --install`).  
Windows: Visual Studio Build Tools (C++ workload) / MSVC toolchain.

## Build

```bash
cargo build --release
```

or via the Makefile:

```bash
make build      # same as cargo build --release
make check      # cargo check
make clippy     # cargo clippy -D warnings
make test       # cargo test
make fmt        # cargo fmt
make clean      # cargo clean
make ghci       # run the GitHub Actions checks locally (installs typos and cargo-deny if needed)
```

Binary: `target/release/cad-viewer` (or `cad-viewer.exe` on Windows).

## Run

```bash
# with dialog
cargo run --release

# open a model directly
cargo run --release -- tests/fixtures/example.stl
cargo run --release -- tests/fixtures/example.3mf
cargo run --release -- tests/fixtures/example.obj
cargo run --release -- tests/fixtures/example.off
cargo run --release -- tests/fixtures/example.3ds
cargo run --release -- tests/fixtures/example.3dm
cargo run --release -- tests/fixtures/example.amf
cargo run --release -- tests/fixtures/example.brep
cargo run --release -- tests/fixtures/example.cgm
cargo run --release -- tests/fixtures/example.dae
cargo run --release -- tests/fixtures/example.dwg
cargo run --release -- tests/fixtures/example.dxf
cargo run --release -- tests/fixtures/example.f3d
cargo run --release -- tests/fixtures/example.f3z
cargo run --release -- tests/fixtures/example.fbx
cargo run --release -- tests/fixtures/example.FCStd
cargo run --release -- tests/fixtures/example.gltf
cargo run --release -- tests/fixtures/example.glb
cargo run --release -- tests/fixtures/example.igs
cargo run --release -- tests/fixtures/example.iam
cargo run --release -- tests/fixtures/example.ipt
cargo run --release -- tests/fixtures/example.jt
cargo run --release -- tests/fixtures/example.ply
cargo run --release -- tests/fixtures/example.sat
cargo run --release -- tests/fixtures/example.scad
cargo run --release -- tests/fixtures/example.skp
cargo run --release -- tests/fixtures/example.sldasm
cargo run --release -- tests/fixtures/example.sldprt
cargo run --release -- tests/fixtures/example.par
cargo run --release -- tests/fixtures/example.step
cargo run --release -- tests/fixtures/example.svg
cargo run --release -- tests/fixtures/example.usdc
cargo run --release -- tests/fixtures/example.usdz
cargo run --release -- tests/fixtures/example.wrl
cargo run --release -- tests/fixtures/example.x3d
cargo run --release -- tests/fixtures/example.x_t
```

With the Makefile:

```bash
make run                                    # file dialog
make run CAD=tests/fixtures/example.stl     # open a file
make run-cad CAD=tests/fixtures/example.3mf # same, explicit target
```

## Install (Linux)

```bash
make install    # do not prefix with sudo; it is used only for copying the files
make uninstall
```

This installs the binary, the desktop entry, and the file types of all supported extensions to
`/usr/local` (change it with `PREFIX=`), so that file managers offer CAD Viewer for them. To make it
the default application for a type, for example STEP:

```bash
xdg-mime default cad-viewer.desktop model/step
```

## Supported formats

### CAD and 3D models

- **STL** — binary and ASCII. Units are assumed to be millimetres.
- **3MF** — ZIP packages with triangle mesh objects, components, and build items.
  External model parts referenced by components (`p:path`) are resolved relative to the
  package root / referencing part. Build and component transforms are applied, and model
  units (`micron`, `millimeter`, `centimeter`, `inch`, `foot`, `meter`) are scaled to
  millimetres.
- **OBJ** — Wavefront OBJ polygon meshes. Positive and negative vertex indices and polygon
  faces (triangulated as fans) are supported; texture coordinates, normals, materials, and
  non-face primitives are ignored. Units are assumed to be millimetres.
- **OFF** — Geomview polygon meshes in ASCII or binary form, including the `C`, `N`, `ST`, and `4`
  header variants. Colours, normals, and texture coordinates are ignored; `nOFF` is not supported.
- **3DS** — Autodesk 3D Studio binary files. Vertex lists and triangular face lists are
  supported. Units are assumed to be millimetres.
- **3DM** — Rhino models saved by version 2 or newer. Solids, surfaces, extrusions, SubD objects, meshes,
  and curves are shown and converted to millimetres, and blocks are shown at their positions; hidden
  objects and layers are skipped. Files of Rhino 1, blocks linked from other files, points, texts,
  hatches, and materials are not supported. Partly sharp SubD edges are shown smooth.
- **AMF** — Additive Manufacturing Format XML files. Vertices, triangles, and units are supported.
- **BREP** — OpenCASCADE shapes in text form (`.brep`/`.brp`), as written by FreeCAD and other programs.
  Units are assumed to be millimetres. Binary BREP files are not supported.
- **DAE** — COLLADA XML files. Position arrays, triangle index primitives, and units are supported.
- **DWG** — AutoCAD drawings from R13 to 2018 and newer. Model space 3D solids, regions, 3D faces,
  meshes, filled solids, lines, arcs, circles, ellipses, splines, helices, polylines, block
  references, and dimensions are shown; hidden layers are skipped. Coordinates are kept in drawing units. Text,
  hatches, custom objects, external references, and colours are not supported.
- **DXF** — ASCII drawings. `3DFACE`, `SOLID`, `TRACE`, polyface and polygon meshes, solids stored
  as ACIS text (up to AutoCAD 2010), lines, arcs, circles, ellipses, splines, helices, polylines,
  block references, and dimensions are shown; hidden layers are skipped. `$INSUNITS` is converted to
  millimetres. Binary DXF, text, hatches, and colours are not supported.
- **F3D** / **F3Z** — Autodesk Fusion 360 designs, and archives that contain a design with its linked designs.
  The finished bodies of all components are shown at their positions and converted to millimetres;
  hidden bodies are skipped, but hidden components are shown. Sketches, meshes, and appearances are
  not supported, and neither are archives from about 2016.
- **FBX** — Binary FBX 7.x files (including 7500+ 64-bit nodes and compressed arrays). Mesh polygons
  are triangulated, node hierarchy and geometric transforms are applied, and `UnitScaleFactor` is
  converted to millimetres. ASCII FBX files are not supported.
- **FCStd** — FreeCAD documents (`.FCStd`/`.fcstd`). Visible shape objects are read from `Document.xml`
  and their OpenCASCADE ASCII BREP shapes are parsed and tessellated, including object placements and
  analytic/NURBS curves and surfaces.
- **GLTF** — JSON glTF 2.0 files. Buffers embedded as data URIs or referenced by relative external
  `.bin` files are resolved, and scene node transforms, accessors, sparse accessors, and triangle,
  triangle-strip, and triangle-fan primitives are supported. External HTTP(S) buffer URIs and Draco
  compression are not supported.
- **GLB** — Binary glTF 2.0 files. Embedded JSON/BIN chunks, scene node transforms, accessors, sparse
  accessors, and triangle, triangle-strip, and triangle-fan primitives are supported. Draco compression
  is not supported.
- **IGES** — Initial Graphics Exchange Specification files (`.igs`/`.iges`). Fixed 80-column
  S/G/D/P/T records are parsed, and trimmed parametric surfaces (entity 144) over planes (108) and
  surfaces of revolution (120) are tessellated using their trim boundaries (142) and curve entities
  (lines, circular arcs, composite curves) with 124 transformation matrices.
- **IAM** — Autodesk Inventor assemblies. The parts are shown at their saved positions, and components
  that are hidden in the active view are left out. Inventor assemblies don't contain any shapes, so the part
  files are needed: they are looked up next to the assembly, in folders with the same names as before, and
  in the folders below it. Cuts and welds that were made in the assembly, and appearances, are not supported.
- **IPT** — Autodesk Inventor parts. The boundary representation of the finished part is tessellated
  and converted to millimetres. Procedural surfaces without a stored B-spline approximation are
  spanned from their edges. Sketches and appearances are not supported.
- **JT** — Siemens JT models of version 8 to 10. The triangles of the finest level of detail are shown at the
  position of each part, in the unit of the file. Assemblies can refer to part files, which are also found in
  the folders below the assembly. Exact surfaces, lines, points, colours, and annotations are not shown, so
  files without triangles can't be opened.
- **PLY** — Stanford polygon meshes in ASCII or binary form (both byte orders). Faces, triangle strips,
  and edges are supported; colours and normals are ignored, and point clouds are not displayed. Units
  are assumed to be millimetres.
- **SAT** — ACIS solid models in text (`.sat`) or binary (`.sab`) form, converted to millimetres.
- **SCAD** — OpenSCAD models. The program in the file is interpreted by the viewer itself; OpenSCAD is
  not needed. Files named in `include`, `use`, `import()`, and `surface()` are looked up next to the
  model, in `OPENSCADPATH`, and in the OpenSCAD library folders. Flat models are shown at z = 0, and
  the parts marked with `%` or `*` are left out. `text()` uses Liberation Sans or Arial if one of them
  is installed, and the font of the user interface otherwise.
- **SKP** — SketchUp models saved by version 7 to 2020. Faces, loose edges, groups, and components are
  shown; hidden entities and layers are skipped. Files of version 2021 or newer have to be saved as an
  older version first. Materials and textures are ignored.
- **SLDASM** — SOLIDWORKS assemblies. The parts are shown at their saved positions, and hidden and suppressed
  components are left out. Part files are looked up next to the assembly, in folders with the same names as
  before, and in the folders below it. For parts that are not found, the coarser display mesh inside of the
  assembly is shown. Cuts and welds that were made in the assembly, and appearances, are not supported.
- **SLDPRT** — SOLIDWORKS parts. The bodies are read from the embedded Parasolid data: those of the
  configuration that was shown last if the file has them, and of the first one otherwise. If they can't be
  read, or faces come out wrong, the saved display mesh is shown. Appearances are not supported.
- **PAR, PSM** — Solid Edge parts and sheet metal. All design bodies are read from the embedded Parasolid
  data. Assemblies (`.asm`), drawings, sketches, and colours are not supported.
- **STEP** — AP203, AP214, and AP242 files (`.step`/`.stp`). Solids, surface models, tessellated shapes,
  and assemblies with their placements are supported, and units are converted to millimetres. Colours and
  product information are ignored.
- **USDC / USDZ** — binary Universal Scene Description layers (`.usdc`, binary `.usd`) and packages.
  Meshes and basic shapes are shown with their transforms at the first animation frame; references inside
  of the file or package are followed. Text layers (`.usda`), variants, point instancers, subdivision, and
  materials are not supported. The scene unit and up axis are respected.
- **VRML** — scenes of version 1.0 and 2.0 (VRML97), also compressed (`.wrl`/`.wrz`). Meshes, lines, basic
  shapes, extrusions, elevation grids, prototypes, and linked files next to the model are shown; materials,
  textures, texts, and points are not supported. The files do not contain their unit: models exported with
  KiCad StepUp are converted from tenths of an inch, models below 0.1 units are taken as metres, and all others
  as millimetres. The axes are kept as they are in the file.
- **X3D** — scenes in XML (`.x3d`, compressed `.x3dz`) and classic (`.x3dv`) form, with the same contents as
  VRML, and also triangle and quad sets, flat shapes, and CAD assemblies, parts, and faces. The unit of the file
  is used if it has one; if not, the same rules as for VRML apply. Models are turned from y up to z up. Binary files (`.x3db`), prototypes in other
  files, NURBS, and geospatial nodes are not supported.
- **X_T** — Parasolid transmit files in text (`.x_t`) or neutral binary (`.x_b`) form. Blend surfaces are
  approximated, and models are converted to millimetres.

### Vector graphics

These are pictures instead of models. Shading, grid, and orthographic projection are
switched off and can't be changed while they are open; the settings for models are kept.

- **CGM** — Computer Graphics Metafiles (ISO 8632, WebCGM) in the binary and the clear text encoding. Lines,
  curves, and filled shapes are shown with their colours and widths on the background of the file, or on white
  if it has none. Several pictures of a file are placed next to each other. Drawings with a metric scale are
  converted to millimetres; otherwise one unit is one millimetre. Hatched and patterned shapes are shown as
  outlines, and dashed lines as solid ones. Texts, markers, and images are not shown.
- **SVG** — Scalable Vector Graphics, also compressed (`.svg`/`.svgz`). Shapes, strokes with dashes, styles, linear
  and radial gradients, patterns, transparency, clip paths, and texts are shown in their real size (96 pixels are one
  inch) on white, or on dark grey if everything in the file is almost white. Texts use the installed fonts. Masks have
  hard edges, and overlapping shapes of a transparent group are visible through each other. Images, filters such as
  blur and shadows, blend modes, animations, and scripts are not supported; the status bar mentions the parts that
  are missing.

## Controls

| Input               | Action                                                                                                                                                                                                                                                                                                                                                 |
| ------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Left drag           | Orbit camera                                                                                                                                                                                                                                                                                                                                           |
| Right / middle drag | Pan camera                                                                                                                                                                                                                                                                                                                                             |
| Scroll / pinch      | Zoom                                                                                                                                                                                                                                                                                                                                                   |
| Double-click        | Reset view                                                                                                                                                                                                                                                                                                                                             |
| `Home`              | Reset view and orientation                                                                                                                                                                                                                                                                                                                             |
| `W`                 | Toggle wireframe                                                                                                                                                                                                                                                                                                                                       |
| `S`                 | Toggle shading                                                                                                                                                                                                                                                                                                                                         |
| `G`                 | Toggle ground grid                                                                                                                                                                                                                                                                                                                                     |
| `F`                 | Turn the model upside down                                                                                                                                                                                                                                                                                                                             |
| `Ctrl/Cmd+O`        | Open file dialog                                                                                                                                                                                                                                                                                                                                       |
| `Ctrl/Cmd+R`        | Reload current file                                                                                                                                                                                                                                                                                                                                    |
| Drag & drop         | Open dropped `.stl` / `.3mf` / `.obj` / `.3ds` / `.3dm` / `.amf` / `.brep` / `.brp` / `.dae` / `.dwg` / `.dxf` / `.f3d` / `.f3z` / `.fbx` / `.fcstd` / `.gltf` / `.glb` / `.iam` / `.igs` / `.iges` / `.ipt` / `.jt` / `.off` / `.ply` / `.sat` / `.sab` / `.scad` / `.skp` / `.sldasm` / `.sldprt` / `.par` / `.psm` / `.step` / `.stp` / `.usd` / `.usdc` / `.usdz` / `.wrl` / `.wrz` / `.x3d` / `.x3dv` / `.x3dz` / `.x_t` / `.x_b` model, or `.cgm` / `.svg` / `.svgz` graphics |

## Project layout

```
.
├── Cargo.toml / Cargo.lock
├── Makefile                    # convenience targets (deps, build, run, install)
├── build.rs                    # generates the embedded third-party license catalog
├── LICENSE
├── README.md
├── cad-viewer.desktop          # Linux desktop entry
├── cad-viewer-mime.xml         # Linux file types (MIME) of the supported extensions
├── deny.toml / _typos.toml     # cargo-deny and typos configuration
├── .github/                    # CI, release, audit, typos workflows, dependabot
├── tests/fixtures             # sample models for the tests, with sources and licenses
└── src
    ├── main.rs                 # app state, menus, dialogs, persistence
    ├── mesh.rs                 # mesh/vertex data, normals, bounds, ground grid
    ├── render.rs               # OpenGL renderer, shaders, camera
    └── loader
        ├── mod.rs              # format detection and common loading API
        ├── acis.rs            # ACIS SAT/SAB solid parser and tessellator (DWG, F3D, IPT, SAT)
        ├── amf.rs              # AMF XML parser
        ├── brep.rs             # curves, surfaces, and face tessellation of solid models
        ├── cgm/                # Computer Graphics Metafile reader
        ├── dae.rs              # COLLADA DAE XML parser
        ├── drawing.rs         # curve and block helpers (CGM, DWG, DXF)
        ├── dwg.rs             # AutoCAD DWG parser
        ├── dxf.rs              # AutoCAD ASCII DXF parser
        ├── f3d.rs              # Autodesk Fusion 360 design and archive parser
        ├── fbx.rs              # binary FBX parser
        ├── fcstd.rs            # FreeCAD FCStd document and OpenCASCADE BREP parser
        ├── files.rs            # search for the part files of assemblies (IAM, JT, SLDASM)
        ├── gltf.rs             # glTF (GLTF) and binary glTF (GLB) parser
        ├── iam/                # Autodesk Inventor assembly reader
        ├── igs.rs              # IGES trimmed surface and curve parser
        ├── ipt.rs             # Autodesk Inventor part parser
        ├── jt/                 # Siemens JT reader
        ├── json.rs            # JSON parser (F3Z, GLTF)
        ├── obj.rs              # Wavefront OBJ polygon mesh parser
        ├── off.rs              # Geomview OFF polygon mesh parser
        ├── ole.rs              # OLE2 compound document reader (IAM, IPT, SLDASM, SLDPRT, PAR, PSM)
        ├── parasolid.rs        # Parasolid XT parser (X_T, SLDPRT, PAR, PSM)
        ├── patch.rs           # meshing of faces with edges in surface parameters (BREP, FCStd, 3DM)
        ├── painter.rs          # coloured triangles and lines of vector graphics (CGM, SVG)
        ├── ply.rs              # Stanford PLY mesh parser
        ├── rhino/              # Rhino 3DM parser
        ├── rse.rs              # Autodesk Inventor segment reader (IAM, IPT)
        ├── sat.rs              # ACIS SAT/SAB file loader
        ├── scad/               # OpenSCAD parser, interpreter, and solid modeling
        ├── skp.rs              # SketchUp model parser
        ├── solidedge.rs        # Solid Edge part container reader
        ├── sldasm/             # SOLIDWORKS assembly reader
        ├── sldprt.rs           # SOLIDWORKS part container reader
        ├── step.rs             # STEP (ISO 10303-21) parser
        ├── stl.rs              # binary and ASCII STL parser
        ├── svg.rs              # SVG shapes, gradients, patterns, and clip paths
        ├── threeds.rs          # Autodesk 3DS binary parser
        ├── threemf.rs          # 3MF package parser
        ├── trim.rs             # trimmed surface triangulation
        ├── usd.rs              # USD crate and USDZ package parser
        └── vrml/               # VRML and X3D parser
```

The app shows all bundled license texts in its "Third-Party Library Licenses" window
(generated at compile time from `Cargo.lock`).

## Known limitations / next steps

- OpenGL 3.3 core is required by the viewport shaders
- DWG drawings are shown in their own drawing units, and solids that AutoCAD 2013+ splits into several data store pages (roughly above 256 KB) are skipped
- STL, OBJ, OFF, and PLY models are assumed to be in millimetres (the formats have no unit metadata)
- 3MF support covers triangle mesh objects, components, build transforms, and units; materials, textures, and extension geometry are ignored
- OpenSCAD: colours, `echo()` output, SVG import, `dxf_dim()`, and `dxf_cross()` are not supported, `minkowski()` needs one convex operand per pair of solids, and models that take more than 60 seconds are given up
- Models are loaded synchronously on the UI thread
- Single model view; no measurement or section tools yet

## Credits

This application was written by [OpenCode](https://opencode.ai/) and [Claude](https://claude.com/claude-code), AI coding agents, following prompts given through the command line interface.
