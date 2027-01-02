# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [1.12.0] - 2027-01-01

### Added

- Computer Graphics Metafile (`.cgm`) loading in the binary and the clear text encoding: lines, curves, filled shapes, segments, and files with several pictures
- Colours and line widths of CGM drawings, on the background of the file or on white if it has none
- Scalable Vector Graphics (`.svg`, `.svgz`) loading: shapes, strokes, gradients, patterns, transparency, clip paths, and texts. Parts that can't be shown are mentioned in the status bar
- Shading, grid, and orthographic projection are off and disabled for CGM and SVG files; the settings for models are kept
- CAD and 3D models are listed separately from vector graphics in the README and the About dialog
- File dialog filter, About dialog entry, and Linux file types for both formats
- CGM and SVG samples with tests

## [1.11.0] - 2027-01-01

### Added

- Siemens JT (`.jt`) loading for version 8 to 10: the finest triangles of all parts at their positions, assemblies with separate part files, and unit conversion. Parts that are missing or can't be read are mentioned in the status bar
- File dialog filter, About dialog entry, and Linux file type for the format
- JT sample with tests

## [1.10.0] - 2027-01-01

### Added

- Autodesk Fusion 360 archive (`.f3z`) loading: a design with its linked designs, also nested ones, at their saved positions. Linked designs that are not in the file are mentioned in the status bar
- File dialog filter, About dialog entry, and Linux file type for the format
- Fusion 360 archive sample with tests

### Changed

- Files load in the background: the window no longer freezes, an indicator shows the file name and the elapsed time, and the previous model stays visible until the new one is ready

### Fixed

- F3D designs: some visible bodies with their own appearance were missing, helper bodies were shown in place of finished ones, and some designs did not open

## [1.9.0] - 2027-01-01

### Added

- Autodesk Inventor assembly (`.iam`) loading: parts and sub-assemblies at their saved positions, without hidden components. Part files are also found if the folder was moved, and missing ones are named in the status bar
- File dialog filter, About dialog entry, and Linux file type for the format
- Inventor assembly sample with tests

### Fixed

- IPT parts saved by newer versions of Inventor, which use Zstandard compression, could not be opened

## [1.8.0] - 2027-01-01

### Added

- SOLIDWORKS assembly (`.sldasm`) loading: parts and sub-assemblies at their saved positions, without hidden and suppressed components. Part files are also found if the folder was moved, and missing ones are replaced by the display mesh inside of the assembly
- SLDPRT files whose bodies can't be read, or come out with wrong faces, are shown with their saved display mesh
- File dialog filter, About dialog entry, and Linux file type for the format
- SOLIDWORKS assembly sample with tests

### Changed

- SLDPRT files show the configuration that was active when they were saved, if the file has its bodies

### Fixed

- SLDPRT parts that were imported from other programs could not be opened
- Parts with threads in Parasolid data (X_T, SLDPRT, PAR, PSM) could not be opened

## [1.7.0] - 2027-01-01

### Added

- Solid Edge loading: parts (`.par`) and sheet metal (`.psm`) with all their design bodies
- File dialog filter, About dialog entry, and Linux file types for the format
- Solid Edge sample model with tests

### Fixed

- Ring edges on revolved and offset surfaces in Parasolid data (also X_T and SLDPRT) were cut to a few points or put in the wrong place
- Offsets of closed tubes in Parasolid data could be filled wrongly at their ends

## [1.6.0] - 2027-01-01

### Added

- X3D loading in XML (`.x3d`, compressed `.x3dz`) and classic (`.x3dv`) form: everything that is shown from VRML files, triangle and quad sets, flat shapes, CAD assemblies with parts and faces, prototypes, and units of lengths and angles
- File dialog filter, About dialog entry, and Linux file types for the format
- X3D sample model with tests

### Changed

- VRML files that use prototypes from other files show a warning in the status bar

## [1.5.0] - 2027-01-01

### Added

- VRML (`.wrl`, compressed `.wrz`) loading for version 1.0 and 2.0 (VRML97): meshes, lines, basic shapes, extrusions, elevation grids, prototypes, and linked files, with unit conversion for KiCad StepUp models and models in metres
- File dialog filter, About dialog entry, and Linux file type for the format
- VRML sample model with tests

## [1.4.0] - 2027-01-01

### Added

- Rhino (`.3dm`) loading for files of Rhino 2 and newer: solids, surfaces, extrusions, SubD objects, meshes, curves, and blocks, with unit conversion, and hidden objects and layers left out, with a warning in the status bar if something could not be read
- File dialog filter, About dialog entry, and Linux file type for the format
- 3DM sample models with tests

### Changed

- "All files" is now right below "CAD models" in the file dialog

### Fixed

- Wrongly filled flat faces where a corner of the outline is in line with an edge of a hole, in all solid formats

## [1.3.0] - 2027-01-01

### Added

- Autodesk Fusion 360 (`.f3d`) loading: finished bodies of all components with their positions, modelled threads, designs with and without a history, unit conversion, and hidden bodies left out, with a warning in the status bar if positions or components could not be read
- OpenCASCADE BREP (`.brep`/`.brp`) loading of shapes in text form
- File dialog filters, About dialog entries, and Linux file types for both formats
- Shading toggle in the toolbar, the View menu, and with the `S` key; without shading, surfaces have a single color
- Flip button in the toolbar, the View menu, and with the `F` key, which turns the model upside down to show its underside from above
- Desktop entry and file type definitions in the Linux release archive
- BREP, 3MF, STL, and OBJ sample models with tests

### Fixed

- Smeared shading on flat faces next to edges in all formats: only curved surfaces are smoothed now, and edges stay sharp
- Missing, folded, or wrongly filled faces in FCStd files: the edges stored in the parameters of each surface are now used, which also covers seams, poles, repeated edges, and holes that touch their outline
- FCStd files with shapes in version 3 of the BREP format, or with internal and external shapes, which did not open
- Long narrow rounded faces that were drawn too flat, in all solid formats
- Missing faces in ACIS data (SAT, SAB, IPT, DWG, DXF) with imprecise edges or many shared surfaces
- Slow opening of flat faces with hundreds of holes, such as circuit boards
- `make run CAD=...` did not open the file

## [1.2.0] - 2026-12-31

### Added

- Linux file type (MIME) definitions for all supported extensions, so file managers recognize the files and offer CAD Viewer for them; 3DS models are told apart from Nintendo 3DS ROMs by their content
- 3DS, AMF, FBX, SAT, SAB, and USD/USDC types, and the FCStd type name used by FreeCAD, in the Linux desktop entry
- Linux installation instructions in the README, including how to make CAD Viewer the default application for a file type
- Tests that keep the file type definitions, the desktop entry, and the extensions accepted by the loader in sync
- STEP assembly and bushing sample models with tests

### Changed

- `make install` also installs the file type definitions and refreshes the MIME and desktop databases; `make uninstall` removes the definitions again

### Fixed

- Round holes covered by folded triangles when the hole had exactly half the diameter of the round face around it, in STEP and the other formats that share the triangulation

### Security

- Updated `zvariant` to 5.15.2 and `zbus` to 5.19.2 (used for accessibility on Linux), which fixes high memory use and a panic caused by untrusted data

## [1.1.0] - 2026-12-29

### Added

- OpenSCAD (`.scad`) loading with a built-in interpreter, so OpenSCAD does not have to be installed: modules, functions, list comprehensions, `include`/`use`, 2D and 3D primitives, transformations, Boolean operations, `hull()`, `minkowski()`, `offset()`, `projection()`, extrusions, `text()`, `surface()`, and `import()`, with SCAD support in format detection, the file dialog, and the About dialog
- Warning in the status bar when a part of an OpenSCAD model could not be shown

## [1.0.0] - 2026-12-27

### Added

- Cross-platform STL and 3MF CAD viewer written in Rust with `eframe/egui` and an OpenGL (`glow`) viewport
- Binary and ASCII STL loading with vertex welding and smooth per-vertex normals
- 3MF package loading with external model parts (`p:path`), component hierarchies, build transforms, and unit scaling to millimetres
- Wavefront OBJ loading with polygon triangulation, positive and negative vertex indices, vertex welding, and smooth normals
- OBJ support in format detection, file dialog filters, drag & drop, CLI loading, desktop MIME metadata, and documentation
- DXF loading with proper group-code parsing, `3DFACE` and `SOLID`/`TRACE` triangulation, polyface and 3D polygon mesh support, `$INSUNITS` unit scaling, and DXF support in format detection, the file dialog, and the About dialog
- FBX loading with binary FBX 7.x node/property parsing (including 64-bit nodes and compressed arrays), polygon triangulation, node hierarchy and geometric transforms, `UnitScaleFactor` conversion, and FBX support in format detection, the file dialog, and the About dialog
- FCStd loading with ZIP/document XML parsing, visible shape object selection, OpenCASCADE ASCII BREP curve/surface/topology parsing, placement handling, surface tessellation, case-insensitive extension matching, and FCStd support in format detection, the file dialog, and the About dialog
- GLB loading with GLB chunk and JSON parsing, scene node transforms, accessor and sparse accessor decoding, triangle/strip/fan primitives, case-insensitive extension matching, and GLB support in format detection, the file dialog, and the About dialog
- GLTF loading with JSON parsing, embedded data URIs and relative external `.bin` buffers, scene node transforms, accessor and sparse accessor decoding, triangle/strip/fan primitives, case-insensitive extension matching, and GLTF support in format detection, the file dialog, and the About dialog
- IGES loading with fixed-record S/G/D/P/T parsing, directory/parameter entity decoding, 124 transformation matrices, trimmed surface boundaries (142) with lines, circular arcs, and composite curves, tessellation of planes (108) and surfaces of revolution (120), case-insensitive `.igs`/`.iges` extension matching, and IGES support in format detection, the file dialog, and the About dialog
- IPT loading with OLE2 compound document parsing, Inventor segment decompression, and tessellation of the embedded ACIS/ShapeManager binary boundary representation (planes, cones, cylinders, spheres, tori, B-spline, and helical surfaces), case-insensitive `.ipt` extension matching, and IPT support in format detection, the file dialog, and the About dialog
- DWG loading for AutoCAD R13 to 2018+ drawings with 3D solids and regions (ACIS text and binary), 3D faces, meshes, filled solids, wireframe curves including helices, block references, and dimensions, case-insensitive `.dwg` extension matching, and DWG support in format detection, the file dialog, and the About dialog
- DXF lines, arcs, circles, ellipses, splines, helices, polylines, ACIS solids, block references, and dimensions, with hidden layers skipped
- OFF loading for ASCII and binary Geomview meshes with polygon triangulation and the `C`, `N`, `ST`, and `4` header variants, case-insensitive `.off` extension matching, and OFF support in format detection, the file dialog, and the About dialog
- PLY loading for ASCII and binary meshes of either byte order, including triangle strips and edges
- SAT and SAB loading for ACIS solid models
- SKP loading for SketchUp 7 to 2020 models with faces, loose edges, groups, and components
- SLDPRT loading for SOLIDWORKS parts through their embedded Parasolid bodies
- STEP loading for AP203, AP214, and AP242 files with analytic, B-spline, swept, and offset surfaces, tessellated shapes, assemblies, and unit conversion
- USDC and USDZ loading with meshes, basic shapes, transforms, references, and scene units
- X_T and X_B loading for Parasolid transmit files with and without an embedded schema
- PLY, SAT, SKP, SLDPRT, STEP, USDC, USDZ, and X_T support in format detection, the file dialog, the About dialog, and desktop metadata
- Rendering of wireframe geometry, with 2D drawings opening in a top view
- Interactive orbit / pan / zoom camera, perspective and orthographic projection, and frame-to-model fit
- Smooth-shaded solid rendering, optional triangle wireframe overlay, and a generated ground grid
- Open models via file dialog, command-line argument, drag & drop, or `Ctrl/Cmd+O`; reload with `Ctrl/Cmd+R`
- Recent files list with configurable limit and optional last-folder memory
- Settings and window state persisted between runs
- Built-in third-party license viewer generated at compile time from `Cargo.lock`
- Makefile with dependency setup, build, run, install/uninstall, clippy, fmt, and test targets
- Linux desktop entry
- GitHub Actions CI, release packaging, audit, and typos workflows, plus Dependabot
