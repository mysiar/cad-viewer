# Test fixtures

Sample models for the loader tests. Only add files whose source and license are known.

## Generated for this project

Written by `generate.py`, and covered by the license of this project (MIT). Every format has a
different shape:

| File | Shape |
| --- | --- |
| `example.3ds` | Icosahedron |
| `example.3mf` | Two hexagonal rings on top of each other |
| `example.amf` | Stairs |
| `example.cgm` | Coloured drawing of a bracket |
| `example.dae` | Five-pointed star |
| `example.dxf` | Torus |
| `example.fbx` | House |
| `example.FCStd` | Hexagon bolt |
| `example.glb` | Cup |
| `example.gltf` | Gem |
| `example.igs` | Pipe flange |
| `example.obj` | Pawn (chess piece) |
| `example.off` | Hexagonal prism |
| `example.ply` | Pyramid |
| `example.step` | Mounting plate |
| `example.svg` | Drawing of a ball bearing |
| `example.stl` | Cross |
| `example.usdc` | Gear |
| `example.usdz` | Snowman |
| `example.wrl` | Integrated circuit |
| `example.x3d` | Table |

`example.scad` is written by hand, also for this project: a rook (chess piece).

`example_bushing.stp` is not written by `generate.py` either, but is original work for this project
too: a hexagonal bushing with a hole of exactly half the diameter of the face around it.
The same applies to `example_faces.brep`, made with FreeCAD: a sphere, a prism with a curved
outline, and a flat slot with a hole that touches its round end.

The `.3dm` files are also original work for this project, made with the
[rhino3dm](https://github.com/mcneel/rhino3dm) library: `example.3dm` is a goblet, `example_v3.3dm` is
the same in the format of Rhino 3, and `example_blocks.3dm` has nested and mirrored blocks, an
extrusion, and hidden objects and layers.

## From other projects

These files are unchanged apart from their names, except for `example.stp`, which was exported from
the original FreeCAD document, `example.brep`, which was turned upside down and converted from STEP,
`example.f3d`, whose material library was removed, and `example.f3z` and `example.jt`, which only have the
data that the viewer uses. They are not covered by the license of this
project. Each `LICENSE.<extension>.txt` has the license text, original name, and commit.

| File | Source | License |
| --- | --- | --- |
| `example.brep` | Volume knob of [MaxMix](https://github.com/t3knomanzer/maxmix-hardware) | Apache-2.0 |
| `example.dwg` | [Macroboard](https://github.com/KopyTKG/Macroboard) | CC0-1.0 |
| `example_r2000.dwg`, `example_r2004.dwg`, `example_r2007.dwg`, `example_r2018.dwg` | [BMAS Gauge Blocks](https://github.com/Breen-Machine-Automation-Services-LLC/gauge-blocks-cad) | MIT |
| `example.f3d`, `example_hidden_body.f3d` | [Rocketry files](https://github.com/rlhatcher/rocketry-files) | MIT |
| `example.f3z` | [Bio-inspired ornithopter](https://github.com/Degas01/bio-inspired_ornithopter) | MIT |
| `example.iam` and the parts in `example_iam` | [opcua_fusion_test_servers_and_hardware](https://github.com/roshbeng/opcua_fusion_test_servers_and_hardware) | MIT |
| `example.ipt` | [NIST PMI test models](https://pages.nist.gov/CAD-PMI-Testing/models.html) | Public domain (US) |
| `example.jt` | [NIST box assembly](https://www.nist.gov/document/nist-cad-models-mtc-assembly) | Public domain (US) |
| `example.par` | [HeliostatV2](https://github.com/JustMakeAnything/HeliostatV2) | MIT |
| `example.sat` | [Ansys example data](https://github.com/ansys/example-data) | MIT |
| `example.skp` | [dutchman-cad/skp](https://github.com/dutchman-cad/skp) | CC0-1.0 |
| `example.sldasm` and the parts in `example_sldasm` | [solidworks_urdf_exporter2](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2) | Apache-2.0 |
| `example.sldprt` | [solidworks-converters](https://github.com/blussyya/solidworks-converters) | Apache-2.0 |
| `example.stp` | [FreeCAD](https://github.com/FreeCAD/FreeCAD) assembly example | CC-BY-4.0 |
| `example.x_t` | [SimScale Python SDK](https://github.com/SimScaleGmbH/simscale-python-sdk) | MIT |
