#!/usr/bin/env python3
"""Generates the sample models that are part of this project.

Usage: pip install cadquery-ocp usd-core ezdxf && python3 tests/fixtures/generate.py

Every format has a different shape. All are simple solids defined below, so the files are original work under
the license of this project. See README.md for the files from other sources.
"""

import base64
import json
import math
import struct
import zipfile
from pathlib import Path

OUT = Path(__file__).resolve().parent


def checked(points, faces):
    """Returns the mesh if it is closed and its faces point outwards."""
    edges = set()
    volume = 0
    for face in faces:
        for edge in zip(face, face[1:] + face[:1]):
            assert edge not in edges, "inconsistent orientation"
            edges.add(edge)
        for a, b, c in fan(face):
            (ax, ay, az), (bx, by, bz), (cx, cy, cz) = points[a], points[b], points[c]
            volume += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx)
    assert all((b, a) in edges for a, b in edges), "open edges"
    assert volume > 0, "faces point inwards"
    return points, faces


def fan(face):
    return [(face[0], b, c) for b, c in zip(face[1:], face[2:])]


def triangulate(faces):
    return [triangle for face in faces for triangle in fan(face)]


def prism(outline, height):
    """Extrudes a convex counterclockwise outline; the caps are single polygons."""
    n = len(outline)
    points = [(x, y, z) for z in (0.0, height) for x, y in outline]
    faces = [tuple(reversed(range(n))), tuple(range(n, 2 * n))]
    faces += [(i, (i + 1) % n, (i + 1) % n + n, i + n) for i in range(n)]
    return checked(points, faces)


def star_prism(outline, height):
    """Extrudes an outline that is visible from the origin; the caps are triangles."""
    n = len(outline)
    points = [(x, y, z) for z in (0.0, height) for x, y in outline]
    points += [(0.0, 0.0, 0.0), (0.0, 0.0, height)]
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces += [(2 * n, j, i), (2 * n + 1, i + n, j + n), (i, j, j + n, i + n)]
    return checked(points, faces)


def revolve(profile, segments):
    """Turns a closed counterclockwise (radius, z) profile around the z axis."""
    points, rings = [], []
    for radius, z in profile:
        count = segments if radius else 1
        rings.append([len(points) + i % count for i in range(segments + 1)])
        for i in range(count):
            angle = math.tau * i / segments
            points.append((radius * math.cos(angle), radius * math.sin(angle), z))
    faces = []
    for low, high in zip(rings, rings[1:] + rings[:1]):
        for i in range(segments):
            face = tuple(dict.fromkeys((low[i], low[i + 1], high[i + 1], high[i])))
            if len(face) > 2:
                faces.append(face)
    return checked(points, faces)


def polar(count, radius):
    """Points around the origin; `radius` is a function of the index."""
    return [
        (radius(i) * math.cos(math.tau * i / count), radius(i) * math.sin(math.tau * i / count))
        for i in range(count)
    ]


def icosahedron():
    g = (1 + math.sqrt(5)) / 2
    points = [(-1, g, 0), (1, g, 0), (-1, -g, 0), (1, -g, 0), (0, -1, g), (0, 1, g),
              (0, -1, -g), (0, 1, -g), (g, 0, -1), (g, 0, 1), (-g, 0, -1), (-g, 0, 1)]
    faces = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4),
             (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8),
             (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    return checked(points, faces)


HEXAGON_PRISM = prism(polar(6, lambda i: 10.0), 5.0)
PYRAMID = checked([(-5, -5, 0), (5, -5, 0), (5, 5, 0), (-5, 5, 0), (0, 0, 8)],
                  [(3, 2, 1, 0), (0, 1, 4), (1, 2, 4), (2, 3, 4), (3, 0, 4)])
STAIRS = checked(
    [(x, y, z) for y in (0, 10) for x, z in
     [(0, 0), (4, 0), (8, 0), (12, 0), (12, 3), (8, 3), (8, 6), (4, 6), (4, 9), (0, 9),
      (4, 3), (0, 3), (0, 6)]],
    # Front, back, and the outside in steps of 4 x 3
    [f for a, b, c, d in [(0, 1, 10, 11), (1, 2, 5, 10), (2, 3, 4, 5), (11, 10, 7, 12),
                          (10, 5, 6, 7), (12, 7, 8, 9)]
     for f in ((a, b, c, d), (d + 13, c + 13, b + 13, a + 13))]
    + [(b, a, a + 13, b + 13) for a, b in
       [(0, 1), (1, 2), (2, 3), (3, 4), (4, 5), (5, 6), (6, 7), (7, 8), (8, 9), (9, 12),
        (12, 11), (11, 0)]],
)
STAR = star_prism(polar(10, lambda i: 4.0 if i % 2 else 10.0), 3.0)
HOUSE = prism([(-6.0, 0.0), (6.0, 0.0), (6.0, 8.0), (0.0, 13.0), (-6.0, 8.0)], 15.0)
GEM = revolve([(0, -8), (7, 0), (4, 3), (0, 3)], 8)
CUP = revolve([(0, 0), (6, 0), (8, 18), (7, 18), (5, 2), (0, 2)], 32)
TORUS = revolve([(20 + 5 * x, 5 * y) for x, y in polar(11, lambda i: 1.0)], 24)
CROSS = star_prism([(4, -4), (12, -4), (12, 4), (4, 4), (4, 12), (-4, 12), (-4, 4), (-12, 4),
                    (-12, -4), (-4, -4), (-4, -12), (4, -12)], 5.0)
PAWN = revolve([(0, 0), (8, 0), (8, 3), (4, 6), (3, 14), (5, 15), (3, 16), (5, 19), (5, 22),
                (3, 25), (0, 26)], 24)
RING = revolve([(6, 0), (10, 0), (10, 6), (6, 6)], 6)
GEAR = star_prism(polar(48, lambda i: 12.0 if i % 4 < 2 else 9.5), 4.0)


def text_meshes():
    def lines(points, faces):
        return ["%.6g %.6g %.6g" % p for p in points] + [
            " ".join(map(str, (len(face), *face))) for face in faces
        ]

    points, faces = HEXAGON_PRISM
    off = ["OFF", f"{len(points)} {len(faces)} 0"] + lines(points, faces)
    (OUT / "example.off").write_text("\n".join(off) + "\n")

    points, faces = PYRAMID
    ply = ["ply", "format ascii 1.0", "comment cad-viewer sample", f"element vertex {len(points)}"]
    ply += ["property float " + axis for axis in "xyz"]
    ply += [f"element face {len(faces)}", "property list uchar int vertex_indices", "end_header"]
    ply += lines(points, faces)
    (OUT / "example.ply").write_text("\n".join(ply) + "\n")

    points, faces = STAIRS
    vertices = "".join(
        "<vertex><coordinates><x>%.6g</x><y>%.6g</y><z>%.6g</z></coordinates></vertex>\n" % c
        for c in points
    )
    triangles = "".join(
        "<triangle><v1>%d</v1><v2>%d</v2><v3>%d</v3></triangle>\n" % t for t in triangulate(faces)
    )
    (OUT / "example.amf").write_text(
        '<?xml version="1.0" encoding="UTF-8"?>\n<amf unit="millimeter">\n<object id="0">\n'
        f"<mesh>\n<vertices>\n{vertices}</vertices>\n<volume>\n{triangles}</volume>\n</mesh>\n"
        "</object>\n</amf>\n"
    )

    points, faces = STAR
    triangles = triangulate(faces)
    positions = " ".join("%.6g %.6g %.6g" % p for p in points)
    indices = " ".join("%d %d %d" % t for t in triangles)
    (OUT / "example.dae").write_text(f"""<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="millimeter" meter="0.001"/><up_axis>Z_UP</up_axis></asset>
  <library_geometries>
    <geometry id="star" name="star">
      <mesh>
        <source id="star-positions">
          <float_array id="star-positions-array" count="{3 * len(points)}">{positions}</float_array>
          <technique_common>
            <accessor source="#star-positions-array" count="{len(points)}" stride="3">
              <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <vertices id="star-vertices"><input semantic="POSITION" source="#star-positions"/></vertices>
        <triangles count="{len(triangles)}">
          <input semantic="VERTEX" source="#star-vertices" offset="0"/>
          <p>{indices}</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="scene"><node id="node"><instance_geometry url="#star"/></node></visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
""")


def stl():
    points, faces = CROSS
    triangles = triangulate(faces)
    data = b"cad-viewer sample".ljust(80, b" ") + struct.pack("<I", len(triangles))
    for triangle in triangles:
        # Without a normal, programs use the order of the corners.
        corners = [value for index in triangle for value in points[index]]
        data += struct.pack("<12fH", 0, 0, 0, *corners, 0)
    (OUT / "example.stl").write_bytes(data)


def obj():
    points, faces = PAWN
    lines = ["# cad-viewer sample", "o pawn"]
    lines += ["v %.6g %.6g %.6g" % p for p in points]
    lines += ["f " + " ".join(str(index + 1) for index in face) for face in faces]
    (OUT / "example.obj").write_text("\n".join(lines) + "\n")


def threemf():
    """Two copies of one object in a separate part, as slicers like Bambu Studio write it."""
    points, faces = RING
    header = '<?xml version="1.0" encoding="UTF-8"?>\n'
    model = header + (
        '<model unit="millimeter" requiredextensions="p"'
        ' xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"'
        ' xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">\n'
        "%s</model>\n"
    )
    vertices = "".join('<vertex x="%.6g" y="%.6g" z="%.6g"/>\n' % p for p in points)
    triangles = "".join('<triangle v1="%d" v2="%d" v3="%d"/>\n' % t for t in triangulate(faces))
    part = (
        '<resources>\n<object id="1" type="model">\n<mesh>\n'
        f"<vertices>\n{vertices}</vertices>\n<triangles>\n{triangles}</triangles>\n"
        "</mesh>\n</object>\n</resources>\n<build/>\n"
    )
    c, s = math.cos(math.pi / 6), math.sin(math.pi / 6)
    root = (
        '<resources>\n<object id="2" type="model">\n<components>\n'
        '<component p:path="/3D/Objects/object_1.model" objectid="1"/>\n'
        "</components>\n</object>\n</resources>\n<build>\n"
        '<item objectid="2" transform="1 0 0 0 1 0 0 0 1 100 100 0"/>\n'
        f'<item objectid="2" transform="{c:.6f} {s:.6f} 0 {-s:.6f} {c:.6f} 0 0 0 1 100 100 6"/>\n'
        "</build>\n"
    )

    def relationships(target):
        return header + (
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
            f'<Relationship Target="{target}" Id="rel-1"'
            ' Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n'
            "</Relationships>\n"
        )

    types = header + (
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
        '<Default Extension="rels"'
        ' ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
        '<Default Extension="model"'
        ' ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n'
        "</Types>\n"
    )
    with zipfile.ZipFile(OUT / "example.3mf", "w") as archive:
        for name, text in [
            ("[Content_Types].xml", types),
            ("_rels/.rels", relationships("/3D/3dmodel.model")),
            ("3D/3dmodel.model", model % root),
            ("3D/_rels/3dmodel.model.rels", relationships("/3D/Objects/object_1.model")),
            ("3D/Objects/object_1.model", model % part),
        ]:
            # A fixed date keeps the file the same every time.
            archive.writestr(zipfile.ZipInfo(name), text, zipfile.ZIP_DEFLATED)


def gltf_document(points, faces):
    triangles = triangulate(faces)
    indices = b"".join(struct.pack("<3H", *t) for t in triangles)
    indices += bytes(-len(indices) % 4)
    binary = indices + b"".join(struct.pack("<3f", *p) for p in points)
    document = {
        "asset": {"version": "2.0", "generator": "cad-viewer generate.py"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 1}, "indices": 0}]}],
        "accessors": [
            {"bufferView": 0, "componentType": 5123, "count": 3 * len(triangles),
             "type": "SCALAR"},
            {"bufferView": 1, "componentType": 5126, "count": len(points), "type": "VEC3",
             "min": [min(axis) for axis in zip(*points)],
             "max": [max(axis) for axis in zip(*points)]},
        ],
        "bufferViews": [
            {"buffer": 0, "byteOffset": 0, "byteLength": 6 * len(triangles), "target": 34963},
            {"buffer": 0, "byteOffset": len(indices), "byteLength": 12 * len(points),
             "target": 34962},
        ],
        "buffers": [{"byteLength": len(binary)}],
    }
    return document, binary


def gltf():
    document, binary = gltf_document(*CUP)
    text = json.dumps(document).encode()
    text += b" " * (-len(text) % 4)
    (OUT / "example.glb").write_bytes(
        struct.pack("<4sII", b"glTF", 2, 28 + len(text) + len(binary))
        + struct.pack("<I4s", len(text), b"JSON") + text
        + struct.pack("<I4s", len(binary), b"BIN\0") + binary
    )
    document, binary = gltf_document(*GEM)
    uri = "data:application/octet-stream;base64," + base64.b64encode(binary).decode()
    document["buffers"][0]["uri"] = uri
    (OUT / "example.gltf").write_text(json.dumps(document, indent=2) + "\n")


def studio_3ds():
    def chunk(identifier, payload):
        return struct.pack("<HI", identifier, len(payload) + 6) + payload

    points, triangles = icosahedron()
    vertices = struct.pack("<H", len(points)) + b"".join(struct.pack("<3f", *p) for p in points)
    faces = struct.pack("<H", len(triangles))
    faces += b"".join(struct.pack("<4H", *t, 7) for t in triangles)
    mesh = chunk(0x4100, chunk(0x4110, vertices) + chunk(0x4120, faces))
    editor = chunk(0x3D3D, chunk(0x3D3E, struct.pack("<I", 3)) + chunk(0x4000, b"ball\0" + mesh))
    (OUT / "example.3ds").write_bytes(chunk(0x4D4D, chunk(2, struct.pack("<I", 3)) + editor))


def fbx():
    def prop(value):
        if isinstance(value, bytes):
            return b"S" + struct.pack("<I", len(value)) + value
        if isinstance(value, float):
            return b"D" + struct.pack("<d", value)
        if isinstance(value, list):
            kind, code = (b"d", "d") if isinstance(value[0], float) else (b"i", "i")
            data = struct.pack(f"<{len(value)}{code}", *value)
            return kind + struct.pack("<III", len(value), 0, len(data)) + data
        if value > 9999:
            return b"L" + struct.pack("<q", value)
        return b"I" + struct.pack("<i", value)

    def node(start, name, props=(), children=()):
        data = b"".join(map(prop, props))
        cursor = start + 13 + len(name) + len(data)
        body = b""
        for child in children:
            body += node(cursor + len(body), *child)
        if children:
            body += b"\0" * 13
        end = cursor + len(body)
        return struct.pack("<IIIB", end, len(props), len(data), len(name)) + name + data + body

    def p70(name, kind, label, *values):
        return (b"P", (name, kind, label, b"", *values))

    points, faces = HOUSE
    points = [value for point in points for value in point]
    # The last index of a polygon is inverted
    polygons = [i for face in faces for i in (*face[:-1], ~face[-1])]
    nodes = [
        (b"FBXHeaderExtension", (), [(b"FBXHeaderVersion", (1003,)), (b"FBXVersion", (7400,))]),
        (b"GlobalSettings", (), [(b"Version", (1000,)), (b"Properties70", (), [
            p70(b"UpAxis", b"int", b"Integer", 2),
            p70(b"UnitScaleFactor", b"double", b"Number", 0.1),
        ])]),
        (b"Objects", (), [
            (b"Geometry", (100001, b"house\0\x01Geometry", b"Mesh"), [
                (b"Vertices", (points,)),
                (b"PolygonVertexIndex", (polygons,)),
                (b"GeometryVersion", (124,)),
            ]),
            (b"Model", (100002, b"house\0\x01Model", b"Mesh"), [(b"Version", (232,))]),
        ]),
        (b"Connections", (), [(b"C", (b"OO", 100001, 100002)), (b"C", (b"OO", 100002, 0))]),
    ]
    data = b"Kaydara FBX Binary  \0\x1a\0" + struct.pack("<I", 7400)
    for item in nodes:
        data += node(len(data), *item)
    (OUT / "example.fbx").write_bytes(data + b"\0" * 13)


def vrml():
    """An electronic component with eight pins: a body with a notch, and one pin that is used for all."""

    def text(rows):
        return ", ".join(" ".join(f"{value:g}" for value in row) for row in rows)

    # The outline is concave at the notch. Its second axis points down in the model.
    notch = [(-4.6 + 0.8 * math.sin(a), -0.8 * math.cos(a)) for a in (math.pi * i / 12 for i in range(13))]
    outline = [(-4.6, 3.2), (4.6, 3.2), (4.6, -3.2), (-4.6, -3.2)] + notch
    outline.append(outline[0])
    points, faces = prism([(3, 1.8), (3.7, 1.8), (3.7, -3), (4, -3), (4, 2.1), (3, 2.1)], 0.5)
    points = [(x - 0.25, y, z) for y, z, x in points]
    pins = "".join(
        f"""    Transform {{
      translation {x:g} 0 0
      children {"DEF Pin " + PIN if i == 0 else "USE Pin"}
    }}
"""
        for i, x in enumerate((-3.81, -1.27, 1.27, 3.81))
    ).replace("POINTS", text(points)).replace("FACES", text([(*face, -1) for face in faces]))
    (OUT / "example.wrl").write_text(f"""#VRML V2.0 utf8
# Integrated circuit in millimetres, for tests of CAD Viewer

Shape {{
  appearance Appearance {{ material Material {{ diffuseColor 0.15 0.15 0.15 }} }}
  geometry Extrusion {{
    crossSection [ {text(outline)} ]
    spine [ 0 0 0.5, 0 0 3.8 ]
    convex FALSE
  }}
}}
DEF Row Group {{
  children [
{pins}  ]
}}
Transform {{
  rotation 0 0 1 {math.pi:.12g}
  children USE Row
}}
""")


def x3d():
    """A table in centimetres, as an assembly of parts with legs from a prototype."""
    legs = "\n".join(
        f"""      <CADPart name="Leg" translation="{x} {y} 35.5" rotation="1 0 0 {math.pi / 2:.12g}">
        <CADFace><ProtoInstance name="Leg" containerField="shape"/></CADFace>
      </CADPart>"""
        for x in (-50, 50)
        for y in (-25, 25)
    )
    points, faces = prism([(-60, -30), (-55, -35), (55, -35), (60, -30), (60, 30), (55, 35), (-55, 35), (-60, 30)], 4)
    points = ", ".join(f"{x} {y} {z + 71:g}" for x, y, z in points)
    index = ", ".join(f"{a} {b} {c}" for a, b, c in triangulate(faces))
    (OUT / "example.x3d").write_text(f"""<?xml version="1.0" encoding="UTF-8"?>
<!-- Table in centimetres, for tests of CAD Viewer -->
<X3D profile="Interchange" version="3.3">
  <head>
    <component name="CADGeometry" level="2"/>
    <unit category="length" name="centimetre" conversionFactor="0.01"/>
  </head>
  <Scene>
    <ProtoDeclare name="Leg">
      <ProtoInterface>
        <field name="height" type="SFFloat" accessType="initializeOnly" value="71"/>
      </ProtoInterface>
      <ProtoBody>
        <Shape>
          <Cylinder radius="3">
            <IS><connect nodeField="height" protoField="height"/></IS>
          </Cylinder>
        </Shape>
      </ProtoBody>
    </ProtoDeclare>
    <!-- The y axis points up in X3D -->
    <Transform rotation="1 0 0 {-math.pi / 2:.12g}">
    <CADAssembly name="Table">
      <CADPart name="Top">
        <CADFace>
          <Shape containerField="shape">
            <IndexedTriangleSet index="{index}">
              <Coordinate point="{points}"/>
            </IndexedTriangleSet>
          </Shape>
        </CADFace>
      </CADPart>
{legs}
    </CADAssembly>
    </Transform>
  </Scene>
</X3D>
""")


PIN = """Shape {
        appearance Appearance { material Material { diffuseColor 0.8 0.8 0.8 } }
        geometry IndexedFaceSet {
          convex FALSE
          coord Coordinate { point [ POINTS ] }
          coordIndex [ FACES ]
        }
      }"""


def solids():
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
    from OCP.BRepPrimAPI import (
        BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakePrism,
    )
    from OCP.BRepTools import BRepTools
    from OCP.TopTools import TopTools_FormatVersion
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Vec
    from OCP.IGESControl import IGESControl_Writer
    from OCP.TCollection import TCollection_HAsciiString
    from OCP.STEPControl import STEPControl_StepModelType, STEPControl_Writer

    def cylinder(x, y, z, radius, height):
        axis = gp_Ax2(gp_Pnt(x, y, z), gp_Dir(0, 0, 1))
        return BRepPrimAPI_MakeCylinder(axis, radius, height).Shape()

    # Mounting plate with four holes and a round boss
    plate = BRepPrimAPI_MakeBox(120.0, 80.0, 10.0).Shape()
    plate = BRepAlgoAPI_Fuse(plate, cylinder(60, 40, 0, 20, 25)).Shape()
    plate = BRepAlgoAPI_Cut(plate, cylinder(60, 40, -1, 10, 27)).Shape()
    for x in (12, 108):
        for y in (12, 68):
            plate = BRepAlgoAPI_Cut(plate, cylinder(x, y, -1, 4, 12)).Shape()

    step = STEPControl_Writer()
    step.Transfer(plate, STEPControl_StepModelType.STEPControl_AsIs)
    step.Write(str(OUT / "example.step"))

    # Pipe flange with six holes
    flange = BRepAlgoAPI_Fuse(cylinder(0, 0, 0, 50, 10), cylinder(0, 0, 0, 25, 40)).Shape()
    flange = BRepAlgoAPI_Cut(flange, cylinder(0, 0, -1, 18, 42)).Shape()
    for x, y in polar(6, lambda i: 38.0):
        flange = BRepAlgoAPI_Cut(flange, cylinder(x, y, -1, 4, 12)).Shape()
    iges = IGESControl_Writer("MM", 0)
    iges.AddShape(flange)
    iges.ComputeModel()
    # The default author is the login name of the current user
    header = iges.Model().GlobalSection()
    header.SetAuthorName(TCollection_HAsciiString("cad-viewer"))
    iges.Model().SetGlobalSection(header)
    iges.Write(str(OUT / "example.igs"))

    # Hexagon bolt without a thread
    polygon = BRepBuilderAPI_MakePolygon()
    for corner in range(6):
        angle = math.radians(60 * corner + 90)
        radius = 6 / math.sqrt(3)
        polygon.Add(gp_Pnt(radius * math.cos(angle), radius * math.sin(angle), -7))
    polygon.Close()
    face = BRepBuilderAPI_MakeFace(polygon.Wire()).Face()
    head = BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, 4)).Shape()
    bolt = BRepAlgoAPI_Fuse(head, cylinder(0, 0, -5, 1.5, 21.5)).Shape()
    brep = OUT / "bolt.brp"
    # FreeCAD stores version 1 of the format
    BRepTools.Write_s(
        bolt, str(brep), False, False, TopTools_FormatVersion.TopTools_FormatVersion_VERSION_1
    )
    document = """<?xml version='1.0' encoding='utf-8'?>
<Document SchemaVersion="4" ProgramVersion="1.0" FileVersion="1">
    <Objects Count="1"><Object type="Part::Feature" name="Bolt" id="1"/></Objects>
    <ObjectData Count="1">
        <Object name="Bolt">
            <Properties Count="3">
                <Property name="Placement" type="App::PropertyPlacement">
                    <PropertyPlacement Px="0" Py="0" Pz="0" Q0="0" Q1="0" Q2="0" Q3="1"/>
                </Property>
                <Property name="Shape" type="Part::PropertyPartShape">
                    <Part file="PartShape.brp"/>
                </Property>
                <Property name="Visibility" type="App::PropertyBool"><Bool value="true"/></Property>
            </Properties>
        </Object>
    </ObjectData>
</Document>
"""
    with zipfile.ZipFile(OUT / "example.FCStd", "w", zipfile.ZIP_DEFLATED) as archive:
        archive.writestr("Document.xml", document)
        archive.write(brep, "PartShape.brp")
    brep.unlink()


def dxf():
    import ezdxf

    points, faces = TORUS
    drawing = ezdxf.new("R2010", units=ezdxf.units.MM)
    for face in faces:
        drawing.modelspace().add_3dface([points[i] for i in face])
    drawing.saveas(OUT / "example.dxf")


def cgm():
    """A technical drawing of a bracket in two views, in hundredths of a millimetre."""
    data = b""

    def command(group, number, kinds="", *values):
        nonlocal data
        content = struct.pack(">" + kinds, *values)
        short = min(len(content), 31)
        data += struct.pack(">H", group << 12 | number << 5 | short)
        if short == 31:
            data += struct.pack(">H", len(content))
        data += content + b"\0" * (len(content) % 2)

    def name(group, number, text):
        command(group, number, f"B{len(text)}s", len(text), text)

    def draw(number, *values):
        values = [round(100 * value) for value in values]
        command(4, number, f"{len(values)}h", *values)

    name(0, 1, b"Bracket")
    command(1, 1, "h", 3)  # Version
    command(1, 11, "hhh", 1, -1, 1)  # Uses the elements of the drawing set
    name(0, 3, b"Two views")
    command(2, 1, "hf", 1, 0.01)  # Metric
    command(2, 6, "4h", 0, 0, 9000, 4000)
    command(2, 5, "h", 0)  # Absolute width of edges
    command(0, 4)
    colors = (0, 0, 0), (150, 180, 210), (255, 255, 255), (200, 30, 30), (90, 90, 90)
    command(5, 34, "B15B", 1, *(part for color in colors for part in color))
    command(5, 22, "h", 1)  # Solid
    command(5, 23, "B", 2)
    command(5, 28, "h", 40)
    command(5, 30, "h", 1)  # Visible edges
    # From above: a plate with round ends, two holes, and a slot.
    command(0, 8)
    draw(1, 20, 0, 40, 0)
    draw(15, 40, 20, 0, -1, 0, 1, 20)
    draw(1, 40, 40, 20, 40)
    draw(15, 20, 20, 0, 1, 0, -1, 20)
    command(0, 9)
    command(5, 23, "B", 3)
    draw(12, 12, 20, 5)
    draw(12, 48, 20, 5)
    draw(11, 25, 16, 35, 24)
    # From the side, with a rib that has a curved edge.
    command(5, 23, "B", 2)
    draw(7, 70, 0, 76, 0, 76, 40, 70, 40)
    command(4, 26, "9h", 1, *(100 * v for v in (76, 10, 78, 18, 82, 20, 90, 20)))
    draw(1, 90, 20, 90, 26, 76, 26)
    # Hidden edges of the holes, and centre lines.
    command(5, 2, "h", 2)
    command(5, 4, "B", 5)
    draw(2, 70, 15, 76, 15, 70, 25, 76, 25)
    command(5, 2, "h", 4)
    command(5, 4, "B", 4)
    draw(2, 5, 20, 19, 20, 41, 20, 55, 20, 12, 13, 12, 27, 48, 13, 48, 27)
    command(0, 5)
    command(0, 2)
    (OUT / "example.cgm").write_bytes(data)


def svg():
    """A bearing with dimensions, on a page of 90 x 60 mm."""
    balls = "\n".join(
        f'    <use href="#ball" x="{30 + 15 * math.cos(a):.3f}" y="{30 + 15 * math.sin(a):.3f}"/>'
        for a in (math.tau * i / 9 for i in range(9))
    )
    (OUT / "example.svg").write_text(f"""<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="90mm" height="60mm" viewBox="0 0 90 60">
  <style>
    .ring {{ fill: url(#steel); fill-rule: evenodd; stroke: #223; stroke-width: 0.4 }}
    .center {{ stroke: #c22; stroke-width: 0.2; stroke-dasharray: 4 1 1 1 }}
    .size {{ stroke: #06c; stroke-width: 0.25 }}
  </style>
  <defs>
    <linearGradient id="steel" x2="1" y2="1">
      <stop offset="0" stop-color="#e8edf2"/>
      <stop offset="0.5" stop-color="#8b98a8"/>
      <stop offset="1" stop-color="#d5dce4"/>
    </linearGradient>
    <radialGradient id="shine" cx="0.35" cy="0.35" r="0.7">
      <stop offset="0" stop-color="#fff"/>
      <stop offset="1" stop-color="#56606c"/>
    </radialGradient>
    <circle id="ball" r="3.5" fill="url(#shine)"/>
    <pattern id="hatch" width="2" height="2" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
      <rect width="0.4" height="2" fill="#223"/>
    </pattern>
    <clipPath id="half"><rect x="60" y="8" width="16" height="22"/></clipPath>
  </defs>
  <rect x="1.25" y="1.25" width="87.5" height="57.5" fill="none" stroke="#223" stroke-width="0.5"/>
  <path class="ring" d="M8 30a22 22 0 1 1 44 0a22 22 0 1 1-44 0zM13 30a17 17 0 1 0 34 0a17 17 0 1 0-34 0z"/>
  <path class="ring" d="M17 30a13 13 0 1 1 26 0a13 13 0 1 1-26 0zM22 30a8 8 0 1 0 16 0a8 8 0 1 0-16 0z"/>
  <g>
{balls}
  </g>
  <rect x="62" y="8" width="12" height="44" fill="#ffd34d" fill-opacity="0.5" stroke="#223" stroke-width="0.4"/>
  <rect x="62" y="8" width="12" height="44" fill="url(#hatch)" clip-path="url(#half)"/>
  <path class="center" d="M4 30H56M30 4V56M58 30H78"/>
  <path class="size" d="M76 8H84M76 52H84M82 8V52" fill="none"/>
  <path d="M82 8l-1 4h2zM82 52l-1-4h2z" fill="#06c"/>
  <text x="81" y="30" transform="rotate(-90 81 30)" font-family="sans-serif" font-size="3.5" text-anchor="middle" fill="#06c">44</text>
</svg>
""")


def usd():
    from pxr import Usd, UsdGeom, UsdUtils

    def new_stage(path):
        path.unlink(missing_ok=True)
        stage = Usd.Stage.CreateNew(str(path))
        UsdGeom.SetStageMetersPerUnit(stage, 0.001)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/Root").GetPrim())
        return stage

    stage = new_stage(OUT / "example.usdc")
    points, faces = GEAR
    gear = UsdGeom.Mesh.Define(stage, "/Root/Gear")
    gear.CreatePointsAttr(points)
    gear.CreateFaceVertexCountsAttr([len(face) for face in faces])
    gear.CreateFaceVertexIndicesAttr([i for face in faces for i in face])
    gear.CreateSubdivisionSchemeAttr("none")
    stage.GetRootLayer().Save()

    # Snowman made of basic shapes
    layer = OUT / "snowman.usdc"
    stage = new_stage(layer)
    for name, radius, z in (("Bottom", 6, 6), ("Middle", 4, 14), ("Head", 3, 20)):
        ball = UsdGeom.Sphere.Define(stage, f"/Root/{name}")
        ball.CreateRadiusAttr(radius)
        ball.AddTranslateOp().Set((0, 0, z))
    hat = UsdGeom.Cylinder.Define(stage, "/Root/Hat")
    hat.CreateRadiusAttr(2)
    hat.CreateHeightAttr(4)
    hat.AddTranslateOp().Set((0, 0, 24))
    stage.GetRootLayer().Save()
    package = OUT / "example.usdz"
    package.unlink(missing_ok=True)
    UsdUtils.CreateNewUsdzPackage(str(layer), str(package))
    layer.unlink()


if __name__ == "__main__":
    text_meshes()
    stl()
    obj()
    threemf()
    gltf()
    studio_3ds()
    fbx()
    vrml()
    x3d()
    solids()
    dxf()
    cgm()
    svg()
    usd()
