mod acis;
mod amf;
mod brep;
mod cgm;
mod dae;
mod drawing;
mod dwg;
mod dxf;
mod f3d;
mod fbx;
mod fcstd;
mod files;
mod gltf;
mod iam;
mod igs;
mod ipt;
mod json;
mod jt;
mod obj;
mod off;
mod ole;
mod painter;
mod parasolid;
mod patch;
mod ply;
mod rhino;
mod rse;
mod sat;
mod scad;
mod skp;
mod sldasm;
mod sldprt;
mod solidedge;
mod step;
mod stl;
mod svg;
mod threeds;
mod threemf;
mod trim;
mod usd;
mod vrml;

use crate::mesh::{RawMesh, RenderMesh};
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

static NEXT_MESH_ID: AtomicU64 = AtomicU64::new(1);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModelFormat {
    StlBinary,
    StlAscii,
    ThreeMf,
    Obj,
    Off,
    Parasolid,
    Ply,
    Rhino,
    Sat,
    Scad,
    Skp,
    SldAsm,
    Iam,
    SldPrt,
    SolidEdge,
    Step,
    Svg,
    Usd,
    Usdz,
    Vrml,
    X3d,
    ThreeDs,
    Amf,
    Brep,
    Cgm,
    Dae,
    Dwg,
    Dxf,
    F3d,
    F3z,
    Fbx,
    FcStd,
    Glb,
    Gltf,
    Igs,
    Ipt,
    Jt,
}

impl ModelFormat {
    pub fn label(self) -> &'static str {
        match self {
            Self::StlBinary => "STL binary",
            Self::StlAscii => "STL ASCII",
            Self::ThreeMf => "3MF",
            Self::Obj => "OBJ",
            Self::Off => "OFF",
            Self::Parasolid => "Parasolid",
            Self::Ply => "PLY",
            Self::Rhino => "Rhino 3DM",
            Self::Sat => "SAT",
            Self::Scad => "OpenSCAD",
            Self::Skp => "SKP",
            Self::SldAsm => "SLDASM",
            Self::Iam => "IAM",
            Self::SldPrt => "SLDPRT",
            Self::SolidEdge => "Solid Edge",
            Self::Step => "STEP",
            Self::Svg => "SVG",
            Self::Usd => "USD",
            Self::Usdz => "USDZ",
            Self::Vrml => "VRML",
            Self::X3d => "X3D",
            Self::ThreeDs => "3DS",
            Self::Amf => "AMF",
            Self::Brep => "BREP",
            Self::Cgm => "CGM",
            Self::Dae => "DAE",
            Self::Dwg => "DWG",
            Self::Dxf => "DXF",
            Self::F3d => "Fusion 360",
            Self::F3z => "Fusion 360 archive",
            Self::Fbx => "FBX",
            Self::FcStd => "FCStd",
            Self::Glb => "GLB",
            Self::Gltf => "GLTF",
            Self::Igs => "IGES",
            Self::Ipt => "IPT",
            Self::Jt => "JT",
        }
    }

    /// Whether this is a format for pictures instead of CAD and 3D models.
    pub fn is_graphics(self) -> bool {
        matches!(self, Self::Cgm | Self::Svg)
    }
}

pub struct LoadedModel {
    pub mesh: Arc<RenderMesh>,
    pub format: ModelFormat,
    pub object_count: usize,
    /// Why a part of the model may be missing.
    pub warning: Option<String>,
}

pub fn load_file(path: &Path) -> Result<LoadedModel, String> {
    let bytes = std::fs::read(path).map_err(|error| error.to_string())?;
    let name = path
        .file_name()
        .map(|value| value.to_string_lossy().into_owned())
        .unwrap_or_default();
    load_bytes_with_base(&name, &bytes, path.parent())
}

#[cfg(test)]
pub fn load_bytes(name: &str, bytes: &[u8]) -> Result<LoadedModel, String> {
    load_bytes_with_base(name, bytes, None)
}

fn load_bytes_with_base(
    name: &str,
    bytes: &[u8],
    base_dir: Option<&Path>,
) -> Result<LoadedModel, String> {
    let lower = name.to_ascii_lowercase();
    let (raw, format, object_count, warning) = if lower.ends_with(".scad") {
        let (raw, warning) = scad::parse(bytes, base_dir)?;
        (raw, ModelFormat::Scad, 1, warning)
    } else if lower.ends_with(".f3d") {
        let (raw, warning) = f3d::parse(bytes)?;
        (raw, ModelFormat::F3d, 1, warning)
    } else if lower.ends_with(".f3z") {
        let (raw, warning) = f3d::parse(bytes)?;
        (raw, ModelFormat::F3z, 1, warning)
    } else if lower.ends_with(".3dm") {
        let (raw, objects, warning) = rhino::parse(bytes)?;
        (raw, ModelFormat::Rhino, objects, warning)
    } else if lower.ends_with(".sldasm") {
        let (raw, objects, warning) = sldasm::parse(bytes, base_dir)?;
        (raw, ModelFormat::SldAsm, objects, warning)
    } else if lower.ends_with(".jt") {
        let (raw, objects, warning) = jt::parse(bytes, base_dir)?;
        (raw, ModelFormat::Jt, objects, warning)
    } else if lower.ends_with(".iam") {
        let (raw, objects, warning) = iam::parse(bytes, base_dir)?;
        (raw, ModelFormat::Iam, objects, warning)
    } else if lower.ends_with(".svg") || lower.ends_with(".svgz") {
        let (raw, warning) = svg::parse(bytes)?;
        (raw, ModelFormat::Svg, 1, warning)
    } else if lower.ends_with(".wrl") || lower.ends_with(".wrz") {
        let (raw, warning) = vrml::parse(bytes, base_dir)?;
        (raw, ModelFormat::Vrml, 1, warning)
    } else if lower.ends_with(".x3d") || lower.ends_with(".x3dv") || lower.ends_with(".x3dz") {
        let (raw, warning) = vrml::parse(bytes, base_dir)?;
        (raw, ModelFormat::X3d, 1, warning)
    } else {
        let (raw, format, object_count) = parse_model(&lower, bytes, base_dir)?;
        (raw, format, object_count, None)
    };
    let mesh = RenderMesh::from_raw(NEXT_MESH_ID.fetch_add(1, Ordering::Relaxed), raw)?;
    Ok(LoadedModel {
        mesh: Arc::new(mesh),
        format,
        object_count,
        warning,
    })
}

/// Parses a file by its name in lower case.
fn parse_model(
    lower: &str,
    bytes: &[u8],
    base_dir: Option<&Path>,
) -> Result<(RawMesh, ModelFormat, usize), String> {
    Ok(if lower.ends_with(".fcstd") {
        (fcstd::parse(bytes)?, ModelFormat::FcStd, 1)
    } else if lower.ends_with(".brep") || lower.ends_with(".brp") {
        (fcstd::parse_brep(bytes)?, ModelFormat::Brep, 1)
    } else if lower.ends_with(".glb") {
        (gltf::parse_glb(bytes, base_dir)?, ModelFormat::Glb, 1)
    } else if lower.ends_with(".gltf") {
        (gltf::parse_gltf(bytes, base_dir)?, ModelFormat::Gltf, 1)
    } else if lower.ends_with(".igs") || lower.ends_with(".iges") {
        (igs::parse(bytes)?, ModelFormat::Igs, 1)
    } else if lower.ends_with(".ipt") {
        (ipt::parse(bytes)?, ModelFormat::Ipt, 1)
    } else if lower.ends_with(".skp") {
        (skp::parse(bytes)?, ModelFormat::Skp, 1)
    } else if lower.ends_with(".sldprt") {
        (sldprt::parse(bytes)?, ModelFormat::SldPrt, 1)
    } else if lower.ends_with(".par") || lower.ends_with(".psm") {
        (solidedge::parse(bytes)?, ModelFormat::SolidEdge, 1)
    } else if lower.ends_with(".usdz") {
        (usd::parse_package(bytes)?, ModelFormat::Usdz, 1)
    } else if lower.ends_with(".usdc") || lower.ends_with(".usd") {
        (usd::parse(bytes)?, ModelFormat::Usd, 1)
    } else if lower.ends_with(".3mf") || bytes.starts_with(b"PK\x03\x04") {
        let (raw, objects) = threemf::parse(bytes)?;
        (raw, ModelFormat::ThreeMf, objects)
    } else if lower.ends_with(".stl") {
        let (raw, format) = stl::parse(bytes)?;
        (raw, format, 1)
    } else if lower.ends_with(".off") {
        (off::parse(bytes)?, ModelFormat::Off, 1)
    } else if lower.ends_with(".ply") {
        (ply::parse(bytes)?, ModelFormat::Ply, 1)
    } else if lower.ends_with(".sat") || lower.ends_with(".sab") {
        (sat::parse(bytes)?, ModelFormat::Sat, 1)
    } else if lower.ends_with(".step") || lower.ends_with(".stp") {
        (step::parse(bytes)?, ModelFormat::Step, 1)
    } else if lower.ends_with(".x_t") || lower.ends_with(".x_b") {
        (parasolid::parse(bytes)?, ModelFormat::Parasolid, 1)
    } else if lower.ends_with(".obj") {
        (obj::parse(bytes)?, ModelFormat::Obj, 1)
    } else if lower.ends_with(".3ds") {
        (threeds::parse(bytes)?, ModelFormat::ThreeDs, 1)
    } else if lower.ends_with(".amf") {
        (amf::parse(bytes)?, ModelFormat::Amf, 1)
    } else if lower.ends_with(".cgm") {
        let (raw, pictures) = cgm::parse(bytes)?;
        (raw, ModelFormat::Cgm, pictures)
    } else if lower.ends_with(".dae") {
        (dae::parse(bytes)?, ModelFormat::Dae, 1)
    } else if lower.ends_with(".dwg") {
        (dwg::parse(bytes)?, ModelFormat::Dwg, 1)
    } else if lower.ends_with(".dxf") {
        (dxf::parse(bytes)?, ModelFormat::Dxf, 1)
    } else if lower.ends_with(".fbx") {
        (fbx::parse(bytes)?, ModelFormat::Fbx, 1)
    } else {
        return Err(
            "Unsupported file format. Open an STL, 3MF, OBJ, 3DS, 3DM, AMF, BREP, CGM, DAE, DWG, DXF, F3D, F3Z, FBX, FCStd, GLB, GLTF, IAM, IGES, IPT, JT, OFF, PLY, SAT, SCAD, SKP, SLDASM, SLDPRT, PAR, PSM, STEP, SVG, USDC, USDZ, VRML, X3D, or X_T file."
                .to_owned(),
        );
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loads_generated_mesh_samples() {
        for (name, format, objects, triangles, min, max) in [
            // Two copies of an object in another part of the archive.
            (
                "example.3mf",
                ModelFormat::ThreeMf,
                2,
                96,
                [90.0, 90.0, 0.0],
                [110.0, 110.0, 12.0],
            ),
            (
                "example.stl",
                ModelFormat::StlBinary,
                1,
                48,
                [-12.0, -12.0, 0.0],
                [12.0, 12.0, 5.0],
            ),
            (
                "example.obj",
                ModelFormat::Obj,
                1,
                432,
                [-8.0, -8.0, 0.0],
                [8.0, 8.0, 26.0],
            ),
        ] {
            let loaded = load_file(&Path::new("tests/fixtures").join(name)).unwrap();
            assert_eq!(loaded.format, format, "{name}");
            assert_eq!(loaded.object_count, objects, "{name}");
            assert_eq!(loaded.mesh.model_triangle_count, triangles, "{name}");
            let bounds = &loaded.mesh.bounds;
            assert!(
                bounds.min.distance(min.into()) < 1.0e-3,
                "{name} {bounds:?}"
            );
            assert!(
                bounds.max.distance(max.into()) < 1.0e-3,
                "{name} {bounds:?}"
            );
        }
    }

    #[test]
    fn dispatches_fbx_by_extension() {
        let bytes = std::fs::read("tests/fixtures/example.fbx").unwrap();
        let loaded = load_bytes("model.FBX", &bytes).unwrap();
        assert_eq!(loaded.format, ModelFormat::Fbx);
        assert_eq!(loaded.object_count, 1);
        assert_eq!(loaded.mesh.model_triangle_count, 16);
    }

    #[test]
    fn dispatches_dxf_by_extension() {
        let bytes = b"0\nSECTION\n2\nENTITIES\n\
            0\n3DFACE\n\
            10\n0\n20\n0\n30\n0\n\
            11\n1\n21\n0\n31\n0\n\
            12\n0\n22\n1\n32\n0\n\
            0\nENDSEC\n0\nEOF\n";
        let loaded = load_bytes("model.DXF", bytes).unwrap();
        assert_eq!(loaded.format, ModelFormat::Dxf);
        assert_eq!(loaded.object_count, 1);
        assert_eq!(loaded.mesh.model_triangle_count, 1);
    }

    #[test]
    fn dispatches_fcstd_by_extension() {
        let bytes = std::fs::read("tests/fixtures/example.FCStd").unwrap();
        let loaded = load_bytes("model.FCStd", &bytes).unwrap();
        assert_eq!(loaded.format, ModelFormat::FcStd);
        assert_eq!(loaded.object_count, 1);
        assert!(loaded.mesh.model_triangle_count > 0);
        let min = loaded.mesh.bounds.min;
        let max = loaded.mesh.bounds.max;
        assert!((min.x + 3.0).abs() < 1.0e-4);
        assert!((min.y + 3.4641).abs() < 1.0e-3);
        assert!((min.z + 7.0).abs() < 1.0e-4);
        assert!((max.x - 3.0).abs() < 1.0e-4);
        assert!((max.y - 3.4641).abs() < 1.0e-3);
        assert!((max.z - 16.5).abs() < 1.0e-4);
    }

    #[test]
    fn dispatches_fcstd_lowercase_and_mixed_case_extension() {
        let bytes = std::fs::read("tests/fixtures/example.FCStd").unwrap();
        for name in ["model.fcstd", "model.fCsTd"] {
            let loaded = load_bytes(name, &bytes).unwrap();
            assert_eq!(loaded.format, ModelFormat::FcStd);
            assert!(loaded.mesh.model_triangle_count > 0);
        }
    }

    #[test]
    fn rejects_invalid_fcstd_archive() {
        assert!(load_bytes("broken.fcstd", b"not a zip archive").is_err());
        assert!(load_bytes("empty.FCStd", b"").is_err());
    }

    #[test]
    fn dispatches_gltf_by_extension() {
        let bytes = std::fs::read("tests/fixtures/example.gltf").unwrap();
        for name in ["model.GLTF", "model.gltf", "model.gLtF"] {
            let loaded = load_bytes(name, &bytes).unwrap();
            assert_eq!(loaded.format, ModelFormat::Gltf);
            assert_eq!(loaded.object_count, 1);
            assert_eq!(loaded.mesh.model_triangle_count, 32);
            assert!((loaded.mesh.bounds.min.x + 7.0).abs() < 1.0e-5);
            assert!((loaded.mesh.bounds.max.z - 3.0).abs() < 1.0e-5);
        }
    }

    #[test]
    fn rejects_invalid_gltf_file() {
        assert!(load_bytes("broken.gltf", b"not json").is_err());
        assert!(load_bytes("empty.GLTF", b"").is_err());
    }

    #[test]
    fn dispatches_glb_by_extension() {
        let bytes = std::fs::read("tests/fixtures/example.glb").unwrap();
        for name in ["model.GLB", "model.glb", "model.gLb"] {
            let loaded = load_bytes(name, &bytes).unwrap();
            assert_eq!(loaded.format, ModelFormat::Glb);
            assert_eq!(loaded.object_count, 1);
            assert_eq!(loaded.mesh.model_triangle_count, 256);
            assert!((loaded.mesh.bounds.min.x + 8.0).abs() < 1.0e-5);
            assert!((loaded.mesh.bounds.max.z - 18.0).abs() < 1.0e-5);
        }
    }

    #[test]
    fn rejects_invalid_glb_archive() {
        assert!(load_bytes("broken.glb", b"not a glb").is_err());
        assert!(load_bytes("empty.GLB", b"").is_err());
    }

    #[test]
    fn dispatches_igs_by_extension() {
        let bytes = std::fs::read("tests/fixtures/example.igs").unwrap();
        for name in [
            "model.IGS",
            "model.igs",
            "model.IGES",
            "model.iges",
            "model.iGs",
        ] {
            let loaded = load_bytes(name, &bytes).unwrap();
            assert_eq!(loaded.format, ModelFormat::Igs);
            assert_eq!(loaded.object_count, 1);
            assert!(loaded.mesh.model_triangle_count > 500);
        }
    }

    #[test]
    fn rejects_invalid_igs_file() {
        assert!(load_bytes("broken.igs", b"not an iges file").is_err());
        assert!(load_bytes("empty.IGES", b"").is_err());
    }

    #[test]
    fn dispatches_dwg_by_extension() {
        let bytes = std::fs::read("tests/fixtures/example.dwg").unwrap();
        for name in ["model.DWG", "model.dwg", "model.dWg"] {
            let loaded = load_bytes(name, &bytes).unwrap();
            assert_eq!(loaded.format, ModelFormat::Dwg);
            assert_eq!(loaded.object_count, 1);
            assert!(loaded.mesh.model_triangle_count > 0);
            assert!(!loaded.mesh.is_flat_drawing());
        }
    }

    #[test]
    fn dispatches_ipt_by_extension() {
        let bytes = std::fs::read("tests/fixtures/example.ipt").unwrap();
        for name in ["model.IPT", "model.ipt", "model.iPt"] {
            let loaded = load_bytes(name, &bytes).unwrap();
            assert_eq!(loaded.format, ModelFormat::Ipt);
            assert_eq!(loaded.object_count, 1);
            assert!(loaded.mesh.model_triangle_count > 0);
        }
    }

    #[test]
    fn dispatches_off_by_extension() {
        let bytes = b"OFF\n3 1 0\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n";
        for name in ["model.OFF", "model.off", "model.oFf"] {
            let loaded = load_bytes(name, bytes).unwrap();
            assert_eq!(loaded.format, ModelFormat::Off);
            assert_eq!(loaded.object_count, 1);
            assert_eq!(loaded.mesh.model_triangle_count, 1);
        }
    }

    #[test]
    fn loads_the_shape_of_each_generated_example() {
        // Every file written by tests/fixtures/generate.py has a different shape.
        for (extension, min, max) in [
            ("3ds", [-1.618, -1.618, -1.618], [1.618, 1.618, 1.618]),
            ("amf", [0.0, 0.0, 0.0], [12.0, 10.0, 9.0]),
            ("dae", [-8.09, -9.511, 0.0], [10.0, 9.511, 3.0]),
            ("dxf", [-25.0, -25.0, -4.949], [25.0, 25.0, 4.949]),
            ("fbx", [-6.0, 0.0, 0.0], [6.0, 13.0, 15.0]),
            ("FCStd", [-3.0, -3.464, -7.0], [3.0, 3.464, 16.5]),
            ("glb", [-8.0, -8.0, 0.0], [8.0, 8.0, 18.0]),
            ("gltf", [-7.0, -7.0, -8.0], [7.0, 7.0, 3.0]),
            ("igs", [-50.0, -50.0, 0.0], [50.0, 50.0, 40.0]),
            ("off", [-10.0, -8.66, 0.0], [10.0, 8.66, 5.0]),
            ("ply", [-5.0, -5.0, 0.0], [5.0, 5.0, 8.0]),
            ("step", [0.0, 0.0, 0.0], [120.0, 80.0, 25.0]),
            ("usdc", [-12.0, -12.0, 0.0], [12.0, 12.0, 4.0]),
            ("usdz", [-6.0, -6.0, 0.0], [6.0, 6.0, 26.0]),
        ] {
            let name = format!("example.{extension}");
            let bytes = std::fs::read(format!("tests/fixtures/{name}")).unwrap();
            let bounds = load_bytes(&name, &bytes).unwrap().mesh.bounds;
            for (value, expected) in [(bounds.min, min), (bounds.max, max)] {
                let error = (value - glam::Vec3::from(expected)).abs().max_element();
                assert!(error < 0.01, "{name}: {value} instead of {expected:?}");
            }
        }
    }

    #[test]
    fn dispatches_jt_by_extension() {
        let bytes = std::fs::read("tests/fixtures/example.jt").unwrap();
        let loaded = load_bytes("model.JT", &bytes).unwrap();
        assert_eq!(loaded.format, ModelFormat::Jt);
        assert_eq!(loaded.object_count, 36);
    }

    #[test]
    fn dispatches_example_files_by_extension() {
        for (example, names, format) in [
            ("3dm", ["a.3dm", "a.3DM"], ModelFormat::Rhino),
            ("brep", ["a.brep", "a.BRP"], ModelFormat::Brep),
            ("cgm", ["a.cgm", "a.CGM"], ModelFormat::Cgm),
            ("f3d", ["a.f3d", "a.F3D"], ModelFormat::F3d),
            ("f3z", ["a.f3z", "a.F3Z"], ModelFormat::F3z),
            ("ply", ["a.ply", "a.PLY"], ModelFormat::Ply),
            ("sat", ["a.sat", "a.SAT"], ModelFormat::Sat),
            ("scad", ["a.scad", "a.SCAD"], ModelFormat::Scad),
            ("skp", ["a.skp", "a.SKP"], ModelFormat::Skp),
            ("sldprt", ["a.sldprt", "a.SLDPRT"], ModelFormat::SldPrt),
            ("par", ["a.par", "a.PSM"], ModelFormat::SolidEdge),
            ("step", ["a.step", "a.STP"], ModelFormat::Step),
            ("svg", ["a.svg", "a.SVGZ"], ModelFormat::Svg),
            ("usdc", ["a.usdc", "a.USD"], ModelFormat::Usd),
            ("usdz", ["a.usdz", "a.USDZ"], ModelFormat::Usdz),
            ("wrl", ["a.wrl", "a.WRZ"], ModelFormat::Vrml),
            ("x3d", ["a.x3d", "a.X3DV"], ModelFormat::X3d),
            ("x_t", ["a.x_t", "a.X_T"], ModelFormat::Parasolid),
        ] {
            let bytes = std::fs::read(format!("tests/fixtures/example.{example}")).unwrap();
            for name in names {
                let loaded = load_bytes(name, &bytes).unwrap();
                assert_eq!(loaded.format, format);
                assert_eq!(loaded.object_count, 1);
                let mesh = &loaded.mesh;
                assert!(mesh.model_triangle_count + mesh.line_index_count > 0);
            }
        }
    }

    #[test]
    fn dispatches_sldasm_by_extension() {
        let bytes = std::fs::read("tests/fixtures/example.sldasm").unwrap();
        for name in ["model.sldasm", "model.SLDASM"] {
            let loaded = load_bytes(name, &bytes).unwrap();
            assert_eq!(loaded.format, ModelFormat::SldAsm);
            assert_eq!(loaded.object_count, 9);
            assert!(loaded.warning.is_none());
        }
    }

    #[test]
    fn dispatches_iam_by_extension() {
        for name in ["example.iam", "example.IAM"] {
            let bytes = std::fs::read("tests/fixtures/example.iam").unwrap();
            let error = load_bytes(name, &bytes).err().unwrap();
            assert!(error.contains("rail.ipt"), "{error}");
        }
        let loaded = load_file(Path::new("tests/fixtures/example.iam")).unwrap();
        assert_eq!(loaded.format, ModelFormat::Iam);
        assert_eq!(loaded.object_count, 4);
        assert!(loaded.warning.is_none());
    }

    #[test]
    fn dispatches_obj_by_extension() {
        let bytes = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
        let loaded = load_bytes("model.OBJ", bytes).unwrap();
        assert_eq!(loaded.format, ModelFormat::Obj);
        assert_eq!(loaded.object_count, 1);
        assert_eq!(loaded.mesh.model_triangle_count, 1);
    }
}
