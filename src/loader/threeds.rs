use crate::mesh::{MeshWelder, RawMesh};
use glam::Vec3;

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.len() < 6 {
        return Err("The 3DS file is too short.".to_owned());
    }
    let mut welder = MeshWelder::new();
    parse_chunks(bytes, 0, bytes.len(), &mut welder)?;
    let mesh = welder.finish();
    if mesh.triangles.is_empty() {
        return Err("The 3DS file does not contain any polygon faces.".to_owned());
    }
    Ok(mesh)
}

fn parse_chunks(
    bytes: &[u8],
    mut cursor: usize,
    end: usize,
    welder: &mut MeshWelder,
) -> Result<(), String> {
    while cursor + 6 <= end && cursor + 6 <= bytes.len() {
        let chunk_id = u16::from_le_bytes([bytes[cursor], bytes[cursor + 1]]);
        let chunk_len = u32::from_le_bytes([
            bytes[cursor + 2],
            bytes[cursor + 3],
            bytes[cursor + 4],
            bytes[cursor + 5],
        ]) as usize;

        if chunk_len < 6 || cursor + chunk_len > end || cursor + chunk_len > bytes.len() {
            return Err("Invalid 3DS chunk length or corrupted file.".to_owned());
        }

        let p_start = cursor + 6;
        let p_end = cursor + chunk_len;

        match chunk_id {
            0x4D4D | 0x3D3D | 0x4000 | 0xB000 | 0xB002 => {
                let mut sub_cursor = p_start;
                if chunk_id == 0x4000 {
                    while sub_cursor < p_end && bytes[sub_cursor] != 0 {
                        sub_cursor += 1;
                    }
                    if sub_cursor < p_end {
                        sub_cursor += 1;
                    }
                }
                parse_chunks(bytes, sub_cursor, p_end, welder)?;
            }
            0x4100 => {
                parse_triangular_mesh(bytes, p_start, p_end, welder)?;
            }
            _ => {
                // Leaf chunk, skip payload
            }
        }
        cursor += chunk_len;
    }
    Ok(())
}

fn parse_triangular_mesh(
    bytes: &[u8],
    start: usize,
    end: usize,
    welder: &mut MeshWelder,
) -> Result<(), String> {
    let mut vertices = Vec::new();
    let mut faces = Vec::new();

    let mut cursor = start;
    while cursor + 6 <= end && cursor + 6 <= bytes.len() {
        let chunk_id = u16::from_le_bytes([bytes[cursor], bytes[cursor + 1]]);
        let chunk_len = u32::from_le_bytes([
            bytes[cursor + 2],
            bytes[cursor + 3],
            bytes[cursor + 4],
            bytes[cursor + 5],
        ]) as usize;

        if chunk_len < 6 || cursor + chunk_len > end || cursor + chunk_len > bytes.len() {
            return Err("Invalid 3DS chunk length.".to_owned());
        }

        let p_start = cursor + 6;
        let p_end = cursor + chunk_len;

        match chunk_id {
            0x4110 => {
                if p_start + 2 > p_end {
                    return Err("Invalid 3DS vertex list.".to_owned());
                }
                let count = u16::from_le_bytes([bytes[p_start], bytes[p_start + 1]]) as usize;
                let mut v_pos = p_start + 2;
                vertices.reserve(count);
                for _ in 0..count {
                    if v_pos + 12 > p_end {
                        return Err("Truncated 3DS vertex list.".to_owned());
                    }
                    let x = f32::from_le_bytes([
                        bytes[v_pos],
                        bytes[v_pos + 1],
                        bytes[v_pos + 2],
                        bytes[v_pos + 3],
                    ]);
                    let y = f32::from_le_bytes([
                        bytes[v_pos + 4],
                        bytes[v_pos + 5],
                        bytes[v_pos + 6],
                        bytes[v_pos + 7],
                    ]);
                    let z = f32::from_le_bytes([
                        bytes[v_pos + 8],
                        bytes[v_pos + 9],
                        bytes[v_pos + 10],
                        bytes[v_pos + 11],
                    ]);
                    if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                        return Err("Non-finite vertex coordinate in 3DS file.".to_owned());
                    }
                    vertices.push(Vec3::new(x, y, z));
                    v_pos += 12;
                }
            }
            0x4120 => {
                if p_start + 2 > p_end {
                    return Err("Invalid 3DS face list.".to_owned());
                }
                let count = u16::from_le_bytes([bytes[p_start], bytes[p_start + 1]]) as usize;
                let mut f_pos = p_start + 2;
                faces.reserve(count);
                for _ in 0..count {
                    if f_pos + 8 > p_end {
                        return Err("Truncated 3DS face list.".to_owned());
                    }
                    let v0 = u16::from_le_bytes([bytes[f_pos], bytes[f_pos + 1]]) as usize;
                    let v1 = u16::from_le_bytes([bytes[f_pos + 2], bytes[f_pos + 3]]) as usize;
                    let v2 = u16::from_le_bytes([bytes[f_pos + 4], bytes[f_pos + 5]]) as usize;
                    faces.push([v0, v1, v2]);
                    f_pos += 8;
                }
            }
            _ => {}
        }
        cursor += chunk_len;
    }

    if !vertices.is_empty() && !faces.is_empty() {
        for face in faces {
            if face[0] >= vertices.len() || face[1] >= vertices.len() || face[2] >= vertices.len() {
                return Err("3DS face references out-of-range vertex index.".to_owned());
            }
            welder.add_triangle([vertices[face[0]], vertices[face[1]], vertices[face[2]]])?;
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn build_3ds_test_file() -> Vec<u8> {
        let mut data = Vec::new();
        let mut push_chunk = |id: u16, payload: &[u8]| {
            let len = (6 + payload.len()) as u32;
            data.extend_from_slice(&id.to_le_bytes());
            data.extend_from_slice(&len.to_le_bytes());
            data.extend_from_slice(payload);
        };

        let mut mesh_data = Vec::new();
        let mut v_payload = Vec::new();
        let vertex_count: u16 = 3;
        v_payload.extend_from_slice(&vertex_count.to_le_bytes());
        let pts = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ];
        for pt in &pts {
            v_payload.extend_from_slice(&pt.x.to_le_bytes());
            v_payload.extend_from_slice(&pt.y.to_le_bytes());
            v_payload.extend_from_slice(&pt.z.to_le_bytes());
        }
        let v_len = (6 + v_payload.len()) as u32;
        mesh_data.extend_from_slice(&0x4110u16.to_le_bytes());
        mesh_data.extend_from_slice(&v_len.to_le_bytes());
        mesh_data.extend_from_slice(&v_payload);

        let mut f_payload = Vec::new();
        let face_count: u16 = 1;
        f_payload.extend_from_slice(&face_count.to_le_bytes());
        f_payload.extend_from_slice(&0u16.to_le_bytes());
        f_payload.extend_from_slice(&1u16.to_le_bytes());
        f_payload.extend_from_slice(&2u16.to_le_bytes());
        f_payload.extend_from_slice(&0u16.to_le_bytes());
        let f_len = (6 + f_payload.len()) as u32;
        mesh_data.extend_from_slice(&0x4120u16.to_le_bytes());
        mesh_data.extend_from_slice(&f_len.to_le_bytes());
        mesh_data.extend_from_slice(&f_payload);

        let m_len = (6 + mesh_data.len()) as u32;
        let mut editor_data = Vec::new();
        editor_data.extend_from_slice(&0x4100u16.to_le_bytes());
        editor_data.extend_from_slice(&m_len.to_le_bytes());
        editor_data.extend_from_slice(&mesh_data);

        let mut obj_payload = b"cube\0".to_vec();
        obj_payload.extend_from_slice(&editor_data);
        let o_len = (6 + obj_payload.len()) as u32;

        let mut ed3d_data = Vec::new();
        ed3d_data.extend_from_slice(&0x4000u16.to_le_bytes());
        ed3d_data.extend_from_slice(&o_len.to_le_bytes());
        ed3d_data.extend_from_slice(&obj_payload);

        let e_len = (6 + ed3d_data.len()) as u32;
        let mut main_data = Vec::new();
        main_data.extend_from_slice(&0x3D3Du16.to_le_bytes());
        main_data.extend_from_slice(&e_len.to_le_bytes());
        main_data.extend_from_slice(&ed3d_data);

        push_chunk(0x4D4D, &main_data);
        data
    }

    #[test]
    fn parses_3ds_mesh() {
        let bytes = build_3ds_test_file();
        let mesh = parse(&bytes).unwrap();
        assert_eq!(mesh.vertices.len(), 3);
        assert_eq!(mesh.triangles, vec![[0, 1, 2]]);
    }

    #[test]
    fn parses_example_3ds_file() {
        if let Ok(bytes) = std::fs::read(".ai/example.3ds") {
            let mesh = parse(&bytes).unwrap();
            assert!(!mesh.vertices.is_empty());
            assert!(!mesh.triangles.is_empty());
        }
    }
}
