use crate::mesh::{Bounds, Paint, RenderMesh, Rgb, Vertex};
use eframe::egui;
use eframe::glow::{self, HasContext as _};
use glam::camera::rh::{proj::opengl, view::look_at_mat4};
use glam::{Mat4, Vec3};
use std::sync::Arc;

const VERTEX_SHADER: &str = r#"#version 330 core
layout(location = 0) in vec3 a_position;
layout(location = 1) in vec3 a_normal;
layout(location = 2) in vec4 a_color;
layout(location = 3) in float a_layer;

uniform mat4 u_view_proj;
uniform float u_depth_bias;
uniform bool u_flip;
uniform vec3 u_center;
uniform bool u_painted;

out vec3 v_normal;
out vec3 v_world_pos;
out vec4 v_color;

void main() {
    // Half a turn around the x axis through the center of the model.
    vec3 turn = u_flip ? vec3(1.0, -1.0, -1.0) : vec3(1.0);
    v_normal = a_normal * turn;
    v_world_pos = (a_position - u_center) * turn + u_center;
    vec4 clip = u_view_proj * vec4(v_world_pos, 1.0);
    if (u_painted) {
        // Everything is in one plane, so the layer replaces the depth.
        clip.z = (1.0 - 2.0 * a_layer - 0.001 * u_depth_bias) * clip.w;
    } else {
        clip.z -= u_depth_bias * clip.w;
    }
    v_color = a_color;
    gl_Position = clip;
}
"#;

const FRAGMENT_SHADER: &str = r#"#version 330 core
in vec3 v_normal;
in vec3 v_world_pos;
in vec4 v_color;

uniform vec3 u_camera_pos;
uniform vec3 u_color;
uniform float u_alpha;
uniform int u_mode;

out vec4 frag_color;

void main() {
    vec3 color;
    float alpha = u_alpha;
    if (u_mode == 1) {
        color = u_color;
    } else if (u_mode == 2) {
        color = v_color.rgb;
        alpha = v_color.a;
    } else {
        vec3 n = normalize(v_normal);
        if (!gl_FrontFacing) {
            n = -n;
        }
        vec3 view_dir = normalize(u_camera_pos - v_world_pos);
        vec3 key_dir = normalize(vec3(0.45, 0.35, 0.82));
        vec3 fill_dir = normalize(vec3(-0.55, -0.45, 0.30));
        float key = max(dot(n, key_dir), 0.0);
        float fill = max(dot(n, fill_dir), 0.0);
        vec3 half_vec = normalize(key_dir + view_dir);
        float spec = pow(max(dot(n, half_vec), 0.0), 48.0) * 0.18;
        vec3 light = vec3(0.22)
            + vec3(1.0, 0.96, 0.90) * (0.72 * key)
            + vec3(0.65, 0.75, 1.0) * (0.18 * fill);
        color = u_color * light + vec3(spec);
    }
    frag_color = vec4(color, alpha);
}
"#;

const BACKGROUND: [f32; 3] = [0.085, 0.095, 0.115];
const MODEL_COLOR: Vec3 = Vec3::new(0.63, 0.73, 0.84);
const WIRE_COLOR: Vec3 = Vec3::new(0.07, 0.08, 0.10);
const LINE_COLOR: Vec3 = Vec3::new(0.86, 0.89, 0.93);
const GRID_COLOR: Vec3 = Vec3::new(0.44, 0.50, 0.58);

/// Whether something dark is easier to see on a background than something light.
pub fn is_light([red, green, blue]: Rgb) -> bool {
    2 * u32::from(red) + 5 * u32::from(green) + u32::from(blue) > 4 * 255
}

/// Slightly less than 90° because the view direction must not be vertical.
const MAX_PITCH: f32 = 1.57;

pub struct FrameParams {
    pub mesh: Option<Arc<RenderMesh>>,
    pub view_proj: Mat4,
    pub camera_pos: Vec3,
    pub wireframe: bool,
    /// Draws surfaces in a single colour when off.
    pub shading: bool,
    /// Turns the model upside down, but not the grid.
    pub flipped: bool,
    pub show_grid: bool,
}

#[derive(Clone, Copy)]
pub struct Camera {
    target: Vec3,
    yaw: f32,
    pitch: f32,
    distance: f32,
    radius: f32,
    fov_y: f32,
    pub orthographic: bool,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            target: Vec3::ZERO,
            yaw: -std::f32::consts::FRAC_PI_4,
            pitch: 0.5,
            distance: 10.0,
            radius: 1.0,
            fov_y: 45.0f32.to_radians(),
            orthographic: false,
        }
    }
}

impl Camera {
    /// Restores the default view: from above for 2D drawings, otherwise angled.
    pub fn reset_orientation(&mut self, flat_drawing: bool) {
        if flat_drawing {
            self.yaw = -std::f32::consts::FRAC_PI_2;
            self.pitch = MAX_PITCH;
        } else {
            self.yaw = -std::f32::consts::FRAC_PI_4;
            self.pitch = 0.5;
        }
    }

    pub fn fit(&mut self, bounds: Bounds, aspect: f32) {
        self.target = bounds.center();
        self.radius = bounds.radius().max(1.0e-4);
        let aspect = aspect.max(0.05);
        let half_fov = (self.fov_y * 0.5).tan();
        let fit_tan = half_fov.min(half_fov * aspect).max(0.02);
        self.distance = self.radius * 1.15 / fit_tan;
    }

    pub fn eye(&self) -> Vec3 {
        let cos_pitch = self.pitch.cos();
        let direction = Vec3::new(
            self.yaw.cos() * cos_pitch,
            self.yaw.sin() * cos_pitch,
            self.pitch.sin(),
        );
        self.target + direction * self.distance
    }

    pub fn view_projection(&self, aspect: f32) -> Mat4 {
        let aspect = aspect.max(0.01);
        let eye = self.eye();
        let view = look_at_mat4(eye, self.target, Vec3::Z);
        let projection = if self.orthographic {
            let half_height = self.distance * (self.fov_y * 0.5).tan();
            let half_width = half_height * aspect;
            let near = -self.radius * 10.0;
            let far = self.distance + self.radius * 10.0;
            opengl::orthographic(
                -half_width,
                half_width,
                -half_height,
                half_height,
                near,
                far,
            )
        } else {
            let near = (self.distance - self.radius * 1.5)
                .max(self.radius * 0.01)
                .max(1.0e-5);
            let far = (self.distance + self.radius * 3.0).max(near + 1.0);
            opengl::perspective(self.fov_y, aspect, near, far)
        };
        projection * view
    }

    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.yaw = (self.yaw - dx * 0.008) % std::f32::consts::TAU;
        self.pitch = (self.pitch - dy * 0.008).clamp(-MAX_PITCH, MAX_PITCH);
    }

    pub fn pan(&mut self, dx: f32, dy: f32, viewport_height: f32) {
        let forward = (self.target - self.eye()).normalize_or(Vec3::NEG_Y);
        let right = forward.cross(Vec3::Z).normalize_or(Vec3::X);
        let up = right.cross(forward).normalize_or(Vec3::Z);
        let world_per_pixel =
            self.distance * (self.fov_y * 0.5).tan() * 2.0 / viewport_height.max(1.0);
        self.target -= right * (dx * world_per_pixel);
        self.target += up * (dy * world_per_pixel);
    }

    pub fn zoom_factor(&mut self, factor: f32) {
        let factor = factor.clamp(0.1, 10.0);
        let min = self.radius * 0.02;
        let max = self.radius * 500.0;
        self.distance = (self.distance / factor).clamp(min, max);
    }
}

#[derive(Default, Clone, Copy)]
struct Uniforms {
    view_proj: Option<glow::UniformLocation>,
    camera_pos: Option<glow::UniformLocation>,
    color: Option<glow::UniformLocation>,
    alpha: Option<glow::UniformLocation>,
    mode: Option<glow::UniformLocation>,
    depth_bias: Option<glow::UniformLocation>,
    flip: Option<glow::UniformLocation>,
    center: Option<glow::UniformLocation>,
    painted: Option<glow::UniformLocation>,
}

#[derive(Clone, Copy)]
struct UploadedMesh {
    id: u64,
    triangle_count: i32,
    edge_start_bytes: i32,
    edge_count: i32,
    line_start_bytes: i32,
    line_count: i32,
    grid_start_bytes: i32,
    grid_count: i32,
}

pub struct GlRenderer {
    program: Option<glow::Program>,
    vao: Option<glow::VertexArray>,
    vbo: Option<glow::Buffer>,
    ebo: Option<glow::Buffer>,
    /// The colours of drawings.
    paint_vbo: Option<glow::Buffer>,
    uniforms: Uniforms,
    uploaded: Option<UploadedMesh>,
    error: Option<String>,
}

impl GlRenderer {
    pub fn new(gl: &glow::Context) -> Self {
        let mut renderer = Self::empty();
        if let Err(error) = unsafe { renderer.init(gl) } {
            renderer.error = Some(error);
            renderer.destroy(gl);
        }
        renderer
    }

    pub fn unavailable(error: impl Into<String>) -> Self {
        let mut renderer = Self::empty();
        renderer.error = Some(error.into());
        renderer
    }

    fn empty() -> Self {
        Self {
            program: None,
            vao: None,
            vbo: None,
            ebo: None,
            paint_vbo: None,
            uniforms: Uniforms::default(),
            uploaded: None,
            error: None,
        }
    }

    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    unsafe fn init(&mut self, gl: &glow::Context) -> Result<(), String> {
        let program = create_program(gl)?;
        self.program = Some(program);
        self.uniforms = Uniforms {
            view_proj: gl.get_uniform_location(program, "u_view_proj"),
            camera_pos: gl.get_uniform_location(program, "u_camera_pos"),
            color: gl.get_uniform_location(program, "u_color"),
            alpha: gl.get_uniform_location(program, "u_alpha"),
            mode: gl.get_uniform_location(program, "u_mode"),
            depth_bias: gl.get_uniform_location(program, "u_depth_bias"),
            flip: gl.get_uniform_location(program, "u_flip"),
            center: gl.get_uniform_location(program, "u_center"),
            painted: gl.get_uniform_location(program, "u_painted"),
        };

        let vao = gl.create_vertex_array()?;
        self.vao = Some(vao);
        let vbo = gl.create_buffer()?;
        self.vbo = Some(vbo);
        let ebo = gl.create_buffer()?;
        self.ebo = Some(ebo);
        let paint_vbo = gl.create_buffer()?;
        self.paint_vbo = Some(paint_vbo);

        gl.bind_vertex_array(Some(vao));
        gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
        gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(ebo));
        let stride = std::mem::size_of::<Vertex>() as i32;
        gl.enable_vertex_attrib_array(0);
        gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, stride, 0);
        gl.enable_vertex_attrib_array(1);
        gl.vertex_attrib_pointer_f32(1, 3, glow::FLOAT, false, stride, 12);
        gl.bind_buffer(glow::ARRAY_BUFFER, Some(paint_vbo));
        let stride = std::mem::size_of::<Paint>() as i32;
        gl.vertex_attrib_pointer_f32(2, 4, glow::UNSIGNED_BYTE, true, stride, 0);
        gl.vertex_attrib_pointer_f32(3, 1, glow::FLOAT, false, stride, 4);
        gl.bind_vertex_array(None);
        gl.bind_buffer(glow::ARRAY_BUFFER, None);
        gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, None);
        Ok(())
    }

    fn ensure_uploaded(&mut self, gl: &glow::Context, mesh: &RenderMesh) {
        if self.uploaded.is_some_and(|uploaded| uploaded.id == mesh.id) {
            return;
        }
        let (Some(vao), Some(vbo), Some(ebo), Some(paint_vbo)) =
            (self.vao, self.vbo, self.ebo, self.paint_vbo)
        else {
            return;
        };
        unsafe {
            gl.bind_vertex_array(Some(vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
            gl.buffer_data_u8_slice(
                glow::ARRAY_BUFFER,
                bytemuck::cast_slice(&mesh.vertices),
                glow::STATIC_DRAW,
            );
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(paint_vbo));
            gl.buffer_data_u8_slice(
                glow::ARRAY_BUFFER,
                bytemuck::cast_slice(&mesh.paints),
                glow::STATIC_DRAW,
            );
            // Models without colours have no data for these attributes.
            for attribute in [2, 3] {
                if mesh.paints.is_empty() {
                    gl.disable_vertex_attrib_array(attribute);
                } else {
                    gl.enable_vertex_attrib_array(attribute);
                }
            }
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(ebo));
            gl.buffer_data_u8_slice(
                glow::ELEMENT_ARRAY_BUFFER,
                bytemuck::cast_slice(&mesh.indices),
                glow::STATIC_DRAW,
            );
            gl.bind_vertex_array(None);
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, None);
        }
        self.uploaded = Some(UploadedMesh {
            id: mesh.id,
            triangle_count: mesh.triangle_index_count() as i32,
            edge_start_bytes: (mesh.edge_index_start() * std::mem::size_of::<u32>()) as i32,
            edge_count: mesh.mesh_edge_index_count as i32,
            line_start_bytes: (mesh.line_index_start() * std::mem::size_of::<u32>()) as i32,
            line_count: mesh.line_index_count as i32,
            grid_start_bytes: (mesh.grid_index_start() * std::mem::size_of::<u32>()) as i32,
            grid_count: mesh.grid_index_count as i32,
        });
    }

    pub fn paint(
        &mut self,
        gl: &glow::Context,
        info: egui::PaintCallbackInfo,
        frame: &FrameParams,
    ) {
        if self.error.is_some() {
            return;
        }
        let Some(mesh) = &frame.mesh else {
            return;
        };
        let (Some(program), Some(vao)) = (self.program, self.vao) else {
            return;
        };

        self.ensure_uploaded(gl, mesh);
        let Some(uploaded) = self.uploaded else {
            return;
        };
        let uniforms = self.uniforms;

        let viewport = info.viewport_in_pixels();
        let clip = info.clip_rect_in_pixels();
        let left = viewport.left_px.max(clip.left_px);
        let right = (viewport.left_px + viewport.width_px).min(clip.left_px + clip.width_px);
        let bottom = viewport.from_bottom_px.max(clip.from_bottom_px);
        let top = (viewport.from_bottom_px + viewport.height_px)
            .min(clip.from_bottom_px + clip.height_px);
        if right <= left || top <= bottom {
            return;
        }

        unsafe {
            gl.viewport(
                viewport.left_px,
                viewport.from_bottom_px,
                viewport.width_px,
                viewport.height_px,
            );
            gl.enable(glow::SCISSOR_TEST);
            gl.scissor(left, bottom, right - left, top - bottom);
            gl.color_mask(true, true, true, true);
            gl.depth_mask(true);
            let [red, green, blue] = mesh.background.map_or(BACKGROUND, |color| {
                color.map(|value| f32::from(value) / 255.0)
            });
            gl.clear_color(red, green, blue, 1.0);
            gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);

            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LEQUAL);
            gl.disable(glow::CULL_FACE);
            gl.use_program(Some(program));
            gl.bind_vertex_array(Some(vao));
            gl.uniform_matrix_4_f32_slice(
                uniforms.view_proj.as_ref(),
                false,
                &frame.view_proj.to_cols_array(),
            );
            gl.uniform_3_f32(
                uniforms.camera_pos.as_ref(),
                frame.camera_pos.x,
                frame.camera_pos.y,
                frame.camera_pos.z,
            );

            let center = mesh.bounds.center();
            gl.uniform_3_f32(uniforms.center.as_ref(), center.x, center.y, center.z);
            gl.uniform_1_i32(uniforms.flip.as_ref(), i32::from(frame.flipped));

            let painted = mesh.background.is_some();
            gl.uniform_1_i32(uniforms.painted.as_ref(), i32::from(painted));

            gl.disable(glow::BLEND);
            let mode = if painted {
                // The triangles are in the order of their layers.
                gl.enable(glow::BLEND);
                gl.blend_func_separate(
                    glow::SRC_ALPHA,
                    glow::ONE_MINUS_SRC_ALPHA,
                    glow::ONE,
                    glow::ONE_MINUS_SRC_ALPHA,
                );
                2
            } else {
                i32::from(!frame.shading)
            };
            set_material(gl, &uniforms, MODEL_COLOR, 1.0, mode, 0.0);
            gl.draw_elements(
                glow::TRIANGLES,
                uploaded.triangle_count,
                glow::UNSIGNED_INT,
                0,
            );

            if frame.wireframe && uploaded.edge_count > 0 {
                gl.depth_mask(false);
                let color = match mesh.background {
                    Some(background) if !is_light(background) => LINE_COLOR,
                    _ => WIRE_COLOR,
                };
                set_material(gl, &uniforms, color, 1.0, 1, 0.0006);
                gl.draw_elements(
                    glow::LINES,
                    uploaded.edge_count,
                    glow::UNSIGNED_INT,
                    uploaded.edge_start_bytes,
                );
            }

            if uploaded.line_count > 0 {
                let mode = if painted { 2 } else { 1 };
                set_material(gl, &uniforms, LINE_COLOR, 1.0, mode, 0.0003);
                gl.draw_elements(
                    glow::LINES,
                    uploaded.line_count,
                    glow::UNSIGNED_INT,
                    uploaded.line_start_bytes,
                );
            }

            if frame.show_grid && uploaded.grid_count > 0 {
                gl.depth_mask(false);
                gl.enable(glow::BLEND);
                gl.blend_func(glow::SRC_ALPHA, glow::ONE_MINUS_SRC_ALPHA);
                gl.uniform_1_i32(uniforms.flip.as_ref(), 0);
                set_material(gl, &uniforms, GRID_COLOR, 0.45, 1, 0.0);
                gl.draw_elements(
                    glow::LINES,
                    uploaded.grid_count,
                    glow::UNSIGNED_INT,
                    uploaded.grid_start_bytes,
                );
                gl.disable(glow::BLEND);
            }

            gl.bind_vertex_array(None);
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
            gl.use_program(None);
            gl.depth_mask(true);
            gl.depth_func(glow::LESS);
            gl.disable(glow::DEPTH_TEST);
            gl.disable(glow::SCISSOR_TEST);
            gl.disable(glow::CULL_FACE);
            gl.disable(glow::BLEND);
        }
    }

    pub fn destroy(&mut self, gl: &glow::Context) {
        unsafe {
            if let Some(vao) = self.vao.take() {
                gl.delete_vertex_array(vao);
            }
            if let Some(vbo) = self.vbo.take() {
                gl.delete_buffer(vbo);
            }
            if let Some(ebo) = self.ebo.take() {
                gl.delete_buffer(ebo);
            }
            if let Some(paint_vbo) = self.paint_vbo.take() {
                gl.delete_buffer(paint_vbo);
            }
            if let Some(program) = self.program.take() {
                gl.delete_program(program);
            }
        }
        self.uniforms = Uniforms::default();
        self.uploaded = None;
    }
}

unsafe fn set_material(
    gl: &glow::Context,
    uniforms: &Uniforms,
    color: Vec3,
    alpha: f32,
    mode: i32,
    depth_bias: f32,
) {
    gl.uniform_3_f32(uniforms.color.as_ref(), color.x, color.y, color.z);
    gl.uniform_1_f32(uniforms.alpha.as_ref(), alpha);
    gl.uniform_1_i32(uniforms.mode.as_ref(), mode);
    gl.uniform_1_f32(uniforms.depth_bias.as_ref(), depth_bias);
}

unsafe fn create_program(gl: &glow::Context) -> Result<glow::Program, String> {
    let vertex = compile_shader(gl, glow::VERTEX_SHADER, VERTEX_SHADER)?;
    let fragment = match compile_shader(gl, glow::FRAGMENT_SHADER, FRAGMENT_SHADER) {
        Ok(shader) => shader,
        Err(error) => {
            gl.delete_shader(vertex);
            return Err(error);
        }
    };
    let program = match gl.create_program() {
        Ok(program) => program,
        Err(error) => {
            gl.delete_shader(vertex);
            gl.delete_shader(fragment);
            return Err(format!("Failed to create OpenGL program: {error}"));
        }
    };
    gl.attach_shader(program, vertex);
    gl.attach_shader(program, fragment);
    gl.link_program(program);
    let linked = gl.get_program_link_status(program);
    let log = if linked {
        String::new()
    } else {
        gl.get_program_info_log(program)
    };
    gl.delete_shader(vertex);
    gl.delete_shader(fragment);
    if !linked {
        gl.delete_program(program);
        return Err(format!("Failed to link OpenGL shader program: {log}"));
    }
    Ok(program)
}

unsafe fn compile_shader(
    gl: &glow::Context,
    kind: u32,
    source: &str,
) -> Result<glow::Shader, String> {
    let shader = gl
        .create_shader(kind)
        .map_err(|error| format!("Failed to create OpenGL shader: {error}"))?;
    gl.shader_source(shader, source);
    gl.compile_shader(shader);
    if !gl.get_shader_compile_status(shader) {
        let log = gl.get_shader_info_log(shader);
        gl.delete_shader(shader);
        return Err(format!("OpenGL shader compile error: {log}"));
    }
    Ok(shader)
}
