#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod loader;
mod mesh;
mod render;

use eframe::{egui, glow};
use egui::Vec2;
use loader::{load_file, LoadedModel, ModelFormat};
use render::{Camera, FrameParams, GlRenderer};
use std::ffi::{OsStr, OsString};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::Instant;

include!(concat!(env!("OUT_DIR"), "/license_catalog.rs"));

const DEFAULT_RECENT_FILES_LIMIT: usize = 20;
const MAX_RECENT_FILES_LIMIT: usize = 100;
const DEFAULT_REMEMBER_LAST_FOLDER: bool = true;
const MIN_RECENT_FILES_MENU_WIDTH: f32 = 220.0;
const MAX_RECENT_FILES_MENU_WIDTH: f32 = 520.0;
const MAX_RECENT_FILE_LABEL_CHARS: usize = 120;
/// Nested models need more than the default of a thread.
const LOADER_STACK_SIZE: usize = 64 * 1024 * 1024;
const RECENT_FILES_KEY: &str = "recent_files";
const RECENT_FILES_LIMIT_KEY: &str = "recent_files_limit";
const REMEMBER_LAST_FOLDER_KEY: &str = "remember_last_folder";
const LAST_OPENED_FOLDER_KEY: &str = "last_opened_folder";
const WIREFRAME_KEY: &str = "wireframe";
const SHADING_KEY: &str = "shading";
const SHOW_GRID_KEY: &str = "show_grid";
const ORTHOGRAPHIC_KEY: &str = "orthographic";

fn main() -> eframe::Result<()> {
    env_logger::init();
    let initial_path = std::env::args().nth(1).map(PathBuf::from);

    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Glow,
        depth_buffer: 24,
        multisampling: 4,
        viewport: egui::ViewportBuilder::default()
            .with_app_id("cad-viewer")
            .with_inner_size([1200.0, 850.0])
            .with_min_inner_size([640.0, 480.0])
            .with_title("CAD Viewer"),
        ..Default::default()
    };

    eframe::run_native(
        "CAD Viewer",
        options,
        Box::new(move |cc| {
            let storage = cc.storage;
            let recent_files_limit = storage
                .and_then(|storage| storage.get_string(RECENT_FILES_LIMIT_KEY))
                .and_then(|value| value.parse::<usize>().ok())
                .map(clamp_recent_files_limit)
                .unwrap_or(DEFAULT_RECENT_FILES_LIMIT);
            let recent_files = storage
                .and_then(|storage| storage.get_string(RECENT_FILES_KEY))
                .map(|value| decode_recent_files(&value, recent_files_limit))
                .unwrap_or_default();
            let remember_last_folder = read_bool(
                storage,
                REMEMBER_LAST_FOLDER_KEY,
                DEFAULT_REMEMBER_LAST_FOLDER,
            );
            let last_opened_folder = storage
                .and_then(|storage| storage.get_string(LAST_OPENED_FOLDER_KEY))
                .and_then(|value| decode_path(&value));
            let wireframe = read_bool(storage, WIREFRAME_KEY, false);
            let shading = read_bool(storage, SHADING_KEY, true);
            let show_grid = read_bool(storage, SHOW_GRID_KEY, true);
            let orthographic = read_bool(storage, ORTHOGRAPHIC_KEY, false);

            let renderer = match cc.gl.as_deref() {
                Some(gl) => GlRenderer::new(gl),
                None => GlRenderer::unavailable("OpenGL context is not available."),
            };
            let renderer = Arc::new(Mutex::new(renderer));

            Ok(Box::new(CadViewerApp::new(
                cc.egui_ctx.clone(),
                initial_path,
                recent_files,
                recent_files_limit,
                remember_last_folder,
                last_opened_folder,
                wireframe,
                shading,
                show_grid,
                orthographic,
                renderer,
            )))
        }),
    )
}

fn read_bool(storage: Option<&dyn eframe::Storage>, key: &str, default: bool) -> bool {
    storage
        .and_then(|storage| storage.get_string(key))
        .and_then(|value| value.parse::<bool>().ok())
        .unwrap_or(default)
}

struct LoadedDocument {
    path: PathBuf,
    loaded: LoadedModel,
}

/// A file that is being read in the background.
struct Loading {
    path: PathBuf,
    started: Instant,
    result: Receiver<Result<LoadedModel, String>>,
}

impl Loading {
    fn start(path: PathBuf, ctx: &egui::Context) -> Self {
        let (sender, result) = mpsc::channel();
        let (ctx, file) = (ctx.clone(), path.clone());
        let spawned = std::thread::Builder::new()
            .name("loader".to_owned())
            .stack_size(LOADER_STACK_SIZE)
            .spawn(move || {
                // Another file may have been opened in the meantime.
                let _ = sender.send(load_file(&file));
                ctx.request_repaint();
            });
        if let Err(error) = spawned {
            eprintln!("The loader could not be started: {error}");
        }
        Self {
            path,
            started: Instant::now(),
            result,
        }
    }

    /// The result, once the file is read.
    fn poll(&self) -> Option<Result<LoadedModel, String>> {
        match self.result.try_recv() {
            Ok(result) => Some(result),
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => {
                Some(Err("The file could not be processed.".to_owned()))
            }
        }
    }
}

struct CadViewerApp {
    ctx: egui::Context,
    loading: Option<Loading>,
    document: Option<LoadedDocument>,
    status: String,
    recent_files: Vec<PathBuf>,
    recent_files_limit: usize,
    remember_last_folder: bool,
    last_opened_folder: Option<PathBuf>,
    camera: Camera,
    wireframe: bool,
    shading: bool,
    show_grid: bool,
    /// Turns the current model upside down; other files open normally.
    flipped: bool,
    needs_fit: bool,
    renderer: Arc<Mutex<GlRenderer>>,
    show_about: bool,
    show_settings: bool,
    show_license_list: bool,
    selected_license: Option<usize>,
}

impl CadViewerApp {
    #[allow(clippy::too_many_arguments)]
    fn new(
        ctx: egui::Context,
        initial_path: Option<PathBuf>,
        recent_files: Vec<PathBuf>,
        recent_files_limit: usize,
        remember_last_folder: bool,
        last_opened_folder: Option<PathBuf>,
        wireframe: bool,
        shading: bool,
        show_grid: bool,
        orthographic: bool,
        renderer: Arc<Mutex<GlRenderer>>,
    ) -> Self {
        let mut camera = Camera::default();
        camera.orthographic = orthographic;
        let mut app = Self {
            ctx,
            loading: None,
            document: None,
            status:
                "Open an STL, 3MF, OBJ, 3DS, 3DM, AMF, BREP, CGM, DAE, DWG, DXF, F3D, F3Z, FBX, FCStd, GLB, GLTF, IAM, IGES, IPT, JT, OFF, PLY, SAT, SCAD, SKP, SLDASM, SLDPRT, PAR, PSM, STEP, SVG, USDC, USDZ, VRML, X3D, or X_T model to get started."
                    .to_owned(),
            recent_files,
            recent_files_limit,
            remember_last_folder,
            last_opened_folder,
            camera,
            wireframe,
            shading,
            show_grid,
            flipped: false,
            needs_fit: true,
            renderer,
            show_about: false,
            show_settings: false,
            show_license_list: false,
            selected_license: None,
        };
        if let Some(path) = initial_path {
            app.open_path(&path);
        }
        app
    }

    fn set_recent_files_limit(&mut self, limit: usize) {
        self.recent_files_limit = clamp_recent_files_limit(limit);
        self.recent_files.truncate(self.recent_files_limit);
    }

    fn set_remember_last_folder(&mut self, remember: bool) {
        self.remember_last_folder = remember;
        if !remember {
            self.last_opened_folder = None;
        }
    }

    fn note_opened_path(&mut self, path: &Path) {
        if !self.remember_last_folder {
            return;
        }
        let path = absolute_path(path);
        if let Some(folder) = path.parent() {
            self.last_opened_folder = Some(folder.to_path_buf());
        }
    }

    fn add_recent_file(&mut self, path: &Path) {
        if self.recent_files_limit == 0 {
            return;
        }
        let path = absolute_path(path);
        self.recent_files.retain(|existing| existing != &path);
        self.recent_files.insert(0, path);
        self.recent_files.truncate(self.recent_files_limit);
    }

    /// Vector graphics are always shown without shading, grid, and orthographic
    /// projection. The settings are kept for the next model.
    fn shows_graphics(&self) -> bool {
        self.document
            .as_ref()
            .is_some_and(|document| document.loaded.format.is_graphics())
    }

    fn reset_view(&mut self) {
        let flat_drawing = self
            .document
            .as_ref()
            .is_some_and(|document| document.loaded.mesh.is_flat_drawing());
        self.camera.reset_orientation(flat_drawing);
        self.needs_fit = true;
    }

    fn open_dialog(&mut self) {
        let mut dialog = rfd::FileDialog::new()
            .add_filter(
                "CAD models and graphics",
                &[
                    "stl", "STL", "3mf", "3MF", "obj", "OBJ", "3ds", "3DS", "3dm", "3DM", "amf",
                    "AMF", "brep", "BREP", "Brep", "brp", "BRP", "Brp", "cgm", "CGM", "dae", "DAE",
                    "dwg", "DWG", "Dwg", "dxf", "DXF", "f3d", "F3D", "f3z", "F3Z", "fbx", "FBX",
                    "fcstd", "FCStd", "Fcstd", "FCSTD", "glb", "GLB", "Glb", "gltf", "GLTF",
                    "Gltf", "iam", "IAM", "Iam", "igs", "IGS", "Igs", "iges", "IGES", "Iges",
                    "ipt", "IPT", "Ipt", "jt", "JT", "Jt", "off", "OFF", "Off", "ply", "PLY",
                    "Ply", "sat", "SAT", "Sat", "sab", "SAB", "Sab", "scad", "SCAD", "Scad", "skp",
                    "SKP", "Skp", "sldasm", "SLDASM", "SldAsm", "Sldasm", "sldprt", "SLDPRT",
                    "SldPrt", "Sldprt", "par", "PAR", "Par", "psm", "PSM", "Psm", "step", "STEP",
                    "Step", "stp", "STP", "Stp", "svg", "SVG", "Svg", "svgz", "SVGZ", "usdc",
                    "USDC", "Usdc", "usd", "USD", "Usd", "usdz", "USDZ", "Usdz", "wrl", "WRL",
                    "Wrl", "wrz", "WRZ", "Wrz", "x3d", "X3D", "x3dv", "X3DV", "x3dz", "X3DZ",
                    "x_t", "X_T", "x_b", "X_B",
                ],
            )
            .add_filter("All files", &["*"])
            .add_filter("STL", &["stl", "STL"])
            .add_filter("3MF", &["3mf", "3MF"])
            .add_filter("OBJ", &["obj", "OBJ"])
            .add_filter("3DS", &["3ds", "3DS"])
            .add_filter("3DM", &["3dm", "3DM"])
            .add_filter("AMF", &["amf", "AMF"])
            .add_filter("BREP", &["brep", "BREP", "Brep", "brp", "BRP", "Brp"])
            .add_filter("CGM", &["cgm", "CGM"])
            .add_filter("DAE", &["dae", "DAE"])
            .add_filter("DWG", &["dwg", "DWG", "Dwg"])
            .add_filter("DXF", &["dxf", "DXF"])
            .add_filter("F3D, F3Z", &["f3d", "F3D", "f3z", "F3Z"])
            .add_filter("FBX", &["fbx", "FBX"])
            .add_filter("FCStd", &["fcstd", "FCStd", "Fcstd", "FCSTD"])
            .add_filter("GLB", &["glb", "GLB", "Glb"])
            .add_filter("GLTF", &["gltf", "GLTF", "Gltf"])
            .add_filter("IAM", &["iam", "IAM", "Iam"])
            .add_filter("IGES", &["igs", "IGS", "Igs", "iges", "IGES", "Iges"])
            .add_filter("IPT", &["ipt", "IPT", "Ipt"])
            .add_filter("JT", &["jt", "JT", "Jt"])
            .add_filter("OFF", &["off", "OFF", "Off"])
            .add_filter("PLY", &["ply", "PLY", "Ply"])
            .add_filter("SAT", &["sat", "SAT", "Sat", "sab", "SAB", "Sab"])
            .add_filter("SCAD", &["scad", "SCAD", "Scad"])
            .add_filter("SKP", &["skp", "SKP", "Skp"])
            .add_filter("SLDASM", &["sldasm", "SLDASM", "SldAsm", "Sldasm"])
            .add_filter("SLDPRT", &["sldprt", "SLDPRT", "SldPrt", "Sldprt"])
            .add_filter("PAR, PSM", &["par", "PAR", "Par", "psm", "PSM", "Psm"])
            .add_filter("STEP", &["step", "STEP", "Step", "stp", "STP", "Stp"])
            .add_filter("SVG", &["svg", "SVG", "Svg", "svgz", "SVGZ"])
            .add_filter("USDC", &["usdc", "USDC", "Usdc", "usd", "USD", "Usd"])
            .add_filter("USDZ", &["usdz", "USDZ", "Usdz"])
            .add_filter("VRML", &["wrl", "WRL", "Wrl", "wrz", "WRZ", "Wrz"])
            .add_filter("X3D", &["x3d", "X3D", "x3dv", "X3DV", "x3dz", "X3DZ"])
            .add_filter("X_T", &["x_t", "X_T", "x_b", "X_B"]);

        if self.remember_last_folder {
            if let Some(folder) = &self.last_opened_folder {
                if folder.is_dir() {
                    dialog = dialog.set_directory(folder);
                }
            }
        }
        if let Some(path) = dialog.pick_file() {
            self.open_path(&path);
        }
    }

    fn open_path(&mut self, path: &Path) {
        let absolute = absolute_path(path);
        self.status = format!("Loading {}…", file_name(path));
        self.loading = Some(Loading::start(absolute, &self.ctx));
    }

    /// Shows the file that was being read, if it is ready.
    fn finish_loading(&mut self) {
        let Some(result) = self.loading.as_ref().and_then(Loading::poll) else {
            return;
        };
        let Some(Loading { path: absolute, .. }) = self.loading.take() else {
            return;
        };
        match result {
            Ok(loaded) => {
                let reloaded = self
                    .document
                    .as_ref()
                    .is_some_and(|doc| doc.path == absolute);
                self.flipped &= reloaded;
                let mesh = loaded.mesh.clone();
                let size = mesh.bounds.size();
                let name = file_name(&absolute);
                let objects = if loaded.format == ModelFormat::ThreeMf && loaded.object_count > 1 {
                    format!(", {} objects", loaded.object_count)
                } else {
                    String::new()
                };
                let lines = match mesh.line_index_count / 2 {
                    0 => String::new(),
                    count => format!("{count} lines, "),
                };
                // Drawing units of DWG files are not converted.
                let unit = if loaded.format == ModelFormat::Dwg {
                    "units"
                } else {
                    "mm"
                };
                self.status = format!(
                    "Loaded {name} ({}{objects}) — {} triangles, {lines}{} vertices, {:.2} × {:.2} × {:.2} {unit}",
                    loaded.format.label(),
                    mesh.model_triangle_count,
                    mesh.model_vertex_count,
                    size.x,
                    size.y,
                    size.z
                );
                if let Some(warning) = &loaded.warning {
                    self.status.push_str(" — Warning: ");
                    self.status.push_str(warning);
                }
                self.add_recent_file(&absolute);
                self.note_opened_path(&absolute);
                self.document = Some(LoadedDocument {
                    path: absolute,
                    loaded,
                });
                self.reset_view();
            }
            Err(error) => {
                self.status = format!("Failed to open {}: {error}", absolute.display());
            }
        }
    }

    fn reload_current(&mut self) {
        if let Some(path) = self.document.as_ref().map(|doc| doc.path.clone()) {
            self.open_path(&path);
        }
    }

    fn show_license_windows(&mut self, ctx: &egui::Context) {
        let mut list_open = self.show_license_list;
        let mut selected = None;

        if list_open {
            egui::Window::new("Third-Party Library Licenses")
                .open(&mut list_open)
                .collapsible(false)
                .resizable(true)
                .default_size([520.0, 520.0])
                .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.label(
                        "Third-party libraries used by this app are listed below.\n\
                         Select a library to read its license.",
                    );
                    ui.add_space(6.0);
                    ui.separator();
                    egui::ScrollArea::vertical()
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            for (index, (name, _)) in LICENSE_ENTRIES.iter().enumerate() {
                                if ui.button(*name).clicked() {
                                    selected = Some(index);
                                }
                            }
                        });
                });

            self.show_license_list = list_open && selected.is_none();
            if let Some(index) = selected {
                self.selected_license = Some(index);
            }
        }

        let mut detail_open = self.selected_license.is_some();
        let mut close_detail = false;

        if let Some(index) = self.selected_license {
            let (name, text_index) = LICENSE_ENTRIES[index];
            let text = LICENSE_TEXTS[text_index];

            egui::Window::new(format!("License for {name}"))
                .open(&mut detail_open)
                .collapsible(false)
                .resizable(true)
                .default_size([760.0, 620.0])
                .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.horizontal(|ui| {
                        ui.heading(name);
                        if ui.button("Close").clicked() {
                            close_detail = true;
                        }
                    });
                    ui.add_space(6.0);
                    ui.separator();
                    egui::ScrollArea::vertical()
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            ui.monospace(text);
                        });
                });

            if !detail_open || close_detail {
                self.selected_license = None;
                self.show_license_list = true;
            }
        }
    }
}

impl eframe::App for CadViewerApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.finish_loading();
        let mut open = false;
        let mut reload = false;
        let mut reset_view = false;
        let mut toggle_wireframe = false;
        let mut toggle_shading = false;
        let mut toggle_grid = false;
        let mut toggle_flip = false;

        ctx.input(|i| {
            if i.modifiers.command && i.key_pressed(egui::Key::O) {
                open = true;
            }
            if i.modifiers.command && i.key_pressed(egui::Key::R) {
                reload = true;
            }
            if i.key_pressed(egui::Key::Home) {
                reset_view = true;
            }
            if !i.modifiers.command && !i.modifiers.alt && i.key_pressed(egui::Key::W) {
                toggle_wireframe = true;
            }
            if !i.modifiers.command && !i.modifiers.alt && i.key_pressed(egui::Key::S) {
                toggle_shading = true;
            }
            if !i.modifiers.command && !i.modifiers.alt && i.key_pressed(egui::Key::G) {
                toggle_grid = true;
            }
            if !i.modifiers.command && !i.modifiers.alt && i.key_pressed(egui::Key::F) {
                toggle_flip = true;
            }
        });

        let dropped_path = ctx.input(|i| {
            i.raw.dropped_files.iter().find_map(|file| {
                let path = file.path();
                if path.as_os_str().is_empty() {
                    None
                } else {
                    Some(path.to_path_buf())
                }
            })
        });

        if open {
            self.open_dialog();
        }
        if reload {
            self.reload_current();
        }
        if reset_view {
            self.reset_view();
        }
        if toggle_wireframe {
            self.wireframe = !self.wireframe;
        }
        let graphics = self.shows_graphics();
        if toggle_shading && !graphics {
            self.shading = !self.shading;
        }
        if toggle_grid && !graphics {
            self.show_grid = !self.show_grid;
        }
        if toggle_flip {
            self.flipped = !self.flipped;
        }
        if let Some(path) = dropped_path {
            self.open_path(&path);
        }

        egui::Panel::top("menu_bar").show(ui, |ui| {
            egui::MenuBar::new().ui(ui, |ui| {
                ui.menu_button("File", |ui| {
                    if ui.button("Open CAD…").clicked() {
                        self.open_dialog();
                        ui.close();
                    }
                    let recent_files = self.recent_files.clone();
                    let labels = recent_files
                        .iter()
                        .map(|path| recent_file_label(path))
                        .collect::<Vec<_>>();
                    let mut selected_path = None;
                    let mut clear_recent = false;
                    ui.menu_button("Open Recent", |ui| {
                        let menu_width = recent_files_menu_width(ui, &labels);
                        ui.set_width_range(menu_width..=menu_width);
                        let text_max_width =
                            (menu_width - ui.spacing().button_padding.x * 2.0 - 12.0).max(48.0);
                        if recent_files.is_empty() {
                            ui.label("No recent files");
                        } else {
                            for (index, path) in recent_files.iter().enumerate() {
                                let label = truncate_to_width(ui, &labels[index], text_max_width);
                                if ui
                                    .button(label)
                                    .on_hover_text(path.display().to_string())
                                    .clicked()
                                {
                                    selected_path = Some(path.clone());
                                }
                            }
                            ui.separator();
                            if ui.button("Clear List").clicked() {
                                clear_recent = true;
                            }
                        }
                    });
                    if let Some(path) = selected_path {
                        self.open_path(&path);
                        ui.close();
                    }
                    if clear_recent {
                        self.recent_files.clear();
                        ui.close();
                    }
                    ui.separator();
                    if ui
                        .add_enabled(self.document.is_some(), egui::Button::new("Reload"))
                        .clicked()
                    {
                        self.reload_current();
                        ui.close();
                    }
                    ui.separator();
                    if ui.button("Settings").clicked() {
                        self.show_settings = true;
                        ui.close();
                    }
                    ui.separator();
                    if ui.button("Exit").clicked() {
                        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                        ui.close();
                    }
                });

                ui.menu_button("View", |ui| {
                    ui.checkbox(&mut self.wireframe, "Wireframe");
                    model_checkbox(ui, graphics, &mut self.shading, "Shading");
                    model_checkbox(ui, graphics, &mut self.show_grid, "Show grid");
                    ui.checkbox(&mut self.flipped, "Flip upside down");
                    model_checkbox(
                        ui,
                        graphics,
                        &mut self.camera.orthographic,
                        "Orthographic projection",
                    );
                    ui.separator();
                    if ui.button("Reset view (Home)").clicked() {
                        self.reset_view();
                        ui.close();
                    }
                });

                ui.menu_button("Help", |ui| {
                    if ui.button("Third-Party Licenses").clicked() {
                        if self.selected_license.is_some() {
                            self.status =
                                "Close the license details before opening the license list."
                                    .to_owned();
                        } else {
                            self.show_license_list = true;
                        }
                        ui.close();
                    }
                    ui.separator();
                    if ui.button("About").clicked() {
                        self.show_about = true;
                        ui.close();
                    }
                });
            });
        });

        egui::Panel::top("toolbar").show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                if ui.button("Open…").clicked() {
                    self.open_dialog();
                }
                ui.separator();

                let has_doc = self.document.is_some();
                if ui
                    .add_enabled(has_doc, egui::Button::new("Reset view"))
                    .on_hover_text("Frame the model and reset orientation (Home)")
                    .clicked()
                {
                    self.reset_view();
                }

                ui.separator();

                if ui
                    .selectable_label(self.wireframe, "Wireframe")
                    .on_hover_text("Toggle triangle wireframe (W)")
                    .clicked()
                {
                    self.wireframe = !self.wireframe;
                }
                model_button(
                    ui,
                    graphics,
                    &mut self.shading,
                    "Shading",
                    "Toggle light and shadow on surfaces (S)",
                );
                model_button(
                    ui,
                    graphics,
                    &mut self.show_grid,
                    "Grid",
                    "Toggle ground grid (G)",
                );
                if ui
                    .selectable_label(self.flipped, "Flip")
                    .on_hover_text("Turn the model upside down (F)")
                    .clicked()
                {
                    self.flipped = !self.flipped;
                }
                model_button(
                    ui,
                    graphics,
                    &mut self.camera.orthographic,
                    "Orthographic",
                    "Toggle orthographic projection",
                );
            });
        });

        egui::Panel::bottom("status").show(ui, |ui| {
            ui.horizontal(|ui| {
                if self.loading.is_some() {
                    ui.spinner();
                }
                ui.label(&self.status);
            });
        });

        egui::CentralPanel::default().show(ui, |ui| {
            let Some(document) = &self.document else {
                if self.loading.is_some() {
                    return;
                }
                ui.centered_and_justified(|ui| {
                    ui.label(
                        "Open an STL, 3MF, OBJ, 3DS, 3DM, AMF, BREP, CGM, DAE, DWG, DXF, F3D, F3Z, FBX, FCStd, GLB, GLTF, IAM, IGES, IPT, JT, OFF, PLY, SAT, SCAD, SKP, SLDASM, SLDPRT, PAR, PSM, STEP, SVG, USDC, USDZ, VRML, X3D, or X_T model.\n\n\
                         Use File → Open… (Ctrl/Cmd+O), pass a path as the first argument, \
                         or drop a file onto this window.",
                    );
                });
                return;
            };

            let renderer_error = self
                .renderer
                .lock()
                .map(|renderer| renderer.error().map(str::to_owned))
                .unwrap_or(None);
            if let Some(error) = renderer_error {
                ui.centered_and_justified(|ui| {
                    ui.colored_label(
                        ui.visuals().error_fg_color,
                        format!("OpenGL renderer unavailable: {error}"),
                    );
                });
                return;
            }

            let mesh = document.loaded.mesh.clone();
            let bounds = mesh.bounds;
            let light = mesh.background.is_some_and(render::is_light);
            let available = ui.available_size();
            let (rect, response) = ui.allocate_exact_size(available, egui::Sense::click_and_drag());
            let aspect = rect.width().max(1.0) / rect.height().max(1.0);

            if response.dragged_by(egui::PointerButton::Primary) {
                let delta = response.drag_delta();
                self.camera.orbit(delta.x, delta.y);
            }
            if response.dragged_by(egui::PointerButton::Secondary)
                || response.dragged_by(egui::PointerButton::Middle)
            {
                let delta = response.drag_delta();
                self.camera.pan(delta.x, delta.y, rect.height());
            }
            if response.hovered() {
                let (scroll, zoom_delta) = ctx.input(|i| (i.smooth_scroll_delta.y, i.zoom_delta()));
                if scroll != 0.0 {
                    self.camera.zoom_factor((scroll * 0.0015).exp());
                }
                if (zoom_delta - 1.0).abs() > 0.001 {
                    self.camera.zoom_factor(zoom_delta);
                }
            }
            if response.double_clicked() {
                self.camera.reset_orientation(mesh.is_flat_drawing());
                self.needs_fit = true;
            }
            if self.needs_fit {
                self.camera.fit(bounds, aspect);
                self.needs_fit = false;
            }

            if response.dragged() {
                ctx.set_cursor_icon(egui::CursorIcon::Grabbing);
            } else if response.hovered() {
                ctx.set_cursor_icon(egui::CursorIcon::Grab);
            }

            let mut camera = self.camera;
            camera.orthographic &= !graphics;
            let params = FrameParams {
                mesh: Some(mesh),
                view_proj: camera.view_projection(aspect),
                camera_pos: self.camera.eye(),
                wireframe: self.wireframe,
                shading: self.shading && !graphics,
                flipped: self.flipped,
                show_grid: self.show_grid && !graphics,
            };
            let renderer = Arc::clone(&self.renderer);
            let callback = egui::PaintCallback {
                rect,
                callback: Arc::new(eframe::egui_glow::CallbackFn::new(move |info, painter| {
                    let gl = painter.gl();
                    let mut renderer = renderer
                        .lock()
                        .unwrap_or_else(|poisoned| poisoned.into_inner());
                    renderer.paint(gl.as_ref(), info, &params);
                })),
            };
            if ui.is_rect_visible(rect) {
                ui.painter().add(callback);
            }

            let hovering_files = ctx.input(|i| !i.raw.hovered_files.is_empty());
            if hovering_files {
                ui.painter().text(
                    rect.center(),
                    egui::Align2::CENTER_CENTER,
                    "Drop to open",
                    egui::FontId::proportional(24.0),
                    if light {
                        egui::Color32::BLACK
                    } else {
                        egui::Color32::WHITE
                    },
                );
            }
        });

        if let Some(loading) = &self.loading {
            egui::Area::new(egui::Id::unique("loading"))
                .order(egui::Order::Foreground)
                .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
                .interactable(false)
                .show(&ctx, |ui| {
                    // The area would otherwise wrap the file name.
                    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                    let max_width = (ctx.content_rect().width() - 160.0).max(120.0);
                    let name = file_name(&loading.path);
                    let label = truncate_to_width(ui, &format!("Loading {name}"), max_width);
                    let frame = egui::Frame::popup(ui.style()).inner_margin(16.0);
                    frame.show(ui, |ui| {
                        ui.set_min_width(260.0);
                        ui.horizontal(|ui| {
                            ui.add(egui::Spinner::new().size(28.0));
                            ui.vertical(|ui| {
                                ui.strong(label);
                                ui.label(format!("{} s", loading.started.elapsed().as_secs()));
                            });
                        });
                    });
                });
        }

        if self.show_about {
            let mut ok_clicked = false;
            egui::Window::new("About")
                .open(&mut self.show_about)
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
                .show(&ctx, |ui| {
                    ui.vertical_centered(|ui| {
                        ui.heading("CAD Viewer");
                        ui.label(format!("Version {}", env!("CARGO_PKG_VERSION")));
                        ui.add_space(8.0);
                        ui.label("Simple CAD viewer supporting:");
                        ui.label("STL - 3D Systems");
                        ui.label("3MF - 3MF Consortium");
                        ui.label("OBJ - Wavefront Technologies");
                        ui.label("OFF - Geomview (The Geometry Center)");
                        ui.label("3DS - Autodesk 3D Studio");
                        ui.label("3DM - Rhinoceros 3D (Robert McNeel & Associates)");
                        ui.label("AMF - ASTM International");
                        ui.label("BREP - Open CASCADE");
                        ui.label("DAE - Khronos Group");
                        ui.label("DWG - Autodesk AutoCAD");
                        ui.label("DXF - Autodesk");
                        ui.label("F3D, F3Z - Autodesk Fusion 360");
                        ui.label("FBX - Kaydara (Autodesk)");
                        ui.label("FCStd - FreeCAD");
                        ui.label("GLB - Khronos Group");
                        ui.label("GLTF - Khronos Group");
                        ui.label("IAM, IPT - Autodesk Inventor");
                        ui.label("JT - Siemens JT");
                        ui.label("IGES - ANSI");
                        ui.label("PLY - Stanford University");
                        ui.label("SAT - Spatial (ACIS)");
                        ui.label("SCAD - OpenSCAD");
                        ui.label("SKP - Trimble SketchUp");
                        ui.label("SLDASM, SLDPRT - Dassault SOLIDWORKS");
                        ui.label("PAR, PSM - Siemens Solid Edge");
                        ui.label("STEP - ISO 10303");
                        ui.label("USDC - Pixar");
                        ui.label("USDZ - Pixar and Apple");
                        ui.label("VRML - Web3D Consortium");
                        ui.label("X3D - Web3D Consortium");
                        ui.label("X_T - Siemens Parasolid");
                        ui.add_space(8.0);
                        ui.label("Vector graphics:");
                        ui.label("CGM - ISO (Computer Graphics Metafile)");
                        ui.label("SVG - W3C (Scalable Vector Graphics)");
                        ui.add_space(8.0);
                        ui.label("App is written by OpenCode and Claude, driven by Piotr");
                        ui.add_space(12.0);
                    });
                    if ui.button("OK").clicked() {
                        ok_clicked = true;
                    }
                });
            if ok_clicked {
                self.show_about = false;
            }
        }

        if self.show_settings {
            let mut limit = self.recent_files_limit;
            let mut remember_last_folder = self.remember_last_folder;
            let mut close_clicked = false;
            egui::Window::new("Settings")
                .open(&mut self.show_settings)
                .collapsible(false)
                .resizable(false)
                .default_size([420.0, 250.0])
                .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
                .show(&ctx, |ui| {
                    ui.heading("Recent files");
                    ui.add_space(8.0);
                    ui.label("Number of recent files to remember:");
                    ui.add(egui::Slider::new(&mut limit, 0..=MAX_RECENT_FILES_LIMIT));
                    ui.label("Set to 0 to disable the recent files list.");
                    ui.add_space(12.0);
                    ui.separator();
                    ui.heading("File dialog");
                    ui.add_space(8.0);
                    ui.checkbox(&mut remember_last_folder, "Remember last opened folder");
                    ui.label("Start each file dialog in the folder of the last file you opened.");
                    ui.add_space(12.0);
                    ui.separator();
                    if ui.button("Close").clicked() {
                        close_clicked = true;
                    }
                });
            if limit != self.recent_files_limit {
                self.set_recent_files_limit(limit);
            }
            if remember_last_folder != self.remember_last_folder {
                self.set_remember_last_folder(remember_last_folder);
            }
            if close_clicked {
                self.show_settings = false;
            }
        }

        self.show_license_windows(&ctx);
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        storage.set_string(RECENT_FILES_KEY, encode_recent_files(&self.recent_files));
        storage.set_string(RECENT_FILES_LIMIT_KEY, self.recent_files_limit.to_string());
        storage.set_string(
            REMEMBER_LAST_FOLDER_KEY,
            self.remember_last_folder.to_string(),
        );
        storage.set_string(
            LAST_OPENED_FOLDER_KEY,
            self.last_opened_folder
                .as_ref()
                .map(|folder| encode_os_string(folder.as_os_str()))
                .unwrap_or_default(),
        );
        storage.set_string(WIREFRAME_KEY, self.wireframe.to_string());
        storage.set_string(SHADING_KEY, self.shading.to_string());
        storage.set_string(SHOW_GRID_KEY, self.show_grid.to_string());
        storage.set_string(ORTHOGRAPHIC_KEY, self.camera.orthographic.to_string());
    }

    fn on_exit(&mut self, gl: Option<&glow::Context>) {
        if let Some(gl) = gl {
            let mut renderer = self
                .renderer
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            renderer.destroy(gl);
        }
    }
}

fn file_name(path: &Path) -> String {
    path.file_name().map_or_else(
        || path.display().to_string(),
        |name| name.to_string_lossy().into_owned(),
    )
}

fn absolute_path(path: &Path) -> PathBuf {
    if let Ok(canonical) = path.canonicalize() {
        return canonical;
    }
    if path.is_absolute() {
        return path.to_path_buf();
    }
    std::env::current_dir()
        .map(|dir| dir.join(path))
        .unwrap_or_else(|_| path.to_path_buf())
}

fn encode_recent_files(paths: &[PathBuf]) -> String {
    paths
        .iter()
        .map(|path| encode_os_string(path.as_os_str()))
        .collect::<Vec<_>>()
        .join("\n")
}

fn decode_recent_files(value: &str, limit: usize) -> Vec<PathBuf> {
    value
        .lines()
        .filter_map(|line| decode_os_string(line).map(PathBuf::from))
        .take(clamp_recent_files_limit(limit))
        .collect()
}

fn decode_path(value: &str) -> Option<PathBuf> {
    decode_os_string(value).map(PathBuf::from)
}

fn clamp_recent_files_limit(limit: usize) -> usize {
    limit.min(MAX_RECENT_FILES_LIMIT)
}

fn recent_file_label(path: &Path) -> String {
    path.file_name()
        .map(|name| name.to_string_lossy().into_owned())
        .unwrap_or_else(|| path.display().to_string())
}

fn recent_files_menu_width(ui: &egui::Ui, labels: &[String]) -> f32 {
    let mut max_width = text_width(ui, "No recent files").max(text_width(ui, "Clear List"));
    for label in labels {
        max_width = max_width.max(text_width(ui, label));
    }
    let padding = ui.spacing().button_padding.x * 2.0 + 16.0;
    (max_width + padding).clamp(MIN_RECENT_FILES_MENU_WIDTH, MAX_RECENT_FILES_MENU_WIDTH)
}

fn text_width(ui: &egui::Ui, text: &str) -> f32 {
    let job = egui::text::LayoutJob::simple_singleline(
        text.to_owned(),
        egui::TextStyle::Button.resolve(ui.style()),
        egui::Color32::WHITE,
    );
    ui.ctx()
        .fonts_mut(|fonts| fonts.layout_job(job))
        .rect
        .width()
}

const MODELS_ONLY: &str = "Not available for vector graphics";

/// A checkbox for a setting that is off while graphics are shown.
fn model_checkbox(ui: &mut egui::Ui, graphics: bool, setting: &mut bool, label: &str) {
    let mut shown = *setting && !graphics;
    let checkbox = ui
        .add_enabled(!graphics, egui::Checkbox::new(&mut shown, label))
        .on_disabled_hover_text(MODELS_ONLY);
    if checkbox.changed() {
        *setting = shown;
    }
}

/// Like `model_checkbox`, but for the toolbar.
fn model_button(ui: &mut egui::Ui, graphics: bool, setting: &mut bool, label: &str, hint: &str) {
    let button = egui::Button::selectable(*setting && !graphics, label);
    let button = ui
        .add_enabled(!graphics, button)
        .on_hover_text(hint)
        .on_disabled_hover_text(MODELS_ONLY);
    if button.clicked() {
        *setting = !*setting;
    }
}

fn truncate_to_width(ui: &egui::Ui, text: &str, max_width: f32) -> String {
    let text: String = text.chars().take(MAX_RECENT_FILE_LABEL_CHARS).collect();
    if text_width(ui, &text) <= max_width {
        return text;
    }
    let mut truncated = String::new();
    for ch in text.chars() {
        let candidate = format!("{truncated}{ch}…");
        if text_width(ui, &candidate) > max_width {
            break;
        }
        truncated.push(ch);
    }
    format!("{truncated}…")
}

fn encode_hex(bytes: &[u8]) -> String {
    let mut encoded = String::with_capacity(bytes.len() * 2);
    for byte in bytes {
        encoded.push(char::from_digit((byte >> 4) as u32, 16).unwrap_or('0'));
        encoded.push(char::from_digit((byte & 0x0f) as u32, 16).unwrap_or('0'));
    }
    encoded
}

fn decode_hex(value: &str) -> Option<Vec<u8>> {
    let bytes = value.as_bytes();
    if !bytes.len().is_multiple_of(2) {
        return None;
    }
    let mut decoded = Vec::with_capacity(bytes.len() / 2);
    for pair in bytes.as_chunks::<2>().0 {
        let high = (pair[0] as char).to_digit(16)?;
        let low = (pair[1] as char).to_digit(16)?;
        decoded.push(((high << 4) | low) as u8);
    }
    Some(decoded)
}

#[cfg(unix)]
fn encode_os_string(value: &OsStr) -> String {
    use std::os::unix::ffi::OsStrExt;
    encode_hex(value.as_bytes())
}

#[cfg(unix)]
fn decode_os_string(value: &str) -> Option<OsString> {
    use std::os::unix::ffi::OsStringExt;
    let bytes = decode_hex(value)?;
    if bytes.is_empty() {
        None
    } else {
        Some(OsString::from_vec(bytes))
    }
}

#[cfg(windows)]
fn encode_os_string(value: &OsStr) -> String {
    use std::os::windows::ffi::OsStrExt;
    let mut encoded = String::new();
    for unit in value.encode_wide() {
        for shift in [12, 8, 4, 0] {
            encoded.push(char::from_digit(((unit >> shift) & 0x0f) as u32, 16).unwrap_or('0'));
        }
    }
    encoded
}

#[cfg(windows)]
fn decode_os_string(value: &str) -> Option<OsString> {
    use std::os::windows::ffi::OsStringExt;
    if value.len() % 4 != 0 {
        return None;
    }
    let mut units = Vec::with_capacity(value.len() / 4);
    for chunk in value.as_bytes().chunks_exact(4) {
        let mut unit = 0u16;
        for byte in chunk {
            let digit = (*byte as char).to_digit(16)? as u16;
            unit = (unit << 4) | digit;
        }
        units.push(unit);
    }
    if units.is_empty() {
        None
    } else {
        Some(OsString::from_wide(&units))
    }
}

#[cfg(not(any(unix, windows)))]
fn encode_os_string(value: &OsStr) -> String {
    encode_hex(value.to_string_lossy().as_bytes())
}

#[cfg(not(any(unix, windows)))]
fn decode_os_string(value: &str) -> Option<OsString> {
    String::from_utf8(decode_hex(value)?)
        .ok()
        .map(OsString::from)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn locks_model_settings_for_graphics() {
        let click = |graphics: bool, setting: &mut bool| {
            let ctx = egui::Context::default();
            let mut center = egui::Pos2::ZERO;
            for pressed in [None, Some(true), Some(false)] {
                let mut input = egui::RawInput::default();
                if let Some(pressed) = pressed {
                    input.events = vec![
                        egui::Event::PointerMoved(center),
                        egui::Event::PointerButton {
                            pos: center,
                            button: egui::PointerButton::Primary,
                            pressed,
                            modifiers: egui::Modifiers::default(),
                        },
                    ];
                }
                let mut output = ctx.run_ui(input, |ui| {
                    let start = ui.cursor().min;
                    model_button(ui, graphics, setting, "Grid", "");
                    center = start + egui::vec2(10.0, 8.0);
                });
                output.textures_delta.clear();
            }
        };
        for saved in [true, false] {
            let mut setting = saved;
            click(true, &mut setting);
            assert_eq!(setting, saved);
            click(false, &mut setting);
            assert_eq!(setting, !saved);
        }
    }

    #[test]
    fn loads_files_in_the_background() {
        let load = |path: &str| {
            let loading = Loading::start(PathBuf::from(path), &egui::Context::default());
            loop {
                if let Some(result) = loading.poll() {
                    return result;
                }
                std::thread::yield_now();
            }
        };
        let loaded = load("tests/fixtures/example.f3z").unwrap();
        assert_eq!(loaded.format, ModelFormat::F3z);
        assert!(load("tests/fixtures/missing.f3z").is_err());
    }

    #[test]
    fn reports_a_loader_that_stopped() {
        let (sender, result) = mpsc::channel();
        let loading = Loading {
            path: PathBuf::new(),
            started: Instant::now(),
            result,
        };
        assert!(loading.poll().is_none());
        drop(sender);
        assert!(loading.poll().unwrap().is_err());
    }
}
