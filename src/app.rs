//! Main `KSE Aero` application state, desktop menu bar + toolbar,
//! non-blocking file dialogs, `catch_unwind`-guarded background solver, 3D cross-section
//! slicer, `BORDER` palette editor, mesh duplicate-node inspector, and multi-object transforms.

use std::fs;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Instant;

use eframe::egui::{
    self, Align, Color32, CornerRadius, Layout, Pos2, Rect, RichText, Sense, Stroke, Vec2,
};
use eframe::egui_glow;
use pansym98::geometry::build_aircraft_mesh;
use pansym98::model::{FlightRegime, PansymInput, RegimeSolution, Strip, ViscousMode};
use pansym98::output::dxf::{write_dxf_file, write_geo_file};
use pansym98::output::report::{write_ou_file, write_res_file};
use pansym98::solver::{solve_all_regimes_with_options, SolveOptions};

use crate::airfoil_studio::{
    format_uiuc_airfoil_dat, parse_uiuc_airfoil_dat, show_airfoil_studio_tab, AirfoilStudioState,
};
use crate::analysis::{
    compute_section_cut, run_mesh_diagnostics, MeshDiagnosticsReport, SectionAxis,
    SectionCutResult, SectionSlicerConfig,
};
use crate::atmosphere::{
    build_streamline_band_for_mesh, IsaFlightCondition, StreamlineRakePreset,
};
use crate::camera::{normalize3, sub3, CameraPreset, OrbitCamera};
use crate::chart_png::export_2d_chart_png;
use crate::colormap::{parse_visual_cfg_str, ColormapConfig, PaletteKind};
use crate::dialogs::{
    copy_text_to_clipboard, DialogIntent, DialogOutcome, DialogSelection, FileDialogService,
};
use crate::export_excel::{
    export_polar_csv, export_xlsx_with_structural, format_polar_tsv, format_strip_loads_tsv,
    total_drag_and_ld,
};
use crate::geometry_studio::{
    create_parametric_wing_in_str, show_geometry_studio_tab, GeometryStudioState,
};
use crate::icon::{BrandTextures, ABOUT_ICON_PT, CARD_ICON_PT, TOOLBAR_ICON_PT};
use crate::io_legacy::{
    decode_text_smart, write_scalar_geo_file, DocumentSource, OverlayObject, ScalarField,
    StudioDocument, SurfaceSideFilter, Transform3D,
};
use crate::mechanization::{
    apply_mechanization, default_main_wing_id, list_mechanizable_wings, serialize_input_to_in_str,
    ControlDeviceKind, ControlSurfaceConfig,
};
use crate::plots::{
    show_plots_comparison_bar, show_plots_panel, show_polar_chart_pane, LocalChartKind,
    PendingChartPng, PlotsState, ResultsTableMode, ResultsViewMode,
};
use crate::renderer::gl_viewport::{FrameCaptureRequest, GlPaintParams, GlViewportRenderer};
use crate::renderer::mesh_gpu::{
    build_scene_buffers_full, compute_mesh_bounds, pick_panel, BuiltScene, PickedPanel,
    SceneSettings,
};
use crate::showcase_deck::FALCON_SHOWCASE_DECK;
use crate::stability::reproject_regimes_for_cg_x;
use crate::structural::{
    compute_wing_structural_loads, format_structural_loads_tsv, resolve_dynamic_pressure_pa,
    write_ansys_pressure_csv, write_binary_stl, StructuralLoadConfig,
};

/// Built-in cambered 3D wing test deck (`NACA 4415`) used by automated unit/integration tests.
#[doc(hidden)]
pub const DEFAULT_DEMO_DECK: &str = "\
KSE Aero Sample - Cambered NACA 4415 3D Wing
suMekRprNchRreGplVreAitRdsGgrFneLlnTprHviS
  1  0  1 -1  7  0  1  0  0  1  0  0  0  1
<Sk   >< Bk  >< Lk  >< Xc  >< Yc  >< Zc  >< rvr >< dp  >< xend>< Smid><dAlfk><Cx0  >
  6.300  0.985  6.400  0.310  0.000  0.000 50.500  1.000 40.000  0.000  0.000  0.000
# Cambered Airfoil NACA 4415
  0  0  1  1  0 18  0  0  0
NE NTE NP IB IK NU IS IM IP
< X%  >
  0.000  1.250  2.500  5.000  7.500 10.000 15.000 20.000 25.000 30.000
 40.000 50.000 60.000 70.000 80.000 90.000 95.000  100.0
< CL% >
  0.000  0.246  0.484  0.938  1.359  1.750  2.438  3.000  3.438  3.750
  4.000  3.889  3.556  3.000  2.222  1.222  0.639  0.000
<+/-Y%>
  0.000  2.367  3.268  4.443  5.250  5.853  6.682  7.172  7.427  7.502
  7.254  6.618  5.704  4.580  3.279  1.810  1.008  0.158
# Main Cambered Wing
 -1  2  0  2-17  1 14  0  0  0  0  0  0  0  0  0  0  0  0
 NE IT IB NS NU II NI UI NL IC IM IP IME ICO NCOE(3) IBO FIN
< NP  >< Xm  >< Ym  >< Zm  ><Ch m >< Fi  >
  1      0.000  0.000  0.000  1.250  2.000

  1      0.420  0.180  3.200  0.720 -1.500
< z%  >
  0.000  0.080  0.160  0.250  0.350  0.450  0.550  0.650  0.740  0.820
  0.880  0.930  0.970  1.000
ANGPEL
  0.    2.25    0.0    0.
KRIGHTS
  1  1  0
Mach   Alf    Beta   Hekr   W1     W2     V8     Reinol
  0.250 -4.000  0.000  0.000  0.500  0.500  0.500  3.750
next
  0.250 -2.000  0.000  0.000  0.500  0.500  0.500  3.750
next
  0.250  0.000  0.000  0.000  0.500  0.500  0.500  3.750
next
  0.250  2.000  0.000  0.000  0.500  0.500  0.500  3.750
next
  0.250  4.000  0.000  0.000  0.500  0.500  0.500  3.750
next
  0.250  6.000  0.000  0.000  0.500  0.500  0.500  3.750
next
  0.250  8.000  0.000  0.000  0.500  0.500  0.500  3.750
";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SolverModeChoice {
    ViscousNative,
    ViscousSmooth,
    Inviscid,
}

impl SolverModeChoice {
    pub fn label(self) -> &'static str {
        match self {
            SolverModeChoice::ViscousNative => "Viscous BLAYER (Native)",
            SolverModeChoice::ViscousSmooth => "Viscous Smooth (Thwaites/Head)",
            SolverModeChoice::Inviscid => "Inviscid (Potential Flow)",
        }
    }

    pub fn to_solve_options(self) -> SolveOptions {
        match self {
            SolverModeChoice::ViscousNative => SolveOptions {
                enable_viscous: true,
                viscous_mode: ViscousMode::NativeBlayer,
            },
            SolverModeChoice::ViscousSmooth => SolveOptions {
                enable_viscous: true,
                viscous_mode: ViscousMode::SmoothIntegral,
            },
            SolverModeChoice::Inviscid => SolveOptions {
                enable_viscous: false,
                viscous_mode: ViscousMode::NativeBlayer,
            },
        }
    }
}

/// Dock tabs in the bottom engineering panel (`6` streamlined workflow tabs).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BottomTab {
    Plots,
    GeometryStudio,
    Mechanization,
    AirfoilStudio,
    RegimesAndPhysics,
    SceneAndInDeck,
}

/// Active sub-view inside the unified `🔬 Scene & .in Deck` bottom dock tab.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SceneDeckSubTab {
    OverlaysAndFilter,
    MeshDiagnostics,
    RawInEditor,
}

/// Independent sweep parameter inside the `🔧 Flight & Physics` multi-axis sweep generator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SweepAxisMode {
    Alpha,
    Beta,
    Mach,
    GroundHeight,
}

impl SweepAxisMode {
    pub const ALL: [SweepAxisMode; 4] = [
        SweepAxisMode::Alpha,
        SweepAxisMode::Beta,
        SweepAxisMode::Mach,
        SweepAxisMode::GroundHeight,
    ];

    pub fn label(self) -> &'static str {
        match self {
            SweepAxisMode::Alpha => "Alpha (α°)",
            SweepAxisMode::Beta => "Sideslip (β°)",
            SweepAxisMode::Mach => "Mach (M)",
            SweepAxisMode::GroundHeight => "Ground H_ekr (m)",
        }
    }
}

/// Interactive ISA atmosphere, multi-axis sweep generator, and 3D streamline settings in `🔧 Flight & Physics`.
#[derive(Debug, Clone)]
pub struct RegimesGuiState {
    pub sweep_axis: SweepAxisMode,
    pub sweep_start: f64,
    pub sweep_end: f64,
    pub sweep_step: f64,
    pub sweep_alpha_deg: f64,
    pub sweep_mach: f64,
    pub sweep_beta_deg: f64,
    pub sweep_ground_height: f64,
    pub sweep_re_millions: f64,
    pub isa_altitude_m: f64,
    pub isa_use_speed_mps: bool,
    pub isa_speed_mps: f64,
    pub streamline_preset: StreamlineRakePreset,
}

impl Default for RegimesGuiState {
    fn default() -> Self {
        Self {
            sweep_axis: SweepAxisMode::Alpha,
            sweep_start: -4.0,
            sweep_end: 10.0,
            sweep_step: 2.0,
            sweep_alpha_deg: 4.0,
            sweep_mach: 0.25,
            sweep_beta_deg: 0.0,
            sweep_ground_height: 0.0,
            sweep_re_millions: 3.5,
            isa_altitude_m: 0.0,
            isa_use_speed_mps: false,
            isa_speed_mps: 85.0,
            streamline_preset: StreamlineRakePreset::WingtipVortex,
        }
    }
}

/// Outcome delivered by a background aerodynamic solver worker thread.
pub struct SolverJobResult {
    pub job_id: u64,
    pub document_revision: u64,
    pub input_revision: u64,
    pub expected_panel_count: usize,
    pub regimes: Result<Vec<RegimeSolution>, String>,
    pub elapsed_ms: u128,
}

/// Automated live-GUI OpenGL self-test & showcase launch configuration (`--self-test-gui` / `--demo`).
#[derive(Debug, Clone)]
pub struct GuiSelfTestConfig {
    pub screenshot_png: PathBuf,
    pub frames_after_ready: u32,
    /// Capture the entire composited `eframe` window (`3D + egui menus/modals`) via `ViewportCommand::Screenshot`.
    pub full_window_capture: bool,
    /// Optional bottom dock tab to open on startup.
    pub initial_tab: Option<BottomTab>,
    /// Optional modal dialog to open for visual verification (`"shortcuts"`, `"border"`, `"about"`, `"userview"`).
    pub initial_modal: Option<String>,
    /// Launch the unified Falcon 3D Winglet UAV flagship showcase immediately on startup.
    pub start_demo: bool,
}

/// Top-level `eframe::App` state for **KSE Aero**.
pub struct KseAeroApp {
    gl_renderer: Option<Arc<Mutex<GlViewportRenderer>>>,
    pub dialogs: FileDialogService,
    pub doc: StudioDocument,
    pub active_regime: usize,
    pub scalar_field: ScalarField,
    pub colormap: ColormapConfig,
    pub scene_settings: SceneSettings,
    pub camera: OrbitCamera,
    pub selected_panel: Option<PickedPanel>,
    pub selected_strip: usize,
    pub solver_mode: SolverModeChoice,

    pub section_slicer: SectionSlicerConfig,
    pub section_cut: SectionCutResult,
    pub diagnostics_tol: f32,
    pub diagnostics_show_markers: bool,
    pub diagnostics_report: Option<MeshDiagnosticsReport>,

    built_scene: BuiltScene,
    scene_dirty: bool,
    gpu_dirty: bool,

    solver_rx: Option<Receiver<SolverJobResult>>,
    solver_started: Option<Instant>,
    pub document_revision: u64,
    pub input_revision: u64,
    pub solved_revision: Option<u64>,
    active_solver_job_id: u64,
    next_solver_job_id: u64,
    pub status_msg: String,
    pub error_banner: Option<String>,

    pub show_bottom_panel: bool,
    pub dock_maximized: bool,
    pub bottom_tab: BottomTab,
    pub editor_buffer: String,
    /// Protects original disk `.in` files from accidental overwrite after GUI/editor modifications (`Ctrl+S` prompts `Save As...` first).
    pub modified_from_disk_source: bool,
    pub plots_state: PlotsState,
    pending_chart_png: Option<PendingChartPng>,
    pending_capture: Option<FrameCaptureRequest>,

    pub airfoil_studio: AirfoilStudioState,
    pub geometry_studio: GeometryStudioState,
    pub regimes_gui: RegimesGuiState,
    pub structural_cfg: StructuralLoadConfig,
    pub scene_sub_tab: SceneDeckSubTab,

    pub show_user_view_window: bool,
    user_view_angles_deg: [f32; 3],
    pub show_border_window: bool,
    pub show_about_window: bool,
    pub show_shortcuts_window: bool,
    new_stop_value: f32,
    new_stop_rgb: [u8; 3],
    brand_textures: BrandTextures,
    last_viewport_aspect: f32,

    /// Interactive 3D high-lift & control-surface builder configuration (`✈ Flaps & Controls`).
    pub mech_config: ControlSurfaceConfig,
    mech_original_input: Option<PansymInput>,
    mech_working_base: Option<PansymInput>,
    pub mech_committed_devices: Vec<String>,
    mech_clean_cruise_cy: Option<f64>,

    self_test: Option<GuiSelfTestConfig>,
    self_test_ready_frames: u32,
}

impl KseAeroApp {
    pub fn new(
        cc: &eframe::CreationContext<'_>,
        initial_file: Option<PathBuf>,
        self_test: Option<GuiSelfTestConfig>,
    ) -> Self {
        let gl_renderer = cc.gl.as_ref().and_then(|gl| {
            GlViewportRenderer::new(gl)
                .ok()
                .map(|r| Arc::new(Mutex::new(r)))
        });
        let mut app = Self::build_core(&cc.egui_ctx, gl_renderer, initial_file, true);
        app.self_test = self_test;
        if let Some(cfg) = app.self_test.clone() {
            if cfg.start_demo && app.doc.is_empty() {
                app.load_falcon_showcase(&cc.egui_ctx);
            }
            if !app.doc.is_empty() {
                app.colormap.show_isolines = true;
                app.diagnostics_show_markers = false;
                app.fit_camera_to_scene();
                app.mark_dirty();
            }
            if let Some(tab) = cfg.initial_tab {
                app.show_bottom_panel = true;
                app.bottom_tab = tab;
            }
            match cfg.initial_modal.as_deref() {
                Some("shortcuts") => app.show_shortcuts_window = true,
                Some("border") => app.show_border_window = true,
                Some("about") => app.show_about_window = true,
                Some("userview") => {
                    app.user_view_angles_deg = app.camera.user_angles_deg();
                    app.show_user_view_window = true;
                }
                _ => {}
            }
            if cfg.frames_after_ready == 0 {
                app.self_test = None;
            }
        }
        app
    }

    /// Construct a headless UI instance for deterministic `egui::Context::run` automated tests.
    pub fn new_headless(
        ctx: &egui::Context,
        initial_file: Option<PathBuf>,
        auto_solve: bool,
    ) -> Self {
        Self::build_core(ctx, None, initial_file, auto_solve)
    }

    fn build_core(
        ctx: &egui::Context,
        gl_renderer: Option<Arc<Mutex<GlViewportRenderer>>>,
        initial_file: Option<PathBuf>,
        auto_solve: bool,
    ) -> Self {
        configure_studio_style(ctx);
        let brand_textures = BrandTextures::load(ctx);
        let mut dialogs = FileDialogService::new();

        let (doc, init_err) = match initial_file {
            Some(ref path) => match StudioDocument::load_file(path) {
                Ok(d) => {
                    dialogs.remember_path(path);
                    (d, None)
                }
                Err(e) => (StudioDocument::empty(), Some(e)),
            },
            None => (StudioDocument::empty(), None),
        };

        let is_empty = doc.is_empty();
        let initial_field = if doc.has_geo_scalars() {
            ScalarField::CustomGeoScalar
        } else {
            ScalarField::Cp
        };
        let editor_buffer = doc.in_text.clone();
        let default_aspect = 1.72_f32;
        let mut camera = OrbitCamera::default();
        let (bmin, bmax) = compute_mesh_bounds(&doc, true);
        if !is_empty {
            camera.fit_bounds_aspect(bmin, bmax, default_aspect);
        }

        let mid_z = 0.5 * (bmin[2].abs() + bmax[2].abs());
        let section_slicer = SectionSlicerConfig {
            coordinate: if is_empty {
                1.0
            } else {
                (mid_z * 0.45).max(0.05)
            },
            ..SectionSlicerConfig::default()
        };

        let status_msg = if is_empty {
            "Ready — open a model (Ctrl+O) or drag & drop .in / .ou / .geo / .dat / .3dr / .3do into the viewport.".into()
        } else {
            "Ready — 3D mesh loaded.".into()
        };

        let initial_strip = select_default_wing_strip(&doc.mesh.strips);
        let initial_parsed = doc.parsed_input.clone();
        let mut mech_config = ControlSurfaceConfig::default();
        if let Some(ref inp) = initial_parsed
            && let Some(main_id) = default_main_wing_id(&list_mechanizable_wings(inp)) {
                mech_config.target_wing_id = main_id;
            }
        let mut app = Self {
            gl_renderer,
            dialogs,
            doc,
            active_regime: 0,
            scalar_field: initial_field,
            colormap: ColormapConfig::default(),
            scene_settings: SceneSettings::default(),
            camera,
            selected_panel: None,
            selected_strip: initial_strip,
            solver_mode: SolverModeChoice::ViscousNative,
            section_slicer,
            section_cut: SectionCutResult::default(),
            diagnostics_tol: 1.0e-4,
            diagnostics_show_markers: true,
            diagnostics_report: None,
            built_scene: BuiltScene::default(),
            scene_dirty: true,
            gpu_dirty: true,
            solver_rx: None,
            solver_started: None,
            document_revision: 1,
            input_revision: 1,
            solved_revision: None,
            active_solver_job_id: 0,
            next_solver_job_id: 1,
            status_msg,
            error_banner: init_err,
            show_bottom_panel: !is_empty,
            dock_maximized: false,
            bottom_tab: BottomTab::Plots,
            editor_buffer,
            modified_from_disk_source: false,
            plots_state: PlotsState::default(),
            pending_chart_png: None,
            pending_capture: None,
            airfoil_studio: AirfoilStudioState::default(),
            geometry_studio: GeometryStudioState::default(),
            regimes_gui: RegimesGuiState::default(),
            structural_cfg: StructuralLoadConfig::default(),
            scene_sub_tab: SceneDeckSubTab::OverlaysAndFilter,
            show_user_view_window: false,
            user_view_angles_deg: [0.0, -134.1, 20.1],
            show_border_window: false,
            show_about_window: false,
            show_shortcuts_window: false,
            new_stop_value: 0.0,
            new_stop_rgb: [255, 255, 255],
            brand_textures,
            last_viewport_aspect: default_aspect,
            mech_config,
            mech_original_input: initial_parsed.clone(),
            mech_working_base: initial_parsed,
            mech_committed_devices: Vec::new(),
            mech_clean_cruise_cy: None,
            self_test: None,
            self_test_ready_frames: 0,
        };

        if auto_solve && app.doc.regimes.is_empty() && app.doc.parsed_input.is_some() {
            app.start_background_solve(ctx.clone());
        } else if !app.doc.regimes.is_empty() {
            app.active_regime = select_cruise_regime_index(&app.doc.regimes);
            app.solved_revision = Some(app.input_revision);
        }

        app
    }

    /// Return the currently active solver job identifier (used to guard against stale async results).
    pub fn active_solver_job_id(&self) -> u64 {
        self.active_solver_job_id
    }

    /// Drop any in-flight solver channel and advance `active_solver_job_id` so older background results are discarded.
    fn invalidate_solver_jobs(&mut self) {
        self.solver_rx = None;
        self.solver_started = None;
        self.active_solver_job_id = self.next_solver_job_id;
        self.next_solver_job_id = self.next_solver_job_id.wrapping_add(1).max(1);
    }

    /// True whenever any floating modal dialog (`In-App File Browser`, `Set User View`, `BORDER Editor`, `Shortcuts`, `About`) is active.
    pub fn has_open_modal(&self) -> bool {
        self.dialogs.in_app_browser.is_open
            || self.show_user_view_window
            || self.show_border_window
            || self.show_about_window
            || self.show_shortcuts_window
    }

    pub fn fit_camera_to_scene(&mut self) {
        let (bmin, bmax) = compute_mesh_bounds(&self.doc, self.scene_settings.mirror_symmetry);
        self.camera
            .fit_bounds_aspect(bmin, bmax, self.last_viewport_aspect);
    }

    /// Close the active document and return cleanly to the empty startup workspace (`Ctrl+W`).
    pub fn close_document(&mut self) {
        self.invalidate_solver_jobs();
        self.document_revision = self.document_revision.wrapping_add(1);
        self.input_revision = self.input_revision.wrapping_add(1);
        self.solved_revision = None;
        self.doc = StudioDocument::empty();
        self.editor_buffer.clear();
        self.active_regime = 0;
        self.selected_panel = None;
        self.selected_strip = 0;
        self.diagnostics_report = None;
        self.section_slicer.enabled = false;
        self.scene_settings.hidden_elements.clear();
        self.mech_original_input = None;
        self.mech_working_base = None;
        self.mech_committed_devices.clear();
        self.mech_clean_cruise_cy = None;
        self.modified_from_disk_source = false;
        self.dock_maximized = false;
        self.show_bottom_panel = false;
        self.error_banner = None;
        self.status_msg =
            "Workspace cleared — open a model (Ctrl+O) or launch the Falcon 3D Aircraft showcase."
                .into();
        self.mark_dirty();
    }

    /// Return the backing disk path of the currently open document, if any.
    pub fn current_document_path(&self) -> Option<PathBuf> {
        match &self.doc.source {
            DocumentSource::InputDeck(Some(p))
            | DocumentSource::LegacyGeo(p)
            | DocumentSource::LegacyOu(p) => Some(p.clone()),
            _ => None,
        }
    }

    /// Reload the active document from disk (`Ctrl+R`).
    pub fn reload_current_file(&mut self, ctx: &egui::Context) {
        if let Some(path) = self.current_document_path() {
            self.load_path(&path, ctx);
        }
    }

    /// Save `.in` deck (`Ctrl+S`). When a disk-loaded `.in` file was modified via GUI tools or
    /// the `.in` editor, prompts for a new filename first (`<stem>_modified.in`) so the original
    /// file is never overwritten by accident.
    pub fn save_in_inplace_or_prompt(&mut self, ctx: &egui::Context) {
        if self.editor_buffer.is_empty() {
            return;
        }
        if let DocumentSource::InputDeck(Some(ref path)) = self.doc.source {
            if self.modified_from_disk_source {
                let stem = self.default_stem();
                let suggested = if stem.ends_with("_modified") {
                    format!("{stem}.in")
                } else {
                    format!("{stem}_modified.in")
                };
                self.status_msg =
                    "Original .in file protected — choose a filename to save your modified model."
                        .into();
                self.dialogs
                    .request_native(DialogIntent::SaveIn, Some(suggested), ctx.clone());
                return;
            }
            match fs::write(path, &self.editor_buffer) {
                Ok(()) => {
                    self.status_msg = format!("Saved .in deck: {}", path.display());
                    self.error_banner = None;
                }
                Err(e) => {
                    self.error_banner = Some(format!("Failed to save .in deck: {e}"));
                }
            }
        } else {
            let stem = self.default_stem();
            self.dialogs
                .request_native(DialogIntent::SaveIn, Some(format!("{stem}.in")), ctx.clone());
        }
    }

    /// Create a fresh parametric 3D cambered wing model from scratch and open `📐 3D Geometry`.
    pub fn new_parametric_wing(&mut self, ctx: &egui::Context) {
        match create_parametric_wing_in_str() {
            Ok(deck) => {
                self.document_revision = self.document_revision.wrapping_add(1);
                self.doc.source = DocumentSource::InputDeck(None);
                self.editor_buffer = deck;
                if self.apply_editor_preview() {
                    self.geometry_studio.selected_wing_id = 1;
                    self.scene_settings.smooth_shading = true;
                    self.scene_settings.lighting = true;
                    self.scene_settings.show_wake = true;
                    self.show_bottom_panel = true;
                    self.bottom_tab = BottomTab::GeometryStudio;
                    self.fit_camera_to_scene();
                    self.mark_dirty();
                    self.start_background_solve(ctx.clone());
                    self.status_msg =
                        "Created new parametric 3D wing — edit planform, add winglets, or deflect flaps live."
                            .into();
                }
            }
            Err(e) => self.error_banner = Some(e),
        }
    }

    /// Shift longitudinal CG `Xc` analytically across all solved regimes in `<0.1 ms` without
    /// re-running the aerodynamic matrix solver, keeping `parsed_input` and `.in` text in sync.
    pub fn apply_live_cg_x_shift(&mut self, delta_xc: f64) {
        if delta_xc.abs() < 1.0e-9 {
            return;
        }
        reproject_regimes_for_cg_x(&mut self.doc.regimes, &self.doc.mesh.ref_dims, delta_xc);
        self.doc.mesh.ref_dims.cg.x += delta_xc;
        if let Some(ref mut inp) = self.doc.parsed_input {
            inp.ref_dims.cg.x = self.doc.mesh.ref_dims.cg.x;
            if let Ok(ser) = serialize_input_to_in_str(inp) {
                self.editor_buffer = ser.clone();
                self.doc.in_text = ser;
            }
            if let Some(ref mut wb) = self.mech_working_base {
                wb.ref_dims.cg.x = inp.ref_dims.cg.x;
            }
            if matches!(self.doc.source, DocumentSource::InputDeck(Some(_))) {
                self.modified_from_disk_source = true;
            }
        }
        self.status_msg = format!(
            "Live CG shift: Xc = {:.3} m (moments & static margin updated analytically without re-solving).",
            self.doc.mesh.ref_dims.cg.x
        );
        self.mark_dirty();
    }

    /// Load the unified flagship **Falcon 3D Winglet UAV** showcase demonstrating all signature
    /// capabilities simultaneously: 5-element aircraft (sculpted fuselage with `ICO` cutout +
    /// supercritical wing + blended canted winglet + tail + fin), carved `+14 deg` single-slotted
    /// takeoff flaps (with clean baseline preserved for 1-click Reset), 18 GPU `Cp` isolines,
    /// dual-element 3D cutting-plane pressure hedgehog, vortex wake, 3D wingtip streamlines (`lnT`),
    /// and 8-regime polar + live stability readout.
    pub fn load_falcon_showcase(&mut self, ctx: &egui::Context) {
        self.document_revision = self.document_revision.wrapping_add(1);
        self.doc.source = DocumentSource::InputDeck(None);
        self.editor_buffer = FALCON_SHOWCASE_DECK.to_string();
        if self.apply_editor_preview() {
            // Deploy inboard single-slotted takeoff flaps (+20 deg, symmetric suM=1) while keeping
            // the clean 5-element Falcon Winglet UAV in `mech_original_input` for 1-click reset.
            if let Some(ref base) = self.mech_working_base
                && let Some(main_id) = default_main_wing_id(&list_mechanizable_wings(base)) {
                    self.mech_config = ControlSurfaceConfig {
                        target_wing_id: main_id,
                        kind: ControlDeviceKind::SingleSlottedFlap,
                        span_start_pct: 14.0,
                        span_end_pct: 55.0,
                        chord_pct: 26.0,
                        deflection_deg: 14.0,
                        slot_gap_pct: 2.8,
                        slot_overlap_pct: 0.5,
                    };
                    let _ = self.preview_mechanization_live();
                }

            // Attach 7-streamline 3D wingtip-vortex streamline rake (`lnT = 1`) for visual flow ribbons
            if let Some(mut inp) = self.doc.parsed_input.clone() {
                let rake = build_streamline_band_for_mesh(
                    &self.doc.mesh,
                    StreamlineRakePreset::WingtipVortex,
                );
                inp.config.streamline_flag = 1;
                for reg in &mut inp.regimes {
                    reg.streamline_bands = vec![rake.clone()];
                }
                if let Ok(ser) = serialize_input_to_in_str(&inp) {
                    self.editor_buffer = ser.clone();
                    self.doc.in_text = ser;
                }
                self.doc.parsed_input = Some(inp);
            }

            self.scene_settings.smooth_shading = true;
            self.scene_settings.lighting = true;
            self.scene_settings.show_wake = true;
            self.scene_settings.show_streamlines = true;
            self.colormap.show_isolines = true;
            self.colormap.isoline_count = 18;
            self.section_slicer.enabled = true;
            self.section_slicer.axis = SectionAxis::SpanZ;
            // Slice directly through the inboard main-wing + slotted-flap bay to reveal both loops!
            self.section_slicer.coordinate = 0.52;
            self.section_slicer.show_normal_graph = true;
            self.plots_state.local_kind = LocalChartKind::SectionCut3D;
            self.plots_state.view_mode = ResultsViewMode::Plots;
            self.show_bottom_panel = true;
            self.bottom_tab = BottomTab::Plots;
            self.fit_camera_to_scene();
            self.mark_dirty();
            self.start_background_solve(ctx.clone());
        }
    }

    pub fn mark_dirty(&mut self) {
        self.scene_dirty = true;
    }

    fn rebuild_scene_if_needed(&mut self) {
        if !self.scene_dirty {
            return;
        }
        self.section_cut = compute_section_cut(
            &self.doc,
            self.active_regime,
            self.scalar_field,
            &self.section_slicer,
            &self.scene_settings.hidden_elements,
            &self.scene_settings.spatial_filter,
            self.scene_settings.mirror_symmetry,
        );
        let diag_pts: &[[f32; 3]] = if self.diagnostics_show_markers {
            self.diagnostics_report
                .as_ref()
                .map(|r| r.highlight_points.as_slice())
                .unwrap_or(&[])
        } else {
            &[]
        };

        self.built_scene = build_scene_buffers_full(
            &self.doc,
            self.active_regime,
            self.scalar_field,
            &mut self.colormap,
            &self.scene_settings,
            self.selected_panel,
            Some((&self.section_slicer, &self.section_cut)),
            diag_pts,
        );
        self.scene_dirty = false;
        self.gpu_dirty = true;
    }

    pub fn load_path(&mut self, path: &Path, ctx: &egui::Context) {
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        if ext == "cfg" {
            self.load_cfg_path(path);
            return;
        }

        match StudioDocument::load_file(path) {
            Ok(new_doc) => {
                self.invalidate_solver_jobs();
                self.document_revision = self.document_revision.wrapping_add(1);
                self.input_revision = self.input_revision.wrapping_add(1);
                self.dialogs.remember_path(path);
                self.editor_buffer = new_doc.in_text.clone();
                let has_geo_vals = new_doc.has_geo_scalars();
                self.doc = new_doc;
                self.solved_revision = if self.doc.regimes.is_empty() {
                    None
                } else {
                    Some(self.input_revision)
                };
                self.modified_from_disk_source = false;
                self.sync_mechanization_baseline_from_doc();
                self.active_regime = select_cruise_regime_index(&self.doc.regimes);
                self.plots_state.auto_select_polar_kind(&self.doc.regimes);
                self.selected_panel = None;
                self.selected_strip = select_default_wing_strip(&self.doc.mesh.strips);
                self.diagnostics_report = None;
                self.scene_settings.hidden_elements.clear();
                if has_geo_vals {
                    self.scalar_field = ScalarField::CustomGeoScalar;
                    self.colormap.auto_range = true;
                }
                let (_, bmax) =
                    compute_mesh_bounds(&self.doc, self.scene_settings.mirror_symmetry);
                self.fit_camera_to_scene();
                self.section_slicer.coordinate = (0.45 * bmax[2].abs()).max(0.05);
                if !self.doc.regimes.is_empty() || self.doc.parsed_input.is_some() {
                    self.show_bottom_panel = true;
                }
                self.error_banner = None;
                let fname = path
                    .file_name()
                    .map(|s| s.to_string_lossy().into_owned())
                    .unwrap_or_else(|| path.display().to_string());
                self.status_msg = format!(
                    "Opened {fname}: {} strips, {} panels, {} regimes",
                    self.doc.mesh.strips.len(),
                    self.doc.mesh.panels.len(),
                    self.doc.regimes.len()
                );
                self.mark_dirty();

                if self.doc.regimes.is_empty() && self.doc.parsed_input.is_some() {
                    self.start_background_solve(ctx.clone());
                }
            }
            Err(e) => {
                self.error_banner = Some(e);
            }
        }
    }

    fn load_cfg_path(&mut self, path: &Path) {
        let res = fs::read(path)
            .map_err(|e| format!("Failed to read {}: {e}", path.display()))
            .and_then(|bytes| parse_visual_cfg_str(&decode_text_smart(&bytes)));
        match res {
            Ok(stops) => {
                self.dialogs.remember_path(path);
                self.colormap.custom_stops = stops;
                self.colormap.custom_name = path
                    .file_name()
                    .map(|s| s.to_string_lossy().into_owned())
                    .unwrap_or_else(|| "Custom.cfg".into());
                self.colormap.kind = PaletteKind::CustomCfg;
                self.colormap.sync_range_from_custom_stops();
                self.error_banner = None;
                self.status_msg = format!("Loaded .CFG palette: {}", path.display());
                self.mark_dirty();
            }
            Err(e) => {
                self.error_banner = Some(format!("Failed to load .CFG palette: {e}"));
            }
        }
    }

    fn handle_dialog_outcome(&mut self, outcome: DialogOutcome, ctx: &egui::Context) {
        match outcome.selection {
            DialogSelection::Cancelled => {}
            DialogSelection::Failed(err) => {
                self.error_banner = Some(format!(
                    "System file dialog unavailable ({err}) — opened built-in file browser."
                ));
            }
            DialogSelection::Picked(path) => match outcome.intent {
                DialogIntent::OpenDocument => self.load_path(&path, ctx),
                DialogIntent::AddOverlayGeometry => match self.doc.add_overlay_from_path(&path) {
                    Ok(name) => {
                        self.error_banner = None;
                        self.status_msg = format!("Added overlay geometry: {name}");
                        self.scene_sub_tab = SceneDeckSubTab::OverlaysAndFilter;
                        self.bottom_tab = BottomTab::SceneAndInDeck;
                        self.show_bottom_panel = true;
                        self.mark_dirty();
                    }
                    Err(e) => self.error_banner = Some(e),
                },
                DialogIntent::OpenCfg => self.load_cfg_path(&path),
                DialogIntent::SaveCfg => {
                    let cfg_text = self.colormap.export_cfg_string();
                    match fs::write(&path, cfg_text) {
                        Ok(()) => {
                            self.status_msg = format!("Saved .CFG palette: {}", path.display());
                            self.error_banner = None;
                        }
                        Err(e) => {
                            self.error_banner = Some(format!("Failed to save .CFG: {e}"));
                        }
                    }
                }
                DialogIntent::SaveIn => match fs::write(&path, &self.editor_buffer) {
                    Ok(()) => {
                        self.doc.source = DocumentSource::InputDeck(Some(path.clone()));
                        self.modified_from_disk_source = false;
                        self.status_msg = format!("Saved .in deck: {}", path.display());
                        self.error_banner = None;
                    }
                    Err(e) => {
                        self.error_banner = Some(format!("Failed to save .in deck: {e}"));
                    }
                },
                DialogIntent::ImportAirfoilDat => {
                    let res = fs::read(&path)
                        .map_err(|e| format!("Failed to read {}: {e}", path.display()))
                        .and_then(|bytes| {
                            let text = decode_text_smart(&bytes);
                            let fallback = path
                                .file_stem()
                                .map(|s| s.to_string_lossy().into_owned())
                                .unwrap_or_else(|| "Imported Airfoil".into());
                            let target_id = self.airfoil_studio.active_airfoil_id.max(1);
                            parse_uiuc_airfoil_dat(&text, target_id, &fallback)
                        });
                    match res {
                        Ok(imported_af) => {
                            if let Some(mut inp) = self.doc.parsed_input.clone() {
                                if let Some(existing) = inp
                                    .airfoils
                                    .iter_mut()
                                    .find(|a| a.id == imported_af.id)
                                {
                                    self.airfoil_studio.push_undo_snapshot(existing);
                                    *existing = imported_af.clone();
                                } else {
                                    inp.airfoils.push(imported_af.clone());
                                    self.airfoil_studio.select_airfoil(imported_af.id);
                                }
                                self.apply_parsed_input_update(inp, true);
                                self.status_msg = format!(
                                    "Imported .dat airfoil '{}' ({} pts) into NP #{}",
                                    imported_af.name,
                                    imported_af.x.len(),
                                    imported_af.id
                                );
                                self.error_banner = None;
                            } else {
                                self.error_banner = Some(
                                    "Open or load an .in model first to import an airfoil contour."
                                        .into(),
                                );
                            }
                        }
                        Err(e) => {
                            self.error_banner = Some(format!("Failed to import .dat airfoil: {e}"));
                        }
                    }
                }
                DialogIntent::ExportAirfoilDat => {
                    if let Some(af) = self.doc.parsed_input.as_ref().and_then(|inp| {
                        inp.airfoils
                            .iter()
                            .find(|a| a.id == self.airfoil_studio.active_airfoil_id)
                            .or_else(|| inp.airfoils.first())
                    }) {
                        let dat_txt = format_uiuc_airfoil_dat(af);
                        match fs::write(&path, dat_txt) {
                            Ok(()) => {
                                self.status_msg =
                                    format!("Exported UIUC .dat airfoil: {}", path.display());
                                self.error_banner = None;
                            }
                            Err(e) => {
                                self.error_banner =
                                    Some(format!("Failed to save .dat airfoil: {e}"));
                            }
                        }
                    }
                }
                DialogIntent::SaveChartPng => {
                    if let Some(pending) = self.pending_chart_png.take() {
                        match export_2d_chart_png(
                            &path,
                            &pending.title,
                            &pending.x_label,
                            &pending.y_label,
                            &pending.series,
                        ) {
                            Ok(()) => {
                                self.status_msg =
                                    format!("Saved 2D chart PNG (1400x860): {}", path.display());
                                self.error_banner = None;
                            }
                            Err(e) => self.error_banner = Some(e),
                        }
                    }
                }
                DialogIntent::ExportXlsx => {
                    match export_xlsx_with_structural(
                        &self.doc,
                        self.active_regime,
                        &self.structural_cfg,
                        &path,
                    ) {
                        Ok(()) => {
                            self.status_msg =
                                format!("Exported Excel workbook: {}", path.display());
                            self.error_banner = None;
                        }
                        Err(e) => self.error_banner = Some(e),
                    }
                }
                DialogIntent::ExportCsv => match export_polar_csv(&self.doc, &path) {
                    Ok(()) => {
                        self.status_msg = format!("Exported CSV polar table: {}", path.display());
                        self.error_banner = None;
                    }
                    Err(e) => self.error_banner = Some(e),
                },
                DialogIntent::ExportOu => {
                    if let Some(ref inp) = self.doc.parsed_input {
                        match write_ou_file(&path, inp, &self.doc.mesh, &self.doc.regimes) {
                            Ok(()) => {
                                self.status_msg =
                                    format!("Saved .ou report: {}", path.display());
                                self.error_banner = None;
                            }
                            Err(e) => self.error_banner = Some(e.to_string()),
                        }
                    }
                }
                DialogIntent::ExportRes => match write_res_file(&path, &self.doc.regimes) {
                    Ok(()) => {
                        self.status_msg = format!("Saved res summary file: {}", path.display());
                        self.error_banner = None;
                    }
                    Err(e) => self.error_banner = Some(e.to_string()),
                },
                DialogIntent::ExportGeo => match write_geo_file(&path, &self.doc.mesh) {
                    Ok(()) => {
                        self.status_msg = format!("Exported .geo mesh: {}", path.display());
                        self.error_banner = None;
                    }
                    Err(e) => self.error_banner = Some(e.to_string()),
                },
                DialogIntent::ExportScalarGeo => match write_scalar_geo_file(
                    &path,
                    &self.doc,
                    self.active_regime,
                    self.scalar_field,
                    &self.scene_settings.spatial_filter,
                ) {
                    Ok(()) => {
                        self.status_msg = format!(
                            "Exported 3D scalar mesh: {}",
                            path.display()
                        );
                        self.error_banner = None;
                    }
                    Err(e) => self.error_banner = Some(e),
                },
                DialogIntent::ExportDxf => {
                    match write_dxf_file(&path, &self.doc.mesh, self.scene_settings.show_wake) {
                        Ok(()) => {
                            self.status_msg = format!("Exported CAD .dxf: {}", path.display());
                            self.error_banner = None;
                        }
                        Err(e) => self.error_banner = Some(e.to_string()),
                    }
                }
                DialogIntent::ExportStl => {
                    match write_binary_stl(&path, &self.doc, &self.scene_settings) {
                        Ok(n_tris) => {
                            self.status_msg = format!(
                                "Exported binary CAD .stl ({n_tris} triangles): {}",
                                path.display()
                            );
                            self.error_banner = None;
                        }
                        Err(e) => self.error_banner = Some(e),
                    }
                }
                DialogIntent::ExportAnsysCsv => {
                    let q_pa = resolve_dynamic_pressure_pa(
                        &self.doc,
                        self.active_regime,
                        &self.structural_cfg,
                    );
                    match write_ansys_pressure_csv(
                        &path,
                        &self.doc,
                        self.active_regime,
                        q_pa,
                        &self.scene_settings,
                    ) {
                        Ok(n_rows) => {
                            self.status_msg = format!(
                                "Exported ANSYS pressure CSV ({n_rows} panels, q={q_pa:.1} Pa): {}",
                                path.display()
                            );
                            self.error_banner = None;
                        }
                        Err(e) => self.error_banner = Some(e),
                    }
                }
                DialogIntent::ExportPel => {
                    if let Some(pel) = self
                        .doc
                        .regimes
                        .get(self.active_regime)
                        .and_then(|r| r.pel_wake_text.as_ref())
                    {
                        match fs::write(&path, pel) {
                            Ok(()) => {
                                self.status_msg =
                                    format!("Exported free wake .pel: {}", path.display());
                                self.error_banner = None;
                            }
                            Err(e) => self.error_banner = Some(e.to_string()),
                        }
                    }
                }
                DialogIntent::SaveScreenshotPng => {
                    self.pending_capture = Some(FrameCaptureRequest::SavePng(path));
                    ctx.request_repaint();
                }
            },
        }
    }

    pub fn apply_editor_preview(&mut self) -> bool {
        let cur_path = match &self.doc.source {
            DocumentSource::InputDeck(p) => p.clone(),
            _ => None,
        };
        match StudioDocument::from_in_str(&self.editor_buffer, cur_path.clone()) {
            Ok(new_doc) => {
                self.invalidate_solver_jobs();
                self.input_revision = self.input_revision.wrapping_add(1);
                self.solved_revision = None;
                if cur_path.is_some() {
                    self.modified_from_disk_source = true;
                }
                self.doc = new_doc;
                self.sync_mechanization_baseline_from_doc();
                self.active_regime = 0;
                self.selected_panel = None;
                self.selected_strip = select_default_wing_strip(&self.doc.mesh.strips);
                self.diagnostics_report = None;
                self.error_banner = None;
                self.status_msg = format!(
                    "Mesh rebuilt from editor: {} strips, {} panels",
                    self.doc.mesh.strips.len(),
                    self.doc.mesh.panels.len()
                );
                self.mark_dirty();
                true
            }
            Err(e) => {
                self.error_banner = Some(e);
                false
            }
        }
    }

    pub fn start_background_solve(&mut self, ctx: egui::Context) {
        let Some(input) = self.doc.parsed_input.clone() else {
            self.error_banner =
                Some("Solver requires an .in input deck (open or edit an .in model first).".into());
            return;
        };
        self.invalidate_solver_jobs();
        let job_id = self.active_solver_job_id;
        let doc_rev = self.document_revision;
        let input_rev = self.input_revision;
        let mesh = self.doc.mesh.clone();
        let expected_panel_count = mesh.panels.len();
        let opts = self.solver_mode.to_solve_options();
        let (tx, rx) = mpsc::channel();
        self.solver_rx = Some(rx);
        self.solver_started = Some(Instant::now());
        self.error_banner = None;
        self.status_msg = format!(
            "Solving {} ({} panels, {} regimes)...",
            self.solver_mode.label(),
            expected_panel_count,
            input.regimes.len()
        );

        thread::spawn(move || {
            let t0 = Instant::now();
            let caught = catch_unwind(AssertUnwindSafe(|| {
                solve_all_regimes_with_options(&input, &mesh, opts)
                    .map_err(|e| format!("Linear system solver error: {e}"))
            }));
            let res = match caught {
                Ok(r) => r,
                Err(_) => Err("Internal numerical solver panic (caught safely without crashing GUI)".into()),
            };
            let _ = tx.send(SolverJobResult {
                job_id,
                document_revision: doc_rev,
                input_revision: input_rev,
                expected_panel_count,
                regimes: res,
                elapsed_ms: t0.elapsed().as_millis(),
            });
            ctx.request_repaint();
        });
    }

    /// Validate and apply a completed background `SolverJobResult`.
    /// Returns `true` if applied, or `false` if discarded as stale or mesh-incompatible.
    pub fn apply_solver_job_result(&mut self, done: SolverJobResult) -> bool {
        if done.job_id != self.active_solver_job_id
            || done.document_revision != self.document_revision
            || done.input_revision != self.input_revision
            || done.expected_panel_count != self.doc.mesh.panels.len()
        {
            return false;
        }
        match done.regimes {
            Ok(regs) => {
                let mesh_panels = self.doc.mesh.panels.len();
                if regs.iter().any(|r| r.panel_flows.len() != mesh_panels) {
                    self.error_banner = Some(format!(
                        "Discarded solver result: panel count mismatch against active mesh ({mesh_panels} panels)."
                    ));
                    return false;
                }
                let count = regs.len();
                let default_idx = select_cruise_regime_index(&regs);
                if self.mech_committed_devices.is_empty()
                    && self.doc.parsed_input.as_ref().map(|p| p.elements.len())
                        == self.mech_original_input.as_ref().map(|p| p.elements.len())
                    && let Some(sol) = regs.get(default_idx.min(count.saturating_sub(1))) {
                        self.mech_clean_cruise_cy = Some(sol.wind_coeffs[1]);
                    }
                self.doc.regimes = regs;
                self.solved_revision = Some(self.input_revision);
                self.active_regime = default_idx.min(count.saturating_sub(1));
                self.plots_state.auto_select_polar_kind(&self.doc.regimes);
                if matches!(
                    self.scalar_field,
                    ScalarField::ElementId | ScalarField::CustomGeoScalar
                ) {
                    self.scalar_field = ScalarField::Cp;
                }
                self.status_msg = format!(
                    "Solve completed in {} ms ({} regimes, {} panels).",
                    done.elapsed_ms,
                    count,
                    mesh_panels
                );
                self.mark_dirty();
                true
            }
            Err(e) => {
                self.error_banner = Some(e);
                self.status_msg = "Solve failed.".into();
                true
            }
        }
    }

    fn poll_solver_result(&mut self) {
        let Some(ref rx) = self.solver_rx else {
            return;
        };
        if let Ok(done) = rx.try_recv() {
            self.solver_rx = None;
            self.solver_started = None;
            let _ = self.apply_solver_job_result(done);
        }
    }

    fn poll_capture_feedback(&mut self) {
        let Some(ref gl_arc) = self.gl_renderer else {
            return;
        };
        if let Ok(mut guard) = gl_arc.lock()
            && let Some(res) = guard.last_capture_result.take() {
                match res {
                    Ok(msg) => {
                        self.status_msg = msg;
                        self.error_banner = None;
                    }
                    Err(err) => {
                        self.error_banner = Some(err);
                    }
                }
            }
    }

    fn default_stem(&self) -> String {
        match &self.doc.source {
            DocumentSource::InputDeck(Some(p))
            | DocumentSource::LegacyGeo(p)
            | DocumentSource::LegacyOu(p) => p
                .file_stem()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_else(|| "kse_aero_case".into()),
            _ => "kse_aero_case".into(),
        }
    }

    /// Execute one full UI frame (callable both by `eframe::App::update` and headless UI tests).
    pub fn run_ui_frame(&mut self, ctx: &egui::Context) {
        self.brand_textures.refresh_if_needed(ctx);
        self.poll_solver_result();
        self.poll_capture_feedback();

        // Drain completed async native/in-app file dialog outcomes
        let outcomes = self.dialogs.poll_outcomes();
        for out in outcomes {
            self.handle_dialog_outcome(out, ctx);
        }

        // Handle dropped files (.in, .ou, .geo, .dat, .3dr, .3do, .cfg)
        let dropped: Vec<PathBuf> = ctx.input(|i| {
            i.raw
                .dropped_files
                .iter()
                .filter_map(|f| f.path.clone())
                .collect()
        });
        for p in dropped {
            self.load_path(&p, ctx);
        }

        // Global shortcuts
        let mut open_native = false;
        let mut open_inapp = false;
        let mut save_in = false;
        let mut save_in_as = false;
        let mut close_doc = false;
        let mut reload_doc = false;
        let mut toggle_dock = false;
        let mut toggle_shortcuts = false;
        let mut quit_app = false;
        let mut copy_shot = false;
        let mut trigger_solve = false;

        ctx.input(|i| {
            if i.modifiers.ctrl && i.modifiers.shift && i.key_pressed(egui::Key::O) {
                open_inapp = true;
            } else if i.modifiers.ctrl && i.key_pressed(egui::Key::O) {
                open_native = true;
            }
            if i.modifiers.ctrl
                && i.modifiers.shift
                && i.key_pressed(egui::Key::S)
                && !self.editor_buffer.is_empty()
            {
                save_in_as = true;
            } else if i.modifiers.ctrl
                && i.key_pressed(egui::Key::S)
                && !self.editor_buffer.is_empty()
            {
                save_in = true;
            }
            if i.modifiers.ctrl && i.key_pressed(egui::Key::W) {
                close_doc = true;
            }
            if i.modifiers.ctrl && i.key_pressed(egui::Key::R) {
                reload_doc = true;
            }
            if i.modifiers.ctrl && i.key_pressed(egui::Key::D) {
                toggle_dock = true;
            }
            if i.modifiers.ctrl && i.key_pressed(egui::Key::Q) {
                quit_app = true;
            }
            if i.modifiers.ctrl && i.modifiers.shift && i.key_pressed(egui::Key::C) {
                copy_shot = true;
            }
            if i.key_pressed(egui::Key::F5) {
                trigger_solve = true;
            }
            if i.key_pressed(egui::Key::F1) {
                toggle_shortcuts = true;
            }
        });

        if quit_app {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
        if close_doc {
            self.close_document();
        }
        if reload_doc {
            self.reload_current_file(ctx);
        }
        if toggle_dock {
            self.show_bottom_panel = !self.show_bottom_panel;
        }
        if toggle_shortcuts {
            self.show_shortcuts_window = !self.show_shortcuts_window;
        }
        if open_native {
            self.dialogs
                .request_native(DialogIntent::OpenDocument, None, ctx.clone());
        }
        if open_inapp {
            self.dialogs
                .open_in_app_browser(DialogIntent::OpenDocument, None);
        }
        if save_in_as {
            let stem = self.default_stem();
            self.dialogs
                .request_native(DialogIntent::SaveIn, Some(format!("{stem}.in")), ctx.clone());
        } else if save_in {
            self.save_in_inplace_or_prompt(ctx);
        }
        if copy_shot {
            self.pending_capture = Some(FrameCaptureRequest::CopyToClipboard);
            ctx.request_repaint();
        }
        if trigger_solve && self.doc.parsed_input.is_some() {
            self.start_background_solve(ctx.clone());
        }

        if !ctx.wants_keyboard_input() {
            let airfoil_nudge_active = self.show_bottom_panel
                && self.bottom_tab == BottomTab::AirfoilStudio
                && !self.airfoil_studio.selected_indices.is_empty();
            ctx.input(|i| {
                if !airfoil_nudge_active
                    && i.key_pressed(egui::Key::ArrowLeft)
                    && self.active_regime > 0
                {
                    self.active_regime -= 1;
                    self.mark_dirty();
                }
                if !airfoil_nudge_active
                    && i.key_pressed(egui::Key::ArrowRight)
                    && self.active_regime + 1 < self.doc.regimes.len()
                {
                    self.active_regime += 1;
                    self.mark_dirty();
                }
                if i.key_pressed(egui::Key::F) && !self.doc.is_empty() {
                    self.fit_camera_to_scene();
                }
                if i.key_pressed(egui::Key::W) {
                    self.scene_settings.show_wireframe = !self.scene_settings.show_wireframe;
                    self.mark_dirty();
                }
                if i.key_pressed(egui::Key::L) {
                    self.scene_settings.lighting = !self.scene_settings.lighting;
                }
                if i.key_pressed(egui::Key::O) && !i.modifiers.ctrl {
                    self.camera.orthographic = !self.camera.orthographic;
                }
            });
        }

        self.show_classic_menu_bar(ctx);
        self.show_top_toolbar(ctx);
        if !self.doc.regimes.is_empty() {
            self.show_regime_bar(ctx);
        }
        self.show_status_footer(ctx);
        self.show_left_sidebar(ctx);
        if self.show_bottom_panel {
            self.show_bottom_dock(ctx);
        }
        self.show_central_viewport(ctx);

        // Floating modals: In-App File Browser, Set User View, BORDER Color Table, Shortcuts, and About
        self.dialogs.show_in_app_modal(ctx);
        self.show_user_view_modal(ctx);
        self.show_border_modal(ctx);
        self.show_shortcuts_modal(ctx);
        self.show_about_modal(ctx);
    }
}

impl eframe::App for KseAeroApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.run_ui_frame(ctx);

        // Automated live-OpenGL GUI verification lifecycle (`--self-test-gui`)
        if let Some(cfg) = self.self_test.clone() {
            // Save any composited full-window screenshot delivered by `ViewportCommand::Screenshot`
            let full_shots: Vec<Arc<egui::ColorImage>> = ctx.input(|i| {
                i.events
                    .iter()
                    .filter_map(|ev| match ev {
                        egui::Event::Screenshot { image, .. } => Some(Arc::clone(image)),
                        _ => None,
                    })
                    .collect()
            });
            for img in full_shots {
                let _ = write_color_image_png(&cfg.screenshot_png, &img);
            }

            ctx.request_repaint();
            if self.solver_rx.is_none() {
                self.self_test_ready_frames += 1;
                if self.self_test_ready_frames == 2 {
                    if !self.doc.is_empty() {
                        self.diagnostics_report =
                            Some(run_mesh_diagnostics(&self.doc, self.diagnostics_tol));
                        self.mark_dirty();
                    }
                    if cfg.full_window_capture {
                        ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(
                            egui::UserData::default(),
                        ));
                    } else {
                        self.pending_capture =
                            Some(FrameCaptureRequest::SavePng(cfg.screenshot_png.clone()));
                    }
                } else if self.self_test_ready_frames >= cfg.frames_after_ready.max(6) {
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
            }
        }
    }

    fn on_exit(&mut self, gl: Option<&glow::Context>) {
        if let (Some(gl), Some(renderer)) = (gl, &self.gl_renderer)
            && let Ok(guard) = renderer.lock() {
                guard.destroy(gl);
            }
    }
}

impl KseAeroApp {
    /// Standard desktop application menu bar (`File`, `View`, `Palette`, `Tools`, `Export`, `Help`).
    fn show_classic_menu_bar(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::top("kse_classic_menubar")
            .exact_height(26.0)
            .show(ctx, |ui| {
                egui::menu::bar(ui, |ui| {
                    let stem = self.default_stem();
                    let has_model = !self.doc.is_empty();
                    let has_disk_path = self.current_document_path().is_some();

                    // 1. File
                    ui.menu_button("File", |ui| {
                        if ui.button("➕ New Parametric 3D Wing").clicked() {
                            ui.close_menu();
                            self.new_parametric_wing(ctx);
                        }
                        if ui
                            .add_enabled(
                                has_model,
                                egui::Button::new("📄 Close Model (Ctrl+W)"),
                            )
                            .clicked()
                        {
                            ui.close_menu();
                            self.close_document();
                        }
                        ui.separator();

                        if ui.button("📂 Open Model File... (Ctrl+O)").clicked() {
                            ui.close_menu();
                            self.dialogs
                                .request_native(DialogIntent::OpenDocument, None, ctx.clone());
                        }
                        if ui
                            .button("📁 Built-in File Browser... (Ctrl+Shift+O)")
                            .clicked()
                        {
                            ui.close_menu();
                            self.dialogs
                                .open_in_app_browser(DialogIntent::OpenDocument, None);
                        }
                        if ui.button("➕ Add Overlay Geometry...").clicked() {
                            ui.close_menu();
                            self.dialogs.request_native(
                                DialogIntent::AddOverlayGeometry,
                                None,
                                ctx.clone(),
                            );
                        }
                        if ui
                            .add_enabled(
                                has_disk_path,
                                egui::Button::new("↺ Reload Current File (Ctrl+R)"),
                            )
                            .clicked()
                        {
                            ui.close_menu();
                            self.reload_current_file(ctx);
                        }
                        if !self.dialogs.recent_files.is_empty() {
                            let recents = self.dialogs.recent_files.clone();
                            ui.menu_button("🕘 Recent Files", |ui| {
                                for rf in recents {
                                    let lbl = rf
                                        .file_name()
                                        .map(|s| s.to_string_lossy().into_owned())
                                        .unwrap_or_else(|| rf.display().to_string());
                                    if ui
                                        .button(lbl)
                                        .on_hover_text(rf.display().to_string())
                                        .clicked()
                                    {
                                        ui.close_menu();
                                        self.load_path(&rf, ctx);
                                    }
                                }
                                ui.separator();
                                if ui.button("🗑 Clear Recent Files").clicked() {
                                    self.dialogs.recent_files.clear();
                                    ui.close_menu();
                                }
                            });
                        }

                        ui.separator();
                        if ui
                            .add_enabled(
                                !self.editor_buffer.is_empty(),
                                egui::Button::new("💾 Save .in Deck (Ctrl+S)"),
                            )
                            .clicked()
                        {
                            ui.close_menu();
                            self.save_in_inplace_or_prompt(ctx);
                        }
                        if ui
                            .add_enabled(
                                !self.editor_buffer.is_empty(),
                                egui::Button::new("💾 Save .in Deck As... (Ctrl+Shift+S)"),
                            )
                            .clicked()
                        {
                            ui.close_menu();
                            self.dialogs.request_native(
                                DialogIntent::SaveIn,
                                Some(format!("{stem}.in")),
                                ctx.clone(),
                            );
                        }

                        ui.separator();
                        if ui
                            .button("✨ Falcon 3D UAV Showcase")
                            .on_hover_text(
                                "Load 5-element Falcon Winglet UAV with slotted takeoff flaps, 3D Cp hedgehog, streamlines, wake & polars",
                            )
                            .clicked()
                        {
                            ui.close_menu();
                            self.load_falcon_showcase(ctx);
                        }

                        ui.separator();
                        if ui.button("✖ Exit (Ctrl+Q)").clicked() {
                            ui.close_menu();
                            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                        }
                    });

                    // 2. View
                    ui.menu_button("View", |ui| {
                        if ui
                            .add_enabled(has_model, egui::Button::new("🎯 Fit Model to Window (F)"))
                            .clicked()
                        {
                            self.fit_camera_to_scene();
                            ui.close_menu();
                        }
                        ui.menu_button("📐 Camera Presets", |ui| {
                            for (lbl, preset) in [
                                ("Isometric (3/4 View)", CameraPreset::Isometric),
                                ("Top (Planform XZ)", CameraPreset::TopXZ),
                                ("Bottom (Lower Surface XZ)", CameraPreset::BottomXZ),
                                ("Front (Nose YZ)", CameraPreset::FrontYZ),
                                ("Rear (Tail YZ)", CameraPreset::RearYZ),
                                ("Side (Profile XY)", CameraPreset::SideXY),
                            ] {
                                if ui.button(lbl).clicked() {
                                    self.camera.apply_preset(preset);
                                    if has_model {
                                        self.fit_camera_to_scene();
                                    }
                                    ui.close_menu();
                                }
                            }
                        });
                        if ui.button("🎯 Set User View Angles...").clicked() {
                            self.user_view_angles_deg = self.camera.user_angles_deg();
                            self.show_user_view_window = true;
                            ui.close_menu();
                        }
                        ui.checkbox(
                            &mut self.camera.orthographic,
                            "📐 Orthographic Projection (O)",
                        );
                        ui.checkbox(
                            &mut self.show_bottom_panel,
                            "⬇ Show Bottom Engineering Dock (Ctrl+D)",
                        );

                        ui.separator();
                        ui.checkbox(&mut self.scene_settings.lighting, "💡 3D Studio Lighting (L)");
                        if ui
                            .checkbox(
                                &mut self.scene_settings.smooth_shading,
                                "✨ Smooth Gouraud Shading",
                            )
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(&mut self.scene_settings.show_surface, "📐 Shaded Surface")
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(
                                &mut self.scene_settings.show_wireframe,
                                "🕸 Panel Wireframe (W)",
                            )
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(
                                &mut self.scene_settings.mirror_symmetry,
                                "✈ Symmetry Mirror (-Z)",
                            )
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(&mut self.scene_settings.show_wake, "🌀 Trailing Vortex Wake")
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(
                                &mut self.scene_settings.show_streamlines,
                                "〰 Streamlines & Off-Body Flow",
                            )
                            .changed()
                        {
                            self.scene_settings.show_probes = self.scene_settings.show_streamlines;
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(
                                &mut self.scene_settings.show_velocities,
                                "▶ Surface Velocity Vectors",
                            )
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(&mut self.scene_settings.show_normals, "⬆ Panel Normals")
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(
                                &mut self.scene_settings.show_axes,
                                "🎯 Coordinate Axes & CG Marker",
                            )
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(
                                &mut self.scene_settings.show_node_numbers,
                                "🔢 Show Panel Numbers (3D)",
                            )
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(
                                &mut self.scene_settings.show_node_values,
                                "🏷 Show Scalar Values (3D)",
                            )
                            .changed()
                        {
                            self.mark_dirty();
                        }

                        ui.separator();
                        ui.menu_button("🎨 Background Color", |ui| {
                            if ui.button("🌑 Dark Studio (Default)").clicked() {
                                self.scene_settings.bg_rgb = [15, 19, 26];
                                self.mark_dirty();
                                ui.close_menu();
                            }
                            if ui.button("📄 Pure White for Reports (#FFFFFF)").clicked() {
                                self.scene_settings.bg_rgb = [255, 255, 255];
                                self.mark_dirty();
                                ui.close_menu();
                            }
                            if ui.button("🖥 Neutral Light Gray").clicked() {
                                self.scene_settings.bg_rgb = [192, 196, 204];
                                self.mark_dirty();
                                ui.close_menu();
                            }
                            ui.separator();
                            ui.horizontal(|ui| {
                                ui.label("RGB:");
                                if ui
                                    .color_edit_button_srgb(&mut self.scene_settings.bg_rgb)
                                    .changed()
                                {
                                    self.mark_dirty();
                                }
                            });
                        });

                        ui.separator();
                        if ui
                            .button("📋 Copy 3D Render to Clipboard (Ctrl+Shift+C)")
                            .clicked()
                        {
                            ui.close_menu();
                            self.pending_capture = Some(FrameCaptureRequest::CopyToClipboard);
                            ctx.request_repaint();
                        }
                        if ui.button("📷 Save Screenshot as PNG...").clicked() {
                            ui.close_menu();
                            self.dialogs.request_native(
                                DialogIntent::SaveScreenshotPng,
                                Some(format!("{stem}_3d.png")),
                                ctx.clone(),
                            );
                        }
                    });

                    // 3. Palette (Colormap / BORDER)
                    ui.menu_button("Palette", |ui| {
                        for pal in PaletteKind::ALL_BUILTINS {
                            if ui
                                .selectable_value(&mut self.colormap.kind, pal, pal.label())
                                .changed()
                            {
                                if !self.colormap.auto_range
                                    && let Some((lo, hi)) = pal.native_range() {
                                        self.colormap.min_val = lo;
                                        self.colormap.max_val = hi;
                                    }
                                self.mark_dirty();
                            }
                        }
                        if !self.colormap.custom_stops.is_empty()
                            && ui
                                .selectable_value(
                                    &mut self.colormap.kind,
                                    PaletteKind::CustomCfg,
                                    PaletteKind::CustomCfg.label(),
                                )
                                .changed()
                        {
                            self.mark_dirty();
                        }

                        ui.separator();
                        if ui
                            .checkbox(&mut self.colormap.auto_range, "⚡ Auto Scalar Range")
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(&mut self.colormap.invert, "↺ Invert Colormap")
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(
                                &mut self.colormap.grayscale,
                                "📄 Grayscale B&W (Print Mode)",
                            )
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(&mut self.colormap.stepped, "📊 Stepped Bands (BORDER)")
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        ui.checkbox(&mut self.colormap.show_isolines, "〰 Surface Isolines");

                        ui.separator();
                        if ui.button("📂 Open Palette (.CFG)...").clicked() {
                            ui.close_menu();
                            self.dialogs
                                .request_native(DialogIntent::OpenCfg, None, ctx.clone());
                        }
                        if ui.button("💾 Save Palette As (.CFG)...").clicked() {
                            ui.close_menu();
                            self.dialogs.request_native(
                                DialogIntent::SaveCfg,
                                Some("custom_border.cfg".into()),
                                ctx.clone(),
                            );
                        }
                        if ui.button("🎨 Edit Color Table (BORDER)...").clicked() {
                            self.show_border_window = true;
                            ui.close_menu();
                        }
                    });

                    // 4. Tools
                    ui.menu_button("Tools", |ui| {
                        let has_in = self.doc.parsed_input.is_some();
                        if ui
                            .button("📐 3D Geometry & Winglet Builder...")
                            .clicked()
                        {
                            self.show_bottom_panel = true;
                            self.bottom_tab = BottomTab::GeometryStudio;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(
                                has_in,
                                egui::Button::new(
                                    "✈ High-Lift & Control Surfaces (Flaps / Ailerons)...",
                                ),
                            )
                            .clicked()
                        {
                            self.show_bottom_panel = true;
                            self.bottom_tab = BottomTab::Mechanization;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(
                                has_in,
                                egui::Button::new("✏ 2D Airfoil Studio (.dat & NACA)..."),
                            )
                            .clicked()
                        {
                            self.show_bottom_panel = true;
                            self.bottom_tab = BottomTab::AirfoilStudio;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(
                                has_in,
                                egui::Button::new(
                                    "🔧 Flight, ISA Atmosphere, Wake & Streamlines...",
                                ),
                            )
                            .clicked()
                        {
                            self.show_bottom_panel = true;
                            self.bottom_tab = BottomTab::RegimesAndPhysics;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(
                                has_model,
                                egui::Button::new("✂ 3D Section Slicer & Pressure Hedgehog"),
                            )
                            .clicked()
                        {
                            self.section_slicer.enabled = true;
                            self.plots_state.local_kind = LocalChartKind::SectionCut3D;
                            self.plots_state.view_mode = ResultsViewMode::Plots;
                            self.show_bottom_panel = true;
                            self.bottom_tab = BottomTab::Plots;
                            self.mark_dirty();
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(
                                has_model,
                                egui::Button::new("🔬 Check Duplicate Nodes & Mesh Quality..."),
                            )
                            .clicked()
                        {
                            self.diagnostics_report =
                                Some(run_mesh_diagnostics(&self.doc, self.diagnostics_tol));
                            self.scene_sub_tab = SceneDeckSubTab::MeshDiagnostics;
                            self.show_bottom_panel = true;
                            self.bottom_tab = BottomTab::SceneAndInDeck;
                            self.mark_dirty();
                            ui.close_menu();
                        }
                        if ui
                            .button("📐 Scene Overlays, Spatial Filter & .in Deck...")
                            .clicked()
                        {
                            self.scene_sub_tab = SceneDeckSubTab::OverlaysAndFilter;
                            self.show_bottom_panel = true;
                            self.bottom_tab = BottomTab::SceneAndInDeck;
                            ui.close_menu();
                        }

                        ui.separator();
                        if ui.button("📈 Results, Stability & Polars").clicked() {
                            self.show_bottom_panel = true;
                            self.bottom_tab = BottomTab::Plots;
                            self.plots_state.view_mode = ResultsViewMode::Plots;
                            ui.close_menu();
                        }
                        if ui.button("📝 Raw .in Input Deck Editor").clicked() {
                            self.scene_sub_tab = SceneDeckSubTab::RawInEditor;
                            self.show_bottom_panel = true;
                            self.bottom_tab = BottomTab::SceneAndInDeck;
                            ui.close_menu();
                        }

                        ui.separator();
                        ui.menu_button("⚡ Solver Closure Mode", |ui| {
                            for mode in [
                                SolverModeChoice::ViscousNative,
                                SolverModeChoice::ViscousSmooth,
                                SolverModeChoice::Inviscid,
                            ] {
                                if ui
                                    .selectable_value(&mut self.solver_mode, mode, mode.label())
                                    .clicked()
                                {
                                    ui.close_menu();
                                }
                            }
                        });
                        if ui
                            .add_enabled(
                                self.doc.parsed_input.is_some() && self.solver_rx.is_none(),
                                egui::Button::new("▶ Run Aerodynamic Solver (F5)"),
                            )
                            .clicked()
                        {
                            ui.close_menu();
                            self.start_background_solve(ctx.clone());
                        }
                    });

                    // 5. Export
                    ui.menu_button("Export", |ui| {
                        self.populate_export_menu(ui, ctx);
                    });

                    // 6. Help
                    ui.menu_button("Help", |ui| {
                        if ui
                            .button("📋 Keyboard & Mouse Shortcuts... (F1)")
                            .clicked()
                        {
                            self.show_shortcuts_window = true;
                            ui.close_menu();
                        }
                        ui.separator();
                        if ui.button("ℹ About KSE Aero...").clicked() {
                            self.show_about_window = true;
                            ui.close_menu();
                        }
                    });
                });
            });
    }

    fn populate_export_menu(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        let has_regs = !self.doc.regimes.is_empty();
        let has_mesh = !self.doc.mesh.panels.is_empty();
        let stem = self.default_stem();

        if ui
            .add_enabled(
                has_regs,
                egui::Button::new("📊 Excel Workbook (.xlsx) — Polars + Charts"),
            )
            .clicked()
        {
            ui.close_menu();
            self.dialogs.request_native(
                DialogIntent::ExportXlsx,
                Some(format!("{stem}.xlsx")),
                ctx.clone(),
            );
        }

        if ui
            .add_enabled(has_regs, egui::Button::new("📄 Polar Table (.csv)"))
            .clicked()
        {
            ui.close_menu();
            self.dialogs.request_native(
                DialogIntent::ExportCsv,
                Some(format!("{stem}_polar.csv")),
                ctx.clone(),
            );
        }

        if ui
            .add_enabled(
                has_regs,
                egui::Button::new("📋 Copy Polar Table to Clipboard (TSV for Excel)"),
            )
            .clicked()
        {
            ui.close_menu();
            let tsv = format_polar_tsv(&self.doc);
            match copy_text_to_clipboard(&tsv) {
                Ok(()) => {
                    self.status_msg =
                        "Polar table copied to clipboard (paste with Ctrl+V in Excel).".into();
                }
                Err(e) => self.error_banner = Some(e),
            }
        }

        ui.separator();

        if ui
            .add_enabled(
                has_regs && self.doc.parsed_input.is_some(),
                egui::Button::new("📝 Full Aerodynamic Report (.ou)"),
            )
            .clicked()
        {
            ui.close_menu();
            self.dialogs.request_native(
                DialogIntent::ExportOu,
                Some(format!("{stem}.ou")),
                ctx.clone(),
            );
        }

        if ui
            .add_enabled(has_regs, egui::Button::new("📋 Summary Table (res)"))
            .clicked()
        {
            ui.close_menu();
            self.dialogs.request_native(
                DialogIntent::ExportRes,
                Some(format!("{stem}.res")),
                ctx.clone(),
            );
        }

        if ui
            .add_enabled(has_mesh, egui::Button::new("📐 3D Geometry Mesh (.geo)"))
            .clicked()
        {
            ui.close_menu();
            self.dialogs.request_native(
                DialogIntent::ExportGeo,
                Some(format!("{stem}.geo")),
                ctx.clone(),
            );
        }

        if ui
            .add_enabled(
                has_mesh,
                egui::Button::new("🌈 3D Scalar Mesh (.geo / .dat)"),
            )
            .clicked()
        {
            ui.close_menu();
            let unit = self.scalar_field.short_unit().to_lowercase();
            self.dialogs.request_native(
                DialogIntent::ExportScalarGeo,
                Some(format!("{stem}_{unit}.dat")),
                ctx.clone(),
            );
        }

        if ui
            .add_enabled(has_mesh, egui::Button::new("📐 3D CAD Surface Mesh (.stl)"))
            .clicked()
        {
            ui.close_menu();
            self.dialogs.request_native(
                DialogIntent::ExportStl,
                Some(format!("{stem}.stl")),
                ctx.clone(),
            );
        }

        if ui
            .add_enabled(
                has_regs && has_mesh,
                egui::Button::new("📐 ANSYS Pressure Loads (.csv — Pa)"),
            )
            .clicked()
        {
            ui.close_menu();
            self.dialogs.request_native(
                DialogIntent::ExportAnsysCsv,
                Some(format!("{stem}_ansys_pressure.csv")),
                ctx.clone(),
            );
        }

        if ui
            .add_enabled(has_mesh, egui::Button::new("📐 AutoCAD 3DFACE (.dxf)"))
            .clicked()
        {
            ui.close_menu();
            self.dialogs.request_native(
                DialogIntent::ExportDxf,
                Some(format!("{stem}.dxf")),
                ctx.clone(),
            );
        }

        let has_pel = self
            .doc
            .regimes
            .get(self.active_regime)
            .and_then(|r| r.pel_wake_text.as_ref())
            .is_some();
        if ui
            .add_enabled(has_pel, egui::Button::new("🌀 Free Vortex Wake (.pel)"))
            .clicked()
        {
            ui.close_menu();
            self.dialogs.request_native(
                DialogIntent::ExportPel,
                Some(format!("{stem}.pel")),
                ctx.clone(),
            );
        }

        ui.separator();

        if ui
            .button("📋 Copy 3D Screenshot to Clipboard")
            .clicked()
        {
            ui.close_menu();
            self.pending_capture = Some(FrameCaptureRequest::CopyToClipboard);
            ctx.request_repaint();
        }
        if ui.button("📷 Save 3D Screenshot (.png)").clicked() {
            ui.close_menu();
            self.dialogs.request_native(
                DialogIntent::SaveScreenshotPng,
                Some(format!("{stem}_3d.png")),
                ctx.clone(),
            );
        }
    }

    fn show_top_toolbar(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::top("kse_top_toolbar")
            .exact_height(38.0)
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    ui.add(
                        egui::Image::new(&self.brand_textures.toolbar_icon)
                            .fit_to_exact_size(Vec2::splat(TOOLBAR_ICON_PT)),
                    );
                    ui.label(
                        RichText::new("KSE Aero")
                            .strong()
                            .size(15.5)
                            .color(Color32::from_rgb(92, 184, 255)),
                    );
                    ui.separator();

                    if ui
                        .add_enabled(
                            !self.dialogs.is_busy(),
                            egui::Button::new("📂 Open..."),
                        )
                        .on_hover_text(
                            "Open .in, .ou, .geo, .dat, .3dr, .3do, .cfg (Ctrl+O; built-in browser via Ctrl+Shift+O)",
                        )
                        .clicked()
                    {
                        self.dialogs
                            .request_native(DialogIntent::OpenDocument, None, ctx.clone());
                    }

                    ui.separator();

                    egui::ComboBox::from_id_salt("solver_mode_combo")
                        .selected_text(self.solver_mode.label())
                        .show_ui(ui, |ui| {
                            for mode in [
                                SolverModeChoice::ViscousNative,
                                SolverModeChoice::ViscousSmooth,
                                SolverModeChoice::Inviscid,
                            ] {
                                ui.selectable_value(&mut self.solver_mode, mode, mode.label());
                            }
                        });

                    let is_solving = self.solver_rx.is_some();
                    if is_solving {
                        ui.spinner();
                        if let Some(t0) = self.solver_started {
                            ui.label(format!("{:.1} s", t0.elapsed().as_secs_f32()));
                        }
                    } else {
                        let run_btn = egui::Button::new(
                            RichText::new("▶ Run Solver")
                                .strong()
                                .color(Color32::from_rgb(20, 32, 24)),
                        )
                        .fill(Color32::from_rgb(88, 222, 138));
                        if ui
                            .add_enabled(self.doc.parsed_input.is_some(), run_btn)
                            .clicked()
                        {
                            self.start_background_solve(ctx.clone());
                        }
                    }

                    ui.separator();

                    if ui
                        .selectable_label(self.section_slicer.enabled, "✂ 3D Section")
                        .on_hover_text("Toggle 3D cutting plane, surface-normal pressure hedgehog, and synchronized 2D section chart")
                        .clicked()
                    {
                        self.section_slicer.enabled = !self.section_slicer.enabled;
                        if self.section_slicer.enabled {
                            self.plots_state.local_kind = LocalChartKind::SectionCut3D;
                            self.plots_state.view_mode = ResultsViewMode::Plots;
                            self.show_bottom_panel = true;
                            self.bottom_tab = BottomTab::Plots;
                        }
                        self.mark_dirty();
                    }

                    ui.separator();

                    for (lbl, preset) in [
                        ("Iso", CameraPreset::Isometric),
                        ("Top", CameraPreset::TopXZ),
                        ("Side", CameraPreset::SideXY),
                        ("Front", CameraPreset::FrontYZ),
                        ("Rear", CameraPreset::RearYZ),
                    ] {
                        if ui.small_button(lbl).clicked() {
                            self.camera.apply_preset(preset);
                        }
                    }
                    if ui.small_button("Fit").clicked() && !self.doc.is_empty() {
                        self.fit_camera_to_scene();
                    }
                    let proj_lbl = if self.camera.orthographic {
                        "Ortho"
                    } else {
                        "Persp"
                    };
                    if ui
                        .selectable_label(self.camera.orthographic, proj_lbl)
                        .on_hover_text("Toggle orthographic / perspective projection (O)")
                        .clicked()
                    {
                        self.camera.orthographic = !self.camera.orthographic;
                    }
                    if ui
                        .small_button("📷 PNG")
                        .on_hover_text("Save 3D viewport render as PNG (works for both geometry & scalar results)")
                        .clicked()
                    {
                        let stem = self.default_stem();
                        self.dialogs.request_native(
                            DialogIntent::SaveScreenshotPng,
                            Some(format!("{stem}_3d.png")),
                            ctx.clone(),
                        );
                    }

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let dock_lbl = if self.show_bottom_panel {
                            "⬇ Hide Dock"
                        } else {
                            "⬆ Show Dock"
                        };
                        if ui.button(dock_lbl).clicked() {
                            self.show_bottom_panel = !self.show_bottom_panel;
                        }
                    });
                });
            });
    }

    fn show_regime_bar(&mut self, ctx: &egui::Context) {
        let n = self.doc.regimes.len();
        if n == 0 {
            return;
        }
        self.active_regime = self.active_regime.min(n - 1);

        egui::TopBottomPanel::top("kse_regime_bar")
            .exact_height(31.0)
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    ui.strong("Regime:");
                    if ui
                        .add_enabled(self.active_regime > 0, egui::Button::new("◀"))
                        .clicked()
                    {
                        self.active_regime -= 1;
                        self.mark_dirty();
                    }

                    let mut idx_1 = self.active_regime + 1;
                    if n > 1
                        && ui
                            .add(egui::Slider::new(&mut idx_1, 1..=n).show_value(true))
                            .changed()
                    {
                        self.active_regime = idx_1 - 1;
                        self.mark_dirty();
                    } else if n == 1 {
                        ui.label("1 / 1");
                    }

                    if ui
                        .add_enabled(self.active_regime + 1 < n, egui::Button::new("▶"))
                        .clicked()
                    {
                        self.active_regime += 1;
                        self.mark_dirty();
                    }

                    ui.separator();

                    let sol = &self.doc.regimes[self.active_regime];
                    let (cx_tot, k_ld) = total_drag_and_ld(
                        sol.wind_coeffs[0],
                        sol.wind_coeffs[1],
                        sol.cx_friction,
                        sol.cx_sky,
                    );
                    ui.label(
                        RichText::new(format!(
                            "M = {:.3}   α = {:+.2}°   β = {:+.2}°   |   CY = {:+.4}   CX_tot = {:.5}   MZ = {:+.5}   CX_ind = {:.5}   K = {:+.2}",
                            sol.regime.mach,
                            sol.regime.alpha_deg,
                            sol.regime.beta_deg,
                            sol.body_coeffs[1],
                            cx_tot,
                            sol.body_coeffs[5],
                            sol.cx_ind,
                            k_ld,
                        ))
                        .monospace()
                        .color(Color32::from_rgb(215, 228, 245)),
                    );
                });
            });
    }

    fn show_status_footer(&mut self, ctx: &egui::Context) {
        egui::TopBottomPanel::bottom("kse_status_footer")
            .exact_height(25.0)
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    if let Some(ref err) = self.error_banner {
                        ui.label(
                            RichText::new(format!("⚠ {err}"))
                                .color(Color32::from_rgb(255, 115, 115))
                                .strong(),
                        );
                        if ui.small_button("✖").clicked() {
                            self.error_banner = None;
                        }
                    } else {
                        ui.label(
                            RichText::new(&self.status_msg)
                                .small()
                                .color(Color32::from_rgb(165, 180, 200)),
                        );
                    }

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        ui.label(
                            RichText::new(format!(
                                "{}  |  Strips: {}  Panels: {}  Overlays: {}  Sym: {}",
                                self.doc.title,
                                self.doc.mesh.strips.len(),
                                self.doc.mesh.panels.len(),
                                self.doc.overlays.len(),
                                if self.doc.mesh.symmetry > 0 {
                                    "Z=0 Half+Mirror"
                                } else {
                                    "Full 3D"
                                }
                            ))
                            .small()
                            .color(Color32::from_rgb(135, 150, 170)),
                        );
                    });
                });
            });
    }

    fn show_left_sidebar(&mut self, ctx: &egui::Context) {
        egui::SidePanel::left("kse_left_sidebar")
            .default_width(282.0)
            .width_range(240.0..=390.0)
            .show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.heading("🎨 Field & Palette");
                    ui.add_space(4.0);

                    let prev_field = self.scalar_field;
                    egui::ComboBox::from_id_salt("scalar_field_combo")
                        .width(ui.available_width() - 8.0)
                        .selected_text(self.scalar_field.label())
                        .show_ui(ui, |ui| {
                            for f in ScalarField::ALL {
                                ui.selectable_value(&mut self.scalar_field, f, f.label());
                            }
                        });
                    if self.scalar_field != prev_field {
                        let (d0, d1) = self.scalar_field.default_range();
                        if !self.colormap.auto_range {
                            self.colormap.min_val = d0;
                            self.colormap.max_val = d1;
                        }
                        self.mark_dirty();
                    }

                    ui.add_space(4.0);
                    let prev_pal = self.colormap.kind;
                    egui::ComboBox::from_id_salt("palette_kind_combo")
                        .width(ui.available_width() - 8.0)
                        .selected_text(self.colormap.kind.label())
                        .show_ui(ui, |ui| {
                            for pk in PaletteKind::ALL_BUILTINS {
                                ui.selectable_value(&mut self.colormap.kind, pk, pk.label());
                            }
                            if !self.colormap.custom_stops.is_empty() {
                                ui.selectable_value(
                                    &mut self.colormap.kind,
                                    PaletteKind::CustomCfg,
                                    format!("Custom ({})", self.colormap.custom_name),
                                );
                            }
                        });
                    if self.colormap.kind != prev_pal {
                        if !self.colormap.auto_range
                            && matches!(
                                self.scalar_field,
                                ScalarField::Cp
                                    | ScalarField::NegCp
                                    | ScalarField::CpIncompressible
                            )
                            && let Some((lo, hi)) = self.colormap.kind.native_range() {
                                self.colormap.min_val = lo;
                                self.colormap.max_val = hi;
                            }
                        self.mark_dirty();
                    }

                    ui.horizontal(|ui| {
                        if ui
                            .checkbox(&mut self.colormap.auto_range, "Auto Range")
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui.small_button("Load .CFG").clicked() {
                            self.dialogs
                                .request_native(DialogIntent::OpenCfg, None, ctx.clone());
                        }
                        if ui.small_button("BORDER").clicked() {
                            self.show_border_window = true;
                        }
                    });

                    ui.horizontal(|ui| {
                        ui.label("Min:");
                        if ui
                            .add_enabled(
                                !self.colormap.auto_range,
                                egui::DragValue::new(&mut self.colormap.min_val).speed(0.02),
                            )
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        ui.label("Max:");
                        if ui
                            .add_enabled(
                                !self.colormap.auto_range,
                                egui::DragValue::new(&mut self.colormap.max_val).speed(0.02),
                            )
                            .changed()
                        {
                            self.mark_dirty();
                        }
                    });

                    ui.horizontal(|ui| {
                        if ui.checkbox(&mut self.colormap.invert, "Invert").changed() {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(&mut self.colormap.stepped, "Stepped")
                            .changed()
                        {
                            self.mark_dirty();
                        }
                        if ui
                            .checkbox(&mut self.colormap.grayscale, "B&W")
                            .on_hover_text("Grayscale colormap for monochrome report printing")
                            .changed()
                        {
                            self.mark_dirty();
                        }
                    });

                    ui.horizontal(|ui| {
                        ui.checkbox(&mut self.colormap.show_isolines, "Isolines");
                        if self.colormap.show_isolines {
                            ui.add(
                                egui::Slider::new(&mut self.colormap.isoline_count, 4..=40)
                                    .text("lvls"),
                            );
                        }
                    });

                    ui.separator();

                    // 2. 3D Layers
                    ui.heading("📐 3D View Layers");
                    ui.add_space(4.0);
                    let mut changed = false;
                    changed |= ui
                        .checkbox(&mut self.scene_settings.show_surface, "Shaded Surface")
                        .changed();
                    changed |= ui
                        .checkbox(
                            &mut self.scene_settings.smooth_shading,
                            "Smooth Gouraud Shading",
                        )
                        .changed();
                    changed |= ui
                        .checkbox(&mut self.scene_settings.show_wireframe, "Panel Wireframe (W)")
                        .changed();
                    if self.doc.mesh.symmetry > 0 {
                        changed |= ui
                            .checkbox(
                                &mut self.scene_settings.mirror_symmetry,
                                "Mirror Z = 0 (Full Aircraft)",
                            )
                            .changed();
                    }
                    changed |= ui
                        .checkbox(&mut self.scene_settings.show_wake, "Vortex Wake")
                        .changed();
                    ui.checkbox(&mut self.scene_settings.lighting, "3D Lighting (L)");

                    // Model-present physics layers (shown dynamically when defined in the active model)
                    let active_sol = self.doc.regimes.get(self.active_regime);
                    let has_streamlines = active_sol
                        .map(|s| !s.streamline_results.is_empty())
                        .unwrap_or(false)
                        || self
                            .doc
                            .parsed_input
                            .as_ref()
                            .map(|p| p.regimes.iter().any(|r| !r.streamline_bands.is_empty()))
                            .unwrap_or(false);
                    if has_streamlines {
                        changed |= ui
                            .checkbox(
                                &mut self.scene_settings.show_streamlines,
                                "Streamlines (lnT)",
                            )
                            .changed();
                    }

                    let has_probes = active_sol
                        .map(|s| !s.probe_results.is_empty())
                        .unwrap_or(false)
                        || self
                            .doc
                            .parsed_input
                            .as_ref()
                            .map(|p| p.regimes.iter().any(|r| !r.probes.is_empty()))
                            .unwrap_or(false);
                    if has_probes {
                        changed |= ui
                            .checkbox(
                                &mut self.scene_settings.show_probes,
                                "Field Velocity Probes (plV)",
                            )
                            .changed();
                    }

                    if !self.doc.mesh.jets.is_empty() {
                        changed |= ui
                            .checkbox(
                                &mut self.scene_settings.show_jets,
                                "Propeller Slipstreams (IT=4)",
                            )
                            .changed();
                    }

                    let has_ground = self
                        .doc
                        .parsed_input
                        .as_ref()
                        .map(|p| p.config.ground_effect > 0)
                        .unwrap_or(false)
                        || active_sol
                            .map(|s| s.regime.ground_height.abs() > 1.0e-4)
                            .unwrap_or(false);
                    if has_ground {
                        changed |= ui
                            .checkbox(&mut self.scene_settings.show_ground, "Ground Plane (ekR)")
                            .changed();
                    }

                    // Compact inline 3D Section Slicer controls directly in sidebar when enabled
                    if self.section_slicer.enabled && !self.doc.is_empty() {
                        let (bmin, bmax) =
                            compute_mesh_bounds(&self.doc, self.scene_settings.mirror_symmetry);
                        let (c_min, c_max) = match self.section_slicer.axis {
                            SectionAxis::SpanZ => (bmin[2], bmax[2]),
                            SectionAxis::StationX => (bmin[0], bmax[0]),
                            SectionAxis::WaterlineY => (bmin[1], bmax[1]),
                        };
                        let safe_max = if (c_max - c_min).abs() < 1.0e-4 {
                            c_min + 1.0
                        } else {
                            c_max
                        };
                        egui::CollapsingHeader::new("✂ 3D Section Slicer")
                            .default_open(true)
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    for ax in SectionAxis::ALL {
                                        if ui
                                            .selectable_value(
                                                &mut self.section_slicer.axis,
                                                ax,
                                                ax.coord_name(),
                                            )
                                            .changed()
                                        {
                                            let (lo, hi) = match ax {
                                                SectionAxis::SpanZ => (bmin[2], bmax[2]),
                                                SectionAxis::StationX => (bmin[0], bmax[0]),
                                                SectionAxis::WaterlineY => (bmin[1], bmax[1]),
                                            };
                                            self.section_slicer.coordinate = 0.5 * (lo + hi);
                                            changed = true;
                                        }
                                    }
                                });
                                changed |= ui
                                    .add(
                                        egui::Slider::new(
                                            &mut self.section_slicer.coordinate,
                                            c_min..=safe_max,
                                        )
                                        .step_by(0.005),
                                    )
                                    .changed();
                                ui.horizontal(|ui| {
                                    ui.label("Scale:");
                                    changed |= ui
                                        .add(
                                            egui::DragValue::new(&mut self.section_slicer.scale_1)
                                                .speed(0.02)
                                                .range(-5.0..=5.0),
                                        )
                                        .changed();
                                    changed |= ui
                                        .checkbox(&mut self.section_slicer.one_size, "Uniform")
                                        .changed();
                                });
                                changed |= ui
                                    .checkbox(
                                        &mut self.section_slicer.show_normal_graph,
                                        "3D Pressure Hedgehog",
                                    )
                                    .changed();
                                ui.horizontal(|ui| {
                                    changed |= ui
                                        .checkbox(
                                            &mut self.section_slicer.show_section_line,
                                            "Contour",
                                        )
                                        .changed();
                                    changed |= ui
                                        .checkbox(
                                            &mut self.section_slicer.show_cutting_plane,
                                            "Frame",
                                        )
                                        .changed();
                                    changed |= ui
                                        .checkbox(&mut self.section_slicer.show_plane_axes, "Axes")
                                        .changed();
                                });
                            });
                    }

                    egui::CollapsingHeader::new("Advanced Overlays")
                        .default_open(false)
                        .show(ui, |ui| {
                            changed |= ui
                                .checkbox(
                                    &mut self.scene_settings.show_velocities,
                                    "Surface Velocity Vectors V",
                                )
                                .changed();
                            changed |= ui
                                .checkbox(&mut self.scene_settings.show_normals, "Panel Normals")
                                .changed();
                            changed |= ui
                                .checkbox(&mut self.scene_settings.show_axes, "Axes & CG Marker")
                                .changed();
                            changed |= ui
                                .checkbox(
                                    &mut self.scene_settings.show_node_numbers,
                                    "3D Panel Numbers",
                                )
                                .changed();
                            changed |= ui
                                .checkbox(
                                    &mut self.scene_settings.show_node_values,
                                    "3D Panel Values",
                                )
                                .changed();
                        });

                    ui.horizontal(|ui| {
                        ui.label("Background:");
                        if ui
                            .color_edit_button_srgb(&mut self.scene_settings.bg_rgb)
                            .changed()
                        {
                            changed = true;
                        }
                        if ui.small_button("Dark").clicked() {
                            self.scene_settings.bg_rgb = [15, 19, 26];
                            changed = true;
                        }
                        if ui.small_button("White").clicked() {
                            self.scene_settings.bg_rgb = [255, 255, 255];
                            changed = true;
                        }
                    });

                    if changed {
                        self.mark_dirty();
                    }

                    ui.separator();

                    // 3. Elements visibility tree
                    ui.horizontal(|ui| {
                        ui.heading("✈ Elements");
                        if !self.scene_settings.hidden_elements.is_empty()
                            && ui.small_button("Show All").clicked()
                        {
                            self.scene_settings.hidden_elements.clear();
                            self.mark_dirty();
                        }
                    });
                    let mut elem_changed = false;
                    if self.doc.elements.is_empty() {
                        ui.label(
                            RichText::new("No model loaded")
                                .small()
                                .color(Color32::from_rgb(125, 138, 158)),
                        );
                    }
                    for el in &self.doc.elements {
                        let mut vis = !self.scene_settings.hidden_elements.contains(&el.id);
                        if ui
                            .checkbox(&mut vis, format!("{} ({})", el.name, el.panel_count))
                            .changed()
                        {
                            if vis {
                                self.scene_settings.hidden_elements.remove(&el.id);
                            } else {
                                self.scene_settings.hidden_elements.insert(el.id);
                            }
                            elem_changed = true;
                        }
                    }
                    if elem_changed {
                        self.mark_dirty();
                    }

                    // 4. Picked Panel Inspector (`Panel Info`)
                    if let Some(pick) = self.selected_panel
                        && let Some(panel) = self.doc.mesh.panels.get(pick.panel_idx).copied() {
                            ui.separator();
                            ui.horizontal(|ui| {
                                ui.heading("🔍 Panel Info");
                                if ui.small_button("Clear").clicked() {
                                    self.selected_panel = None;
                                    self.mark_dirty();
                                }
                            });
                            let side = if pick.mirrored_side {
                                "Port (-Z mirror)"
                            } else {
                                "Starboard (+Z)"
                            };
                            egui::Grid::new("panel_info_grid")
                                .num_columns(2)
                                .spacing([10.0, 3.0])
                                .show(ui, |ui| {
                                    ui.label("Panel / Strip:");
                                    ui.monospace(format!(
                                        "#{} / IBLOCK #{}",
                                        pick.panel_idx + 1,
                                        pick.strip_idx + 1
                                    ));
                                    ui.end_row();

                                    ui.label("Side / Surf:");
                                    ui.monospace(format!(
                                        "{side}, {}",
                                        if panel.is_lower_surface {
                                            "Lower"
                                        } else {
                                            "Upper"
                                        }
                                    ));
                                    ui.end_row();

                                    ui.label("Centroid:");
                                    let z_disp = if pick.mirrored_side {
                                        -panel.centroid.z
                                    } else {
                                        panel.centroid.z
                                    };
                                    ui.monospace(format!(
                                        "({:.3}, {:.3}, {:.3})",
                                        panel.centroid.x, panel.centroid.y, z_disp
                                    ));
                                    ui.end_row();

                                    ui.label("Area:");
                                    ui.monospace(format!("{:.5} m²", panel.area));
                                    ui.end_row();

                                    if let Some(sol) = self.doc.regimes.get(self.active_regime) {
                                        if let Some(pf) = sol.panel_flows.get(pick.panel_idx) {
                                            ui.label("Cp / |V|:");
                                            ui.monospace(format!(
                                                "{:+.4}  /  {:.4}",
                                                pf.cp,
                                                pf.velocity.norm()
                                            ));
                                            ui.end_row();

                                            ui.label("(U, V, W):");
                                            ui.monospace(format!(
                                                "({:+.4}, {:+.4}, {:+.4})",
                                                pf.velocity.x, pf.velocity.y, pf.velocity.z
                                            ));
                                            ui.end_row();

                                            ui.label("Vn:");
                                            ui.monospace(format!("{:+.3e}", pf.vn));
                                            ui.end_row();
                                        }
                                        if let Some(sa) = sol.strip_aero.get(pick.strip_idx) {
                                            ui.label("Strip CY / CN:");
                                            ui.monospace(format!("{:+.4}  /  {:+.4}", sa.cy, sa.cn));
                                            ui.end_row();
                                        }
                                    }
                                });
                        }
                });
            });
    }

    fn show_bottom_dock(&mut self, ctx: &egui::Context) {
        let win_h = ctx.screen_rect().height().max(480.0);
        let max_allowed = (win_h - 125.0).max(240.0);
        let target_max_h = (win_h * 0.74).clamp(240.0, max_allowed);

        let panel = if self.dock_maximized {
            egui::TopBottomPanel::bottom("kse_bottom_dock_maximized")
                .resizable(false)
                .exact_height(target_max_h)
        } else {
            let min_h = 200.0_f32.min(max_allowed);
            let default_h = 340.0_f32.min(max_allowed);
            egui::TopBottomPanel::bottom("kse_bottom_dock")
                .resizable(true)
                .default_height(default_h)
                .height_range(min_h..=max_allowed.clamp(min_h + 10.0, 620.0))
        };

        panel.show(ctx, |ui| {
            let tab_bar_w = ui.available_width();
            let max_btn_w = 104.0;
            let tabs_w = (tab_bar_w - max_btn_w - 8.0).max(180.0);
            ui.horizontal(|ui| {
                egui::ScrollArea::horizontal()
                    .id_salt("kse_dock_tabs_scroll")
                    .max_width(tabs_w)
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.selectable_value(
                                &mut self.bottom_tab,
                                BottomTab::Plots,
                                "📈 Results",
                            );
                            ui.selectable_value(
                                &mut self.bottom_tab,
                                BottomTab::GeometryStudio,
                                "📐 3D Geometry",
                            );
                            ui.selectable_value(
                                &mut self.bottom_tab,
                                BottomTab::Mechanization,
                                "✈ Flaps & Controls",
                            );
                            ui.selectable_value(
                                &mut self.bottom_tab,
                                BottomTab::AirfoilStudio,
                                "✏ 2D Airfoils",
                            );
                            ui.selectable_value(
                                &mut self.bottom_tab,
                                BottomTab::RegimesAndPhysics,
                                "🔧 Flight & Physics",
                            );
                            ui.selectable_value(
                                &mut self.bottom_tab,
                                BottomTab::SceneAndInDeck,
                                "🔬 Scene & .in Deck",
                            );
                        });
                    });

                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let max_lbl = if self.dock_maximized {
                        "⬇ Restore"
                    } else {
                        "⬆ Maximize"
                    };
                    if ui
                        .button(max_lbl)
                        .on_hover_text(
                            "Expand bottom engineering dock to ~74% window height for detailed charting & airfoil editing",
                        )
                        .clicked()
                    {
                        self.dock_maximized = !self.dock_maximized;
                    }
                });
            });
            ui.separator();

            match self.bottom_tab {
                BottomTab::Plots => {
                    match self.plots_state.view_mode {
                        ResultsViewMode::Table => {
                            if !self.doc.regimes.is_empty() {
                                show_plots_comparison_bar(ui, &self.doc, &mut self.plots_state);
                                ui.add_space(2.0);
                            }
                            self.show_polar_table(ui, ctx);
                        }
                        ResultsViewMode::Split if !self.doc.regimes.is_empty() => {
                            show_plots_comparison_bar(ui, &self.doc, &mut self.plots_state);
                            ui.add_space(2.0);
                            let avail_w = ui.available_width();
                            let avail_h = ui.available_height().max(130.0);
                            let left_w = ((avail_w - 14.0) * 0.46).max(220.0);
                            let right_w = (avail_w - left_w - 14.0).max(220.0);
                            let mut split_cg_delta = None;
                            ui.allocate_ui_with_layout(
                                Vec2::new(avail_w, avail_h),
                                Layout::left_to_right(Align::Min),
                                |ui| {
                                    split_cg_delta = show_polar_chart_pane(
                                        ui,
                                        &self.doc,
                                        self.document_revision,
                                        self.active_regime,
                                        &mut self.plots_state,
                                        left_w,
                                        avail_h,
                                    );
                                    ui.separator();
                                    ui.allocate_ui_with_layout(
                                        Vec2::new(right_w, avail_h),
                                        Layout::top_down(Align::Min),
                                        |ui| {
                                            ui.set_min_height(avail_h);
                                            self.show_polar_table(ui, ctx);
                                        },
                                    );
                                },
                            );
                            if let Some(dxc) = split_cg_delta {
                                self.apply_live_cg_x_shift(dxc);
                            }
                        }
                        ResultsViewMode::Plots | ResultsViewMode::Split => {
                            let prev_strip = self.selected_strip;
                            let bounds =
                                compute_mesh_bounds(&self.doc, self.scene_settings.mirror_symmetry);
                            let plot_out = show_plots_panel(
                                ui,
                                &self.doc,
                                self.document_revision,
                                self.active_regime,
                                &mut self.selected_strip,
                                &mut self.plots_state,
                                self.scalar_field,
                                &mut self.section_slicer,
                                &self.section_cut,
                                bounds,
                                &self.structural_cfg,
                            );
                            if let Some(dxc) = plot_out.cg_x_delta {
                                self.apply_live_cg_x_shift(dxc);
                            }
                            if self.selected_strip != prev_strip || plot_out.section_changed {
                                self.mark_dirty();
                            }
                        }
                    }

                    if let Some(pending) = self.plots_state.pending_chart_png.take() {
                        let suggested = format!("{}_{}", self.default_stem(), pending.suggested_name);
                        self.pending_chart_png = Some(pending);
                        self.dialogs.request_native(
                            DialogIntent::SaveChartPng,
                            Some(suggested),
                            ctx.clone(),
                        );
                    }
                }
                BottomTab::GeometryStudio => {
                    let is_solving = self.solver_rx.is_some();
                    let geom_out = show_geometry_studio_tab(
                        ui,
                        self.doc.parsed_input.as_ref(),
                        &mut self.geometry_studio,
                        is_solving,
                    );
                    if geom_out.request_new_wing {
                        self.new_parametric_wing(ctx);
                    } else if let Some(updated_inp) = geom_out.modified_input {
                        self.apply_parsed_input_update(updated_inp, true);
                        if let Some(msg) = geom_out.status_msg {
                            self.status_msg = msg;
                        }
                    }
                    if let Some(err) = geom_out.error_msg {
                        self.error_banner = Some(err);
                    }
                    if geom_out.request_solve {
                        self.start_background_solve(ctx.clone());
                    }
                }
                BottomTab::Mechanization => {
                    self.show_mechanization_tab(ui, ctx);
                }
                BottomTab::AirfoilStudio => {
                    self.show_airfoil_studio_host(ui, ctx);
                }
                BottomTab::RegimesAndPhysics => {
                    self.show_regimes_and_physics_tab(ui, ctx);
                }
                BottomTab::SceneAndInDeck => {
                    self.show_scene_and_in_deck_tab(ui, ctx);
                }
            }
        });
    }

    /// Synchronize `doc.parsed_input`, `editor_buffer`, `mech_working_base`, and (when `rebuild_mesh`
    /// is true) the 3D `AircraftMesh` after a GUI edit in `2D Airfoils` or `Regimes & Physics`.
    /// Always invalidates stale aerodynamic results and any in-flight solver job.
    pub fn apply_parsed_input_update(&mut self, updated: PansymInput, rebuild_mesh: bool) {
        self.invalidate_solver_jobs();
        self.input_revision = self.input_revision.wrapping_add(1);
        self.solved_revision = None;
        if matches!(self.doc.source, DocumentSource::InputDeck(Some(_))) {
            self.modified_from_disk_source = true;
        }
        let serialized = match serialize_input_to_in_str(&updated) {
            Ok(s) => s,
            Err(e) => {
                self.error_banner = Some(format!("Cannot serialize modified .in deck: {e}"));
                return;
            }
        };
        if rebuild_mesh {
            self.doc.mesh = build_aircraft_mesh(&updated);
            self.doc.refresh_element_summaries();
            self.selected_panel = None;
            self.selected_strip = select_default_wing_strip(&self.doc.mesh.strips);
            self.diagnostics_report = None;
        }
        // Any change to geometry, regimes, Reynolds, Mach, wake, or physics invalidates prior solutions.
        self.doc.regimes.clear();
        self.active_regime = 0;
        self.editor_buffer = serialized.clone();
        self.doc.in_text = serialized;
        self.mech_working_base = Some(updated.clone());
        if self.mech_committed_devices.is_empty() {
            self.mech_original_input = Some(updated.clone());
        }
        self.doc.parsed_input = Some(updated);
        self.status_msg =
            "Inputs updated — press Run Solver (F5) to recompute aerodynamic results.".into();
        self.mark_dirty();
    }

    fn show_airfoil_studio_host(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        let Some(mut inp) = self.doc.parsed_input.clone() else {
            ui.horizontal(|ui| {
                ui.colored_label(
                    Color32::from_rgb(255, 200, 96),
                    "⚠ 2D Airfoil Studio requires an editable .in aircraft or wing model.",
                );
                if ui.button("✨ Load Falcon 3D UAV").clicked() {
                    self.load_falcon_showcase(ctx);
                    self.bottom_tab = BottomTab::AirfoilStudio;
                }
            });
            return;
        };

        let is_solving = self.solver_rx.is_some();
        let act = show_airfoil_studio_tab(ui, &mut inp, &mut self.airfoil_studio, is_solving);

        if act.geometry_modified {
            self.apply_parsed_input_update(inp, true);
            if !self.airfoil_studio.last_note.is_empty() {
                self.status_msg = self.airfoil_studio.last_note.clone();
            } else {
                self.status_msg = format!(
                    "Live 2D airfoil edit applied — 3D mesh updated ({} strips, {} panels).",
                    self.doc.mesh.strips.len(),
                    self.doc.mesh.panels.len()
                );
            }
        }
        if act.request_import_dat {
            self.dialogs
                .request_native(DialogIntent::ImportAirfoilDat, None, ctx.clone());
        }
        if act.request_export_dat {
            let af_slug = self
                .doc
                .parsed_input
                .as_ref()
                .and_then(|p| {
                    p.airfoils
                        .iter()
                        .find(|a| a.id == self.airfoil_studio.active_airfoil_id)
                })
                .map(|a| {
                    let s: String = a
                        .name
                        .chars()
                        .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
                        .collect();
                    let trimmed = s.trim_matches('_').to_string();
                    if trimmed.is_empty() {
                        format!("airfoil_{}", a.id)
                    } else {
                        trimmed
                    }
                })
                .unwrap_or_else(|| "airfoil".into());
            self.dialogs.request_native(
                DialogIntent::ExportAirfoilDat,
                Some(format!("{af_slug}.dat")),
                ctx.clone(),
            );
        }
        if act.request_run_solver {
            self.start_background_solve(ctx.clone());
        }
    }

    fn show_regimes_and_physics_tab(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        let Some(mut inp) = self.doc.parsed_input.clone() else {
            ui.horizontal(|ui| {
                ui.colored_label(
                    Color32::from_rgb(255, 200, 96),
                    "⚠ Regimes & Physics requires an editable .in aircraft or wing model.",
                );
                if ui.button("✨ Load Falcon 3D UAV").clicked() {
                    self.load_falcon_showcase(ctx);
                    self.bottom_tab = BottomTab::RegimesAndPhysics;
                }
            });
            return;
        };

        let mut cfg_changed = false;
        let mut mesh_changed = false;
        let mut trigger_solve = false;
        let is_solving = self.solver_rx.is_some();

        let avail_w = ui.available_width().max(520.0);
        let avail_h = ui.available_height().max(145.0);
        let left_w = (avail_w * 0.44).clamp(270.0, 560.0);
        let right_w = (avail_w - left_w - 14.0).max(240.0);

        ui.allocate_ui_with_layout(
            Vec2::new(avail_w, avail_h),
            Layout::left_to_right(Align::Min),
            |ui| {
                // LEFT COLUMN: Physics Flags (neL, ekR, viS, itR, suM) & Reference Geometry (Sk, Bk, Lk, CG)
                ui.allocate_ui_with_layout(
                    Vec2::new(left_w, avail_h),
                    Layout::top_down(Align::Min),
                    |ui| {
                        ui.set_min_height(avail_h);
                        egui::ScrollArea::vertical()
                            .id_salt("kse_regimes_physics_left_scroll")
                            .auto_shrink([false, false])
                            .min_scrolled_height(avail_h)
                            .max_height(avail_h)
                            .show(ui, |ui| {
                        ui.horizontal_wrapped(|ui| {
                            ui.strong("🌀 Wake, Ground & Viscous Physics");
                            let wake_btn = egui::Button::new(
                                RichText::new("🌀 Solve 3D Rolled-Up Wake (neL = 1)")
                                    .strong()
                                    .color(Color32::from_rgb(16, 26, 38)),
                            )
                            .fill(Color32::from_rgb(104, 198, 255));
                            if ui
                                .add_enabled(!is_solving, wake_btn)
                                .on_hover_text(
                                    "Enable nonlinear free-wake rollup (neL = 1), turn on 3D Vortex Wake layer, and run solver",
                                )
                                .clicked()
                            {
                                inp.config.nonlinear_wake = 1;
                                if inp.ref_dims.wake_step <= 1.0e-5 {
                                    inp.ref_dims.wake_step = 0.25;
                                }
                                if inp.ref_dims.wake_x_end <= 1.0e-5 {
                                    inp.ref_dims.wake_x_end = 15.0;
                                }
                                self.scene_settings.show_wake = true;
                                cfg_changed = true;
                                trigger_solve = true;
                            }
                        });

                        let mut nel_bool = inp.config.nonlinear_wake > 0;
                        if ui
                            .checkbox(
                                &mut nel_bool,
                                "Nonlinear 3D Free-Wake Rollup (neL = 1)",
                            )
                            .on_hover_text(
                                "Relaxes trailing vortex filaments along local 3D velocity field instead of a rigid flat wake",
                            )
                            .changed()
                        {
                            inp.config.nonlinear_wake = if nel_bool { 1 } else { 0 };
                            if nel_bool {
                                self.scene_settings.show_wake = true;
                            }
                            cfg_changed = true;
                        }

                        let mut ekr_bool = inp.config.ground_effect > 0;
                        if ui
                            .checkbox(
                                &mut ekr_bool,
                                "Ground-Effect Mirror Image Plane (ekR = 1)",
                            )
                            .on_hover_text(
                                "Models aerodynamic ground effect using an image vortex plane Y = Hekr (e.g. Hekr = -0.8 m below aircraft)",
                            )
                            .changed()
                        {
                            inp.config.ground_effect = if ekr_bool { 1 } else { 0 };
                            if ekr_bool {
                                self.scene_settings.show_ground = true;
                                for r in &mut inp.regimes {
                                    if r.ground_height.abs() < 1.0e-4 {
                                        r.ground_height = -1.0;
                                    }
                                }
                            }
                            cfg_changed = true;
                        }

                        let mut sum_bool = inp.config.symmetry > 0;
                        if ui
                            .checkbox(
                                &mut sum_bool,
                                "Half-Span Symmetry Plane Z = 0 (suM = 1)",
                            )
                            .on_hover_text(
                                "Uncheck (suM = 0) only when solving full-span asymmetric models (e.g. differential ailerons)",
                            )
                            .changed()
                        {
                            inp.config.symmetry = if sum_bool { 1 } else { 0 };
                            cfg_changed = true;
                            mesh_changed = true;
                        }

                        egui::Grid::new("kse_physics_params_grid")
                            .num_columns(4)
                            .spacing([8.0, 4.0])
                            .show(ui, |ui| {
                                ui.label("Viscous iters (viS):")
                                    .on_hover_text("Integral boundary-layer coupling passes (0 = inviscid, 1..5 = viscous)");
                                let mut vis = inp.config.viscous_iters.abs();
                                if ui
                                    .add(egui::DragValue::new(&mut vis).range(0..=12))
                                    .changed()
                                {
                                    inp.config.viscous_iters = vis;
                                    cfg_changed = true;
                                }

                                ui.label("Outer iters (itR):")
                                    .on_hover_text("Outer slipstream / wake coupling iterations");
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut inp.config.outer_iters)
                                            .range(0..=15),
                                    )
                                    .changed()
                                {
                                    cfg_changed = true;
                                }
                                ui.end_row();

                                ui.label("Wake step dp, m:");
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut inp.ref_dims.wake_step)
                                            .speed(0.02)
                                            .range(0.02..=20.0),
                                    )
                                    .changed()
                                {
                                    cfg_changed = true;
                                }

                                ui.label("Wake limit xend:");
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut inp.ref_dims.wake_x_end)
                                            .speed(0.5)
                                            .range(1.0..=200.0),
                                    )
                                    .changed()
                                {
                                    cfg_changed = true;
                                }
                                ui.end_row();

                                ui.label("Wake angle ANGPEL°:");
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut inp.wake_angle_deg)
                                            .speed(0.25)
                                            .range(-30.0..=30.0),
                                    )
                                    .changed()
                                {
                                    cfg_changed = true;
                                    mesh_changed = true;
                                }
                                ui.label("");
                                ui.label("");
                                ui.end_row();
                            });

                        ui.separator();
                        ui.horizontal(|ui| {
                            ui.strong("📐 Reference Dimensions & CG");
                            let mut auto_ref = inp.config.ref_dims_mode < 0;
                            if ui
                                .checkbox(&mut auto_ref, "Auto Sk/Bk/Lk (chR = -1)")
                                .on_hover_text(
                                    "Automatically integrate reference area Sk, MAC Bk, and span Lk from main wing",
                                )
                                .changed()
                            {
                                inp.config.ref_dims_mode = if auto_ref { -1 } else { 1 };
                                cfg_changed = true;
                            }
                        });

                        egui::Grid::new("kse_ref_dims_grid")
                            .num_columns(6)
                            .spacing([6.0, 4.0])
                            .show(ui, |ui| {
                                ui.label("Sk, m²:");
                                cfg_changed |= ui
                                    .add(
                                        egui::DragValue::new(&mut inp.ref_dims.ref_area)
                                            .speed(0.05)
                                            .range(0.001..=5000.0),
                                    )
                                    .changed();
                                ui.label("Bk, m:");
                                cfg_changed |= ui
                                    .add(
                                        egui::DragValue::new(&mut inp.ref_dims.ref_chord)
                                            .speed(0.01)
                                            .range(0.001..=200.0),
                                    )
                                    .changed();
                                ui.label("Lk, m:");
                                cfg_changed |= ui
                                    .add(
                                        egui::DragValue::new(&mut inp.ref_dims.ref_span)
                                            .speed(0.05)
                                            .range(0.001..=500.0),
                                    )
                                    .changed();
                                ui.end_row();

                                ui.label("Xc, m:");
                                cfg_changed |= ui
                                    .add(egui::DragValue::new(&mut inp.ref_dims.cg.x).speed(0.01))
                                    .changed();
                                ui.label("Yc, m:");
                                cfg_changed |= ui
                                    .add(egui::DragValue::new(&mut inp.ref_dims.cg.y).speed(0.01))
                                    .changed();
                                ui.label("Zc, m:");
                                cfg_changed |= ui
                                    .add(egui::DragValue::new(&mut inp.ref_dims.cg.z).speed(0.01))
                                    .changed();
                                ui.end_row();
                            });

                        ui.separator();
                        // 1-Click 3D Off-Body Streamline Rake (`lnT = 1`)
                        ui.horizontal_wrapped(|ui| {
                            let mut sl_on = inp.config.streamline_flag > 0;
                            if ui
                                .checkbox(&mut sl_on, "🌊 3D Streamline Rake (lnT)")
                                .on_hover_text(
                                    "Trace 3D off-body streamlines over the wing, flap slot, and wingtip vortex",
                                )
                                .changed()
                            {
                                if sl_on {
                                    let band = build_streamline_band_for_mesh(
                                        &self.doc.mesh,
                                        self.regimes_gui.streamline_preset,
                                    );
                                    inp.config.streamline_flag = 1;
                                    for r in &mut inp.regimes {
                                        r.streamline_bands = vec![band.clone()];
                                    }
                                    self.scene_settings.show_streamlines = true;
                                } else {
                                    inp.config.streamline_flag = 0;
                                    for r in &mut inp.regimes {
                                        r.streamline_bands.clear();
                                    }
                                }
                                cfg_changed = true;
                            }
                            egui::ComboBox::from_id_salt("streamline_rake_preset")
                                .selected_text(self.regimes_gui.streamline_preset.label())
                                .show_ui(ui, |ui| {
                                    for p in StreamlineRakePreset::ALL {
                                        if ui
                                            .selectable_value(
                                                &mut self.regimes_gui.streamline_preset,
                                                p,
                                                p.label(),
                                            )
                                            .changed()
                                            && inp.config.streamline_flag > 0
                                        {
                                            let band =
                                                build_streamline_band_for_mesh(&self.doc.mesh, p);
                                            for r in &mut inp.regimes {
                                                r.streamline_bands = vec![band.clone()];
                                            }
                                            self.scene_settings.show_streamlines = true;
                                            cfg_changed = true;
                                        }
                                    }
                                });
                        });

                        ui.separator();
                        // Built-in ICAO ISA Standard Atmosphere Calculator (`H, M/V -> ρ, a, q_inf, Re`)
                        let bk_ref = inp.ref_dims.ref_chord.max(0.01);
                        let isa_cond = if self.regimes_gui.isa_use_speed_mps {
                            IsaFlightCondition::from_altitude_and_speed(
                                self.regimes_gui.isa_altitude_m,
                                self.regimes_gui.isa_speed_mps,
                                bk_ref,
                            )
                        } else {
                            IsaFlightCondition::from_altitude_and_mach(
                                self.regimes_gui.isa_altitude_m,
                                self.regimes_gui.sweep_mach,
                                bk_ref,
                            )
                        };
                        ui.horizontal_wrapped(|ui| {
                            ui.strong("🌐 ISA Atmosphere:");
                            ui.label("H:");
                            ui.add(
                                egui::DragValue::new(&mut self.regimes_gui.isa_altitude_m)
                                    .speed(50.0)
                                    .range(-500.0..=20_000.0)
                                    .suffix(" m"),
                            );
                            ui.selectable_value(
                                &mut self.regimes_gui.isa_use_speed_mps,
                                false,
                                "Mach",
                            );
                            ui.selectable_value(
                                &mut self.regimes_gui.isa_use_speed_mps,
                                true,
                                "V (m/s)",
                            );
                            if self.regimes_gui.isa_use_speed_mps {
                                ui.add(
                                    egui::DragValue::new(&mut self.regimes_gui.isa_speed_mps)
                                        .speed(1.0)
                                        .range(1.0..=320.0)
                                        .suffix(" m/s"),
                                );
                            } else {
                                ui.add(
                                    egui::DragValue::new(&mut self.regimes_gui.sweep_mach)
                                        .speed(0.01)
                                        .range(0.01..=0.92),
                                );
                            }
                        });
                        ui.horizontal_wrapped(|ui| {
                            ui.label(
                                RichText::new(format!(
                                    "ρ={:.4} kg/m³ | a={:.1} m/s | M={:.3} | V={:.1} m/s | q={:.0} Pa | Re={:.2}×10⁶",
                                    isa_cond.isa.density_kg_m3,
                                    isa_cond.isa.speed_of_sound_mps,
                                    isa_cond.mach,
                                    isa_cond.airspeed_mps,
                                    isa_cond.dynamic_pressure_pa,
                                    isa_cond.reynolds_millions
                                ))
                                .small()
                                .color(Color32::from_rgb(138, 212, 255)),
                            );
                            if ui
                                .small_button("Apply to Regimes & Structural q")
                                .on_hover_text(
                                    "Set Mach and Re(10^6) on all active flight regimes and update structural dynamic pressure q_inf",
                                )
                                .clicked()
                            {
                                self.regimes_gui.sweep_mach =
                                    (isa_cond.mach * 1000.0).round() / 1000.0;
                                self.regimes_gui.sweep_re_millions =
                                    (isa_cond.reynolds_millions * 100.0).round() / 100.0;
                                self.structural_cfg.dynamic_pressure_pa =
                                    isa_cond.dynamic_pressure_pa;
                                for r in &mut inp.regimes {
                                    r.mach = self.regimes_gui.sweep_mach;
                                    r.reynolds_millions = self.regimes_gui.sweep_re_millions;
                                }
                                cfg_changed = true;
                            }
                        });
                    });
                },
                );

                ui.separator();

                // RIGHT COLUMN: Multi-Axis Polar Sweep Generator (Alpha/Beta/Mach/H_ekr) + Editable Flight Regimes
                ui.allocate_ui_with_layout(
                    Vec2::new(right_w, avail_h),
                    Layout::top_down(Align::Min),
                    |ui| {
                        ui.set_min_height(avail_h);
                        ui.horizontal_wrapped(|ui| {
                    ui.strong("⚡ Sweep:");
                    let prev_axis = self.regimes_gui.sweep_axis;
                    egui::ComboBox::from_id_salt("sweep_axis_combo")
                        .width(105.0)
                        .selected_text(self.regimes_gui.sweep_axis.label())
                        .show_ui(ui, |ui| {
                            for ax in SweepAxisMode::ALL {
                                ui.selectable_value(
                                    &mut self.regimes_gui.sweep_axis,
                                    ax,
                                    ax.label(),
                                );
                            }
                        });
                    if self.regimes_gui.sweep_axis != prev_axis {
                        match self.regimes_gui.sweep_axis {
                            SweepAxisMode::Alpha => {
                                self.regimes_gui.sweep_start = -4.0;
                                self.regimes_gui.sweep_end = 10.0;
                                self.regimes_gui.sweep_step = 2.0;
                            }
                            SweepAxisMode::Beta => {
                                self.regimes_gui.sweep_start = 0.0;
                                self.regimes_gui.sweep_end = 12.0;
                                self.regimes_gui.sweep_step = 2.0;
                            }
                            SweepAxisMode::Mach => {
                                self.regimes_gui.sweep_start = 0.15;
                                self.regimes_gui.sweep_end = 0.55;
                                self.regimes_gui.sweep_step = 0.10;
                            }
                            SweepAxisMode::GroundHeight => {
                                self.regimes_gui.sweep_start = -2.5;
                                self.regimes_gui.sweep_end = -0.3;
                                self.regimes_gui.sweep_step = 0.4;
                            }
                        }
                    }

                    let (v_speed, v_min, v_max) = match self.regimes_gui.sweep_axis {
                        SweepAxisMode::Alpha => (0.5, -30.0, 45.0),
                        SweepAxisMode::Beta => (0.5, -30.0, 30.0),
                        SweepAxisMode::Mach => (0.01, 0.02, 0.92),
                        SweepAxisMode::GroundHeight => (0.05, -200.0, 0.0),
                    };
                    ui.add(
                        egui::DragValue::new(&mut self.regimes_gui.sweep_start)
                            .speed(v_speed)
                            .range(v_min..=v_max),
                    );
                    ui.label("..");
                    ui.add(
                        egui::DragValue::new(&mut self.regimes_gui.sweep_end)
                            .speed(v_speed)
                            .range(v_min..=v_max),
                    );
                    ui.label("step:");
                    ui.add(
                        egui::DragValue::new(&mut self.regimes_gui.sweep_step)
                            .speed(if self.regimes_gui.sweep_axis == SweepAxisMode::Mach {
                                0.01
                            } else {
                                0.25
                            })
                            .range(0.01..=20.0),
                    );
                    if self.regimes_gui.sweep_axis != SweepAxisMode::Alpha {
                        ui.label("α°:");
                        ui.add(
                            egui::DragValue::new(&mut self.regimes_gui.sweep_alpha_deg)
                                .speed(0.5)
                                .range(-30.0..=40.0),
                        );
                    }
                    if self.regimes_gui.sweep_axis != SweepAxisMode::Mach {
                        ui.label("M:");
                        ui.add(
                            egui::DragValue::new(&mut self.regimes_gui.sweep_mach)
                                .speed(0.01)
                                .range(0.0..=0.92),
                        );
                        ui.label("Re:");
                        ui.add(
                            egui::DragValue::new(&mut self.regimes_gui.sweep_re_millions)
                                .speed(0.1)
                                .range(0.05..=200.0),
                        );
                    }
                    if ui
                        .button("⚡ Generate")
                        .on_hover_text("Replace regime table with a uniform sweep along the chosen parameter (Mach sweeps auto-compute ISA Re)")
                        .clicked()
                    {
                        let template = inp.regimes.first().cloned();
                        let step = self.regimes_gui.sweep_step.abs().max(0.01);
                        let mut cur = self.regimes_gui.sweep_start;
                        let end = self.regimes_gui.sweep_end.max(cur);
                        let bk_ref = inp.ref_dims.ref_chord.max(0.01);
                        if self.regimes_gui.sweep_axis == SweepAxisMode::GroundHeight {
                            inp.config.ground_effect = 1;
                            self.scene_settings.show_ground = true;
                        }
                        let mut generated = Vec::new();
                        while cur <= end + 1.0e-6 && generated.len() < 40 {
                            let val = (cur * 1000.0).round() / 1000.0;
                            let (mach, alpha_deg, beta_deg, ground_height, re_m) =
                                match self.regimes_gui.sweep_axis {
                                    SweepAxisMode::Alpha => (
                                        self.regimes_gui.sweep_mach,
                                        val,
                                        self.regimes_gui.sweep_beta_deg,
                                        if inp.config.ground_effect > 0
                                            && self.regimes_gui.sweep_ground_height.abs() <= 1.0e-4
                                        {
                                            -1.0
                                        } else {
                                            self.regimes_gui.sweep_ground_height
                                        },
                                        self.regimes_gui.sweep_re_millions,
                                    ),
                                    SweepAxisMode::Beta => (
                                        self.regimes_gui.sweep_mach,
                                        self.regimes_gui.sweep_alpha_deg,
                                        val,
                                        self.regimes_gui.sweep_ground_height,
                                        self.regimes_gui.sweep_re_millions,
                                    ),
                                    SweepAxisMode::Mach => {
                                        let cond = IsaFlightCondition::from_altitude_and_mach(
                                            self.regimes_gui.isa_altitude_m,
                                            val,
                                            bk_ref,
                                        );
                                        (
                                            val,
                                            self.regimes_gui.sweep_alpha_deg,
                                            self.regimes_gui.sweep_beta_deg,
                                            self.regimes_gui.sweep_ground_height,
                                            (cond.reynolds_millions * 100.0).round() / 100.0,
                                        )
                                    }
                                    SweepAxisMode::GroundHeight => (
                                        self.regimes_gui.sweep_mach,
                                        self.regimes_gui.sweep_alpha_deg,
                                        self.regimes_gui.sweep_beta_deg,
                                        val,
                                        self.regimes_gui.sweep_re_millions,
                                    ),
                                };
                            generated.push(FlightRegime {
                                mach,
                                alpha_deg,
                                beta_deg,
                                ground_height,
                                w1: template.as_ref().map(|t| t.w1).unwrap_or(0.5),
                                w2: template.as_ref().map(|t| t.w2).unwrap_or(0.5),
                                v8: template.as_ref().map(|t| t.v8).unwrap_or(0.5),
                                reynolds_millions: re_m,
                                probes: template
                                    .as_ref()
                                    .map(|t| t.probes.clone())
                                    .unwrap_or_default(),
                                streamline_bands: template
                                    .as_ref()
                                    .map(|t| t.streamline_bands.clone())
                                    .unwrap_or_default(),
                            });
                            cur += step;
                        }
                        if !generated.is_empty() {
                            inp.regimes = generated;
                            cfg_changed = true;
                        }
                    }

                    if ui.button("➕ Add Row").clicked() {
                        let next = inp.regimes.last().cloned().map(|mut r| {
                            r.alpha_deg += 2.0;
                            r
                        }).unwrap_or(FlightRegime {
                            mach: 0.25,
                            alpha_deg: 4.0,
                            beta_deg: 0.0,
                            ground_height: 0.0,
                            w1: 0.5,
                            w2: 0.5,
                            v8: 0.5,
                            reynolds_millions: 3.5,
                            probes: Vec::new(),
                            streamline_bands: Vec::new(),
                        });
                        inp.regimes.push(next);
                        cfg_changed = true;
                    }

                    let solve_btn = egui::Button::new(
                        RichText::new("▶ Run Solver (F5)")
                            .strong()
                            .color(Color32::from_rgb(18, 30, 22)),
                    )
                    .fill(Color32::from_rgb(88, 222, 138));
                    if ui.add_enabled(!is_solving, solve_btn).clicked() {
                        trigger_solve = true;
                    }
                });

                ui.add_space(3.0);
                let mut remove_reg: Option<usize> = None;
                let reg_count = inp.regimes.len();
                egui::ScrollArea::vertical()
                    .id_salt("kse_regimes_table_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        egui::Grid::new("kse_editable_regimes_grid")
                            .striped(true)
                            .spacing([10.0, 4.0])
                            .show(ui, |ui| {
                                ui.strong("#");
                                ui.strong("Mach");
                                ui.strong("Alpha°");
                                ui.strong("Beta°");
                                ui.strong("Y_ekr, m");
                                ui.strong("Re (10^6)");
                                ui.strong("");
                                ui.end_row();

                                for (idx, reg) in inp.regimes.iter_mut().enumerate() {
                                    ui.monospace(format!("{}", idx + 1));
                                    cfg_changed |= ui
                                        .add(
                                            egui::DragValue::new(&mut reg.mach)
                                                .speed(0.01)
                                                .range(0.0..=0.95),
                                        )
                                        .changed();
                                    cfg_changed |= ui
                                        .add(
                                            egui::DragValue::new(&mut reg.alpha_deg)
                                                .speed(0.25)
                                                .range(-40.0..=45.0),
                                        )
                                        .changed();
                                    cfg_changed |= ui
                                        .add(
                                            egui::DragValue::new(&mut reg.beta_deg)
                                                .speed(0.25)
                                                .range(-40.0..=40.0),
                                        )
                                        .changed();
                                    cfg_changed |= ui
                                        .add(
                                            egui::DragValue::new(&mut reg.ground_height)
                                                .speed(0.05)
                                                .range(-500.0..=500.0),
                                        )
                                        .changed();
                                    cfg_changed |= ui
                                        .add(
                                            egui::DragValue::new(&mut reg.reynolds_millions)
                                                .speed(0.1)
                                                .range(0.01..=500.0),
                                        )
                                        .changed();
                                    if reg_count > 1 && ui.small_button("🗑").clicked() {
                                        remove_reg = Some(idx);
                                    } else {
                                        ui.label("");
                                    }
                                    ui.end_row();
                                }
                            });
                    });

                if let Some(ri) = remove_reg
                    && inp.regimes.len() > 1 && ri < inp.regimes.len() {
                        inp.regimes.remove(ri);
                        cfg_changed = true;
                    }
                    },
                );
            },
        );

        if cfg_changed {
            self.apply_parsed_input_update(inp, mesh_changed);
        }
        if trigger_solve {
            self.start_background_solve(ctx.clone());
        }
    }

    /// Synchronize clean baseline `.in` state whenever a new model file or manual `.in` edit is loaded.
    pub fn sync_mechanization_baseline_from_doc(&mut self) {
        self.mech_original_input = self.doc.parsed_input.clone();
        self.mech_working_base = self.doc.parsed_input.clone();
        self.mech_committed_devices.clear();
        self.mech_clean_cruise_cy = if !self.doc.regimes.is_empty() {
            let idx = select_cruise_regime_index(&self.doc.regimes);
            self.doc.regimes.get(idx).map(|r| r.wind_coeffs[1])
        } else {
            None
        };
        if let Some(ref inp) = self.mech_working_base {
            let wings = list_mechanizable_wings(inp);
            if let Some(main_id) = default_main_wing_id(&wings) {
                self.mech_config.target_wing_id = main_id;
            }
        }
    }

    /// Rebuild the 3D aircraft mesh and `.in` text deck live in real time from `mech_working_base` + `mech_config`.
    pub fn preview_mechanization_live(&mut self) -> Result<(), String> {
        let Some(base) = self
            .mech_working_base
            .as_ref()
            .or(self.doc.parsed_input.as_ref())
            .cloned()
        else {
            return Err("Load an .in aircraft or wing model first to cut & deflect control surfaces.".into());
        };

        let modified = apply_mechanization(&base, &self.mech_config)?;
        let new_mesh = build_aircraft_mesh(&modified);
        let serialized = serialize_input_to_in_str(&modified)?;

        self.invalidate_solver_jobs();
        self.input_revision = self.input_revision.wrapping_add(1);
        self.solved_revision = None;
        if matches!(self.doc.source, DocumentSource::InputDeck(Some(_))) {
            self.modified_from_disk_source = true;
        }
        self.editor_buffer = serialized.clone();
        self.doc.in_text = serialized;
        self.doc.parsed_input = Some(modified);
        self.doc.mesh = new_mesh;
        self.doc.refresh_element_summaries();
        self.doc.regimes.clear();
        self.active_regime = 0;
        self.selected_panel = None;
        self.selected_strip = select_default_wing_strip(&self.doc.mesh.strips);
        self.diagnostics_report = None;
        // Highlight cut control-surface elements distinctly until the user runs the solver
        self.scalar_field = ScalarField::ElementId;
        self.error_banner = None;
        self.status_msg = format!(
            "Live 3D {}: {:+.1}° on element #{} (Z {:.0}..{:.0}%, cf/c {:.0}%) — {} strips, {} panels. Click 'Solve Deflected Model' for Cp & polars.",
            self.mech_config.kind.short_tag(),
            self.mech_config.deflection_deg,
            self.mech_config.target_wing_id,
            self.mech_config.span_start_pct,
            self.mech_config.span_end_pct,
            self.mech_config.chord_pct,
            self.doc.mesh.strips.len(),
            self.doc.mesh.panels.len(),
        );
        self.mark_dirty();
        Ok(())
    }

    /// Bake the active control surface into `mech_working_base` so additional devices (e.g. ailerons + flaps + elevator) can be stacked.
    pub fn commit_current_mechanization_device(&mut self) -> Result<(), String> {
        self.preview_mechanization_live()?;
        let summary = format!(
            "#{} {}: {:+.1}° (Z {:.0}..{:.0}%, cf/c {:.0}%)",
            self.mech_config.target_wing_id,
            self.mech_config.kind.short_tag(),
            self.mech_config.deflection_deg,
            self.mech_config.span_start_pct,
            self.mech_config.span_end_pct,
            self.mech_config.chord_pct,
        );
        self.mech_committed_devices.push(summary);
        self.mech_working_base = self.doc.parsed_input.clone();

        // Advance default target to an outboard clean bay if one was created, making multi-device stacking effortless
        if let Some(ref base) = self.mech_working_base {
            let wings = list_mechanizable_wings(base);
            if let Some(outb) = wings
                .iter()
                .find(|w| w.name.contains("(Outboard)"))
                .or_else(|| wings.last())
            {
                self.mech_config.target_wing_id = outb.id;
                self.mech_config.span_start_pct = 10.0;
                self.mech_config.span_end_pct = 88.0;
            }
        }
        self.status_msg = format!(
            "Committed device #{} into working .in deck — select next wing bay or tail surface to add another control device.",
            self.mech_committed_devices.len()
        );
        Ok(())
    }

    /// Restore the original clean `.in` geometry prior to any flap/aileron cuts.
    pub fn reset_mechanization_to_clean(&mut self) {
        let Some(orig) = self.mech_original_input.clone() else {
            return;
        };
        let clean_mesh = build_aircraft_mesh(&orig);
        let serialized = match serialize_input_to_in_str(&orig) {
            Ok(s) => s,
            Err(e) => {
                self.error_banner = Some(format!("Cannot serialize clean .in deck: {e}"));
                return;
            }
        };

        self.invalidate_solver_jobs();
        self.input_revision = self.input_revision.wrapping_add(1);
        self.solved_revision = None;
        self.mech_working_base = Some(orig.clone());
        self.mech_committed_devices.clear();
        self.editor_buffer = serialized.clone();
        self.doc.in_text = serialized;
        self.doc.parsed_input = Some(orig);
        self.doc.mesh = clean_mesh;
        self.doc.refresh_element_summaries();
        self.doc.regimes.clear();
        self.doc
            .overlays
            .retain(|ov| ov.name != "Clean Baseline Ghost");
        self.active_regime = 0;
        self.selected_panel = None;
        self.selected_strip = select_default_wing_strip(&self.doc.mesh.strips);
        if let Some(ref inp) = self.mech_working_base
            && let Some(main_id) = default_main_wing_id(&list_mechanizable_wings(inp)) {
                self.mech_config.target_wing_id = main_id;
            }
        self.scalar_field = ScalarField::ElementId;
        self.error_banner = None;
        self.status_msg = "Restored original clean unmodified .in geometry.".into();
        self.mark_dirty();
    }

    pub fn has_clean_baseline_ghost(&self) -> bool {
        self.doc
            .overlays
            .iter()
            .any(|ov| ov.name == "Clean Baseline Ghost")
    }

    /// Toggle a cyan wireframe 3D overlay of the original undeflected aircraft for visual comparison.
    pub fn toggle_clean_baseline_ghost(&mut self) {
        if self.has_clean_baseline_ghost() {
            self.doc
                .overlays
                .retain(|ov| ov.name != "Clean Baseline Ghost");
            self.status_msg = "Removed Clean Baseline wireframe overlay.".into();
            self.mark_dirty();
            return;
        }
        let Some(ref orig) = self.mech_original_input else {
            return;
        };
        let ghost_mesh = build_aircraft_mesh(orig);
        self.doc.overlays.push(OverlayObject {
            name: "Clean Baseline Ghost".into(),
            path: None,
            visible: true,
            wireframe_only: true,
            tint_rgb: [0.36, 0.78, 1.0],
            transform: Transform3D::default(),
            mesh: ghost_mesh,
            polylines: Vec::new(),
            corner_scalars: None,
        });
        self.status_msg = "Pinned Clean Baseline as cyan 3D wireframe ghost overlay.".into();
        self.mark_dirty();
    }

    fn show_mechanization_tab(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        let Some(base_ref) = self
            .mech_working_base
            .as_ref()
            .or(self.doc.parsed_input.as_ref())
            .cloned()
        else {
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(
                        "⚠ Parametric wing mechanization requires an editable .in aircraft or wing model.",
                    )
                    .color(Color32::from_rgb(255, 200, 96)),
                );
                if ui.button("✨ Load Falcon 3D UAV").clicked() {
                    self.load_falcon_showcase(ctx);
                    self.bottom_tab = BottomTab::Mechanization;
                }
            });
            return;
        };

        let wings = list_mechanizable_wings(&base_ref);
        if wings.is_empty() {
            ui.label("No IT=2 wing or tail surface found in the current .in model.");
            return;
        }
        if !wings.iter().any(|w| w.id == self.mech_config.target_wing_id) {
            self.mech_config.target_wing_id = wings[0].id;
        }
        let selected_wing = wings
            .iter()
            .find(|w| w.id == self.mech_config.target_wing_id)
            .unwrap_or(&wings[0]);

        let mut changed = false;

        egui::ScrollArea::vertical()
            .id_salt("kse_mech_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {

        // Row 1: Target Lifting Surface + Device Type + Quick Engineering Presets
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Target Surface:").strong());
            egui::ComboBox::from_id_salt("kse_mech_target_wing")
                .width(275.0)
                .selected_text(selected_wing.display_label())
                .show_ui(ui, |ui| {
                    for w in &wings {
                        if ui
                            .selectable_value(
                                &mut self.mech_config.target_wing_id,
                                w.id,
                                w.display_label(),
                            )
                            .changed()
                        {
                            changed = true;
                        }
                    }
                });

            ui.separator();
            ui.label(RichText::new("Device Type:").strong());
            egui::ComboBox::from_id_salt("kse_mech_device_kind")
                .width(250.0)
                .selected_text(self.mech_config.kind.label())
                .show_ui(ui, |ui| {
                    for kind in ControlDeviceKind::ALL {
                        if ui
                            .selectable_value(&mut self.mech_config.kind, kind, kind.label())
                            .changed()
                        {
                            changed = true;
                        }
                    }
                });

            ui.separator();
            ui.label("Presets:");
            if ui
                .small_button("Takeoff Flap +20°")
                .on_hover_text("Plain trailing-edge flap at +20 deg across inboard span 14..58%")
                .clicked()
            {
                self.mech_config.kind = ControlDeviceKind::PlainFlap;
                self.mech_config.span_start_pct = 14.0;
                self.mech_config.span_end_pct = 58.0;
                self.mech_config.chord_pct = 26.0;
                self.mech_config.deflection_deg = 20.0;
                changed = true;
            }
            if ui
                .small_button("Landing Slotted +32°")
                .on_hover_text("Single-slotted high-lift flap (+32 deg, 2.2% slot gap, 1.5% shroud overlap)")
                .clicked()
            {
                self.mech_config.kind = ControlDeviceKind::SingleSlottedFlap;
                self.mech_config.span_start_pct = 14.0;
                self.mech_config.span_end_pct = 58.0;
                self.mech_config.chord_pct = 28.0;
                self.mech_config.deflection_deg = 32.0;
                self.mech_config.slot_gap_pct = 2.2;
                self.mech_config.slot_overlap_pct = 1.5;
                changed = true;
            }
            if ui
                .small_button("Roll Ailerons +20°/-20°")
                .on_hover_text("Outboard differential ailerons (+20 deg right / -20 deg left) on full 3D mesh")
                .clicked()
            {
                self.mech_config.kind = ControlDeviceKind::DifferentialAileron;
                self.mech_config.span_start_pct = 58.0;
                self.mech_config.span_end_pct = 92.0;
                self.mech_config.chord_pct = 24.0;
                self.mech_config.deflection_deg = 20.0;
                changed = true;
            }
            if ui
                .small_button("LE Slat +22°")
                .on_hover_text("Outboard leading-edge droop nose (+22 deg nose-down)")
                .clicked()
            {
                self.mech_config.kind = ControlDeviceKind::LeadingEdgeDroop;
                self.mech_config.span_start_pct = 20.0;
                self.mech_config.span_end_pct = 94.0;
                self.mech_config.chord_pct = 18.0;
                self.mech_config.deflection_deg = 22.0;
                changed = true;
            }
        });

        ui.add_space(4.0);

        // Row 2: Live 60-FPS Geometric Sliders (Span Z1..Z2%, Chord cf/c%, Deflection deg, Gap & Overlap)
        ui.horizontal_wrapped(|ui| {
            ui.label("Span Start Z1:");
            if ui
                .add(
                    egui::Slider::new(&mut self.mech_config.span_start_pct, 0.0..=92.0)
                        .suffix("%")
                        .step_by(0.5),
                )
                .changed()
            {
                if self.mech_config.span_end_pct < self.mech_config.span_start_pct + 5.0 {
                    self.mech_config.span_end_pct =
                        (self.mech_config.span_start_pct + 5.0).min(100.0);
                }
                changed = true;
            }

            ui.label("Span End Z2:");
            if ui
                .add(
                    egui::Slider::new(&mut self.mech_config.span_end_pct, 8.0..=100.0)
                        .suffix("%")
                        .step_by(0.5),
                )
                .changed()
            {
                if self.mech_config.span_start_pct > self.mech_config.span_end_pct - 5.0 {
                    self.mech_config.span_start_pct =
                        (self.mech_config.span_end_pct - 5.0).max(0.0);
                }
                changed = true;
            }

            ui.separator();
            ui.label("Chord cf/c:");
            changed |= ui
                .add(
                    egui::Slider::new(&mut self.mech_config.chord_pct, 10.0..=45.0)
                        .suffix("%")
                        .step_by(0.5),
                )
                .changed();

            ui.separator();
            let angle_label = match self.mech_config.kind {
                ControlDeviceKind::DifferentialAileron => "Deflection (+/-):",
                ControlDeviceKind::LeadingEdgeDroop => "Nose Droop:",
                _ if selected_wing.is_fin => "Rudder Angle:",
                _ => "Flap Angle:",
            };
            ui.label(RichText::new(angle_label).strong());
            changed |= ui
                .add(
                    egui::Slider::new(&mut self.mech_config.deflection_deg, -35.0..=45.0)
                        .suffix("°")
                        .step_by(0.5),
                )
                .changed();
        });

        if self.mech_config.kind == ControlDeviceKind::SingleSlottedFlap {
            ui.add_space(2.0);
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new("Slotted Cove Geometry:")
                        .color(Color32::from_rgb(130, 200, 255)),
                );
                ui.label("Venturi Slot Gap:");
                changed |= ui
                    .add(
                        egui::Slider::new(&mut self.mech_config.slot_gap_pct, 0.6..=6.0)
                            .suffix("% c")
                            .step_by(0.1),
                    )
                    .changed();
                ui.separator();
                ui.label("Shroud Overlap:");
                changed |= ui
                    .add(
                        egui::Slider::new(&mut self.mech_config.slot_overlap_pct, -3.0..=5.0)
                            .suffix("% c")
                            .step_by(0.1),
                    )
                    .changed();
            });
        }

        if changed
            && let Err(e) = self.preview_mechanization_live() {
                self.error_banner = Some(e);
            }

        ui.add_space(5.0);

        // Row 3: Action Buttons + Live Aerodynamic Readout
        ui.horizontal_wrapped(|ui| {
            let is_solving = self.solver_rx.is_some();
            let solve_btn = egui::Button::new(
                RichText::new("▶ Solve Deflected Model")
                    .strong()
                    .color(Color32::from_rgb(18, 30, 22)),
            )
            .fill(Color32::from_rgb(88, 222, 138));
            if ui.add_enabled(!is_solving, solve_btn).clicked() {
                if self.doc.regimes.is_empty() && self.mech_committed_devices.is_empty() {
                    let _ = self.preview_mechanization_live();
                }
                self.start_background_solve(ctx.clone());
            }

            if ui
                .button("✈ Preview Cut Now")
                .on_hover_text("Apply current slider cut & deflection to the 3D mesh without solving yet")
                .clicked()
                && let Err(e) = self.preview_mechanization_live() {
                    self.error_banner = Some(e);
                }

            let ghost_active = self.has_clean_baseline_ghost();
            if ui
                .selectable_label(ghost_active, "🎯 Pin Clean Baseline Wireframe")
                .on_hover_text("Overlay the original undeflected aircraft in cyan wireframe for 3D visual comparison")
                .clicked()
            {
                self.toggle_clean_baseline_ghost();
            }

            if ui
                .button("➕ Commit & Add Another Device")
                .on_hover_text("Bake this control surface into the working .in deck so you can add a second/third device (e.g. flaps + ailerons + elevator)")
                .clicked()
                && let Err(e) = self.commit_current_mechanization_device() {
                    self.error_banner = Some(e);
                }

            if ui
                .button("↺ Reset to Clean Model")
                .on_hover_text("Discard all cuts/deflections and restore the original unmodified .in model")
                .clicked()
            {
                self.reset_mechanization_to_clean();
            }
        });

        ui.add_space(4.0);
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new(self.mech_config.kind.description())
                    .small()
                    .color(Color32::from_rgb(162, 180, 206)),
            );
            if !self.mech_committed_devices.is_empty() {
                ui.separator();
                ui.label(
                    RichText::new(format!(
                        "Stacked ({}): {}",
                        self.mech_committed_devices.len(),
                        self.mech_committed_devices.join("  |  ")
                    ))
                    .small()
                    .color(Color32::from_rgb(112, 224, 168)),
                );
            }
            if let Some(sol) = self.doc.regimes.get(self.active_regime) {
                ui.separator();
                let cy = sol.wind_coeffs[1];
                let cx = sol.wind_coeffs[0] + sol.cx_friction;
                let mx = sol.body_coeffs[3];
                let mz = sol.body_coeffs[5];
                let delta_str = if let Some(c0) = self.mech_clean_cruise_cy {
                    format!(" (dCY {:+.3})", cy - c0)
                } else {
                    String::new()
                };
                ui.label(
                    RichText::new(format!(
                        "α={:.1}°: CY={:.4}{} | CX={:.4} | MZ={:.4} | MX(roll)={:+.5}",
                        sol.regime.alpha_deg, cy, delta_str, cx, mz, mx
                    ))
                    .small()
                    .strong()
                    .color(Color32::from_rgb(245, 214, 122)),
                );
            }
        });
        });
    }

    fn show_border_modal(&mut self, ctx: &egui::Context) {
        if !self.show_border_window {
            return;
        }
        let screen = ctx.screen_rect();
        let max_sz = (screen.size() - Vec2::splat(32.0)).max(Vec2::new(300.0, 220.0));
        let def_sz = Vec2::new(560.0_f32.min(max_sz.x), 440.0_f32.min(max_sz.y));
        let def_pos = Pos2::new(
            (screen.center().x - 0.5 * def_sz.x).max(screen.min.x + 16.0),
            (screen.center().y - 0.5 * def_sz.y).max(screen.min.y + 16.0),
        );
        let mut open = self.show_border_window;

        egui::Window::new("🎨 Color Table (BORDER) Editor")
            .open(&mut open)
            .collapsible(false)
            .resizable(true)
            .constrain_to(screen)
            .default_pos(def_pos)
            .max_size(max_sz)
            .default_size(def_sz)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.strong(format!("Active Palette: {}", self.colormap.kind.label()));
                    if ui.button("📂 Open .CFG...").clicked() {
                        self.dialogs
                            .request_native(DialogIntent::OpenCfg, None, ctx.clone());
                    }
                    if ui.button("💾 Save .CFG...").clicked() {
                        self.dialogs.request_native(
                            DialogIntent::SaveCfg,
                            Some("border_palette.cfg".into()),
                            ctx.clone(),
                        );
                    }
                    if self.colormap.kind != PaletteKind::CustomCfg
                        && ui.button("✏ Customize Stops (BORDER)").clicked()
                    {
                        self.colormap.materialize_custom_stops();
                        self.mark_dirty();
                    }
                    if self.colormap.kind == PaletteKind::CustomCfg
                        && ui.button("↺ Reset to RED_BLUE.CFG").clicked()
                    {
                        self.colormap.kind = PaletteKind::ClassicRedBlue;
                        self.mark_dirty();
                    }
                });

                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    ui.label("New Stop:");
                    ui.add(egui::DragValue::new(&mut self.new_stop_value).speed(0.05));
                    ui.color_edit_button_srgb(&mut self.new_stop_rgb);
                    if ui.button("➕ Add Stop").clicked() {
                        self.colormap
                            .add_stop(self.new_stop_value, self.new_stop_rgb);
                        self.mark_dirty();
                    }
                });

                ui.add_space(4.0);
                ui.separator();
                let stops = self.colormap.effective_stops();
                let mut edit_action: Option<(usize, f32, [u8; 3])> = None;
                let mut delete_idx: Option<usize> = None;

                egui::ScrollArea::vertical()
                    .id_salt("kse_border_modal_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        egui::Grid::new("kse_border_table_grid")
                            .striped(true)
                            .spacing([14.0, 4.0])
                            .show(ui, |ui| {
                                ui.strong("#");
                                ui.strong("Threshold (BORDER)");
                                ui.strong("RGB Color");
                                ui.strong("Win32 COLORREF");
                                ui.strong("");
                                ui.end_row();

                                for (idx, st) in stops.iter().enumerate() {
                                    ui.monospace(format!("{}", idx + 1));
                                    let mut val = st.value;
                                    let mut rgb = st.rgb;
                                    let v_changed = ui
                                        .add(egui::DragValue::new(&mut val).speed(0.02))
                                        .changed();
                                    let c_changed = ui.color_edit_button_srgb(&mut rgb).changed();
                                    if v_changed || c_changed {
                                        edit_action = Some((idx, val, rgb));
                                    }
                                    let cref: u32 = ((rgb[2] as u32) << 16)
                                        | ((rgb[1] as u32) << 8)
                                        | (rgb[0] as u32);
                                    ui.monospace(format!("0x{cref:08X}"));
                                    if stops.len() > 2 && ui.small_button("🗑").clicked() {
                                        delete_idx = Some(idx);
                                    } else {
                                        ui.label("");
                                    }
                                    ui.end_row();
                                }
                            });
                    });

                if let Some((idx, val, rgb)) = edit_action {
                    self.colormap.update_stop(idx, val, rgb);
                    self.mark_dirty();
                }
                if let Some(idx) = delete_idx
                    && self.colormap.remove_stop(idx) {
                        self.mark_dirty();
                    }
            });

        self.show_border_window = open;
    }

    fn show_scene_and_in_deck_tab(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(
                &mut self.scene_sub_tab,
                SceneDeckSubTab::OverlaysAndFilter,
                "📐 Overlays & Spatial Filter",
            );
            ui.selectable_value(
                &mut self.scene_sub_tab,
                SceneDeckSubTab::MeshDiagnostics,
                "🔬 Mesh Quality",
            );
            ui.selectable_value(
                &mut self.scene_sub_tab,
                SceneDeckSubTab::RawInEditor,
                "📝 Raw .in Deck",
            );
        });
        ui.add_space(4.0);

        match self.scene_sub_tab {
            SceneDeckSubTab::OverlaysAndFilter => {
                let mut dirty = false;
                egui::ScrollArea::vertical()
                    .id_salt("kse_mesh_overlays_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        ui.columns(2, |cols| {
                            // Column 1: Spatial Domain Filter & 4-Column Scalar Mesh Export
                            cols[0].strong("🌈 Spatial Domain Filter & Scalar Export");
                            let sf = &mut self.scene_settings.spatial_filter;
                            dirty |= cols[0]
                                .checkbox(&mut sf.enabled, "Clip to Xmin..Xmax, Zmin..Zmax")
                                .changed();
                            cols[0].horizontal(|ui| {
                                ui.label("X:");
                                dirty |= ui
                                    .add(egui::DragValue::new(&mut sf.x_min).speed(0.05))
                                    .changed();
                                ui.label("..");
                                dirty |= ui
                                    .add(egui::DragValue::new(&mut sf.x_max).speed(0.05))
                                    .changed();
                                ui.label("Z:");
                                dirty |= ui
                                    .add(egui::DragValue::new(&mut sf.z_min).speed(0.05))
                                    .changed();
                                ui.label("..");
                                dirty |= ui
                                    .add(egui::DragValue::new(&mut sf.z_max).speed(0.05))
                                    .changed();
                            });
                            cols[0].horizontal(|ui| {
                                ui.label("Surface:");
                                egui::ComboBox::from_id_salt("spatial_surface_side_combo")
                                    .selected_text(sf.side.label())
                                    .show_ui(ui, |ui| {
                                        for side in [
                                            SurfaceSideFilter::All,
                                            SurfaceSideFilter::UpperOnly,
                                            SurfaceSideFilter::LowerOnly,
                                        ] {
                                            if ui
                                                .selectable_value(&mut sf.side, side, side.label())
                                                .changed()
                                            {
                                                dirty = true;
                                            }
                                        }
                                    });
                            });
                            if cols[0]
                                .button("💾 Export Scalar Mesh (.geo / .dat)")
                                .clicked()
                            {
                                let stem = self.default_stem();
                                let unit = self.scalar_field.short_unit().to_lowercase();
                                self.dialogs.request_native(
                                    DialogIntent::ExportScalarGeo,
                                    Some(format!("{stem}_{unit}.dat")),
                                    ctx.clone(),
                                );
                            }

                            // Column 2: Scene Objects & 6-DOF Transformations
                            cols[1].horizontal(|ui| {
                                ui.strong("📐 Scene Objects & 6-DOF Transforms");
                                if ui.small_button("➕ Add .geo/.in").clicked() {
                                    self.dialogs.request_native(
                                        DialogIntent::AddOverlayGeometry,
                                        None,
                                        ctx.clone(),
                                    );
                                }
                            });
                            dirty |= edit_transform_inline(
                                &mut cols[1],
                                "Primary Model",
                                &mut self.doc.base_transform,
                            );

                            let mut remove_ov: Option<usize> = None;
                            for (oi, ov) in self.doc.overlays.iter_mut().enumerate() {
                                cols[1].separator();
                                cols[1].horizontal(|ui| {
                                    dirty |= ui.checkbox(&mut ov.visible, &ov.name).changed();
                                    dirty |=
                                        ui.checkbox(&mut ov.wireframe_only, "Wire").changed();
                                    if ui.small_button("🗑").clicked() {
                                        remove_ov = Some(oi);
                                    }
                                });
                                dirty |= edit_transform_inline(
                                    &mut cols[1],
                                    &format!("ov_{oi}"),
                                    &mut ov.transform,
                                );
                            }
                            if let Some(idx) = remove_ov
                                && idx < self.doc.overlays.len()
                            {
                                self.doc.overlays.remove(idx);
                                dirty = true;
                            }
                        });
                    });
                if dirty {
                    self.mark_dirty();
                }
            }
            SceneDeckSubTab::MeshDiagnostics => {
                let mut dirty = false;
                egui::ScrollArea::vertical()
                    .id_salt("kse_mesh_diag_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        ui.horizontal_wrapped(|ui| {
                            ui.strong("🔬 Mesh Quality & Duplicate Node Diagnostics");
                            ui.label("Tolerance ε, m:");
                            ui.add(
                                egui::DragValue::new(&mut self.diagnostics_tol)
                                    .speed(1.0e-5)
                                    .range(1.0e-7..=0.5)
                                    .max_decimals(6),
                            );
                            if ui.button("Inspect Mesh").clicked() {
                                self.diagnostics_report =
                                    Some(run_mesh_diagnostics(&self.doc, self.diagnostics_tol));
                                dirty = true;
                            }
                            dirty |= ui
                                .checkbox(
                                    &mut self.diagnostics_show_markers,
                                    "Highlight suspect nodes in 3D",
                                )
                                .changed();
                        });
                        ui.add_space(4.0);
                        if let Some(ref rep) = self.diagnostics_report {
                            ui.monospace(format!(
                                "Panels: {} | Unique welded nodes: {}\nNear-duplicate (micro-gap) nodes: {}\nCollapsed-edge panels: {}\nZero-area panels: {} | Warped (>25°) panels: {}",
                                rep.total_panels,
                                rep.unique_welded_nodes,
                                rep.suspect_near_duplicate_nodes,
                                rep.collapsed_edge_panels.len(),
                                rep.zero_area_panels.len(),
                                rep.warped_panels.len(),
                            ));
                        } else {
                            ui.label(
                                RichText::new("Click Inspect Mesh to scan for micro-gaps, duplicate vertices, zero-area panels, and high warp angles.")
                                    .color(Color32::from_rgb(160, 175, 198)),
                            );
                        }
                    });
                if dirty {
                    self.mark_dirty();
                }
            }
            SceneDeckSubTab::RawInEditor => {
                self.show_in_editor(ui, ctx);
            }
        }
    }

    fn show_polar_table(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        if self.doc.regimes.is_empty() {
            ui.label("No solved aerodynamic regimes available.");
            return;
        }
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(
                &mut self.plots_state.table_mode,
                ResultsTableMode::GlobalPolar,
                "🌐 Global Polar",
            )
            .on_hover_text("Integral aircraft aerodynamic coefficients across all flight regimes");
            ui.selectable_value(
                &mut self.plots_state.table_mode,
                ResultsTableMode::StripLoadsNbl,
                "📐 Strip Loads (NBL)",
            )
            .on_hover_text(
                "Per-strip chord, area, reference coordinates (XB, YB, ZB), forces, and local moments for the active regime",
            );
            ui.selectable_value(
                &mut self.plots_state.table_mode,
                ResultsTableMode::StructuralLoads,
                "📐 Structural Loads (N, N·m)",
            )
            .on_hover_text(
                "Spanwise wing beam shear Q_y(z), bending moment M_bend(z), and torsion M_tors(z) in physical units",
            );
            ui.separator();
            match self.plots_state.table_mode {
                ResultsTableMode::GlobalPolar => {
                    if ui.button("📋 Copy Polar (TSV)").clicked() {
                        let tsv = format_polar_tsv(&self.doc);
                        match copy_text_to_clipboard(&tsv) {
                            Ok(()) => {
                                self.status_msg =
                                    "Polar table copied to clipboard (paste with Ctrl+V in Excel)."
                                        .into();
                            }
                            Err(e) => self.error_banner = Some(e),
                        }
                    }
                }
                ResultsTableMode::StripLoadsNbl => {
                    if ui.button("📋 Copy Strip Loads (TSV)").clicked() {
                        let tsv = format_strip_loads_tsv(&self.doc, self.active_regime);
                        match copy_text_to_clipboard(&tsv) {
                            Ok(()) => {
                                self.status_msg =
                                    "Per-strip NBL table copied to clipboard (paste with Ctrl+V in Excel)."
                                        .into();
                            }
                            Err(e) => self.error_banner = Some(e),
                        }
                    }
                }
                ResultsTableMode::StructuralLoads => {
                    if ui.button("📋 Copy Structural TSV").clicked()
                        && let Some(rep) = compute_wing_structural_loads(
                            &self.doc,
                            self.active_regime,
                            &self.structural_cfg,
                        ) {
                            let tsv = format_structural_loads_tsv(&rep);
                            match copy_text_to_clipboard(&tsv) {
                                Ok(()) => {
                                    self.status_msg =
                                        "Wing structural beam loads copied to clipboard (Excel TSV)."
                                            .into();
                                }
                                Err(e) => self.error_banner = Some(e),
                            }
                        }
                    if ui
                        .button("📐 ANSYS Pressure (.csv)")
                        .on_hover_text("Export physical surface gauge pressure [Pa] for ANSYS Mechanical External Data")
                        .clicked()
                    {
                        let stem = self.default_stem();
                        self.dialogs.request_native(
                            DialogIntent::ExportAnsysCsv,
                            Some(format!("{stem}_ansys_pressure.csv")),
                            ctx.clone(),
                        );
                    }
                }
            }
            if ui.button("📊 Export Excel (.xlsx)").clicked() {
                let stem = self.default_stem();
                self.dialogs.request_native(
                    DialogIntent::ExportXlsx,
                    Some(format!("{stem}.xlsx")),
                    ctx.clone(),
                );
            }
        });
        ui.add_space(3.0);

        match self.plots_state.table_mode {
            ResultsTableMode::GlobalPolar => {
                egui::ScrollArea::both()
                    .id_salt("kse_polar_table_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        egui::Grid::new("kse_polar_table_grid")
                            .striped(true)
                            .spacing([12.0, 4.0])
                            .show(ui, |ui| {
                                for h in [
                                    "#", "Mach", "Alpha°", "Beta°", "CX", "CY", "CZ", "MX", "MY",
                                    "MZ", "CXV", "CYV", "CX_TREN", "CX_SK-Y", "CX_TOT", "CXIND",
                                    "LAMBDAEF", "K (L/D)",
                                ] {
                                    ui.strong(h);
                                }
                                ui.end_row();

                                let mut clicked_regime = None;
                                for (idx, sol) in self.doc.regimes.iter().enumerate() {
                                    let is_cur = idx == self.active_regime;
                                    let (cx_tot, k_ld) = total_drag_and_ld(
                                        sol.wind_coeffs[0],
                                        sol.wind_coeffs[1],
                                        sol.cx_friction,
                                        sol.cx_sky,
                                    );
                                    if ui
                                        .selectable_label(is_cur, format!("{}", idx + 1))
                                        .on_hover_text("Click to inspect this flight regime in 3D")
                                        .clicked()
                                    {
                                        clicked_regime = Some(idx);
                                    }
                                    ui.monospace(format!("{:.3}", sol.regime.mach));
                                    ui.monospace(format!("{:+.2}", sol.regime.alpha_deg));
                                    ui.monospace(format!("{:+.2}", sol.regime.beta_deg));
                                    ui.monospace(format!("{:+.5}", sol.body_coeffs[0]));
                                    ui.monospace(format!("{:+.5}", sol.body_coeffs[1]));
                                    ui.monospace(format!("{:+.5}", sol.body_coeffs[2]));
                                    ui.monospace(format!("{:+.5}", sol.body_coeffs[3]));
                                    ui.monospace(format!("{:+.5}", sol.body_coeffs[4]));
                                    ui.monospace(format!("{:+.5}", sol.body_coeffs[5]));
                                    ui.monospace(format!("{:+.5}", sol.wind_coeffs[0]));
                                    ui.monospace(format!("{:+.5}", sol.wind_coeffs[1]));
                                    ui.monospace(format!("{:.5}", sol.cx_friction));
                                    ui.monospace(format!("{:.5}", sol.cx_sky));
                                    ui.monospace(format!("{:.5}", cx_tot));
                                    ui.monospace(format!("{:.5}", sol.cx_ind));
                                    ui.monospace(format!("{:.3}", sol.lambda_eff));
                                    ui.monospace(format!("{:+.2}", k_ld));
                                    ui.end_row();
                                }
                                if let Some(new_idx) = clicked_regime {
                                    self.active_regime = new_idx;
                                    self.mark_dirty();
                                }
                            });
                    });
            }
            ResultsTableMode::StripLoadsNbl => {
                let active_idx = self
                    .active_regime
                    .min(self.doc.regimes.len().saturating_sub(1));
                let sol = &self.doc.regimes[active_idx];
                if sol.strip_aero.is_empty() {
                    ui.colored_label(
                        Color32::from_rgb(200, 185, 130),
                        "No NBL strip tables present in this regime (solve from an .in model or load a full .ou report).",
                    );
                    return;
                }
                let mut clicked_strip = None;
                let selected_strip = self.selected_strip;
                egui::ScrollArea::both()
                    .id_salt("kse_strip_nbl_table_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        egui::Grid::new("kse_strip_nbl_table_grid")
                            .striped(true)
                            .spacing([10.0, 4.0])
                            .show(ui, |ui| {
                                for h in [
                                    "NBL", "KGSS", "CHORD", "AREA", "XB", "YB", "ZB", "X", "Y",
                                    "Z", "CN", "CX", "CY", "CZ", "MX_cg", "MY_cg", "MZ_cg",
                                    "MX_loc", "MY_loc", "MZ_loc", "GVOR",
                                ] {
                                    ui.strong(h);
                                }
                                ui.end_row();

                                for (idx, sa) in sol.strip_aero.iter().enumerate() {
                                    let is_cur = idx == selected_strip;
                                    if ui
                                        .selectable_label(is_cur, format!("{}", sa.strip_id))
                                        .on_hover_text(
                                            "Click to select this strip for chordwise -Cp(x/c) inspection",
                                        )
                                        .clicked()
                                    {
                                        clicked_strip = Some(idx);
                                    }
                                    ui.monospace(format!("{}", sa.kgss));
                                    ui.monospace(format!("{:.4}", sa.chord));
                                    ui.monospace(format!("{:.5}", sa.area));
                                    ui.monospace(format!("{:+.4}", sa.ref_pt.x));
                                    ui.monospace(format!("{:+.4}", sa.ref_pt.y));
                                    ui.monospace(format!("{:+.4}", sa.ref_pt.z));
                                    ui.monospace(format!("{:+.5}", sa.force_xyz.x));
                                    ui.monospace(format!("{:+.5}", sa.force_xyz.y));
                                    ui.monospace(format!("{:+.5}", sa.force_xyz.z));
                                    ui.monospace(format!("{:.5}", sa.nbl_cn));
                                    ui.monospace(format!("{:+.5}", sa.cx));
                                    ui.monospace(format!("{:+.5}", sa.cy));
                                    ui.monospace(format!("{:+.5}", sa.cz));
                                    ui.monospace(format!("{:+.5}", sa.moment_cg.x));
                                    ui.monospace(format!("{:+.5}", sa.moment_cg.y));
                                    ui.monospace(format!("{:+.5}", sa.moment_cg.z));
                                    ui.monospace(format!("{:+.5}", sa.moment_local.x));
                                    ui.monospace(format!("{:+.5}", sa.moment_local.y));
                                    ui.monospace(format!("{:+.5}", sa.moment_local.z));
                                    ui.monospace(format!("{:+.5}", sa.gvor));
                                    ui.end_row();
                                }
                            });
                    });
                if let Some(s_idx) = clicked_strip {
                    self.selected_strip = s_idx;
                    self.mark_dirty();
                }
            }
            ResultsTableMode::StructuralLoads => {
                ui.horizontal_wrapped(|ui| {
                    ui.selectable_value(
                        &mut self.structural_cfg.use_mass_load_factor,
                        true,
                        "Mass + Load Factor",
                    );
                    ui.selectable_value(
                        &mut self.structural_cfg.use_mass_load_factor,
                        false,
                        "Direct q_inf (Pa)",
                    );
                    if self.structural_cfg.use_mass_load_factor {
                        ui.label("m0:");
                        ui.add(
                            egui::DragValue::new(&mut self.structural_cfg.mass_kg)
                                .speed(0.5)
                                .range(0.1..=50_000.0)
                                .suffix(" kg"),
                        );
                        ui.label("n_y:");
                        ui.add(
                            egui::DragValue::new(&mut self.structural_cfg.load_factor_ny)
                                .speed(0.1)
                                .range(0.1..=12.0)
                                .suffix(" g"),
                        );
                    } else {
                        ui.label("q_inf:");
                        ui.add(
                            egui::DragValue::new(&mut self.structural_cfg.dynamic_pressure_pa)
                                .speed(10.0)
                                .range(1.0..=500_000.0)
                                .suffix(" Pa"),
                        );
                    }
                    ui.label("Spar x_EA/c:");
                    ui.add(
                        egui::DragValue::new(&mut self.structural_cfg.elastic_axis_xc)
                            .speed(0.01)
                            .range(0.10..=0.75),
                    );
                });

                let Some(rep) = compute_wing_structural_loads(
                    &self.doc,
                    self.active_regime,
                    &self.structural_cfg,
                ) else {
                    ui.colored_label(
                        Color32::from_rgb(200, 185, 130),
                        "No lifting-wing NBL strips available to integrate structural beam loads.",
                    );
                    return;
                };

                ui.label(
                    RichText::new(format!(
                        "q_inf = {:.1} Pa  |  Root Shear Q_0 = {:.1} N  |  Root Bending M_0 = {:.2} N·m  |  Root Torsion M_t0 = {:.2} N·m",
                        rep.dynamic_pressure_pa,
                        rep.root_shear_n,
                        rep.root_bending_nm,
                        rep.root_torsion_nm
                    ))
                    .small()
                    .strong()
                    .color(Color32::from_rgb(138, 224, 178)),
                );
                ui.add_space(2.0);

                egui::ScrollArea::both()
                    .id_salt("kse_structural_table_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        egui::Grid::new("kse_structural_table_grid")
                            .striped(true)
                            .spacing([12.0, 4.0])
                            .show(ui, |ui| {
                                for h in [
                                    "NBL",
                                    "Z, m",
                                    "dZ, m",
                                    "Chord, m",
                                    "X_EA, m",
                                    "q_y, N/m",
                                    "dF_y, N",
                                    "Shear Q, N",
                                    "Bending M, N·m",
                                    "Torsion M_t, N·m",
                                ] {
                                    ui.strong(h);
                                }
                                ui.end_row();
                                for st in &rep.stations {
                                    ui.monospace(format!("{}", st.strip_id));
                                    ui.monospace(format!("{:.4}", st.z_m));
                                    ui.monospace(format!("{:.4}", st.dz_m));
                                    ui.monospace(format!("{:.4}", st.chord_m));
                                    ui.monospace(format!("{:.4}", st.x_ea_m));
                                    ui.monospace(format!("{:+.2}", st.running_load_n_per_m));
                                    ui.monospace(format!("{:+.2}", st.strip_force_n));
                                    ui.monospace(format!("{:+.2}", st.shear_n));
                                    ui.monospace(format!("{:+.3}", st.bending_nm));
                                    ui.monospace(format!("{:+.4}", st.torsion_nm));
                                    ui.end_row();
                                }
                            });
                    });
            }
        }
    }

    fn show_in_editor(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        ui.horizontal_wrapped(|ui| {
            if ui
                .button("⚡ Preview 3D Mesh")
                .on_hover_text("Instantly rebuild the 3D panel mesh from .in deck without running the solver")
                .clicked()
            {
                let _ = self.apply_editor_preview();
            }
            if ui
                .add_enabled(
                    self.solver_rx.is_none(),
                    egui::Button::new("▶ Parse & Run Solver"),
                )
                .clicked()
                && self.apply_editor_preview()
            {
                self.start_background_solve(ctx.clone());
            }
            if ui.button("💾 Save .in...").clicked() {
                let stem = self.default_stem();
                self.dialogs.request_native(
                    DialogIntent::SaveIn,
                    Some(format!("{stem}.in")),
                    ctx.clone(),
                );
            }
            ui.label(
                RichText::new("Fixed-column aerodynamic input deck format (I3 / F7.0)")
                    .small()
                    .color(Color32::GRAY),
            );
            if self.solved_revision != Some(self.input_revision) && !self.doc.regimes.is_empty() {
                ui.colored_label(
                    Color32::from_rgb(255, 200, 96),
                    "⚠ Unapplied .in edits — click Parse & Run Solver",
                );
            }
        });
        ui.add_space(4.0);

        egui::ScrollArea::vertical()
            .id_salt("kse_in_editor_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
            let resp = ui.add(
                egui::TextEdit::multiline(&mut self.editor_buffer)
                    .code_editor()
                    .desired_width(f32::INFINITY)
                    .desired_rows(12),
            );
            if resp.changed() {
                self.input_revision = self.input_revision.wrapping_add(1);
                if matches!(self.doc.source, DocumentSource::InputDeck(Some(_))) {
                    self.modified_from_disk_source = true;
                }
            }
        });
    }

    fn show_central_viewport(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ctx, |ui| {
                let rect = ui.available_rect_before_wrap();
                let modal_open = self.has_open_modal();
                let response = ui.allocate_rect(rect, Sense::click_and_drag());

                if !modal_open {
                    if response.dragged_by(egui::PointerButton::Primary) {
                        let delta = response.drag_delta();
                        let shift = ctx.input(|i| i.modifiers.shift);
                        if shift {
                            self.camera.pan(delta.x, delta.y, rect.height());
                        } else {
                            self.camera.orbit(delta.x, delta.y);
                        }
                    }
                    if response.dragged_by(egui::PointerButton::Secondary)
                        || response.dragged_by(egui::PointerButton::Middle)
                    {
                        let delta = response.drag_delta();
                        self.camera.pan(delta.x, delta.y, rect.height());
                    }
                    if response.hovered() {
                        let scroll_y = ctx.input(|i| i.smooth_scroll_delta.y);
                        if scroll_y.abs() > 0.1 {
                            let factor = (-scroll_y * 0.0018).exp();
                            self.camera.zoom(factor);
                        }
                    }
                    if response.double_clicked() && !self.doc.is_empty() {
                        self.fit_camera_to_scene();
                    } else if response.clicked_by(egui::PointerButton::Primary)
                        && !self.doc.is_empty()
                        && let Some(pos) = response.interact_pointer_pos() {
                            let vp = [rect.min.x, rect.min.y, rect.width(), rect.height()];
                            if let Some((orig, dir)) =
                                self.camera.unproject_ray([pos.x, pos.y], vp)
                            {
                                let hit = pick_panel(&self.doc, &self.scene_settings, orig, dir);
                                self.selected_panel = hit;
                                if let Some(h) = hit {
                                    self.selected_strip = h.strip_idx;
                                }
                                self.mark_dirty();
                            }
                        }
                }

                self.rebuild_scene_if_needed();

                let aspect = (rect.width() / rect.height().max(1.0)).max(0.05);
                self.last_viewport_aspect = aspect;

                if let Some(ref gl_arc) = self.gl_renderer {
                    let ppp = ctx.pixels_per_point();
                    let screen_h_px = (ctx.screen_rect().height() * ppp).round() as i32;
                    let vx = (rect.min.x * ppp).round() as i32;
                    let vw = (rect.width() * ppp).round() as i32;
                    let vh = (rect.height() * ppp).round() as i32;
                    let vy = screen_h_px - ((rect.max.y * ppp).round() as i32);

                    let mvp = self.camera.view_proj_matrix(aspect);
                    let eye_dir = normalize3(sub3(self.camera.eye(), self.camera.target));
                    let has_scalars =
                        !self.doc.regimes.is_empty() || self.doc.has_geo_scalars();

                    let params = GlPaintParams {
                        mvp,
                        eye_dir,
                        bg_color: self.scene_settings.bg_rgba_f32(),
                        lighting: self.scene_settings.lighting,
                        show_isolines: self.colormap.show_isolines
                            && self.scalar_field != ScalarField::ElementId
                            && has_scalars,
                        isoline_levels: self.colormap.isoline_count as f32,
                        viewport_px: [vx, vy, vw, vh],
                    };

                    let upload_data = if self.gpu_dirty {
                        self.gpu_dirty = false;
                        Some((
                            self.built_scene.tri_verts.clone(),
                            self.built_scene.line_verts.clone(),
                        ))
                    } else {
                        None
                    };
                    let capture = self.pending_capture.take();

                    let renderer_cb = Arc::clone(gl_arc);
                    let cb = egui_glow::CallbackFn::new(move |_info, painter| {
                        if let Ok(mut guard) = renderer_cb.lock() {
                            if let Some((ref tris, ref lines)) = upload_data {
                                guard.upload(painter.gl(), tris, lines);
                            }
                            guard.paint(painter.gl(), &params, capture.as_ref());
                        }
                    });
                    ui.painter().add(egui::PaintCallback {
                        rect,
                        callback: Arc::new(cb),
                    });
                }

                self.draw_viewport_overlays(ui, rect);
                // Render the empty-scene welcome card strictly on the CentralPanel background layer
                // and hide it completely whenever any floating modal window is open so it NEVER overlaps
                // `InAppFileBrowser`, `Set User View`, `About`, or top-bar dropdown menus.
                if self.doc.is_empty() && !modal_open {
                    self.show_empty_welcome_overlay(ctx, ui, rect);
                }
            });
    }

    fn show_empty_welcome_overlay(
        &mut self,
        ctx: &egui::Context,
        parent_ui: &mut egui::Ui,
        viewport_rect: Rect,
    ) {
        let card_w = 535.0_f32.min((viewport_rect.width() - 32.0).max(280.0));
        let desired_h: f32 = if self.dialogs.recent_files.is_empty() {
            248.0
        } else {
            350.0
        };
        let card_h = desired_h.min((viewport_rect.height() - 28.0).max(160.0));
        let card_pos = Pos2::new(
            viewport_rect.center().x - 0.5 * card_w,
            (viewport_rect.center().y - 0.5 * card_h).max(viewport_rect.min.y + 14.0),
        );
        let card_rect = Rect::from_min_size(card_pos, Vec2::new(card_w, card_h));

        parent_ui.allocate_new_ui(egui::UiBuilder::new().max_rect(card_rect), |ui| {
            egui::Frame::window(ui.style())
                .fill(Color32::from_rgba_unmultiplied(18, 24, 36, 236))
                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(46, 68, 102)))
                .corner_radius(CornerRadius::same(12))
                .inner_margin(egui::Margin::same(22))
                .show(ui, |ui| {
                    ui.set_width((card_w - 44.0).max(220.0));
                    egui::ScrollArea::vertical()
                        .id_salt("kse_welcome_card_scroll")
                        .auto_shrink([false, true])
                        .max_height((card_h - 44.0).max(110.0))
                        .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::Image::new(&self.brand_textures.card_icon)
                                .fit_to_exact_size(Vec2::splat(CARD_ICON_PT)),
                        );
                        ui.add_space(8.0);
                        ui.vertical(|ui| {
                            ui.label(
                                RichText::new("KSE Aero — 3D Aerodynamic Studio")
                                    .strong()
                                    .size(18.5)
                                    .color(Color32::from_rgb(230, 238, 250)),
                            );
                            ui.label(
                                RichText::new(
                                    "Open an aerodynamic model or drag & drop a file anywhere into this viewport.",
                                )
                                .color(Color32::from_rgb(160, 178, 204)),
                            );
                        });
                    });

                    ui.add_space(14.0);
                    ui.horizontal_wrapped(|ui| {
                        let open_btn = egui::Button::new(
                            RichText::new("📂 Open Model File... (Ctrl+O)")
                                .strong()
                                .color(Color32::from_rgb(14, 24, 38)),
                        )
                        .fill(Color32::from_rgb(82, 186, 255));
                        if ui.add_enabled(!self.dialogs.is_busy(), open_btn).clicked() {
                            self.dialogs.request_native(
                                DialogIntent::OpenDocument,
                                None,
                                ctx.clone(),
                            );
                        }

                        if ui.button("📁 Built-in Browser (Ctrl+Shift+O)").clicked() {
                            self.dialogs
                                .open_in_app_browser(DialogIntent::OpenDocument, None);
                        }
                    });

                    ui.add_space(6.0);
                    ui.horizontal_wrapped(|ui| {
                        let demo_btn = egui::Button::new(
                            RichText::new("✨ Falcon 3D UAV Showcase")
                                .strong()
                                .color(Color32::from_rgb(20, 32, 24)),
                        )
                        .fill(Color32::from_rgb(88, 222, 138));
                        if ui
                            .add(demo_btn)
                            .on_hover_text(
                                "Load 5-element Falcon Winglet UAV with carved +14 deg single-slotted takeoff flaps, dual-element 3D Cp hedgehog, isolines, wake, 3D streamlines & full stability polars",
                            )
                            .clicked()
                        {
                            self.load_falcon_showcase(ctx);
                        }

                        if ui
                            .button("➕ New Parametric 3D Wing")
                            .on_hover_text(
                                "Start designing a fresh parametric 3D cambered wing from scratch in 3D Geometry Studio",
                            )
                            .clicked()
                        {
                            self.new_parametric_wing(ctx);
                        }
                    });

                    ui.add_space(10.0);
                    ui.label(
                        RichText::new(
                            "Supported formats:  .in (3D Model Deck)  •  .ou (Solver Report)  •  .geo / .dat / .3dr  •  .3do  •  .cfg",
                        )
                        .small()
                        .color(Color32::from_rgb(125, 146, 176)),
                    );

                    if !self.dialogs.recent_files.is_empty() {
                        ui.add_space(10.0);
                        ui.separator();
                        ui.label(
                            RichText::new("Recent Files")
                                .strong()
                                .small()
                                .color(Color32::from_rgb(180, 198, 224)),
                        );
                        let recents: Vec<PathBuf> =
                            self.dialogs.recent_files.iter().take(5).cloned().collect();
                        for rf in recents {
                            let lbl = rf
                                .file_name()
                                .map(|s| s.to_string_lossy().into_owned())
                                .unwrap_or_else(|| rf.display().to_string());
                            if ui
                                .small_button(format!("📄 {lbl}"))
                                .on_hover_text(rf.display().to_string())
                                .clicked()
                            {
                                self.load_path(&rf, ctx);
                            }
                        }
                    }
                        });
                });
        });
    }

    fn draw_viewport_overlays(&self, ui: &egui::Ui, rect: Rect) {
        let painter = ui.painter_at(rect);
        let dark_bg = self.scene_settings.is_dark_background();
        let text_col = if dark_bg {
            Color32::from_rgb(225, 232, 245)
        } else {
            Color32::from_rgb(20, 26, 38)
        };
        let panel_bg = if dark_bg {
            Color32::from_rgba_unmultiplied(15, 20, 28, 198)
        } else {
            Color32::from_rgba_unmultiplied(255, 255, 255, 224)
        };

        // Projected 3D node/panel numbers & scalar values
        if self.scene_settings.show_node_numbers || self.scene_settings.show_node_values {
            let vp = [rect.min.x, rect.min.y, rect.width(), rect.height()];
            for lbl in &self.built_scene.hud_labels {
                if let Some([sx, sy]) = self.camera.project_to_screen(lbl.pos, vp)
                    && rect.contains(Pos2::new(sx, sy)) {
                        let txt = match (
                            self.scene_settings.show_node_numbers,
                            self.scene_settings.show_node_values,
                        ) {
                            (true, true) => {
                                format!("#{} ({:+.2})", lbl.panel_number, lbl.scalar_value)
                            }
                            (true, false) => format!("#{}", lbl.panel_number),
                            (false, true) => format!("{:+.2}", lbl.scalar_value),
                            (false, false) => String::new(),
                        };
                        painter.text(
                            Pos2::new(sx, sy),
                            egui::Align2::CENTER_CENTER,
                            txt,
                            egui::FontId::monospace(10.0),
                            text_col,
                        );
                    }
            }
        }

        // Colorbar legend
        let has_scalars = !self.doc.regimes.is_empty() || self.doc.has_geo_scalars();
        if self.scalar_field != ScalarField::ElementId && has_scalars {
            let bar_w = 18.0;
            let bar_h = (rect.height() * 0.52).clamp(120.0, 300.0);
            let card_rect = Rect::from_min_size(
                Pos2::new(rect.max.x - 104.0, rect.min.y + 16.0),
                Vec2::new(90.0, bar_h + 44.0),
            );
            painter.rect_filled(card_rect, CornerRadius::same(6), panel_bg);
            painter.rect_stroke(
                card_rect,
                CornerRadius::same(6),
                Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(120, 140, 170, 95)),
                egui::StrokeKind::Inside,
            );

            painter.text(
                Pos2::new(card_rect.min.x + 8.0, card_rect.min.y + 8.0),
                egui::Align2::LEFT_TOP,
                self.scalar_field.short_unit(),
                egui::FontId::proportional(12.5),
                text_col,
            );

            let bar_x = card_rect.min.x + 10.0;
            let bar_y0 = card_rect.min.y + 28.0;
            let steps = 48;
            let step_h = bar_h / (steps as f32);
            for i in 0..steps {
                let t = 1.0 - (i as f32 + 0.5) / (steps as f32);
                let val =
                    self.colormap.min_val + t * (self.colormap.max_val - self.colormap.min_val);
                let [r, g, b] = self.colormap.sample_rgb_u8(val);
                let seg = Rect::from_min_size(
                    Pos2::new(bar_x, bar_y0 + (i as f32) * step_h),
                    Vec2::new(bar_w, step_h + 0.8),
                );
                painter.rect_filled(seg, CornerRadius::ZERO, Color32::from_rgb(r, g, b));
            }
            painter.rect_stroke(
                Rect::from_min_size(Pos2::new(bar_x, bar_y0), Vec2::new(bar_w, bar_h)),
                CornerRadius::ZERO,
                Stroke::new(1.0_f32, text_col),
                egui::StrokeKind::Inside,
            );

            let ticks = 5;
            for k in 0..=ticks {
                let frac = k as f32 / ticks as f32;
                let y = bar_y0 + frac * bar_h;
                let val = self.colormap.max_val
                    - frac * (self.colormap.max_val - self.colormap.min_val);
                painter.line_segment(
                    [Pos2::new(bar_x + bar_w, y), Pos2::new(bar_x + bar_w + 4.0, y)],
                    Stroke::new(1.0_f32, text_col),
                );
                painter.text(
                    Pos2::new(bar_x + bar_w + 7.0, y),
                    egui::Align2::LEFT_CENTER,
                    format!("{val:+.2}"),
                    egui::FontId::monospace(10.5),
                    text_col,
                );
            }
        }

        let hint = "LMB: Orbit / Pick Panel  |  RMB / Shift+LMB: Pan  |  Wheel: Zoom  |  ◀/▶: Regime  |  Ctrl+O: Open  |  Ctrl+Shift+C: Copy Image";
        painter.text(
            Pos2::new(rect.min.x + 12.0, rect.max.y - 10.0),
            egui::Align2::LEFT_BOTTOM,
            hint,
            egui::FontId::proportional(11.0),
            Color32::from_rgba_unmultiplied(text_col.r(), text_col.g(), text_col.b(), 155),
        );
    }

    fn show_user_view_modal(&mut self, ctx: &egui::Context) {
        if !self.show_user_view_window {
            return;
        }
        let screen = ctx.screen_rect();
        let max_sz = (screen.size() - Vec2::splat(32.0)).max(Vec2::new(260.0, 180.0));
        let def_pos = Pos2::new(
            (screen.center().x - 160.0).max(screen.min.x + 16.0),
            (screen.center().y - 100.0).max(screen.min.y + 16.0),
        );
        let mut open = self.show_user_view_window;
        egui::Window::new("🎯 Set User View (Camera Angles)")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .constrain_to(screen)
            .default_pos(def_pos)
            .max_size(max_sz)
            .show(ctx, |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("kse_user_view_scroll")
                    .auto_shrink([false, true])
                    .show(ui, |ui| {
                        let mut changed = false;
                        egui::Grid::new("user_view_grid")
                            .num_columns(2)
                            .spacing([12.0, 6.0])
                            .show(ui, |ui| {
                                ui.label("Rotate about X (Roll, °):");
                                changed |= ui
                                    .add(
                                        egui::DragValue::new(&mut self.user_view_angles_deg[0])
                                            .speed(1.0),
                                    )
                                    .changed();
                                ui.end_row();

                                ui.label("Rotate about Y (Yaw, °):");
                                changed |= ui
                                    .add(
                                        egui::DragValue::new(&mut self.user_view_angles_deg[1])
                                            .speed(1.0),
                                    )
                                    .changed();
                                ui.end_row();

                                ui.label("Rotate about Z (Pitch, °):");
                                changed |= ui
                                    .add(
                                        egui::DragValue::new(&mut self.user_view_angles_deg[2])
                                            .speed(1.0)
                                            .range(-88.0..=88.0),
                                    )
                                    .changed();
                                ui.end_row();
                            });
                        if changed {
                            self.camera.set_user_angles_deg(self.user_view_angles_deg);
                        }
                        ui.add_space(6.0);
                        ui.horizontal(|ui| {
                            if ui.button("Apply").clicked() {
                                self.camera.set_user_angles_deg(self.user_view_angles_deg);
                            }
                            if ui.button("Reset to Isometric").clicked() {
                                self.camera.apply_preset(CameraPreset::Isometric);
                                self.user_view_angles_deg = self.camera.user_angles_deg();
                            }
                        });
                    });
            });
        self.show_user_view_window = open;
    }

    fn show_shortcuts_modal(&mut self, ctx: &egui::Context) {
        if !self.show_shortcuts_window {
            return;
        }
        let screen = ctx.screen_rect();
        let max_sz = (screen.size() - Vec2::splat(32.0)).max(Vec2::new(320.0, 220.0));
        let def_sz = Vec2::new(720.0_f32.min(max_sz.x), 495.0_f32.min(max_sz.y));
        let def_pos = Pos2::new(
            (screen.center().x - 0.5 * def_sz.x).max(screen.min.x + 16.0),
            (screen.center().y - 0.5 * def_sz.y).max(screen.min.y + 16.0),
        );
        let mut open = self.show_shortcuts_window;
        egui::Window::new("📋 Keyboard & Mouse Shortcuts")
            .open(&mut open)
            .collapsible(false)
            .resizable(true)
            .constrain_to(screen)
            .default_pos(def_pos)
            .max_size(max_sz)
            .default_size(def_sz)
            .show(ctx, |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("kse_shortcuts_scroll")
                    .auto_shrink([false, true])
                    .show(ui, |ui| {
                        egui::Grid::new("kse_shortcuts_grid")
                            .striped(true)
                            .spacing([18.0, 5.0])
                            .show(ui, |ui| {
                                for (key, desc) in [
                                    ("Left Mouse Drag", "Orbit 3D camera around target"),
                                    ("Right / Middle Drag or Shift+LMB", "Pan 3D camera in view plane"),
                                    ("Mouse Wheel", "Smooth exponential zoom"),
                                    ("Left Click on Panel", "Pick 3D panel (Panel Info & strip selection)"),
                                    ("Double Click or F", "Fit 3D model to viewport"),
                                    ("Left / Right Arrow", "Step across solved flight regimes"),
                                    ("F5", "Run 3D aerodynamic solver"),
                                    ("W / L / O", "Toggle Wireframe / 3D Lighting / Orthographic view"),
                                    ("Ctrl + O", "Open model file (system file dialog)"),
                                    ("Ctrl + Shift + O", "Open built-in cross-platform File Browser"),
                                    ("Ctrl + S / Ctrl + Shift + S", "Save .in deck (prompts new filename on modified disk file) / Save As..."),
                                    ("Ctrl + Z / Ctrl + Y", "Undo / Redo inside 2D Airfoil Studio"),
                                    ("Ctrl+Click / Shift+Drag", "Multi-point & marquee box selection in 2D Airfoil Studio"),
                                    ("Shift + Drag / Shift + Arrows", "Single-axis lock / 10x fine nudge in 2D Airfoil Studio"),
                                    ("Ctrl + R", "Reload current file from disk"),
                                    ("Ctrl + W", "Close current model and clear workspace"),
                                    ("Ctrl + D", "Show / hide bottom engineering dock"),
                                    ("Ctrl + Shift + C", "Copy 3D viewport render to clipboard"),
                                    ("F1", "Open / close Keyboard & Mouse Shortcuts"),
                                    ("Ctrl + Q", "Exit KSE Aero"),
                                ] {
                                    ui.monospace(key);
                                    ui.label(desc);
                                    ui.end_row();
                                }
                            });
                    });
            });
        self.show_shortcuts_window = open;
    }

    fn show_about_modal(&mut self, ctx: &egui::Context) {
        if !self.show_about_window {
            return;
        }
        let screen = ctx.screen_rect();
        let max_sz = (screen.size() - Vec2::splat(32.0)).max(Vec2::new(320.0, 220.0));
        let def_w = 560.0_f32.min(max_sz.x);
        let def_pos = Pos2::new(
            (screen.center().x - 0.5 * def_w).max(screen.min.x + 16.0),
            (screen.center().y - 160.0).max(screen.min.y + 16.0),
        );
        let mut open = self.show_about_window;
        egui::Window::new("ℹ About KSE Aero")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .constrain_to(screen)
            .default_pos(def_pos)
            .default_width(def_w)
            .max_size(max_sz)
            .show(ctx, |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("kse_about_scroll")
                    .auto_shrink([false, true])
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.add(
                                egui::Image::new(&self.brand_textures.about_icon)
                                    .fit_to_exact_size(Vec2::splat(ABOUT_ICON_PT)),
                            );
                            ui.heading("KSE Aero — 3D Aerodynamic Studio");
                        });
                        ui.add_space(4.0);
                        ui.label("Unified cross-platform aerodynamic modeling, flow solving & 3D post-processing suite:");
                        ui.label("• Embedded 3D panel-vortex potential solver, nonlinear 3D free-wake rollup (neL=1) & boundary-layer engines");
                        ui.label("• Interactive 3D high-lift & control-surface builder (plain/slotted flaps, differential ailerons, slats)");
                        ui.label("• Interactive 2D Airfoil Studio with multi-point fairing, UIUC .dat import/export & NACA generator");
                        ui.label("• Hardware-accelerated OpenGL 3.3 viewport, 3D section slicer with normal Cp hedgehog & isolines");
                        ui.label("• Multi-run polar & Cp comparison overlays, 1400x860 PNG chart export, and native Excel (.xlsx) reports");
                        ui.add_space(6.0);
                        ui.monospace("Author: Andrii Tatarenkov <andrii.tatarenkov.26@kse.org.ua>");
                        ui.monospace("License: MIT (see LICENSE)");
                    });
            });
        self.show_about_window = open;
    }
}

fn edit_transform_inline(ui: &mut egui::Ui, salt: &str, tf: &mut Transform3D) -> bool {
    let mut ch = false;
    egui::CollapsingHeader::new(format!("Transform ({salt})"))
        .default_open(false)
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label("Move:");
                for v in &mut tf.translate {
                    ch |= ui.add(egui::DragValue::new(v).speed(0.02)).changed();
                }
            });
            ui.horizontal(|ui| {
                ui.label("Rot°:");
                for v in &mut tf.rotate_deg {
                    ch |= ui.add(egui::DragValue::new(v).speed(0.5)).changed();
                }
            });
            ui.horizontal(|ui| {
                ui.label("Scale:");
                for v in &mut tf.scale {
                    ch |= ui
                        .add(
                            egui::DragValue::new(v)
                                .speed(0.02)
                                .range(-100.0..=100.0),
                        )
                        .changed();
                }
            });
            ui.horizontal(|ui| {
                ch |= ui.checkbox(&mut tf.mirror_xy, "Mir XY").changed();
                ch |= ui.checkbox(&mut tf.mirror_xz, "Mir XZ").changed();
                ch |= ui.checkbox(&mut tf.mirror_yz, "Mir YZ").changed();
                if ui.small_button("Reset").clicked() {
                    *tf = Transform3D::default();
                    ch = true;
                }
            });
        });
    ch
}

/// Pick the flight regime closest to typical cruise `Alpha ≈ +4.0°` so both ascending
/// (`-10°..+15°`) and descending (`+13°..-6°`, e.g. `Kpyk_V1.IN`) decks open at a clean
/// lifting cruise attitude rather than extreme deep stall.
fn select_cruise_regime_index(regs: &[RegimeSolution]) -> usize {
    regs.iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            (a.regime.alpha_deg - 4.0)
                .abs()
                .total_cmp(&(b.regime.alpha_deg - 4.0).abs())
        })
        .map(|(idx, _)| idx)
        .unwrap_or(0)
}

fn write_color_image_png(path: &Path, img: &egui::ColorImage) -> Result<(), String> {
    let w = img.width() as u32;
    let h = img.height() as u32;
    if w == 0 || h == 0 {
        return Err("empty screenshot dimensions".into());
    }
    let mut rgba = Vec::with_capacity(img.pixels.len() * 4);
    for px in &img.pixels {
        rgba.extend_from_slice(&px.to_array());
    }
    let file = fs::File::create(path)
        .map_err(|e| format!("failed to create {}: {e}", path.display()))?;
    let writer = std::io::BufWriter::new(file);
    let mut encoder = png::Encoder::new(writer, w, h);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut png_writer = encoder
        .write_header()
        .map_err(|e| format!("PNG header error: {e}"))?;
    png_writer
        .write_image_data(&rgba)
        .map_err(|e| format!("PNG data error: {e}"))
}

/// Pick a representative mid-span lifting wing strip (`kgss != 3 && fin < 1`) so the
/// `-Cp(x/c)` chordwise airfoil chart opens on the main wing instead of fuselage nose ring #0.
fn select_default_wing_strip(strips: &[Strip]) -> usize {
    let lifting: Vec<usize> = strips
        .iter()
        .enumerate()
        .filter(|(_, s)| s.kgss != 3 && s.fin < 1 && s.panel_count >= 4)
        .map(|(idx, _)| idx)
        .collect();
    if !lifting.is_empty() {
        lifting[lifting.len() / 3]
    } else {
        0
    }
}

fn configure_studio_style(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::default();
    if let Some(prop) = fonts.families.get_mut(&egui::FontFamily::Proportional)
        && !prop.iter().any(|name| name == "Hack") {
            prop.push("Hack".to_owned());
        }
    ctx.set_fonts(fonts);

    let mut visuals = egui::Visuals::dark();
    visuals.window_fill = Color32::from_rgb(20, 24, 32);
    visuals.panel_fill = Color32::from_rgb(22, 26, 35);
    visuals.widgets.noninteractive.bg_fill = Color32::from_rgb(28, 33, 44);
    visuals.selection.bg_fill = Color32::from_rgb(45, 118, 210);
    ctx.set_theme(egui::ThemePreference::Dark);
    ctx.set_visuals_of(egui::Theme::Dark, visuals.clone());
    ctx.set_visuals_of(egui::Theme::Light, visuals);
}
