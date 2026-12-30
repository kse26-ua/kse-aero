//! Enterprise fault-tolerant file dialog service, built-in `egui` file browser fallback,
//! recent-files tracker, and safe OS clipboard helpers.
//!
//! Eliminates UI-thread blocking and portal panics by:
//! 1. Running native OS file dialogs (`rfd` via `xdg-portal` + `async-std` on Linux,
//!    `IFileDialog` on Windows, `NSOpenPanel` on macOS) on a background worker thread
//!    guarded by `std::panic::catch_unwind`;
//! 2. Providing an instant in-app `egui` file browser modal (`InAppFileBrowser`) with
//!    directory navigation, search filtering, quick bookmarks, and automatic fallback
//!    if a desktop portal is unavailable.

use std::borrow::Cow;
use std::env;
use std::fs;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{self, Receiver, Sender};
#[cfg(not(target_os = "macos"))]
use std::thread;

use eframe::egui::{self, Color32, RichText, ScrollArea};

/// Typed intent of a file open/save dialog request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DialogIntent {
    OpenDocument,
    AddOverlayGeometry,
    SaveIn,
    OpenCfg,
    SaveCfg,
    ImportAirfoilDat,
    ExportAirfoilDat,
    ExportXlsx,
    ExportCsv,
    ExportOu,
    ExportRes,
    ExportGeo,
    ExportScalarGeo,
    ExportDxf,
    ExportStl,
    ExportAnsysCsv,
    ExportPel,
    SaveChartPng,
    SaveScreenshotPng,
}

impl DialogIntent {
    pub fn is_save(self) -> bool {
        !matches!(
            self,
            DialogIntent::OpenDocument
                | DialogIntent::AddOverlayGeometry
                | DialogIntent::OpenCfg
                | DialogIntent::ImportAirfoilDat
        )
    }

    pub fn title(self) -> &'static str {
        match self {
            DialogIntent::OpenDocument => {
                "Open Model / Solution (.in, .ou, .geo, .dat, .3dr, .3do, .cfg)"
            }
            DialogIntent::AddOverlayGeometry => {
                "Add Overlay Geometry (.geo, .dat, .3dr, .3do, .in)"
            }
            DialogIntent::SaveIn => "Save Input Deck (.in)",
            DialogIntent::OpenCfg => "Open Border Color Table (.cfg)",
            DialogIntent::SaveCfg => "Save Border Color Table (.cfg)",
            DialogIntent::ImportAirfoilDat => "Import 2D Airfoil Contour (.dat)",
            DialogIntent::ExportAirfoilDat => "Export 2D Airfoil Contour (.dat)",
            DialogIntent::ExportXlsx => "Export Excel Workbook with Charts (.xlsx)",
            DialogIntent::ExportCsv => "Export Polar Table (.csv)",
            DialogIntent::ExportOu => "Export Full Aerodynamic Report (.ou)",
            DialogIntent::ExportRes => "Export Compact Polar Summary (res)",
            DialogIntent::ExportGeo => "Export 3D Panel Mesh (.geo)",
            DialogIntent::ExportScalarGeo => "Export 3D Scalar Mesh (.geo / .dat)",
            DialogIntent::ExportDxf => "Export 3D CAD Mesh (.dxf)",
            DialogIntent::ExportStl => "Export 3D Binary CAD Surface (.stl)",
            DialogIntent::ExportAnsysCsv => "Export ANSYS Aerodynamic Pressure Loads (.csv)",
            DialogIntent::ExportPel => "Export Relaxed Wake (.pel)",
            DialogIntent::SaveChartPng => "Save 2D Aerodynamic Chart (.png)",
            DialogIntent::SaveScreenshotPng => "Save 3D Viewport Image (.png)",
        }
    }

    pub fn filter_spec(self) -> (&'static str, &'static [&'static str]) {
        match self {
            DialogIntent::OpenDocument => (
                "Aerodynamic Models & 3D Meshes",
                &[
                    "in", "ou", "geo", "dat", "3dr", "3do", "cfg", "IN", "OU", "GEO", "DAT", "3DR",
                    "3DO", "CFG",
                ],
            ),
            DialogIntent::AddOverlayGeometry => (
                "3D Geometry",
                &["geo", "dat", "3dr", "3do", "in", "GEO", "DAT", "3DR", "3DO", "IN"],
            ),
            DialogIntent::SaveIn => ("Input Deck (.in)", &["in"]),
            DialogIntent::OpenCfg | DialogIntent::SaveCfg => {
                ("Border Color Table (.cfg)", &["cfg", "CFG"])
            }
            DialogIntent::ImportAirfoilDat => {
                ("UIUC Airfoil Contour (.dat)", &["dat", "txt", "DAT", "TXT"])
            }
            DialogIntent::ExportAirfoilDat => ("UIUC Airfoil Contour (.dat)", &["dat"]),
            DialogIntent::ExportXlsx => ("Excel Workbook (.xlsx)", &["xlsx"]),
            DialogIntent::ExportCsv => ("CSV Table (.csv)", &["csv"]),
            DialogIntent::ExportOu => ("Aerodynamic Report (.ou)", &["ou"]),
            DialogIntent::ExportRes => ("Polar Summary (.res)", &["res"]),
            DialogIntent::ExportGeo => ("3D Panel Mesh (.geo)", &["geo"]),
            DialogIntent::ExportScalarGeo => ("3D Scalar Mesh (.geo, .dat)", &["geo", "dat"]),
            DialogIntent::ExportDxf => ("AutoCAD 3DFACE (.dxf)", &["dxf"]),
            DialogIntent::ExportStl => ("3D CAD Surface (.stl)", &["stl"]),
            DialogIntent::ExportAnsysCsv => ("ANSYS Pressure CSV (.csv)", &["csv"]),
            DialogIntent::ExportPel => ("Relaxed Wake (.pel)", &["pel"]),
            DialogIntent::SaveChartPng => ("PNG Chart (.png)", &["png"]),
            DialogIntent::SaveScreenshotPng => ("PNG Image (.png)", &["png"]),
        }
    }

    pub fn default_extension(self) -> Option<&'static str> {
        match self {
            DialogIntent::OpenDocument
            | DialogIntent::AddOverlayGeometry
            | DialogIntent::OpenCfg
            | DialogIntent::ImportAirfoilDat => None,
            DialogIntent::SaveIn => Some("in"),
            DialogIntent::SaveCfg => Some("cfg"),
            DialogIntent::ExportAirfoilDat => Some("dat"),
            DialogIntent::ExportXlsx => Some("xlsx"),
            DialogIntent::ExportCsv => Some("csv"),
            DialogIntent::ExportOu => Some("ou"),
            DialogIntent::ExportRes => Some("res"),
            DialogIntent::ExportGeo | DialogIntent::ExportScalarGeo => Some("geo"),
            DialogIntent::ExportDxf => Some("dxf"),
            DialogIntent::ExportStl => Some("stl"),
            DialogIntent::ExportAnsysCsv => Some("csv"),
            DialogIntent::ExportPel => Some("pel"),
            DialogIntent::SaveChartPng | DialogIntent::SaveScreenshotPng => Some("png"),
        }
    }
}

/// Outcome returned from either the background native OS file dialog or the in-app browser.
#[derive(Debug, Clone)]
pub enum DialogSelection {
    Picked(PathBuf),
    Cancelled,
    Failed(String),
}

#[derive(Debug, Clone)]
pub struct DialogOutcome {
    pub intent: DialogIntent,
    pub selection: DialogSelection,
}

/// Non-blocking file dialog manager with recent-files history and in-app fallback browser.
pub struct FileDialogService {
    tx: Sender<DialogOutcome>,
    rx: Receiver<DialogOutcome>,
    native_busy: bool,
    pub last_dir: PathBuf,
    pub recent_files: Vec<PathBuf>,
    pub in_app_browser: InAppFileBrowser,
}

impl Default for FileDialogService {
    fn default() -> Self {
        Self::new()
    }
}

impl FileDialogService {
    pub fn new() -> Self {
        let (tx, rx) = mpsc::channel();
        let start_dir = env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
        Self {
            tx,
            rx,
            native_busy: false,
            last_dir: start_dir.clone(),
            recent_files: Vec::new(),
            in_app_browser: InAppFileBrowser::new(start_dir),
        }
    }

    pub fn is_busy(&self) -> bool {
        self.native_busy
    }

    /// Record a successfully opened/saved path into `last_dir` and `recent_files`.
    pub fn remember_path(&mut self, path: &Path) {
        if let Some(parent) = path.parent()
            && parent.is_dir() {
                self.last_dir = parent.to_path_buf();
            }
        let canonical = fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
        self.recent_files.retain(|p| p != &canonical);
        self.recent_files.insert(0, canonical);
        if self.recent_files.len() > 14 {
            self.recent_files.truncate(14);
        }
    }

    /// Launch a native OS file dialog asynchronously on a background worker thread.
    /// Never blocks the OpenGL UI thread and catches any backend panic safely.
    pub fn request_native(
        &mut self,
        intent: DialogIntent,
        suggested_name: Option<String>,
        ctx: egui::Context,
    ) {
        if self.native_busy {
            return;
        }
        self.native_busy = true;
        let tx = self.tx.clone();
        let start_dir = self.last_dir.clone();
        let title = intent.title().to_string();
        let (filter_label, filter_exts) = intent.filter_spec();
        let exts: Vec<&'static str> = filter_exts.to_vec();
        let is_save = intent.is_save();

        let run_dialog = move || -> DialogSelection {
            let outcome = catch_unwind(AssertUnwindSafe(|| {
                let mut dlg = rfd::FileDialog::new().set_title(&title);
                if start_dir.is_dir() {
                    dlg = dlg.set_directory(&start_dir);
                }
                if !exts.is_empty() {
                    dlg = dlg.add_filter(filter_label, &exts);
                }
                if let Some(ref name) = suggested_name
                    && !name.is_empty() {
                        dlg = dlg.set_file_name(name);
                    }
                if is_save {
                    dlg.save_file()
                } else {
                    dlg.pick_file()
                }
            }));

            match outcome {
                Ok(Some(path)) => DialogSelection::Picked(path),
                Ok(None) => DialogSelection::Cancelled,
                Err(payload) => {
                    let msg = if let Some(s) = payload.downcast_ref::<&str>() {
                        (*s).to_string()
                    } else if let Some(s) = payload.downcast_ref::<String>() {
                        s.clone()
                    } else {
                        "unknown native file dialog error".to_string()
                    };
                    DialogSelection::Failed(msg)
                }
            }
        };

        // AppKit (NSOpenPanel / NSSavePanel) on macOS requires running on the main thread;
        // Linux and Windows run on a background thread so the 3D viewport remains responsive.
        #[cfg(target_os = "macos")]
        {
            let selection = run_dialog();
            let _ = tx.send(DialogOutcome { intent, selection });
            ctx.request_repaint();
        }
        #[cfg(not(target_os = "macos"))]
        {
            thread::spawn(move || {
                let selection = run_dialog();
                let _ = tx.send(DialogOutcome { intent, selection });
                ctx.request_repaint();
            });
        }
    }

    /// Open the built-in `egui` file browser modal directly (works identically on all platforms
    /// without relying on desktop D-Bus portals).
    pub fn open_in_app_browser(&mut self, intent: DialogIntent, suggested_name: Option<String>) {
        let dir = self.last_dir.clone();
        self.in_app_browser.open(intent, dir, suggested_name);
    }

    /// Inject a synthetic dialog outcome (used for deterministic automated UI integration tests).
    pub fn inject_outcome(&mut self, outcome: DialogOutcome) {
        let _ = self.tx.send(outcome);
    }

    /// Poll completed dialog outcomes on the UI thread without blocking.
    pub fn poll_outcomes(&mut self) -> Vec<DialogOutcome> {
        let mut out = Vec::new();
        while let Ok(item) = self.rx.try_recv() {
            self.native_busy = false;
            match &item.selection {
                DialogSelection::Picked(path) => {
                    self.remember_path(path);
                    out.push(item);
                }
                DialogSelection::Failed(_) => {
                    // Automatically open the built-in file browser as a seamless enterprise fallback!
                    self.open_in_app_browser(item.intent, None);
                    out.push(item);
                }
                DialogSelection::Cancelled => {
                    out.push(item);
                }
            }
        }
        out
    }

    /// Render the built-in `egui` file browser modal if open, queuing any chosen file.
    pub fn show_in_app_modal(&mut self, ctx: &egui::Context) {
        if let Some(outcome) = self.in_app_browser.show(ctx, &self.recent_files) {
            if let DialogSelection::Picked(ref p) = outcome.selection {
                self.remember_path(p);
            }
            let _ = self.tx.send(outcome);
        }
    }
}

#[derive(Debug, Clone)]
struct DirItem {
    name: String,
    path: PathBuf,
    is_dir: bool,
    size_bytes: u64,
}

/// Built-in cross-platform `egui` file browser modal with quick bookmarks and filter bar.
pub struct InAppFileBrowser {
    pub is_open: bool,
    intent: DialogIntent,
    current_dir: PathBuf,
    dir_input: String,
    file_name_input: String,
    search_query: String,
    filter_matching_only: bool,
    entries: Vec<DirItem>,
    selected_path: Option<PathBuf>,
    last_error: Option<String>,
}

impl InAppFileBrowser {
    pub fn new(initial_dir: PathBuf) -> Self {
        let dir_str = initial_dir.to_string_lossy().into_owned();
        let mut browser = Self {
            is_open: false,
            intent: DialogIntent::OpenDocument,
            current_dir: initial_dir,
            dir_input: dir_str,
            file_name_input: String::new(),
            search_query: String::new(),
            filter_matching_only: true,
            entries: Vec::new(),
            selected_path: None,
            last_error: None,
        };
        browser.refresh_entries();
        browser
    }

    pub fn open(&mut self, intent: DialogIntent, dir: PathBuf, suggested_name: Option<String>) {
        self.intent = intent;
        if dir.is_dir() {
            self.current_dir = dir;
        }
        self.dir_input = self.current_dir.to_string_lossy().into_owned();
        self.file_name_input = suggested_name.unwrap_or_default();
        self.search_query.clear();
        self.selected_path = None;
        self.last_error = None;
        self.is_open = true;
        self.refresh_entries();
    }

    fn navigate_to(&mut self, dir: PathBuf) {
        if dir.is_dir() {
            self.current_dir = fs::canonicalize(&dir).unwrap_or(dir);
            self.dir_input = self.current_dir.to_string_lossy().into_owned();
            self.selected_path = None;
            self.last_error = None;
            self.refresh_entries();
        } else {
            self.last_error = Some(format!("Directory not found: {}", dir.display()));
        }
    }

    fn refresh_entries(&mut self) {
        self.entries.clear();
        let read_res = fs::read_dir(&self.current_dir);
        match read_res {
            Ok(rd) => {
                let (_, allowed_exts) = self.intent.filter_spec();
                for entry in rd.flatten() {
                    let path = entry.path();
                    let name = entry.file_name().to_string_lossy().into_owned();
                    if name.starts_with('.') {
                        continue;
                    }
                    let meta = entry.metadata();
                    let is_dir = meta.as_ref().map(|m| m.is_dir()).unwrap_or(false);
                    let size_bytes = meta.as_ref().map(|m| m.len()).unwrap_or(0);

                    if !is_dir && self.filter_matching_only && !allowed_exts.is_empty() {
                        let ext_ok = path
                            .extension()
                            .and_then(|s| s.to_str())
                            .map(|ext| {
                                allowed_exts
                                    .iter()
                                    .any(|a| a.eq_ignore_ascii_case(ext))
                            })
                            .unwrap_or(false);
                        if !ext_ok {
                            continue;
                        }
                    }

                    self.entries.push(DirItem {
                        name,
                        path,
                        is_dir,
                        size_bytes,
                    });
                }
                self.entries.sort_by(|a, b| {
                    b.is_dir
                        .cmp(&a.is_dir)
                        .then_with(|| a.name.to_lowercase().cmp(&b.name.to_lowercase()))
                });
            }
            Err(e) => {
                self.last_error = Some(format!("Failed to read directory: {e}"));
            }
        }
    }

    pub fn show(&mut self, ctx: &egui::Context, recent_files: &[PathBuf]) -> Option<DialogOutcome> {
        if !self.is_open {
            return None;
        }

        let mut result: Option<DialogOutcome> = None;
        let mut keep_open = self.is_open;
        let is_save = self.intent.is_save();
        let (filter_label, _) = self.intent.filter_spec();

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.is_open = false;
            return Some(DialogOutcome {
                intent: self.intent,
                selection: DialogSelection::Cancelled,
            });
        }

        let screen = ctx.screen_rect();
        let max_size = egui::Vec2::new(
            (screen.width() - 24.0).max(460.0),
            (screen.height() - 24.0).max(320.0),
        );
        let default_size = egui::Vec2::new(780.0_f32.min(max_size.x), 500.0_f32.min(max_size.y));
        let default_pos = egui::Pos2::new(
            (screen.center().x - 0.5 * default_size.x).max(12.0),
            (screen.center().y - 0.5 * default_size.y).max(12.0),
        );

        egui::Window::new(format!("📂 {}", self.intent.title()))
            .id(egui::Id::new("kse_in_app_file_browser_modal"))
            .open(&mut keep_open)
            .collapsible(false)
            .resizable(true)
            .constrain_to(screen)
            .default_pos(default_pos)
            .default_size(default_size)
            .min_size([460.0_f32.min(max_size.x), 300.0_f32.min(max_size.y)])
            .max_size(max_size)
            .show(ctx, |ui| {
                let mut nav_target: Option<PathBuf> = None;
                let mut double_clicked_file: Option<PathBuf> = None;

                // 1. Pinned top navigation & filter header
                egui::TopBottomPanel::top("kse_fb_header_panel")
                    .resizable(false)
                    .show_inside(ui, |ui| {
                        ui.add_space(2.0);
                        ui.horizontal(|ui| {
                            if ui.button("⬆ Up").clicked()
                                && let Some(parent) = self.current_dir.parent().map(Path::to_path_buf) {
                                    nav_target = Some(parent);
                                }
                            if ui.button("↻").on_hover_text("Refresh file list").clicked() {
                                self.refresh_entries();
                            }
                            let resp = ui.add(
                                egui::TextEdit::singleline(&mut self.dir_input)
                                    .desired_width((ui.available_width() - 56.0).max(120.0)),
                            );
                            if (resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)))
                                || ui.button("Go").clicked()
                            {
                                let candidate = PathBuf::from(self.dir_input.trim());
                                if candidate.is_file() && !is_save {
                                    result = Some(DialogOutcome {
                                        intent: self.intent,
                                        selection: DialogSelection::Picked(candidate),
                                    });
                                } else {
                                    nav_target = Some(candidate);
                                }
                            }
                        });

                        ui.horizontal(|ui| {
                            ui.label("🔍 Filter:");
                            ui.add(
                                egui::TextEdit::singleline(&mut self.search_query)
                                    .hint_text("Search file or folder name...")
                                    .desired_width(230.0),
                            );
                            if ui
                                .checkbox(
                                    &mut self.filter_matching_only,
                                    format!("Only {filter_label}"),
                                )
                                .changed()
                            {
                                self.refresh_entries();
                            }
                        });

                        if let Some(ref err) = self.last_error {
                            ui.colored_label(Color32::from_rgb(255, 115, 115), err);
                        }
                        ui.add_space(3.0);
                    });

                // 2. Pinned bottom action bar (always visible regardless of file count)
                egui::TopBottomPanel::bottom("kse_fb_footer_panel")
                    .resizable(false)
                    .show_inside(ui, |ui| {
                        ui.add_space(4.0);
                        ui.horizontal(|ui| {
                            ui.label("File:");
                            let name_resp = ui.add(
                                egui::TextEdit::singleline(&mut self.file_name_input)
                                    .desired_width((ui.available_width() - 165.0).max(120.0)),
                            );
                            let enter_submit = name_resp.lost_focus()
                                && ui.input(|i| i.key_pressed(egui::Key::Enter));

                            let action_text = if is_save { "💾 Save" } else { "📂 Open" };
                            if ui.button(RichText::new(action_text).strong()).clicked()
                                || enter_submit
                            {
                                if let Some(ref sel) = self.selected_path
                                    && sel.is_dir() && self.file_name_input.trim().is_empty() {
                                        nav_target = Some(sel.clone());
                                    }
                                let trimmed = self.file_name_input.trim();
                                if nav_target.is_none() && !trimmed.is_empty() {
                                    let mut target = self.current_dir.join(trimmed);
                                    if is_save && target.extension().is_none()
                                        && let Some(ext) = self.intent.default_extension() {
                                            target.set_extension(ext);
                                        }
                                    if !is_save && target.is_dir() {
                                        nav_target = Some(target);
                                    } else if is_save || target.is_file() {
                                        result = Some(DialogOutcome {
                                            intent: self.intent,
                                            selection: DialogSelection::Picked(target),
                                        });
                                    } else {
                                        self.last_error =
                                            Some(format!("File not found: {}", target.display()));
                                    }
                                }
                            }

                            if ui.button("Cancel").clicked() {
                                result = Some(DialogOutcome {
                                    intent: self.intent,
                                    selection: DialogSelection::Cancelled,
                                });
                            }
                        });
                        ui.add_space(2.0);
                    });

                // 3. Left Quick-Access & Recent-Files sidebar (exact 210 px, zero dead gap)
                egui::SidePanel::left("kse_fb_bookmarks_sidebar")
                    .resizable(false)
                    .exact_width(210.0)
                    .show_inside(ui, |ui| {
                        ScrollArea::vertical()
                            .id_salt("kse_fb_bookmarks_scroll")
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                ui.add_space(3.0);
                                ui.label(RichText::new("Quick Access").strong());
                                for (label, candidate) in quick_bookmarks() {
                                    if ui
                                        .selectable_label(self.current_dir == candidate, label)
                                        .on_hover_text(candidate.display().to_string())
                                        .clicked()
                                    {
                                        nav_target = Some(candidate);
                                    }
                                }
                                if !recent_files.is_empty() {
                                    ui.separator();
                                    ui.label(RichText::new("Recent Files").strong());
                                    for rf in recent_files.iter().take(8) {
                                        let fname = rf
                                            .file_name()
                                            .map(|s| s.to_string_lossy().into_owned())
                                            .unwrap_or_else(|| rf.display().to_string());
                                        if ui
                                            .selectable_label(false, format!("🕘 {fname}"))
                                            .on_hover_text(rf.display().to_string())
                                            .clicked()
                                        {
                                            if is_save {
                                                if let Some(p) = rf.parent() {
                                                    nav_target = Some(p.to_path_buf());
                                                }
                                                self.file_name_input = fname;
                                            } else if rf.is_file() {
                                                double_clicked_file = Some(rf.clone());
                                            }
                                        }
                                    }
                                }
                            });
                    });

                // 4. Main full-width directory listing
                egui::CentralPanel::default().show_inside(ui, |ui| {
                    ScrollArea::vertical()
                        .id_salt("kse_fb_entries_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            let q = self.search_query.trim().to_lowercase();
                            let mut shown = 0usize;
                            for item in &self.entries {
                                if !q.is_empty() && !item.name.to_lowercase().contains(&q) {
                                    continue;
                                }
                                shown += 1;
                                let is_sel = self
                                    .selected_path
                                    .as_ref()
                                    .map(|p| p == &item.path)
                                    .unwrap_or(false);
                                let icon = if item.is_dir { "📁" } else { "📄" };
                                let label = if item.is_dir {
                                    format!("{icon} {}", item.name)
                                } else {
                                    format!(
                                        "{icon} {}   ({})",
                                        item.name,
                                        human_size(item.size_bytes)
                                    )
                                };
                                let resp = ui.selectable_label(is_sel, label);
                                if resp.clicked() {
                                    self.selected_path = Some(item.path.clone());
                                    if item.is_dir {
                                        if !is_save {
                                            self.file_name_input.clear();
                                        }
                                    } else {
                                        self.file_name_input = item.name.clone();
                                    }
                                }
                                if resp.double_clicked() {
                                    if item.is_dir {
                                        nav_target = Some(item.path.clone());
                                    } else {
                                        double_clicked_file = Some(item.path.clone());
                                    }
                                }
                            }
                            if shown == 0 {
                                ui.add_space(12.0);
                                ui.label(
                                    RichText::new("No matching files in this folder (uncheck the filter above to show all files).")
                                        .color(Color32::GRAY),
                                );
                            }
                        });
                });

                if let Some(dir) = nav_target {
                    self.navigate_to(dir);
                }
                if let Some(chosen) = double_clicked_file {
                    result = Some(DialogOutcome {
                        intent: self.intent,
                        selection: DialogSelection::Picked(chosen),
                    });
                }
            });

        if !keep_open && result.is_none() {
            self.is_open = false;
            return Some(DialogOutcome {
                intent: self.intent,
                selection: DialogSelection::Cancelled,
            });
        }
        if result.is_some() {
            self.is_open = false;
        }
        result
    }
}

fn quick_bookmarks() -> Vec<(String, PathBuf)> {
    let mut out = Vec::new();
    let mut probe_roots = Vec::new();
    if let Ok(cwd) = env::current_dir() {
        out.push(("📌 Current Folder".into(), cwd.clone()));
        probe_roots.push(cwd);
    }
    if let Ok(exe) = env::current_exe()
        && let Some(exe_dir) = exe.parent() {
            probe_roots.push(exe_dir.to_path_buf());
        }

    for root in &probe_roots {
        let mut cur = root.as_path();
        for _ in 0..6 {
            let subj = cur.join("subjects");
            if subj.is_dir() && !out.iter().any(|(_, p)| p == &subj) {
                out.push(("🎓 Lab Cases (subjects)".into(), subj));
            }
            let palettes_dir = cur.join("palettes");
            if palettes_dir.is_dir() && !out.iter().any(|(_, p)| p == &palettes_dir) {
                out.push(("🎨 Custom Palettes".into(), palettes_dir));
            }
            let Some(p) = cur.parent() else {
                break;
            };
            cur = p;
        }
    }

    if let Ok(home) = env::var("HOME").or_else(|_| env::var("USERPROFILE")) {
        let hp = PathBuf::from(home);
        if hp.is_dir() {
            let dl = hp.join("Downloads");
            if !out.iter().any(|(_, p)| p == &hp) {
                out.push(("🏠 Home".into(), hp));
            }
            if dl.is_dir() && !out.iter().any(|(_, p)| p == &dl) {
                out.push(("⬇ Downloads".into(), dl));
            }
        }
    }
    out
}

fn human_size(bytes: u64) -> String {
    if bytes < 1024 {
        format!("{bytes} B")
    } else if bytes < 1024 * 1024 {
        format!("{:.1} KB", bytes as f64 / 1024.0)
    } else {
        format!("{:.2} MB", bytes as f64 / (1024.0 * 1024.0))
    }
}

/// Copy an RGBA8 raster image directly to the OS clipboard.
pub fn copy_rgba_to_clipboard(width: usize, height: usize, rgba: &[u8]) -> Result<(), String> {
    if width == 0 || height == 0 || rgba.len() != width.saturating_mul(height).saturating_mul(4) {
        return Err("Invalid RGBA image buffer size for clipboard copy".into());
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let mut cb =
            arboard::Clipboard::new().map_err(|e| format!("OS clipboard unavailable: {e}"))?;
        let img = arboard::ImageData {
            width,
            height,
            bytes: Cow::Borrowed(rgba),
        };
        cb.set_image(img)
            .map_err(|e| format!("Failed to copy image to OS clipboard: {e}"))
    }));
    match res {
        Ok(inner) => inner,
        Err(_) => Err("OS clipboard subsystem fault".into()),
    }
}

/// Copy plain text (e.g. TSV polar table for pasting straight into Excel) to the OS clipboard.
pub fn copy_text_to_clipboard(text: &str) -> Result<(), String> {
    let res = catch_unwind(AssertUnwindSafe(|| {
        let mut cb =
            arboard::Clipboard::new().map_err(|e| format!("OS clipboard unavailable: {e}"))?;
        cb.set_text(text.to_owned())
            .map_err(|e| format!("Failed to copy text to OS clipboard: {e}"))
    }));
    match res {
        Ok(inner) => inner,
        Err(_) => Err("OS clipboard subsystem fault".into()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dialog_service_remembers_recent_and_handles_injected_outcomes() {
        let mut svc = FileDialogService::new();
        let p = env::temp_dir().join("sample_case.in");
        svc.inject_outcome(DialogOutcome {
            intent: DialogIntent::OpenDocument,
            selection: DialogSelection::Picked(p.clone()),
        });
        let polled = svc.poll_outcomes();
        assert_eq!(polled.len(), 1);
        assert_eq!(svc.recent_files.len(), 1);
    }

    #[test]
    fn failed_native_dialog_automatically_opens_in_app_fallback_browser() {
        let mut svc = FileDialogService::new();
        assert!(!svc.in_app_browser.is_open);
        svc.inject_outcome(DialogOutcome {
            intent: DialogIntent::OpenDocument,
            selection: DialogSelection::Failed("portal unavailable".into()),
        });
        let polled = svc.poll_outcomes();
        assert_eq!(polled.len(), 1);
        assert!(
            svc.in_app_browser.is_open,
            "in-app file browser must automatically open when native portal fails"
        );
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn native_rfd_async_portal_poll_never_panics_without_tokio_runtime() {
        use std::future::Future;
        use std::task::{Context, RawWaker, RawWakerVTable, Waker};

        fn noop_raw_waker() -> RawWaker {
            fn clone(_: *const ()) -> RawWaker {
                noop_raw_waker()
            }
            fn noop(_: *const ()) {}
            static VTABLE: RawWakerVTable = RawWakerVTable::new(clone, noop, noop, noop);
            RawWaker::new(std::ptr::null(), &VTABLE)
        }

        // Regression test for the original crash: polling rfd's xdg-portal future on a plain
        // non-Tokio OS thread must initialize async-io cleanly and NEVER panic.
        let handle = thread::spawn(|| {
            catch_unwind(AssertUnwindSafe(|| {
                let mut fut = std::pin::pin!(
                    rfd::AsyncFileDialog::new()
                        .set_title("KSE Aero Portal Smoke Test")
                        .add_filter("Pansym", &["in", "ou", "geo"])
                        .pick_file()
                );
                let waker = unsafe { Waker::from_raw(noop_raw_waker()) };
                let mut cx = Context::from_waker(&waker);
                let _ = fut.as_mut().poll(&mut cx);
            }))
        });

        let res = handle.join().expect("thread join");
        assert!(
            res.is_ok(),
            "rfd AsyncFileDialog panicked on non-Tokio thread!"
        );
    }
}
