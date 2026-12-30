//! Interactive 2D aerodynamic plots (`egui_plot`): multi-Mach / multi-Beta polars,
//! multi-run overlay comparisons (`PinnedRun`), spanwise loads, chordwise airfoil pressure
//! distributions `-Cp(x/c)`, live 3D cross-section curves, and `1400x860` `.PNG` export.

use std::collections::BTreeMap;

use eframe::egui::{self, Color32, RichText, Ui};
use egui_plot::{Legend, Line, LineStyle, MarkerShape, Plot, PlotPoints, Points};
use pansym98::model::{Panel, RegimeSolution, Strip};

use crate::analysis::{SectionAxis, SectionCutResult, SectionSlicerConfig};
use crate::chart_png::ChartSeries2D;
use crate::export_excel::total_drag_and_ld;
use crate::io_legacy::{ScalarField, StudioDocument};
use crate::stability::{StabilityClass, StabilityReport};
use crate::structural::{compute_wing_structural_loads, StructuralLoadConfig};

/// Selectable polar chart curve in the left chart pane.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PolarChartKind {
    LiftAlpha,
    DragAlpha,
    MomentAlpha,
    DragPolar,
    LiftToDragAlpha,
    SideslipDerivatives,
    MachSweep,
    GroundEffectSweep,
}

impl PolarChartKind {
    pub const ALL: [PolarChartKind; 8] = [
        PolarChartKind::LiftAlpha,
        PolarChartKind::DragPolar,
        PolarChartKind::MomentAlpha,
        PolarChartKind::LiftToDragAlpha,
        PolarChartKind::DragAlpha,
        PolarChartKind::SideslipDerivatives,
        PolarChartKind::MachSweep,
        PolarChartKind::GroundEffectSweep,
    ];

    pub fn label(self) -> &'static str {
        match self {
            PolarChartKind::LiftAlpha => "CY(α) — Lift Curve",
            PolarChartKind::DragPolar => "CYV(CX) — Drag Polar",
            PolarChartKind::MomentAlpha => "MZ(α) — Pitching Moment",
            PolarChartKind::LiftToDragAlpha => "K(α) — Lift / Drag Ratio",
            PolarChartKind::DragAlpha => "CX(α) — Drag Breakdown",
            PolarChartKind::SideslipDerivatives => "CZ, MX, MY(β) — Sideslip",
            PolarChartKind::MachSweep => "CY, CX, MZ(M) — Mach Sweep",
            PolarChartKind::GroundEffectSweep => "CY, CX, MZ(H) — Ground Effect",
        }
    }

    pub fn file_slug(self) -> &'static str {
        match self {
            PolarChartKind::LiftAlpha => "polar_cy_alpha",
            PolarChartKind::DragPolar => "polar_cyv_cx",
            PolarChartKind::MomentAlpha => "polar_mz_alpha",
            PolarChartKind::LiftToDragAlpha => "polar_ld_alpha",
            PolarChartKind::DragAlpha => "polar_cx_breakdown",
            PolarChartKind::SideslipDerivatives => "polar_sideslip",
            PolarChartKind::MachSweep => "polar_mach_sweep",
            PolarChartKind::GroundEffectSweep => "polar_ground_effect",
        }
    }
}

/// Selectable local distribution chart in the right chart pane.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LocalChartKind {
    ChordwiseCp,
    SpanwiseLift,
    SpanwiseCirculation,
    StructuralShearBending,
    SectionCut3D,
}

impl LocalChartKind {
    pub const ALL: [LocalChartKind; 5] = [
        LocalChartKind::ChordwiseCp,
        LocalChartKind::SpanwiseLift,
        LocalChartKind::SpanwiseCirculation,
        LocalChartKind::StructuralShearBending,
        LocalChartKind::SectionCut3D,
    ];

    pub fn label(self) -> &'static str {
        match self {
            LocalChartKind::ChordwiseCp => "-Cp(x/c) — Chordwise Pressure",
            LocalChartKind::SpanwiseLift => "CY(Z), CN(Z) — Spanwise Load",
            LocalChartKind::SpanwiseCirculation => "Γ(Z) — Bound Circulation",
            LocalChartKind::StructuralShearBending => "Q(Z), M_bend(Z) — Wing Beam Loads",
            LocalChartKind::SectionCut3D => "3D Section Cut — Slice Profile",
        }
    }

    pub fn file_slug(self) -> &'static str {
        match self {
            LocalChartKind::ChordwiseCp => "local_chordwise_cp",
            LocalChartKind::SpanwiseLift => "local_spanwise_cy",
            LocalChartKind::SpanwiseCirculation => "local_spanwise_gamma",
            LocalChartKind::StructuralShearBending => "local_structural_beam",
            LocalChartKind::SectionCut3D => "local_section_cut",
        }
    }
}

/// Snapshot of a solved aerodynamic configuration for multi-run overlay comparison.
#[derive(Debug, Clone)]
pub struct PinnedRun {
    pub name: String,
    pub visible: bool,
    pub color_rgb: [u8; 3],
    pub regimes: Vec<RegimeSolution>,
    pub strips: Vec<Strip>,
    pub panels: Vec<Panel>,
}

/// Prepared 2D chart payload ready to be written to disk when the user picks a `.png` path.
#[derive(Debug, Clone)]
pub struct PendingChartPng {
    pub title: String,
    pub x_label: String,
    pub y_label: String,
    pub series: Vec<ChartSeries2D>,
    pub suggested_name: String,
}

/// Layout view mode inside the unified `📈 Results` tab (`Plots`, `Table`, or side-by-side `Split`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResultsViewMode {
    Plots,
    Table,
    Split,
}

/// Active data table inside `Results -> Table / Split`: global polars, per-strip NBL, or wing structural beam loads.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResultsTableMode {
    GlobalPolar,
    StripLoadsNbl,
    StructuralLoads,
}

/// Interactive feedback returned from `show_plots_panel` / `show_polar_chart_pane`.
#[derive(Debug, Clone, Copy, Default)]
pub struct PlotsInteractionOutcome {
    /// Non-zero longitudinal CG shift (`delta_xc = new_xc - old_xc`) requested by the live CG slider.
    pub cg_x_delta: Option<f64>,
    /// True if the inline 3D section cutting plane coordinate/axis changed.
    pub section_changed: bool,
}

/// Persistent UI state for the 2D plots, polar table & multi-run comparison workspace.
#[derive(Debug, Clone)]
pub struct PlotsState {
    pub polar_kind: PolarChartKind,
    pub local_kind: LocalChartKind,
    pub pinned_runs: Vec<PinnedRun>,
    pub pin_name_input: String,
    pub view_mode: ResultsViewMode,
    pub table_mode: ResultsTableMode,
    pub plot_reset_nonce: u64,
    pub pending_chart_png: Option<PendingChartPng>,
}

impl Default for PlotsState {
    fn default() -> Self {
        Self {
            polar_kind: PolarChartKind::LiftAlpha,
            local_kind: LocalChartKind::ChordwiseCp,
            pinned_runs: Vec::new(),
            pin_name_input: String::new(),
            view_mode: ResultsViewMode::Plots,
            table_mode: ResultsTableMode::GlobalPolar,
            plot_reset_nonce: 0,
            pending_chart_png: None,
        }
    }
}

const SERIES_PALETTE: [[u8; 3]; 7] = [
    [72, 168, 255],
    [90, 225, 150],
    [255, 145, 75],
    [235, 105, 165],
    [185, 130, 255],
    [255, 215, 75],
    [75, 225, 230],
];

const PINNED_RUN_PALETTE: [[u8; 3]; 6] = [
    [255, 145, 75],
    [185, 130, 255],
    [75, 225, 230],
    [235, 105, 165],
    [255, 215, 75],
    [140, 235, 115],
];

impl PlotsState {
    /// Snapshot the currently solved `StudioDocument` into `pinned_runs` for overlay comparison.
    pub fn pin_document_run(&mut self, doc: &StudioDocument, explicit_name: Option<&str>) -> bool {
        if doc.regimes.is_empty() {
            return false;
        }
        let idx = self.pinned_runs.len();
        let color_rgb = PINNED_RUN_PALETTE[idx % PINNED_RUN_PALETTE.len()];
        let raw_name = explicit_name
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned)
            .unwrap_or_else(|| {
                let trimmed = self.pin_name_input.trim();
                if !trimmed.is_empty() {
                    trimmed.to_owned()
                } else {
                    let base = if doc.title.trim().is_empty() {
                        "Run"
                    } else {
                        doc.title.trim()
                    };
                    format!("Run #{} ({base})", idx + 1)
                }
            });

        self.pinned_runs.push(PinnedRun {
            name: raw_name,
            visible: true,
            color_rgb,
            regimes: doc.regimes.clone(),
            strips: doc.mesh.strips.clone(),
            panels: doc.mesh.panels.clone(),
        });
        self.pin_name_input.clear();
        true
    }

    /// Automatically pick a polar chart whose X-axis actually varies across the solved regimes
    /// so sideslip (`Beta`), Mach, and ground-effect (`H_ekr`) sweeps are immediately plotted
    /// on their active sweep axis instead of collapsing to a single vertical point on `CY(α)`.
    pub fn auto_select_polar_kind(&mut self, regimes: &[RegimeSolution]) {
        if regimes.is_empty() {
            return;
        }
        let span = |f: fn(&RegimeSolution) -> f64| -> f64 {
            let mut mn = f64::INFINITY;
            let mut mx = f64::NEG_INFINITY;
            for r in regimes {
                let v = f(r);
                if v.is_finite() {
                    mn = mn.min(v);
                    mx = mx.max(v);
                }
            }
            if mn.is_finite() && mx.is_finite() {
                mx - mn
            } else {
                0.0
            }
        };

        let alpha_varies = span(|r| r.regime.alpha_deg) > 1.0e-3;
        let beta_varies = span(|r| r.regime.beta_deg) > 1.0e-3;
        let mach_varies = span(|r| r.regime.mach) > 1.0e-4;
        let height_varies = span(|r| r.regime.ground_height) > 1.0e-4;

        if alpha_varies {
            if (self.polar_kind == PolarChartKind::SideslipDerivatives && !beta_varies)
                || (self.polar_kind == PolarChartKind::MachSweep && !mach_varies)
                || (self.polar_kind == PolarChartKind::GroundEffectSweep && !height_varies)
            {
                self.polar_kind = PolarChartKind::LiftAlpha;
            }
        } else if beta_varies {
            self.polar_kind = PolarChartKind::SideslipDerivatives;
        } else if mach_varies {
            self.polar_kind = PolarChartKind::MachSweep;
        } else if height_varies {
            self.polar_kind = PolarChartKind::GroundEffectSweep;
        }
    }
}

/// Render the multi-run comparison & layout bar above 2D charts.
/// Returns `true` if the user clicked a `📷 ... PNG...` button and populated `state.pending_chart_png`.
pub fn show_plots_comparison_bar(
    ui: &mut Ui,
    doc: &StudioDocument,
    state: &mut PlotsState,
) {
    ui.horizontal_wrapped(|ui| {
        let can_pin = !doc.regimes.is_empty();
        ui.add_enabled(
            can_pin,
            egui::TextEdit::singleline(&mut state.pin_name_input)
                .hint_text("Run label (e.g. Clean / Flap +25 deg)...")
                .desired_width(175.0),
        );
        if ui
            .add_enabled(can_pin, egui::Button::new("🎯 Pin Current Run"))
            .on_hover_text(
                "Snapshot the active solver run so you can change flaps, airfoils, or regimes and compare curves side-by-side",
            )
            .clicked()
        {
            state.pin_document_run(doc, None);
        }

        if !state.pinned_runs.is_empty() {
            ui.separator();
            let mut remove_idx: Option<usize> = None;
            for (idx, run) in state.pinned_runs.iter_mut().enumerate() {
                let col = Color32::from_rgb(run.color_rgb[0], run.color_rgb[1], run.color_rgb[2]);
                ui.checkbox(&mut run.visible, RichText::new(&run.name).color(col).strong());
                if ui
                    .small_button("✖")
                    .on_hover_text(format!("Remove pinned run '{}'", run.name))
                    .clicked()
                {
                    remove_idx = Some(idx);
                }
            }
            if let Some(i) = remove_idx {
                state.pinned_runs.remove(i);
            }
            if ui
                .small_button("🗑 Clear Pins")
                .on_hover_text("Remove all pinned comparison runs")
                .clicked()
            {
                state.pinned_runs.clear();
            }
        }

        ui.separator();
        ui.selectable_value(&mut state.view_mode, ResultsViewMode::Plots, "📈 Plots")
            .on_hover_text("Side-by-side Global Polar and Local Distribution charts");
        ui.selectable_value(&mut state.view_mode, ResultsViewMode::Table, "📊 Table")
            .on_hover_text("Full 18-column aerodynamic Polar Summary Table (TSV / Excel export)");
        ui.selectable_value(&mut state.view_mode, ResultsViewMode::Split, "📊 Split")
            .on_hover_text("Show interactive 2D Polar chart and Polar Summary Table side-by-side");
    });
}

/// Render side-by-side Polar and Spanwise/Chordwise/Structural/3D-Section interactive plots.
#[allow(clippy::too_many_arguments)]
pub fn show_plots_panel(
    ui: &mut Ui,
    doc: &StudioDocument,
    doc_rev: u64,
    active_regime: usize,
    selected_strip: &mut usize,
    state: &mut PlotsState,
    active_field: ScalarField,
    section_slicer: &mut SectionSlicerConfig,
    section_cut: &SectionCutResult,
    mesh_bounds: ([f32; 3], [f32; 3]),
    struct_cfg: &StructuralLoadConfig,
) -> PlotsInteractionOutcome {
    let mut outcome = PlotsInteractionOutcome::default();
    let has_section = section_slicer.enabled && !section_cut.segments.is_empty();
    let has_visible_pins = state
        .pinned_runs
        .iter()
        .any(|r| r.visible && !r.regimes.is_empty());

    show_plots_comparison_bar(ui, doc, state);
    ui.add_space(2.0);

    if doc.regimes.is_empty() && !has_section && !has_visible_pins {
        ui.vertical_centered(|ui| {
            ui.add_space(18.0);
            ui.label(
                RichText::new(
                    "Click ▶ Run Solver to compute aerodynamic polars, or enable ✂ 3D Section to plot a surface cross-section profile.",
                )
                .color(Color32::from_rgb(155, 165, 180)),
            );
        });
        return outcome;
    }

    let avail_w = ui.available_width();
    let avail_h = ui.available_height().max(130.0);

    // If we only have a 4-col .GEO/.DAT with active 3D section cut (no integral regimes), show full-width section plot!
    if doc.regimes.is_empty() && !has_visible_pins {
        state.local_kind = LocalChartKind::SectionCut3D;
        outcome.section_changed |= show_local_chart_pane(
            ui,
            doc,
            doc_rev,
            0,
            selected_strip,
            state,
            active_field,
            section_slicer,
            section_cut,
            mesh_bounds,
            struct_cfg,
            avail_w,
            avail_h,
        );
        return outcome;
    }

    let half_w = ((avail_w - 14.0) * 0.5).max(220.0);

    ui.allocate_ui_with_layout(
        egui::Vec2::new(avail_w, avail_h),
        egui::Layout::left_to_right(egui::Align::Min),
        |ui| {
            outcome.cg_x_delta = show_polar_chart_pane(
                ui,
                doc,
                doc_rev,
                active_regime,
                state,
                half_w,
                avail_h,
            );
            ui.separator();
            outcome.section_changed |= show_local_chart_pane(
                ui,
                doc,
                doc_rev,
                active_regime,
                selected_strip,
                state,
                active_field,
                section_slicer,
                section_cut,
                mesh_bounds,
                struct_cfg,
                half_w,
                avail_h,
            );
        },
    );
    outcome
}

/// Render the left Polar Chart pane plus inline static stability & live `Xc` CG re-projection bar.
/// Returns `Some(delta_xc)` whenever the user drags the instant CG slider.
pub fn show_polar_chart_pane(
    ui: &mut Ui,
    doc: &StudioDocument,
    doc_rev: u64,
    active_regime: usize,
    state: &mut PlotsState,
    width: f32,
    avail_h: f32,
) -> Option<f64> {
    let mut cg_delta = None;
    ui.vertical(|ui| {
        ui.set_width(width);
        let (title, x_label, y_label, series) = collect_polar_chart_series(
            doc,
            active_regime,
            state.polar_kind,
            &state.pinned_runs,
        );
        ui.horizontal_wrapped(|ui| {
            ui.strong("Polar:");
            egui::ComboBox::from_id_salt("polar_chart_kind")
                .selected_text(state.polar_kind.label())
                .show_ui(ui, |ui| {
                    for kind in PolarChartKind::ALL {
                        ui.selectable_value(&mut state.polar_kind, kind, kind.label());
                    }
                });
            if ui
                .small_button("🔍 Fit")
                .on_hover_text("Reset 2D chart zoom and auto-fit axes to all plotted curves")
                .clicked()
            {
                state.plot_reset_nonce = state.plot_reset_nonce.wrapping_add(1);
            }
            if ui
                .button("📷 PNG...")
                .on_hover_text("Export this 2D polar comparison chart as a 1400x860 PNG figure")
                .clicked()
            {
                state.pending_chart_png = Some(PendingChartPng {
                    title: title.clone(),
                    x_label: x_label.to_string(),
                    y_label: y_label.to_string(),
                    series: series.clone(),
                    suggested_name: format!("{}.png", state.polar_kind.file_slug()),
                });
            }
        });

        // Compact Static Stability, Neutral Point X_F, Trim & Zero-Solve Live CG Slider
        let mut extra_h = 0.0_f32;
        if doc.regimes.len() >= 2 {
            let stab = StabilityReport::analyze(&doc.regimes, &doc.mesh.ref_dims, active_regime);
            ui.horizontal_wrapped(|ui| {
                if let (Some(xf), Some(sm)) = (stab.neutral_point_x, stab.static_margin_pct) {
                    let (col, badge) = match stab.stability_class() {
                        Some(StabilityClass::Stable) => (Color32::from_rgb(95, 226, 152), "Stable"),
                        Some(StabilityClass::Neutral) => (Color32::from_rgb(248, 206, 92), "Neutral"),
                        _ => (Color32::from_rgb(255, 118, 108), "Unstable"),
                    };
                    ui.label(
                        RichText::new(format!("⚖ X_F={xf:.3}m | SM={sm:+.1}% ({badge})"))
                            .small()
                            .strong()
                            .color(col),
                    );
                }
                if let Some(a_tr) = stab.alpha_trim_deg {
                    ui.label(
                        RichText::new(format!("α_trim={a_tr:+.2}°"))
                            .small()
                            .color(Color32::from_rgb(165, 205, 245)),
                    );
                }
                if let Some(k_max) = stab.max_ld {
                    ui.label(
                        RichText::new(format!("K_max={k_max:.1}"))
                            .small()
                            .color(Color32::from_rgb(190, 210, 232)),
                    );
                }
                if let Some(my_b) = stab.my_beta_deg {
                    ui.label(
                        RichText::new(format!("MY_β={my_b:+.4}/°"))
                            .small()
                            .color(Color32::from_rgb(175, 215, 185)),
                    );
                }
                let old_xc = doc.mesh.ref_dims.cg.x;
                let mut cur_xc = old_xc;
                ui.label(RichText::new("CG Xc:").small());
                if ui
                    .add(
                        egui::DragValue::new(&mut cur_xc)
                            .speed(0.005)
                            .suffix(" m"),
                    )
                    .on_hover_text(
                        "Shift longitudinal CG Xc live to re-project MZ(α), static margin, and trim in <0.1 ms without re-solving",
                    )
                    .changed()
                {
                    cg_delta = Some(cur_xc - old_xc);
                }
            });
            extra_h = 22.0;
        }

        draw_series_in_egui_plot(
            ui,
            (
                "kse_polar_plot",
                doc_rev,
                state.plot_reset_nonce,
                state.polar_kind as usize,
            ),
            x_label,
            y_label,
            &series,
            avail_h - 32.0 - extra_h,
        );
    });
    cg_delta
}

/// Render the right Local Distribution / Structural Beam / 3D Section Cut chart pane.
/// Returns `true` if the inline 3D cutting-plane controls were modified.
#[allow(clippy::too_many_arguments)]
pub fn show_local_chart_pane(
    ui: &mut Ui,
    doc: &StudioDocument,
    doc_rev: u64,
    active_regime: usize,
    selected_strip: &mut usize,
    state: &mut PlotsState,
    active_field: ScalarField,
    section_slicer: &mut SectionSlicerConfig,
    section_cut: &SectionCutResult,
    mesh_bounds: ([f32; 3], [f32; 3]),
    struct_cfg: &StructuralLoadConfig,
    width: f32,
    avail_h: f32,
) -> bool {
    let mut section_changed = false;
    ui.vertical(|ui| {
        ui.set_width(width);
        if state.local_kind == LocalChartKind::ChordwiseCp && !doc.mesh.strips.is_empty() {
            let max_s = doc.mesh.strips.len() - 1;
            *selected_strip = (*selected_strip).min(max_s);
        }
        let (title, x_label, y_label, series) = collect_local_chart_series(
            doc,
            active_regime,
            *selected_strip,
            state.local_kind,
            active_field,
            Some((section_slicer, section_cut)),
            struct_cfg,
            &state.pinned_runs,
        );
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt("local_chart_kind")
                .selected_text(state.local_kind.label())
                .show_ui(ui, |ui| {
                    for kind in LocalChartKind::ALL {
                        ui.selectable_value(&mut state.local_kind, kind, kind.label());
                    }
                });

            if state.local_kind == LocalChartKind::ChordwiseCp && !doc.mesh.strips.is_empty() {
                let max_s = doc.mesh.strips.len() - 1;
                let st = &doc.mesh.strips[*selected_strip];
                ui.label("Strip:");
                ui.add(
                    egui::DragValue::new(selected_strip)
                        .range(0..=max_s)
                        .prefix("#"),
                );
                ui.label(
                    RichText::new(format!("(Z={:.3} m)", st.te_mid.z))
                        .small()
                        .color(Color32::GRAY),
                );
            }

            if ui
                .small_button("🔍 Fit")
                .on_hover_text("Reset 2D chart zoom and auto-fit axes")
                .clicked()
            {
                state.plot_reset_nonce = state.plot_reset_nonce.wrapping_add(1);
            }
            if ui
                .button("📷 PNG...")
                .on_hover_text("Export this 2D distribution chart as a 1400x860 PNG figure")
                .clicked()
            {
                state.pending_chart_png = Some(PendingChartPng {
                    title: title.clone(),
                    x_label: x_label.clone(),
                    y_label: y_label.clone(),
                    series: series.clone(),
                    suggested_name: format!("{}.png", state.local_kind.file_slug()),
                });
            }
        });

        // Inline 3D Cutting Plane Slider directly above 2D Section Cut chart (replaces separate tab!)
        let mut extra_h = 0.0_f32;
        if state.local_kind == LocalChartKind::SectionCut3D {
            let (bmin, bmax) = mesh_bounds;
            let (c_min, c_max) = match section_slicer.axis {
                SectionAxis::SpanZ => (bmin[2], bmax[2]),
                SectionAxis::StationX => (bmin[0], bmax[0]),
                SectionAxis::WaterlineY => (bmin[1], bmax[1]),
            };
            let safe_max = if (c_max - c_min).abs() < 1.0e-4 {
                c_min + 1.0
            } else {
                c_max
            };
            ui.horizontal_wrapped(|ui| {
                section_changed |= ui.checkbox(&mut section_slicer.enabled, "✂ Active").changed();
                for ax in SectionAxis::ALL {
                    if ui
                        .selectable_value(&mut section_slicer.axis, ax, ax.coord_name())
                        .changed()
                    {
                        let (lo, hi) = match ax {
                            SectionAxis::SpanZ => (bmin[2], bmax[2]),
                            SectionAxis::StationX => (bmin[0], bmax[0]),
                            SectionAxis::WaterlineY => (bmin[1], bmax[1]),
                        };
                        section_slicer.coordinate = 0.5 * (lo + hi);
                        section_changed = true;
                    }
                }
                section_changed |= ui
                    .add(
                        egui::Slider::new(&mut section_slicer.coordinate, c_min..=safe_max)
                            .step_by(0.005),
                    )
                    .changed();
                section_changed |= ui
                    .checkbox(&mut section_slicer.show_normal_graph, "3D Hedgehog")
                    .changed();
            });
            extra_h = 24.0;
        }

        if series.is_empty()
            && matches!(
                state.local_kind,
                LocalChartKind::SpanwiseLift
                    | LocalChartKind::SpanwiseCirculation
                    | LocalChartKind::StructuralShearBending
            )
        {
            ui.add_space(10.0);
            ui.colored_label(
                Color32::from_rgb(200, 185, 130),
                "Strip NBL tables were not present in this .ou report (solve from an .in model for full spanwise & structural loads).",
            );
        } else {
            draw_series_in_egui_plot(
                ui,
                (
                    "kse_local_plot",
                    doc_rev,
                    state.plot_reset_nonce,
                    state.local_kind as usize,
                ),
                &x_label,
                &y_label,
                &series,
                avail_h - 32.0 - extra_h,
            );
        }
    });
    section_changed
}

fn draw_series_in_egui_plot(
    ui: &mut Ui,
    id: (&'static str, u64, u64, usize),
    x_label: &str,
    y_label: &str,
    series: &[ChartSeries2D],
    height: f32,
) {
    Plot::new(id)
        .height(height.max(105.0))
        .x_axis_label(x_label)
        .y_axis_label(y_label)
        .legend(Legend::default())
        .show(ui, |plot_ui| {
            for s in series {
                if s.points.is_empty() {
                    continue;
                }
                let col = Color32::from_rgb(s.color_rgb[0], s.color_rgb[1], s.color_rgb[2]);
                if s.markers_only {
                    plot_ui.points(
                        Points::new(PlotPoints::from(s.points.clone()))
                            .name(&s.name)
                            .color(col)
                            .radius(5.5_f32)
                            .shape(MarkerShape::Diamond),
                    );
                } else if s.points.len() == 1 {
                    // Single-point regime series: render a clearly visible circle marker so
                    // constant-alpha or single-regime decks never appear as an empty blank plot.
                    plot_ui.points(
                        Points::new(PlotPoints::from(s.points.clone()))
                            .name(&s.name)
                            .color(col)
                            .radius(5.0_f32)
                            .shape(MarkerShape::Circle),
                    );
                } else {
                    let mut line = Line::new(PlotPoints::from(s.points.clone()))
                        .name(&s.name)
                        .color(col)
                        .width(s.line_width);
                    if s.dashed {
                        line = line.style(LineStyle::dashed_dense());
                    }
                    plot_ui.line(line);
                    if s.points.len() <= 24 {
                        plot_ui.points(
                            Points::new(PlotPoints::from(s.points.clone()))
                                .color(col)
                                .radius(3.0_f32)
                                .shape(MarkerShape::Circle),
                        );
                    }
                }
            }
        });
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SweepAxis {
    Alpha,
    Beta,
    Mach,
    GroundHeight,
}

fn sweep_axis_for_kind(kind: PolarChartKind) -> SweepAxis {
    match kind {
        PolarChartKind::SideslipDerivatives => SweepAxis::Beta,
        PolarChartKind::MachSweep => SweepAxis::Mach,
        PolarChartKind::GroundEffectSweep => SweepAxis::GroundHeight,
        _ => SweepAxis::Alpha,
    }
}

/// Group regimes by their constant parameters for the selected sweep axis (`Alpha`, `Beta`, `Mach`, or `H_ekr`).
fn group_polar_series(
    regimes: &[RegimeSolution],
    axis: SweepAxis,
) -> Vec<(String, Vec<&RegimeSolution>)> {
    let mut map: BTreeMap<(i32, i32, i32), Vec<&RegimeSolution>> = BTreeMap::new();
    for r in regimes {
        let key = match axis {
            SweepAxis::Alpha => (
                (r.regime.mach * 1000.0).round() as i32,
                (r.regime.beta_deg * 100.0).round() as i32,
                (r.regime.ground_height * 100.0).round() as i32,
            ),
            SweepAxis::Beta => (
                (r.regime.mach * 1000.0).round() as i32,
                (r.regime.alpha_deg * 100.0).round() as i32,
                (r.regime.ground_height * 100.0).round() as i32,
            ),
            SweepAxis::Mach => (
                (r.regime.alpha_deg * 100.0).round() as i32,
                (r.regime.beta_deg * 100.0).round() as i32,
                (r.regime.ground_height * 100.0).round() as i32,
            ),
            SweepAxis::GroundHeight => (
                (r.regime.mach * 1000.0).round() as i32,
                (r.regime.alpha_deg * 100.0).round() as i32,
                (r.regime.beta_deg * 100.0).round() as i32,
            ),
        };
        map.entry(key).or_default().push(r);
    }

    let multi = map.len() > 1;
    map.into_values()
        .map(|mut vec_r| {
            vec_r.sort_by(|a, b| {
                let (va, vb) = match axis {
                    SweepAxis::Alpha => (a.regime.alpha_deg, b.regime.alpha_deg),
                    SweepAxis::Beta => (a.regime.beta_deg, b.regime.beta_deg),
                    SweepAxis::Mach => (a.regime.mach, b.regime.mach),
                    SweepAxis::GroundHeight => (a.regime.ground_height, b.regime.ground_height),
                };
                va.partial_cmp(&vb).unwrap_or(std::cmp::Ordering::Equal)
            });
            let label = if !multi {
                String::new()
            } else if let Some(first) = vec_r.first() {
                match axis {
                    SweepAxis::Beta => {
                        format!("M={:.2}, α={:.1}°", first.regime.mach, first.regime.alpha_deg)
                    }
                    SweepAxis::Mach => {
                        format!("α={:.1}°, β={:.1}°", first.regime.alpha_deg, first.regime.beta_deg)
                    }
                    SweepAxis::GroundHeight => {
                        format!("M={:.2}, α={:.1}°", first.regime.mach, first.regime.alpha_deg)
                    }
                    SweepAxis::Alpha => {
                        if first.regime.beta_deg.abs() > 1.0e-3 {
                            format!("M={:.2}, β={:.1}°", first.regime.mach, first.regime.beta_deg)
                        } else if first.regime.ground_height.abs() > 1.0e-3 {
                            format!("M={:.2}, H={:.2}", first.regime.mach, first.regime.ground_height)
                        } else {
                            format!("M={:.2}", first.regime.mach)
                        }
                    }
                }
            } else {
                String::new()
            };
            (label, vec_r)
        })
        .collect()
}

fn with_suffix(base: &str, suffix: &str) -> String {
    if suffix.is_empty() {
        base.to_string()
    } else {
        format!("{base} [{suffix}]")
    }
}

/// Extract active + pinned multi-run series for any [`PolarChartKind`].
pub fn collect_polar_chart_series(
    doc: &StudioDocument,
    active_regime: usize,
    kind: PolarChartKind,
    pinned_runs: &[PinnedRun],
) -> (String, &'static str, &'static str, Vec<ChartSeries2D>) {
    let (x_label, y_label) = match kind {
        PolarChartKind::LiftAlpha => ("Alpha, deg", "CY"),
        PolarChartKind::DragPolar => ("CX_total", "CYV"),
        PolarChartKind::MomentAlpha => ("Alpha, deg", "MZ"),
        PolarChartKind::LiftToDragAlpha => ("Alpha, deg", "K = CYV / CX_total"),
        PolarChartKind::DragAlpha => ("Alpha, deg", "CX"),
        PolarChartKind::SideslipDerivatives => ("Beta, deg", "CZ, MX, MY"),
        PolarChartKind::MachSweep => ("Mach", "CY, CX_tot, MZ"),
        PolarChartKind::GroundEffectSweep => ("H_ekr, m", "CY, CX_tot, MZ"),
    };
    let title = format!("{} — {}", doc.title, kind.label());
    let mut out = Vec::new();
    let has_pins = pinned_runs.iter().any(|p| p.visible && !p.regimes.is_empty());
    let axis = sweep_axis_for_kind(kind);

    if !doc.regimes.is_empty() {
        let active_idx = active_regime.min(doc.regimes.len() - 1);
        let cur = &doc.regimes[active_idx];
        let groups = group_polar_series(&doc.regimes, axis);
        let prefix = if has_pins { "Current: " } else { "" };

        match kind {
            PolarChartKind::LiftAlpha => {
                for (gi, (glabel, regs)) in groups.iter().enumerate() {
                    let col = SERIES_PALETTE[gi % SERIES_PALETTE.len()];
                    let pts: Vec<[f64; 2]> = regs
                        .iter()
                        .map(|r| [r.regime.alpha_deg, r.body_coeffs[1]])
                        .collect();
                    out.push(ChartSeries2D::line(
                        format!("{prefix}{}", with_suffix("CY", glabel)),
                        col,
                        pts,
                    ));
                    if groups.len() == 1 && !has_pins {
                        let pts_v: Vec<[f64; 2]> = regs
                            .iter()
                            .map(|r| [r.regime.alpha_deg, r.wind_coeffs[1]])
                            .collect();
                        let mut sv = ChartSeries2D::line("CYV (wind)", [90, 225, 150], pts_v);
                        sv.line_width = 1.7;
                        out.push(sv);
                    }
                }
                out.push(ChartSeries2D::marker(
                    "Active",
                    [255, 210, 55],
                    [cur.regime.alpha_deg, cur.body_coeffs[1]],
                ));
            }
            PolarChartKind::DragPolar => {
                for (gi, (glabel, regs)) in groups.iter().enumerate() {
                    let col = SERIES_PALETTE[(gi + 2) % SERIES_PALETTE.len()];
                    let pts: Vec<[f64; 2]> = regs
                        .iter()
                        .map(|r| {
                            let (cx_t, _) = total_drag_and_ld(
                                r.wind_coeffs[0],
                                r.wind_coeffs[1],
                                r.cx_friction,
                                r.cx_sky,
                            );
                            [cx_t, r.wind_coeffs[1]]
                        })
                        .collect();
                    out.push(ChartSeries2D::line(
                        format!("{prefix}{}", with_suffix("CYV(CX_tot)", glabel)),
                        col,
                        pts,
                    ));
                    if groups.len() == 1 && !has_pins {
                        let pts_inv: Vec<[f64; 2]> = regs
                            .iter()
                            .map(|r| [r.cx_ind, r.wind_coeffs[1]])
                            .collect();
                        let mut si = ChartSeries2D::line("CYV(CX_ind)", [100, 180, 255], pts_inv);
                        si.line_width = 1.6;
                        out.push(si);
                    }
                }
                let (cur_cx, _) = total_drag_and_ld(
                    cur.wind_coeffs[0],
                    cur.wind_coeffs[1],
                    cur.cx_friction,
                    cur.cx_sky,
                );
                out.push(ChartSeries2D::marker(
                    "Active",
                    [255, 210, 55],
                    [cur_cx, cur.wind_coeffs[1]],
                ));
            }
            PolarChartKind::MomentAlpha => {
                for (gi, (glabel, regs)) in groups.iter().enumerate() {
                    let col = SERIES_PALETTE[(gi + 3) % SERIES_PALETTE.len()];
                    let pts: Vec<[f64; 2]> = regs
                        .iter()
                        .map(|r| [r.regime.alpha_deg, r.body_coeffs[5]])
                        .collect();
                    out.push(ChartSeries2D::line(
                        format!("{prefix}{}", with_suffix("MZ(α)", glabel)),
                        col,
                        pts,
                    ));
                }
                out.push(ChartSeries2D::marker(
                    "Active",
                    [255, 210, 55],
                    [cur.regime.alpha_deg, cur.body_coeffs[5]],
                ));
            }
            PolarChartKind::LiftToDragAlpha => {
                for (gi, (glabel, regs)) in groups.iter().enumerate() {
                    let col = SERIES_PALETTE[(gi + 1) % SERIES_PALETTE.len()];
                    let pts: Vec<[f64; 2]> = regs
                        .iter()
                        .map(|r| {
                            let (_, k) = total_drag_and_ld(
                                r.wind_coeffs[0],
                                r.wind_coeffs[1],
                                r.cx_friction,
                                r.cx_sky,
                            );
                            [r.regime.alpha_deg, k]
                        })
                        .collect();
                    out.push(ChartSeries2D::line(
                        format!("{prefix}{}", with_suffix("K = CYV / CX_tot", glabel)),
                        col,
                        pts,
                    ));
                }
                let (_, cur_k) = total_drag_and_ld(
                    cur.wind_coeffs[0],
                    cur.wind_coeffs[1],
                    cur.cx_friction,
                    cur.cx_sky,
                );
                out.push(ChartSeries2D::marker(
                    "Active",
                    [255, 210, 55],
                    [cur.regime.alpha_deg, cur_k],
                ));
            }
            PolarChartKind::DragAlpha => {
                let cur_mach = (cur.regime.mach * 1000.0).round() as i32;
                let cur_beta = (cur.regime.beta_deg * 100.0).round() as i32;
                let mut active_regs: Vec<&RegimeSolution> = doc
                    .regimes
                    .iter()
                    .filter(|r| {
                        (r.regime.mach * 1000.0).round() as i32 == cur_mach
                            && (r.regime.beta_deg * 100.0).round() as i32 == cur_beta
                    })
                    .collect();
                active_regs.sort_by(|a, b| {
                    a.regime
                        .alpha_deg
                        .partial_cmp(&b.regime.alpha_deg)
                        .unwrap_or(std::cmp::Ordering::Equal)
                });

                let tot: Vec<[f64; 2]> = active_regs
                    .iter()
                    .map(|r| {
                        let (cxt, _) = total_drag_and_ld(
                            r.wind_coeffs[0],
                            r.wind_coeffs[1],
                            r.cx_friction,
                            r.cx_sky,
                        );
                        [r.regime.alpha_deg, cxt]
                    })
                    .collect();
                let ind: Vec<[f64; 2]> = active_regs
                    .iter()
                    .map(|r| [r.regime.alpha_deg, r.cx_ind])
                    .collect();
                let prof: Vec<[f64; 2]> = active_regs
                    .iter()
                    .map(|r| {
                        let p = if r.cx_sky > 1e-6 {
                            r.cx_sky
                        } else {
                            r.cx_friction
                        };
                        [r.regime.alpha_deg, p]
                    })
                    .collect();
                out.push(ChartSeries2D::line(
                    format!("{prefix}CX_total (M={:.2})", cur.regime.mach),
                    [255, 130, 80],
                    tot,
                ));
                out.push(ChartSeries2D::line(
                    format!("{prefix}CX_ind (Trefftz)"),
                    [90, 175, 255],
                    ind,
                ));
                out.push(ChartSeries2D::line(
                    format!("{prefix}CX_profile (BL)"),
                    [165, 225, 110],
                    prof,
                ));
            }
            PolarChartKind::SideslipDerivatives => {
                for (gi, (glabel, regs)) in groups.iter().enumerate() {
                    let cz: Vec<[f64; 2]> = regs
                        .iter()
                        .map(|r| [r.regime.beta_deg, r.wind_coeffs[2]])
                        .collect();
                    let mx: Vec<[f64; 2]> = regs
                        .iter()
                        .map(|r| [r.regime.beta_deg, r.wind_coeffs[3]])
                        .collect();
                    let my: Vec<[f64; 2]> = regs
                        .iter()
                        .map(|r| [r.regime.beta_deg, r.wind_coeffs[4]])
                        .collect();
                    out.push(ChartSeries2D::line(
                        format!("{prefix}{}", with_suffix("CZV(β)", glabel)),
                        SERIES_PALETTE[gi % SERIES_PALETTE.len()],
                        cz,
                    ));
                    out.push(ChartSeries2D::line(
                        format!("{prefix}{}", with_suffix("MXV(β) Roll", glabel)),
                        [255, 150, 80],
                        mx,
                    ));
                    out.push(ChartSeries2D::line(
                        format!("{prefix}{}", with_suffix("MYV(β) Yaw", glabel)),
                        [120, 230, 150],
                        my,
                    ));
                }
            }
            PolarChartKind::MachSweep => {
                for (gi, (glabel, regs)) in groups.iter().enumerate() {
                    let cy: Vec<[f64; 2]> = regs
                        .iter()
                        .map(|r| [r.regime.mach, r.body_coeffs[1]])
                        .collect();
                    let cx: Vec<[f64; 2]> = regs
                        .iter()
                        .map(|r| {
                            let (cxt, _) = total_drag_and_ld(
                                r.wind_coeffs[0],
                                r.wind_coeffs[1],
                                r.cx_friction,
                                r.cx_sky,
                            );
                            [r.regime.mach, cxt]
                        })
                        .collect();
                    let mz: Vec<[f64; 2]> = regs
                        .iter()
                        .map(|r| [r.regime.mach, r.body_coeffs[5]])
                        .collect();
                    out.push(ChartSeries2D::line(
                        format!("{prefix}{}", with_suffix("CY(M)", glabel)),
                        SERIES_PALETTE[gi % SERIES_PALETTE.len()],
                        cy,
                    ));
                    out.push(ChartSeries2D::line(
                        format!("{prefix}{}", with_suffix("CX_tot(M)", glabel)),
                        [255, 145, 75],
                        cx,
                    ));
                    out.push(ChartSeries2D::line(
                        format!("{prefix}{}", with_suffix("MZ(M)", glabel)),
                        [235, 105, 165],
                        mz,
                    ));
                }
                out.push(ChartSeries2D::marker(
                    "Active",
                    [255, 210, 55],
                    [cur.regime.mach, cur.body_coeffs[1]],
                ));
            }
            PolarChartKind::GroundEffectSweep => {
                for (gi, (glabel, regs)) in groups.iter().enumerate() {
                    let cy: Vec<[f64; 2]> = regs
                        .iter()
                        .map(|r| [r.regime.ground_height, r.body_coeffs[1]])
                        .collect();
                    let cx: Vec<[f64; 2]> = regs
                        .iter()
                        .map(|r| {
                            let (cxt, _) = total_drag_and_ld(
                                r.wind_coeffs[0],
                                r.wind_coeffs[1],
                                r.cx_friction,
                                r.cx_sky,
                            );
                            [r.regime.ground_height, cxt]
                        })
                        .collect();
                    let mz: Vec<[f64; 2]> = regs
                        .iter()
                        .map(|r| [r.regime.ground_height, r.body_coeffs[5]])
                        .collect();
                    out.push(ChartSeries2D::line(
                        format!("{prefix}{}", with_suffix("CY(H)", glabel)),
                        SERIES_PALETTE[gi % SERIES_PALETTE.len()],
                        cy,
                    ));
                    out.push(ChartSeries2D::line(
                        format!("{prefix}{}", with_suffix("CX_tot(H)", glabel)),
                        [255, 145, 75],
                        cx,
                    ));
                    out.push(ChartSeries2D::line(
                        format!("{prefix}{}", with_suffix("MZ(H)", glabel)),
                        [235, 105, 165],
                        mz,
                    ));
                }
                out.push(ChartSeries2D::marker(
                    "Active",
                    [255, 210, 55],
                    [cur.regime.ground_height, cur.body_coeffs[1]],
                ));
            }
        }
    }

    // Overlay all visible PinnedRun curves using distinct dashed comparison lines
    for pin in pinned_runs.iter().filter(|p| p.visible && !p.regimes.is_empty()) {
        let pin_groups = group_polar_series(&pin.regimes, axis);
        for (glabel, regs) in pin_groups {
            let name_prefix = if glabel.is_empty() {
                pin.name.clone()
            } else {
                format!("{} [{}]", pin.name, glabel)
            };
            let pts: Vec<[f64; 2]> = match kind {
                PolarChartKind::LiftAlpha => regs
                    .iter()
                    .map(|r| [r.regime.alpha_deg, r.body_coeffs[1]])
                    .collect(),
                PolarChartKind::DragPolar => regs
                    .iter()
                    .map(|r| {
                        let (cx_t, _) = total_drag_and_ld(
                            r.wind_coeffs[0],
                            r.wind_coeffs[1],
                            r.cx_friction,
                            r.cx_sky,
                        );
                        [cx_t, r.wind_coeffs[1]]
                    })
                    .collect(),
                PolarChartKind::MomentAlpha => regs
                    .iter()
                    .map(|r| [r.regime.alpha_deg, r.body_coeffs[5]])
                    .collect(),
                PolarChartKind::LiftToDragAlpha => regs
                    .iter()
                    .map(|r| {
                        let (_, k) = total_drag_and_ld(
                            r.wind_coeffs[0],
                            r.wind_coeffs[1],
                            r.cx_friction,
                            r.cx_sky,
                        );
                        [r.regime.alpha_deg, k]
                    })
                    .collect(),
                PolarChartKind::DragAlpha => regs
                    .iter()
                    .map(|r| {
                        let (cxt, _) = total_drag_and_ld(
                            r.wind_coeffs[0],
                            r.wind_coeffs[1],
                            r.cx_friction,
                            r.cx_sky,
                        );
                        [r.regime.alpha_deg, cxt]
                    })
                    .collect(),
                PolarChartKind::SideslipDerivatives => regs
                    .iter()
                    .map(|r| [r.regime.beta_deg, r.wind_coeffs[3]])
                    .collect(),
                PolarChartKind::MachSweep => regs
                    .iter()
                    .map(|r| [r.regime.mach, r.body_coeffs[1]])
                    .collect(),
                PolarChartKind::GroundEffectSweep => regs
                    .iter()
                    .map(|r| [r.regime.ground_height, r.body_coeffs[1]])
                    .collect(),
            };
            out.push(ChartSeries2D::dashed_line(name_prefix, pin.color_rgb, pts));
        }
    }

    (title, x_label, y_label, out)
}

/// Extract active + pinned multi-run series for any [`LocalChartKind`].
#[allow(clippy::too_many_arguments)]
pub fn collect_local_chart_series(
    doc: &StudioDocument,
    active_regime: usize,
    selected_strip: usize,
    kind: LocalChartKind,
    active_field: ScalarField,
    section_overlay: Option<(&SectionSlicerConfig, &SectionCutResult)>,
    struct_cfg: &StructuralLoadConfig,
    pinned_runs: &[PinnedRun],
) -> (String, String, String, Vec<ChartSeries2D>) {
    let (x_label, y_label) = match kind {
        LocalChartKind::ChordwiseCp => ("x / c".to_string(), "-Cp (suction up)".to_string()),
        LocalChartKind::SpanwiseLift => ("Z, m".to_string(), "CY_strip, CN_strip".to_string()),
        LocalChartKind::SpanwiseCirculation => ("Z, m".to_string(), "Gamma".to_string()),
        LocalChartKind::StructuralShearBending => (
            "Span Z, m".to_string(),
            "Shear Q [N], Bending M [N*m]".to_string(),
        ),
        LocalChartKind::SectionCut3D => {
            let xl = section_overlay
                .map(|(cfg, _)| cfg.axis.plot_x_label().to_string())
                .unwrap_or_else(|| "Coord, m".to_string());
            let yl = if active_field == ScalarField::Cp {
                "-Cp (suction up)".to_string()
            } else {
                active_field.short_unit().to_string()
            };
            (xl, yl)
        }
    };
    let title = format!("{} — {}", doc.title, kind.label());
    let mut out = Vec::new();
    let has_pins = pinned_runs.iter().any(|p| p.visible && !p.regimes.is_empty());
    let prefix = if has_pins { "Current: " } else { "" };

    let active_flight = doc
        .regimes
        .get(active_regime.min(doc.regimes.len().saturating_sub(1)))
        .map(|r| &r.regime);

    match kind {
        LocalChartKind::StructuralShearBending => {
            if let Some(rep) = compute_wing_structural_loads(doc, active_regime, struct_cfg) {
                let shear_pts: Vec<[f64; 2]> =
                    rep.stations.iter().map(|s| [s.z_m, s.shear_n]).collect();
                let bend_pts: Vec<[f64; 2]> =
                    rep.stations.iter().map(|s| [s.z_m, s.bending_nm]).collect();
                let tors_pts: Vec<[f64; 2]> =
                    rep.stations.iter().map(|s| [s.z_m, s.torsion_nm]).collect();
                out.push(ChartSeries2D::line("Shear Q_y(Z) [N]", [72, 180, 255], shear_pts));
                out.push(ChartSeries2D::line(
                    "Bending M_bend(Z) [N*m]",
                    [255, 145, 75],
                    bend_pts,
                ));
                out.push(ChartSeries2D::line(
                    "Torsion M_tors(Z) [N*m]",
                    [175, 225, 115],
                    tors_pts,
                ));
            }
        }
        LocalChartKind::SectionCut3D => {
            if let Some((cfg, cut)) = section_overlay {
                if !cut.upper_curve.is_empty() {
                    out.push(ChartSeries2D::line(
                        format!("Upper ({}={:.3})", cfg.axis.coord_name(), cfg.coordinate),
                        [72, 185, 255],
                        cut.upper_curve.clone(),
                    ));
                }
                if !cut.lower_curve.is_empty() {
                    out.push(ChartSeries2D::line(
                        "Lower",
                        [255, 120, 85],
                        cut.lower_curve.clone(),
                    ));
                }
            }
        }
        LocalChartKind::ChordwiseCp => {
            let target_z = doc
                .mesh
                .strips
                .get(selected_strip.min(doc.mesh.strips.len().saturating_sub(1)))
                .map(|s| s.te_mid.z);

            if let Some(sol) = doc
                .regimes
                .get(active_regime.min(doc.regimes.len().saturating_sub(1)))
            {
                let (upper, lower) =
                    extract_strip_chordwise_cp(&doc.mesh.strips, &doc.mesh.panels, sol, selected_strip);
                if !upper.is_empty() {
                    out.push(ChartSeries2D::line(
                        format!("{prefix}Upper (-Cp)"),
                        [72, 175, 255],
                        upper,
                    ));
                }
                if !lower.is_empty() {
                    out.push(ChartSeries2D::line(
                        format!("{prefix}Lower (-Cp)"),
                        [255, 120, 85],
                        lower,
                    ));
                }
            }

            if let Some(target_reg) = active_flight {
                for pin in pinned_runs.iter().filter(|p| p.visible && !p.regimes.is_empty()) {
                    if let Some(pin_sol) = nearest_matching_regime(&pin.regimes, target_reg) {
                        let pin_strip_idx = nearest_strip_by_z(&pin.strips, target_z.unwrap_or(0.0));
                        let (upper, lower) = extract_strip_chordwise_cp(
                            &pin.strips,
                            &pin.panels,
                            pin_sol,
                            pin_strip_idx,
                        );
                        if !upper.is_empty() {
                            out.push(ChartSeries2D::dashed_line(
                                format!("{} Upper", pin.name),
                                pin.color_rgb,
                                upper,
                            ));
                        }
                        if !lower.is_empty() {
                            let dimmed = [
                                (pin.color_rgb[0] as u16 * 3 / 4) as u8,
                                (pin.color_rgb[1] as u16 * 3 / 4) as u8,
                                (pin.color_rgb[2] as u16 * 3 / 4) as u8,
                            ];
                            out.push(ChartSeries2D::dashed_line(
                                format!("{} Lower", pin.name),
                                dimmed,
                                lower,
                            ));
                        }
                    }
                }
            }
        }
        LocalChartKind::SpanwiseLift => {
            if let Some(sol) = doc
                .regimes
                .get(active_regime.min(doc.regimes.len().saturating_sub(1)))
            {
                let elem_groups =
                    group_strips_by_element(&doc.mesh.strips, &sol.strip_aero, |s| s.cy);
                let multi_elem = elem_groups.len() > 1;
                for (gi, (elem_id, cy_pts)) in elem_groups.into_iter().enumerate() {
                    let lbl = if multi_elem {
                        format!("{prefix}CY(Z) #{elem_id}")
                    } else {
                        format!("{prefix}CY(Z)")
                    };
                    let col = SERIES_PALETTE[gi % SERIES_PALETTE.len()];
                    out.push(ChartSeries2D::line(lbl, col, cy_pts));
                }

                if !has_pins && !multi_elem {
                    for (_, cn_pts) in
                        group_strips_by_element(&doc.mesh.strips, &sol.strip_aero, |s| s.cn)
                    {
                        let mut s_cn = ChartSeries2D::line("CN(Z)", [110, 230, 155], cn_pts);
                        s_cn.line_width = 1.7;
                        out.push(s_cn);
                    }
                }

                if let Some(sa) = sol.strip_aero.get(selected_strip) {
                    out.push(ChartSeries2D::marker(
                        "Selected Strip",
                        [255, 210, 55],
                        [sa.te_mid.z, sa.cy],
                    ));
                }
            }

            if let Some(target_reg) = active_flight {
                for pin in pinned_runs.iter().filter(|p| p.visible && !p.regimes.is_empty()) {
                    if let Some(pin_sol) = nearest_matching_regime(&pin.regimes, target_reg) {
                        let elem_groups =
                            group_strips_by_element(&pin.strips, &pin_sol.strip_aero, |s| s.cy);
                        let multi_elem = elem_groups.len() > 1;
                        for (elem_id, cy_pts) in elem_groups {
                            let lbl = if multi_elem {
                                format!("{} CY(Z) #{elem_id}", pin.name)
                            } else {
                                format!("{} CY(Z)", pin.name)
                            };
                            out.push(ChartSeries2D::dashed_line(lbl, pin.color_rgb, cy_pts));
                        }
                    }
                }
            }
        }
        LocalChartKind::SpanwiseCirculation => {
            if let Some(sol) = doc
                .regimes
                .get(active_regime.min(doc.regimes.len().saturating_sub(1)))
            {
                let elem_groups =
                    group_strips_by_element(&doc.mesh.strips, &sol.strip_aero, |s| s.gvor);
                let multi_elem = elem_groups.len() > 1;
                for (gi, (elem_id, g_pts)) in elem_groups.into_iter().enumerate() {
                    let lbl = if multi_elem {
                        format!("{prefix}Γ(Z) #{elem_id}")
                    } else {
                        format!("{prefix}Γ(Z) Trefftz")
                    };
                    let col = if gi == 0 {
                        [195, 130, 255]
                    } else {
                        SERIES_PALETTE[(gi + 1) % SERIES_PALETTE.len()]
                    };
                    out.push(ChartSeries2D::line(lbl, col, g_pts));
                }
            }

            if let Some(target_reg) = active_flight {
                for pin in pinned_runs.iter().filter(|p| p.visible && !p.regimes.is_empty()) {
                    if let Some(pin_sol) = nearest_matching_regime(&pin.regimes, target_reg) {
                        let elem_groups =
                            group_strips_by_element(&pin.strips, &pin_sol.strip_aero, |s| s.gvor);
                        let multi_elem = elem_groups.len() > 1;
                        for (elem_id, g_pts) in elem_groups {
                            let lbl = if multi_elem {
                                format!("{} Γ(Z) #{elem_id}", pin.name)
                            } else {
                                format!("{} Γ(Z)", pin.name)
                            };
                            out.push(ChartSeries2D::dashed_line(lbl, pin.color_rgb, g_pts));
                        }
                    }
                }
            }
        }
    }

    (title, x_label, y_label, out)
}

fn group_strips_by_element<F>(
    mesh_strips: &[Strip],
    strip_aero: &[pansym98::model::StripAero],
    metric: F,
) -> Vec<(i32, Vec<[f64; 2]>)>
where
    F: Fn(&pansym98::model::StripAero) -> f64,
{
    let mut by_elem: BTreeMap<i32, Vec<[f64; 2]>> = BTreeMap::new();
    for (idx, sa) in strip_aero.iter().enumerate() {
        if sa.kgss == 3 {
            continue;
        }
        if let Some(ms) = mesh_strips.get(idx) {
            by_elem
                .entry(ms.element_id)
                .or_default()
                .push([sa.te_mid.z, metric(sa)]);
        } else {
            by_elem
                .entry(1)
                .or_default()
                .push([sa.te_mid.z, metric(sa)]);
        }
    }
    by_elem
        .into_iter()
        .filter(|(_, pts)| {
            if pts.len() < 2 {
                return false;
            }
            let z_min = pts.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
            let z_max = pts.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
            (z_max - z_min) > 1.0e-3
        })
        .map(|(eid, mut pts)| {
            pts.sort_by(|a, b| a[0].partial_cmp(&b[0]).unwrap_or(std::cmp::Ordering::Equal));
            (eid, pts)
        })
        .collect()
}

/// Select the pinned regime closest in `(Mach, Alpha, Beta, ground_height)` to `target`,
/// strongly prioritizing matching Mach number, sideslip, and ground-effect height.
pub fn nearest_matching_regime<'a>(
    regimes: &'a [RegimeSolution],
    target: &pansym98::model::FlightRegime,
) -> Option<&'a RegimeSolution> {
    let score = |r: &RegimeSolution| -> f64 {
        (r.regime.mach - target.mach).abs() * 200.0
            + (r.regime.beta_deg - target.beta_deg).abs() * 5.0
            + (r.regime.ground_height - target.ground_height).abs() * 10.0
            + (r.regime.alpha_deg - target.alpha_deg).abs()
    };
    regimes.iter().min_by(|a, b| {
        score(a)
            .partial_cmp(&score(b))
            .unwrap_or(std::cmp::Ordering::Equal)
    })
}

fn nearest_strip_by_z(strips: &[Strip], target_z: f64) -> usize {
    strips
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            let da = (a.te_mid.z - target_z).abs();
            let db = (b.te_mid.z - target_z).abs();
            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(i, _)| i)
        .unwrap_or(0)
}

fn extract_strip_chordwise_cp(
    strips: &[Strip],
    panels: &[Panel],
    sol: &RegimeSolution,
    selected_strip: usize,
) -> (Vec<[f64; 2]>, Vec<[f64; 2]>) {
    if strips.is_empty() {
        return (Vec::new(), Vec::new());
    }
    let s_idx = selected_strip.min(strips.len() - 1);
    let st = &strips[s_idx];
    let end = (st.panel_start + st.panel_count).min(panels.len());
    if st.panel_start >= end {
        return (Vec::new(), Vec::new());
    }
    let slice = &panels[st.panel_start..end];
    let mut x_min = f64::INFINITY;
    let mut x_max = f64::NEG_INFINITY;
    for p in slice {
        for c in &p.corners {
            x_min = x_min.min(c.x);
            x_max = x_max.max(c.x);
        }
    }
    let chord = (x_max - x_min).max(1.0e-6);

    let mut upper = Vec::new();
    let mut lower = Vec::new();
    for (local_i, p) in slice.iter().enumerate() {
        let p_idx = st.panel_start + local_i;
        let cp = sol.panel_flows.get(p_idx).map(|f| f.cp).unwrap_or(0.0);
        let xc = ((p.centroid.x - x_min) / chord).clamp(0.0, 1.0);
        if p.is_lower_surface {
            lower.push([xc, -cp]);
        } else {
            upper.push([xc, -cp]);
        }
    }
    upper.sort_by(|a, b| a[0].partial_cmp(&b[0]).unwrap_or(std::cmp::Ordering::Equal));
    lower.sort_by(|a, b| a[0].partial_cmp(&b[0]).unwrap_or(std::cmp::Ordering::Equal));
    (upper, lower)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::DEFAULT_DEMO_DECK;
    use pansym98::solver::{solve_all_regimes_with_options, SolveOptions};

    #[test]
    fn multi_run_pinning_overlays_series_on_polar_and_local_charts() {
        let mut doc = StudioDocument::from_in_str(DEFAULT_DEMO_DECK, None).expect("parse sample");
        let inp = doc.parsed_input.clone().expect("parsed input");
        doc.regimes = solve_all_regimes_with_options(&inp, &doc.mesh, SolveOptions::default())
            .expect("solve");
        doc.title = "Clean Wing".into();

        let mut state = PlotsState::default();
        assert!(state.pin_document_run(&doc, Some("Clean Baseline")));
        assert_eq!(state.pinned_runs.len(), 1);

        for kind in PolarChartKind::ALL {
            let (_, _, _, series) = collect_polar_chart_series(&doc, 3, kind, &state.pinned_runs);
            assert!(
                series.iter().any(|s| s.name.contains("Clean Baseline")),
                "expected pinned run overlay in polar kind {kind:?}"
            );
        }
        for kind in [
            LocalChartKind::ChordwiseCp,
            LocalChartKind::SpanwiseLift,
            LocalChartKind::SpanwiseCirculation,
        ] {
            let (_, _, _, series) = collect_local_chart_series(
                &doc,
                3,
                0,
                kind,
                ScalarField::Cp,
                None,
                &StructuralLoadConfig::default(),
                &state.pinned_runs,
            );
            assert!(
                series.iter().any(|s| s.name.contains("Clean Baseline")),
                "expected pinned run overlay in local kind {kind:?}"
            );
        }
    }

    #[test]
    fn nearest_matching_regime_prioritizes_mach_beta_and_ground_height_over_alpha_alone() {
        let mk = |mach: f64, alpha_deg: f64, beta_deg: f64, ground_height: f64| RegimeSolution {
            regime: pansym98::model::FlightRegime {
                mach,
                alpha_deg,
                beta_deg,
                ground_height,
                w1: 0.5,
                w2: 0.5,
                v8: 1.0,
                reynolds_millions: 3.0,
                probes: Vec::new(),
                streamline_bands: Vec::new(),
            },
            solver_iters: 0,
            solver_residual: 0.0,
            panel_flows: Vec::new(),
            strip_aero: Vec::new(),
            body_coeffs: [0.0; 6],
            wind_coeffs: [0.0; 6],
            cx_friction: 0.0,
            cx_sky: 0.0,
            cx_ind: 0.0,
            cy_ind: 0.0,
            lambda_eff: 0.0,
            cx_total_prof: 0.0,
            probe_results: Vec::new(),
            streamline_results: Vec::new(),
            pel_wake_text: None,
            inviscid_pass: None,
            viscous_history: Vec::new(),
        };
        let regs = vec![
            mk(0.20, 4.0, 0.0, 0.0),
            mk(0.60, 4.5, 0.0, 0.0),
            mk(0.60, 4.0, 5.0, -1.0),
        ];
        let target = pansym98::model::FlightRegime {
            mach: 0.60,
            alpha_deg: 4.0,
            beta_deg: 0.0,
            ground_height: 0.0,
            w1: 0.5,
            w2: 0.5,
            v8: 1.0,
            reynolds_millions: 3.0,
            probes: Vec::new(),
            streamline_bands: Vec::new(),
        };
        let matched = nearest_matching_regime(&regs, &target).expect("matched");
        assert!((matched.regime.mach - 0.60).abs() < 1e-6);
        assert!((matched.regime.alpha_deg - 4.5).abs() < 1e-6);
        assert!(matched.regime.beta_deg.abs() < 1e-6);

        // Sweep auto-detection: Beta sweep, Mach sweep, Ground-effect sweep, and single-regime fallback
        let mut st = PlotsState::default();
        st.auto_select_polar_kind(&[mk(0.3, 4.0, 0.0, 0.0), mk(0.3, 4.0, 5.0, 0.0)]);
        assert_eq!(st.polar_kind, PolarChartKind::SideslipDerivatives);

        st.auto_select_polar_kind(&[mk(0.2, 4.0, 0.0, 0.0), mk(0.6, 4.0, 0.0, 0.0)]);
        assert_eq!(st.polar_kind, PolarChartKind::MachSweep);

        st.auto_select_polar_kind(&[mk(0.2, 4.0, 0.0, -2.0), mk(0.2, 4.0, 0.0, -0.5)]);
        assert_eq!(st.polar_kind, PolarChartKind::GroundEffectSweep);

        st.auto_select_polar_kind(&[mk(0.2, 0.0, 0.0, 0.0), mk(0.2, 6.0, 0.0, 0.0)]);
        assert_eq!(st.polar_kind, PolarChartKind::LiftAlpha);
    }
}
