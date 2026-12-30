//! Visual 3D Aircraft & Wing Geometry Studio (`📐 3D Geometry`).
//!
//! Lets engineers build a parametric 3D wing from scratch, edit wing/tail/fin planform
//! sections `(Airfoil NP, X_le, Y_le, Z_le, Chord, Twist Fi)` and panel density `(|NU|, NI)`
//! live at 60 FPS, add lifting surfaces (Wing, Horizontal Tail, Vertical Fin), and attach
//! smooth multi-station blended winglets without touching raw fixed-column `.in` decks.

use eframe::egui::{self, Color32, RichText, Ui};
use pansym98::model::{
    AirfoilProfile, ElementSpec, FlightRegime, PansymInput, RefDims, RunConfig, Vec3, WingElement,
    WingSectionDef,
};

use crate::airfoil_studio::generate_naca_4digit;
use crate::mechanization::serialize_input_to_in_str;

/// Preset kind when inserting a new lifting surface into an aircraft `.in` model.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NewSurfaceKind {
    MainWing,
    HorizontalTail,
    VerticalFin,
}

/// Configuration for the 1-click smooth multi-station blended winglet wizard.
#[derive(Debug, Clone)]
pub struct WingletWizardConfig {
    pub height_m: f64,
    pub cant_deg: f64,
    pub sweep_deg: f64,
    pub tip_taper: f64,
    pub toe_out_deg: f64,
    pub stations: usize,
}

impl Default for WingletWizardConfig {
    fn default() -> Self {
        Self {
            height_m: 0.36,
            cant_deg: 16.0,
            sweep_deg: 28.0,
            tip_taper: 0.45,
            toe_out_deg: -1.5,
            stations: 5,
        }
    }
}

/// Quick trapezoidal planform generator controls for the selected wing element.
#[derive(Debug, Clone)]
pub struct TrapezoidPlanformParams {
    pub root_chord: f64,
    pub tip_chord: f64,
    pub half_span: f64,
    pub le_sweep_deg: f64,
    pub dihedral_deg: f64,
    pub root_twist_deg: f64,
    pub tip_twist_deg: f64,
}

impl Default for TrapezoidPlanformParams {
    fn default() -> Self {
        Self {
            root_chord: 0.60,
            tip_chord: 0.36,
            half_span: 2.00,
            le_sweep_deg: 8.0,
            dihedral_deg: 3.0,
            root_twist_deg: 2.0,
            tip_twist_deg: 0.0,
        }
    }
}

/// Persistent UI state for the `📐 3D Geometry` studio tab.
#[derive(Debug, Clone)]
pub struct GeometryStudioState {
    pub selected_wing_id: i32,
    pub trapezoid: TrapezoidPlanformParams,
    pub winglet: WingletWizardConfig,
}

impl Default for GeometryStudioState {
    fn default() -> Self {
        Self {
            selected_wing_id: 1,
            trapezoid: TrapezoidPlanformParams::default(),
            winglet: WingletWizardConfig::default(),
        }
    }
}

/// Analytical geometric planform metrics for a lifting surface.
#[derive(Debug, Clone, Copy)]
pub struct WingPlanformMetrics {
    pub full_area_m2: f64,
    pub mac_m: f64,
    pub full_span_m: f64,
    pub aspect_ratio: f64,
    pub taper_ratio: f64,
    pub le_sweep_deg: f64,
}

/// Compute analytical planform area, MAC, span, aspect ratio, taper, and LE sweep of a wing element.
pub fn compute_wing_planform_metrics(wing: &WingElement, symmetry: i32) -> WingPlanformMetrics {
    if wing.sections.len() < 2 {
        return WingPlanformMetrics {
            full_area_m2: 0.0,
            mac_m: 0.0,
            full_span_m: 0.0,
            aspect_ratio: 0.0,
            taper_ratio: 1.0,
            le_sweep_deg: 0.0,
        };
    }
    let mut half_area = 0.0_f64;
    let mut mac_num = 0.0_f64;
    let mut half_span = 0.0_f64;

    for pair in wing.sections.windows(2) {
        let a = &pair[0];
        let b = &pair[1];
        let c0 = a.chord.abs().max(1.0e-5);
        let c1 = b.chord.abs().max(1.0e-5);
        let dy = b.le.y - a.le.y;
        let dz = b.le.z - a.le.z;
        let ds = (dy * dy + dz * dz).sqrt();
        let seg_area = 0.5 * (c0 + c1) * ds;
        let seg_mac = (2.0 / 3.0) * (c0 * c0 + c0 * c1 + c1 * c1) / (c0 + c1);
        half_area += seg_area;
        mac_num += seg_area * seg_mac;
        half_span += ds;
    }

    let mult = if symmetry > 0 && wing.fin == 0 {
        2.0
    } else {
        1.0
    };
    let full_area = half_area * mult;
    let full_span = half_span * mult;
    let mac = if half_area > 1.0e-9 {
        mac_num / half_area
    } else {
        0.0
    };
    let aspect_ratio = if full_area > 1.0e-9 {
        (full_span * full_span) / full_area
    } else {
        0.0
    };
    let first = &wing.sections[0];
    let last = &wing.sections[wing.sections.len() - 1];
    let taper_ratio = last.chord.abs() / first.chord.abs().max(1.0e-5);
    let span_vec = ((last.le.y - first.le.y).powi(2) + (last.le.z - first.le.z).powi(2)).sqrt();
    let le_sweep_deg = if span_vec > 1.0e-6 {
        (last.le.x - first.le.x).atan2(span_vec).to_degrees()
    } else {
        0.0
    };

    WingPlanformMetrics {
        full_area_m2: full_area,
        mac_m: mac,
        full_span_m: full_span,
        aspect_ratio,
        taper_ratio,
        le_sweep_deg,
    }
}

/// Generate cosine-clustered spanwise fractions `0.0..=1.0` with `n_stations` entries.
pub fn uniform_tip_clustered_span_fractions(n_stations: usize) -> Vec<f64> {
    let n = n_stations.clamp(2, 40);
    (0..n)
        .map(|i| {
            let t = (i as f64) / ((n - 1) as f64);
            // Half-cosine clustering toward the wingtip (`sin(pi/2 * t)`) for accurate tip vortex resolution
            let s = (0.5 * std::f64::consts::PI * t).sin();
            (s * 1000.0).round() / 1000.0
        })
        .collect()
}

/// Build a clean, ready-to-solve parametric 3D wing `PansymInput` from scratch (NACA 2412 + NACA 0010).
pub fn create_parametric_wing_input() -> PansymInput {
    let wing_af = generate_naca_4digit(1, 2.0, 40.0, 12.0, 26);
    let tail_af = generate_naca_4digit(2, 0.0, 40.0, 10.0, 22);

    let mut wing = WingElement {
        id: 1,
        name: "Parametric Main Wing".into(),
        ib: 0,
        ime: 0,
        wake_panels: 0,
        nu_raw: -15,
        chord_stations: Vec::new(),
        sections: vec![
            WingSectionDef {
                airfoil_id: 1,
                le: Vec3::new(0.0, 0.0, 0.0),
                te: Vec3::new(0.60, 0.0, 0.0),
                chord: 0.60,
                twist_deg: 2.0,
            },
            WingSectionDef {
                airfoil_id: 1,
                le: Vec3::new(0.281, 0.105, 2.00),
                te: Vec3::new(0.641, 0.105, 2.00),
                chord: 0.36,
                twist_deg: 0.0,
            },
        ],
        scale: None,
        transform: None,
        span_fractions: Some(uniform_tip_clustered_span_fractions(14)),
        ibo: 0,
        fin: 0,
        ico: 0,
        ncoe: [0, 0, 0],
    };
    let metrics = compute_wing_planform_metrics(&wing, 1);
    wing.sections[1].te = Vec3::new(
        wing.sections[1].le.x + wing.sections[1].chord,
        wing.sections[1].le.y,
        wing.sections[1].le.z,
    );

    let mut regimes = Vec::new();
    for a in [-4, -2, 0, 2, 4, 6, 8, 10] {
        regimes.push(FlightRegime {
            mach: 0.20,
            alpha_deg: a as f64,
            beta_deg: 0.0,
            ground_height: 0.0,
            w1: 0.5,
            w2: 0.5,
            v8: 0.5,
            reynolds_millions: 2.2,
            probes: Vec::new(),
            streamline_bands: Vec::new(),
        });
    }

    PansymInput {
        config: RunConfig {
            title: "KSE Aero - Parametric 3D Wing".into(),
            symmetry: 1,
            ground_effect: 0,
            print_level: 1,
            ref_dims_mode: -1,
            regime_count: regimes.len(),
            probe_count: 0,
            read_comments: 1,
            outer_iters: 0,
            dsg: 0,
            graphics_mode: 1,
            nonlinear_wake: 0,
            streamline_flag: 0,
            global_transform_flag: 0,
            viscous_iters: 1,
            side_output_flag: false,
            extra_flag: 0,
        },
        ref_dims: RefDims {
            ref_area: metrics.full_area_m2,
            ref_chord: metrics.mac_m,
            ref_span: metrics.full_span_m,
            cg: Vec3::new(0.25 * metrics.mac_m, 0.0, 0.0),
            rvr: 50.5,
            wake_step: 1.0,
            wake_x_end: 30.0,
        },
        airfoils: vec![wing_af, tail_af],
        elements: vec![ElementSpec::Wing(wing)],
        wake_angle_deg: 0.0,
        wake_aux_vec: Vec3::new(2.25, 0.0, 0.0),
        global_transform: None,
        krights: [1, 1, 0, 0, 0],
        regimes,
    }
}

/// Serialize a newly generated parametric 3D wing directly to a valid `.in` deck string.
pub fn create_parametric_wing_in_str() -> Result<String, String> {
    let inp = create_parametric_wing_input();
    serialize_input_to_in_str(&inp)
}

/// Replace `wing.sections` with a 2-section trapezoidal planform anchored at the current root LE.
pub fn apply_trapezoidal_planform(wing: &mut WingElement, p: &TrapezoidPlanformParams) {
    let root_le = wing
        .sections
        .first()
        .map(|s| s.le)
        .unwrap_or(Vec3::new(0.0, 0.0, 0.0));
    let af_id = wing.sections.first().map(|s| s.airfoil_id.abs()).unwrap_or(1);
    let span = p.half_span.max(0.05);
    let c_root = p.root_chord.max(0.02);
    let c_tip = p.tip_chord.max(0.02);
    let dx = span * p.le_sweep_deg.clamp(-60.0, 70.0).to_radians().tan();
    let dy = span * p.dihedral_deg.clamp(-45.0, 60.0).to_radians().tan();

    wing.ib = 0;
    wing.sections = vec![
        WingSectionDef {
            airfoil_id: af_id,
            le: root_le,
            te: Vec3::new(root_le.x + c_root, root_le.y, root_le.z),
            chord: c_root,
            twist_deg: p.root_twist_deg,
        },
        WingSectionDef {
            airfoil_id: af_id,
            le: Vec3::new(root_le.x + dx, root_le.y + dy, root_le.z + span),
            te: Vec3::new(root_le.x + dx + c_tip, root_le.y + dy, root_le.z + span),
            chord: c_tip,
            twist_deg: p.tip_twist_deg,
        },
    ];
}

fn next_element_id(input: &PansymInput) -> i32 {
    input
        .elements
        .iter()
        .map(|e| match e {
            ElementSpec::Fuselage(f) => f.id.abs(),
            ElementSpec::Wing(w) => w.id.abs(),
            ElementSpec::Nacelle(n) => n.id.abs(),
            ElementSpec::Jet(j) => j.id.abs(),
        })
        .max()
        .unwrap_or(0)
        + 1
}

/// Attach a smooth multi-station blended canted winglet seamlessly to the outboard tip of
/// `host_wing_id`. Returns the new winglet element ID.
pub fn attach_blended_winglet(
    input: &mut PansymInput,
    host_wing_id: i32,
    cfg: &WingletWizardConfig,
) -> Result<i32, String> {
    let host_idx = input
        .elements
        .iter()
        .position(|e| matches!(e, ElementSpec::Wing(w) if w.id.abs() == host_wing_id.abs()))
        .ok_or_else(|| format!("Wing element #{host_wing_id} not found"))?;

    let (tip_sec, host_nu) = match &input.elements[host_idx] {
        ElementSpec::Wing(w) => {
            let last = w
                .sections
                .last()
                .cloned()
                .ok_or_else(|| "Selected wing has no sections".to_string())?;
            (last, w.nu_raw)
        }
        _ => return Err("Target element is not a wing".into()),
    };

    let n_st = cfg.stations.clamp(3, 8);
    let height = cfg.height_m.clamp(0.04, 4.0);
    let cant_rad = cfg.cant_deg.clamp(2.0, 60.0).to_radians();
    let sweep_tan = cfg.sweep_deg.clamp(-20.0, 65.0).to_radians().tan();
    let tip_chord = (tip_sec.chord.abs() * cfg.tip_taper.clamp(0.15, 1.0)).max(0.02);
    let tip_af = tip_sec.airfoil_id.abs();

    // Pick a thinner symmetric tail/tip airfoil if present for the very top of the winglet
    let top_af = input
        .airfoils
        .iter()
        .find(|a| a.id != tip_af)
        .map(|a| a.id)
        .unwrap_or(tip_af);

    // Smooth blended curve: starts nearly horizontal (continuing the wingtip) and arcs smoothly
    // up into the canted winglet plane so viscous BL marching sees zero geometric kink.
    let r_blend = 0.28 * height;
    let dz_total = height * cant_rad.tan();
    let mut sections = Vec::with_capacity(n_st);

    for i in 0..n_st {
        let t = (i as f64) / ((n_st - 1) as f64);
        // Smooth transition factor: gentle initial curve in (y, z)
        let arc_y = height * t.powf(1.22);
        let arc_z = dz_total * t + r_blend * (1.0 - (0.5 * std::f64::consts::PI * t).cos()) * 0.12;
        let arc_x = arc_y * sweep_tan;
        let chord = tip_sec.chord + t * (tip_chord - tip_sec.chord);
        let twist = tip_sec.twist_deg + t * cfg.toe_out_deg;
        let af_signed = if i + 1 == n_st { -top_af } else { -tip_af };
        let le = Vec3::new(
            tip_sec.le.x + arc_x,
            tip_sec.le.y + arc_y,
            tip_sec.le.z + arc_z,
        );
        sections.push(WingSectionDef {
            airfoil_id: af_signed,
            le,
            te: Vec3::new(le.x + chord, le.y, le.z),
            chord,
            twist_deg: twist,
        });
    }

    // Mark host wingtip section as open/blended (`airfoil_id < 0`) so Pansym joins the strip cleanly
    if let ElementSpec::Wing(ref mut host_w) = input.elements[host_idx]
        && let Some(last) = host_w.sections.last_mut()
    {
        last.airfoil_id = -last.airfoil_id.abs();
    }

    let new_id = next_element_id(input);
    let nu_wl = if host_nu < 0 {
        host_nu.clamp(-21, -11)
    } else {
        -15
    };
    input.elements.push(ElementSpec::Wing(WingElement {
        id: new_id,
        name: format!("Blended Winglet (Elem #{host_wing_id})"),
        ib: 0,
        ime: 0,
        wake_panels: 0,
        nu_raw: nu_wl,
        chord_stations: Vec::new(),
        sections,
        scale: None,
        transform: None,
        span_fractions: None,
        ibo: 0,
        fin: 0,
        ico: 0,
        ncoe: [0, 0, 0],
    }));

    Ok(new_id)
}

/// Insert a new lifting surface (`MainWing`, `HorizontalTail`, or `VerticalFin`) sized cleanly
/// relative to the existing aircraft's reference span and chord.
pub fn add_lifting_surface_preset(input: &mut PansymInput, kind: NewSurfaceKind) -> i32 {
    if input.airfoils.is_empty() {
        input.airfoils.push(generate_naca_4digit(1, 2.0, 40.0, 12.0, 24));
    }
    let sym_af_id = if let Some(existing) = input.airfoils.iter().find(|a| a.id == 2) {
        existing.id
    } else if input.airfoils.len() >= 2 {
        input.airfoils[1].id
    } else {
        let new_af_id = input.airfoils.iter().map(|a| a.id).max().unwrap_or(0) + 1;
        let sym: AirfoilProfile = generate_naca_4digit(new_af_id, 0.0, 40.0, 10.0, 22);
        input.airfoils.push(sym);
        new_af_id
    };
    let main_af_id = input.airfoils[0].id;

    let bk = input.ref_dims.ref_chord.clamp(0.2, 4.0);
    let lk = input.ref_dims.ref_span.clamp(1.0, 30.0);
    let half_span = 0.5 * lk;
    let new_id = next_element_id(input);

    let elem = match kind {
        NewSurfaceKind::MainWing => WingElement {
            id: new_id,
            name: format!("Wing #{new_id}"),
            ib: 0,
            ime: 0,
            wake_panels: 0,
            nu_raw: -15,
            chord_stations: Vec::new(),
            sections: vec![
                WingSectionDef {
                    airfoil_id: main_af_id,
                    le: Vec3::new(0.0, 0.0, 0.0),
                    te: Vec3::new(bk * 1.15, 0.0, 0.0),
                    chord: bk * 1.15,
                    twist_deg: 2.0,
                },
                WingSectionDef {
                    airfoil_id: main_af_id,
                    le: Vec3::new(0.18 * half_span, 0.05 * half_span, half_span),
                    te: Vec3::new(0.18 * half_span + bk * 0.70, 0.05 * half_span, half_span),
                    chord: bk * 0.70,
                    twist_deg: 0.0,
                },
            ],
            scale: None,
            transform: None,
            span_fractions: Some(uniform_tip_clustered_span_fractions(12)),
            ibo: 0,
            fin: 0,
            ico: 0,
            ncoe: [0, 0, 0],
        },
        NewSurfaceKind::HorizontalTail => {
            let x_tail = 2.6 * bk;
            let ht_span = (0.32 * half_span).max(0.25);
            let c_root = (0.65 * bk).max(0.12);
            let c_tip = (0.40 * bk).max(0.08);
            WingElement {
                id: new_id,
                name: format!("Horizontal Stabilizer #{new_id}"),
                ib: 0,
                ime: 0,
                wake_panels: 0,
                nu_raw: -11,
                chord_stations: Vec::new(),
                sections: vec![
                    WingSectionDef {
                        airfoil_id: sym_af_id,
                        le: Vec3::new(x_tail, 0.05 * bk, 0.0),
                        te: Vec3::new(x_tail + c_root, 0.05 * bk, 0.0),
                        chord: c_root,
                        twist_deg: -1.0,
                    },
                    WingSectionDef {
                        airfoil_id: sym_af_id,
                        le: Vec3::new(x_tail + 0.25 * ht_span, 0.05 * bk, ht_span),
                        te: Vec3::new(x_tail + 0.25 * ht_span + c_tip, 0.05 * bk, ht_span),
                        chord: c_tip,
                        twist_deg: -1.0,
                    },
                ],
                scale: None,
                transform: None,
                span_fractions: Some(uniform_tip_clustered_span_fractions(8)),
                ibo: 0,
                fin: 0,
                ico: 0,
                ncoe: [0, 0, 0],
            }
        }
        NewSurfaceKind::VerticalFin => {
            let x_tail = 2.55 * bk;
            let fin_h = (0.24 * half_span).max(0.20);
            let c_root = (0.72 * bk).max(0.14);
            let c_tip = (0.38 * bk).max(0.08);
            WingElement {
                id: new_id,
                name: format!("Vertical Fin #{new_id}"),
                ib: 0,
                ime: 0,
                wake_panels: 0,
                nu_raw: -11,
                chord_stations: Vec::new(),
                sections: vec![
                    WingSectionDef {
                        airfoil_id: sym_af_id,
                        le: Vec3::new(x_tail, 0.05 * bk, 0.0),
                        te: Vec3::new(x_tail + c_root, 0.05 * bk, 0.0),
                        chord: c_root,
                        twist_deg: 0.0,
                    },
                    WingSectionDef {
                        airfoil_id: sym_af_id,
                        le: Vec3::new(x_tail + 0.45 * fin_h, 0.05 * bk + fin_h, 0.0),
                        te: Vec3::new(x_tail + 0.45 * fin_h + c_tip, 0.05 * bk + fin_h, 0.0),
                        chord: c_tip,
                        twist_deg: 0.0,
                    },
                ],
                scale: None,
                transform: None,
                span_fractions: Some(uniform_tip_clustered_span_fractions(6)),
                ibo: 0,
                fin: 1,
                ico: 0,
                ncoe: [0, 0, 0],
            }
        }
    };

    input.elements.push(ElementSpec::Wing(elem));
    new_id
}

/// Actions returned by `show_geometry_studio_tab`.
#[derive(Debug, Default)]
pub struct GeometryTabOutcome {
    pub modified_input: Option<PansymInput>,
    pub request_new_wing: bool,
    pub request_solve: bool,
    pub status_msg: Option<String>,
    pub error_msg: Option<String>,
}

/// Render the interactive `📐 3D Geometry` studio tab.
pub fn show_geometry_studio_tab(
    ui: &mut Ui,
    current_input: Option<&PansymInput>,
    state: &mut GeometryStudioState,
    is_solving: bool,
) -> GeometryTabOutcome {
    let mut out = GeometryTabOutcome::default();

    let Some(inp_ref) = current_input else {
        ui.add_space(10.0);
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new("No editable .in model loaded — create a parametric 3D wing from scratch or open a file.")
                    .color(Color32::from_rgb(180, 195, 220)),
            );
            if ui
                .button("➕ New Parametric 3D Wing")
                .on_hover_text("Create a fresh cambered 3D wing model ready to edit and solve")
                .clicked()
            {
                out.request_new_wing = true;
            }
        });
        return out;
    };

    let mut inp = inp_ref.clone();
    let mut changed = false;

    let wing_list: Vec<(i32, String)> = inp
        .elements
        .iter()
        .filter_map(|e| match e {
            ElementSpec::Wing(w) => {
                let tag = if w.fin >= 1 { " [FIN]" } else { "" };
                Some((w.id.abs(), format!("#{} {}{tag}", w.id.abs(), w.name)))
            }
            _ => None,
        })
        .collect();

    if !wing_list.iter().any(|(id, _)| *id == state.selected_wing_id)
        && let Some((first_id, _)) = wing_list.first()
    {
        state.selected_wing_id = *first_id;
    }

    let avail_w = ui.available_width();
    let avail_h = ui.available_height().max(150.0);
    let left_w = (avail_w * 0.43).clamp(280.0, 460.0);
    let right_w = (avail_w - left_w - 14.0).max(260.0);

    ui.allocate_ui_with_layout(
        egui::Vec2::new(avail_w, avail_h),
        egui::Layout::left_to_right(egui::Align::Min),
        |ui| {
            // LEFT COLUMN: Surface Selector, New Surfaces, Mesh Density & 1-Click Blended Winglet
            ui.allocate_ui_with_layout(
                egui::Vec2::new(left_w, avail_h),
                egui::Layout::top_down(egui::Align::Min),
                |ui| {
                    egui::ScrollArea::vertical()
                        .id_salt("kse_geom_left_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            ui.horizontal_wrapped(|ui| {
                                ui.strong("Surface:");
                                let sel_lbl = wing_list
                                    .iter()
                                    .find(|(id, _)| *id == state.selected_wing_id)
                                    .map(|(_, s)| s.as_str())
                                    .unwrap_or("None");
                                egui::ComboBox::from_id_salt("geom_wing_selector")
                                    .selected_text(sel_lbl)
                                    .show_ui(ui, |ui| {
                                        for (id, lbl) in &wing_list {
                                            ui.selectable_value(
                                                &mut state.selected_wing_id,
                                                *id,
                                                lbl,
                                            );
                                        }
                                    });
                                if ui
                                    .small_button("➕ New Wing")
                                    .on_hover_text("Create a fresh parametric 3D wing project from zero")
                                    .clicked()
                                {
                                    out.request_new_wing = true;
                                }
                            });

                            ui.add_space(3.0);
                            ui.horizontal_wrapped(|ui| {
                                ui.label("Add to model:");
                                if ui.small_button("+ Wing").clicked() {
                                    state.selected_wing_id =
                                        add_lifting_surface_preset(&mut inp, NewSurfaceKind::MainWing);
                                    changed = true;
                                }
                                if ui.small_button("+ H-Tail").clicked() {
                                    state.selected_wing_id = add_lifting_surface_preset(
                                        &mut inp,
                                        NewSurfaceKind::HorizontalTail,
                                    );
                                    changed = true;
                                }
                                if ui.small_button("+ V-Fin").clicked() {
                                    state.selected_wing_id = add_lifting_surface_preset(
                                        &mut inp,
                                        NewSurfaceKind::VerticalFin,
                                    );
                                    changed = true;
                                }
                                if inp.elements.len() > 1
                                    && ui
                                        .small_button("🗑 Delete")
                                        .on_hover_text("Delete the selected lifting surface")
                                        .clicked()
                                {
                                    inp.elements.retain(|e| {
                                        !matches!(e, ElementSpec::Wing(w) if w.id.abs() == state.selected_wing_id)
                                    });
                                    changed = true;
                                }
                            });

                            // Selected wing mesh density & quick trapezoid controls
                            if let Some(ElementSpec::Wing(w)) = inp
                                .elements
                                .iter_mut()
                                .find(|e| matches!(e, ElementSpec::Wing(w) if w.id.abs() == state.selected_wing_id))
                            {
                                ui.separator();
                                ui.horizontal_wrapped(|ui| {
                                    ui.label("Chord panels |NU|:");
                                    let mut nu_abs = w.nu_raw.unsigned_abs().clamp(4, 40) as i32;
                                    if ui
                                        .add(egui::DragValue::new(&mut nu_abs).range(4..=40))
                                        .changed()
                                    {
                                        w.nu_raw = -nu_abs;
                                        w.chord_stations.clear();
                                        changed = true;
                                    }

                                    ui.label("Span strips NI:");
                                    let mut ni_cur = w
                                        .span_fractions
                                        .as_ref()
                                        .map(|v| v.len())
                                        .unwrap_or(w.sections.len().max(2))
                                        .clamp(2, 40);
                                    if ui
                                        .add(egui::DragValue::new(&mut ni_cur).range(2..=40))
                                        .changed()
                                    {
                                        w.span_fractions =
                                            Some(uniform_tip_clustered_span_fractions(ni_cur));
                                        changed = true;
                                    }
                                });

                                egui::CollapsingHeader::new("📐 Quick Trapezoidal Planform")
                                    .default_open(false)
                                    .show(ui, |ui| {
                                        egui::Grid::new("kse_trap_grid")
                                            .num_columns(4)
                                            .spacing([6.0, 3.0])
                                            .show(ui, |ui| {
                                                ui.label("Root c0:");
                                                ui.add(
                                                    egui::DragValue::new(&mut state.trapezoid.root_chord)
                                                        .speed(0.01)
                                                        .range(0.05..=20.0)
                                                        .suffix(" m"),
                                                );
                                                ui.label("Tip ct:");
                                                ui.add(
                                                    egui::DragValue::new(&mut state.trapezoid.tip_chord)
                                                        .speed(0.01)
                                                        .range(0.03..=20.0)
                                                        .suffix(" m"),
                                                );
                                                ui.end_row();

                                                ui.label("Half-Span:");
                                                ui.add(
                                                    egui::DragValue::new(&mut state.trapezoid.half_span)
                                                        .speed(0.02)
                                                        .range(0.1..=50.0)
                                                        .suffix(" m"),
                                                );
                                                ui.label("LE Sweep:");
                                                ui.add(
                                                    egui::DragValue::new(&mut state.trapezoid.le_sweep_deg)
                                                        .speed(0.5)
                                                        .range(-45.0..=65.0)
                                                        .suffix("°"),
                                                );
                                                ui.end_row();

                                                ui.label("Dihedral:");
                                                ui.add(
                                                    egui::DragValue::new(&mut state.trapezoid.dihedral_deg)
                                                        .speed(0.25)
                                                        .range(-25.0..=45.0)
                                                        .suffix("°"),
                                                );
                                                ui.label("Twist r/t:");
                                                ui.horizontal(|ui| {
                                                    ui.add(
                                                        egui::DragValue::new(&mut state.trapezoid.root_twist_deg)
                                                            .speed(0.2)
                                                            .range(-20.0..=20.0),
                                                    );
                                                    ui.add(
                                                        egui::DragValue::new(&mut state.trapezoid.tip_twist_deg)
                                                            .speed(0.2)
                                                            .range(-20.0..=20.0),
                                                    );
                                                });
                                                ui.end_row();
                                            });
                                        if ui.button("Apply Trapezoid to Selected Surface").clicked() {
                                            apply_trapezoidal_planform(w, &state.trapezoid);
                                            changed = true;
                                        }
                                    });
                            }

                            ui.separator();
                            // 1-Click Blended Winglet Wizard (Lab 4)
                            ui.strong("✈ Blended Winglet Wizard");
                            egui::Grid::new("kse_winglet_grid")
                                .num_columns(4)
                                .spacing([6.0, 3.0])
                                .show(ui, |ui| {
                                    ui.label("Height:");
                                    ui.add(
                                        egui::DragValue::new(&mut state.winglet.height_m)
                                            .speed(0.01)
                                            .range(0.05..=3.0)
                                            .suffix(" m"),
                                    );
                                    ui.label("Cant:");
                                    ui.add(
                                        egui::DragValue::new(&mut state.winglet.cant_deg)
                                            .speed(0.5)
                                            .range(4.0..=55.0)
                                            .suffix("°"),
                                    );
                                    ui.end_row();

                                    ui.label("Sweep:");
                                    ui.add(
                                        egui::DragValue::new(&mut state.winglet.sweep_deg)
                                            .speed(0.5)
                                            .range(-10.0..=60.0)
                                            .suffix("°"),
                                    );
                                    ui.label("Tip Taper:");
                                    ui.add(
                                        egui::DragValue::new(&mut state.winglet.tip_taper)
                                            .speed(0.02)
                                            .range(0.20..=1.0),
                                    );
                                    ui.end_row();
                                });
                            ui.horizontal_wrapped(|ui| {
                                if ui
                                    .button("✈ Attach Blended Winglet to Tip")
                                    .on_hover_text(
                                        "Generate a smooth 5-station canted winglet seamlessly joined to the selected wingtip",
                                    )
                                    .clicked()
                                {
                                    match attach_blended_winglet(
                                        &mut inp,
                                        state.selected_wing_id,
                                        &state.winglet,
                                    ) {
                                        Ok(wl_id) => {
                                            state.selected_wing_id = wl_id;
                                            out.status_msg = Some(format!(
                                                "Attached 5-station Blended Winglet (Element #{wl_id}) to wingtip."
                                            ));
                                            changed = true;
                                        }
                                        Err(e) => out.error_msg = Some(e),
                                    }
                                }
                                let solve_btn = egui::Button::new(
                                    RichText::new("▶ Run Solver")
                                        .strong()
                                        .color(Color32::from_rgb(18, 30, 22)),
                                )
                                .fill(Color32::from_rgb(88, 222, 138));
                                if ui.add_enabled(!is_solving, solve_btn).clicked() {
                                    out.request_solve = true;
                                }
                            });
                        });
                },
            );

            ui.separator();

            // RIGHT COLUMN: Planform Section Table + Live Analytical Geometry Readout
            ui.allocate_ui_with_layout(
                egui::Vec2::new(right_w, avail_h),
                egui::Layout::top_down(egui::Align::Min),
                |ui| {
                    let sym = inp.config.symmetry;
                    let af_ids: Vec<(i32, String)> = inp
                        .airfoils
                        .iter()
                        .map(|a| (a.id, format!("#{} {}", a.id, a.name)))
                        .collect();

                    if let Some(ElementSpec::Wing(w)) = inp
                        .elements
                        .iter_mut()
                        .find(|e| matches!(e, ElementSpec::Wing(w) if w.id.abs() == state.selected_wing_id))
                    {
                        let m = compute_wing_planform_metrics(w, sym);
                        ui.horizontal_wrapped(|ui| {
                            ui.strong(format!("Planform Sections — {}", w.name));
                            ui.separator();
                            ui.label(
                                RichText::new(format!(
                                    "S={:.3} m² | MAC={:.3} m | Span={:.3} m | λ={:.2} | η={:.2} | χ_LE={:+.1}°",
                                    m.full_area_m2,
                                    m.mac_m,
                                    m.full_span_m,
                                    m.aspect_ratio,
                                    m.taper_ratio,
                                    m.le_sweep_deg
                                ))
                                .small()
                                .color(Color32::from_rgb(132, 212, 255)),
                            );
                            if ui.small_button("➕ Add Section").clicked() {
                                let next_sec = w.sections.last().cloned().map(|mut s| {
                                    s.le.z += 0.35;
                                    s.te.z += 0.35;
                                    s
                                }).unwrap_or(WingSectionDef {
                                    airfoil_id: af_ids.first().map(|(i, _)| *i).unwrap_or(1),
                                    le: Vec3::new(0.0, 0.0, 0.0),
                                    te: Vec3::new(0.5, 0.0, 0.0),
                                    chord: 0.5,
                                    twist_deg: 0.0,
                                });
                                w.sections.push(next_sec);
                                changed = true;
                            }
                        });
                        ui.add_space(3.0);

                        let mut remove_sec: Option<usize> = None;
                        let sec_count = w.sections.len();
                        egui::ScrollArea::both()
                            .id_salt("kse_geom_sections_scroll")
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                egui::Grid::new("kse_geom_sections_grid")
                                    .striped(true)
                                    .spacing([8.0, 4.0])
                                    .show(ui, |ui| {
                                        for h in [
                                            "#", "Airfoil NP", "X_le, m", "Y_le, m", "Z_le, m",
                                            "Chord, m", "Twist Fi°", "",
                                        ] {
                                            ui.strong(h);
                                        }
                                        ui.end_row();

                                        for (si, sec) in w.sections.iter_mut().enumerate() {
                                            ui.monospace(format!("{}", si + 1));
                                            let sign = if sec.airfoil_id < 0 { -1 } else { 1 };
                                            let mut abs_id = sec.airfoil_id.abs();
                                            let cur_af_lbl = af_ids
                                                .iter()
                                                .find(|(id, _)| *id == abs_id)
                                                .map(|(_, s)| s.as_str())
                                                .unwrap_or("Airfoil");
                                            egui::ComboBox::from_id_salt(("sec_af", si))
                                                .width(120.0)
                                                .selected_text(cur_af_lbl)
                                                .show_ui(ui, |ui| {
                                                    for (id, lbl) in &af_ids {
                                                        if ui
                                                            .selectable_value(&mut abs_id, *id, lbl)
                                                            .changed()
                                                        {
                                                            sec.airfoil_id = sign * abs_id;
                                                            changed = true;
                                                        }
                                                    }
                                                });

                                            let mut row_ch = false;
                                            row_ch |= ui
                                                .add(egui::DragValue::new(&mut sec.le.x).speed(0.01))
                                                .changed();
                                            row_ch |= ui
                                                .add(egui::DragValue::new(&mut sec.le.y).speed(0.01))
                                                .changed();
                                            row_ch |= ui
                                                .add(egui::DragValue::new(&mut sec.le.z).speed(0.01))
                                                .changed();
                                            row_ch |= ui
                                                .add(
                                                    egui::DragValue::new(&mut sec.chord)
                                                        .speed(0.01)
                                                        .range(0.01..=50.0),
                                                )
                                                .changed();
                                            row_ch |= ui
                                                .add(
                                                    egui::DragValue::new(&mut sec.twist_deg)
                                                        .speed(0.2)
                                                        .range(-30.0..=30.0),
                                                )
                                                .changed();
                                            if row_ch {
                                                w.ib = 0;
                                                let tw = -sec.twist_deg.to_radians();
                                                sec.te = Vec3::new(
                                                    sec.le.x + sec.chord * tw.cos(),
                                                    sec.le.y + sec.chord * tw.sin(),
                                                    sec.le.z,
                                                );
                                                changed = true;
                                            }
                                            if sec_count > 2 && ui.small_button("🗑").clicked() {
                                                remove_sec = Some(si);
                                            } else {
                                                ui.label("");
                                            }
                                            ui.end_row();
                                        }
                                    });
                            });
                        if let Some(ri) = remove_sec
                            && w.sections.len() > 2
                            && ri < w.sections.len()
                        {
                            w.sections.remove(ri);
                            changed = true;
                        }
                    } else {
                        ui.label("Select a wing/tail element on the left or click '+ Wing' to start building.");
                    }
                },
            );
        },
    );

    if changed {
        out.modified_input = Some(inp);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::io_legacy::StudioDocument;
    use pansym98::geometry::build_aircraft_mesh;
    use pansym98::solver::{solve_all_regimes_with_options, SolveOptions};

    #[test]
    fn parametric_wing_from_scratch_and_blended_winglet_solve_cleanly_and_boost_lambda_eff() {
        let mut inp = create_parametric_wing_input();
        let in_str = serialize_input_to_in_str(&inp).expect("serialize new wing");
        let clean_doc = StudioDocument::from_in_str(&in_str, None).expect("reparse clean wing");
        let opts = SolveOptions {
            enable_viscous: false,
            ..SolveOptions::default()
        };
        let clean_sols =
            solve_all_regimes_with_options(&inp, &clean_doc.mesh, opts).expect("solve clean wing");
        let clean_lam = clean_sols[4].lambda_eff;
        assert!(clean_sols[4].wind_coeffs[1] > 0.35);

        let wl_id =
            attach_blended_winglet(&mut inp, 1, &WingletWizardConfig::default()).expect("winglet");
        assert_eq!(wl_id, 2);
        let wl_str = serialize_input_to_in_str(&inp).expect("serialize winglet deck");
        let wl_doc = StudioDocument::from_in_str(&wl_str, None).expect("reparse winglet deck");
        let wl_mesh = build_aircraft_mesh(&inp);
        let wl_sols =
            solve_all_regimes_with_options(&inp, &wl_mesh, opts).expect("solve winglet wing");
        assert!(wl_doc.elements.len() == 2);
        // Adding a blended winglet increases effective aerodynamic aspect ratio (reduces induced drag)!
        assert!(
            wl_sols[4].lambda_eff > clean_lam,
            "expected winglet lambda_eff {:.3} > clean {:.3}",
            wl_sols[4].lambda_eff,
            clean_lam
        );
    }
}
