//! Parametric 3D wing high-lift & control-surface builder and fixed-column `Pansym98` `.in` serializer.
//!
//! Enables zero-text-editing interactive cutting and deflection of:
//! - **Plain Flaps / Elevators / Rudders** (hinged trailing-edge camber deflection),
//! - **Single-Slotted Flaps** (cove-trimmed main wing shroud + separate slotted flap element
//!   with configurable Venturi slot gap and shroud overlap),
//! - **Differential Ailerons** (`+d` starboard / `-d` port asymmetric deflection with automatic
//!   `suM = 0`, `FIN = 1` full-span aerodynamic roll-moment `MX` setup),
//! - **Leading-Edge Droop / Slats** (hinged nose-down leading-edge deflection).

use pansym98::geometry::build_aircraft_mesh;
use pansym98::geometry::spline::resample_airfoil_contour;
use pansym98::model::{
    AirfoilProfile, ElementSpec, FlightRegime, FuselageElement, JetElement, NacelleElement,
    PansymInput, RigidTransform, Vec3, WingElement, WingSectionDef,
};

/// Supported parametric high-lift and flight-control surface types.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ControlDeviceKind {
    #[default]
    PlainFlap,
    SingleSlottedFlap,
    DifferentialAileron,
    LeadingEdgeDroop,
}

impl ControlDeviceKind {
    pub const ALL: [Self; 4] = [
        Self::PlainFlap,
        Self::SingleSlottedFlap,
        Self::DifferentialAileron,
        Self::LeadingEdgeDroop,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::PlainFlap => "Plain Flap / Elevator / Rudder",
            Self::SingleSlottedFlap => "Single-Slotted Flap (Cove + Slot)",
            Self::DifferentialAileron => "Differential Ailerons (Roll Control)",
            Self::LeadingEdgeDroop => "Leading-Edge Droop / Slat",
        }
    }

    pub fn short_tag(self) -> &'static str {
        match self {
            Self::PlainFlap => "Plain Flap",
            Self::SingleSlottedFlap => "Slotted Flap",
            Self::DifferentialAileron => "Aileron",
            Self::LeadingEdgeDroop => "LE Droop",
        }
    }

    pub fn description(self) -> &'static str {
        match self {
            Self::PlainFlap => {
                "Cuts a spanwise bay [Z1..Z2%] and rotates the aft chord fraction cf/c about the hinge line (positive angle = TE down)."
            }
            Self::SingleSlottedFlap => {
                "Cuts a main-wing shroud cove and inserts a separate cambered slotted-flap element with configurable slot gap and overlap."
            }
            Self::DifferentialAileron => {
                "Deflects starboard (+Z) bay TE-down (+angle) and port (-Z) bay TE-up (-angle) on a full 3D mesh to compute rolling moment MX."
            }
            Self::LeadingEdgeDroop => {
                "Cuts a spanwise bay [Z1..Z2%] and droops the forward leading-edge nose fraction cf/c downward to delay stall."
            }
        }
    }
}

/// Interactive GUI parameters defining a high-lift or control-surface bay on a host wing.
#[derive(Debug, Clone, PartialEq)]
pub struct ControlSurfaceConfig {
    /// Target `WingElement::id` (`NE`) to cut and deflect.
    pub target_wing_id: i32,
    pub kind: ControlDeviceKind,
    /// Inboard cut station as percentage of host wing span `[0..95]`.
    pub span_start_pct: f64,
    /// Outboard cut station as percentage of host wing span `[5..100]`.
    pub span_end_pct: f64,
    /// Flap / aileron / droop chord ratio `cf / c` in percent `[8..45]`.
    pub chord_pct: f64,
    /// Deflection angle in degrees (positive = TE down for flaps/ailerons, nose down for LE droop).
    pub deflection_deg: f64,
    /// Slotted-flap vertical Venturi gap as percent of local wing chord `[0.5..6.0]`.
    pub slot_gap_pct: f64,
    /// Slotted-flap horizontal shroud overlap as percent of local wing chord `[-3.0..5.0]`.
    pub slot_overlap_pct: f64,
}

impl Default for ControlSurfaceConfig {
    fn default() -> Self {
        Self {
            target_wing_id: 1,
            kind: ControlDeviceKind::PlainFlap,
            span_start_pct: 14.0,
            span_end_pct: 58.0,
            chord_pct: 26.0,
            deflection_deg: 20.0,
            slot_gap_pct: 2.2,
            slot_overlap_pct: 1.5,
        }
    }
}

/// Metadata for populating the target lifting-surface selector in the GUI.
#[derive(Debug, Clone)]
pub struct MechanizableWingInfo {
    pub id: i32,
    pub name: String,
    pub is_fin: bool,
    pub span_min: f64,
    pub span_max: f64,
    pub mean_chord: f64,
    pub has_fuselage_coupling: bool,
}

impl MechanizableWingInfo {
    pub fn display_label(&self) -> String {
        let role = if self.is_fin { " [FIN / Vertical]" } else { "" };
        let clean_name = self.name.trim().trim_start_matches('#').trim();
        let title = if clean_name.is_empty() {
            "Wing Surface"
        } else {
            clean_name
        };
        format!(
            "#{} - {}{} (span {:.2}..{:.2}, c={:.2})",
            self.id, title, role, self.span_min, self.span_max, self.mean_chord
        )
    }
}

/// Enumerate all `IT = 2` wing/tail/fin surfaces available for parametric mechanization.
pub fn list_mechanizable_wings(input: &PansymInput) -> Vec<MechanizableWingInfo> {
    let mut list = Vec::new();
    for elem in &input.elements {
        if let ElementSpec::Wing(w) = elem {
            if w.sections.len() < 2 {
                continue;
            }
            let (s_min, s_max) = wing_span_bounds(w);
            let mean_chord = w.sections.iter().map(|s| s.chord).sum::<f64>()
                / (w.sections.len().max(1) as f64);
            let coupled = is_wing_coupled_to_fuselage(input, w.id) || w.ico > 0;
            list.push(MechanizableWingInfo {
                id: w.id,
                name: w.name.clone(),
                is_fin: w.fin >= 1,
                span_min: s_min,
                span_max: s_max,
                mean_chord,
                has_fuselage_coupling: coupled,
            });
        }
    }
    list
}

/// Pick the primary main wing ID (largest planform area among non-fin `IT=2` surfaces).
pub fn default_main_wing_id(wings: &[MechanizableWingInfo]) -> Option<i32> {
    wings
        .iter()
        .filter(|w| !w.is_fin)
        .max_by(|a, b| {
            let area_a = (a.span_max - a.span_min).abs() * a.mean_chord.abs();
            let area_b = (b.span_max - b.span_min).abs() * b.mean_chord.abs();
            area_a
                .partial_cmp(&area_b)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .or_else(|| wings.first())
        .map(|w| w.id)
}

/// Cut a spanwise control-surface bay out of `base` and apply the requested aerodynamic deflection,
/// returning a valid `PansymInput` ready for `build_aircraft_mesh`, `solve_all_regimes`, or `.in` export.
pub fn apply_mechanization(
    base: &PansymInput,
    cfg: &ControlSurfaceConfig,
) -> Result<PansymInput, String> {
    let target_idx = base
        .elements
        .iter()
        .position(|e| {
            matches!(e, ElementSpec::Wing(w) if w.id == cfg.target_wing_id && w.sections.len() >= 2)
        })
        .ok_or_else(|| {
            format!(
                "Target wing element #{} not found in model (or has fewer than 2 spanwise sections).",
                cfg.target_wing_id
            )
        })?;

    let host_wing = match base.elements.get(target_idx) {
        Some(ElementSpec::Wing(w)) => w.clone(),
        _ => return Err("Selected target element is not a wing surface.".to_string()),
    };

    if base.airfoils.is_empty() {
        return Err("Model contains no IT=0 airfoil profiles.".to_string());
    }

    let mut out = base.clone();

    // Freeze clean full-aircraft reference dimensions (Sk, Bk, Lk) when chR > 0 or when
    // switching symmetry mode so aerodynamic coefficients remain normalized consistently.
    if out.config.ref_dims_mode > 0
        || cfg.kind == ControlDeviceKind::DifferentialAileron
        || host_wing.fin >= 1
    {
        let base_mesh = build_aircraft_mesh(base);
        let full_sk = if base_mesh.symmetry > 0 {
            base_mesh.ref_dims.ref_area * 2.0
        } else {
            base_mesh.ref_dims.ref_area
        };
        if full_sk > 1.0e-9 {
            out.ref_dims.ref_area = full_sk;
        }
        if base_mesh.ref_dims.ref_span > 1.0e-9 {
            out.ref_dims.ref_span = base_mesh.ref_dims.ref_span;
        }
        if base_mesh.ref_dims.ref_chord > 1.0e-9 {
            out.ref_dims.ref_chord = base_mesh.ref_dims.ref_chord;
        }
        if out.config.ref_dims_mode > 0 {
            out.config.ref_dims_mode = -1;
        }
    }

    // Normalize and clamp spanwise cut interval [s0, s1] in [0, 1]
    let raw_s0 = (cfg.span_start_pct / 100.0).clamp(0.0, 0.96);
    let raw_s1 = (cfg.span_end_pct / 100.0).clamp(0.04, 1.0);
    let (mut s0, mut s1) = if raw_s0 <= raw_s1 {
        (raw_s0, raw_s1)
    } else {
        (raw_s1, raw_s0)
    };
    if s1 - s0 < 0.04 {
        s1 = (s0 + 0.04).min(1.0);
        s0 = (s1 - 0.04).max(0.0);
    }

    // Protect wing-fuselage ICO junction cutout if host wing is coupled to a fuselage body
    let coupled_to_fuselage = is_wing_coupled_to_fuselage(base, host_wing.id) || host_wing.ico > 0;
    if coupled_to_fuselage
        && (cfg.kind == ControlDeviceKind::SingleSlottedFlap
            || cfg.kind == ControlDeviceKind::DifferentialAileron)
    {
        let min_safe_s0 = estimate_fuselage_junction_span_fraction(base, &host_wing).max(0.08);
        if s0 < min_safe_s0 && min_safe_s0 + 0.05 < s1 {
            s0 = min_safe_s0;
        }
    }

    let cf_c = (cfg.chord_pct / 100.0).clamp(0.08, 0.48);
    let defl_deg = cfg.deflection_deg.clamp(-45.0, 55.0);
    let gap_frac = (cfg.slot_gap_pct / 100.0).clamp(0.004, 0.08);
    let overlap_frac = (cfg.slot_overlap_pct / 100.0).clamp(-0.04, 0.06);

    let mut next_elem_id = max_element_id(&out) + 1;
    let mut next_airfoil_id = max_airfoil_id(&out) + 1;

    let mut replacement_elements: Vec<ElementSpec> = Vec::new();
    let has_inboard = s0 > 1.0e-3;
    let has_outboard = s1 < 1.0 - 1.0e-3;

    // 1. Optional Inboard Clean Wing Bay [0.0 .. s0] (preserves host_wing.id & ICO junction)
    if has_inboard {
        let mut inb = extract_wing_subspan(
            &host_wing,
            0.0,
            s0,
            &mut out.airfoils,
            &mut next_airfoil_id,
            2,
        )?;
        inb.id = host_wing.id;
        inb.name = format!("{} (Inboard)", base_wing_title(&host_wing.name));
        inb.ico = host_wing.ico;
        inb.ncoe = host_wing.ncoe;
        // Suppress outboard tip wake on internal seam
        if inb.ibo == 2 {
            inb.ibo = 0;
        } else if inb.ibo == 3 {
            inb.ibo = 1;
        }
        replacement_elements.push(ElementSpec::Wing(inb));
    }

    // Extract clean active bay [s0 .. s1]
    let mut active_bay = extract_wing_subspan(
        &host_wing,
        s0,
        s1,
        &mut out.airfoils,
        &mut next_airfoil_id,
        3,
    )?;
    if has_inboard {
        active_bay.id = next_elem_id;
        next_elem_id += 1;
        active_bay.ico = 0;
        active_bay.ncoe = [0, 0, 0];
    } else {
        active_bay.id = host_wing.id;
        active_bay.ico = host_wing.ico;
        active_bay.ncoe = host_wing.ncoe;
    }
    if has_inboard && has_outboard {
        active_bay.ibo = 0;
    } else if has_inboard && active_bay.ibo == 3 {
        active_bay.ibo = 2;
    } else if has_outboard && active_bay.ibo == 3 {
        active_bay.ibo = 1;
    }

    // 2. Apply selected control-surface geometry transformation to active_bay
    match cfg.kind {
        ControlDeviceKind::PlainFlap => {
            if host_wing.fin >= 1 && out.config.symmetry > 0 && defl_deg.abs() > 1.0e-4 {
                // Vertical fin rudder deflection breaks Z=0 mirror symmetry -> enable full 3D yaw/roll
                out.config.symmetry = 0;
            }
            apply_hinged_deflection_to_bay(
                &mut active_bay,
                &mut out.airfoils,
                &mut next_airfoil_id,
                HingeEdge::Trailing,
                cf_c,
                defl_deg,
                &format!(
                    "{} ({} {:+.1} deg)",
                    base_wing_title(&host_wing.name),
                    if host_wing.fin >= 1 { "Rudder" } else { "Plain Flap" },
                    defl_deg
                ),
            )?;
            replacement_elements.push(ElementSpec::Wing(active_bay));
        }

        ControlDeviceKind::LeadingEdgeDroop => {
            apply_hinged_deflection_to_bay(
                &mut active_bay,
                &mut out.airfoils,
                &mut next_airfoil_id,
                HingeEdge::Leading,
                cf_c,
                defl_deg,
                &format!(
                    "{} (LE Droop {:+.1} deg)",
                    base_wing_title(&host_wing.name),
                    defl_deg
                ),
            )?;
            replacement_elements.push(ElementSpec::Wing(active_bay));
        }

        ControlDeviceKind::SingleSlottedFlap => {
            let clean_flap_source = active_bay.clone();
            apply_slotted_shroud_to_bay(
                &mut active_bay,
                &mut out.airfoils,
                &mut next_airfoil_id,
                cf_c,
                overlap_frac,
                &format!("{} (Shroud Cove)", base_wing_title(&host_wing.name)),
            )?;
            let flap_elem_id = next_elem_id;
            next_elem_id += 1;
            let slotted_flap = build_slotted_flap_element(
                &clean_flap_source,
                flap_elem_id,
                &mut out.airfoils,
                &mut next_airfoil_id,
                cf_c,
                defl_deg,
                gap_frac,
                &format!(
                    "{} (Slotted Flap {:+.1} deg)",
                    base_wing_title(&host_wing.name),
                    defl_deg
                ),
            )?;
            replacement_elements.push(ElementSpec::Wing(active_bay));
            replacement_elements.push(ElementSpec::Wing(slotted_flap));
        }

        ControlDeviceKind::DifferentialAileron => {
            if out.config.symmetry > 0 {
                out.config.symmetry = 0;
            }
            let mut starboard = active_bay.clone();
            starboard.fin = 1;
            apply_hinged_deflection_to_bay(
                &mut starboard,
                &mut out.airfoils,
                &mut next_airfoil_id,
                HingeEdge::Trailing,
                cf_c,
                defl_deg,
                &format!(
                    "{} (Right Aileron {:+.1} deg)",
                    base_wing_title(&host_wing.name),
                    defl_deg
                ),
            )?;
            replacement_elements.push(ElementSpec::Wing(starboard));

            // Build mirrored port (-Z) aileron with opposite deflection (-defl_deg)
            if host_wing.fin < 1 {
                let mut port = mirror_wing_bay_to_port(&active_bay, next_elem_id);
                next_elem_id += 1;
                port.fin = 1;
                apply_hinged_deflection_to_bay(
                    &mut port,
                    &mut out.airfoils,
                    &mut next_airfoil_id,
                    HingeEdge::Trailing,
                    cf_c,
                    -defl_deg,
                    &format!(
                        "{} (Left Aileron {:+.1} deg)",
                        base_wing_title(&host_wing.name),
                        -defl_deg
                    ),
                )?;
                replacement_elements.push(ElementSpec::Wing(port));
            }
        }
    }

    // 3. Optional Outboard Clean Wing Bay [s1 .. 1.0]
    if has_outboard {
        let mut outb = extract_wing_subspan(
            &host_wing,
            s1,
            1.0,
            &mut out.airfoils,
            &mut next_airfoil_id,
            2,
        )?;
        outb.id = next_elem_id;
        outb.name = format!("{} (Outboard)", base_wing_title(&host_wing.name));
        outb.ico = 0;
        outb.ncoe = [0, 0, 0];
        if outb.ibo == 1 {
            outb.ibo = 0;
        } else if outb.ibo == 3 {
            outb.ibo = 2;
        }
        replacement_elements.push(ElementSpec::Wing(outb));
    }

    // Splice replacement wing elements in place of target_idx
    out.elements
        .splice(target_idx..=target_idx, replacement_elements);

    Ok(out)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum HingeEdge {
    Trailing,
    Leading,
}

fn base_wing_title(raw: &str) -> &str {
    let trimmed = raw.trim().trim_start_matches('#').trim();
    if trimmed.is_empty() {
        "Wing"
    } else {
        trimmed
    }
}

fn max_element_id(input: &PansymInput) -> i32 {
    input
        .elements
        .iter()
        .map(|e| match e {
            ElementSpec::Wing(w) => w.id.abs(),
            ElementSpec::Fuselage(f) => f.id.abs(),
            ElementSpec::Nacelle(n) => n.id.abs(),
            ElementSpec::Jet(j) => j.id.abs(),
        })
        .max()
        .unwrap_or(1)
}

fn max_airfoil_id(input: &PansymInput) -> i32 {
    input
        .airfoils
        .iter()
        .map(|a| a.id.abs())
        .max()
        .unwrap_or(1)
}

fn is_wing_coupled_to_fuselage(input: &PansymInput, wing_id: i32) -> bool {
    input.elements.iter().any(|e| match e {
        ElementSpec::Fuselage(f) if f.ico > 0 => f
            .ncoe
            .iter()
            .take(f.ico.min(3) as usize)
            .any(|&id| id.abs() == wing_id.abs()),
        _ => false,
    })
}

fn estimate_fuselage_junction_span_fraction(input: &PansymInput, wing: &WingElement) -> f64 {
    let (z_min, z_max) = wing_span_bounds(wing);
    let span = (z_max - z_min).abs();
    if span < 1.0e-6 {
        return 0.08;
    }
    let mut max_fus_z = 0.0_f64;
    for el in &input.elements {
        if let ElementSpec::Fuselage(f) = el {
            let sy = f.scale.map(|s| if s.z.abs() > 1e-5 { s.z.abs() } else { 1.0 }).unwrap_or(1.0);
            let dz_off = f.transform.map(|t| t.offset.z).unwrap_or(0.0);
            for ring in &f.sections {
                for pt in ring {
                    max_fus_z = max_fus_z.max((pt.z * sy + dz_off).abs());
                }
            }
        }
    }
    if max_fus_z <= z_min {
        0.08
    } else {
        (((max_fus_z - z_min) / span) + 0.03).clamp(0.08, 0.35)
    }
}

fn wing_span_bounds(w: &WingElement) -> (f64, f64) {
    let Some(first) = w.sections.first() else {
        return (0.0, 1.0);
    };
    let Some(last) = w.sections.last() else {
        return (0.0, 1.0);
    };
    let dz = (last.le.z - first.le.z).abs();
    let dy = (last.le.y - first.le.y).abs();
    if dz >= dy {
        (first.le.z.min(last.le.z), first.le.z.max(last.le.z))
    } else {
        (first.le.y.min(last.le.y), first.le.y.max(last.le.y))
    }
}

/// Compute normalized monotonic spanwise station `u in [0, 1]` for each defining section of `w`.
fn compute_section_span_params(w: &WingElement) -> Vec<f64> {
    let ns = w.sections.len();
    if ns == 0 {
        return Vec::new();
    }
    if ns == 1 {
        return vec![0.0];
    }
    let z0 = w.sections[0].le.z;
    let z1 = w.sections[ns - 1].le.z;
    let dz_total = z1 - z0;

    let z_monotonic = dz_total.abs() > 1.0e-5
        && w.sections.windows(2).all(|pair| {
            if dz_total > 0.0 {
                pair[1].le.z >= pair[0].le.z - 1.0e-6
            } else {
                pair[1].le.z <= pair[0].le.z + 1.0e-6
            }
        });

    if z_monotonic {
        w.sections
            .iter()
            .map(|s| ((s.le.z - z0) / dz_total).clamp(0.0, 1.0))
            .collect()
    } else {
        let mut cum = Vec::with_capacity(ns);
        cum.push(0.0);
        let mut total = 0.0;
        for pair in w.sections.windows(2) {
            total += pair[1].le.sub(pair[0].le).norm().max(1.0e-6);
            cum.push(total);
        }
        let denom = total.max(1.0e-9);
        cum.into_iter().map(|v| (v / denom).clamp(0.0, 1.0)).collect()
    }
}

/// Extract a spanwise sub-wing covering `[u_a, u_b]` in `[0, 1]`, interpolating end sections
/// (including blended airfoils when root and tip airfoils differ) and remapping `span_fractions`.
fn extract_wing_subspan(
    w: &WingElement,
    u_a: f64,
    u_b: f64,
    airfoils: &mut Vec<AirfoilProfile>,
    next_airfoil_id: &mut i32,
    min_strips: usize,
) -> Result<WingElement, String> {
    let u_secs = compute_section_span_params(w);
    let mut new_sections = Vec::new();

    new_sections.push(eval_wing_section_at(
        w,
        &u_secs,
        u_a,
        airfoils,
        next_airfoil_id,
    )?);
    for (sec, &u) in w.sections.iter().zip(u_secs.iter()) {
        if u > u_a + 1.0e-4 && u < u_b - 1.0e-4 {
            new_sections.push(sec.clone());
        }
    }
    new_sections.push(eval_wing_section_at(
        w,
        &u_secs,
        u_b,
        airfoils,
        next_airfoil_id,
    )?);

    let du = (u_b - u_a).max(1.0e-4);
    let span_fractions = if let Some(ref orig_fracs) = w.span_fractions {
        let mut mapped = Vec::new();
        mapped.push(0.0);
        for &f in orig_fracs {
            if f > u_a + 1.0e-4 && f < u_b - 1.0e-4 {
                mapped.push(((f - u_a) / du).clamp(0.0, 1.0));
            }
        }
        mapped.push(1.0);
        if mapped.len() < min_strips + 1 {
            Some(uniform_fractions(min_strips.max(2)))
        } else {
            Some(mapped)
        }
    } else if new_sections.len() <= 2 {
        let auto_strips = ((8.0 * du).round() as usize).max(min_strips).clamp(2, 10);
        Some(uniform_fractions(auto_strips))
    } else {
        None
    };

    let mut sub = w.clone();
    sub.sections = new_sections;
    sub.span_fractions = span_fractions;
    Ok(sub)
}

fn uniform_fractions(n_strips: usize) -> Vec<f64> {
    let n = n_strips.max(1);
    (0..=n).map(|i| (i as f64) / (n as f64)).collect()
}

fn eval_wing_section_at(
    w: &WingElement,
    u_secs: &[f64],
    u_q: f64,
    airfoils: &mut Vec<AirfoilProfile>,
    next_airfoil_id: &mut i32,
) -> Result<WingSectionDef, String> {
    let n = w.sections.len();
    if n == 0 {
        return Err(format!("Wing element #{} has no sections.", w.id));
    }
    for (sec, &u) in w.sections.iter().zip(u_secs.iter()) {
        if (u - u_q).abs() <= 1.0e-5 {
            return Ok(sec.clone());
        }
    }
    let mut k = 0usize;
    while k + 1 < n.saturating_sub(1) && u_q > u_secs[k + 1] {
        k += 1;
    }
    let s0 = &w.sections[k];
    let s1 = &w.sections[(k + 1).min(n - 1)];
    let denom = (u_secs[(k + 1).min(n - 1)] - u_secs[k]).max(1.0e-9);
    let t = ((u_q - u_secs[k]) / denom).clamp(0.0, 1.0);

    let airfoil_id = if s0.airfoil_id.abs() == s1.airfoil_id.abs() {
        s0.airfoil_id
    } else {
        let sign = if s0.airfoil_id < 0 || s1.airfoil_id < 0 {
            -1
        } else {
            1
        };
        let blended_id = *next_airfoil_id;
        *next_airfoil_id += 1;
        let blended = blend_airfoil_profiles(
            airfoils,
            s0.airfoil_id.abs(),
            s1.airfoil_id.abs(),
            t,
            blended_id,
        )?;
        airfoils.push(blended);
        sign * blended_id
    };

    let lerp_v = |a: Vec3, b: Vec3| a.add(b.sub(a).scale(t));
    let chord = s0.chord + (s1.chord - s0.chord) * t;
    // Ruled-surface chord-weighted twist preserves exact 3D trailing-edge Y(Z) across span cuts
    // on tapered + twisted wings (`Y_te = Y_le - Ch * sin(Fi)` is linear in Z!).
    let sin_tw = ((1.0 - t) * s0.chord * s0.twist_deg.to_radians().sin()
        + t * s1.chord * s1.twist_deg.to_radians().sin())
        / chord.max(1.0e-9);
    let twist_deg = sin_tw.clamp(-1.0, 1.0).asin().to_degrees();

    Ok(WingSectionDef {
        airfoil_id,
        le: lerp_v(s0.le, s1.le),
        te: lerp_v(s0.te, s1.te),
        chord,
        twist_deg,
    })
}

/// Mirror a starboard (`+Z`) wing bay onto port (`-Z`) with reversed tip-to-root section order
/// so `dz > 0` and outward panel normal orientation are preserved identically to `mirror_mesh_across_z0`.
fn mirror_wing_bay_to_port(src: &WingElement, new_id: i32) -> WingElement {
    let mut port = src.clone();
    port.id = new_id;
    port.ico = 0;
    port.ncoe = [0, 0, 0];
    port.ibo = match src.ibo {
        1 => 2,
        2 => 1,
        other => other,
    };

    port.sections = src
        .sections
        .iter()
        .rev()
        .map(|s| WingSectionDef {
            airfoil_id: s.airfoil_id,
            le: Vec3::new(s.le.x, s.le.y, -s.le.z),
            te: Vec3::new(s.te.x, s.te.y, -s.te.z),
            chord: s.chord,
            twist_deg: s.twist_deg,
        })
        .collect();

    if let Some(ref fracs) = src.span_fractions {
        let mut rev: Vec<f64> = fracs
            .iter()
            .rev()
            .map(|&f| (1.0 - f).clamp(0.0, 1.0))
            .collect();
        if let Some(first) = rev.first_mut() {
            *first = 0.0;
        }
        if let Some(last) = rev.last_mut() {
            *last = 1.0;
        }
        port.span_fractions = Some(rev);
    }

    if let Some(tf) = src.transform {
        port.transform = Some(RigidTransform {
            offset: Vec3::new(tf.offset.x, tf.offset.y, -tf.offset.z),
            pivot: Vec3::new(tf.pivot.x, tf.pivot.y, -tf.pivot.z),
            angles_deg: Vec3::new(-tf.angles_deg.x, -tf.angles_deg.y, tf.angles_deg.z),
        });
    }

    port
}

fn lookup_airfoil_clone(airfoils: &[AirfoilProfile], id: i32) -> Result<AirfoilProfile, String> {
    let target = id.abs();
    airfoils
        .iter()
        .find(|a| a.id == target)
        .cloned()
        .ok_or_else(|| format!("Referenced airfoil profile NP={target} not found in .in model."))
}

/// Evaluate `(y_upper(t), y_lower(t))` on `af` across chord stations `ts` in `[0, 1]`
/// using `Pansym98`'s exact angle-parameterized cubic spline (`resample_airfoil_contour`).
fn sample_airfoil_grid_cubic(af: &AirfoilProfile, ts: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let n = ts.len();
    if n < 2 || af.x.len() < 3 {
        return (vec![0.0; n], vec![0.0; n]);
    }
    let (_rx, ry) = resample_airfoil_contour(&af.x, &af.y, ts);
    if ry.len() != 2 * n - 1 {
        return (vec![0.0; n], vec![0.0; n]);
    }
    let mut yu = Vec::with_capacity(n);
    let mut yl = Vec::with_capacity(n);
    for i in 0..n {
        yl.push(ry[n - 1 - i]);
        if i == 0 {
            yu.push(ry[n - 1]);
        } else {
            yu.push(ry[n - 1 + i]);
        }
    }
    (yu, yl)
}

/// Evaluate `(y_upper(x), y_lower(x))` on an existing `AirfoilProfile` at chord fraction `xq in [0, 1]`.
fn sample_airfoil_upper_lower(af: &AirfoilProfile, xq: f64) -> (f64, f64) {
    let x = xq.clamp(0.0, 1.0);
    if x <= 1.0e-7 {
        let (yu, yl) = sample_airfoil_grid_cubic(af, &[0.0, 1.0]);
        return (yu[0], yl[0]);
    }
    if x >= 1.0 - 1.0e-7 {
        let (yu, yl) = sample_airfoil_grid_cubic(af, &[0.0, 1.0]);
        return (yu[1], yl[1]);
    }
    let (yu, yl) = sample_airfoil_grid_cubic(af, &[0.0, x, 1.0]);
    (yu[1], yl[1])
}

fn cosine_grid(n: usize) -> Vec<f64> {
    let cnt = n.max(5);
    let denom = (cnt - 1) as f64;
    (0..cnt)
        .map(|i| 0.5 * (1.0 - ((i as f64) * std::f64::consts::PI / denom).cos()))
        .collect()
}

fn pack_contour_profile(
    id: i32,
    name: String,
    xs: &[f64],
    yu: &[f64],
    yl: &[f64],
) -> AirfoilProfile {
    let n = xs.len();
    let mut cx = Vec::with_capacity(2 * n.saturating_sub(1) + 1);
    let mut cy = Vec::with_capacity(2 * n.saturating_sub(1) + 1);
    for k in 0..n {
        cx.push(xs[n - 1 - k]);
        cy.push(yl[n - 1 - k]);
    }
    for k in 1..n {
        cx.push(xs[k]);
        cy.push(yu[k]);
    }
    AirfoilProfile {
        id,
        name,
        x: cx,
        y: cy,
        le_index: n.saturating_sub(1),
    }
}

fn blend_airfoil_profiles(
    airfoils: &[AirfoilProfile],
    id_a: i32,
    id_b: i32,
    t: f64,
    new_id: i32,
) -> Result<AirfoilProfile, String> {
    let a = lookup_airfoil_clone(airfoils, id_a)?;
    let b = lookup_airfoil_clone(airfoils, id_b)?;
    let ts = cosine_grid(41);
    let (yua, yla) = sample_airfoil_grid_cubic(&a, &ts);
    let (yub, ylb) = sample_airfoil_grid_cubic(&b, &ts);
    let yu: Vec<f64> = yua
        .iter()
        .zip(&yub)
        .map(|(&ua, &ub)| ua + (ub - ua) * t)
        .collect();
    let yl: Vec<f64> = yla
        .iter()
        .zip(&ylb)
        .map(|(&la, &lb)| la + (lb - la) * t)
        .collect();
    Ok(pack_contour_profile(
        new_id,
        format!("Blended Airfoil #{id_a}/#{id_b}"),
        &ts,
        &yu,
        &yl,
    ))
}

/// Build a strictly monotonic, non-self-intersecting hinged airfoil contour and return
/// `(profile, x_min_shift, x_proj_span)` so 3D wing sections align seamlessly with adjacent clean bays.
fn build_hinged_airfoil(
    src: &AirfoilProfile,
    new_id: i32,
    edge: HingeEdge,
    cf_c: f64,
    defl_deg: f64,
) -> (AirfoilProfile, f64, f64) {
    let ts = cosine_grid(49);
    let (src_yu, src_yl) = sample_airfoil_grid_cubic(src, &ts);
    let delta = defl_deg.to_radians();
    let (sd, cd) = delta.sin_cos();

    let mut xc_vec = Vec::with_capacity(ts.len());
    let mut yu_vec = Vec::with_capacity(ts.len());
    let mut yl_vec = Vec::with_capacity(ts.len());

    match edge {
        HingeEdge::Trailing => {
            let x_h = (1.0 - cf_c).clamp(0.45, 0.94);
            let (uh, lh) = sample_airfoil_upper_lower(src, x_h);
            let yc_h = 0.5 * (uh + lh);
            let blend_w = 0.025_f64;

            for (idx, &t) in ts.iter().enumerate() {
                let u = src_yu[idx];
                let l = src_yl[idx];
                let yc = 0.5 * (u + l);
                let yt = 0.5 * (u - l).max(0.0);
                if t <= x_h {
                    xc_vec.push(t);
                    yu_vec.push(yc + yt);
                    yl_vec.push(yc - yt);
                } else {
                    let s = t - x_h;
                    // Smooth knuckle transition over first 2.5% chord aft of hinge
                    let w = (s / blend_w).clamp(0.0, 1.0);
                    let smooth = w * w * (3.0 - 2.0 * w);
                    let eff_ang = delta * smooth;
                    let (se, ce) = eff_ang.sin_cos();
                    let x_def = x_h + s * ce;
                    let yc_def = yc_h + (yc - yc_h) * ce - s * se;
                    xc_vec.push(x_def);
                    yu_vec.push(yc_def + yt);
                    yl_vec.push(yc_def - yt);
                }
            }
        }
        HingeEdge::Leading => {
            let x_h = cf_c.clamp(0.08, 0.40);
            let (uh, lh) = sample_airfoil_upper_lower(src, x_h);
            let yc_h = 0.5 * (uh + lh);
            let blend_w = 0.025_f64;

            for (idx, &t) in ts.iter().enumerate() {
                let u = src_yu[idx];
                let l = src_yl[idx];
                let yc = 0.5 * (u + l);
                let yt = 0.5 * (u - l).max(0.0);
                if t >= x_h {
                    xc_vec.push(t);
                    yu_vec.push(yc + yt);
                    yl_vec.push(yc - yt);
                } else {
                    let s = x_h - t;
                    let w = (s / blend_w).clamp(0.0, 1.0);
                    let smooth = w * w * (3.0 - 2.0 * w);
                    let eff_ang = delta * smooth;
                    let (se, ce) = eff_ang.sin_cos();
                    let x_def = x_h - s * ce;
                    let yc_def = yc_h + (yc - yc_h) * ce - s * se;
                    xc_vec.push(x_def);
                    yu_vec.push(yc_def + yt);
                    yl_vec.push(yc_def - yt);
                }
            }
            let _ = (sd, cd);
        }
    }

    let x_min = xc_vec.first().copied().unwrap_or(0.0);
    let x_max = xc_vec.last().copied().unwrap_or(1.0);
    let span_x = (x_max - x_min).max(1.0e-6);

    let xs_norm: Vec<f64> = xc_vec
        .iter()
        .map(|&v| ((v - x_min) / span_x).clamp(0.0, 1.0))
        .collect();
    let yu_norm: Vec<f64> = yu_vec.iter().map(|&v| v / span_x).collect();
    let yl_norm: Vec<f64> = yl_vec.iter().map(|&v| v / span_x).collect();

    let tag = match edge {
        HingeEdge::Trailing => "Flap",
        HingeEdge::Leading => "LEDroop",
    };
    let prof = pack_contour_profile(
        new_id,
        format!("{} ({tag} {defl_deg:+.1} deg)", src.name.trim()),
        &xs_norm,
        &yu_norm,
        &yl_norm,
    );
    (prof, x_min, span_x)
}

fn apply_hinged_deflection_to_bay(
    bay: &mut WingElement,
    airfoils: &mut Vec<AirfoilProfile>,
    next_airfoil_id: &mut i32,
    edge: HingeEdge,
    cf_c: f64,
    defl_deg: f64,
    new_title: &str,
) -> Result<(), String> {
    bay.name = new_title.to_string();
    if defl_deg.abs() < 1.0e-5 {
        return Ok(());
    }
    let mut cache: Vec<(i32, i32, f64, f64)> = Vec::new();

    for sec in &mut bay.sections {
        let sign = if sec.airfoil_id < 0 { -1 } else { 1 };
        let base_id = sec.airfoil_id.abs();
        let (mapped_id, x_min, span_x) =
            if let Some(&(_, mid, xm, sx)) = cache.iter().find(|&&(bid, _, _, _)| bid == base_id) {
                (mid, xm, sx)
            } else {
                let src = lookup_airfoil_clone(airfoils, base_id)?;
                let new_id = *next_airfoil_id;
                *next_airfoil_id += 1;
                let (prof, xm, sx) = build_hinged_airfoil(&src, new_id, edge, cf_c, defl_deg);
                airfoils.push(prof);
                cache.push((base_id, new_id, xm, sx));
                (new_id, xm, sx)
            };

        sec.airfoil_id = sign * mapped_id;
        let orig_chord = sec.chord.max(1.0e-6);
        if bay.ib.abs() == 1 {
            let chord_vec = sec.te.sub(sec.le);
            sec.le = sec.le.add(chord_vec.scale(x_min));
            sec.te = sec.le.add(chord_vec.scale(span_x));
            sec.chord = orig_chord * span_x;
        } else {
            let tw = -sec.twist_deg.to_radians();
            sec.le.x += x_min * orig_chord * tw.cos();
            sec.le.y += x_min * orig_chord * tw.sin();
            sec.chord = orig_chord * span_x;
            sec.te = Vec3::new(sec.le.x + sec.chord, sec.le.y, sec.le.z);
        }
    }
    Ok(())
}

/// Build a cove-trimmed main-wing shroud profile for `SingleSlottedFlap` (`0 .. shroud_ratio`).
fn build_slotted_shroud_airfoil(
    src: &AirfoilProfile,
    new_id: i32,
    cf_c: f64,
    overlap_frac: f64,
) -> (AirfoilProfile, f64, f64) {
    let shroud_ratio = (1.0 - cf_c + overlap_frac).clamp(0.48, 0.94);
    let cove_start = (1.0 - cf_c - 0.04).clamp(0.35, shroud_ratio - 0.03);
    let ts = cosine_grid(45);

    let (u_tip, l_tip) = sample_airfoil_upper_lower(src, shroud_ratio);
    let mut xs_norm = Vec::with_capacity(ts.len());
    let mut yu_norm = Vec::with_capacity(ts.len());
    let mut yl_norm = Vec::with_capacity(ts.len());

    for &u_grid in &ts {
        let x_phys = u_grid * shroud_ratio;
        let (yu, yl) = sample_airfoil_upper_lower(src, x_phys);
        let yl_cove = if x_phys <= cove_start {
            yl
        } else {
            // Smooth high-lift lower-surface cove carving meeting upper shroud lip at x = shroud_ratio
            let s = ((x_phys - cove_start) / (shroud_ratio - cove_start).max(1.0e-6)).clamp(0.0, 1.0);
            let arch = 4.0 * s * (1.0 - s) * 0.28 * (yu - yl).max(0.0);
            let target_lip = u_tip - 0.0025;
            let base_line = yl + s * s * (target_lip - yl);
            (base_line + arch).min(yu - 0.002 * (1.0 - 0.8 * s))
        };
        let _ = l_tip;
        xs_norm.push(u_grid);
        yu_norm.push(yu / shroud_ratio);
        yl_norm.push(yl_cove / shroud_ratio);
    }

    let lip_y = u_tip;
    let prof = pack_contour_profile(
        new_id,
        format!("{} (Slotted Shroud)", src.name.trim()),
        &xs_norm,
        &yu_norm,
        &yl_norm,
    );
    (prof, shroud_ratio, lip_y)
}

fn apply_slotted_shroud_to_bay(
    bay: &mut WingElement,
    airfoils: &mut Vec<AirfoilProfile>,
    next_airfoil_id: &mut i32,
    cf_c: f64,
    overlap_frac: f64,
    new_title: &str,
) -> Result<(), String> {
    bay.name = new_title.to_string();
    let mut cache: Vec<(i32, i32, f64)> = Vec::new();

    for sec in &mut bay.sections {
        let sign = if sec.airfoil_id < 0 { -1 } else { 1 };
        let base_id = sec.airfoil_id.abs();
        let (mapped_id, shroud_ratio) =
            if let Some(&(_, mid, sr)) = cache.iter().find(|&&(bid, _, _)| bid == base_id) {
                (mid, sr)
            } else {
                let src = lookup_airfoil_clone(airfoils, base_id)?;
                let new_id = *next_airfoil_id;
                *next_airfoil_id += 1;
                let (prof, sr, _lip_y) =
                    build_slotted_shroud_airfoil(&src, new_id, cf_c, overlap_frac);
                airfoils.push(prof);
                cache.push((base_id, new_id, sr));
                (new_id, sr)
            };

        sec.airfoil_id = sign * mapped_id;
        if bay.ib.abs() == 1 {
            let chord_vec = sec.te.sub(sec.le);
            sec.te = sec.le.add(chord_vec.scale(shroud_ratio));
            sec.chord *= shroud_ratio;
        } else {
            sec.chord *= shroud_ratio;
            sec.te = Vec3::new(sec.le.x + sec.chord, sec.le.y, sec.le.z);
        }
    }
    Ok(())
}

/// Generate a clean 4-digit cambered NACA airfoil (`m_camber`, `p_pos`, `t_thick`) for slotted flaps or fallbacks.
fn default_naca_airfoil(id: i32, m_camber: f64, p_pos: f64, t_thick: f64) -> AirfoilProfile {
    let ts = cosine_grid(41);
    let mut yu = Vec::with_capacity(ts.len());
    let mut yl = Vec::with_capacity(ts.len());

    for &x in &ts {
        let yt = 5.0
            * t_thick
            * (0.2969 * x.sqrt() - 0.1260 * x - 0.3516 * x * x + 0.2843 * x.powi(3)
                - 0.1036 * x.powi(4));
        let yc = if x < p_pos && p_pos > 1.0e-6 {
            (m_camber / (p_pos * p_pos)) * (2.0 * p_pos * x - x * x)
        } else if p_pos < 1.0 - 1.0e-6 {
            (m_camber / ((1.0 - p_pos) * (1.0 - p_pos)))
                * ((1.0 - 2.0 * p_pos) + 2.0 * p_pos * x - x * x)
        } else {
            0.0
        };
        yu.push(yc + yt);
        yl.push(yc - yt);
    }

    pack_contour_profile(
        id,
        "Slotted Flap Airfoil (NACA 4412)".to_string(),
        &ts,
        &yu,
        &yl,
    )
}

#[allow(clippy::too_many_arguments)]
fn build_slotted_flap_element(
    clean_bay: &WingElement,
    flap_elem_id: i32,
    airfoils: &mut Vec<AirfoilProfile>,
    next_airfoil_id: &mut i32,
    cf_c: f64,
    defl_deg: f64,
    gap_frac: f64,
    flap_title: &str,
) -> Result<WingElement, String> {
    let flap_af_id = *next_airfoil_id;
    *next_airfoil_id += 1;
    airfoils.push(default_naca_airfoil(flap_af_id, 0.035, 0.35, 0.12));

    // Estimate local section normal direction (perpendicular to span line in YZ plane)
    let (normal_y, normal_z) = if clean_bay.sections.len() >= 2 {
        let p0 = clean_bay.sections[0].le;
        let p1 = clean_bay.sections[clean_bay.sections.len() - 1].le;
        let dy = p1.y - p0.y;
        let dz = p1.z - p0.z;
        let len = (dy * dy + dz * dz).sqrt();
        if len > 1.0e-6 {
            (dz / len, -dy / len)
        } else {
            (1.0, 0.0)
        }
    } else {
        (1.0, 0.0)
    };

    let x_slot_station = (1.0 - cf_c).clamp(0.45, 0.92);
    let mut flap_sections = Vec::with_capacity(clean_bay.sections.len());

    for sec in &clean_bay.sections {
        let sign = if sec.airfoil_id < 0 { -1 } else { 1 };
        let host_af = lookup_airfoil_clone(airfoils, sec.airfoil_id.abs())?;
        let (u_shroud, _l_shroud) = sample_airfoil_upper_lower(&host_af, x_slot_station);

        let orig_chord = sec.chord.max(1.0e-6);
        let flap_chord = (cf_c * orig_chord).max(1.0e-4);

        let (base_twist, chord_dir_x, chord_dir_z) = if clean_bay.ib.abs() == 1 {
            let dx = sec.te.x - sec.le.x;
            let dz = sec.te.z - sec.le.z;
            let len_xz = (dx * dx + dz * dz).sqrt().max(1.0e-6);
            let local_inc = (sec.le.y - sec.te.y).atan2(len_xz).to_degrees();
            (local_inc, dx / len_xz, dz / len_xz)
        } else {
            (sec.twist_deg, 1.0, 0.0)
        };

        let tw_rad = -base_twist.to_radians();
        let along_x = x_slot_station * orig_chord * tw_rad.cos();
        let along_y = x_slot_station * orig_chord * tw_rad.sin();

        // Position flap LE directly below the shroud lip by `gap_frac * orig_chord`
        let vertical_drop = (u_shroud - gap_frac - 0.015 * cf_c) * orig_chord;
        let flap_le = Vec3::new(
            sec.le.x + along_x * chord_dir_x,
            sec.le.y + along_y + vertical_drop * normal_y,
            sec.le.z + along_x * chord_dir_z + vertical_drop * normal_z,
        );

        flap_sections.push(WingSectionDef {
            airfoil_id: sign * flap_af_id,
            le: flap_le,
            te: Vec3::new(flap_le.x + flap_chord, flap_le.y, flap_le.z),
            chord: flap_chord,
            twist_deg: base_twist + defl_deg,
        });
    }

    Ok(WingElement {
        id: flap_elem_id,
        name: flap_title.to_string(),
        ib: 0,
        ime: 1,
        wake_panels: clean_bay.wake_panels.max(1),
        nu_raw: -13,
        chord_stations: Vec::new(),
        sections: flap_sections,
        scale: clean_bay.scale,
        transform: clean_bay.transform,
        span_fractions: clean_bay.span_fractions.clone(),
        ibo: clean_bay.ibo,
        fin: clean_bay.fin,
        ico: 0,
        ncoe: [0, 0, 0],
    })
}

// ============================================================================
// Strict Fixed-Column (`I3` / `F7.0`) `Pansym98` `.in` Deck Serializer
// ============================================================================

/// Format a signed integer into an exact 3-column Fortran `I3` field (`-99..=999`).
/// Rejects out-of-range integers instead of silently clamping.
pub fn fmt_i3(val: i32, field: &str) -> Result<String, String> {
    if !(-99..=999).contains(&val) {
        return Err(format!(
            "Field '{field}' integer value {val} is outside fixed-column I3 range (-99..=999)"
        ));
    }
    Ok(format!("{val:3}"))
}

/// Format a floating-point number into an exact 7-column Fortran `F7.0` field.
/// Rejects `NaN`, `±inf`, and unrepresentable magnitudes instead of silently substituting `0.000`.
pub fn fmt_f7(val: f64, field: &str) -> Result<String, String> {
    if !val.is_finite() {
        return Err(format!(
            "Field '{field}' contains non-finite floating-point value ({val})"
        ));
    }
    if val.abs() >= 1.0e38 {
        return Err(format!(
            "Field '{field}' value {val} exceeds fixed-column F7.0 / single-precision range"
        ));
    }
    if val.abs() < 0.5e-6 {
        return Ok("  0.000".to_string());
    }
    let clean = if val == 0.0 { 0.0 } else { val };

    for prec in (0..=4).rev() {
        let s = if prec == 0 {
            format!("{clean:6.0}.")
        } else {
            format!("{clean:7.prec$}")
        };
        if s.len() == 7 {
            // Avoid collapsing tiny non-zero numbers (e.g. 2e-5) to " 0.0000" if scientific fits
            if clean.abs() < 1.0e-4 && s.trim().trim_matches('-').chars().all(|c| c == '0' || c == '.')
            {
                break;
            }
            return Ok(s);
        }
    }

    let sci = format!("{clean:7.1E}");
    if sci.len() == 7 {
        return Ok(sci);
    }
    let sci0 = format!("{clean:7.0E}");
    if sci0.len() == 7 {
        return Ok(sci0);
    }
    Err(format!(
        "Field '{field}' value {val} cannot be represented in fixed-column F7.0 format"
    ))
}

fn push_i3_row(out: &mut String, field: &str, vals: &[i32]) -> Result<(), String> {
    for &v in vals {
        out.push_str(&fmt_i3(v, field)?);
    }
    out.push('\n');
    Ok(())
}

fn push_f7_vec(out: &mut String, field: &str, vals: &[f64]) -> Result<(), String> {
    if vals.is_empty() {
        out.push('\n');
        return Ok(());
    }
    for chunk in vals.chunks(10) {
        for &v in chunk {
            out.push_str(&fmt_f7(v, field)?);
        }
        out.push('\n');
    }
    Ok(())
}

fn push_rigid_transform(
    out: &mut String,
    comment: &str,
    field: &str,
    tf: &RigidTransform,
) -> Result<(), String> {
    out.push_str(comment);
    out.push('\n');
    push_f7_vec(
        out,
        field,
        &[
            tf.offset.x,
            tf.offset.y,
            tf.offset.z,
            tf.pivot.x,
            tf.pivot.y,
            tf.pivot.z,
            tf.angles_deg.x,
            tf.angles_deg.y,
            tf.angles_deg.z,
        ],
    )
}

/// Serialize a `PansymInput` back into a strict fixed-column `Pansym98` `.in` text deck.
/// Returns `Err` naming the offending field if any integer or float cannot be represented without data loss.
pub fn serialize_input_to_in_str(input: &PansymInput) -> Result<String, String> {
    let mut out = String::with_capacity(8192);

    // 1. Title & top-level 15xI3 RunConfig card
    let raw_title = if input.config.title.trim().is_empty() {
        "KSE Aero Model"
    } else {
        input.config.title.trim_end()
    };
    let clean_title: String = raw_title
        .chars()
        .map(|c| match c {
            '\u{2014}' | '\u{2013}' => '-',
            ch if (' '..='~').contains(&ch) => ch,
            _ => ' ',
        })
        .collect();
    out.push_str(&clean_title);
    out.push('\n');
    out.push_str("suMekRprNchRreGplVreAitRdsGgrFneLlnTprHviS\n");

    let n_regimes = input.regimes.len().max(1);
    let raw_vis = if input.config.side_output_flag {
        -(input.config.viscous_iters.abs())
    } else {
        input.config.viscous_iters.abs()
    };
    let prh_flag = if input.global_transform.is_some() { 1 } else { 0 };
    let ref_mode = input.config.ref_dims_mode;

    push_i3_row(
        &mut out,
        "RunConfig",
        &[
            input.config.symmetry,
            input.config.ground_effect,
            input.config.print_level,
            ref_mode,
            n_regimes as i32,
            input.config.probe_count as i32,
            1, // reA = 1: include human-readable RefDims header line
            input.config.outer_iters,
            input.config.dsg,
            input.config.graphics_mode,
            input.config.nonlinear_wake,
            input.config.streamline_flag,
            prh_flag,
            raw_vis,
            input.config.extra_flag,
        ],
    )?;

    // 2. Reference dimensions row (when chR != 0)
    if ref_mode != 0 {
        out.push_str("<Sk   >< Bk  >< Lk  >< Xc  >< Yc  >< Zc  >< rvr >< dp  >< xend>\n");
        let rd = &input.ref_dims;
        push_f7_vec(
            &mut out,
            "RefDims",
            &[
                rd.ref_area,
                rd.ref_chord,
                rd.ref_span,
                rd.cg.x,
                rd.cg.y,
                rd.cg.z,
                rd.rvr,
                rd.wake_step,
                rd.wake_x_end,
            ],
        )?;
    }

    // 3. IT = 0 Airfoil cards (IB = 2 wrap-around contour)
    let has_3d_elements = !input.elements.is_empty();
    let n_airfoils = input.airfoils.len();
    for (af_idx, af) in input.airfoils.iter().enumerate() {
        let is_very_last = !has_3d_elements && (af_idx + 1 == n_airfoils);
        let ne_sign = if is_very_last { -1 } else { 1 };
        let af_title = if af.name.trim().is_empty() {
            format!("Airfoil #{}", af.id)
        } else {
            af.name.trim_end().to_string()
        };
        out.push_str(&af_title);
        out.push('\n');
        let (ser_x, ser_y): (Vec<f64>, Vec<f64>) = if af.x.len() > 95 {
            let ts = cosine_grid(45);
            resample_airfoil_contour(&af.x, &af.y, &ts)
        } else {
            (af.x.clone(), af.y.clone())
        };
        push_i3_row(
            &mut out,
            &format!("Airfoil #{} header", af.id),
            &[
                ne_sign,
                0,
                af.id,
                2,
                0,
                ser_x.len() as i32,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
            ],
        )?;
        out.push_str(" NE IT NP IB IK NU IS IM IP\n");
        out.push_str("< X%  ><     ><     ><     ><     ><     ><     ><     ><     ><     >\n");
        push_f7_vec(&mut out, &format!("Airfoil #{} X/C", af.id), &ser_x)?;
        out.push_str("< Y%  ><     ><     ><     ><     ><     ><     ><     ><     ><     >\n");
        push_f7_vec(&mut out, &format!("Airfoil #{} Y/C", af.id), &ser_y)?;
    }

    // 4. IT = 1..4 3D Geometric Element cards (NE < 0 on final card terminates element loop)
    let n_elems = input.elements.len();
    for (el_idx, elem) in input.elements.iter().enumerate() {
        let sign = if el_idx + 1 == n_elems { -1 } else { 1 };
        match elem {
            ElementSpec::Fuselage(f) => serialize_fuselage_card(&mut out, f, sign)?,
            ElementSpec::Wing(w) => serialize_wing_card(&mut out, w, sign)?,
            ElementSpec::Nacelle(n) => serialize_nacelle_card(&mut out, n, sign)?,
            ElementSpec::Jet(j) => serialize_jet_card(&mut out, j, sign)?,
        }
    }

    // 5. ANGPEL wake inclination card
    out.push_str(" ANGPEL   AUX1   AUX2   AUX3\n");
    push_f7_vec(
        &mut out,
        "ANGPEL",
        &[
            input.wake_angle_deg,
            input.wake_aux_vec.x,
            input.wake_aux_vec.y,
            input.wake_aux_vec.z,
        ],
    )?;

    // 6. Optional global aircraft shift/rotate card (prH != 0)
    if let Some(ref tf) = input.global_transform {
        push_rigid_transform(
            &mut out,
            "    XmD    YmD    ZmD    XmR    YmR    ZmR    FIx    FIy    FIz",
            "GlobalTransform",
            tf,
        )?;
    }

    // 7. KRIGHTS card
    out.push_str("KRIGHTS\n");
    push_i3_row(&mut out, "KRIGHTS", &input.krights)?;

    // 8. Flight regimes (+ optional plV probes and lnT streamline bands)
    let default_regime = FlightRegime {
        mach: 0.2,
        alpha_deg: 4.0,
        beta_deg: 0.0,
        ground_height: 0.0,
        w1: 0.0,
        w2: 0.0,
        v8: 0.0,
        reynolds_millions: 3.0,
        probes: Vec::new(),
        streamline_bands: Vec::new(),
    };
    let regimes_slice: Vec<&FlightRegime> = if input.regimes.is_empty() {
        vec![&default_regime]
    } else {
        input.regimes.iter().collect()
    };

    for (r_idx, reg) in regimes_slice.into_iter().enumerate() {
        let reg_lbl = format!("Regime #{}", r_idx + 1);
        out.push_str("<Mach >< Alf ><Beta ><Hekr >< W1  >< W2  >< V8  ><Re   >\n");
        push_f7_vec(
            &mut out,
            &reg_lbl,
            &[
                reg.mach,
                reg.alpha_deg,
                reg.beta_deg,
                reg.ground_height,
                reg.w1,
                reg.w2,
                reg.v8,
                reg.reynolds_millions,
            ],
        )?;

        if input.config.probe_count > 0 {
            out.push_str("Off-body velocity probes (Xp, Yp, Zp)\n");
            for p_idx in 0..input.config.probe_count {
                let pt = reg.probes.get(p_idx).copied().unwrap_or_default();
                push_f7_vec(&mut out, &format!("{reg_lbl} probe #{}", p_idx + 1), &[pt.x, pt.y, pt.z])?;
            }
        }

        if input.config.streamline_flag > 0 {
            let n_bands = input.config.streamline_flag as usize;
            for b_idx in 0..n_bands {
                if let Some(band) = reg.streamline_bands.get(b_idx) {
                    let n_sl = band.n_streamlines.clamp(1, 100);
                    let band_lbl = format!("{reg_lbl} streamline band #{}", b_idx + 1);
                    out.push_str("    NSL    NXS    DIR   XBEG   XEND     DX  SCALE    TOL\n");
                    push_f7_vec(
                        &mut out,
                        &band_lbl,
                        &[
                            n_sl as f64,
                            band.n_x_stations as f64,
                            band.dir_sign,
                            band.x_start,
                            band.x_end,
                            band.dx_step,
                            band.step_scale,
                            band.tol,
                        ],
                    )?;
                    out.push_str("Streamline seed Y0 / Z0\n");
                    let mut ys = band.y_init.clone();
                    ys.resize(n_sl, 0.0);
                    let mut zs = band.z_init.clone();
                    zs.resize(n_sl, 0.0);
                    push_f7_vec(&mut out, &format!("{band_lbl} Y0"), &ys)?;
                    push_f7_vec(&mut out, &format!("{band_lbl} Z0"), &zs)?;
                }
            }
        }
    }

    Ok(out)
}

fn serialize_wing_card(out: &mut String, w: &WingElement, sign: i32) -> Result<(), String> {
    let w_lbl = format!("Wing #{}", w.id.abs());
    let name = if w.name.trim().is_empty() {
        w_lbl.clone()
    } else {
        w.name.trim_end().to_string()
    };
    out.push_str(&name);
    out.push('\n');

    let ib = if w.ib.abs() == 1 { w.ib } else { 0 };
    let ns = w.sections.len() as i32;
    let (ii, ni) = match w.span_fractions {
        Some(ref sf) if !sf.is_empty() => (1, sf.len() as i32),
        _ => (0, 0),
    };
    let im = if w.scale.is_some() { 1 } else { 0 };
    let ip = if w.transform.is_some() { 1 } else { 0 };
    let ne = sign * w.id.abs().max(1);

    push_i3_row(
        out,
        &format!("{w_lbl} header"),
        &[
            ne,
            2,
            ib,
            ns,
            w.nu_raw,
            ii,
            ni,
            0,
            w.wake_panels as i32,
            0,
            im,
            ip,
            w.ime,
            w.ico,
            w.ncoe[0],
            w.ncoe[1],
            w.ncoe[2],
            w.ibo,
            w.fin,
        ],
    )?;
    out.push_str(" NE IT IB NS NU II NI UI NL IC IM IPIMEICO N1 N2 N3IBOFIN\n");

    for (idx, sec) in w.sections.iter().enumerate() {
        let s_lbl = format!("{w_lbl} section #{}", idx + 1);
        if ib.abs() == 1 {
            out.push_str("< NP  >< Xle >< Yle >< Zle >< Xte >< Yte >< Zte >\n");
            out.push_str(&format!(
                "{}    {}{}{}{}{}{}\n",
                fmt_i3(sec.airfoil_id, &format!("{s_lbl} NP"))?,
                fmt_f7(sec.le.x, &format!("{s_lbl} Xle"))?,
                fmt_f7(sec.le.y, &format!("{s_lbl} Yle"))?,
                fmt_f7(sec.le.z, &format!("{s_lbl} Zle"))?,
                fmt_f7(sec.te.x, &format!("{s_lbl} Xte"))?,
                fmt_f7(sec.te.y, &format!("{s_lbl} Yte"))?,
                fmt_f7(sec.te.z, &format!("{s_lbl} Zte"))?,
            ));
        } else {
            out.push_str("< NP  >< Xm  >< Ym  >< Zm  ><Ch m >< Fi  >\n");
            out.push_str(&format!(
                "{}    {}{}{}{}{}\n",
                fmt_i3(sec.airfoil_id, &format!("{s_lbl} NP"))?,
                fmt_f7(sec.le.x, &format!("{s_lbl} Xm"))?,
                fmt_f7(sec.le.y, &format!("{s_lbl} Ym"))?,
                fmt_f7(sec.le.z, &format!("{s_lbl} Zm"))?,
                fmt_f7(sec.chord, &format!("{s_lbl} Ch"))?,
                fmt_f7(sec.twist_deg, &format!("{s_lbl} Fi"))?,
            ));
        }
    }

    if (1..=100).contains(&w.nu_raw) {
        out.push_str("<nX%  ><     ><     ><     ><     ><     ><     ><     ><     ><     >\n");
        let mut st = w.chord_stations.clone();
        st.resize(w.nu_raw as usize, 1.0);
        push_f7_vec(out, &format!("{w_lbl} chord_stations"), &st)?;
    }
    if let Some(sc) = w.scale {
        out.push_str("< XM  >< YM  >< ZM  >\n");
        push_f7_vec(out, &format!("{w_lbl} scale"), &[sc.x, sc.y, sc.z])?;
    }
    if let Some(ref tf) = w.transform {
        push_rigid_transform(
            out,
            "< XmD >< YmD >< ZmD >< XmR >< YmR >< ZmR >< FIx >< FIy >< FIz >",
            &format!("{w_lbl} transform"),
            tf,
        )?;
    }
    if let Some(ref sf) = w.span_fractions {
        if !sf.is_empty() {
            out.push_str("<nZ%  ><     ><     ><     ><     ><     ><     ><     ><     ><     >\n");
            push_f7_vec(out, &format!("{w_lbl} span_fractions"), sf)?;
        }
    }
    Ok(())
}

fn serialize_fuselage_card(out: &mut String, f: &FuselageElement, sign: i32) -> Result<(), String> {
    let f_lbl = format!("Fuselage #{}", f.id.abs());
    let name = if f.name.trim().is_empty() {
        f_lbl.clone()
    } else {
        f.name.trim_end().to_string()
    };
    out.push_str(&name);
    out.push('\n');

    let ns = f.sections.len();
    let nu = f.sections.first().map(|r| r.len()).unwrap_or(0);
    let ni = f.axial_stations.as_ref().map(|(ni_v, _)| *ni_v).unwrap_or(0);
    let (ui, nl) = f
        .circ_resample
        .map(|(u, n)| (u, n as i32))
        .unwrap_or((0, nu as i32));
    let ii = if f.axial_stations.is_some() || f.circ_resample.is_some() {
        1
    } else {
        0
    };
    let im = if f.scale.is_some() { 1 } else { 0 };
    let ip = if f.transform.is_some() { 1 } else { 0 };
    let ne = sign * f.id.abs().max(1);
    let planar_x = ns > 0
        && nu > 0
        && f.sections.iter().all(|ring| {
            ring.first()
                .map(|p0| ring.iter().all(|pt| (pt.x - p0.x).abs() < 1.0e-6))
                .unwrap_or(false)
        });
    let ib = if planar_x { 1 } else { 0 };

    push_i3_row(
        out,
        &format!("{f_lbl} header"),
        &[
            ne,
            1,
            ib,
            ns as i32,
            nu as i32,
            ii,
            ni,
            ui,
            nl,
            0,
            im,
            ip,
            f.ime,
            f.ico,
            f.ncoe[0],
            f.ncoe[1],
            f.ncoe[2],
            0,
            f.fin,
        ],
    )?;
    out.push_str(" NE IT IB NS NU II NI UI NL IC IM IPIMEICO N1 N2 N3IBOFIN\n");

    if planar_x {
        out.push_str("<x_ns >\n");
        let ring_xs: Vec<f64> = f
            .sections
            .iter()
            .map(|ring| ring.first().copied().unwrap_or_default().x)
            .collect();
        push_f7_vec(out, &format!("{f_lbl} ring X"), &ring_xs)?;
        out.push_str("<yz_nu>\n");
        for ring in &f.sections {
            let mut ys = Vec::with_capacity(nu);
            let mut zs = Vec::with_capacity(nu);
            for j in 0..nu {
                let pt = ring.get(j).copied().unwrap_or_default();
                ys.push(pt.y);
                zs.push(pt.z);
            }
            push_f7_vec(out, &format!("{f_lbl} ring Y"), &ys)?;
            push_f7_vec(out, &format!("{f_lbl} ring Z"), &zs)?;
        }
    } else {
        out.push_str("Fuselage 3D cross-sections (IB=0)\n");
        for ring in &f.sections {
            let mut xs = Vec::with_capacity(nu);
            let mut ys = Vec::with_capacity(nu);
            let mut zs = Vec::with_capacity(nu);
            for j in 0..nu {
                let pt = ring.get(j).copied().unwrap_or_default();
                xs.push(pt.x);
                ys.push(pt.y);
                zs.push(pt.z);
            }
            push_f7_vec(out, &format!("{f_lbl} ring X"), &xs)?;
            push_f7_vec(out, &format!("{f_lbl} ring Y"), &ys)?;
            push_f7_vec(out, &format!("{f_lbl} ring Z"), &zs)?;
        }
    }

    if let Some((ni_val, ref st)) = f.axial_stations {
        out.push_str("Fuselage axial stations\n");
        let mut vals = st.clone();
        vals.resize(ni_val.unsigned_abs() as usize, 0.0);
        push_f7_vec(out, &format!("{f_lbl} axial_stations"), &vals)?;
    }
    if let Some(sc) = f.scale {
        out.push_str("Scale XM YM ZM\n");
        push_f7_vec(out, &format!("{f_lbl} scale"), &[sc.x, sc.y, sc.z])?;
    }
    if let Some(ref tf) = f.transform {
        push_rigid_transform(
            out,
            "    XmD    YmD    ZmD    XmR    YmR    ZmR    FIx    FIy    FIz",
            &format!("{f_lbl} transform"),
            tf,
        )?;
    }
    Ok(())
}

fn serialize_nacelle_card(out: &mut String, n: &NacelleElement, sign: i32) -> Result<(), String> {
    let n_lbl = format!("Nacelle #{}", n.id.abs());
    let name = if n.name.trim().is_empty() {
        n_lbl.clone()
    } else {
        n.name.trim_end().to_string()
    };
    out.push_str(&name);
    out.push('\n');

    let ns = n.sections.len();
    let nu = n.sections.first().map(|r| r.len()).unwrap_or(0);
    let im = if n.scale.is_some() { 1 } else { 0 };
    let ip = if n.transform.is_some() { 1 } else { 0 };
    let ne = sign * n.id.abs().max(1);

    push_i3_row(
        out,
        &format!("{n_lbl} header"),
        &[
            ne,
            3,
            0,
            ns as i32,
            nu as i32,
            n.ime,
            im,
            ip,
            n.ibo,
            0,
            0,
            n.wake_panels as i32,
            0,
            0,
            n.fin,
            n.ico,
            n.ncoe[0],
            n.ncoe[1],
            n.ncoe[2],
        ],
    )?;
    out.push_str("Nacelle 3D cross-sections (IB=0)\n");

    for ring in &n.sections {
        let mut xs = Vec::with_capacity(nu);
        let mut ys = Vec::with_capacity(nu);
        let mut zs = Vec::with_capacity(nu);
        for j in 0..nu {
            let pt = ring.get(j).copied().unwrap_or_default();
            xs.push(pt.x);
            ys.push(pt.y);
            zs.push(pt.z);
        }
        push_f7_vec(out, &format!("{n_lbl} ring X"), &xs)?;
        push_f7_vec(out, &format!("{n_lbl} ring Y"), &ys)?;
        push_f7_vec(out, &format!("{n_lbl} ring Z"), &zs)?;
    }

    if let Some(sc) = n.scale {
        out.push_str("Scale XM YM ZM\n");
        push_f7_vec(out, &format!("{n_lbl} scale"), &[sc.x, sc.y, sc.z])?;
    }
    if let Some(ref tf) = n.transform {
        push_rigid_transform(
            out,
            "    XmD    YmD    ZmD    XmR    YmR    ZmR    FIx    FIy    FIz",
            &format!("{n_lbl} transform"),
            tf,
        )?;
    }
    Ok(())
}

fn serialize_jet_card(out: &mut String, j: &JetElement, sign: i32) -> Result<(), String> {
    let j_lbl = format!("Jet #{}", j.id.abs());
    let name = if j.name.trim().is_empty() {
        j_lbl.clone()
    } else {
        j.name.trim_end().to_string()
    };
    out.push_str(&name);
    out.push('\n');

    let ns_signed = if j.axial_stations.is_empty() {
        j.n_axial.max(2) as i32
    } else {
        -(j.n_axial.max(2) as i32)
    };
    let nu_raw = if j.ib == 0 {
        j.contour.len().max(5)
    } else {
        (j.n_circ + 1).max(5)
    };
    let sp_flag = if j.disk_profile.len() >= 3 { 1 } else { 0 };
    let im = if j.scale.is_some() { 1 } else { 0 };
    let ip = if j.transform.is_some() { 1 } else { 0 };
    let ne = sign * j.id.abs().max(1);

    push_i3_row(
        out,
        &format!("{j_lbl} header"),
        &[
            ne,
            4,
            j.ib,
            ns_signed,
            nu_raw as i32,
            sp_flag,
            im,
            ip,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            j.linked_nacelle_id,
            0,
            0,
            0,
        ],
    )?;
    out.push_str("   RHOJ   VJET     X0     Y0     Z0     R0   LJET\n");
    push_f7_vec(
        out,
        &format!("{j_lbl} params"),
        &[
            j.rho_ratio,
            j.jet_velocity,
            j.origin.x,
            j.origin.y,
            j.origin.z,
            j.radius,
            j.length,
        ],
    )?;

    if ns_signed < 0 {
        out.push_str("Jet axial stations\n");
        let mut st = j.axial_stations.clone();
        st.resize(j.n_axial.max(2) + 1, 1.0);
        push_f7_vec(out, &format!("{j_lbl} axial_stations"), &st)?;
    }
    if j.ib == 0 {
        out.push_str("Jet nozzle contour\n");
        let mut xs = Vec::with_capacity(nu_raw);
        let mut ys = Vec::with_capacity(nu_raw);
        let mut zs = Vec::with_capacity(nu_raw);
        for k in 0..nu_raw {
            let pt = j.contour.get(k).copied().unwrap_or_default();
            xs.push(pt.x);
            ys.push(pt.y);
            zs.push(pt.z);
        }
        push_f7_vec(out, &format!("{j_lbl} contour X"), &xs)?;
        push_f7_vec(out, &format!("{j_lbl} contour Y"), &ys)?;
        push_f7_vec(out, &format!("{j_lbl} contour Z"), &zs)?;
    }
    if sp_flag != 0 {
        out.push_str("Actuator disk radial profile\n");
        let p0 = j.disk_profile.first().copied().unwrap_or((0.0, 0.0));
        let p1 = j.disk_profile.get(1).copied().unwrap_or((0.5, 0.0));
        let p2 = j.disk_profile.get(2).copied().unwrap_or((1.0, 0.0));
        push_f7_vec(
            out,
            &format!("{j_lbl} disk_profile"),
            &[p0.0, p0.1, p1.0, p1.1, p2.0, p2.1],
        )?;
    }
    if let Some(sc) = j.scale {
        out.push_str("Scale XM YM ZM\n");
        push_f7_vec(out, &format!("{j_lbl} scale"), &[sc.x, sc.y, sc.z])?;
    }
    if let Some(ref tf) = j.transform {
        push_rigid_transform(
            out,
            "    XmD    YmD    ZmD    XmR    YmR    ZmR    FIx    FIy    FIz",
            &format!("{j_lbl} transform"),
            tf,
        )?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::DEFAULT_DEMO_DECK;
    use pansym98::input::parse_input_str;
    use pansym98::solver::{solve_all_regimes_with_options, SolveOptions};

    fn single_regime_deck(input: &mut PansymInput, alpha_deg: f64) {
        input.regimes = vec![FlightRegime {
            mach: 0.2,
            alpha_deg,
            beta_deg: 0.0,
            ground_height: 0.0,
            w1: 0.0,
            w2: 0.0,
            v8: 0.0,
            reynolds_millions: 3.0,
            probes: Vec::new(),
            streamline_bands: Vec::new(),
        }];
        input.config.regime_count = 1;
        input.config.viscous_iters = 0;
    }

    #[test]
    fn fmt_f7_and_fmt_i3_format_valid_values_and_reject_invalid() {
        for &v in &[
            0.0,
            -0.0,
            1.5e-5,
            -3.2e-4,
            0.123456,
            -0.98765,
            20.0,
            -35.5,
            1250.75,
            -4321.5,
            99999.0,
            1.5e6,
        ] {
            let s = fmt_f7(v, "test_f7").expect("valid finite f7");
            assert_eq!(
                s.len(),
                7,
                "fmt_f7({v}) produced '{}' with len {}",
                s,
                s.len()
            );
        }
        assert!(fmt_f7(f64::NAN, "alpha").unwrap_err().contains("alpha"));
        assert!(fmt_f7(f64::INFINITY, "mach").unwrap_err().contains("mach"));
        assert!(fmt_f7(-1.0e120, "huge").unwrap_err().contains("huge"));
        assert_eq!(fmt_i3(-99, "id").expect("min i3"), "-99");
        assert_eq!(fmt_i3(999, "id").expect("max i3"), "999");
        assert!(fmt_i3(-100, "ne").unwrap_err().contains("ne"));
        assert!(fmt_i3(1000, "nu").unwrap_err().contains("nu"));
    }

    #[test]
    fn mechanization_rejects_missing_wing_or_airfoil_ids() {
        let mut base = parse_input_str(DEFAULT_DEMO_DECK).expect("parse sample wing");
        let bad_wing = ControlSurfaceConfig {
            target_wing_id: 999,
            ..Default::default()
        };
        let err = apply_mechanization(&base, &bad_wing).unwrap_err();
        assert!(err.contains("999"), "expected missing wing ID in error: {err}");

        if let Some(ElementSpec::Wing(w)) = base.elements.first_mut() {
            w.sections[0].airfoil_id = 77;
        }
        let good_wing = ControlSurfaceConfig {
            target_wing_id: 1,
            deflection_deg: 15.0,
            ..Default::default()
        };
        let err_af = apply_mechanization(&base, &good_wing).unwrap_err();
        assert!(err_af.contains("77"), "expected missing airfoil NP=77 in error: {err_af}");
    }

    #[test]
    fn serialize_and_reparse_sample_wing_preserves_mesh_and_aerodynamics() {
        let mut orig = parse_input_str(DEFAULT_DEMO_DECK).expect("parse sample wing");
        single_regime_deck(&mut orig, 4.0);

        let mesh_orig = build_aircraft_mesh(&orig);
        let sol_orig =
            solve_all_regimes_with_options(&orig, &mesh_orig, SolveOptions::default())
                .expect("solve orig");

        let text = serialize_input_to_in_str(&orig).expect("serialize orig");
        let reparsed = parse_input_str(&text).expect("reparse serialized .in");
        let mesh_re = build_aircraft_mesh(&reparsed);
        let sol_re =
            solve_all_regimes_with_options(&reparsed, &mesh_re, SolveOptions::default())
                .expect("solve reparsed");

        assert_eq!(mesh_orig.panels.len(), mesh_re.panels.len());
        assert_eq!(mesh_orig.strips.len(), mesh_re.strips.len());
        let cy_orig = sol_orig[0].wind_coeffs[1];
        let cy_re = sol_re[0].wind_coeffs[1];
        assert!(
            (cy_orig - cy_re).abs() < 1.5e-3,
            "round-trip .in serialization must preserve CY: orig={cy_orig:.5}, reparsed={cy_re:.5}"
        );
    }

    #[test]
    fn plain_and_slotted_flap_deflection_increases_lift_cy_monotonically() {
        let mut base = parse_input_str(DEFAULT_DEMO_DECK).expect("parse sample wing");
        single_regime_deck(&mut base, 4.0);
        let wings = list_mechanizable_wings(&base);
        assert_eq!(wings.len(), 1);
        let wing_id = wings[0].id;

        for kind in [
            ControlDeviceKind::PlainFlap,
            ControlDeviceKind::SingleSlottedFlap,
        ] {
            let mut cy_vals = Vec::new();
            for &defl in &[-15.0, 0.0, 25.0] {
                let cfg = ControlSurfaceConfig {
                    target_wing_id: wing_id,
                    kind,
                    span_start_pct: 12.0,
                    span_end_pct: 62.0,
                    chord_pct: 28.0,
                    deflection_deg: defl,
                    slot_gap_pct: 2.2,
                    slot_overlap_pct: 1.5,
                };
                let modified = apply_mechanization(&base, &cfg).expect("apply mechanization");
                // Also verify serialized .in parses cleanly!
                let in_txt = serialize_input_to_in_str(&modified).expect("serialize modified");
                let parsed = parse_input_str(&in_txt).expect("parse mechanized .in");
                let mesh = build_aircraft_mesh(&parsed);
                let sols =
                    solve_all_regimes_with_options(&parsed, &mesh, SolveOptions::default())
                        .expect("solve mechanized");
                cy_vals.push(sols[0].wind_coeffs[1]);
            }
            assert!(
                cy_vals[2] > cy_vals[1] + 0.08 && cy_vals[1] > cy_vals[0] + 0.05,
                "{:?} must increase lift CY monotonically across [-15, 0, +25] deg, got {:?}",
                kind,
                cy_vals
            );
        }
    }

    #[test]
    fn differential_ailerons_switch_to_full_asymmetric_mesh_and_generate_roll_moment_mx() {
        let mut base = parse_input_str(DEFAULT_DEMO_DECK).expect("parse sample wing");
        single_regime_deck(&mut base, 4.0);
        let base_mesh = build_aircraft_mesh(&base);
        let base_sol =
            solve_all_regimes_with_options(&base, &base_mesh, SolveOptions::default())
                .expect("solve base");
        let cy_clean = base_sol[0].wind_coeffs[1];

        // 0-deg differential aileron should preserve clean CY and zero roll moment MX
        let cfg_zero = ControlSurfaceConfig {
            target_wing_id: 1,
            kind: ControlDeviceKind::DifferentialAileron,
            span_start_pct: 55.0,
            span_end_pct: 92.0,
            chord_pct: 25.0,
            deflection_deg: 0.0,
            ..Default::default()
        };
        let zero_in = apply_mechanization(&base, &cfg_zero).expect("zero aileron");
        let zero_mesh = build_aircraft_mesh(&zero_in);
        let zero_sol =
            solve_all_regimes_with_options(&zero_in, &zero_mesh, SolveOptions::default())
                .expect("solve zero aileron");
        assert_eq!(zero_mesh.symmetry, 0);
        assert!(
            (zero_sol[0].wind_coeffs[1] - cy_clean).abs() < 5.0e-3,
            "0-deg full-span suM=0 mesh must match half-model clean CY: clean={cy_clean:.4}, full={:.4}",
            zero_sol[0].wind_coeffs[1]
        );
        assert!(
            zero_sol[0].body_coeffs[3].abs() < 1.0e-4,
            "0-deg symmetric ailerons must produce ~0 rolling moment MX, got {}",
            zero_sol[0].body_coeffs[3]
        );

        // +22 deg differential ailerons (+22 starboard TE-down, -22 port TE-up) must produce strong MX!
        let cfg_roll = ControlSurfaceConfig {
            deflection_deg: 22.0,
            ..cfg_zero
        };
        let roll_txt = serialize_input_to_in_str(
            &apply_mechanization(&base, &cfg_roll).expect("roll"),
        )
        .expect("serialize roll");
        let roll_in = parse_input_str(&roll_txt).expect("parse roll .in");
        let roll_mesh = build_aircraft_mesh(&roll_in);
        let roll_sol =
            solve_all_regimes_with_options(&roll_in, &roll_mesh, SolveOptions::default())
                .expect("solve roll aileron");
        let mx_pos = roll_sol[0].body_coeffs[3];
        assert!(
            mx_pos.abs() > 0.015,
            "+/-22 deg differential ailerons must generate substantial rolling moment |MX|, got {mx_pos:.5}"
        );

        // Opposite aileron command (-22 deg) must reverse MX sign!
        let cfg_roll_neg = ControlSurfaceConfig {
            deflection_deg: -22.0,
            ..cfg_roll
        };
        let neg_in = apply_mechanization(&base, &cfg_roll_neg).expect("neg roll");
        let neg_mesh = build_aircraft_mesh(&neg_in);
        let neg_sol =
            solve_all_regimes_with_options(&neg_in, &neg_mesh, SolveOptions::default())
                .expect("solve neg aileron");
        let mx_neg = neg_sol[0].body_coeffs[3];
        assert!(
            mx_pos * mx_neg < 0.0 && (mx_pos + mx_neg).abs() < 1.0e-3,
            "reversing aileron deflection must produce equal and opposite rolling moment MX: +22->{mx_pos:.5}, -22->{mx_neg:.5}"
        );
    }
}
