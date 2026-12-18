//! Interactive **2D Airfoil Studio** for `IT = 0` profile design, multi-point contour editing,
//! UIUC Selig / Lednicer `.dat` import & export, and parametric NACA 4-digit generation.
//!
//! Editing any airfoil updates `PansymInput`, rebuilds the 3D `AircraftMesh` live at 60 FPS,
//! and keeps the `.in` text deck synchronized.

use std::collections::BTreeSet;

use eframe::egui::{self, Color32, Pos2, Rect, RichText, Sense, Stroke, Ui, Vec2};
use pansym98::geometry::spline::resample_airfoil_contour;
use pansym98::model::{AirfoilProfile, ElementSpec, PansymInput};

const MAX_UNDO_STEPS: usize = 64;

/// Locked drag axis when holding `Shift` during interactive vertex dragging.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DragAxisLock {
    HorizontalOnly,
    VerticalOnly,
}

/// Outcome returned after rendering one UI frame of the 2D Airfoil Studio.
#[derive(Debug, Default, Clone, Copy)]
pub struct AirfoilStudioAction {
    /// `true` if `PansymInput::airfoils` changed and 3D aircraft mesh + `.in` text should refresh.
    pub geometry_modified: bool,
    /// User clicked `📂 Import .dat...`.
    pub request_import_dat: bool,
    /// User clicked `💾 Export .dat...`.
    pub request_export_dat: bool,
    /// User clicked `▶ Solve Updated Wing`.
    pub request_run_solver: bool,
}

/// Persistent UI state for the interactive 2D Airfoil Studio tab.
#[derive(Debug, Clone)]
pub struct AirfoilStudioState {
    /// Currently edited `AirfoilProfile::id` (`NP`).
    pub active_airfoil_id: i32,
    /// Selected vertex indices in `0..af.x.len()`.
    pub selected_indices: BTreeSet<usize>,
    /// Anchor index for `Shift + Click` range selection.
    pub anchor_index: Option<usize>,
    /// Undo snapshots for the active airfoil.
    pub undo_stack: Vec<AirfoilProfile>,
    /// Redo snapshots for the active airfoil.
    pub redo_stack: Vec<AirfoilProfile>,
    /// Magnify vertical axis (`2.5x`) for fine camber/thickness point editing.
    pub exaggerate_y: bool,
    /// Parametric NACA 4-digit generator settings (`M%`, `P%`, `T%`, `half_points`).
    pub naca_camber_pct: f64,
    pub naca_pos_pct: f64,
    pub naca_thickness_pct: f64,
    pub naca_half_points: usize,
    /// Active drag interaction state.
    dragging_vertex: Option<usize>,
    drag_origin_screen: Option<Pos2>,
    drag_snapshot: Option<AirfoilProfile>,
    drag_axis_lock: Option<DragAxisLock>,
    /// Active `Shift + Drag` marquee selection start on empty canvas.
    marquee_origin: Option<Pos2>,
    /// Status note displayed inside the studio header.
    pub last_note: String,
}

impl Default for AirfoilStudioState {
    fn default() -> Self {
        Self {
            active_airfoil_id: 1,
            selected_indices: BTreeSet::new(),
            anchor_index: None,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            exaggerate_y: false,
            naca_camber_pct: 4.0,
            naca_pos_pct: 40.0,
            naca_thickness_pct: 15.0,
            naca_half_points: 33,
            dragging_vertex: None,
            drag_origin_screen: None,
            drag_snapshot: None,
            drag_axis_lock: None,
            marquee_origin: None,
            last_note: String::new(),
        }
    }
}

impl AirfoilStudioState {
    /// Switch active airfoil and clear per-profile selection & undo history.
    pub fn select_airfoil(&mut self, id: i32) {
        if self.active_airfoil_id != id {
            self.active_airfoil_id = id;
            self.selected_indices.clear();
            self.anchor_index = None;
            self.undo_stack.clear();
            self.redo_stack.clear();
            self.dragging_vertex = None;
            self.marquee_origin = None;
        }
    }

    pub fn push_undo_snapshot(&mut self, current: &AirfoilProfile) {
        if self.undo_stack.len() >= MAX_UNDO_STEPS {
            self.undo_stack.remove(0);
        }
        self.undo_stack.push(current.clone());
        self.redo_stack.clear();
    }

    pub fn undo(&mut self, current: &mut AirfoilProfile) -> bool {
        let Some(prev) = self.undo_stack.pop() else {
            return false;
        };
        self.redo_stack.push(current.clone());
        *current = prev;
        self.clamp_selection(current.x.len());
        true
    }

    pub fn redo(&mut self, current: &mut AirfoilProfile) -> bool {
        let Some(next) = self.redo_stack.pop() else {
            return false;
        };
        self.undo_stack.push(current.clone());
        *current = next;
        self.clamp_selection(current.x.len());
        true
    }

    fn clamp_selection(&mut self, len: usize) {
        self.selected_indices.retain(|&idx| idx < len);
        if let Some(a) = self.anchor_index {
            if a >= len {
                self.anchor_index = None;
            }
        }
    }
}

/// Generate a closed-TE NACA 4-digit airfoil in `TE_lower -> LE -> TE_upper` clockwise contour order.
pub fn generate_naca_4digit(
    id: i32,
    camber_pct: f64,
    camber_pos_pct: f64,
    thickness_pct: f64,
    half_points: usize,
) -> AirfoilProfile {
    let m = (camber_pct / 100.0).clamp(0.0, 0.12);
    let p = (camber_pos_pct / 100.0).clamp(0.10, 0.85);
    let t = (thickness_pct / 100.0).clamp(0.03, 0.35);
    let n = half_points.clamp(13, 81);

    let m_digit = camber_pct.round().clamp(0.0, 9.0) as i32;
    let p_digit = (camber_pos_pct / 10.0).round().clamp(0.0, 9.0) as i32;
    let t_digits = thickness_pct.round().clamp(4.0, 35.0) as i32;
    let name = if m_digit == 0 {
        format!("NACA 00{t_digits:02}")
    } else {
        format!("NACA {m_digit}{p_digit}{t_digits:02}")
    };

    let xs: Vec<f64> = (0..n)
        .map(|i| 0.5 * (1.0 - ((i as f64) * std::f64::consts::PI / ((n - 1) as f64)).cos()))
        .collect();

    let mut upper = Vec::with_capacity(n);
    let mut lower = Vec::with_capacity(n);

    for (i, &x) in xs.iter().enumerate() {
        let yt = 5.0
            * t
            * (0.2969 * x.sqrt() - 0.1260 * x - 0.3516 * x.powi(2) + 0.2843 * x.powi(3)
                - 0.1036 * x.powi(4));
        let (yc, dyc_dx) = if m <= 1.0e-6 {
            (0.0, 0.0)
        } else if x < p {
            (
                (m / (p * p)) * (2.0 * p * x - x * x),
                (2.0 * m / (p * p)) * (p - x),
            )
        } else {
            let omp = (1.0 - p).max(1.0e-6);
            (
                (m / (omp * omp)) * ((1.0 - 2.0 * p) + 2.0 * p * x - x * x),
                (2.0 * m / (omp * omp)) * (p - x),
            )
        };

        if i == 0 {
            upper.push([0.0, 0.0]);
            lower.push([0.0, 0.0]);
        } else if i + 1 == n {
            upper.push([1.0, 0.0]);
            lower.push([1.0, 0.0]);
        } else {
            let theta = dyc_dx.atan();
            let (st, ct) = theta.sin_cos();
            upper.push([(x - yt * st).clamp(0.0005, 0.9995), yc + yt * ct]);
            lower.push([(x + yt * st).clamp(0.0005, 0.9995), yc - yt * ct]);
        }
    }

    pack_upper_lower_branches(id, name, &upper, &lower)
}

/// Parse a standard UIUC `.dat` airfoil file (auto-detecting both **Selig single-loop**
/// and **Lednicer two-block** formats) into a normalized `AirfoilProfile`.
pub fn parse_uiuc_airfoil_dat(
    text: &str,
    assign_id: i32,
    fallback_name: &str,
) -> Result<AirfoilProfile, String> {
    const MAX_AIRFOIL_DAT_POINTS: usize = 100_000;
    let mut header_name: Option<String> = None;
    let mut blocks: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut current_block: Vec<[f64; 2]> = Vec::new();
    let mut total_points = 0usize;

    for (line_idx, raw_line) in text.lines().enumerate() {
        let line_no = line_idx + 1;
        let trimmed = raw_line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') || trimmed.starts_with(';') {
            if !current_block.is_empty() {
                blocks.push(std::mem::take(&mut current_block));
            }
            continue;
        }

        let tokens: Vec<&str> = trimmed
            .split(|c: char| c.is_whitespace() || c == ',')
            .filter(|t| !t.is_empty())
            .collect();
        let parsed_nums: Result<Vec<f64>, _> = tokens.iter().map(|t| t.parse::<f64>()).collect();

        match parsed_nums {
            Ok(nums) if nums.len() >= 2 && nums[0].is_finite() && nums[1].is_finite() => {
                // Lednicer count line near top of file: e.g. "33. 33." or "65.0 65.0"
                if blocks.is_empty()
                    && current_block.is_empty()
                    && line_idx <= 2
                    && nums[0] >= 5.0
                    && nums[1] >= 5.0
                    && (nums[0] - nums[0].round()).abs() < 1.0e-6
                    && (nums[1] - nums[1].round()).abs() < 1.0e-6
                {
                    continue;
                }
                total_points += 1;
                if total_points > MAX_AIRFOIL_DAT_POINTS {
                    return Err(format!(
                        "Airfoil .dat file exceeds point limit ({MAX_AIRFOIL_DAT_POINTS}) at line {line_no}"
                    ));
                }
                current_block.push([nums[0], nums[1]]);
            }
            Ok(nums) => {
                return Err(format!(
                    "Invalid airfoil coordinate pair on line {line_no}: '{trimmed}' (parsed {} values)",
                    nums.len()
                ));
            }
            Err(_) => {
                if header_name.is_none() && blocks.is_empty() && current_block.is_empty() && line_idx == 0 {
                    header_name = Some(trimmed.to_string());
                } else {
                    return Err(format!(
                        "Invalid airfoil coordinate syntax on line {line_no}: '{trimmed}'"
                    ));
                }
            }
        }
    }
    if !current_block.is_empty() {
        blocks.push(current_block);
    }

    if blocks.is_empty() {
        return Err("No valid (x, y) airfoil coordinate pairs found in .dat file".into());
    }

    let name = header_name
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| fallback_name.to_string());

    // Case A: Lednicer two-block format (Block 0 = LE->TE, Block 1 = LE->TE)
    if blocks.len() >= 2 && blocks[0].len() >= 4 && blocks[1].len() >= 4 {
        let mut b0 = blocks[0].clone();
        let mut b1 = blocks[1].clone();
        normalize_two_blocks(&mut b0, &mut b1);
        if b0.first().map(|p| p[0]).unwrap_or(0.0) > b0.last().map(|p| p[0]).unwrap_or(1.0) {
            b0.reverse();
        }
        if b1.first().map(|p| p[0]).unwrap_or(0.0) > b1.last().map(|p| p[0]).unwrap_or(1.0) {
            b1.reverse();
        }
        let mean0: f64 = b0.iter().map(|p| p[1]).sum::<f64>() / (b0.len() as f64);
        let mean1: f64 = b1.iter().map(|p| p[1]).sum::<f64>() / (b1.len() as f64);
        let (upper, lower) = if mean0 >= mean1 { (b0, b1) } else { (b1, b0) };
        return Ok(pack_upper_lower_branches(assign_id, name, &upper, &lower));
    }

    // Case B: Single block (either Selig wrap-around loop OR unseparated Lednicer concatenation)
    let mut pts = blocks.into_iter().flatten().collect::<Vec<[f64; 2]>>();
    if pts.len() < 7 {
        return Err(format!(
            "Airfoil contour requires at least 7 coordinate points (found {})",
            pts.len()
        ));
    }
    normalize_single_block(&mut pts);

    // Check if unseparated Lednicer (starts near x~0, reaches x~1 in middle, jumps back to x~0)
    if pts[0][0] < 0.15 {
        if let Some(jump_idx) = (2..pts.len() - 2).find(|&i| pts[i - 1][0] > 0.85 && pts[i][0] < 0.15)
        {
            let b0 = pts[..jump_idx].to_vec();
            let b1 = pts[jump_idx..].to_vec();
            let mean0: f64 = b0.iter().map(|p| p[1]).sum::<f64>() / (b0.len() as f64);
            let mean1: f64 = b1.iter().map(|p| p[1]).sum::<f64>() / (b1.len() as f64);
            let (upper, lower) = if mean0 >= mean1 { (b0, b1) } else { (b1, b0) };
            return Ok(pack_upper_lower_branches(assign_id, name, &upper, &lower));
        }
    }

    // Standard Selig loop: starts near TE (x~1), sweeps through LE (min x), returns to TE (x~1)
    let le_idx = pts
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| a[0].partial_cmp(&b[0]).unwrap_or(std::cmp::Ordering::Equal))
        .map(|(i, _)| i)
        .unwrap_or(pts.len() / 2);

    if le_idx < 2 || le_idx + 2 >= pts.len() {
        return Err("Airfoil .dat contour has no valid leading-edge turning point".into());
    }

    // Branch A: TE -> LE reversed so it goes LE -> TE; Branch B: LE -> TE
    let mut branch_a: Vec<[f64; 2]> = pts[..=le_idx].to_vec();
    branch_a.reverse();
    let mut branch_b: Vec<[f64; 2]> = pts[le_idx..].to_vec();
    // Deduplicate doubled LE point if `branch_b[1]` is identical to `branch_b[0]`
    if branch_b.len() > 3
        && (branch_b[1][0] - branch_b[0][0]).abs() < 1.0e-7
        && (branch_b[1][1] - branch_b[0][1]).abs() < 1.0e-7
    {
        branch_b.remove(1);
    }

    let mean_a: f64 = branch_a.iter().map(|p| p[1]).sum::<f64>() / (branch_a.len() as f64);
    let mean_b: f64 = branch_b.iter().map(|p| p[1]).sum::<f64>() / (branch_b.len() as f64);
    let (upper, lower) = if mean_a >= mean_b {
        (branch_a, branch_b)
    } else {
        (branch_b, branch_a)
    };

    Ok(pack_upper_lower_branches(assign_id, name, &upper, &lower))
}

/// Export an `AirfoilProfile` to standard UIUC Selig `.dat` format (`TE_upper -> LE -> TE_lower`).
pub fn format_uiuc_airfoil_dat(af: &AirfoilProfile) -> String {
    let mut out = String::with_capacity(af.x.len() * 26 + 64);
    let title = if af.name.trim().is_empty() {
        format!("KSE Aero Airfoil #{}", af.id)
    } else {
        af.name.trim().to_string()
    };
    out.push_str(&title);
    out.push('\n');
    // Internal storage is TE_lower (0) -> LE (le_index) -> TE_upper (len-1);
    // reversing produces standard Selig TE_upper -> LE -> TE_lower order!
    for idx in (0..af.x.len()).rev() {
        let x = af.x.get(idx).copied().unwrap_or(0.0);
        let y = af.y.get(idx).copied().unwrap_or(0.0);
        out.push_str(&format!("  {x:10.6}  {y:10.6}\n"));
    }
    out
}

fn normalize_single_block(pts: &mut [[f64; 2]]) {
    let mut x_min = f64::INFINITY;
    let mut x_max = f64::NEG_INFINITY;
    for p in pts.iter() {
        x_min = x_min.min(p[0]);
        x_max = x_max.max(p[0]);
    }
    let span = (x_max - x_min).max(1.0e-9);
    if x_max > 1.25 || x_min < -0.05 || (span - 1.0).abs() > 0.02 {
        for p in pts.iter_mut() {
            p[0] = (p[0] - x_min) / span;
            p[1] /= span;
        }
    }
}

fn normalize_two_blocks(b0: &mut [[f64; 2]], b1: &mut [[f64; 2]]) {
    let mut x_min = f64::INFINITY;
    let mut x_max = f64::NEG_INFINITY;
    for p in b0.iter().chain(b1.iter()) {
        x_min = x_min.min(p[0]);
        x_max = x_max.max(p[0]);
    }
    let span = (x_max - x_min).max(1.0e-9);
    if x_max > 1.25 || x_min < -0.05 || (span - 1.0).abs() > 0.02 {
        for p in b0.iter_mut().chain(b1.iter_mut()) {
            p[0] = (p[0] - x_min) / span;
            p[1] /= span;
        }
    }
}

fn pack_upper_lower_branches(
    id: i32,
    name: String,
    upper_le_to_te: &[[f64; 2]],
    lower_le_to_te: &[[f64; 2]],
) -> AirfoilProfile {
    let mut x = Vec::with_capacity(lower_le_to_te.len() + upper_le_to_te.len());
    let mut y = Vec::with_capacity(lower_le_to_te.len() + upper_le_to_te.len());

    // Lower surface: TE (1.0) -> LE (0.0)
    for (k, pt) in lower_le_to_te.iter().rev().enumerate() {
        let mut px = pt[0].clamp(0.0, 1.0);
        if k == 0 {
            px = 1.0;
        }
        x.push(px);
        y.push(pt[1]);
    }
    let le_index = x.len().saturating_sub(1);
    if let Some(le_x) = x.get_mut(le_index) {
        *le_x = 0.0;
    }

    // Upper surface: skip shared LE (index 0) -> TE (1.0)
    let skip = if !upper_le_to_te.is_empty() && upper_le_to_te[0][0].abs() < 0.02 {
        1
    } else {
        0
    };
    for pt in upper_le_to_te.iter().skip(skip) {
        x.push(pt[0].clamp(0.0, 1.0));
        y.push(pt[1]);
    }
    if let Some(last_x) = x.last_mut() {
        *last_x = 1.0;
    }

    let mut af = AirfoilProfile {
        id,
        name,
        x,
        y,
        le_index,
    };
    enforce_contour_validity(&mut af);
    // Keep contour length <= 89 points (45 cosine stations per surface) so serialized I3 `NU`
    // cards remain 100% compatible with legacy 100-point fixed-array .in readers.
    if af.x.len() > 89 {
        let m = 45usize;
        let ts: Vec<f64> = (0..m)
            .map(|i| 0.5 * (1.0 - ((i as f64) * std::f64::consts::PI / ((m - 1) as f64)).cos()))
            .collect();
        let (rx, ry) = resample_airfoil_contour(&af.x, &af.y, &ts);
        if rx.len() == 2 * m - 1 && ry.len() == 2 * m - 1 {
            af.x = rx;
            af.y = ry;
            af.le_index = m - 1;
            enforce_contour_validity(&mut af);
        }
    }
    af
}

/// Enforce strict aerodynamic contour invariants on an edited `AirfoilProfile`:
/// - `le_index` stays at the minimum `x/c` vertex (`x = 0.0`);
/// - TE endpoints (`0` and `len - 1`) stay at `x = 1.0`;
/// - Lower branch `0..=le_index` decreases monotonically in `x`;
/// - Upper branch `le_index..len` increases monotonically in `x`;
/// - All `y/c` stay finite within `[-0.48, +0.48]`.
pub fn enforce_contour_validity(af: &mut AirfoilProfile) {
    let n = af.x.len().min(af.y.len());
    if n < 5 {
        return;
    }
    af.x.truncate(n);
    af.y.truncate(n);

    let le = af.le_index.clamp(2, n - 3);
    af.le_index = le;
    af.x[0] = 1.0;
    af.x[le] = 0.0;
    af.x[n - 1] = 1.0;

    for yv in &mut af.y {
        if !yv.is_finite() {
            *yv = 0.0;
        } else {
            *yv = yv.clamp(-0.48, 0.48);
        }
    }

    // Lower branch: index 0 (x=1) down to le (x=0) must satisfy x[i] < x[i-1]
    for i in 1..le {
        let upper_bound = (af.x[i - 1] - 0.0015).max(0.0015 * ((le - i) as f64));
        let lower_bound = 0.0012 * ((le - i) as f64);
        af.x[i] = af.x[i].clamp(lower_bound, upper_bound.max(lower_bound));
    }
    // Upper branch: index le (x=0) up to n-1 (x=1) must satisfy x[i] > x[i-1]
    let up_rem = (n - 1 - le).max(1);
    for i in (le + 1)..(n - 1) {
        let rem_to_te = (n - 1 - i) as f64;
        let lower_bound = af.x[i - 1] + 0.0015;
        let upper_bound = (1.0 - 0.0012 * rem_to_te).max(lower_bound);
        let _ = up_rem;
        af.x[i] = af.x[i].clamp(lower_bound.min(0.998), upper_bound.min(0.9985));
    }
}

/// Apply `(dx, dy)` shift to all `selected` vertices of `af` and re-enforce contour invariants.
pub fn shift_selected_points(
    af: &mut AirfoilProfile,
    selected: &BTreeSet<usize>,
    dx: f64,
    dy: f64,
) {
    let n = af.x.len().min(af.y.len());
    for &idx in selected {
        if idx < n {
            if idx != 0 && idx != af.le_index && idx + 1 != n {
                af.x[idx] += dx;
            }
            af.y[idx] += dy;
        }
    }
    enforce_contour_validity(af);
}

/// Apply 1-step Laplacian contour fairing (`0.25 * prev + 0.50 * cur + 0.25 * next`) to selected
/// interior points (or all interior points if fewer than 2 points are selected).
pub fn smooth_selected_points(af: &mut AirfoilProfile, selected: &BTreeSet<usize>) {
    let n = af.x.len().min(af.y.len());
    if n < 7 {
        return;
    }
    let old_y = af.y.clone();
    let smooth_all = selected.len() < 2;
    for i in 1..(n - 1) {
        if i == af.le_index {
            continue;
        }
        if smooth_all || selected.contains(&i) {
            af.y[i] = 0.25 * old_y[i - 1] + 0.50 * old_y[i] + 0.25 * old_y[i + 1];
        }
    }
    enforce_contour_validity(af);
}

/// Delete selected interior vertices while preserving at least 6 points on both lower and upper branches.
pub fn delete_selected_points(af: &mut AirfoilProfile, selected: &mut BTreeSet<usize>) -> usize {
    let n = af.x.len().min(af.y.len());
    if n <= 13 || selected.is_empty() {
        return 0;
    }
    let mut lower_kept = af.le_index; // interior count + TE
    let mut upper_kept = n - 1 - af.le_index;
    let mut keep_mask = vec![true; n];
    let mut removed = 0usize;

    for &idx in selected.iter() {
        if idx == 0 || idx == af.le_index || idx + 1 >= n {
            continue;
        }
        if idx < af.le_index && lower_kept > 6 {
            keep_mask[idx] = false;
            lower_kept -= 1;
            removed += 1;
        } else if idx > af.le_index && upper_kept > 6 {
            keep_mask[idx] = false;
            upper_kept -= 1;
            removed += 1;
        }
    }

    if removed > 0 {
        let mut new_x = Vec::with_capacity(n - removed);
        let mut new_y = Vec::with_capacity(n - removed);
        let mut new_le = 0usize;
        for (i, &keep) in keep_mask.iter().enumerate().take(n) {
            if i == af.le_index {
                new_le = new_x.len();
            }
            if keep {
                new_x.push(af.x[i]);
                new_y.push(af.y[i]);
            }
        }
        af.x = new_x;
        af.y = new_y;
        af.le_index = new_le;
        selected.clear();
        enforce_contour_validity(af);
    }
    removed
}

/// Scale airfoil thickness about its mean camber line by `factor` (e.g. `1.05` or `0.95`).
pub fn scale_airfoil_thickness(af: &mut AirfoilProfile, factor: f64) {
    let n = af.x.len().min(af.y.len());
    if n < 7 {
        return;
    }
    let ts: Vec<f64> = (0..33)
        .map(|i| 0.5 * (1.0 - ((i as f64) * std::f64::consts::PI / 32.0).cos()))
        .collect();
    let (_, ry) = resample_airfoil_contour(&af.x, &af.y, &ts);
    let camber_at = |xq: f64| -> f64 {
        if ry.len() != 2 * ts.len() - 1 {
            return 0.0;
        }
        let m = ts.len();
        let x = xq.clamp(0.0, 1.0);
        let pos = ts
            .windows(2)
            .position(|w| x >= w[0] && x <= w[1])
            .unwrap_or(m - 2);
        let span = (ts[pos + 1] - ts[pos]).max(1.0e-9);
        let u = ((x - ts[pos]) / span).clamp(0.0, 1.0);
        let yl0 = ry[m - 1 - pos];
        let yl1 = ry[m - 2 - pos];
        let yu0 = if pos == 0 { ry[m - 1] } else { ry[m - 1 + pos] };
        let yu1 = ry[m + pos];
        let yl = yl0 + (yl1 - yl0) * u;
        let yu = yu0 + (yu1 - yu0) * u;
        0.5 * (yu + yl)
    };

    for i in 0..n {
        let yc = camber_at(af.x[i]);
        af.y[i] = yc + (af.y[i] - yc) * factor;
    }
    enforce_contour_validity(af);
}

/// Compute approximate `(max_thickness_pct, max_camber_pct)` of an `AirfoilProfile`.
pub fn airfoil_thickness_and_camber_pct(af: &AirfoilProfile) -> (f64, f64) {
    if af.x.len() < 5 {
        return (0.0, 0.0);
    }
    let ts: Vec<f64> = (0..41)
        .map(|i| 0.5 * (1.0 - ((i as f64) * std::f64::consts::PI / 40.0).cos()))
        .collect();
    let (_, ry) = resample_airfoil_contour(&af.x, &af.y, &ts);
    let m = ts.len();
    if ry.len() != 2 * m - 1 {
        return (0.0, 0.0);
    }
    let mut max_t: f64 = 0.0;
    let mut max_c: f64 = 0.0;
    for i in 0..m {
        let yl = ry[m - 1 - i];
        let yu = if i == 0 { ry[m - 1] } else { ry[m - 1 + i] };
        max_t = max_t.max(yu - yl);
        let c = 0.5 * (yu + yl);
        if c.abs() > max_c.abs() {
            max_c = c;
        }
    }
    (max_t * 100.0, max_c * 100.0)
}

fn wings_using_airfoil(input: &PansymInput, af_id: i32) -> Vec<String> {
    let mut names = Vec::new();
    for el in &input.elements {
        if let ElementSpec::Wing(w) = el {
            if w.sections.iter().any(|s| s.airfoil_id.abs() == af_id) {
                let title = w.name.trim().trim_start_matches('#').trim();
                names.push(if title.is_empty() {
                    format!("Wing #{}", w.id)
                } else {
                    format!("#{} {title}", w.id)
                });
            }
        }
    }
    names
}

/// Render the full interactive **2D Airfoil Studio** tab.
pub fn show_airfoil_studio_tab(
    ui: &mut Ui,
    input: &mut PansymInput,
    state: &mut AirfoilStudioState,
    solver_busy: bool,
) -> AirfoilStudioAction {
    let mut action = AirfoilStudioAction::default();

    if input.airfoils.is_empty() {
        ui.horizontal(|ui| {
            ui.colored_label(
                Color32::from_rgb(255, 200, 110),
                "ℹ This model currently has no IT=0 airfoil cards.",
            );
            if ui.button("➕ Create NACA 4415 Airfoil (#1)").clicked() {
                input
                    .airfoils
                    .push(generate_naca_4digit(1, 4.0, 40.0, 15.0, 33));
                state.select_airfoil(1);
                action.geometry_modified = true;
            }
        });
        return action;
    }

    if !input.airfoils.iter().any(|a| a.id == state.active_airfoil_id) {
        if let Some(first_id) = input.airfoils.first().map(|a| a.id) {
            state.select_airfoil(first_id);
        }
    }

    // Top row: Airfoil selector, Name editor, New, Import/Export .dat, Undo/Redo, Solve
    let airfoil_labels: Vec<(i32, String)> = input
        .airfoils
        .iter()
        .map(|a| {
            let (t_pct, c_pct) = airfoil_thickness_and_camber_pct(a);
            (
                a.id,
                format!(
                    "NP #{} — {} ({} pts, t/c={:.1}%, f/c={:.1}%)",
                    a.id,
                    a.name.trim(),
                    a.x.len(),
                    t_pct,
                    c_pct
                ),
            )
        })
        .collect();

    let current_label = airfoil_labels
        .iter()
        .find(|(id, _)| *id == state.active_airfoil_id)
        .map(|(_, s)| s.clone())
        .unwrap_or_else(|| format!("NP #{}", state.active_airfoil_id));

    ui.horizontal_wrapped(|ui| {
        ui.strong("Airfoil:");
        egui::ComboBox::from_id_salt("kse_airfoil_studio_selector")
            .width(290.0)
            .selected_text(current_label)
            .show_ui(ui, |ui| {
                for (id, lbl) in &airfoil_labels {
                    if ui
                        .selectable_label(*id == state.active_airfoil_id, lbl)
                        .clicked()
                    {
                        state.select_airfoil(*id);
                    }
                }
            });

        if ui
            .button("➕ New")
            .on_hover_text("Create a new IT=0 airfoil card in this deck")
            .clicked()
        {
            let next_id = input
                .airfoils
                .iter()
                .map(|a| a.id)
                .max()
                .unwrap_or(0)
                .saturating_add(1);
            let new_af = generate_naca_4digit(
                next_id,
                state.naca_camber_pct,
                state.naca_pos_pct,
                state.naca_thickness_pct,
                state.naca_half_points,
            );
            input.airfoils.push(new_af);
            state.select_airfoil(next_id);
            state.last_note = format!("Added new Airfoil NP #{next_id}");
            action.geometry_modified = true;
        }

        if ui
            .button("📂 Import .dat...")
            .on_hover_text("Import UIUC Selig or Lednicer .dat airfoil coordinates into the active NP card")
            .clicked()
        {
            action.request_import_dat = true;
        }
        if ui
            .button("💾 Export .dat...")
            .on_hover_text("Export the active airfoil contour to a standard UIUC Selig .dat file")
            .clicked()
        {
            action.request_export_dat = true;
        }

        ui.separator();

        let can_undo = !state.undo_stack.is_empty();
        let can_redo = !state.redo_stack.is_empty();
        if ui
            .add_enabled(can_undo, egui::Button::new("↺ Undo"))
            .on_hover_text("Undo last airfoil edit (Ctrl+Z)")
            .clicked()
        {
            if let Some(af) = input
                .airfoils
                .iter_mut()
                .find(|a| a.id == state.active_airfoil_id)
            {
                if state.undo(af) {
                    action.geometry_modified = true;
                }
            }
        }
        if ui
            .add_enabled(can_redo, egui::Button::new("▶ Redo"))
            .on_hover_text("Redo airfoil edit (Ctrl+Y)")
            .clicked()
        {
            if let Some(af) = input
                .airfoils
                .iter_mut()
                .find(|a| a.id == state.active_airfoil_id)
            {
                if state.redo(af) {
                    action.geometry_modified = true;
                }
            }
        }

        ui.toggle_value(&mut state.exaggerate_y, "🔍 2.5x Y-Zoom")
            .on_hover_text("Magnify vertical y/c axis 2.5x for precision contour point fairing");

        ui.separator();
        if ui
            .add_enabled(
                !solver_busy,
                egui::Button::new(
                    RichText::new("▶ Solve Updated Wing")
                        .strong()
                        .color(Color32::from_rgb(125, 240, 175)),
                ),
            )
            .clicked()
        {
            action.request_run_solver = true;
        }
    });

    let used_by = wings_using_airfoil(input, state.active_airfoil_id);
    let Some(af) = input
        .airfoils
        .iter_mut()
        .find(|a| a.id == state.active_airfoil_id)
    else {
        return action;
    };
    state.clamp_selection(af.x.len());

    // Keyboard shortcuts inside 2D Airfoil Studio when no text box has keyboard focus
    let text_focused = ui.ctx().memory(|m| m.focused().is_some());
    if !text_focused {
        let (ctrl_z, ctrl_y, ctrl_a, del_key, shift_held, arrow_dx, arrow_dy) =
            ui.ctx().input(|i| {
                let cmd = i.modifiers.command || i.modifiers.ctrl;
                let z = cmd && !i.modifiers.shift && i.key_pressed(egui::Key::Z);
                let y = (cmd && i.key_pressed(egui::Key::Y))
                    || (cmd && i.modifiers.shift && i.key_pressed(egui::Key::Z));
                let a = cmd && i.key_pressed(egui::Key::A);
                let del = i.key_pressed(egui::Key::Delete) || i.key_pressed(egui::Key::Backspace);
                let step = if i.modifiers.shift { 0.0050 } else { 0.0005 };
                let mut dx = 0.0;
                let mut dy = 0.0;
                if i.key_pressed(egui::Key::ArrowLeft) {
                    dx -= step;
                }
                if i.key_pressed(egui::Key::ArrowRight) {
                    dx += step;
                }
                if i.key_pressed(egui::Key::ArrowUp) {
                    dy += step;
                }
                if i.key_pressed(egui::Key::ArrowDown) {
                    dy -= step;
                }
                (z, y, a, del, i.modifiers.shift, dx, dy)
            });

        let _ = shift_held;
        if (ctrl_z && state.undo(af)) || (ctrl_y && state.redo(af)) {
            action.geometry_modified = true;
        } else if ctrl_a {
            state.selected_indices = (0..af.x.len()).collect();
        } else if del_key && !state.selected_indices.is_empty() {
            let snap = af.clone();
            let removed = delete_selected_points(af, &mut state.selected_indices);
            if removed > 0 {
                state.push_undo_snapshot(&snap);
                state.last_note = format!("Deleted {removed} interior contour point(s)");
                action.geometry_modified = true;
            }
        } else if (arrow_dx != 0.0 || arrow_dy != 0.0) && !state.selected_indices.is_empty() {
            let snap = af.clone();
            state.push_undo_snapshot(&snap);
            shift_selected_points(af, &state.selected_indices, arrow_dx, arrow_dy);
            action.geometry_modified = true;
        }
    }

    let avail_w = ui.available_width();
    let avail_h = (ui.available_height() - 4.0).max(160.0);
    let right_w = 325.0_f32.min(avail_w * 0.38).max(240.0);
    let canvas_w = (avail_w - right_w - 14.0).max(240.0);

    ui.allocate_ui_with_layout(
        Vec2::new(avail_w, avail_h),
        egui::Layout::left_to_right(egui::Align::Min),
        |ui| {
            // LEFT: Interactive 2D Airfoil Contour Canvas
            ui.vertical(|ui| {
                ui.set_width(canvas_w);
                ui.set_min_height(avail_h);
                if draw_airfoil_canvas(ui, af, state, Vec2::new(canvas_w, avail_h)) {
                    action.geometry_modified = true;
                }
            });

            ui.separator();

            // RIGHT: Point Coordinates, Batch Tools & Parametric NACA Generator
            ui.vertical(|ui| {
                ui.set_width(right_w);
                ui.set_min_height(avail_h);
                egui::ScrollArea::vertical()
                    .id_salt("kse_airfoil_tools_scroll")
                    .auto_shrink([false, false])
                    .min_scrolled_height(avail_h)
                    .max_height(avail_h)
                    .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label("Name:");
                        if ui.text_edit_singleline(&mut af.name).changed() {
                            action.geometry_modified = true;
                        }
                    });
                    if !used_by.is_empty() {
                        ui.label(
                            RichText::new(format!("Used by: {}", used_by.join(", ")))
                                .small()
                                .color(Color32::from_rgb(135, 195, 250)),
                        );
                    }

                    ui.separator();
                    ui.label(
                        RichText::new(format!(
                            "Selection: {} / {} points",
                            state.selected_indices.len(),
                            af.x.len()
                        ))
                        .strong(),
                    );
                    ui.horizontal_wrapped(|ui| {
                        if ui.small_button("All (Ctrl+A)").clicked() {
                            state.selected_indices = (0..af.x.len()).collect();
                        }
                        if ui.small_button("Upper").clicked() {
                            state.selected_indices = (af.le_index..af.x.len()).collect();
                        }
                        if ui.small_button("Lower").clicked() {
                            state.selected_indices = (0..=af.le_index).collect();
                        }
                        if ui.small_button("Clear").clicked() {
                            state.selected_indices.clear();
                        }
                    });

                    // Exact numeric coordinates when 1 point is selected
                    if state.selected_indices.len() == 1 {
                        if let Some(&idx) = state.selected_indices.iter().next() {
                            if idx < af.x.len() {
                                let role = if idx == af.le_index {
                                    "LE"
                                } else if idx == 0 || idx + 1 == af.x.len() {
                                    "TE"
                                } else if idx > af.le_index {
                                    "Upper"
                                } else {
                                    "Lower"
                                };
                                ui.horizontal(|ui| {
                                    ui.label(RichText::new(format!("#{idx} ({role}):")).small());
                                    let pinned_x =
                                        idx == 0 || idx == af.le_index || idx + 1 == af.x.len();
                                    let mut xv = af.x[idx];
                                    let mut yv = af.y[idx];
                                    let rx = ui.add_enabled(
                                        !pinned_x,
                                        egui::DragValue::new(&mut xv)
                                            .speed(0.001)
                                            .range(0.001..=0.999)
                                            .prefix("x="),
                                    );
                                    let ry = ui.add(
                                        egui::DragValue::new(&mut yv)
                                            .speed(0.001)
                                            .range(-0.45..=0.45)
                                            .prefix("y="),
                                    );
                                    if rx.changed() || ry.changed() {
                                        let snap = af.clone();
                                        state.push_undo_snapshot(&snap);
                                        if !pinned_x {
                                            af.x[idx] = xv;
                                        }
                                        af.y[idx] = yv;
                                        enforce_contour_validity(af);
                                        action.geometry_modified = true;
                                    }
                                });
                            }
                        }
                    }

                    ui.horizontal_wrapped(|ui| {
                        if ui
                            .button("✨ Smooth")
                            .on_hover_text(
                                "Apply Laplacian fairing to selected points (or full contour if none selected)",
                            )
                            .clicked()
                        {
                            let snap = af.clone();
                            state.push_undo_snapshot(&snap);
                            smooth_selected_points(af, &state.selected_indices);
                            action.geometry_modified = true;
                        }
                        if ui
                            .add_enabled(
                                !state.selected_indices.is_empty() && af.x.len() > 13,
                                egui::Button::new("🗑 Delete Pts"),
                            )
                            .on_hover_text("Delete selected interior points (Del)")
                            .clicked()
                        {
                            let snap = af.clone();
                            let removed = delete_selected_points(af, &mut state.selected_indices);
                            if removed > 0 {
                                state.push_undo_snapshot(&snap);
                                action.geometry_modified = true;
                            }
                        }
                        if ui
                            .button("Thickness -5%")
                            .on_hover_text("Scale airfoil thickness by 0.95x")
                            .clicked()
                        {
                            let snap = af.clone();
                            state.push_undo_snapshot(&snap);
                            scale_airfoil_thickness(af, 0.95);
                            action.geometry_modified = true;
                        }
                        if ui
                            .button("Thickness +5%")
                            .on_hover_text("Scale airfoil thickness by 1.05x")
                            .clicked()
                        {
                            let snap = af.clone();
                            state.push_undo_snapshot(&snap);
                            scale_airfoil_thickness(af, 1.05);
                            action.geometry_modified = true;
                        }
                    });

                    ui.separator();
                    ui.strong("⚡ NACA 4-Digit Generator");
                    egui::Grid::new("kse_naca_gen_grid")
                        .num_columns(2)
                        .spacing([8.0, 3.0])
                        .show(ui, |ui| {
                            ui.label("Camber M:");
                            ui.add(
                                egui::Slider::new(&mut state.naca_camber_pct, 0.0..=9.0)
                                    .suffix("%"),
                            );
                            ui.end_row();

                            ui.label("Pos P:");
                            ui.add(
                                egui::Slider::new(&mut state.naca_pos_pct, 15.0..=75.0).suffix("%"),
                            );
                            ui.end_row();

                            ui.label("Thickness T:");
                            ui.add(
                                egui::Slider::new(&mut state.naca_thickness_pct, 4.0..=26.0)
                                    .suffix("%"),
                            );
                            ui.end_row();

                            ui.label("Points/side:");
                            ui.add(egui::Slider::new(&mut state.naca_half_points, 17..=55));
                            ui.end_row();
                        });

                    if ui
                        .button("⚡ Replace Active Airfoil with NACA")
                        .on_hover_text("Generate NACA 4-digit contour into the active NP card (undoable with Ctrl+Z)")
                        .clicked()
                    {
                        let snap = af.clone();
                        state.push_undo_snapshot(&snap);
                        *af = generate_naca_4digit(
                            af.id,
                            state.naca_camber_pct,
                            state.naca_pos_pct,
                            state.naca_thickness_pct,
                            state.naca_half_points,
                        );
                        state.selected_indices.clear();
                        action.geometry_modified = true;
                    }

                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(
                            "Tips: Ctrl+Click multi-select • Shift+Click range • Shift+Drag marquee box • Shift while dragging locks X or Y axis • Arrows nudge (Shift = 10x).",
                        )
                        .small()
                        .color(Color32::from_rgb(140, 154, 176)),
                    );
                });
            });
        },
    );

    action
}

fn draw_airfoil_canvas(
    ui: &mut Ui,
    af: &mut AirfoilProfile,
    state: &mut AirfoilStudioState,
    size: Vec2,
) -> bool {
    let mut modified = false;
    let (rect, response) = ui.allocate_exact_size(size, Sense::click_and_drag());
    let painter = ui.painter_at(rect);

    painter.rect_filled(rect, 6.0, Color32::from_rgb(14, 21, 33));
    painter.rect_stroke(
        rect,
        6.0,
        Stroke::new(1.0_f32, Color32::from_rgb(52, 72, 102)),
        egui::StrokeKind::Inside,
    );

    let pad_x = 34.0_f32;
    let inner_w = (rect.width() - 2.0 * pad_x).max(100.0);
    let y_zoom = if state.exaggerate_y { 2.5_f32 } else { 1.0_f32 };
    // Keep physically honest x-to-y proportions (times optional 2.5x Y-Zoom)
    let mut scale_x = inner_w;
    let mut scale_y = scale_x * y_zoom;
    let max_vis_y = 0.28_f32;
    if 2.0 * max_vis_y * scale_y > rect.height() - 24.0 {
        scale_y = ((rect.height() - 24.0) / (2.0 * max_vis_y)).max(40.0);
        if !state.exaggerate_y {
            scale_x = scale_y;
        }
    }

    let x0 = rect.center().x - 0.5 * scale_x;
    let y0 = rect.center().y;

    let to_screen = |xc: f64, yc: f64| -> Pos2 {
        Pos2::new(x0 + (xc as f32) * scale_x, y0 - (yc as f32) * scale_y)
    };
    let from_screen_delta = |dv: Vec2| -> (f64, f64) {
        (
            (dv.x / scale_x.max(1.0)) as f64,
            (-dv.y / scale_y.max(1.0)) as f64,
        )
    };

    // Background chord gridlines (x/c = 0.0, 0.25, 0.50, 0.75, 1.0 and y/c = -0.2..+0.2)
    for k in 0..=10 {
        let xc = k as f64 * 0.1;
        let px = to_screen(xc, 0.0).x;
        let col = if k == 0 || k == 10 {
            Color32::from_rgb(56, 78, 110)
        } else if k == 2 || k == 5 {
            Color32::from_rgb(38, 54, 78)
        } else {
            Color32::from_rgb(24, 35, 52)
        };
        painter.line_segment(
            [Pos2::new(px, rect.top() + 4.0), Pos2::new(px, rect.bottom() - 4.0)],
            Stroke::new(1.0_f32, col),
        );
    }
    for ky in -4..=4 {
        let yc = ky as f64 * 0.05;
        let py = to_screen(0.0, yc).y;
        if py > rect.top() + 4.0 && py < rect.bottom() - 4.0 {
            let col = if ky == 0 {
                Color32::from_rgb(76, 102, 142)
            } else {
                Color32::from_rgb(24, 35, 52)
            };
            painter.line_segment(
                [Pos2::new(rect.left() + 6.0, py), Pos2::new(rect.right() - 6.0, py)],
                Stroke::new(1.0_f32, col),
            );
        }
    }

    // Quarter-chord 0.25c aerodynamic center marker
    let qc = to_screen(0.25, 0.0);
    painter.circle_stroke(qc, 4.5, Stroke::new(1.2_f32, Color32::from_rgb(120, 165, 220)));

    // Smooth cubic-spline preview curve + mean camber curve
    let dense_ts: Vec<f64> = (0..65)
        .map(|i| 0.5 * (1.0 - ((i as f64) * std::f64::consts::PI / 64.0).cos()))
        .collect();
    let (_, dense_ry) = resample_airfoil_contour(&af.x, &af.y, &dense_ts);
    if dense_ry.len() == 2 * dense_ts.len() - 1 {
        let m = dense_ts.len();
        let mut up_pts = Vec::with_capacity(m);
        let mut lo_pts = Vec::with_capacity(m);
        let mut cam_pts = Vec::with_capacity(m);
        for i in 0..m {
            let yl = dense_ry[m - 1 - i];
            let yu = if i == 0 { dense_ry[m - 1] } else { dense_ry[m - 1 + i] };
            up_pts.push(to_screen(dense_ts[i], yu));
            lo_pts.push(to_screen(dense_ts[i], yl));
            cam_pts.push(to_screen(dense_ts[i], 0.5 * (yu + yl)));
        }
        for w in cam_pts.windows(2).step_by(2) {
            painter.line_segment(
                [w[0], w[1]],
                Stroke::new(1.1_f32, Color32::from_rgba_unmultiplied(150, 225, 160, 130)),
            );
        }
        painter.add(egui::Shape::line(
            up_pts,
            Stroke::new(2.2_f32, Color32::from_rgb(76, 185, 255)),
        ));
        painter.add(egui::Shape::line(
            lo_pts,
            Stroke::new(2.2_f32, Color32::from_rgb(255, 132, 90)),
        ));
    }

    // Screen positions & hover detection across all contour vertices
    let n = af.x.len().min(af.y.len());
    let screen_pts: Vec<Pos2> = (0..n).map(|i| to_screen(af.x[i], af.y[i])).collect();
    let pointer_pos = response.hover_pos().or_else(|| ui.ctx().pointer_interact_pos());

    let mut hovered_idx: Option<usize> = None;
    let mut best_dist = 13.5_f32;
    if let Some(mp) = pointer_pos {
        for (i, &sp) in screen_pts.iter().enumerate() {
            let d = sp.distance(mp);
            if d < best_dist {
                best_dist = d;
                hovered_idx = Some(i);
            }
        }
    }

    let modifiers = ui.ctx().input(|i| i.modifiers);

    // Handle click selection (Click, Ctrl+Click toggle, Shift+Click range)
    if response.clicked() {
        if let Some(idx) = hovered_idx {
            if modifiers.command || modifiers.ctrl {
                if !state.selected_indices.remove(&idx) {
                    state.selected_indices.insert(idx);
                }
                state.anchor_index = Some(idx);
            } else if modifiers.shift {
                let anchor = state.anchor_index.unwrap_or(idx);
                let lo = anchor.min(idx);
                let hi = anchor.max(idx);
                for k in lo..=hi {
                    state.selected_indices.insert(k);
                }
            } else {
                state.selected_indices.clear();
                state.selected_indices.insert(idx);
                state.anchor_index = Some(idx);
            }
        } else if !modifiers.shift && !modifiers.ctrl && !modifiers.command {
            state.selected_indices.clear();
        }
    }

    // Handle drag start (either vertex drag or Shift+Drag marquee box)
    if response.drag_started() {
        if let Some(idx) = hovered_idx {
            if !state.selected_indices.contains(&idx) {
                if !(modifiers.ctrl || modifiers.command || modifiers.shift) {
                    state.selected_indices.clear();
                }
                state.selected_indices.insert(idx);
                state.anchor_index = Some(idx);
            }
            state.dragging_vertex = Some(idx);
            state.drag_origin_screen = pointer_pos;
            state.drag_snapshot = Some(af.clone());
            state.drag_axis_lock = None;
            state.push_undo_snapshot(af);
        } else if modifiers.shift {
            state.marquee_origin = pointer_pos;
        }
    }

    // Active dragging: live group vertex translation (with Shift single-axis lock!) or marquee rectangle
    if response.dragged() {
        if let (Some(_v_idx), Some(origin_px), Some(ref snap), Some(cur_px)) = (
            state.dragging_vertex,
            state.drag_origin_screen,
            &state.drag_snapshot,
            pointer_pos,
        ) {
            let raw_px_delta = cur_px - origin_px;
            if modifiers.shift {
                if state.drag_axis_lock.is_none() && raw_px_delta.length() > 3.5 {
                    state.drag_axis_lock = Some(if raw_px_delta.y.abs() >= raw_px_delta.x.abs() {
                        DragAxisLock::VerticalOnly
                    } else {
                        DragAxisLock::HorizontalOnly
                    });
                }
            } else {
                state.drag_axis_lock = None;
            }

            let (mut dx_c, mut dy_c) = from_screen_delta(raw_px_delta);
            match state.drag_axis_lock {
                Some(DragAxisLock::VerticalOnly) => dx_c = 0.0,
                Some(DragAxisLock::HorizontalOnly) => dy_c = 0.0,
                None => {}
            }

            *af = snap.clone();
            shift_selected_points(af, &state.selected_indices, dx_c, dy_c);
            modified = true;
        } else if let (Some(m_start), Some(cur_px)) = (state.marquee_origin, pointer_pos) {
            let box_rect = Rect::from_two_pos(m_start, cur_px);
            painter.rect_filled(
                box_rect,
                2.0,
                Color32::from_rgba_unmultiplied(85, 175, 255, 38),
            );
            painter.rect_stroke(
                box_rect,
                2.0,
                Stroke::new(1.2_f32, Color32::from_rgb(105, 190, 255)),
                egui::StrokeKind::Inside,
            );
        }
    }

    if response.drag_stopped() {
        if let (Some(m_start), Some(end_px)) = (state.marquee_origin.take(), pointer_pos) {
            let box_rect = Rect::from_two_pos(m_start, end_px);
            for (i, &sp) in screen_pts.iter().enumerate() {
                if box_rect.contains(sp) {
                    state.selected_indices.insert(i);
                }
            }
        }
        state.dragging_vertex = None;
        state.drag_origin_screen = None;
        state.drag_snapshot = None;
        state.drag_axis_lock = None;
    }

    // Draw all contour control points (hovered vertex magnifies & glows!)
    for (i, &sp) in screen_pts.iter().enumerate() {
        let is_sel = state.selected_indices.contains(&i);
        let is_hov = hovered_idx == Some(i);
        let base_col = if i == af.le_index {
            Color32::from_rgb(120, 245, 170)
        } else if i > af.le_index {
            Color32::from_rgb(95, 195, 255)
        } else {
            Color32::from_rgb(255, 150, 105)
        };
        if is_hov {
            painter.circle_filled(sp, 8.0, Color32::from_rgba_unmultiplied(255, 225, 85, 95));
            painter.circle_filled(sp, 5.2, Color32::from_rgb(255, 230, 95));
        } else if is_sel {
            painter.circle_filled(sp, 5.5, Color32::from_rgb(255, 215, 65));
            painter.circle_stroke(sp, 6.5, Stroke::new(1.3_f32, Color32::WHITE));
        } else {
            painter.circle_filled(sp, 3.1, base_col);
        }
    }

    // HUD Coordinate & Thickness/Camber readout inside top-left / bottom-left of canvas
    let (t_pct, c_pct) = airfoil_thickness_and_camber_pct(af);
    let hud_top = format!(
        "{} (NP #{})  •  Max t/c = {:.2}%  •  Max camber = {:.2}%{}",
        af.name.trim(),
        af.id,
        t_pct,
        c_pct,
        match state.drag_axis_lock {
            Some(DragAxisLock::VerticalOnly) => "  •  [Shift: Y-Axis Locked]",
            Some(DragAxisLock::HorizontalOnly) => "  •  [Shift: X-Axis Locked]",
            None => "",
        }
    );
    painter.text(
        Pos2::new(rect.left() + 10.0, rect.top() + 8.0),
        egui::Align2::LEFT_TOP,
        hud_top,
        egui::FontId::proportional(12.5),
        Color32::from_rgb(210, 224, 244),
    );

    if let Some(h_idx) = hovered_idx {
        let branch = if h_idx == af.le_index {
            "Leading Edge"
        } else if h_idx == 0 || h_idx + 1 == n {
            "Trailing Edge"
        } else if h_idx > af.le_index {
            "Upper Surface"
        } else {
            "Lower Surface"
        };
        let coord_txt = format!(
            "Point #{h_idx} ({branch})  •  x/c = {:.5}  •  y/c = {:+.5}",
            af.x[h_idx], af.y[h_idx]
        );
        painter.text(
            Pos2::new(rect.left() + 10.0, rect.bottom() - 20.0),
            egui::Align2::LEFT_TOP,
            coord_txt,
            egui::FontId::monospace(12.0),
            Color32::from_rgb(255, 225, 105),
        );
    }

    modified
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_and_roundtrips_selig_and_lednicer_uiuc_dat_airfoils() {
        // 1. Generate NACA 2412, export as Selig .dat, and re-import
        let naca = generate_naca_4digit(3, 2.0, 40.0, 12.0, 25);
        assert_eq!(naca.name, "NACA 2412");
        let (t_pct, c_pct) = airfoil_thickness_and_camber_pct(&naca);
        assert!((t_pct - 12.0).abs() < 0.25, "t_pct={t_pct}");
        assert!((c_pct - 2.0).abs() < 0.15, "c_pct={c_pct}");

        let selig_dat = format_uiuc_airfoil_dat(&naca);
        let parsed_selig =
            parse_uiuc_airfoil_dat(&selig_dat, 7, "Fallback").expect("parse selig dat");
        assert_eq!(parsed_selig.id, 7);
        assert_eq!(parsed_selig.name, "NACA 2412");
        assert!((parsed_selig.x[parsed_selig.le_index]).abs() < 1.0e-8);
        let (t2, c2) = airfoil_thickness_and_camber_pct(&parsed_selig);
        assert!((t2 - t_pct).abs() < 0.15);
        assert!((c2 - c_pct).abs() < 0.15);

        // 2. Lednicer two-block format with count header
        let lednicer = "\
CLARK Y AIRFOIL
       7.       7.

  0.000000  0.000000
  0.100000  0.058000
  0.300000  0.088000
  0.500000  0.075000
  0.700000  0.051000
  0.900000  0.020000
  1.000000  0.000000

  0.000000  0.000000
  0.100000 -0.028000
  0.300000 -0.029000
  0.500000 -0.021000
  0.700000 -0.014000
  0.900000 -0.005000
  1.000000  0.000000
";
        let parsed_led =
            parse_uiuc_airfoil_dat(lednicer, 2, "ClarkY").expect("parse lednicer dat");
        assert_eq!(parsed_led.name, "CLARK Y AIRFOIL");
        assert_eq!(parsed_led.x.len(), 13);
        assert_eq!(parsed_led.le_index, 6);
        let (tl, cl) = airfoil_thickness_and_camber_pct(&parsed_led);
        assert!(tl > 10.5 && cl > 2.0);
    }

    #[test]
    fn multi_point_edit_smoothing_deletion_and_undo_redo_preserve_valid_contour() {
        let mut af = generate_naca_4digit(1, 4.0, 40.0, 15.0, 21);
        let orig_y = af.y.clone();
        let mut state = AirfoilStudioState::default();

        // Select 4 upper-surface points, push undo snapshot, shift vertically +0.01
        let mut sel: BTreeSet<usize> = (af.le_index + 3..af.le_index + 7).collect();
        state.push_undo_snapshot(&af);
        shift_selected_points(&mut af, &sel, 0.0, 0.012);
        assert!((af.y[af.le_index + 4] - orig_y[af.le_index + 4] - 0.012).abs() < 1.0e-7);

        // Smooth & Undo back to original
        state.push_undo_snapshot(&af);
        smooth_selected_points(&mut af, &sel);
        assert!(state.undo(&mut af));
        assert!(state.undo(&mut af));
        assert_eq!(af.y, orig_y);
        assert!(state.redo(&mut af));

        // Delete selected interior points safely
        let before_len = af.x.len();
        let removed = delete_selected_points(&mut af, &mut sel);
        assert_eq!(removed, 4);
        assert_eq!(af.x.len(), before_len - 4);
        assert!((af.x[af.le_index]).abs() < 1.0e-9);
    }

    #[test]
    fn parse_uiuc_airfoil_dat_rejects_corrupted_coordinate_lines_with_line_number() {
        let corrupt = "\
NACA 2412
1.0000 0.0000
0.5000 NOT_A_NUMBER
0.0000 0.0000
";
        let err = parse_uiuc_airfoil_dat(corrupt, 1, "Fallback").unwrap_err();
        assert!(
            err.contains("line 3"),
            "expected line 3 reported in error: {err}"
        );
    }
}
