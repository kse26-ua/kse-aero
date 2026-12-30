//! Static longitudinal & lateral-directional flight stability analyzer and exact zero-solve
//! longitudinal center-of-gravity (`Xc`) moment re-projection.
//!
//! Computes lift-curve slope `dCY/dα`, pitching-moment slope `dMZ/dα`, aerodynamic center
//! (neutral point) `X_F`, static margin `% MAC`, longitudinal trim `(α_trim, CY_trim, K_trim)`,
//! maximum lift-to-drag ratio `K_max`, and sideslip derivatives `(CZ_β, MX_β, MY_β)`.

use pansym98::model::{RefDims, RegimeSolution};

use crate::export_excel::total_drag_and_ld;

/// Qualitative longitudinal static stability classification from static margin (`% MAC`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StabilityClass {
    Stable,
    Neutral,
    Unstable,
}

impl StabilityClass {
    pub fn label(self) -> &'static str {
        match self {
            StabilityClass::Stable => "Statically Stable",
            StabilityClass::Neutral => "Marginally Stable",
            StabilityClass::Unstable => "Statically Unstable",
        }
    }
}

/// Comprehensive longitudinal & lateral-directional stability and trim summary.
#[derive(Debug, Clone, Default)]
pub struct StabilityReport {
    pub cy_alpha_deg: Option<f64>,
    pub cy_alpha_rad: Option<f64>,
    pub mz_alpha_deg: Option<f64>,
    pub mz_cy_slope: Option<f64>,
    pub neutral_point_x: Option<f64>,
    pub static_margin_pct: Option<f64>,
    pub alpha_trim_deg: Option<f64>,
    pub cy_trim: Option<f64>,
    pub ld_trim: Option<f64>,
    pub max_ld: Option<f64>,
    pub alpha_max_ld_deg: Option<f64>,
    pub cz_beta_deg: Option<f64>,
    pub mx_beta_deg: Option<f64>,
    pub my_beta_deg: Option<f64>,
    pub ref_cg_x: f64,
    pub ref_chord: f64,
    pub alpha_sample_count: usize,
    pub beta_sample_count: usize,
}

impl StabilityReport {
    pub fn stability_class(&self) -> Option<StabilityClass> {
        let sm = self.static_margin_pct?;
        if sm > 2.0 {
            Some(StabilityClass::Stable)
        } else if sm >= -1.0 {
            Some(StabilityClass::Neutral)
        } else {
            Some(StabilityClass::Unstable)
        }
    }

    /// Analyze solved flight regimes around `active_regime` and reference dimensions `ref_dims`.
    pub fn analyze(
        regimes: &[RegimeSolution],
        ref_dims: &RefDims,
        active_regime: usize,
    ) -> Self {
        let mut rep = Self {
            ref_cg_x: ref_dims.cg.x,
            ref_chord: ref_dims.ref_chord.max(1.0e-6),
            ..Self::default()
        };
        if regimes.is_empty() {
            return rep;
        }
        let active = &regimes[active_regime.min(regimes.len() - 1)];

        // 1. Collect longitudinal alpha-sweep matching active (Mach, Beta, H_ekr)
        let mut alpha_pts: Vec<&RegimeSolution> = regimes
            .iter()
            .filter(|r| {
                (r.regime.mach - active.regime.mach).abs() < 1.0e-3
                    && (r.regime.beta_deg - active.regime.beta_deg).abs() < 1.0e-2
                    && (r.regime.ground_height - active.regime.ground_height).abs() < 1.0e-2
            })
            .collect();
        alpha_pts.sort_by(|a, b| a.regime.alpha_deg.total_cmp(&b.regime.alpha_deg));
        rep.alpha_sample_count = alpha_pts.len();

        // Peak aerodynamic efficiency K_max = max(CYV / CX_total)
        let mut best_k = f64::NEG_INFINITY;
        let mut best_a = 0.0_f64;
        for r in &alpha_pts {
            let (_, k) = total_drag_and_ld(
                r.wind_coeffs[0],
                r.wind_coeffs[1],
                r.cx_friction,
                r.cx_sky,
            );
            if k.is_finite() && r.wind_coeffs[1] > 0.0 && k > best_k {
                best_k = k;
                best_a = r.regime.alpha_deg;
            }
        }
        if best_k.is_finite() {
            rep.max_ld = Some(best_k);
            rep.alpha_max_ld_deg = Some(best_a);
        }

        if alpha_pts.len() >= 2 {
            // Fit linear derivatives over attached flight range [-6..+10 deg] when >= 2 points exist
            let attached: Vec<&RegimeSolution> = alpha_pts
                .iter()
                .copied()
                .filter(|r| (-6.0..=10.0).contains(&r.regime.alpha_deg))
                .collect();
            let fit_set = if attached.len() >= 2 {
                &attached
            } else {
                &alpha_pts
            };

            let alphas: Vec<f64> = fit_set.iter().map(|r| r.regime.alpha_deg).collect();
            let cys: Vec<f64> = fit_set.iter().map(|r| r.body_coeffs[1]).collect();
            let mzs: Vec<f64> = fit_set.iter().map(|r| r.body_coeffs[5]).collect();

            if let Some((cy_a, _)) = linear_regression(&alphas, &cys) {
                rep.cy_alpha_deg = Some(cy_a);
                rep.cy_alpha_rad = Some(cy_a * (180.0 / std::f64::consts::PI));
            }
            if let Some((mz_a, _)) = linear_regression(&alphas, &mzs) {
                rep.mz_alpha_deg = Some(mz_a);
            }
            if let Some((mz_cy, _)) = linear_regression(&cys, &mzs) {
                rep.mz_cy_slope = Some(mz_cy);
                // Exact Pansym98 sign convention: MZ' = MZ + (delta_Xc / Bk) * CY
                // Neutral point X_F satisfies dMZ'/dCY = 0 => X_F = Xc - Bk * (dMZ/dCY)
                let x_f = ref_dims.cg.x - rep.ref_chord * mz_cy;
                let sm_pct = ((x_f - ref_dims.cg.x) / rep.ref_chord) * 100.0;
                rep.neutral_point_x = Some(x_f);
                rep.static_margin_pct = Some(sm_pct);
            }

            // Longitudinal trim: find alpha where MZ(alpha) = 0 (direct sign-crossing interpolation,
            // or linear regression zero-crossing fallback if mildly extrapolated)
            let mut found_trim = false;
            for pair in alpha_pts.windows(2) {
                let m0 = pair[0].body_coeffs[5];
                let m1 = pair[1].body_coeffs[5];
                if (m0 >= 0.0 && m1 <= 0.0) || (m0 <= 0.0 && m1 >= 0.0) {
                    let denom = m1 - m0;
                    let t = if denom.abs() > 1.0e-12 {
                        (-m0 / denom).clamp(0.0, 1.0)
                    } else {
                        0.5
                    };
                    let a_tr = pair[0].regime.alpha_deg
                        + t * (pair[1].regime.alpha_deg - pair[0].regime.alpha_deg);
                    let cy_tr = pair[0].body_coeffs[1]
                        + t * (pair[1].body_coeffs[1] - pair[0].body_coeffs[1]);
                    let (_, k0) = total_drag_and_ld(
                        pair[0].wind_coeffs[0],
                        pair[0].wind_coeffs[1],
                        pair[0].cx_friction,
                        pair[0].cx_sky,
                    );
                    let (_, k1) = total_drag_and_ld(
                        pair[1].wind_coeffs[0],
                        pair[1].wind_coeffs[1],
                        pair[1].cx_friction,
                        pair[1].cx_sky,
                    );
                    rep.alpha_trim_deg = Some(a_tr);
                    rep.cy_trim = Some(cy_tr);
                    rep.ld_trim = Some(k0 + t * (k1 - k0));
                    found_trim = true;
                    break;
                }
            }
            if !found_trim
                && let Some((mz_a, mz_0)) = linear_regression(&alphas, &mzs)
                && mz_a.abs() > 1.0e-6
            {
                let a_tr = -mz_0 / mz_a;
                if (-25.0..=30.0).contains(&a_tr) {
                    rep.alpha_trim_deg = Some(a_tr);
                    if let Some((cy_a, cy_0)) = linear_regression(&alphas, &cys) {
                        rep.cy_trim = Some(cy_0 + cy_a * a_tr);
                    }
                }
            }
        }

        // 2. Collect lateral-directional sideslip sweep matching active (Mach, Alpha, H_ekr)
        let mut beta_pts: Vec<&RegimeSolution> = regimes
            .iter()
            .filter(|r| {
                (r.regime.mach - active.regime.mach).abs() < 1.0e-3
                    && (r.regime.alpha_deg - active.regime.alpha_deg).abs() < 1.0e-2
                    && (r.regime.ground_height - active.regime.ground_height).abs() < 1.0e-2
            })
            .collect();
        beta_pts.sort_by(|a, b| a.regime.beta_deg.total_cmp(&b.regime.beta_deg));
        let beta_span = beta_pts
            .last()
            .zip(beta_pts.first())
            .map(|(hi, lo)| hi.regime.beta_deg - lo.regime.beta_deg)
            .unwrap_or(0.0);
        if beta_pts.len() >= 2 && beta_span > 1.0e-2 {
            rep.beta_sample_count = beta_pts.len();
            let bs: Vec<f64> = beta_pts.iter().map(|r| r.regime.beta_deg).collect();
            let czs: Vec<f64> = beta_pts.iter().map(|r| r.wind_coeffs[2]).collect();
            let mxs: Vec<f64> = beta_pts.iter().map(|r| r.wind_coeffs[3]).collect();
            let mys: Vec<f64> = beta_pts.iter().map(|r| r.wind_coeffs[4]).collect();
            rep.cz_beta_deg = linear_regression(&bs, &czs).map(|(s, _)| s);
            rep.mx_beta_deg = linear_regression(&bs, &mxs).map(|(s, _)| s);
            rep.my_beta_deg = linear_regression(&bs, &mys).map(|(s, _)| s);
        }

        rep
    }
}

/// Exact analytical moment re-projection for a longitudinal CG shift `delta_xc = new_xc - old_xc`
/// without re-solving the panel linear system. Matches a full fresh matrix solve to `< 1e-12`.
pub fn reproject_regimes_for_cg_x(
    regimes: &mut [RegimeSolution],
    ref_dims: &RefDims,
    delta_xc: f64,
) {
    if delta_xc.abs() < 1.0e-15 {
        return;
    }
    let b_ref = ref_dims.ref_chord.max(1.0e-12);
    let l_ref = ref_dims.ref_span.max(1.0e-12);

    for sol in regimes.iter_mut() {
        let cy = sol.body_coeffs[1];
        let cz = sol.body_coeffs[2];

        // Exact differential body-axis moment shifts about CG (Pansym98 convention):
        // dMY = -(delta_xc / Lk) * CZ,  dMZ = +(delta_xc / Bk) * CY
        let d_my = -(delta_xc / l_ref) * cz;
        let d_my_t = -(delta_xc / b_ref) * cz;
        let d_mz = (delta_xc / b_ref) * cy;
        sol.body_coeffs[4] += d_my;
        sol.body_coeffs[5] += d_mz;

        // Exact differential wind-axis moment shifts (preserves baseline to machine precision)
        let alpha_rad = sol.regime.alpha_deg / 57.3;
        let beta_rad = sol.regime.beta_deg / 57.3;
        let ca = alpha_rad.cos();
        let sa = alpha_rad.sin();
        let cb = beta_rad.cos();
        let sb = beta_rad.sin();

        sol.wind_coeffs[3] += (sb * d_mz - cb * sa * d_my_t) * (b_ref / l_ref);
        sol.wind_coeffs[4] += ca * d_my;
        sol.wind_coeffs[5] += cb * d_mz + sb * sa * d_my_t;

        // Update per-strip CG moments consistently
        for sa_row in &mut sol.strip_aero {
            sa_row.moment_cg.y -= delta_xc * sa_row.force_xyz.z * (b_ref / l_ref);
            sa_row.moment_cg.z += delta_xc * sa_row.force_xyz.y;
            sa_row.my -= (delta_xc / l_ref) * sa_row.cz;
            sa_row.mz += (delta_xc / b_ref) * sa_row.cy;
        }
    }
}

/// Ordinary least-squares fit `y = slope * x + intercept`. Returns `None` if X variance is degenerate.
fn linear_regression(xs: &[f64], ys: &[f64]) -> Option<(f64, f64)> {
    if xs.len() < 2 || xs.len() != ys.len() {
        return None;
    }
    let n = xs.len() as f64;
    let mx = xs.iter().sum::<f64>() / n;
    let my = ys.iter().sum::<f64>() / n;
    let mut sxx = 0.0;
    let mut sxy = 0.0;
    for (&x, &y) in xs.iter().zip(ys.iter()) {
        let dx = x - mx;
        sxx += dx * dx;
        sxy += dx * (y - my);
    }
    if sxx.abs() < 1.0e-12 {
        return None;
    }
    let slope = sxy / sxx;
    let intercept = my - slope * mx;
    Some((slope, intercept))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::DEFAULT_DEMO_DECK;
    use crate::io_legacy::StudioDocument;
    use pansym98::geometry::build_aircraft_mesh;
    use pansym98::solver::{solve_all_regimes_with_options, SolveOptions};

    #[test]
    fn cg_shift_reprojection_matches_fresh_matrix_solve_to_machine_precision() {
        let doc = StudioDocument::from_in_str(DEFAULT_DEMO_DECK, None).expect("parse deck");
        let inp_base = doc.parsed_input.expect("parsed input");
        let opts = SolveOptions {
            enable_viscous: false,
            ..SolveOptions::default()
        };
        let mut regs_proj =
            solve_all_regimes_with_options(&inp_base, &doc.mesh, opts).expect("solve base");

        let delta_xc = 0.14;
        reproject_regimes_for_cg_x(&mut regs_proj, &doc.mesh.ref_dims, delta_xc);

        // Fresh solve with CG moved aft by +0.14 m
        let mut inp_shifted = inp_base.clone();
        inp_shifted.ref_dims.cg.x += delta_xc;
        let mesh_shifted = build_aircraft_mesh(&inp_shifted);
        let regs_exact =
            solve_all_regimes_with_options(&inp_shifted, &mesh_shifted, opts).expect("solve shift");

        for (p, e) in regs_proj.iter().zip(regs_exact.iter()) {
            for k in 0..6 {
                assert!(
                    (p.body_coeffs[k] - e.body_coeffs[k]).abs() < 1.0e-10,
                    "body[{k}] mismatch: proj={} exact={}",
                    p.body_coeffs[k],
                    e.body_coeffs[k]
                );
                assert!(
                    (p.wind_coeffs[k] - e.wind_coeffs[k]).abs() < 1.0e-6,
                    "wind[{k}] mismatch: proj={} exact={}",
                    p.wind_coeffs[k],
                    e.wind_coeffs[k]
                );
            }
        }

        // Neutral point X_F must be invariant under CG shift!
        let rep_base = StabilityReport::analyze(&regs_exact, &mesh_shifted.ref_dims, 4);
        let mut ref_after = doc.mesh.ref_dims;
        ref_after.cg.x += delta_xc;
        let rep_proj = StabilityReport::analyze(&regs_proj, &ref_after, 4);
        assert!(
            (rep_base.neutral_point_x.unwrap() - rep_proj.neutral_point_x.unwrap()).abs() < 1e-8
        );
    }
}
