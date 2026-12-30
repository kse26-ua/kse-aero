//! Native `.xlsx` Excel workbook and `.csv` / TSV aerodynamic polar exporters.
//!
//! Generates multi-sheet `.xlsx` files (`Polar`, `Strip_Loads`, `Panel_Cp`) complete
//! with formatted headers and embedded native Excel scatter charts (`Cy(Alpha)`,
//! `Cy(Cx)`, `Mz(Alpha)`, and spanwise `Cy(z)`) with zero dependency on Microsoft Excel.

use std::fmt::Write as _;
use std::fs;
use std::path::Path;

use pansym98::model::RegimeSolution;
use rust_xlsxwriter::{Chart, ChartType, Color, Format, FormatAlign, Workbook};

use crate::io_legacy::StudioDocument;
use crate::structural::{compute_wing_structural_loads, StructuralLoadConfig};

/// Compute total drag `CX_total` (wind-axis pressure drag + profile/friction drag) and `K = CYV / CX_total`.
pub fn total_drag_and_ld(
    wind_cxv: f64,
    wind_cyv: f64,
    cx_friction: f64,
    cx_sky: f64,
) -> (f64, f64) {
    let visc_add = if cx_sky > 1.0e-6 {
        cx_sky
    } else {
        cx_friction
    };
    let cx_tot = wind_cxv + visc_add;
    let k = if cx_tot.abs() > 1.0e-5 {
        wind_cyv / cx_tot
    } else {
        0.0
    };
    (cx_tot, k)
}

/// Export all solved flight regimes, active-regime spanwise loads, structural wing-beam loads,
/// and active-regime panel pressure table into a multi-sheet `.xlsx` workbook with embedded charts.
pub fn export_xlsx(doc: &StudioDocument, active_regime: usize, path: &Path) -> Result<(), String> {
    export_xlsx_with_structural(doc, active_regime, &StructuralLoadConfig::default(), path)
}

/// Export multi-sheet `.xlsx` workbook using an explicit [`StructuralLoadConfig`] for the
/// `Structural_Loads` shear/bending/torsion worksheet.
pub fn export_xlsx_with_structural(
    doc: &StudioDocument,
    active_regime: usize,
    struct_cfg: &StructuralLoadConfig,
    path: &Path,
) -> Result<(), String> {
    if doc.regimes.is_empty() {
        return Err("No solved regimes available for Excel export (run the solver first)".into());
    }

    let mut workbook = Workbook::new();

    let title_fmt = Format::new().set_bold().set_font_size(13.0);
    let hdr_fmt = Format::new()
        .set_bold()
        .set_align(FormatAlign::Center)
        .set_background_color(Color::RGB(0x1E3A5F))
        .set_font_color(Color::White);
    let num4 = Format::new().set_num_format("0.0000");
    let num5 = Format::new().set_num_format("0.00000");

    // =========================================================================
    // Sheet 1: Polar Summary + Embedded Charts
    // =========================================================================
    {
        let ws = workbook.add_worksheet();
        ws.set_name("Polar").map_err(|e| e.to_string())?;

        ws.write_with_format(0, 0, format!("KSE Aero — {}", doc.title), &title_fmt)
            .map_err(|e| e.to_string())?;
        let rd = &doc.mesh.ref_dims;
        let full_sk = if doc.mesh.symmetry > 0 {
            rd.ref_area * 2.0
        } else {
            rd.ref_area
        };
        ws.write_string(
            1,
            0,
            format!(
                "Sk = {:.4}   Bk = {:.4}   Lk = {:.4}   CG = ({:.4}, {:.4}, {:.4})",
                full_sk, rd.ref_chord, rd.ref_span, rd.cg.x, rd.cg.y, rd.cg.z
            ),
        )
        .map_err(|e| e.to_string())?;

        let headers = [
            "#", "Mach", "Alpha", "Beta", "CX", "CY", "CZ", "MX", "MY", "MZ", "CXV", "CYV", "CZV",
            "MXV", "MYV", "MZV", "CX_TREN", "CX_SK_Y", "CX_TOTAL", "CXIND", "CYIND", "LAMBDAEF",
            "K_LD",
        ];
        let hdr_row = 3_u32;
        for (c, &h) in headers.iter().enumerate() {
            ws.write_with_format(hdr_row, c as u16, h, &hdr_fmt)
                .map_err(|e| e.to_string())?;
            ws.set_column_width(c as u16, if c == 0 { 5.0 } else { 11.5 })
                .map_err(|e| e.to_string())?;
        }

        for (r_idx, sol) in doc.regimes.iter().enumerate() {
            let row = hdr_row + 1 + (r_idx as u32);
            let (cx_tot, k_ld) = total_drag_and_ld(
                sol.wind_coeffs[0],
                sol.wind_coeffs[1],
                sol.cx_friction,
                sol.cx_sky,
            );
            ws.write_number(row, 0, (r_idx + 1) as f64)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 1, sol.regime.mach, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 2, sol.regime.alpha_deg, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 3, sol.regime.beta_deg, &num4)
                .map_err(|e| e.to_string())?;
            for k in 0..6 {
                ws.write_number_with_format(row, (4 + k) as u16, sol.body_coeffs[k], &num5)
                    .map_err(|e| e.to_string())?;
                ws.write_number_with_format(row, (10 + k) as u16, sol.wind_coeffs[k], &num5)
                    .map_err(|e| e.to_string())?;
            }
            ws.write_number_with_format(row, 16, sol.cx_friction, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 17, sol.cx_sky, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 18, cx_tot, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 19, sol.cx_ind, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 20, sol.cy_ind, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 21, sol.lambda_eff, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 22, k_ld, &num4)
                .map_err(|e| e.to_string())?;
        }

        if doc.regimes.len() >= 2 {
            let runs = contiguous_regime_runs(&doc.regimes);

            // Chart 1: Cy(Alpha)
            let mut ch_cy = Chart::new(ChartType::ScatterSmoothWithMarkers);
            ch_cy.title().set_name("Cy(Alpha)");
            ch_cy.x_axis().set_name("Alpha, deg");
            ch_cy.y_axis().set_name("CY");

            // Chart 2: Drag Polar CYV(CX_TOTAL)
            let mut ch_pol = Chart::new(ChartType::ScatterSmoothWithMarkers);
            ch_pol.title().set_name("Aerodynamic Polar CYV(CX_TOTAL)");
            ch_pol.x_axis().set_name("CX_TOTAL");
            ch_pol.y_axis().set_name("CYV");

            // Chart 3: Pitching Moment Mz(Alpha)
            let mut ch_mz = Chart::new(ChartType::ScatterSmoothWithMarkers);
            ch_mz.title().set_name("Mz(Alpha)");
            ch_mz.x_axis().set_name("Alpha, deg");
            ch_mz.y_axis().set_name("MZ");

            for (label, idx_start, idx_end) in runs {
                let r0 = hdr_row + 1 + (idx_start as u32);
                let r1 = hdr_row + 1 + (idx_end as u32);
                ch_cy
                    .add_series()
                    .set_name(&format!("CY ({label})"))
                    .set_categories(("Polar", r0, 2, r1, 2))
                    .set_values(("Polar", r0, 5, r1, 5));
                ch_pol
                    .add_series()
                    .set_name(&format!("Polar ({label})"))
                    .set_categories(("Polar", r0, 18, r1, 18))
                    .set_values(("Polar", r0, 11, r1, 11));
                ch_mz
                    .add_series()
                    .set_name(&format!("MZ ({label})"))
                    .set_categories(("Polar", r0, 2, r1, 2))
                    .set_values(("Polar", r0, 9, r1, 9));
            }

            ws.insert_chart(3, 24, &ch_cy)
                .map_err(|e| e.to_string())?;
            ws.insert_chart(19, 24, &ch_pol)
                .map_err(|e| e.to_string())?;
            ws.insert_chart(35, 24, &ch_mz)
                .map_err(|e| e.to_string())?;
        }
    }

    // =========================================================================
    // Sheet 2: Active Regime Spanwise Strip Loads
    // =========================================================================
    let active_idx = active_regime.min(doc.regimes.len() - 1);
    let sol = &doc.regimes[active_idx];
    {
        let ws = workbook.add_worksheet();
        ws.set_name("Strip_Loads").map_err(|e| e.to_string())?;
        ws.write_with_format(
            0,
            0,
            format!(
                "Spanwise Strip Loads — Mach={:.3}, Alpha={:.2} deg, Beta={:.2} deg",
                sol.regime.mach, sol.regime.alpha_deg, sol.regime.beta_deg
            ),
            &title_fmt,
        )
        .map_err(|e| e.to_string())?;

        let cols = [
            "NBL", "KGSS", "CHORD", "AREA", "XB", "YB", "ZB", "X", "Y", "Z", "CN", "CX", "CY",
            "CZ", "MX_cg", "MY_cg", "MZ_cg", "MX_loc", "MY_loc", "MZ_loc", "GVOR",
        ];
        for (c, &h) in cols.iter().enumerate() {
            ws.write_with_format(2, c as u16, h, &hdr_fmt)
                .map_err(|e| e.to_string())?;
            ws.set_column_width(c as u16, if c <= 1 { 7.0 } else { 11.5 })
                .map_err(|e| e.to_string())?;
        }

        for (i, sa) in sol.strip_aero.iter().enumerate() {
            let row = 3 + (i as u32);
            ws.write_number(row, 0, sa.strip_id as f64)
                .map_err(|e| e.to_string())?;
            ws.write_number(row, 1, sa.kgss as f64)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 2, sa.chord, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 3, sa.area, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 4, sa.ref_pt.x, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 5, sa.ref_pt.y, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 6, sa.ref_pt.z, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 7, sa.force_xyz.x, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 8, sa.force_xyz.y, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 9, sa.force_xyz.z, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 10, sa.nbl_cn, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 11, sa.cx, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 12, sa.cy, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 13, sa.cz, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 14, sa.moment_cg.x, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 15, sa.moment_cg.y, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 16, sa.moment_cg.z, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 17, sa.moment_local.x, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 18, sa.moment_local.y, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 19, sa.moment_local.z, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 20, sa.gvor, &num5)
                .map_err(|e| e.to_string())?;
        }

        if sol.strip_aero.len() >= 2 {
            let last_row = 2 + (sol.strip_aero.len() as u32);
            let mut ch_span = Chart::new(ChartType::ScatterSmoothWithMarkers);
            ch_span.title().set_name("Spanwise Lift Distribution CY(Z)");
            ch_span.x_axis().set_name("ZB, m");
            ch_span.y_axis().set_name("CY_strip");
            ch_span
                .add_series()
                .set_name("CY_strip")
                .set_categories(("Strip_Loads", 3, 6, last_row, 6))
                .set_values(("Strip_Loads", 3, 12, last_row, 12));
            ws.insert_chart(2, 22, &ch_span)
                .map_err(|e| e.to_string())?;
        }
    }

    // =========================================================================
    // Sheet 3: Wing Structural Beam Loads (Shear Q_y, Bending M_bend, Torsion M_tors)
    // =========================================================================
    if let Some(struct_rep) = compute_wing_structural_loads(doc, active_idx, struct_cfg) {
        let ws = workbook.add_worksheet();
        ws.set_name("Structural_Loads")
            .map_err(|e| e.to_string())?;
        ws.write_with_format(
            0,
            0,
            format!(
                "Spanwise Wing Structural Beam Loads — q_inf={:.1} Pa | Root Shear={:.1} N | Root Bending={:.2} N*m | Root Torsion={:.2} N*m",
                struct_rep.dynamic_pressure_pa,
                struct_rep.root_shear_n,
                struct_rep.root_bending_nm,
                struct_rep.root_torsion_nm,
            ),
            &title_fmt,
        )
        .map_err(|e| e.to_string())?;

        let cols = [
            "NBL",
            "Z_m",
            "dZ_m",
            "Chord_m",
            "X_EA_m",
            "q_y_N_per_m",
            "dF_y_N",
            "Shear_Q_N",
            "Bending_M_Nm",
            "Torsion_Mt_Nm",
        ];
        for (c, &h) in cols.iter().enumerate() {
            ws.write_with_format(2, c as u16, h, &hdr_fmt)
                .map_err(|e| e.to_string())?;
            ws.set_column_width(c as u16, 13.0)
                .map_err(|e| e.to_string())?;
        }

        for (i, st) in struct_rep.stations.iter().enumerate() {
            let row = 3 + (i as u32);
            ws.write_number(row, 0, st.strip_id as f64)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 1, st.z_m, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 2, st.dz_m, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 3, st.chord_m, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 4, st.x_ea_m, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 5, st.running_load_n_per_m, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 6, st.strip_force_n, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 7, st.shear_n, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 8, st.bending_nm, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 9, st.torsion_nm, &num4)
                .map_err(|e| e.to_string())?;
        }

        if struct_rep.stations.len() >= 2 {
            let last_row = 2 + (struct_rep.stations.len() as u32);
            let mut ch_bm = Chart::new(ChartType::ScatterSmoothWithMarkers);
            ch_bm.title().set_name("Wing Shear Q(Z) & Bending Moment M_bend(Z)");
            ch_bm.x_axis().set_name("Span Z, m");
            ch_bm.y_axis().set_name("Force [N] / Moment [N*m]");
            ch_bm
                .add_series()
                .set_name("Shear Q_y [N]")
                .set_categories(("Structural_Loads", 3, 1, last_row, 1))
                .set_values(("Structural_Loads", 3, 7, last_row, 7));
            ch_bm
                .add_series()
                .set_name("Bending M_bend [N*m]")
                .set_categories(("Structural_Loads", 3, 1, last_row, 1))
                .set_values(("Structural_Loads", 3, 8, last_row, 8));
            ws.insert_chart(2, 11, &ch_bm)
                .map_err(|e| e.to_string())?;
        }
    }

    // =========================================================================
    // Sheet 4: Active Regime Panel Pressure & Velocity Table
    // =========================================================================
    {
        let ws = workbook.add_worksheet();
        ws.set_name("Panel_Cp").map_err(|e| e.to_string())?;
        let cols = [
            "Panel", "IBLOCK", "Local_I", "Surface", "X", "Y", "Z", "U", "V", "W", "|V|", "Cp",
            "-Cp", "Vn",
        ];
        for (c, &h) in cols.iter().enumerate() {
            ws.write_with_format(0, c as u16, h, &hdr_fmt)
                .map_err(|e| e.to_string())?;
            ws.set_column_width(c as u16, 11.0)
                .map_err(|e| e.to_string())?;
        }

        for (p_idx, p) in doc.mesh.panels.iter().enumerate() {
            let row = 1 + (p_idx as u32);
            let pf = sol.panel_flows.get(p_idx);
            let vel = pf.map(|f| f.velocity).unwrap_or_default();
            let cp = pf.map(|f| f.cp).unwrap_or(0.0);
            let vn = pf.map(|f| f.vn).unwrap_or(0.0);
            let surf = if p.is_lower_surface { "Lower" } else { "Upper" };

            ws.write_number(row, 0, (p_idx + 1) as f64)
                .map_err(|e| e.to_string())?;
            ws.write_number(row, 1, (p.strip_idx + 1) as f64)
                .map_err(|e| e.to_string())?;
            ws.write_number(row, 2, (p.local_idx + 1) as f64)
                .map_err(|e| e.to_string())?;
            ws.write_string(row, 3, surf).map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 4, p.centroid.x, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 5, p.centroid.y, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 6, p.centroid.z, &num4)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 7, vel.x, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 8, vel.y, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 9, vel.z, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 10, vel.norm(), &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 11, cp, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 12, -cp, &num5)
                .map_err(|e| e.to_string())?;
            ws.write_number_with_format(row, 13, vn, &num5)
                .map_err(|e| e.to_string())?;
        }
    }

    workbook
        .save(path)
        .map_err(|e| format!("Failed to write Excel workbook {}: {e}", path.display()))?;
    Ok(())
}

/// Export polar summary across all regimes as clean comma-separated values (`.csv`).
pub fn export_polar_csv(doc: &StudioDocument, path: &Path) -> Result<(), String> {
    if doc.regimes.is_empty() {
        return Err("No solved regimes available for CSV export".into());
    }
    let mut out = String::with_capacity(doc.regimes.len() * 180 + 200);
    let _ = writeln!(
        out,
        "Regime,Mach,Alpha_deg,Beta_deg,CX,CY,CZ,MX,MY,MZ,CXV,CYV,CZV,MXV,MYV,MZV,CX_TREN,CX_SK_Y,CX_TOTAL,CXIND,CYIND,LAMBDAEF,K_LD"
    );
    for (idx, sol) in doc.regimes.iter().enumerate() {
        let (cx_tot, k_ld) = total_drag_and_ld(
            sol.wind_coeffs[0],
            sol.wind_coeffs[1],
            sol.cx_friction,
            sol.cx_sky,
        );
        let _ = writeln!(
            out,
            "{},{:.4},{:.4},{:.4},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.4},{:.4}",
            idx + 1,
            sol.regime.mach,
            sol.regime.alpha_deg,
            sol.regime.beta_deg,
            sol.body_coeffs[0],
            sol.body_coeffs[1],
            sol.body_coeffs[2],
            sol.body_coeffs[3],
            sol.body_coeffs[4],
            sol.body_coeffs[5],
            sol.wind_coeffs[0],
            sol.wind_coeffs[1],
            sol.wind_coeffs[2],
            sol.wind_coeffs[3],
            sol.wind_coeffs[4],
            sol.wind_coeffs[5],
            sol.cx_friction,
            sol.cx_sky,
            cx_tot,
            sol.cx_ind,
            sol.cy_ind,
            sol.lambda_eff,
            k_ld,
        );
    }
    fs::write(path, out).map_err(|e| format!("Failed to write CSV {}: {e}", path.display()))
}

/// Format all solved regimes as tab-separated values (TSV) for 1-click pasting into Excel / Google Sheets.
pub fn format_polar_tsv(doc: &StudioDocument) -> String {
    let mut out = String::with_capacity(doc.regimes.len() * 180 + 256);
    let _ = writeln!(
        out,
        "#\tMach\tAlpha\tBeta\tCX\tCY\tCZ\tMX\tMY\tMZ\tCXV\tCYV\tCZV\tMXV\tMYV\tMZV\tCX_TREN\tCX_SK_Y\tCX_TOTAL\tCXIND\tCYIND\tLAMBDAEF\tK_LD"
    );
    for (idx, sol) in doc.regimes.iter().enumerate() {
        let (cx_tot, k_ld) = total_drag_and_ld(
            sol.wind_coeffs[0],
            sol.wind_coeffs[1],
            sol.cx_friction,
            sol.cx_sky,
        );
        let _ = writeln!(
            out,
            "{}\t{:.4}\t{:.4}\t{:.4}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.4}\t{:.4}",
            idx + 1,
            sol.regime.mach,
            sol.regime.alpha_deg,
            sol.regime.beta_deg,
            sol.body_coeffs[0],
            sol.body_coeffs[1],
            sol.body_coeffs[2],
            sol.body_coeffs[3],
            sol.body_coeffs[4],
            sol.body_coeffs[5],
            sol.wind_coeffs[0],
            sol.wind_coeffs[1],
            sol.wind_coeffs[2],
            sol.wind_coeffs[3],
            sol.wind_coeffs[4],
            sol.wind_coeffs[5],
            sol.cx_friction,
            sol.cx_sky,
            cx_tot,
            sol.cx_ind,
            sol.cy_ind,
            sol.lambda_eff,
            k_ld,
        );
    }
    out
}

/// Format per-strip NBL aerodynamic loads for the active regime as tab-separated values (TSV)
/// matching all 21 columns of Lab 7 / `.ou` NBL Tables 1 & 2 for 1-click Excel pasting.
pub fn format_strip_loads_tsv(doc: &StudioDocument, active_regime: usize) -> String {
    let Some(sol) = doc
        .regimes
        .get(active_regime.min(doc.regimes.len().saturating_sub(1)))
    else {
        return String::new();
    };
    let mut out = String::with_capacity(sol.strip_aero.len() * 190 + 256);
    let _ = writeln!(
        out,
        "NBL\tKGSS\tCHORD\tAREA\tXB\tYB\tZB\tX\tY\tZ\tCN\tCX\tCY\tCZ\tMX_cg\tMY_cg\tMZ_cg\tMX_loc\tMY_loc\tMZ_loc\tGVOR"
    );
    for sa in &sol.strip_aero {
        let _ = writeln!(
            out,
            "{}\t{}\t{:.5}\t{:.6}\t{:.5}\t{:.5}\t{:.5}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}",
            sa.strip_id,
            sa.kgss,
            sa.chord,
            sa.area,
            sa.ref_pt.x,
            sa.ref_pt.y,
            sa.ref_pt.z,
            sa.force_xyz.x,
            sa.force_xyz.y,
            sa.force_xyz.z,
            sa.nbl_cn,
            sa.cx,
            sa.cy,
            sa.cz,
            sa.moment_cg.x,
            sa.moment_cg.y,
            sa.moment_cg.z,
            sa.moment_local.x,
            sa.moment_local.y,
            sa.moment_local.z,
            sa.gvor,
        );
    }
    out
}

/// Partition contiguous regimes sharing `(Mach, Beta, Hekr)` into distinct chart series
/// so multi-Mach / multi-altitude decks (e.g. LR1–LR3) plot without zig-zag wraparound lines.
pub fn contiguous_regime_runs(regimes: &[RegimeSolution]) -> Vec<(String, usize, usize)> {
    if regimes.is_empty() {
        return Vec::new();
    }
    let mut runs = Vec::new();
    let mut start = 0usize;
    let key_of = |r: &RegimeSolution| -> (i32, i32, i32) {
        (
            (r.regime.mach * 1000.0).round() as i32,
            (r.regime.beta_deg * 100.0).round() as i32,
            (r.regime.ground_height * 100.0).round() as i32,
        )
    };
    for i in 1..=regimes.len() {
        if i == regimes.len() || key_of(&regimes[i]) != key_of(&regimes[start]) {
            if i - start >= 2 {
                let r0 = &regimes[start].regime;
                let label = if r0.beta_deg.abs() > 1.0e-3 {
                    format!("M={:.2}, β={:.1}°", r0.mach, r0.beta_deg)
                } else {
                    format!("M={:.2}", r0.mach)
                };
                runs.push((label, start, i - 1));
            }
            start = i;
        }
    }
    if runs.is_empty() && regimes.len() >= 2 {
        runs.push(("All Regimes".into(), 0, regimes.len() - 1));
    }
    runs
}

#[cfg(test)]
mod tests {
    use super::*;
    use pansym98::solver::{solve_all_regimes_with_options, SolveOptions};

    #[test]
    fn export_xlsx_and_csv_produce_valid_files() {
        let deck = "\
Test Wing
suMekRprNchRreGplVreAitRdsGgrFneLlnTprHviS
  1  0  1 -1  2  0  1  0  0  0  0  0  0  0
<Sk   >< Bk  >< Lk  >< Xc  >< Yc  >< Zc  >< rvr >< dp  >< xend>< Smid><dAlfk><Cx0  >
   6.00   1.00   6.00   0.25   0.00   0.00   50.5   1.00   40.0   0.00   0.00   0.00
NE NTE NP IB IK NU IS IM IP
  0  0  1  0  0 10  0  0  0
NACA 0008
<Xf   >
0      2.5    10     20     30     50     70     85     95     100
 upper
0      1.743  3.121  3.825  4.001  3.529  2.443  1.350  0.537  0.084
 lower
0      -1.743 -3.121 -3.825 -4.001 -3.529 -2.443 -1.350 -0.537 -0.084
# Wing
 -1  2  0  2 -5  1  5  0  0  0  0  0  0  0  0  0  0  0  0
 NE IT IB NS NU II NI UI NL IC IM IP IME ICO NCOE(3) FIN IBO
< NP  >< Xm  >< Ym  >< Zm  ><Ch m >< Fi  >
  1    0.00    0.00   0.00   1.00   0.00

  1    0.00    0.00   3.00   1.00   0.00
< z%  >
 0.00   0.25   0.50   0.75   1.00
ANGPEL
 0.    2.25    0.0    0.
KRIGHTS
  1  1  0
Mach   Alf    Beta   Hekr   W1     W2     V8     Reinol
  0.200  0.000  0.000  0.000  0.500  0.500  0.500  3.000
next
  0.200  5.000  0.000  0.000  0.500  0.500  0.500  3.000
";
        let mut doc = StudioDocument::from_in_str(deck, None).unwrap();
        doc.regimes = solve_all_regimes_with_options(
            doc.parsed_input.as_ref().unwrap(),
            &doc.mesh,
            SolveOptions {
                enable_viscous: false,
                ..SolveOptions::default()
            },
        )
        .unwrap();

        let tmp_xlsx = std::env::temp_dir().join("kse_aero_test_export.xlsx");
        let tmp_csv = std::env::temp_dir().join("kse_aero_test_export.csv");

        export_xlsx(&doc, 1, &tmp_xlsx).expect("xlsx export");
        export_polar_csv(&doc, &tmp_csv).expect("csv export");

        let xlsx_bytes = fs::read(&tmp_xlsx).unwrap();
        assert!(xlsx_bytes.starts_with(b"PK\x03\x04"));
        assert!(xlsx_bytes.len() > 4096);

        let csv_text = fs::read_to_string(&tmp_csv).unwrap();
        assert_eq!(csv_text.lines().count(), 3);

        let strip_tsv = format_strip_loads_tsv(&doc, 1);
        let first_line = strip_tsv.lines().next().expect("header line");
        assert_eq!(first_line.split('\t').count(), 21);
        assert!(first_line.contains("CHORD\tAREA\tXB\tYB\tZB"));
        assert!(first_line.contains("MX_loc\tMY_loc\tMZ_loc\tGVOR"));
        assert!(strip_tsv.lines().count() >= 5);

        let _ = fs::remove_file(&tmp_xlsx);
        let _ = fs::remove_file(&tmp_csv);
    }
}
