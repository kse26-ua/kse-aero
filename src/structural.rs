//! Spanwise structural wing-beam load integrator (Shear `Q_y(z)`, Bending Moment `M_bend(z)`,
//! Torsion Torque `M_tors(z)`) plus binary `.STL` 3D CAD mesh and ANSYS Mechanical
//! `External Data` surface-pressure `.CSV` exporters.

use std::fmt::Write as _;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;

use pansym98::model::Vec3;

use crate::io_legacy::StudioDocument;
use crate::renderer::mesh_gpu::{centerline_fin_elements, SceneSettings};

/// Sizing & spar-axis configuration for physical structural wing-beam load integration.
#[derive(Debug, Clone, Copy)]
pub struct StructuralLoadConfig {
    /// When `true`, derive dynamic pressure `q_inf` from aircraft mass `m0` and load factor `n_y`
    /// (`q_inf = m0 * g * n_y / (S_full * |CY_active|)`). When `false`, use `dynamic_pressure_pa` directly.
    pub use_mass_load_factor: bool,
    pub mass_kg: f64,
    pub load_factor_ny: f64,
    pub dynamic_pressure_pa: f64,
    /// Spar / elastic axis chordwise fraction `x_EA / c` (`0.15..=0.60`, default `0.35`).
    pub elastic_axis_xc: f64,
}

impl Default for StructuralLoadConfig {
    fn default() -> Self {
        Self {
            use_mass_load_factor: true,
            mass_kg: 12.0,
            load_factor_ny: 1.0,
            dynamic_pressure_pa: 600.0,
            elastic_axis_xc: 0.35,
        }
    }
}

/// Structural beam internal forces at one spanwise lifting strip station.
#[derive(Debug, Clone, Copy)]
pub struct StripBeamStation {
    pub strip_id: usize,
    pub z_m: f64,
    pub dz_m: f64,
    pub chord_m: f64,
    pub x_ea_m: f64,
    pub running_load_n_per_m: f64,
    pub strip_force_n: f64,
    pub shear_n: f64,
    pub bending_nm: f64,
    pub torsion_nm: f64,
}

/// Integrated half-wing structural beam load distribution (`Q_y(z), M_bend(z), M_tors(z)`).
#[derive(Debug, Clone)]
pub struct WingStructuralReport {
    pub dynamic_pressure_pa: f64,
    pub half_wing_lift_n: f64,
    pub root_shear_n: f64,
    pub root_bending_nm: f64,
    pub root_torsion_nm: f64,
    pub stations: Vec<StripBeamStation>,
}

/// Resolve physical dynamic pressure `q_inf` [Pa] for `active_regime` from `cfg`.
pub fn resolve_dynamic_pressure_pa(
    doc: &StudioDocument,
    active_regime: usize,
    cfg: &StructuralLoadConfig,
) -> f64 {
    if !cfg.use_mass_load_factor {
        return cfg.dynamic_pressure_pa.max(0.0);
    }
    const G0: f64 = 9.806_65;
    let rd = &doc.mesh.ref_dims;
    let s_full = if doc.mesh.symmetry > 0 {
        (rd.ref_area * 2.0).max(1.0e-4)
    } else {
        rd.ref_area.max(1.0e-4)
    };
    let cy_abs = doc
        .regimes
        .get(active_regime.min(doc.regimes.len().saturating_sub(1)))
        .map(|r| r.body_coeffs[1].abs())
        .unwrap_or(0.0);
    if cy_abs > 1.0e-3 {
        (cfg.mass_kg.max(0.01) * G0 * cfg.load_factor_ny.abs()) / (s_full * cy_abs)
    } else {
        cfg.dynamic_pressure_pa.max(0.0)
    }
}

/// Integrate physical spanwise running load `q_y(z)`, shear `Q_y(z)`, bending moment `M_bend(z)`,
/// and torsion torque `M_tors(z)` about `x_EA = x_LE + elastic_axis_xc * chord` across starboard
/// horizontal lifting strips (`kgss != 3 && fin < 1 && z >= 0`), marching from wingtip to root.
pub fn compute_wing_structural_loads(
    doc: &StudioDocument,
    active_regime: usize,
    cfg: &StructuralLoadConfig,
) -> Option<WingStructuralReport> {
    let sol = doc
        .regimes
        .get(active_regime.min(doc.regimes.len().saturating_sub(1)))?;
    if sol.strip_aero.is_empty() {
        return None;
    }

    let q_inf = resolve_dynamic_pressure_pa(doc, active_regime, cfg);
    let ea_frac = cfg.elastic_axis_xc.clamp(0.05, 0.90);

    // Collect horizontal lifting strips on starboard half (`z >= -1e-4`) sorted root -> tip
    struct RawStrip {
        strip_id: usize,
        z_m: f64,
        dz_m: f64,
        chord_m: f64,
        x_ea_m: f64,
        force_n: f64,
        local_torsion_nm: f64,
    }

    let mut raw: Vec<RawStrip> = Vec::new();
    for (idx, sa) in sol.strip_aero.iter().enumerate() {
        if sa.kgss == 3 {
            continue;
        }
        let mesh_st = doc.mesh.strips.get(idx);
        if mesh_st.is_some_and(|ms| ms.fin >= 1) {
            continue;
        }
        let z_m = sa.ref_pt.z;
        if z_m < -1.0e-4 {
            continue;
        }
        let chord = sa.chord.max(1.0e-4);
        let dz = mesh_st
            .map(|ms| ms.span_width)
            .filter(|w| *w > 1.0e-5)
            .unwrap_or_else(|| (sa.area / chord).max(1.0e-4));

        // Integrated strip vertical force: F_y = q_inf * Y_nbl (where Y_nbl = CY * Area_strip)
        let y_nbl = if sa.force_xyz.y.abs() > 1.0e-12 || sa.area <= 1.0e-12 {
            sa.force_xyz.y
        } else {
            sa.cy * sa.area
        };
        let force_n = q_inf * y_nbl;

        // Strip leading-edge X & local aerodynamic pitching moment about elastic axis x_EA:
        // In Pansym98, `moment_local.z` is integral of (y - y_LE)*fx - (x - x_LE)*fy (m^3).
        // Shifting reference from x_LE to x_EA = x_LE + ea_frac * chord:
        // M_z(x_EA) = M_z(x_LE) + (x_EA - x_LE) * F_y
        let x_le = mesh_st
            .map(|ms| ms.le_mid.x)
            .unwrap_or(sa.ref_pt.x - chord);
        let x_ea_m = x_le + ea_frac * chord;
        let local_torsion_nm = q_inf * (sa.moment_local.z + ea_frac * chord * y_nbl);

        raw.push(RawStrip {
            strip_id: sa.strip_id,
            z_m,
            dz_m: dz,
            chord_m: chord,
            x_ea_m,
            force_n,
            local_torsion_nm,
        });
    }

    if raw.is_empty() {
        return None;
    }

    raw.sort_by(|a, b| a.z_m.total_cmp(&b.z_m));

    // Integrate from wingtip inboard to root
    let n = raw.len();
    let mut stations = Vec::with_capacity(n);
    let mut half_wing_lift_n = 0.0_f64;

    for i in 0..n {
        let z_i = raw[i].z_m;
        let mut shear = 0.0_f64;
        let mut bend = 0.0_f64;
        let mut tors = 0.0_f64;
        for s in &raw[i..n] {
            shear += s.force_n;
            bend += s.force_n * (s.z_m - z_i).max(0.0);
            tors += s.local_torsion_nm;
        }
        half_wing_lift_n += raw[i].force_n;
        stations.push(StripBeamStation {
            strip_id: raw[i].strip_id,
            z_m: raw[i].z_m,
            dz_m: raw[i].dz_m,
            chord_m: raw[i].chord_m,
            x_ea_m: raw[i].x_ea_m,
            running_load_n_per_m: raw[i].force_n / raw[i].dz_m.max(1.0e-5),
            strip_force_n: raw[i].force_n,
            shear_n: shear,
            bending_nm: bend,
            torsion_nm: tors,
        });
    }

    // Root reaction evaluated at aircraft centerline z = 0
    let root_shear_n = half_wing_lift_n;
    let root_bending_nm: f64 = raw.iter().map(|s| s.force_n * s.z_m.max(0.0)).sum();
    let root_torsion_nm: f64 = raw.iter().map(|s| s.local_torsion_nm).sum();

    Some(WingStructuralReport {
        dynamic_pressure_pa: q_inf,
        half_wing_lift_n,
        root_shear_n,
        root_bending_nm,
        root_torsion_nm,
        stations,
    })
}

/// Format structural beam load stations as tab-separated values (TSV) for Excel pasting.
pub fn format_structural_loads_tsv(report: &WingStructuralReport) -> String {
    let mut out = String::with_capacity(report.stations.len() * 110 + 160);
    let _ = writeln!(
        out,
        "NBL\tZ_m\tdZ_m\tChord_m\tX_EA_m\tq_y_N_per_m\tdF_y_N\tShear_Q_N\tBending_M_Nm\tTorsion_Mt_Nm"
    );
    for st in &report.stations {
        let _ = writeln!(
            out,
            "{}\t{:.4}\t{:.4}\t{:.4}\t{:.4}\t{:.3}\t{:.3}\t{:.3}\t{:.3}\t{:.4}",
            st.strip_id,
            st.z_m,
            st.dz_m,
            st.chord_m,
            st.x_ea_m,
            st.running_load_n_per_m,
            st.strip_force_n,
            st.shear_n,
            st.bending_nm,
            st.torsion_nm,
        );
    }
    out
}

fn tri_normal_f32(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> [f32; 3] {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let nx = ab[1] * ac[2] - ab[2] * ac[1];
    let ny = ab[2] * ac[0] - ab[0] * ac[2];
    let nz = ab[0] * ac[1] - ab[1] * ac[0];
    let len = (nx * nx + ny * ny + nz * nz).sqrt();
    if len > 1.0e-12 {
        [nx / len, ny / len, nz / len]
    } else {
        [0.0, 1.0, 0.0]
    }
}

fn v3_to_f32(v: Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

/// Export visible 3D aircraft surface panels (honoring `Z = 0` symmetry mirror, spatial filter,
/// and base transform) as a standard IEEE-754 binary `.STL` CAD mesh ready for Siemens NX,
/// SolidWorks, ANSYS SpaceClaim, and 3D slicers. Returns total triangle count written.
pub fn write_binary_stl(
    path: &Path,
    doc: &StudioDocument,
    settings: &SceneSettings,
) -> Result<usize, String> {
    if doc.mesh.panels.is_empty() {
        return Err("No 3D panels available for STL export".into());
    }

    let do_mirror = doc.mesh.symmetry > 0 && settings.mirror_symmetry;
    let centerline_fins = centerline_fin_elements(&doc.mesh);
    let mut tris: Vec<([f32; 3], [f32; 3], [f32; 3])> = Vec::with_capacity(
        doc.mesh.panels.len() * if do_mirror { 4 } else { 2 },
    );

    for p in &doc.mesh.panels {
        let elem_id = doc
            .mesh
            .strips
            .get(p.strip_idx)
            .map(|s| s.element_id)
            .unwrap_or(1);
        if settings.hidden_elements.contains(&elem_id) {
            continue;
        }
        let mirror_panel = do_mirror && !centerline_fins.contains(&elem_id);

        let c0 = v3_to_f32(doc.base_transform.apply_point(p.corners[0]));
        let c1 = v3_to_f32(doc.base_transform.apply_point(p.corners[1]));
        let c2 = v3_to_f32(doc.base_transform.apply_point(p.corners[2]));
        let c3 = v3_to_f32(doc.base_transform.apply_point(p.corners[3]));

        if settings
            .spatial_filter
            .accepts_panel_in_world(p, &doc.base_transform, false)
        {
            tris.push((c0, c1, c3));
            tris.push((c0, c3, c2));
        }

        if mirror_panel
            && settings
                .spatial_filter
                .accepts_panel_in_world(p, &doc.base_transform, true)
        {
            let m0 = [c0[0], c0[1], -c0[2]];
            let m1 = [c1[0], c1[1], -c1[2]];
            let m2 = [c2[0], c2[1], -c2[2]];
            let m3 = [c3[0], c3[1], -c3[2]];
            // Reverse winding on mirror reflection so outward normals stay right-handed
            tris.push((m0, m3, m1));
            tris.push((m0, m2, m3));
        }
    }

    if tris.is_empty() {
        return Err("No visible panels pass the active filter for STL export".into());
    }

    let file =
        File::create(path).map_err(|e| format!("Failed to create STL {}: {e}", path.display()))?;
    let mut bw = BufWriter::new(file);

    // 80-byte binary STL header
    let mut header = [b' '; 80];
    let title_str = format!("KSE Aero Binary STL - {}", doc.title);
    let title_bytes = title_str.as_bytes();
    let copy_len = title_bytes.len().min(80);
    header[..copy_len].copy_from_slice(&title_bytes[..copy_len]);
    bw.write_all(&header).map_err(|e| e.to_string())?;

    let tri_count_u32 = u32::try_from(tris.len())
        .map_err(|_| "Triangle count exceeds binary STL 32-bit limit".to_string())?;
    bw.write_all(&tri_count_u32.to_le_bytes())
        .map_err(|e| e.to_string())?;

    for &(a, b, c) in &tris {
        let n = tri_normal_f32(a, b, c);
        for v in [n, a, b, c] {
            for comp in v {
                bw.write_all(&comp.to_le_bytes())
                    .map_err(|e| e.to_string())?;
            }
        }
        bw.write_all(&0u16.to_le_bytes())
            .map_err(|e| e.to_string())?;
    }

    bw.flush().map_err(|e| e.to_string())?;
    Ok(tris.len())
}

/// Export physical aerodynamic static gauge pressure (`Pressure_Pa = Cp * q_inf`) at every
/// visible panel centroid (including mirrored port side when `suM = 1`) formatted for direct
/// `External Data` import in ANSYS Mechanical / SpaceClaim. Returns number of panel rows written.
pub fn write_ansys_pressure_csv(
    path: &Path,
    doc: &StudioDocument,
    active_regime: usize,
    dynamic_pressure_pa: f64,
    settings: &SceneSettings,
) -> Result<usize, String> {
    let Some(sol) = doc
        .regimes
        .get(active_regime.min(doc.regimes.len().saturating_sub(1)))
    else {
        return Err("No solved aerodynamic regime available for ANSYS pressure export".into());
    };
    if doc.mesh.panels.is_empty() || sol.panel_flows.is_empty() {
        return Err("No panel pressure solution available for ANSYS pressure export".into());
    }

    let do_mirror = doc.mesh.symmetry > 0 && settings.mirror_symmetry;
    let centerline_fins = centerline_fin_elements(&doc.mesh);
    let q_inf = dynamic_pressure_pa.max(0.0);

    let mut out = String::with_capacity(doc.mesh.panels.len() * 120 + 256);
    let _ = writeln!(
        out,
        "# KSE Aero ANSYS External Data Pressure Map | q_inf={q_inf:.2} Pa | Mach={:.3} Alpha={:.2} deg Beta={:.2} deg",
        sol.regime.mach, sol.regime.alpha_deg, sol.regime.beta_deg
    );
    let _ = writeln!(out, "X_m,Y_m,Z_m,Pressure_Pa,Cp,Area_m2,Nx,Ny,Nz");

    let mut rows = 0usize;
    for (p_idx, p) in doc.mesh.panels.iter().enumerate() {
        let elem_id = doc
            .mesh
            .strips
            .get(p.strip_idx)
            .map(|s| s.element_id)
            .unwrap_or(1);
        if settings.hidden_elements.contains(&elem_id) {
            continue;
        }
        let cp = sol.panel_flows.get(p_idx).map(|f| f.cp).unwrap_or(0.0);
        let p_pa = cp * q_inf;
        let mirror_panel = do_mirror && !centerline_fins.contains(&elem_id);

        let pt = doc.base_transform.apply_point(p.centroid);
        let nrm = doc.base_transform.apply_normal(p.normal);

        if settings
            .spatial_filter
            .accepts_panel_in_world(p, &doc.base_transform, false)
        {
            let _ = writeln!(
                out,
                "{:.6},{:.6},{:.6},{:.4},{:.6},{:.6},{:.6},{:.6},{:.6}",
                pt.x, pt.y, pt.z, p_pa, cp, p.area, nrm.x, nrm.y, nrm.z
            );
            rows += 1;
        }

        if mirror_panel
            && settings
                .spatial_filter
                .accepts_panel_in_world(p, &doc.base_transform, true)
        {
            let _ = writeln!(
                out,
                "{:.6},{:.6},{:.6},{:.4},{:.6},{:.6},{:.6},{:.6},{:.6}",
                pt.x, pt.y, -pt.z, p_pa, cp, p.area, nrm.x, nrm.y, -nrm.z
            );
            rows += 1;
        }
    }

    if rows == 0 {
        return Err("No visible panels pass the active filter for ANSYS CSV export".into());
    }

    fs::write(path, out)
        .map_err(|e| format!("Failed to write ANSYS pressure CSV {}: {e}", path.display()))?;
    Ok(rows)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::DEFAULT_DEMO_DECK;
    use pansym98::solver::{solve_all_regimes_with_options, SolveOptions};

    #[test]
    fn structural_beam_loads_stl_and_ansys_csv_are_physically_consistent() {
        let mut doc = StudioDocument::from_in_str(DEFAULT_DEMO_DECK, None).expect("parse deck");
        let inp = doc.parsed_input.clone().expect("input");
        doc.regimes = solve_all_regimes_with_options(
            &inp,
            &doc.mesh,
            SolveOptions {
                enable_viscous: false,
                ..SolveOptions::default()
            },
        )
        .expect("solve");

        // Regime index 4 is alpha = +4 deg (positive lift)
        let cfg = StructuralLoadConfig {
            use_mass_load_factor: true,
            mass_kg: 100.0,
            load_factor_ny: 2.0,
            dynamic_pressure_pa: 500.0,
            elastic_axis_xc: 0.35,
        };
        let rep = compute_wing_structural_loads(&doc, 4, &cfg).expect("structural report");
        assert!(rep.stations.len() >= 10);
        // Equilibrium: half-wing root shear should closely equal 0.5 * m0 * g * n_y = 980.665 N
        let expected_half_lift = 0.5 * 100.0 * 9.806_65 * 2.0;
        assert!(
            (rep.root_shear_n - expected_half_lift).abs() / expected_half_lift < 0.05,
            "root shear {:.2} N should match half aircraft weight*ny {:.2} N",
            rep.root_shear_n,
            expected_half_lift
        );
        // Shear & bending moment decrease monotonically from root to tip on a positive-lift wing
        for w in rep.stations.windows(2) {
            assert!(w[0].shear_n >= w[1].shear_n - 1e-6);
            assert!(w[0].bending_nm >= w[1].bending_nm - 1e-6);
        }
        assert!(rep.root_bending_nm > 0.0);

        let tsv = format_structural_loads_tsv(&rep);
        assert_eq!(tsv.lines().count(), rep.stations.len() + 1);

        let tmp = std::env::temp_dir().join(format!("kse_struct_test_{}", std::process::id()));
        fs::create_dir_all(&tmp).expect("mkdir");
        let stl_path = tmp.join("wing.stl");
        let csv_path = tmp.join("wing_ansys.csv");

        let settings = SceneSettings::default();
        let n_tris = write_binary_stl(&stl_path, &doc, &settings).expect("write stl");
        assert_eq!(n_tris, doc.mesh.panels.len() * 4); // 2 tris/quad * 2 symmetric halves
        let stl_bytes = fs::read(&stl_path).expect("read stl");
        assert_eq!(stl_bytes.len(), 84 + n_tris * 50);

        let n_rows = write_ansys_pressure_csv(&csv_path, &doc, 4, rep.dynamic_pressure_pa, &settings)
            .expect("write ansys csv");
        assert_eq!(n_rows, doc.mesh.panels.len() * 2);
        let csv_txt = fs::read_to_string(&csv_path).expect("read csv");
        assert!(csv_txt.contains("X_m,Y_m,Z_m,Pressure_Pa,Cp,Area_m2,Nx,Ny,Nz"));

        let _ = fs::remove_dir_all(&tmp);
    }
}
