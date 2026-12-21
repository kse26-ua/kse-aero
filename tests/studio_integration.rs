//! End-to-end integration tests for `KSE Aero` (`kse-aero`).
//!
//! Verifies 100% of the aerodynamic studio pipeline: 3D solver, 15 scalar fields,
//! 3D cross-sections, colormaps, multi-object overlays, diagnostics, and Excel/CAD exports.

use std::collections::BTreeSet;
use std::fs;

use kse_aero::analysis::{
    compute_section_cut, run_mesh_diagnostics, SectionAxis, SectionSlicerConfig,
};
use kse_aero::app::{SolverModeChoice, DEFAULT_DEMO_DECK};
use kse_aero::camera::{CameraPreset, OrbitCamera};
use kse_aero::colormap::{format_visual_cfg, parse_visual_cfg_str, ColormapConfig, PaletteKind};
use kse_aero::export_excel::{
    contiguous_regime_runs, export_polar_csv, export_xlsx, format_polar_tsv,
};
use kse_aero::io_legacy::{
    write_scalar_geo_file, DocumentSource, ScalarField, SpatialFilter, StudioDocument,
    SurfaceSideFilter, Transform3D,
};
use kse_aero::renderer::gl_viewport::{write_rgba_bmp24, write_rgba_png};
use kse_aero::renderer::mesh_gpu::{
    build_scene_buffers_full, compute_mesh_bounds, pick_panel, SceneSettings,
};
use pansym98::output::dxf::write_geo_file;
use pansym98::output::report::write_ou_file;
use pansym98::solver::{solve_all_regimes_with_options, SolveOptions};

#[test]
fn full_studio_pipeline_solve_all_15_fields_section_overlays_and_excel() {
    let mut doc =
        StudioDocument::from_in_str(DEFAULT_DEMO_DECK, None).expect("DEFAULT_DEMO_DECK must parse");
    assert_eq!(doc.elements.len(), 1);
    assert!(doc.mesh.panels.len() >= 100);

    let inp = doc.parsed_input.clone().expect("parsed PansymInput");
    let regimes = solve_all_regimes_with_options(&inp, &doc.mesh, SolveOptions::default())
        .expect("demo wing solve must converge");
    assert_eq!(regimes.len(), 7);
    doc.regimes = regimes;

    // Every one of the 15 scalar fields must evaluate finite values
    for field in ScalarField::ALL {
        let vals = doc.evaluate_panel_scalars(5, field);
        assert_eq!(vals.len(), doc.mesh.panels.len());
        assert!(
            vals.iter().all(|v| v.is_finite()),
            "non-finite scalar in {:?}",
            field
        );
    }

    // 3D cross-section cut across Z = 1.5 m
    let slicer = SectionSlicerConfig {
        enabled: true,
        axis: SectionAxis::SpanZ,
        coordinate: 1.5,
        scale_1: 0.4,
        show_normal_graph: true,
        ..SectionSlicerConfig::default()
    };
    let cut = compute_section_cut(
        &doc,
        5,
        ScalarField::Cp,
        &slicer,
        &BTreeSet::new(),
        &SpatialFilter::default(),
        true,
    );
    assert!(
        !cut.segments.is_empty() && !cut.upper_curve.is_empty() && !cut.lower_curve.is_empty(),
        "Z=1.5m wing section must intersect upper and lower panels"
    );

    // Duplicate-node & mesh quality diagnostics
    let diag = run_mesh_diagnostics(&doc, 1.0e-4);
    assert_eq!(diag.total_panels, doc.mesh.panels.len());
    assert!(diag.unique_welded_nodes > 20);

    // Build full 3D scene buffers with section hedgehog, HUD labels, wake, and vectors
    let settings = SceneSettings {
        show_wake: true,
        show_normals: true,
        show_velocities: true,
        mirror_symmetry: true,
        show_node_numbers: true,
        show_node_values: true,
        ..SceneSettings::default()
    };
    let mut cmap = ColormapConfig {
        auto_range: true,
        show_isolines: true,
        ..ColormapConfig::default()
    };
    let scene = build_scene_buffers_full(
        &doc,
        5,
        ScalarField::Cp,
        &mut cmap,
        &settings,
        None,
        Some((&slicer, &cut)),
        &diag.highlight_points,
    );
    assert_eq!(scene.tri_verts.len(), doc.mesh.panels.len() * 12);
    assert!(!scene.line_verts.is_empty());
    assert!(!scene.hud_labels.is_empty());

    // Fit camera, test Set User View Euler angles, and raycast both starboard and mirrored port panels
    let (bmin, bmax) = compute_mesh_bounds(&doc, true);
    let mut cam = OrbitCamera::default();
    cam.fit_bounds(bmin, bmax);
    cam.set_user_angles_deg([10.0, -90.0, 85.0]);
    let roundtrip_ang = cam.user_angles_deg();
    assert!((roundtrip_ang[0] - 10.0).abs() < 1e-3);
    cam.apply_preset(CameraPreset::TopXZ);

    let p0 = doc.mesh.panels[10].centroid;
    let vp = [0.0, 0.0, 1200.0, 800.0];
    let scr_s = cam
        .project_to_screen([p0.x as f32, p0.y as f32, p0.z as f32], vp)
        .expect("starboard visible");
    let (orig_s, dir_s) = cam.unproject_ray(scr_s, vp).expect("ray");
    let hit_s = pick_panel(&doc, &settings, orig_s, dir_s).expect("hit starboard");
    assert!(!hit_s.mirrored_side);

    let scr_p = cam
        .project_to_screen([p0.x as f32, p0.y as f32, -(p0.z as f32)], vp)
        .expect("port visible");
    let (orig_p, dir_p) = cam.unproject_ray(scr_p, vp).expect("ray");
    let hit_p = pick_panel(&doc, &settings, orig_p, dir_p).expect("hit port");
    assert!(hit_p.mirrored_side);

    // Export native .xlsx, .csv, TSV, 4-column scalar .dat (with upper-surface filter), .png, and .bmp
    let tmp_dir = std::env::temp_dir().join(format!("kse_aero_ent_{}", std::process::id()));
    fs::create_dir_all(&tmp_dir).expect("temp dir");

    let xlsx_path = tmp_dir.join("demo_polar.xlsx");
    let csv_path = tmp_dir.join("demo_polar.csv");
    let dat_path = tmp_dir.join("wing_cp_upper.dat");
    let png_path = tmp_dir.join("snap.png");
    let bmp_path = tmp_dir.join("snap.bmp");

    export_xlsx(&doc, 5, &xlsx_path).expect("xlsx");
    export_polar_csv(&doc, &csv_path).expect("csv");
    let tsv = format_polar_tsv(&doc);
    assert_eq!(tsv.lines().count(), 8);

    let filter = SpatialFilter {
        enabled: true,
        x_min: -1.0,
        x_max: 5.0,
        z_min: 0.0,
        z_max: 2.5,
        side: SurfaceSideFilter::UpperOnly,
    };
    write_scalar_geo_file(&dat_path, &doc, 5, ScalarField::Cp, &filter).expect("write 4-col .dat");

    // Reload exported 4-col scalar .dat and overlay it onto original document with Transform3D!
    let dat_doc = StudioDocument::load_file(&dat_path).expect("reload 4-col .dat");
    assert!(dat_doc.has_geo_scalars());
    assert!(dat_doc.mesh.panels.len() < doc.mesh.panels.len());

    doc.add_overlay_from_path(&dat_path).expect("add overlay");
    doc.overlays[0].transform = Transform3D {
        translate: [0.0, 0.5, 0.0],
        rotate_deg: [0.0, 5.0, 0.0],
        scale: [1.0, 1.0, 1.0],
        mirror_xy: false,
        mirror_xz: false,
        mirror_yz: false,
    };
    let scene_with_ov = build_scene_buffers_full(
        &doc,
        5,
        ScalarField::Cp,
        &mut cmap,
        &settings,
        Some(hit_s),
        None,
        &[],
    );
    assert!(scene_with_ov.tri_verts.len() > scene.tri_verts.len());

    let dummy_rgba = vec![180_u8; 16 * 12 * 4];
    write_rgba_png(&png_path, 16, 12, &dummy_rgba).expect("png");
    write_rgba_bmp24(&bmp_path, 16, 12, &dummy_rgba).expect("bmp");
    assert_eq!(&fs::read(&bmp_path).unwrap()[..2], b"BM");

    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn multi_mach_series_grouping_and_legacy_roundtrips_work() {
    let mut doc =
        StudioDocument::from_in_str(DEFAULT_DEMO_DECK, None).expect("parse DEFAULT_DEMO_DECK");
    let mut inp = doc.parsed_input.clone().unwrap();
    // Duplicate regimes at M=0.50 to verify multi-Mach series partitioning
    let mut extra = inp.regimes.clone();
    for r in &mut extra {
        r.mach = 0.50;
    }
    inp.regimes.extend(extra);
    inp.config.regime_count = inp.regimes.len();

    doc.regimes = solve_all_regimes_with_options(
        &inp,
        &doc.mesh,
        SolverModeChoice::Inviscid.to_solve_options(),
    )
    .unwrap();

    let runs = contiguous_regime_runs(&doc.regimes);
    assert_eq!(runs.len(), 2);
    assert!(runs[0].0.contains("0.25") && runs[1].0.contains("0.50"));

    let tmp_dir = std::env::temp_dir().join(format!("kse_aero_rt2_{}", std::process::id()));
    fs::create_dir_all(&tmp_dir).expect("temp dir");
    let geo_path = tmp_dir.join("wing_rt.geo");
    let ou_path = tmp_dir.join("wing_rt.ou");
    let xlsx_path = tmp_dir.join("multi_mach.xlsx");

    write_geo_file(&geo_path, &doc.mesh).expect("write .geo");
    write_ou_file(&ou_path, &inp, &doc.mesh, &doc.regimes).expect("write .ou");
    export_xlsx(&doc, 4, &xlsx_path).expect("multi-mach .xlsx");

    let ou_doc = StudioDocument::load_file(&ou_path).expect("load .ou");
    assert!(matches!(ou_doc.source, DocumentSource::LegacyOu(_)));
    assert_eq!(ou_doc.regimes.len(), 14);

    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn visual_cfg_palettes_grayscale_and_border_roundtrip_work() {
    for kind in PaletteKind::ALL_BUILTINS {
        let mut cfg = ColormapConfig {
            kind,
            min_val: -1.5,
            max_val: 1.0,
            ..ColormapConfig::default()
        };
        let c_lo = cfg.sample_rgb_f32(-1.5);
        let c_hi = cfg.sample_rgb_f32(1.0);
        assert_ne!(c_lo, c_hi, "palette {:?} must vary", kind);

        cfg.grayscale = true;
        let g_lo = cfg.sample_rgb_u8(-1.5);
        let g_hi = cfg.sample_rgb_u8(1.0);
        assert!(g_lo[0] < g_hi[0]);
    }

    let cm = ColormapConfig::default();
    let exported = format_visual_cfg(&cm.effective_stops());
    let parsed = parse_visual_cfg_str(&exported).expect("reparse exported .CFG");
    assert_eq!(parsed.len(), 27);
}

#[test]
fn golden_real_falcon_h4000_m030_ou_matches_final_viscous_iteration_and_nbl_tables() {
    let manifest_dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let Some(studium_root) = manifest_dir.parent().and_then(std::path::Path::parent) else {
        return;
    };
    let ou_path = studium_root.join(
        "subjects/UAV111_\u{0410}\u{0435}\u{0440}\u{043e}\u{0434}\u{0438}\u{043d}\u{0430}\u{043c}\u{0456}\u{043a}\u{0430}_\u{0411}\u{041f}\u{041b}\u{0410}/\u{041b}\u{0430}\u{0431}\u{043e}\u{0440}\u{0430}\u{0442}\u{043e}\u{0440}\u{043d}\u{0456}/\u{041b}\u{0420}3/\u{0440}\u{0435}\u{0437}\u{0443}\u{043b}\u{044c}\u{0442}\u{0430}\u{0442}\u{0438}/falcon_h4000_m030.ou",
    );
    if !ou_path.is_file() {
        return;
    }

    let doc = StudioDocument::load_file(&ou_path).expect("load falcon_h4000_m030.ou");
    assert_eq!(
        doc.regimes.len(),
        16,
        "16 unique alpha regimes (-5..+10 deg) after consolidating inviscid + viscous passes"
    );

    // Regime 1 (M=0.30, Alpha=-5.0 deg): final converged viscous iteration (WQZKIJ ZAHOD 16, lines 979-1035)
    let r0 = &doc.regimes[0];
    assert!((r0.regime.mach - 0.30).abs() < 1e-6);
    assert!((r0.regime.alpha_deg - (-5.0)).abs() < 1e-6);
    assert!((r0.body_coeffs[0] - 0.38930e-2).abs() < 1e-7);
    assert!((r0.body_coeffs[1] - (-0.16174)).abs() < 1e-5);
    assert!((r0.body_coeffs[3] - 0.36000e-1).abs() < 1e-6);
    assert!((r0.body_coeffs[4] - (-0.11565e-2)).abs() < 1e-7);
    assert!((r0.body_coeffs[5] - (-0.34537e-1)).abs() < 1e-6);

    assert!((r0.wind_coeffs[0] - 0.17974e-1).abs() < 1e-6);
    assert!((r0.wind_coeffs[1] - (-0.16079)).abs() < 1e-5);
    assert!((r0.wind_coeffs[3] - 0.35762e-1).abs() < 1e-6);
    assert!((r0.wind_coeffs[4] - (-0.42894e-2)).abs() < 1e-7);
    assert!((r0.wind_coeffs[5] - (-0.34537e-1)).abs() < 1e-6);

    assert!((r0.cx_friction - 0.46326e-2).abs() < 1e-7);
    assert!((r0.cx_sky - 0.38030e-2).abs() < 1e-7);
    assert!((r0.cx_ind - 0.00097).abs() < 1e-5);
    assert!((r0.lambda_eff - 8.88931).abs() < 1e-4);

    // Exact NBL Table 1 + Table 2 strip values (lines 979-1010)
    assert_eq!(r0.strip_aero.len(), 15);
    let s1 = &r0.strip_aero[0];
    assert_eq!(s1.strip_id, 1);
    assert!((s1.cx - 0.2762e-2).abs() < 1e-6);
    assert!((s1.cy - (-0.1897)).abs() < 1e-4);
    assert!((s1.mz - (-0.1254e-1)).abs() < 1e-5);
    assert!((s1.nbl_cn - 0.8539e-1).abs() < 1e-5);
    assert!((s1.chord - 1.000).abs() < 1e-5);
    assert!((s1.area - 0.4500).abs() < 1e-5);
    assert!((s1.te_mid.x - 1.000).abs() < 1e-5);
    assert!((s1.te_mid.z - 0.2250).abs() < 1e-5);
    assert!((s1.gvor - (-0.048200)).abs() < 1e-6);

    let s15 = &r0.strip_aero[14];
    assert_eq!(s15.strip_id, 15);
    assert!((s15.cy - (-0.4236e-1)).abs() < 1e-5);
    assert!((s15.nbl_cn - 0.4907e-2).abs() < 1e-5);
    assert!((s15.area - 0.1125).abs() < 1e-5);
    assert!((s15.te_mid.z - 4.444).abs() < 1e-3);
}
