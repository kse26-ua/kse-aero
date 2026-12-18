//! Corpus & hostile fuzz stress tests for `KSE Aero`.
//!
//! 1. Fuzzes all parsers (`.in`, `.ou`, `.geo`/`.dat`/`.3dr`, `.3do`, `.cfg`) with malformed,
//!    truncated, NaN/Inf, out-of-bounds, and binary inputs to guarantee zero panics.
//! 2. Automatically discovers and tests every real UAV111 lab `.in` & `.ou` file and
//!    every `VisualOld/*.CFG` palette present in the workspace.

use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};

use kse_aero::airfoil_studio::parse_uiuc_airfoil_dat;
use kse_aero::analysis::{
    compute_section_cut, run_mesh_diagnostics, SectionAxis, SectionSlicerConfig,
};
use kse_aero::colormap::{parse_visual_cfg_str, ColormapConfig};
use kse_aero::io_legacy::{
    decode_text_smart, parse_3do_str, parse_geo_str, parse_legacy_ou_str, ScalarField,
    SpatialFilter, StudioDocument,
};
use kse_aero::renderer::mesh_gpu::{build_scene_buffers_full, SceneSettings};

#[test]
fn hostile_malformed_and_fuzz_inputs_never_panic() {
    let hostile_samples: &[&str] = &[
        "",
        "   \r\n\t  ",
        "\0\0\x7f\x1b[31mBINARY_GARBAGE",
        "BORDER 0\n",
        "BORDER 1\n-1.0 0x00ff0000\n",
        "BORDER 3\nNaN 0xZZZZZZ\nInf 0x00112233\n",
        "Short GEO\n999999 500 10\n0.0 0.0 0.0\n",
        "Bad Indices GEO\n4 2 1\n0 0 0\n1 0 0\n1 1 0\n0 1 0\nGrp\n2\n4 0 999999 -5 2\n3 1 999 2\n",
        "NaN GEO\n4 1 1\nNaN Inf -Inf NaN\n1 0 0 1e309\n1 1 0 -1e309\n0 1 0 0.5\nGrp\n1\n4 1 2 3 4\n",
        "<Polyline 3D>\nBroken\n9999\n1.0 2.0\n",
        "<Polygon 3D>\nEmpty\n0\n",
        "MACH=0.2 ALPHA=5.0\ncxcymz:SHAR\n1.0 2.0\n",
        "MACH=NaN ALPHA=Inf BETA=-Inf\nIBLOCK=99999 ISIZE=50000 AREA=0.0\n",
    ];

    for (idx, sample) in hostile_samples.iter().enumerate() {
        let dummy = PathBuf::from(format!("fuzz_{idx}.dat"));
        let _ = parse_visual_cfg_str(sample);
        let _ = parse_geo_str(sample, &dummy);
        let _ = parse_3do_str(sample, &dummy);
        let _ = parse_legacy_ou_str(sample);
        let _ = StudioDocument::from_in_str(sample, None);
    }

    // Raw non-UTF8 CP1251 / arbitrary high-byte sequences
    let raw_bytes: Vec<u8> = (0..=255u8).collect();
    let decoded = decode_text_smart(&raw_bytes);
    assert_eq!(decoded.chars().count(), 256);

    // Deterministic seeded mutation pseudo-fuzzer across all parsers (240 mutated variants)
    let seeds: &[&str] = &[
        "Wing GEO\n4 1 1\n0 0 0\n0 0 1\n1 0 1\n1 0 0\nG1\n1\n4 1 2 3 4\n",
        "BORDER 3\n-1.0 0x00ff0000\n0.0 0x00ffffff\n1.0 0x000000ff\n",
        "NACA 0012\n1.0 0.0\n0.5 0.06\n0.0 0.0\n0.5 -0.06\n1.0 0.0\n",
        "OU\n MACH= 0.3 ALPHA= 4.0 BETA= 0.0\n IBLOCK= 1 KGSS= 1 AREA= 0.5 ISIZE= 1\n I X Y Z U V W CP VN\n 1 0.1 0.0 0.2 1.0 0.0 0.0 -0.2 0.0\n cxcymz:SHAR 1.0\n 0.01 0.4 0.0 0.0 0.0 -0.05\n",
    ];
    let mut rng: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut next_u64 = || {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        rng
    };
    for iter in 0..240usize {
        let mut bytes = seeds[iter % seeds.len()].as_bytes().to_vec();
        let edits = 1 + (next_u64() as usize % 6);
        for _ in 0..edits {
            if bytes.is_empty() {
                break;
            }
            let pos = next_u64() as usize % bytes.len();
            match next_u64() % 4 {
                0 => bytes[pos] = (next_u64() & 0xFF) as u8,
                1 => {
                    bytes.truncate(pos);
                }
                2 => bytes.insert(pos, b'9'),
                _ => {
                    let _ = bytes.remove(pos);
                }
            }
        }
        let mutated = decode_text_smart(&bytes);
        let dummy = PathBuf::from(format!("mut_{iter}.dat"));
        let _ = parse_visual_cfg_str(&mutated);
        let _ = parse_geo_str(&mutated, &dummy);
        let _ = parse_3do_str(&mutated, &dummy);
        let _ = parse_legacy_ou_str(&mutated);
        let _ = parse_uiuc_airfoil_dat(&mutated, 1, "Mut");
    }
}

fn collect_files_recursive(root: &Path, exts: &[&str], out: &mut Vec<PathBuf>) {
    let Ok(rd) = fs::read_dir(root) else {
        return;
    };
    for entry in rd.flatten() {
        let p = entry.path();
        if p.is_dir() {
            collect_files_recursive(&p, exts, out);
        } else if let Some(ext) = p.extension().and_then(|s| s.to_str()) {
            if exts.iter().any(|e| e.eq_ignore_ascii_case(ext)) {
                out.push(p);
            }
        }
    }
}

#[test]
fn full_workspace_corpus_cfg_in_and_ou_files_load_and_build_3d_scenes_cleanly() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let Some(studium_root) = manifest_dir.parent().and_then(Path::parent) else {
        return;
    };

    // 1. Test every reference .CFG palette in tools/Visual/VisualOld
    let visual_old = studium_root.join("tools/Visual/VisualOld");
    if visual_old.is_dir() {
        let mut cfgs = Vec::new();
        collect_files_recursive(&visual_old, &["cfg"], &mut cfgs);
        assert!(
            cfgs.len() >= 5,
            "expected at least 5 .CFG files in VisualOld"
        );
        for cfg_path in cfgs {
            let bytes = fs::read(&cfg_path).expect("read .cfg");
            let text = decode_text_smart(&bytes);
            let stops = parse_visual_cfg_str(&text)
                .unwrap_or_else(|e| panic!("failed to parse {}: {e}", cfg_path.display()));
            assert!(stops.len() >= 2);
        }
    }

    // 2. Test every UAV111 lab .in and .ou file across subjects/UAV111_*
    let subjects_dir = studium_root.join("subjects");
    if !subjects_dir.is_dir() {
        return;
    }
    let mut lab_files = Vec::new();
    collect_files_recursive(&subjects_dir, &["in", "ou", "geo"], &mut lab_files);
    lab_files.sort();

    let mut loaded_count = 0usize;
    let settings = SceneSettings::default();
    let slicer = SectionSlicerConfig {
        enabled: true,
        axis: SectionAxis::SpanZ,
        coordinate: 0.5,
        ..SectionSlicerConfig::default()
    };

    for path in &lab_files {
        let doc = StudioDocument::load_file(path)
            .unwrap_or_else(|e| panic!("failed to load corpus file {}: {e}", path.display()));
        assert!(
            !doc.mesh.panels.is_empty(),
            "empty mesh in {}",
            path.display()
        );

        let mut cmap = ColormapConfig {
            auto_range: true,
            ..ColormapConfig::default()
        };
        let cut = compute_section_cut(
            &doc,
            0,
            ScalarField::Cp,
            &slicer,
            &BTreeSet::new(),
            &SpatialFilter::default(),
            true,
        );
        let diag = run_mesh_diagnostics(&doc, 1.0e-4);
        let scene = build_scene_buffers_full(
            &doc,
            0,
            ScalarField::Cp,
            &mut cmap,
            &settings,
            None,
            Some((&slicer, &cut)),
            &diag.highlight_points,
        );
        assert!(
            !scene.tri_verts.is_empty(),
            "empty 3D scene triangles for {}",
            path.display()
        );
        loaded_count += 1;
    }

    println!("Verified {loaded_count} real workspace .in/.ou/.geo files with 3D scene + section + diagnostics.");
    assert!(
        loaded_count >= 80,
        "expected >= 80 real lab .in/.ou files, got {loaded_count}"
    );
}

#[test]
fn entire_source_tree_is_strictly_english() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let mut files = vec![
        manifest_dir.join("Cargo.toml"),
        manifest_dir.join("README.md"),
    ];
    collect_files_recursive(&manifest_dir.join("src"), &["rs", "glsl"], &mut files);
    collect_files_recursive(&manifest_dir.join("tests"), &["rs"], &mut files);

    let mut violations = Vec::new();
    for path in files {
        let text = fs::read_to_string(&path)
            .unwrap_or_else(|e| panic!("failed to read {}: {e}", path.display()));
        for (line_idx, line) in text.lines().enumerate() {
            if line.chars().any(|c| ('\u{0400}'..='\u{04FF}').contains(&c)) {
                let rel = path.strip_prefix(&manifest_dir).unwrap_or(&path);
                violations.push(format!("{}:{}: {}", rel.display(), line_idx + 1, line));
            }
        }
    }

    assert!(
        violations.is_empty(),
        "Found non-English (Cyrillic) text in source tree:\n{}",
        violations.join("\n")
    );
}
