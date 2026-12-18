//! Headless `egui::Context` UI simulation tests for `KSE Aero`.
//!
//! Pumps full UI frames of `KseAeroApp` across all menus, bottom dock tabs, modals,
//! in-app file browser, and injected `FileDialogService` outcomes to guarantee
//! zero UI panics across every user interaction path.

use std::fs;

use eframe::egui;
use kse_aero::app::{BottomTab, KseAeroApp, SolverJobResult, DEFAULT_DEMO_DECK};
use kse_aero::colormap::PaletteKind;
use kse_aero::dialogs::{DialogIntent, DialogOutcome, DialogSelection};
use kse_aero::io_legacy::ScalarField;
use kse_aero::mechanization::ControlDeviceKind;
use kse_aero::plots::ResultsViewMode;
use pansym98::solver::{solve_all_regimes_with_options, SolveOptions};

fn pump_frames_sized(app: &mut KseAeroApp, ctx: &egui::Context, count: usize, size: [f32; 2]) {
    for _ in 0..count {
        let raw_input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::Vec2::new(size[0], size[1]),
            )),
            ..Default::default()
        };
        let _ = ctx.run(raw_input, |ctx| {
            app.run_ui_frame(ctx);
        });
    }
}

fn pump_frames(app: &mut KseAeroApp, ctx: &egui::Context, count: usize) {
    pump_frames_sized(app, ctx, count, [1440.0, 900.0]);
}

#[test]
fn headless_egui_drives_all_tabs_modals_palettes_and_dialog_outcomes_without_panic() {
    let ctx = egui::Context::default();
    let mut app = KseAeroApp::new_headless(&ctx, None, false);

    // 0. Clean startup with no file argument must open an empty 3D scene + welcome overlay
    assert!(app.doc.is_empty(), "startup without file argument must be empty");
    assert!(!app.show_bottom_panel);
    pump_frames(&mut app, &ctx, 3);

    // Load the on-demand 15%-thick cambered NACA 4415 sample 3D wing and verify real 3D thickness
    app.editor_buffer = DEFAULT_DEMO_DECK.to_string();
    assert!(app.apply_editor_preview());
    app.show_bottom_panel = true;
    assert!(!app.doc.is_empty());
    let min_y = app
        .doc
        .mesh
        .panels
        .iter()
        .flat_map(|p| p.corners.iter().map(|c| c.y))
        .fold(f64::INFINITY, f64::min);
    let max_y = app
        .doc
        .mesh
        .panels
        .iter()
        .flat_map(|p| p.corners.iter().map(|c| c.y))
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(
        max_y - min_y > 0.16,
        "sample NACA 4415 3D wing must have substantial 3D vertical thickness + dihedral, got {}",
        max_y - min_y
    );

    // Solve synchronously once so all regime-dependent tabs (Plots, PolarTable, Exports) are populated
    let inp = app.doc.parsed_input.clone().expect("sample input");
    app.doc.regimes =
        solve_all_regimes_with_options(&inp, &app.doc.mesh, SolveOptions::default()).expect("solve");
    app.active_regime = 4;
    app.mark_dirty();

    // 1. Cycle through every bottom dock tab (all 7 tabs, both normal and maximized dock height)
    for maximized in [false, true, false] {
        app.dock_maximized = maximized;
        for tab in [
            BottomTab::Plots,
            BottomTab::Mechanization,
            BottomTab::AirfoilStudio,
            BottomTab::RegimesAndPhysics,
            BottomTab::InEditor,
            BottomTab::SectionSlicer,
            BottomTab::SceneAndDiagnostics,
        ] {
            app.bottom_tab = tab;
            pump_frames(&mut app, &ctx, 2);
        }
    }

    // 1a. Exercise Multi-Run Polar Pinning + Results view modes (Plots | Table | Split)
    assert!(app.plots_state.pin_document_run(&app.doc, Some("Clean Baseline")));
    app.bottom_tab = BottomTab::Plots;
    for mode in [
        ResultsViewMode::Table,
        ResultsViewMode::Split,
        ResultsViewMode::Plots,
    ] {
        app.plots_state.view_mode = mode;
        pump_frames(&mut app, &ctx, 2);
    }

    // 1b. Exercise interactive 3D high-lift & control-surface builder across all 4 device modes + stacking
    app.bottom_tab = BottomTab::Mechanization;
    let clean_panel_count = app.doc.mesh.panels.len();
    for kind in ControlDeviceKind::ALL {
        app.mech_config.kind = kind;
        app.mech_config.deflection_deg = 22.0;
        app.preview_mechanization_live().expect("live 3D mechanization preview");
        pump_frames(&mut app, &ctx, 2);
    }
    app.mech_config.kind = ControlDeviceKind::SingleSlottedFlap;
    app.mech_config.span_start_pct = 12.0;
    app.mech_config.span_end_pct = 54.0;
    app.commit_current_mechanization_device()
        .expect("commit slotted flap");
    assert_eq!(app.mech_committed_devices.len(), 1);
    app.mech_config.kind = ControlDeviceKind::DifferentialAileron;
    app.preview_mechanization_live()
        .expect("stack differential aileron");
    app.toggle_clean_baseline_ghost();
    assert!(app.has_clean_baseline_ghost());
    pump_frames(&mut app, &ctx, 2);
    app.reset_mechanization_to_clean();
    assert_eq!(app.doc.mesh.panels.len(), clean_panel_count);
    assert!(!app.has_clean_baseline_ghost());
    // Re-solve clean baseline so downstream export assertions have active regime results
    let inp_clean = app.doc.parsed_input.clone().expect("clean input");
    app.doc.regimes =
        solve_all_regimes_with_options(&inp_clean, &app.doc.mesh, SolveOptions::default())
            .expect("re-solve clean");
    app.active_regime = 4;
    app.mark_dirty();

    // 2. Cycle through all 15 scalar fields and all 7 palettes + grayscale + isolines + HUD labels
    app.scene_settings.show_node_numbers = true;
    app.scene_settings.show_node_values = true;
    app.section_slicer.enabled = true;
    app.colormap.show_isolines = true;

    for field in ScalarField::ALL {
        app.scalar_field = field;
        app.mark_dirty();
        pump_frames(&mut app, &ctx, 1);
    }
    for pal in PaletteKind::ALL_BUILTINS {
        app.colormap.kind = pal;
        app.colormap.grayscale = !app.colormap.grayscale;
        app.mark_dirty();
        pump_frames(&mut app, &ctx, 1);
    }

    // 3. Open and render all 5 floating modals: Set User View, BORDER Color Table, Shortcuts Reference (F1), About, and In-App File Browser
    app.show_user_view_window = true;
    app.show_border_window = true;
    app.show_shortcuts_window = true;
    app.show_about_window = true;
    app.dialogs
        .open_in_app_browser(DialogIntent::OpenDocument, None);
    pump_frames(&mut app, &ctx, 3);
    assert!(app.dialogs.in_app_browser.is_open);
    app.dialogs.in_app_browser.is_open = false;
    app.show_border_window = false;
    app.show_shortcuts_window = false;
    app.show_user_view_window = false;
    app.show_about_window = false;

    // 3b. Verify Close Model (Ctrl+W / File -> New / Close Model) resets to empty workspace and restore sample wing
    app.close_document();
    assert!(app.doc.is_empty());
    pump_frames(&mut app, &ctx, 2);
    app.editor_buffer = DEFAULT_DEMO_DECK.to_string();
    assert!(app.apply_editor_preview());
    let inp_restored = app.doc.parsed_input.clone().expect("restored input");
    app.doc.regimes =
        solve_all_regimes_with_options(&inp_restored, &app.doc.mesh, SolveOptions::default())
            .expect("solve restored");
    app.active_regime = 4;
    app.show_bottom_panel = true;
    app.mark_dirty();

    // 4. Verify portal failure seamlessly triggers in-app browser fallback + error banner (zero crash!)
    app.dialogs.inject_outcome(DialogOutcome {
        intent: DialogIntent::OpenDocument,
        selection: DialogSelection::Failed("simulated xdg-portal failure".into()),
    });
    pump_frames(&mut app, &ctx, 2);
    assert!(app.dialogs.in_app_browser.is_open);
    assert!(app.error_banner.is_some());
    app.dialogs.in_app_browser.is_open = false;

    // 5. Exercise every save/export/open dialog intent end-to-end through FileDialogService
    let tmp = std::env::temp_dir().join(format!("kse_ui_sim_{}", std::process::id()));
    fs::create_dir_all(&tmp).expect("tmp dir");

    let saved_in = tmp.join("case.in");
    let saved_cfg = tmp.join("palette.cfg");
    let saved_af_dat = tmp.join("naca4415_export.dat");
    let saved_xlsx = tmp.join("out.xlsx");
    let saved_csv = tmp.join("out.csv");
    let saved_ou = tmp.join("out.ou");
    let saved_res = tmp.join("out.res");
    let saved_geo = tmp.join("out.geo");
    let saved_dat = tmp.join("out_scalar.dat");
    let saved_dxf = tmp.join("out.dxf");

    for (intent, path) in [
        (DialogIntent::SaveIn, saved_in.clone()),
        (DialogIntent::SaveCfg, saved_cfg.clone()),
        (DialogIntent::ExportAirfoilDat, saved_af_dat.clone()),
        (DialogIntent::ExportXlsx, saved_xlsx.clone()),
        (DialogIntent::ExportCsv, saved_csv.clone()),
        (DialogIntent::ExportOu, saved_ou.clone()),
        (DialogIntent::ExportRes, saved_res.clone()),
        (DialogIntent::ExportGeo, saved_geo.clone()),
        (DialogIntent::ExportScalarGeo, saved_dat.clone()),
        (DialogIntent::ExportDxf, saved_dxf.clone()),
    ] {
        app.dialogs.inject_outcome(DialogOutcome {
            intent,
            selection: DialogSelection::Picked(path.clone()),
        });
        pump_frames(&mut app, &ctx, 1);
        assert!(path.is_file(), "expected exported file {}", path.display());
    }

    // Verify safe Ctrl+S overwrite guard: modifying a disk-backed .in file sets `modified_from_disk_source = true`
    let orig_disk_bytes = fs::read_to_string(&saved_in).expect("read original saved_in");
    app.mech_config.deflection_deg = 18.0;
    app.preview_mechanization_live().expect("modify disk-backed model");
    assert!(
        app.modified_from_disk_source,
        "GUI modification on disk-backed .in file must enable overwrite guard"
    );
    // Re-importing exported .dat airfoil through DialogIntent::ImportAirfoilDat works cleanly
    app.dialogs.inject_outcome(DialogOutcome {
        intent: DialogIntent::ImportAirfoilDat,
        selection: DialogSelection::Picked(saved_af_dat),
    });
    pump_frames(&mut app, &ctx, 1);
    assert_eq!(
        fs::read_to_string(&saved_in).expect("re-read original saved_in"),
        orig_disk_bytes,
        "original disk .in file must remain untouched until user confirms a save target"
    );

    // Re-open exported .cfg, overlay exported .dat, and re-open exported .ou via injected dialog outcomes!
    app.dialogs.inject_outcome(DialogOutcome {
        intent: DialogIntent::OpenCfg,
        selection: DialogSelection::Picked(saved_cfg),
    });
    app.dialogs.inject_outcome(DialogOutcome {
        intent: DialogIntent::AddOverlayGeometry,
        selection: DialogSelection::Picked(saved_dat),
    });
    pump_frames(&mut app, &ctx, 2);
    assert_eq!(app.doc.overlays.len(), 1);
    assert_eq!(app.colormap.kind, PaletteKind::CustomCfg);

    app.dialogs.inject_outcome(DialogOutcome {
        intent: DialogIntent::OpenDocument,
        selection: DialogSelection::Picked(saved_ou),
    });
    pump_frames(&mut app, &ctx, 2);
    assert_eq!(app.doc.regimes.len(), 7);

    // Invalid editor text preview must set error_banner cleanly without panicking
    app.editor_buffer = "CORRUPTED NON-NUMERIC INPUT DECK".into();
    assert!(!app.apply_editor_preview());
    assert!(app.error_banner.is_some());
    app.editor_buffer = DEFAULT_DEMO_DECK.into();
    assert!(app.apply_editor_preview());

    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn empty_startup_welcome_card_never_occludes_in_app_browser_or_modals() {
    let ctx = egui::Context::default();
    let mut app = KseAeroApp::new_headless(&ctx, None, false);
    assert!(app.doc.is_empty());
    assert!(!app.has_open_modal());

    // 1. On empty startup with no modal open, center of viewport belongs to Background (CentralPanel), NEVER Foreground
    pump_frames(&mut app, &ctx, 2);
    let center = egui::Pos2::new(720.0, 450.0);
    if let Some(top_layer) = ctx.layer_id_at(center) {
        assert_eq!(
            top_layer.order,
            egui::Order::Background,
            "welcome card must render on Background layer so menus and modals always appear above it"
        );
    }

    // 2. Open In-App File Browser while scene is STILL empty: top layer at screen center MUST be the modal (Order::Middle)!
    app.dialogs
        .open_in_app_browser(DialogIntent::OpenDocument, None);
    assert!(app.has_open_modal());
    pump_frames(&mut app, &ctx, 3);

    let modal_layer = ctx
        .layer_id_at(center)
        .expect("expected active layer at screen center when In-App File Browser is open");
    assert_eq!(
        modal_layer.order,
        egui::Order::Middle,
        "In-App File Browser modal must be the topmost interactive layer at screen center (never occluded by welcome card!)"
    );
    assert_eq!(
        modal_layer.id,
        egui::Id::new("kse_in_app_file_browser_modal")
    );

    // 3. Pressing Escape must close In-App File Browser cleanly and restore empty welcome state
    let esc_input = egui::RawInput {
        screen_rect: Some(egui::Rect::from_min_size(
            egui::Pos2::ZERO,
            egui::Vec2::new(1440.0, 900.0),
        )),
        events: vec![egui::Event::Key {
            key: egui::Key::Escape,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        }],
        ..Default::default()
    };
    let _ = ctx.run(esc_input, |ctx| {
        app.run_ui_frame(ctx);
    });
    pump_frames(&mut app, &ctx, 1);
    assert!(!app.dialogs.in_app_browser.is_open);
    assert!(!app.has_open_modal());
}

#[test]
fn all_source_ui_glyphs_exist_in_egui_proportional_and_monospace_fonts() {
    let ctx = egui::Context::default();
    let mut app = KseAeroApp::new_headless(&ctx, None, false);
    pump_frames(&mut app, &ctx, 1);

    let src_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("src");
    let mut files = Vec::new();
    let mut stack = vec![src_root];
    while let Some(dir) = stack.pop() {
        if let Ok(rd) = fs::read_dir(dir) {
            for entry in rd.flatten() {
                let p = entry.path();
                if p.is_dir() {
                    stack.push(p);
                } else if p.extension().and_then(|s| s.to_str()) == Some("rs") {
                    files.push(p);
                }
            }
        }
    }

    let mut unique_chars = std::collections::BTreeSet::new();
    for p in files {
        let txt = fs::read_to_string(&p).expect("read rs");
        for ch in txt.chars() {
            if (ch as u32) > 127 {
                unique_chars.insert(ch);
            }
        }
    }

    let mut missing = Vec::new();
    ctx.fonts(|fonts| {
        let prop_id = egui::FontId::proportional(14.0);
        let mono_id = egui::FontId::monospace(13.0);
        for ch in unique_chars {
            let s = ch.to_string();
            let in_prop = fonts.has_glyphs(&prop_id, &s);
            let in_mono = fonts.has_glyphs(&mono_id, &s);
            if !in_prop || !in_mono {
                missing.push(format!(
                    "U+{:04X} '{}' (prop={in_prop}, mono={in_mono})",
                    ch as u32, ch
                ));
            }
        }
    });

    assert!(
        missing.is_empty(),
        "Found UI characters missing from egui embedded fonts (would render as tofu boxes!):\n{}",
        missing.join("\n")
    );
}

#[test]
fn all_tabs_and_modals_fit_at_150pct_laptop_and_desktop_sizes() {
    for screen_size in [[1024.0_f32, 620.0], [1440.0, 900.0]] {
        let ctx = egui::Context::default();
        let mut app = KseAeroApp::new_headless(&ctx, None, false);

        // 1. Empty workspace with Welcome Card at compact & desktop resolutions
        pump_frames_sized(&mut app, &ctx, 2, screen_size);

        // 2. Load & solve model and verify every dock tab + Results mode
        app.editor_buffer = DEFAULT_DEMO_DECK.to_string();
        assert!(app.apply_editor_preview());
        let inp = app.doc.parsed_input.clone().expect("sample input");
        app.doc.regimes =
            solve_all_regimes_with_options(&inp, &app.doc.mesh, SolveOptions::default())
                .expect("solve");
        app.active_regime = 4;
        app.show_bottom_panel = true;
        app.mark_dirty();

        for maximized in [false, true] {
            app.dock_maximized = maximized;
            for tab in [
                BottomTab::Plots,
                BottomTab::Mechanization,
                BottomTab::AirfoilStudio,
                BottomTab::RegimesAndPhysics,
                BottomTab::InEditor,
                BottomTab::SectionSlicer,
                BottomTab::SceneAndDiagnostics,
            ] {
                app.bottom_tab = tab;
                pump_frames_sized(&mut app, &ctx, 2, screen_size);
            }
        }
        app.dock_maximized = false;
        app.bottom_tab = BottomTab::Plots;
        for mode in [
            ResultsViewMode::Plots,
            ResultsViewMode::Table,
            ResultsViewMode::Split,
        ] {
            app.plots_state.view_mode = mode;
            pump_frames_sized(&mut app, &ctx, 2, screen_size);
        }

        // 3. Verify all 5 floating modals stay strictly bounded within screen_rect
        let screen_rect = egui::Rect::from_min_size(
            egui::Pos2::ZERO,
            egui::Vec2::new(screen_size[0], screen_size[1]),
        );

        type ModalToggle = fn(&mut KseAeroApp, bool);
        let modal_cases: [(&str, ModalToggle); 5] = [
            ("InAppFileBrowser", |a, open| {
                if open {
                    a.dialogs
                        .open_in_app_browser(DialogIntent::OpenDocument, None);
                } else {
                    a.dialogs.in_app_browser.is_open = false;
                }
            }),
            ("SetUserView", |a, open| a.show_user_view_window = open),
            ("BorderColorTable", |a, open| a.show_border_window = open),
            ("Shortcuts", |a, open| a.show_shortcuts_window = open),
            ("About", |a, open| a.show_about_window = open),
        ];

        for (label, toggle) in modal_cases {
            toggle(&mut app, true);
            pump_frames_sized(&mut app, &ctx, 3, screen_size);
            let mut checked_any = false;
            ctx.memory(|mem| {
                for id in mem.layer_ids() {
                    if id.order == egui::Order::Middle {
                        if let Some(rect) = mem.area_rect(id.id) {
                            checked_any = true;
                            assert!(
                                rect.width() <= screen_rect.width() + 2.0
                                    && rect.height() <= screen_rect.height() + 2.0,
                                "{label} modal {:?} exceeded screen {:?}!",
                                rect.size(),
                                screen_rect.size()
                            );
                        }
                    }
                }
            });
            assert!(
                checked_any,
                "expected active Middle-layer modal rect for {label} at {screen_size:?}"
            );
            toggle(&mut app, false);
            pump_frames_sized(&mut app, &ctx, 1, screen_size);
        }
    }
}

#[test]
fn background_solver_discards_stale_and_mismatched_results_and_invalidates_on_regime_edit() {
    let ctx = egui::Context::default();
    let mut app = KseAeroApp::new_headless(&ctx, None, false);

    // 1. Load model A and solve synchronously
    app.editor_buffer = DEFAULT_DEMO_DECK.to_string();
    assert!(app.apply_editor_preview());
    let inp_a = app.doc.parsed_input.clone().expect("model A input");
    let solved_a =
        solve_all_regimes_with_options(&inp_a, &app.doc.mesh, SolveOptions::default())
            .expect("solve A");
    let expected_panels_a = app.doc.mesh.panels.len();

    // Commit matching result via apply_solver_job_result
    let ok_job = SolverJobResult {
        job_id: app.active_solver_job_id(),
        document_revision: app.document_revision,
        input_revision: app.input_revision,
        expected_panel_count: expected_panels_a,
        regimes: Ok(solved_a.clone()),
        elapsed_ms: 12,
    };
    assert!(app.apply_solver_job_result(ok_job));
    assert_eq!(app.doc.regimes.len(), 7);
    assert_eq!(app.solved_revision, Some(app.input_revision));

    // 2. Editing Mach/Alpha/viS (rebuild_mesh == false) MUST invalidate stale results immediately!
    let mut edited_inp = inp_a.clone();
    edited_inp.regimes[0].mach = 0.55;
    edited_inp.regimes[0].alpha_deg = 9.0;
    let prev_input_rev = app.input_revision;
    let prev_job_id = app.active_solver_job_id();
    app.apply_parsed_input_update(edited_inp, false);
    assert!(app.input_revision > prev_input_rev);
    assert_eq!(app.solved_revision, None);
    assert!(
        app.doc.regimes.is_empty(),
        "editing flight regimes must clear stale solutions immediately"
    );

    // 3. Stale solver result from previous job_id / input_revision must be rejected!
    let stale_job = SolverJobResult {
        job_id: prev_job_id,
        document_revision: app.document_revision,
        input_revision: prev_input_rev,
        expected_panel_count: expected_panels_a,
        regimes: Ok(solved_a.clone()),
        elapsed_ms: 40,
    };
    assert!(
        !app.apply_solver_job_result(stale_job),
        "stale background result must be discarded"
    );
    assert!(app.doc.regimes.is_empty());

    // 4. Close document -> old document_revision result must be discarded!
    let old_doc_rev = app.document_revision;
    app.close_document();
    assert!(app.document_revision > old_doc_rev);
    let closed_doc_job = SolverJobResult {
        job_id: app.active_solver_job_id(),
        document_revision: old_doc_rev,
        input_revision: app.input_revision,
        expected_panel_count: 0,
        regimes: Ok(solved_a.clone()),
        elapsed_ms: 15,
    };
    assert!(
        !app.apply_solver_job_result(closed_doc_job),
        "result targeting closed document revision must be discarded"
    );
    assert!(app.doc.regimes.is_empty());

    // 5. Panel count mismatch against current mesh must be rejected even if IDs match!
    app.editor_buffer = DEFAULT_DEMO_DECK.to_string();
    assert!(app.apply_editor_preview());
    let mut bad_panel_regs = solved_a;
    bad_panel_regs[0].panel_flows.pop();
    let mismatch_job = SolverJobResult {
        job_id: app.active_solver_job_id(),
        document_revision: app.document_revision,
        input_revision: app.input_revision,
        expected_panel_count: app.doc.mesh.panels.len(),
        regimes: Ok(bad_panel_regs),
        elapsed_ms: 5,
    };
    assert!(
        !app.apply_solver_job_result(mismatch_job),
        "panel_flows length mismatch must be rejected safely"
    );
    assert!(app.doc.regimes.is_empty());
    assert!(app.error_banner.is_some());
}
