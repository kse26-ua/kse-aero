#![cfg_attr(
    all(not(debug_assertions), not(test), target_os = "windows"),
    windows_subsystem = "windows"
)]
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

use std::env;
use std::path::PathBuf;
use std::process;

use eframe::egui;
use kse_aero::app::{BottomTab, GuiSelfTestConfig, KseAeroApp};
use kse_aero::export_excel::export_xlsx;
use kse_aero::icon::{app_icon_data, ensure_linux_desktop_integration};
use kse_aero::io_legacy::StudioDocument;
use pansym98::solver::{solve_all_regimes_with_options, SolveOptions};

fn print_help() {
    eprintln!("KSE Aero — 3D Aerodynamic Studio (Solver + 3D OpenGL Viewer + Polars + Excel)");
    eprintln!();
    eprintln!("USAGE:");
    eprintln!("  kse-aero [path/to/case.in | case.ou | case.geo | case.dat | case.3dr | case.3do]");
    eprintln!("  kse-aero --headless-check <file> [--xlsx <out.xlsx>]");
    eprintln!("  kse-aero --install-desktop");
}

fn main() -> eframe::Result<()> {
    let args: Vec<String> = env::args().skip(1).collect();
    let mut initial_file: Option<PathBuf> = None;
    let mut headless_file: Option<PathBuf> = None;
    let mut xlsx_out: Option<PathBuf> = None;
    let mut self_test_gui = false;
    let mut full_window_capture = false;
    let mut initial_tab: Option<BottomTab> = None;
    let mut initial_modal: Option<String> = None;
    let mut png_out: Option<PathBuf> = None;
    let mut bmp_out: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-h" | "--help" => {
                print_help();
                return Ok(());
            }
            "--install-desktop" => {
                ensure_linux_desktop_integration();
                println!("Registered KSE Aero desktop launcher and application icons.");
                return Ok(());
            }
            "--headless-check" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("error: missing file path after --headless-check");
                    process::exit(2);
                }
                headless_file = Some(PathBuf::from(&args[i]));
            }
            "--xlsx" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("error: missing path after --xlsx");
                    process::exit(2);
                }
                xlsx_out = Some(PathBuf::from(&args[i]));
            }
            "--self-test-gui" => {
                self_test_gui = true;
            }
            "--full-window" => {
                full_window_capture = true;
            }
            "--tab" => {
                i += 1;
                if i < args.len() {
                    initial_tab = match args[i].as_str() {
                        "results" | "plots" => Some(BottomTab::Plots),
                        "flaps" => Some(BottomTab::Mechanization),
                        "airfoils" => Some(BottomTab::AirfoilStudio),
                        "regimes" => Some(BottomTab::RegimesAndPhysics),
                        "editor" => Some(BottomTab::InEditor),
                        "sections" => Some(BottomTab::SectionSlicer),
                        "mesh" => Some(BottomTab::SceneAndDiagnostics),
                        _ => None,
                    };
                }
            }
            "--modal" => {
                i += 1;
                if i < args.len() {
                    initial_modal = Some(args[i].clone());
                }
            }
            "--png" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("error: missing path after --png");
                    process::exit(2);
                }
                png_out = Some(PathBuf::from(&args[i]));
            }
            "--bmp" => {
                i += 1;
                if i >= args.len() {
                    eprintln!("error: missing path after --bmp");
                    process::exit(2);
                }
                bmp_out = Some(PathBuf::from(&args[i]));
            }
            path => {
                initial_file = Some(PathBuf::from(path));
            }
        }
        i += 1;
    }

    if let Some(path) = headless_file {
        let mut doc = StudioDocument::load_file(&path).unwrap_or_else(|e| {
            eprintln!("error: {e}");
            process::exit(1);
        });
        if doc.regimes.is_empty() {
            if let Some(ref inp) = doc.parsed_input {
                doc.regimes =
                    solve_all_regimes_with_options(inp, &doc.mesh, SolveOptions::default())
                        .unwrap_or_else(|e| {
                            eprintln!("solver error: {e}");
                            process::exit(1);
                        });
            }
        }
        println!(
            "KSE Aero headless check OK: '{}' | strips={} | panels={} | regimes={}",
            doc.title,
            doc.mesh.strips.len(),
            doc.mesh.panels.len(),
            doc.regimes.len()
        );
        if let Some(xlsx_path) = xlsx_out {
            export_xlsx(&doc, doc.regimes.len() / 2, &xlsx_path).unwrap_or_else(|e| {
                eprintln!("xlsx error: {e}");
                process::exit(1);
            });
            println!("Exported Excel workbook: {}", xlsx_path.display());
        }
        return Ok(());
    }

    let self_test_cfg = if self_test_gui {
        let tmp = env::temp_dir();
        Some(GuiSelfTestConfig {
            screenshot_png: png_out.unwrap_or_else(|| tmp.join("kse_aero_selftest.png")),
            screenshot_bmp: bmp_out.unwrap_or_else(|| tmp.join("kse_aero_selftest.bmp")),
            frames_after_ready: 7,
            full_window_capture,
            initial_tab,
            initial_modal,
        })
    } else {
        None
    };

    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("KSE Aero — 3D Aerodynamic Studio")
            .with_app_id("kse-aero")
            .with_icon(app_icon_data())
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([960.0, 620.0]),
        depth_buffer: 24,
        multisampling: 4,
        ..Default::default()
    };

    let run_res = eframe::run_native(
        "KSE Aero — 3D Aerodynamic Studio",
        native_options,
        Box::new(move |cc| Ok(Box::new(KseAeroApp::new(cc, initial_file, self_test_cfg)))),
    );
    if let Err(ref err) = run_res {
        if !self_test_gui {
            let msg = format!(
                "KSE Aero could not initialize its 3D graphics window:\n\n{err}\n\n\
                 Please ensure your GPU driver supports OpenGL 2.0+ (in VirtualBox / VMs, enable 3D Acceleration)."
            );
            rfd::MessageDialog::new()
                .set_level(rfd::MessageLevel::Error)
                .set_title("KSE Aero — Startup Error")
                .set_description(&msg)
                .show();
        }
    }
    run_res
}
