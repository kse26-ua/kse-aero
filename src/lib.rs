//! **KSE Aero** — unified cross-platform 3D aerodynamic studio combining the
//! `pansym98` 3D panel-vortex solver, hardware OpenGL surface/flow viewer,
//! 3D cross-section & pressure-hedgehog analyzer, mesh diagnostics, interactive
//! multi-Mach 2D polars, and native Excel `.xlsx` exporter.

#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

pub mod airfoil_studio;
pub mod analysis;
pub mod app;
pub mod atmosphere;
pub mod camera;
pub mod chart_png;
pub mod colormap;
pub mod dialogs;
pub mod export_excel;
pub mod geometry_studio;
pub mod icon;
pub mod io_legacy;
pub mod mechanization;
pub mod plots;
pub mod renderer;
pub mod showcase_deck;
pub mod stability;
pub mod structural;
