//! 3D aerodynamic scene geometry assembly, smooth nodal/panel colormapping,
//! 3D cross-section & normal-pressure "hedgehog" rendering, overlay geometries,
//! suspect-node highlight markers, and Möller–Trumbore ray-panel picking.

use std::collections::{BTreeMap, BTreeSet};

use pansym98::model::{AircraftMesh, Vec3};

use crate::analysis::{SectionAxis, SectionCutResult, SectionSlicerConfig};
use crate::camera::{add3, cross3, dot3, normalize3, sub3};
use crate::colormap::ColormapConfig;
use crate::io_legacy::{ScalarField, SpatialFilter, StudioDocument, Transform3D};

/// Layer, background, label, and filter settings for the 3D scene.
#[derive(Debug, Clone)]
pub struct SceneSettings {
    pub hidden_elements: BTreeSet<i32>,
    pub show_surface: bool,
    pub show_wireframe: bool,
    pub mirror_symmetry: bool,
    pub show_wake: bool,
    pub show_normals: bool,
    pub show_velocities: bool,
    pub show_streamlines: bool,
    pub show_probes: bool,
    pub show_jets: bool,
    pub show_ground: bool,
    pub show_axes: bool,
    /// Custom background RGB color.
    pub bg_rgb: [u8; 3],
    pub lighting: bool,
    /// Crease-aware Gouraud smooth vertex normals & nodal scalar interpolation.
    pub smooth_shading: bool,
    /// Show panel/node index numbers in 3D viewport.
    pub show_node_numbers: bool,
    /// Show numeric scalar values in 3D viewport.
    pub show_node_values: bool,
    /// Spatial domain & upper/lower surface filter.
    pub spatial_filter: SpatialFilter,
}

impl Default for SceneSettings {
    fn default() -> Self {
        Self {
            hidden_elements: BTreeSet::new(),
            show_surface: true,
            show_wireframe: true,
            mirror_symmetry: true,
            show_wake: false,
            show_normals: false,
            show_velocities: false,
            show_streamlines: true,
            show_probes: true,
            show_jets: true,
            show_ground: true,
            show_axes: true,
            bg_rgb: [15, 19, 26],
            lighting: true,
            smooth_shading: true,
            show_node_numbers: false,
            show_node_values: false,
            spatial_filter: SpatialFilter::default(),
        }
    }
}

impl SceneSettings {
    pub fn is_dark_background(&self) -> bool {
        let lum = 0.299 * (self.bg_rgb[0] as f32)
            + 0.587 * (self.bg_rgb[1] as f32)
            + 0.114 * (self.bg_rgb[2] as f32);
        lum < 140.0
    }

    pub fn bg_rgba_f32(&self) -> [f32; 4] {
        [
            self.bg_rgb[0] as f32 / 255.0,
            self.bg_rgb[1] as f32 / 255.0,
            self.bg_rgb[2] as f32 / 255.0,
            1.0,
        ]
    }
}

/// Vertex attributes for shaded/colormapped surface triangles (`11` floats = `44` bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct PanelVertex {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 3],
    pub scalar_norm: f32,
    pub highlight: f32,
}

/// Vertex attributes for 3D line overlays (`7` floats = `28` bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct LineVertex {
    pub pos: [f32; 3],
    pub color: [f32; 4],
}

/// Result of clicking a 3D panel in the viewport (`Panel Info`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PickedPanel {
    pub panel_idx: usize,
    pub strip_idx: usize,
    pub mirrored_side: bool,
    pub hit_point: [f32; 3],
    pub distance: f32,
}

/// Projected 3D HUD label anchor.
#[derive(Debug, Clone, Copy)]
pub struct HudLabel3D {
    pub pos: [f32; 3],
    pub panel_number: usize,
    pub scalar_value: f32,
}

/// Packed CPU scene geometry ready to upload to OpenGL VBOs.
#[derive(Debug, Clone, Default)]
pub struct BuiltScene {
    pub tri_verts: Vec<PanelVertex>,
    pub line_verts: Vec<LineVertex>,
    pub hud_labels: Vec<HudLabel3D>,
    pub bounds_min: [f32; 3],
    pub bounds_max: [f32; 3],
    pub scalar_min: f32,
    pub scalar_max: f32,
}

const ELEMENT_PALETTE: [[f32; 3]; 8] = [
    [0.27, 0.62, 0.96],
    [0.86, 0.88, 0.92],
    [0.32, 0.82, 0.56],
    [0.96, 0.66, 0.25],
    [0.74, 0.48, 0.95],
    [0.95, 0.42, 0.52],
    [0.25, 0.84, 0.86],
    [0.88, 0.82, 0.34],
];

#[inline]
fn v3f(v: Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

#[inline]
fn mirror_z(p: [f32; 3]) -> [f32; 3] {
    [p[0], p[1], -p[2]]
}

/// Return the set of `FIN >= 1` element IDs that lie directly on the aircraft symmetry plane `Z = 0`
/// (single centerline vertical tail fins whose `Z` extent straddles `0.0`).
///
/// Off-center `FIN >= 1` elements (such as twin-boom H-tail fins at `Z = +0.25 m` or wingtip endplates)
/// are NOT included, so symmetry mirroring renders both port and starboard vertical tails cleanly.
pub fn centerline_fin_elements(mesh: &AircraftMesh) -> BTreeSet<i32> {
    let mut fin_z_bounds: BTreeMap<i32, (f64, f64)> = BTreeMap::new();
    for p in &mesh.panels {
        let Some(strip) = mesh.strips.get(p.strip_idx) else {
            continue;
        };
        if strip.fin < 1 {
            continue;
        }
        let entry = fin_z_bounds
            .entry(strip.element_id)
            .or_insert((f64::INFINITY, f64::NEG_INFINITY));
        for c in &p.corners {
            entry.0 = entry.0.min(c.z);
            entry.1 = entry.1.max(c.z);
        }
    }
    fin_z_bounds
        .into_iter()
        .filter(|(_, (zmin, zmax))| *zmin <= 1.0e-3 && *zmax >= -1.0e-3)
        .map(|(eid, _)| eid)
        .collect()
}

/// Compute surface-only bounding box (including visible overlays, excluding far wake rays) for camera framing.
pub fn compute_mesh_bounds(doc: &StudioDocument, mirror_symmetry: bool) -> ([f32; 3], [f32; 3]) {
    let mut bmin = [f32::INFINITY; 3];
    let mut bmax = [f32::NEG_INFINITY; 3];
    let do_mirror = mirror_symmetry && doc.mesh.symmetry > 0;
    let centerline_fins = centerline_fin_elements(&doc.mesh);

    let mut include_pt = |pt: [f32; 3], mir: bool| {
        for k in 0..3 {
            bmin[k] = bmin[k].min(pt[k]);
            bmax[k] = bmax[k].max(pt[k]);
        }
        if mir {
            bmin[2] = bmin[2].min(-pt[2]);
            bmax[2] = bmax[2].max(-pt[2]);
        }
    };

    for p in &doc.mesh.panels {
        let elem_id = doc
            .mesh
            .strips
            .get(p.strip_idx)
            .map(|s| s.element_id)
            .unwrap_or(1);
        let mirror_panel = do_mirror && !centerline_fins.contains(&elem_id);
        for c in &p.corners {
            let pt = v3f(doc.base_transform.apply_point(*c));
            include_pt(pt, mirror_panel);
        }
    }

    for line in &doc.polylines {
        for c in line {
            include_pt(v3f(doc.base_transform.apply_point(*c)), false);
        }
    }

    for ov in &doc.overlays {
        if !ov.visible {
            continue;
        }
        let ov_mirror = mirror_symmetry && ov.mesh.symmetry > 0;
        for p in &ov.mesh.panels {
            for c in &p.corners {
                include_pt(v3f(ov.transform.apply_point(*c)), ov_mirror);
            }
        }
        for line in &ov.polylines {
            for c in line {
                include_pt(v3f(ov.transform.apply_point(*c)), false);
            }
        }
    }

    if !bmin[0].is_finite() {
        ([-1.0, -1.0, -1.0], [1.0, 1.0, 1.0])
    } else {
        (bmin, bmax)
    }
}

/// Assemble surface triangles, line overlays, 3D cross-section / normal-pressure graphs,
/// overlay objects, and diagnostic markers for the active document and regime.
#[allow(clippy::too_many_arguments)]
pub fn build_scene_buffers_full(
    doc: &StudioDocument,
    regime_idx: usize,
    field: ScalarField,
    colormap: &mut ColormapConfig,
    settings: &SceneSettings,
    selected: Option<PickedPanel>,
    section_overlay: Option<(&SectionSlicerConfig, &SectionCutResult)>,
    diagnostic_points: &[[f32; 3]],
) -> BuiltScene {
    let scalars = doc.evaluate_panel_scalars(regime_idx, field);
    let use_element_colors = field == ScalarField::ElementId
        || (doc.regimes.is_empty() && doc.geo_corner_scalars.is_none());

    let do_mirror = settings.mirror_symmetry && doc.mesh.symmetry > 0;
    let centerline_fins = centerline_fin_elements(&doc.mesh);

    let mut s_min = f32::INFINITY;
    let mut s_max = f32::NEG_INFINITY;
    if !use_element_colors {
        for (i, &val) in scalars.iter().enumerate() {
            if let Some(panel) = doc.mesh.panels.get(i) {
                let elem_id = doc
                    .mesh
                    .strips
                    .get(panel.strip_idx)
                    .map(|s| s.element_id)
                    .unwrap_or(1);
                let mirror_panel = do_mirror && !centerline_fins.contains(&elem_id);
                let visible = settings
                    .spatial_filter
                    .accepts_panel_in_world(panel, &doc.base_transform, false)
                    || (mirror_panel
                        && settings
                            .spatial_filter
                            .accepts_panel_in_world(panel, &doc.base_transform, true));
                if !visible {
                    continue;
                }
                if !settings.hidden_elements.contains(&elem_id) && val.is_finite() {
                    s_min = s_min.min(val);
                    s_max = s_max.max(val);
                }
            }
        }
    }
    if !s_min.is_finite() {
        let (d0, d1) = field.default_range();
        s_min = d0;
        s_max = d1;
    }
    if (s_max - s_min).abs() < 1.0e-6 {
        s_max = s_min + 1.0;
    }
    if colormap.auto_range && !use_element_colors {
        colormap.min_val = s_min;
        colormap.max_val = s_max;
    }

    let cm_lo = colormap.min_val;
    let cm_span = (colormap.max_val - cm_lo).abs().max(1.0e-6);

    let (bounds_min, bounds_max) = compute_mesh_bounds(doc, settings.mirror_symmetry);

    let n_panels = doc.mesh.panels.len();
    let mut tri_verts = Vec::with_capacity(n_panels * 12);
    let mut line_verts = Vec::with_capacity(n_panels * 16);
    let mut hud_labels = Vec::new();
    let collect_labels = settings.show_node_numbers || settings.show_node_values;
    let label_stride = (n_panels / 350).max(1);

    let dark_bg = settings.is_dark_background();
    let dense_alpha = if n_panels > 1200 {
        0.22
    } else if n_panels > 500 {
        0.32
    } else {
        0.42
    };
    let wire_color = if dark_bg {
        if settings.show_surface {
            [0.05, 0.07, 0.10, dense_alpha]
        } else {
            [0.45, 0.76, 0.98, 0.90]
        }
    } else if settings.show_surface {
        [0.10, 0.12, 0.16, dense_alpha]
    } else {
        [0.12, 0.28, 0.55, 0.90]
    };

    let flip_base = doc.base_transform.determinant_negative();
    let use_nodal_geo_scalars = !use_element_colors
        && (field == ScalarField::CustomGeoScalar || doc.regimes.is_empty())
        && doc.geo_corner_scalars.is_some();

    let (welded_normals, welded_scalars) = if settings.smooth_shading && n_panels > 0 {
        compute_welded_gouraud_attributes(
            &doc.mesh,
            &doc.base_transform,
            flip_base,
            if !use_element_colors && !use_nodal_geo_scalars {
                Some(&scalars)
            } else {
                None
            },
        )
    } else {
        (Vec::new(), Vec::new())
    };

    for (p_idx, p) in doc.mesh.panels.iter().enumerate() {
        let strip = doc.mesh.strips.get(p.strip_idx);
        let elem_id = strip.map(|s| s.element_id).unwrap_or(1);
        if settings.hidden_elements.contains(&elem_id) {
            continue;
        }
        let mirror_panel = do_mirror && !centerline_fins.contains(&elem_id);
        let show_primary = settings
            .spatial_filter
            .accepts_panel_in_world(p, &doc.base_transform, false);
        let show_mirror = mirror_panel
            && settings
                .spatial_filter
                .accepts_panel_in_world(p, &doc.base_transform, true);
        if !show_primary && !show_mirror {
            continue;
        }

        let val = scalars.get(p_idx).copied().unwrap_or(0.0);
        let corner_vals: [f32; 4] = if use_nodal_geo_scalars {
            doc.geo_corner_scalars
                .as_ref()
                .and_then(|v| v.get(p_idx).copied())
                .unwrap_or([val, val, val, val])
        } else {
            [val, val, val, val]
        };

        let elem_rgb = {
            let base = ELEMENT_PALETTE
                [(elem_id.unsigned_abs() as usize).saturating_sub(1) % ELEMENT_PALETTE.len()];
            if colormap.grayscale {
                let lum = 0.299 * base[0] + 0.587 * base[1] + 0.114 * base[2];
                [lum, lum, lum]
            } else {
                base
            }
        };

        // Perimeter order is (c0 -> c1 -> c3 -> c2), so corner scalar order is (cv0, cv1, cv3, cv2)
        let perim_scalars = if let Some(&ws) = welded_scalars.get(p_idx) {
            ws
        } else {
            [
                corner_vals[0],
                corner_vals[1],
                corner_vals[3],
                corner_vals[2],
            ]
        };
        let perim_colors: [[f32; 3]; 4] = if use_element_colors {
            [elem_rgb; 4]
        } else {
            [
                colormap.sample_rgb_f32(perim_scalars[0]),
                colormap.sample_rgb_f32(perim_scalars[1]),
                colormap.sample_rgb_f32(perim_scalars[2]),
                colormap.sample_rgb_f32(perim_scalars[3]),
            ]
        };
        let perim_norms: [f32; 4] = if use_element_colors {
            [0.5; 4]
        } else {
            [
                ((perim_scalars[0] - cm_lo) / cm_span).clamp(0.0, 1.0),
                ((perim_scalars[1] - cm_lo) / cm_span).clamp(0.0, 1.0),
                ((perim_scalars[2] - cm_lo) / cm_span).clamp(0.0, 1.0),
                ((perim_scalars[3] - cm_lo) / cm_span).clamp(0.0, 1.0),
            ]
        };

        let hl_primary = match selected {
            Some(sel) if sel.panel_idx == p_idx && !sel.mirrored_side => 1.0,
            Some(sel) if sel.strip_idx == p.strip_idx => 0.35,
            _ => 0.0,
        };
        let hl_mirror = match selected {
            Some(sel) if sel.panel_idx == p_idx && sel.mirrored_side => 1.0,
            Some(sel) if sel.strip_idx == p.strip_idx => 0.35,
            _ => 0.0,
        };

        let c0 = v3f(doc.base_transform.apply_point(p.corners[0]));
        let c1 = v3f(doc.base_transform.apply_point(p.corners[1]));
        let c2 = v3f(doc.base_transform.apply_point(p.corners[2]));
        let c3 = v3f(doc.base_transform.apply_point(p.corners[3]));
        let mut nrm = v3f(doc.base_transform.apply_normal(p.normal));
        if flip_base {
            nrm = [-nrm[0], -nrm[1], -nrm[2]];
        }
        let perim_normals = welded_normals.get(p_idx).copied().unwrap_or([nrm; 4]);

        if settings.show_surface {
            if show_primary {
                push_quad_tris_smooth(
                    &mut tri_verts,
                    [c0, c1, c3, c2],
                    perim_normals,
                    perim_colors,
                    perim_norms,
                    hl_primary,
                );
            }
            if show_mirror {
                let mn = [
                    mirror_z(perim_normals[1]),
                    mirror_z(perim_normals[0]),
                    mirror_z(perim_normals[3]),
                    mirror_z(perim_normals[2]),
                ];
                push_quad_tris_smooth(
                    &mut tri_verts,
                    [mirror_z(c1), mirror_z(c0), mirror_z(c2), mirror_z(c3)],
                    mn,
                    [
                        perim_colors[1],
                        perim_colors[0],
                        perim_colors[3],
                        perim_colors[2],
                    ],
                    [
                        perim_norms[1],
                        perim_norms[0],
                        perim_norms[3],
                        perim_norms[2],
                    ],
                    hl_mirror,
                );
            }
        }

        if settings.show_wireframe {
            if show_primary {
                push_quad_edges(&mut line_verts, [c0, c1, c3, c2], wire_color);
            }
            if show_mirror {
                push_quad_edges(
                    &mut line_verts,
                    [mirror_z(c1), mirror_z(c0), mirror_z(c2), mirror_z(c3)],
                    wire_color,
                );
            }
        }

        if show_primary && hl_primary >= 0.99 {
            push_quad_edges(&mut line_verts, [c0, c1, c3, c2], [1.0, 0.88, 0.15, 1.0]);
        }
        if show_mirror && hl_mirror >= 0.99 {
            push_quad_edges(
                &mut line_verts,
                [mirror_z(c1), mirror_z(c0), mirror_z(c2), mirror_z(c3)],
                [1.0, 0.88, 0.15, 1.0],
            );
        }

        let ctr = v3f(doc.base_transform.apply_point(p.centroid));
        if collect_labels && (p_idx % label_stride == 0 || hl_primary >= 0.99) {
            if show_primary {
                hud_labels.push(HudLabel3D {
                    pos: ctr,
                    panel_number: p_idx + 1,
                    scalar_value: val,
                });
            } else if show_mirror {
                hud_labels.push(HudLabel3D {
                    pos: mirror_z(ctr),
                    panel_number: p_idx + 1,
                    scalar_value: val,
                });
            }
        }

        let char_len = p.area.sqrt().clamp(0.02, 0.35) as f32;
        if settings.show_normals {
            let tip = add3(ctr, [nrm[0] * char_len, nrm[1] * char_len, nrm[2] * char_len]);
            push_line(&mut line_verts, ctr, tip, [0.95, 0.45, 0.85, 0.9]);
        }

        if settings.show_velocities {
            if let Some(sol) = doc.regimes.get(regime_idx) {
                if let Some(pf) = sol.panel_flows.get(p_idx) {
                    let v = v3f(doc.base_transform.apply_normal(pf.velocity));
                    let v_mag = pf.velocity.norm() as f32;
                    let scale = char_len * 0.9 * v_mag;
                    let tip = add3(ctr, [v[0] * scale, v[1] * scale, v[2] * scale]);
                    push_line(&mut line_verts, ctr, tip, [0.20, 0.95, 0.65, 0.92]);
                }
            }
        }
    }

    // Document 3D polylines (e.g. from .3do primitives)
    for line in &doc.polylines {
        for seg in line.windows(2) {
            let a = v3f(doc.base_transform.apply_point(seg[0]));
            let b = v3f(doc.base_transform.apply_point(seg[1]));
            push_line(&mut line_verts, a, b, [0.96, 0.78, 0.24, 0.95]);
        }
    }

    // Secondary overlaid geometries
    for ov in &doc.overlays {
        if !ov.visible {
            continue;
        }
        let ov_mirror = settings.mirror_symmetry && ov.mesh.symmetry > 0;
        let ov_flip = ov.transform.determinant_negative();
        let tint = if colormap.grayscale {
            let lum = 0.299 * ov.tint_rgb[0] + 0.587 * ov.tint_rgb[1] + 0.114 * ov.tint_rgb[2];
            [lum, lum, lum]
        } else {
            ov.tint_rgb
        };
        let ov_wire = [tint[0], tint[1], tint[2], 0.88];

        let (ov_normals, _) = if settings.smooth_shading && !ov.mesh.panels.is_empty() {
            compute_welded_gouraud_attributes(&ov.mesh, &ov.transform, ov_flip, None)
        } else {
            (Vec::new(), Vec::new())
        };

        for (op_idx, p) in ov.mesh.panels.iter().enumerate() {
            let c0 = v3f(ov.transform.apply_point(p.corners[0]));
            let c1 = v3f(ov.transform.apply_point(p.corners[1]));
            let c2 = v3f(ov.transform.apply_point(p.corners[2]));
            let c3 = v3f(ov.transform.apply_point(p.corners[3]));
            let mut nrm = v3f(ov.transform.apply_normal(p.normal));
            if ov_flip {
                nrm = [-nrm[0], -nrm[1], -nrm[2]];
            }
            let p_nrms = ov_normals.get(op_idx).copied().unwrap_or([nrm; 4]);

            let (p_cols, p_norms) = if let Some(cs) = ov
                .corner_scalars
                .as_ref()
                .and_then(|v| v.get(op_idx).copied())
            {
                let ps = [cs[0], cs[1], cs[3], cs[2]];
                (
                    [
                        colormap.sample_rgb_f32(ps[0]),
                        colormap.sample_rgb_f32(ps[1]),
                        colormap.sample_rgb_f32(ps[2]),
                        colormap.sample_rgb_f32(ps[3]),
                    ],
                    [
                        ((ps[0] - cm_lo) / cm_span).clamp(0.0, 1.0),
                        ((ps[1] - cm_lo) / cm_span).clamp(0.0, 1.0),
                        ((ps[2] - cm_lo) / cm_span).clamp(0.0, 1.0),
                        ((ps[3] - cm_lo) / cm_span).clamp(0.0, 1.0),
                    ],
                )
            } else {
                ([tint; 4], [0.5; 4])
            };

            if settings.show_surface && !ov.wireframe_only {
                push_quad_tris_smooth(&mut tri_verts, [c0, c1, c3, c2], p_nrms, p_cols, p_norms, 0.0);
                if ov_mirror {
                    let mn = [
                        mirror_z(p_nrms[1]),
                        mirror_z(p_nrms[0]),
                        mirror_z(p_nrms[3]),
                        mirror_z(p_nrms[2]),
                    ];
                    push_quad_tris_smooth(
                        &mut tri_verts,
                        [mirror_z(c1), mirror_z(c0), mirror_z(c2), mirror_z(c3)],
                        mn,
                        [p_cols[1], p_cols[0], p_cols[3], p_cols[2]],
                        [p_norms[1], p_norms[0], p_norms[3], p_norms[2]],
                        0.0,
                    );
                }
            }
            if settings.show_wireframe || ov.wireframe_only {
                push_quad_edges(&mut line_verts, [c0, c1, c3, c2], ov_wire);
                if ov_mirror {
                    push_quad_edges(
                        &mut line_verts,
                        [mirror_z(c1), mirror_z(c0), mirror_z(c2), mirror_z(c3)],
                        ov_wire,
                    );
                }
            }
        }
        for line in &ov.polylines {
            for seg in line.windows(2) {
                let a = v3f(ov.transform.apply_point(seg[0]));
                let b = v3f(ov.transform.apply_point(seg[1]));
                push_line(&mut line_verts, a, b, ov_wire);
            }
        }
    }

    // Trailing wake panels & filaments
    if settings.show_wake {
        let wake_col = [0.22, 0.82, 0.92, 0.45];
        for wp in &doc.mesh.wake_panels {
            let [p0, p1, p2, p3] = [
                v3f(doc.base_transform.apply_point(wp.corners[0])),
                v3f(doc.base_transform.apply_point(wp.corners[1])),
                v3f(doc.base_transform.apply_point(wp.corners[2])),
                v3f(doc.base_transform.apply_point(wp.corners[3])),
            ];
            let max_x = bounds_max[0] + 2.5 * (bounds_max[2] - bounds_min[2]).max(2.0);
            if p0[0] <= max_x {
                let c2c = clamp_x(p2, p0, max_x);
                let c3c = clamp_x(p3, p1, max_x);
                push_quad_edges(&mut line_verts, [p0, p1, c3c, c2c], wake_col);
                if do_mirror {
                    push_quad_edges(
                        &mut line_verts,
                        [mirror_z(p1), mirror_z(p0), mirror_z(c2c), mirror_z(c3c)],
                        wake_col,
                    );
                }
            }
        }
        for wf in &doc.mesh.wake_filaments {
            for seg in wf.points.windows(2) {
                let a = v3f(doc.base_transform.apply_point(seg[0]));
                let b = v3f(doc.base_transform.apply_point(seg[1]));
                let max_x = bounds_max[0] + 2.5 * (bounds_max[2] - bounds_min[2]).max(2.0);
                if a[0] <= max_x {
                    let bc = clamp_x(b, a, max_x);
                    push_line(&mut line_verts, a, bc, [0.15, 0.92, 0.80, 0.70]);
                    if do_mirror {
                        push_line(
                            &mut line_verts,
                            mirror_z(a),
                            mirror_z(bc),
                            [0.15, 0.92, 0.80, 0.70],
                        );
                    }
                }
            }
        }
    }

    // IT = 4 Jet / propeller slipstream tubes
    if settings.show_jets {
        let jet_col = [1.0, 0.58, 0.16, 0.70];
        for jet in &doc.mesh.jets {
            for jp in &jet.panels {
                let c = [
                    v3f(doc.base_transform.apply_point(jp.corners[0])),
                    v3f(doc.base_transform.apply_point(jp.corners[1])),
                    v3f(doc.base_transform.apply_point(jp.corners[3])),
                    v3f(doc.base_transform.apply_point(jp.corners[2])),
                ];
                push_quad_edges(&mut line_verts, c, jet_col);
                if do_mirror {
                    push_quad_edges(
                        &mut line_verts,
                        [mirror_z(c[1]), mirror_z(c[0]), mirror_z(c[3]), mirror_z(c[2])],
                        jet_col,
                    );
                }
            }
        }
    }

    // Active-regime streamlines (lnT), velocity probes (plV), and ground plane (ekR)
    if let Some(sol) = doc.regimes.get(regime_idx) {
        if settings.show_streamlines {
            let sl_col = [0.98, 0.82, 0.25, 0.92];
            for band in &sol.streamline_results {
                for line in &band.lines {
                    for seg in line.windows(2) {
                        let a = v3f(doc.base_transform.apply_point(seg[0]));
                        let b = v3f(doc.base_transform.apply_point(seg[1]));
                        push_line(&mut line_verts, a, b, sl_col);
                        if do_mirror {
                            push_line(&mut line_verts, mirror_z(a), mirror_z(b), sl_col);
                        }
                    }
                }
            }
        }

        if settings.show_probes {
            let diag = ((bounds_max[0] - bounds_min[0]).powi(2)
                + (bounds_max[2] - bounds_min[2]).powi(2))
            .sqrt()
            .max(1.0);
            let arrow_scale = diag * 0.08;
            for pr in &sol.probe_results {
                let p = v3f(doc.base_transform.apply_point(pr.point));
                let v = v3f(doc.base_transform.apply_normal(pr.velocity));
                let v_mag = pr.velocity.norm() as f32;
                let tip = add3(
                    p,
                    [
                        v[0] * arrow_scale * v_mag,
                        v[1] * arrow_scale * v_mag,
                        v[2] * arrow_scale * v_mag,
                    ],
                );
                let col = colormap.sample_rgb_f32(pr.cp as f32);
                push_line(&mut line_verts, p, tip, [col[0], col[1], col[2], 1.0]);
                push_cross3d(&mut line_verts, p, arrow_scale * 0.14, [1.0, 0.95, 0.35, 1.0]);
            }
        }

        if settings.show_ground {
            let has_ekr = doc
                .parsed_input
                .as_ref()
                .map(|inp| inp.config.ground_effect != 0)
                .unwrap_or(sol.regime.ground_height.abs() > 1.0e-5);
            if has_ekr {
                let gy = sol.regime.ground_height as f32;
                let pad_x = (bounds_max[0] - bounds_min[0]).max(2.0) * 0.6;
                let pad_z = (bounds_max[2] - bounds_min[2]).max(2.0) * 0.6;
                let x0 = bounds_min[0] - pad_x;
                let x1 = bounds_max[0] + pad_x;
                let z0 = bounds_min[2] - pad_z;
                let z1 = bounds_max[2] + pad_z;
                let gcol = [0.42, 0.48, 0.56, 0.38];
                let steps = 12;
                for i in 0..=steps {
                    let tx = x0 + (i as f32 / steps as f32) * (x1 - x0);
                    push_line(&mut line_verts, [tx, gy, z0], [tx, gy, z1], gcol);
                    let tz = z0 + (i as f32 / steps as f32) * (z1 - z0);
                    push_line(&mut line_verts, [x0, gy, tz], [x1, gy, tz], gcol);
                }
            }
        }
    }

    // 3D Cross-Section Slicer & Normal Pressure Hedgehog
    if let Some((slicer, cut)) = section_overlay {
        if slicer.enabled {
            let ref_chord = if doc.mesh.ref_dims.ref_chord > 0.02 {
                doc.mesh.ref_dims.ref_chord as f32
            } else {
                ((bounds_max[0] - bounds_min[0]) * 0.25).clamp(0.08, 2.0)
            };
            append_section_3d_overlay(
                &mut line_verts,
                slicer,
                cut,
                bounds_min,
                bounds_max,
                ref_chord,
                dark_bg,
            );
        }
    }

    // Mesh Diagnostics suspect/duplicate node 3D crosshairs
    if !diagnostic_points.is_empty() {
        let diag = ((bounds_max[0] - bounds_min[0]).powi(2)
            + (bounds_max[1] - bounds_min[1]).powi(2)
            + (bounds_max[2] - bounds_min[2]).powi(2))
        .sqrt()
        .max(1.0);
        let mark_r = (diag * 0.014).max(0.015);
        for &pt in diagnostic_points {
            push_cross3d(&mut line_verts, pt, mark_r, [1.0, 0.16, 0.78, 1.0]);
        }
    }

    // World axes triad & CG marker (only draw CG crosshair when a model is actually loaded)
    if settings.show_axes && !doc.is_empty() {
        let diag = ((bounds_max[0] - bounds_min[0]).powi(2)
            + (bounds_max[1] - bounds_min[1]).powi(2)
            + (bounds_max[2] - bounds_min[2]).powi(2))
        .sqrt()
        .max(1.0);
        let ax_len = diag * 0.18;
        push_line(
            &mut line_verts,
            [0.0, 0.0, 0.0],
            [ax_len, 0.0, 0.0],
            [0.96, 0.30, 0.30, 0.95],
        );
        push_line(
            &mut line_verts,
            [0.0, 0.0, 0.0],
            [0.0, ax_len, 0.0],
            [0.30, 0.92, 0.42, 0.95],
        );
        push_line(
            &mut line_verts,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, ax_len],
            [0.32, 0.62, 1.00, 0.95],
        );

        let cg = v3f(doc.base_transform.apply_point(doc.mesh.ref_dims.cg));
        let cs = (diag * 0.025).max(0.03);
        push_cross3d(&mut line_verts, cg, cs, [1.0, 0.55, 0.15, 1.0]);
    }

    BuiltScene {
        tri_verts,
        line_verts,
        hud_labels,
        bounds_min,
        bounds_max,
        scalar_min: s_min,
        scalar_max: s_max,
    }
}

fn append_section_3d_overlay(
    line_verts: &mut Vec<LineVertex>,
    slicer: &SectionSlicerConfig,
    cut: &SectionCutResult,
    bmin: [f32; 3],
    bmax: [f32; 3],
    ref_chord: f32,
    dark_bg: bool,
) {
    let pad = ((bmax[0] - bmin[0])
        .max(bmax[1] - bmin[1])
        .max(bmax[2] - bmin[2]))
        * 0.14;
    let c = slicer.coordinate;
    let frame_col = if dark_bg {
        [0.42, 0.92, 1.0, 0.55]
    } else {
        [0.05, 0.42, 0.68, 0.65]
    };

    if slicer.show_cutting_plane {
        let q = match slicer.axis {
            SectionAxis::SpanZ => [
                [bmin[0] - pad, bmin[1] - pad, c],
                [bmax[0] + pad, bmin[1] - pad, c],
                [bmax[0] + pad, bmax[1] + pad, c],
                [bmin[0] - pad, bmax[1] + pad, c],
            ],
            SectionAxis::StationX => [
                [c, bmin[1] - pad, bmin[2] - pad],
                [c, bmin[1] - pad, bmax[2] + pad],
                [c, bmax[1] + pad, bmax[2] + pad],
                [c, bmax[1] + pad, bmin[2] - pad],
            ],
            SectionAxis::WaterlineY => [
                [bmin[0] - pad, c, bmin[2] - pad],
                [bmax[0] + pad, c, bmin[2] - pad],
                [bmax[0] + pad, c, bmax[2] + pad],
                [bmin[0] - pad, c, bmax[2] + pad],
            ],
        };
        push_quad_edges(line_verts, q, frame_col);
        if slicer.show_plane_axes {
            let mid01 = [
                0.5 * (q[0][0] + q[1][0]),
                0.5 * (q[0][1] + q[1][1]),
                0.5 * (q[0][2] + q[1][2]),
            ];
            let mid23 = [
                0.5 * (q[2][0] + q[3][0]),
                0.5 * (q[2][1] + q[3][1]),
                0.5 * (q[2][2] + q[3][2]),
            ];
            let mid12 = [
                0.5 * (q[1][0] + q[2][0]),
                0.5 * (q[1][1] + q[2][1]),
                0.5 * (q[1][2] + q[2][2]),
            ];
            let mid30 = [
                0.5 * (q[3][0] + q[0][0]),
                0.5 * (q[3][1] + q[0][1]),
                0.5 * (q[3][2] + q[0][2]),
            ];
            let ax_col = [frame_col[0], frame_col[1], frame_col[2], 0.28];
            push_line(line_verts, mid01, mid23, ax_col);
            push_line(line_verts, mid30, mid12, ax_col);
        }
    }

    let contour_col = if dark_bg {
        [1.0, 0.96, 0.25, 1.0]
    } else {
        [0.85, 0.12, 0.10, 1.0]
    };

    for seg in &cut.segments {
        if slicer.show_section_line {
            push_line(line_verts, seg.a, seg.b, contour_col);
        }
        if slicer.show_normal_graph {
            let base_unit = (0.38 * ref_chord).clamp(0.04, 1.2);
            let soft_mag = |s: f32| -> f32 {
                let a = s.abs();
                let damped = if a <= 3.0 {
                    a
                } else {
                    3.0 + (a - 3.0).ln_1p()
                };
                s.signum() * damped
            };
            let len_a = if slicer.one_size {
                base_unit * slicer.scale_1 * seg.scalar_a.signum()
            } else {
                soft_mag(seg.scalar_a) * base_unit * slicer.scale_1
            };
            let len_b = if slicer.one_size {
                base_unit * slicer.scale_1 * seg.scalar_b.signum()
            } else {
                soft_mag(seg.scalar_b) * base_unit * slicer.scale_1
            };
            let tip_a = add3(
                seg.a,
                [
                    seg.normal[0] * len_a,
                    seg.normal[1] * len_a,
                    seg.normal[2] * len_a,
                ],
            );
            let tip_b = add3(
                seg.b,
                [
                    seg.normal[0] * len_b,
                    seg.normal[1] * len_b,
                    seg.normal[2] * len_b,
                ],
            );
            let mid = [
                0.5 * (seg.a[0] + seg.b[0]),
                0.5 * (seg.a[1] + seg.b[1]),
                0.5 * (seg.a[2] + seg.b[2]),
            ];
            let tip_mid = [
                0.5 * (tip_a[0] + tip_b[0]),
                0.5 * (tip_a[1] + tip_b[1]),
                0.5 * (tip_a[2] + tip_b[2]),
            ];
            let avg_s = 0.5 * (seg.scalar_a + seg.scalar_b);
            let vec_col = if avg_s >= 0.0 {
                // Outward suction (-Cp > 0)
                if dark_bg {
                    [0.24, 0.88, 1.0, 0.95]
                } else {
                    [0.05, 0.36, 0.88, 0.95]
                }
            } else if dark_bg {
                [1.0, 0.44, 0.30, 0.95]
            } else {
                [0.86, 0.18, 0.12, 0.95]
            };
            push_line(line_verts, mid, tip_mid, vec_col);
            // Envelope curve connecting the normal pressure diagram tips!
            push_line(line_verts, tip_a, tip_b, [vec_col[0], vec_col[1], vec_col[2], 0.82]);
        }
    }
}

/// Exact Möller–Trumbore raycast against all visible surface panels (and their `Z -> -Z` mirrors).
pub fn pick_panel(
    doc: &StudioDocument,
    settings: &SceneSettings,
    ray_orig: [f32; 3],
    ray_dir: [f32; 3],
) -> Option<PickedPanel> {
    let do_mirror = settings.mirror_symmetry && doc.mesh.symmetry > 0;
    let centerline_fins = centerline_fin_elements(&doc.mesh);
    let mut best: Option<PickedPanel> = None;

    for (p_idx, p) in doc.mesh.panels.iter().enumerate() {
        let strip = doc.mesh.strips.get(p.strip_idx);
        let elem_id = strip.map(|s| s.element_id).unwrap_or(1);
        if settings.hidden_elements.contains(&elem_id) {
            continue;
        }
        let mirror_panel = do_mirror && !centerline_fins.contains(&elem_id);

        let c0 = v3f(doc.base_transform.apply_point(p.corners[0]));
        let c1 = v3f(doc.base_transform.apply_point(p.corners[1]));
        let c2 = v3f(doc.base_transform.apply_point(p.corners[2]));
        let c3 = v3f(doc.base_transform.apply_point(p.corners[3]));

        let quads: [([[f32; 3]; 4], bool); 2] = [
            ([c0, c1, c3, c2], false),
            (
                [mirror_z(c1), mirror_z(c0), mirror_z(c2), mirror_z(c3)],
                true,
            ),
        ];

        let max_sides = if mirror_panel { 2 } else { 1 };
        for &(q, mirrored) in &quads[..max_sides] {
            if !settings
                .spatial_filter
                .accepts_panel_in_world(p, &doc.base_transform, mirrored)
            {
                continue;
            }
            let tris = [(q[0], q[1], q[2]), (q[0], q[2], q[3])];
            for (v0, v1, v2) in tris {
                if let Some(t) = ray_intersect_triangle(ray_orig, ray_dir, v0, v1, v2) {
                    let is_closer = best.as_ref().map(|b| t < b.distance).unwrap_or(true);
                    if is_closer {
                        let hit_point = [
                            ray_orig[0] + ray_dir[0] * t,
                            ray_orig[1] + ray_dir[1] * t,
                            ray_orig[2] + ray_dir[2] * t,
                        ];
                        best = Some(PickedPanel {
                            panel_idx: p_idx,
                            strip_idx: p.strip_idx,
                            mirrored_side: mirrored,
                            hit_point,
                            distance: t,
                        });
                    }
                }
            }
        }
    }

    best
}

fn ray_intersect_triangle(
    orig: [f32; 3],
    dir: [f32; 3],
    v0: [f32; 3],
    v1: [f32; 3],
    v2: [f32; 3],
) -> Option<f32> {
    let eps = 1.0e-7_f32;
    let e1 = sub3(v1, v0);
    let e2 = sub3(v2, v0);
    let h = cross3(dir, e2);
    let a = dot3(e1, h);
    if a.abs() < eps {
        return None;
    }
    let f = 1.0 / a;
    let s = sub3(orig, v0);
    let u = f * dot3(s, h);
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = cross3(s, e1);
    let v = f * dot3(dir, q);
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = f * dot3(e2, q);
    if t > 1.0e-4 {
        Some(t)
    } else {
        None
    }
}

fn clamp_x(far: [f32; 3], near: [f32; 3], max_x: f32) -> [f32; 3] {
    if far[0] <= max_x {
        return far;
    }
    let dx = (far[0] - near[0]).max(1.0e-5);
    let t = ((max_x - near[0]) / dx).clamp(0.0, 1.0);
    [
        near[0] + t * (far[0] - near[0]),
        near[1] + t * (far[1] - near[1]),
        near[2] + t * (far[2] - near[2]),
    ]
}

type WeldedVertexKey = (i32, i64, i64, i64);

/// Compute crease-aware Gouraud per-corner normals (55° crease threshold) and nodal
/// scalar averages (70° crease threshold) across welded vertices within each `element_id`.
fn compute_welded_gouraud_attributes(
    mesh: &AircraftMesh,
    transform: &Transform3D,
    flip_normals: bool,
    panel_scalars: Option<&[f32]>,
) -> (Vec<[[f32; 3]; 4]>, Vec<[f32; 4]>) {
    let n = mesh.panels.len();
    let mut face_normals = Vec::with_capacity(n);
    let mut perim_keys = Vec::with_capacity(n);
    let mut adj: BTreeMap<WeldedVertexKey, Vec<usize>> = BTreeMap::new();

    let quant = |pt: [f32; 3], elem_id: i32| -> WeldedVertexKey {
        (
            elem_id,
            (pt[0] as f64 * 20_000.0).round() as i64,
            (pt[1] as f64 * 20_000.0).round() as i64,
            (pt[2] as f64 * 20_000.0).round() as i64,
        )
    };

    for (p_idx, p) in mesh.panels.iter().enumerate() {
        let elem_id = mesh
            .strips
            .get(p.strip_idx)
            .map(|s| s.element_id)
            .unwrap_or(1);
        let mut nrm = v3f(transform.apply_normal(p.normal));
        if flip_normals {
            nrm = [-nrm[0], -nrm[1], -nrm[2]];
        }
        face_normals.push(nrm);

        // Perimeter corner order matching `push_quad_tris_smooth`: `[c0, c1, c3, c2]`
        let perim_pts = [
            v3f(transform.apply_point(p.corners[0])),
            v3f(transform.apply_point(p.corners[1])),
            v3f(transform.apply_point(p.corners[3])),
            v3f(transform.apply_point(p.corners[2])),
        ];
        let keys = [
            quant(perim_pts[0], elem_id),
            quant(perim_pts[1], elem_id),
            quant(perim_pts[2], elem_id),
            quant(perim_pts[3], elem_id),
        ];
        for key in keys {
            adj.entry(key).or_default().push(p_idx);
        }
        perim_keys.push(keys);
    }

    // cos(55°) ≈ 0.5736 for smooth geometric curvature while preserving sharp trailing-edge cusps
    const NORMAL_CREASE_COS: f32 = 0.57;
    // cos(70°) ≈ 0.3420 for smooth chordwise/spanwise pressure interpolation without TE bleed
    const SCALAR_CREASE_COS: f32 = 0.34;

    let mut out_normals = Vec::with_capacity(n);
    let mut out_scalars = if panel_scalars.is_some() {
        Vec::with_capacity(n)
    } else {
        Vec::new()
    };

    for p_idx in 0..n {
        let base_n = face_normals[p_idx];
        let keys = perim_keys[p_idx];
        let mut c_normals = [base_n; 4];
        let base_s = panel_scalars
            .and_then(|s| s.get(p_idx).copied())
            .unwrap_or(0.0);
        let mut c_scalars = [base_s; 4];

        for k in 0..4 {
            if let Some(neighbors) = adj.get(&keys[k]) {
                let mut nx = 0.0_f32;
                let mut ny = 0.0_f32;
                let mut nz = 0.0_f32;
                let mut s_acc = 0.0_f32;
                let mut s_cnt = 0_u32;

                for &nb_idx in neighbors {
                    let nb_n = face_normals[nb_idx];
                    let d = dot3(base_n, nb_n);
                    if d >= NORMAL_CREASE_COS {
                        nx += nb_n[0];
                        ny += nb_n[1];
                        nz += nb_n[2];
                    }
                    if let Some(sc) = panel_scalars {
                        if d >= SCALAR_CREASE_COS {
                            let sv = sc.get(nb_idx).copied().unwrap_or(base_s);
                            if sv.is_finite() {
                                s_acc += sv;
                                s_cnt += 1;
                            }
                        }
                    }
                }

                let len = (nx * nx + ny * ny + nz * nz).sqrt();
                if len > 1.0e-6 {
                    c_normals[k] = normalize3([nx, ny, nz]);
                }
                if s_cnt > 0 {
                    c_scalars[k] = s_acc / (s_cnt as f32);
                }
            }
        }

        out_normals.push(c_normals);
        if panel_scalars.is_some() {
            out_scalars.push(c_scalars);
        }
    }

    (out_normals, out_scalars)
}

fn push_quad_tris_smooth(
    out: &mut Vec<PanelVertex>,
    q: [[f32; 3]; 4],
    normals: [[f32; 3]; 4],
    colors: [[f32; 3]; 4],
    scalars: [f32; 4],
    highlight: f32,
) {
    let mk = |i: usize| PanelVertex {
        pos: q[i],
        normal: normals[i],
        color: colors[i],
        scalar_norm: scalars[i],
        highlight,
    };
    out.extend_from_slice(&[mk(0), mk(1), mk(2), mk(0), mk(2), mk(3)]);
}

fn push_quad_edges(out: &mut Vec<LineVertex>, q: [[f32; 3]; 4], color: [f32; 4]) {
    push_line(out, q[0], q[1], color);
    push_line(out, q[1], q[2], color);
    push_line(out, q[2], q[3], color);
    push_line(out, q[3], q[0], color);
}

fn push_cross3d(out: &mut Vec<LineVertex>, p: [f32; 3], r: f32, col: [f32; 4]) {
    push_line(out, [p[0] - r, p[1], p[2]], [p[0] + r, p[1], p[2]], col);
    push_line(out, [p[0], p[1] - r, p[2]], [p[0], p[1] + r, p[2]], col);
    push_line(out, [p[0], p[1], p[2] - r], [p[0], p[1], p[2] + r], col);
}

#[inline]
fn push_line(out: &mut Vec<LineVertex>, a: [f32; 3], b: [f32; 3], color: [f32; 4]) {
    out.push(LineVertex { pos: a, color });
    out.push(LineVertex { pos: b, color });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::io_legacy::parse_geo_str;
    use std::path::Path;

    #[test]
    fn ray_picks_unit_quad_and_its_symmetry_mirror() {
        let geo = "\
Unit Quad                       PNSY98 11.98
     4     1     1
     0.00000      0.00000      0.20000
     0.00000      0.00000      1.20000
     1.00000      0.00000      0.20000
     1.00000      0.00000      1.20000
  1 # Wing
     1
     4     1     2     4     3
";
        let doc = parse_geo_str(geo, Path::new("unit.geo")).expect("parse");
        let settings = SceneSettings::default();

        let hit_pos = pick_panel(&doc, &settings, [0.5, 3.0, 0.7], [0.0, -1.0, 0.0]).expect("hit");
        assert_eq!(hit_pos.panel_idx, 0);
        assert!(!hit_pos.mirrored_side);

        let hit_mir =
            pick_panel(&doc, &settings, [0.5, 3.0, -0.7], [0.0, -1.0, 0.0]).expect("mirror hit");
        assert_eq!(hit_mir.panel_idx, 0);
        assert!(hit_mir.mirrored_side);
    }

    #[test]
    fn smooth_vertex_normals_interpolate_curved_surface_and_preserve_sharp_creases() {
        // Two gently curved airfoil-nose quads (20° apart -> smoothed) + one sharp TE cusp quad (160° -> unblended)
        let geo = "\
Curved vs Sharp Crease
     8     3     1
     0.00000      0.00000      0.00000
     0.00000      0.00000      1.00000
     0.50000      0.18000      1.00000
     0.50000      0.18000      0.00000
     1.00000      0.22000      1.00000
     1.00000      0.22000      0.00000
     0.50000     -0.15000      1.00000
     0.50000     -0.15000      0.00000
  1 # Wing
     3
     4     1     2     3     4
     4     4     3     5     6
     4     6     5     7     8
";
        let doc = parse_geo_str(geo, Path::new("crease.geo")).expect("parse");
        let (normals, _) = compute_welded_gouraud_attributes(
            &doc.mesh,
            &Transform3D::default(),
            false,
            None,
        );
        assert_eq!(normals.len(), 3);
        // Shared curved ridge between panel 0 and panel 1 blends smoothly (differs from flat face normal)
        let flat0 = v3f(doc.mesh.panels[0].normal);
        let smooth_ridge = normals[0][2];
        assert!((smooth_ridge[0] - flat0[0]).abs() > 0.02);
        // Sharp trailing-edge cusp between panel 1 (upper) and panel 2 (lower) does NOT average to zero
        let te_upper = normals[1][2];
        assert!(te_upper[1] > 0.85, "upper TE normal must stay upward, got {te_upper:?}");
    }

    #[test]
    fn off_center_twin_fin_is_mirrored_while_centerline_fin_is_not() {
        let geo = "\
Centerline And Twin Fins
     8     2     2
     0.80000      0.10000     -0.01000
     1.00000      0.10000     -0.01000
     0.80000      0.30000      0.01000
     1.00000      0.30000      0.01000
     0.80000      0.10000      0.24000
     1.00000      0.10000      0.24000
     0.80000      0.30000      0.26000
     1.00000      0.30000      0.26000
  1 # Centerline Fin
     1
     4     1     2     4     3
  2 # Twin Boom Fin
     1
     4     5     6     8     7
";
        let mut doc = parse_geo_str(geo, Path::new("twin_fin.geo")).expect("parse");
        doc.mesh.symmetry = 1;
        for s in &mut doc.mesh.strips {
            s.fin = 1;
        }

        let cf = centerline_fin_elements(&doc.mesh);
        assert!(cf.contains(&1), "centerline fin at Z=0 must skip mirror");
        assert!(!cf.contains(&2), "off-center twin fin at Z=+0.25 must be mirrored");

        let (bmin, bmax) = compute_mesh_bounds(&doc, true);
        assert!(
            bmin[2] < -0.23 && bmax[2] > 0.23,
            "mirrored twin fin must span -0.26..+0.26, got {bmin:?}..{bmax:?}"
        );
    }
}
