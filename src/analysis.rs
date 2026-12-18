//! 3D cross-section plane slicer with normal pressure "hedgehog" diagrams
//! and mesh quality / duplicate-node diagnostics.

use std::collections::{BTreeMap, BTreeSet};

use pansym98::model::Vec3;

use crate::camera::{cross3, dot3, normalize3, sub3};
use crate::io_legacy::{ScalarField, SpatialFilter, StudioDocument};

/// Coordinate plane orientation for 3D cross-section slicing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SectionAxis {
    /// `Z = const` — longitudinal chordwise wing/body section.
    #[default]
    SpanZ,
    /// `X = const` — transverse fuselage/wing station frame.
    StationX,
    /// `Y = const` — horizontal waterline cut.
    WaterlineY,
}

impl SectionAxis {
    pub const ALL: [SectionAxis; 3] = [
        SectionAxis::SpanZ,
        SectionAxis::StationX,
        SectionAxis::WaterlineY,
    ];

    pub fn label(self) -> &'static str {
        match self {
            SectionAxis::SpanZ => "Z = const (Spanwise Wing Cut)",
            SectionAxis::StationX => "X = const (Transverse Station)",
            SectionAxis::WaterlineY => "Y = const (Horizontal Waterline)",
        }
    }

    pub fn coord_name(self) -> &'static str {
        match self {
            SectionAxis::SpanZ => "Z, m",
            SectionAxis::StationX => "X, m",
            SectionAxis::WaterlineY => "Y, m",
        }
    }

    pub fn plot_x_label(self) -> &'static str {
        match self {
            SectionAxis::SpanZ | SectionAxis::WaterlineY => "X, m",
            SectionAxis::StationX => "Z, m",
        }
    }

    #[inline]
    pub fn extract(self, p: [f32; 3]) -> f32 {
        match self {
            SectionAxis::SpanZ => p[2],
            SectionAxis::StationX => p[0],
            SectionAxis::WaterlineY => p[1],
        }
    }

    #[inline]
    pub fn abscissa(self, p: [f32; 3]) -> f32 {
        match self {
            SectionAxis::SpanZ | SectionAxis::WaterlineY => p[0],
            SectionAxis::StationX => p[2],
        }
    }
}

/// Interactive configuration for the 3D cross-section & normal-pressure hedgehog slicer.
#[derive(Debug, Clone, PartialEq)]
pub struct SectionSlicerConfig {
    pub enabled: bool,
    pub axis: SectionAxis,
    pub coordinate: f32,
    /// `Scale 1` — 3D normal vector length multiplier.
    pub scale_1: f32,
    /// `Scale 2` — 2D chart scalar multiplier.
    pub scale_2: f32,
    /// Render 3D surface intersection contour curve.
    pub show_section_line: bool,
    /// Render translucent 3D cutting plane frame.
    pub show_cutting_plane: bool,
    /// Render 3D normal pressure/scalar vectors ("hedgehog") & tip envelope.
    pub show_normal_graph: bool,
    /// Render local reference axes on the cutting plane.
    pub show_plane_axes: bool,
    /// `One size` — draw constant-length normal vectors instead of scaling by scalar magnitude.
    pub one_size: bool,
}

impl Default for SectionSlicerConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            axis: SectionAxis::SpanZ,
            coordinate: 1.0,
            scale_1: 1.0,
            scale_2: 1.0,
            show_section_line: true,
            show_cutting_plane: true,
            show_normal_graph: true,
            show_plane_axes: true,
            one_size: false,
        }
    }
}

/// One intersected 3D line segment where the section plane cuts a surface panel.
#[derive(Debug, Clone, Copy)]
pub struct SectionSegment3D {
    pub a: [f32; 3],
    pub b: [f32; 3],
    pub normal: [f32; 3],
    pub scalar_a: f32,
    pub scalar_b: f32,
    pub panel_idx: usize,
    pub is_lower_surface: bool,
}

/// Computed 3D & 2D cross-section cut result for the current document and scalar field.
#[derive(Debug, Clone, Default)]
pub struct SectionCutResult {
    pub segments: Vec<SectionSegment3D>,
    /// Sorted `(abscissa, scalar_scaled)` points on upper/general surface for 2D plotting.
    pub upper_curve: Vec<[f64; 2]>,
    /// Sorted `(abscissa, scalar_scaled)` points on lower wing surface for 2D plotting.
    pub lower_curve: Vec<[f64; 2]>,
}

/// Compute exact plane–panel intersection segments and 2D profile curves.
pub fn compute_section_cut(
    doc: &StudioDocument,
    regime_idx: usize,
    field: ScalarField,
    slicer: &SectionSlicerConfig,
    hidden_elements: &BTreeSet<i32>,
    spatial_filter: &SpatialFilter,
    mirror_symmetry: bool,
) -> SectionCutResult {
    if !slicer.enabled || doc.mesh.panels.is_empty() {
        return SectionCutResult::default();
    }

    let panel_scalars = doc.evaluate_panel_scalars(regime_idx, field);
    let do_mirror = mirror_symmetry && doc.mesh.symmetry > 0;
    let flip_base = doc.base_transform.determinant_negative();
    let sign_convention = if field == ScalarField::Cp {
        // Classic aerodynamic convention: negative Cp (suction) points outward from surface!
        -1.0_f32
    } else {
        1.0_f32
    };

    let mut segments = Vec::new();
    let mut upper_curve = Vec::new();
    let mut lower_curve = Vec::new();
    let centerline_fins = crate::renderer::mesh_gpu::centerline_fin_elements(&doc.mesh);

    for (p_idx, p) in doc.mesh.panels.iter().enumerate() {
        let strip = doc.mesh.strips.get(p.strip_idx);
        let elem_id = strip.map(|s| s.element_id).unwrap_or(1);
        if hidden_elements.contains(&elem_id) {
            continue;
        }
        let mirror_panel = do_mirror && !centerline_fins.contains(&elem_id);
        let cut_primary = spatial_filter.accepts_panel_in_world(p, &doc.base_transform, false);
        let cut_mirror = mirror_panel
            && spatial_filter.accepts_panel_in_world(p, &doc.base_transform, true);
        if !cut_primary && !cut_mirror {
            continue;
        }

        let c_vals = if field == ScalarField::CustomGeoScalar {
            doc.geo_corner_scalars
                .as_ref()
                .and_then(|v| v.get(p_idx).copied())
                .unwrap_or([panel_scalars[p_idx]; 4])
        } else {
            let s = panel_scalars.get(p_idx).copied().unwrap_or(0.0);
            [s, s, s, s]
        };

        let c0 = v3f(doc.base_transform.apply_point(p.corners[0]));
        let c1 = v3f(doc.base_transform.apply_point(p.corners[1]));
        let c2 = v3f(doc.base_transform.apply_point(p.corners[2]));
        let c3 = v3f(doc.base_transform.apply_point(p.corners[3]));
        let mut nrm = v3f(doc.base_transform.apply_normal(p.normal));
        if flip_base {
            nrm = [-nrm[0], -nrm[1], -nrm[2]];
        }

        // Direct 4-edge quad perimeter intersection: (P0, P1, P3, P2) -> single clean segment per quad
        if cut_primary {
            let quad_verts = [c0, c1, c3, c2];
            let quad_scalars = [c_vals[0], c_vals[1], c_vals[3], c_vals[2]];
            for (a, b, sa, sb) in
                intersect_quad_plane(quad_verts, quad_scalars, slicer.axis, slicer.coordinate)
            {
                push_cut_segment(
                    &mut segments,
                    &mut upper_curve,
                    &mut lower_curve,
                    SectionSegment3D {
                        a,
                        b,
                        normal: nrm,
                        scalar_a: sa * sign_convention,
                        scalar_b: sb * sign_convention,
                        panel_idx: p_idx,
                        is_lower_surface: p.is_lower_surface,
                    },
                    slicer,
                    sign_convention,
                );
            }
        }

        // Symmetry mirror Z -> -Z
        if cut_mirror {
            let mc0 = [c0[0], c0[1], -c0[2]];
            let mc1 = [c1[0], c1[1], -c1[2]];
            let mc2 = [c2[0], c2[1], -c2[2]];
            let mc3 = [c3[0], c3[1], -c3[2]];
            let mnrm = [nrm[0], nrm[1], -nrm[2]];
            let mquad_verts = [mc1, mc0, mc2, mc3];
            let mquad_scalars = [c_vals[1], c_vals[0], c_vals[2], c_vals[3]];
            for (a, b, sa, sb) in
                intersect_quad_plane(mquad_verts, mquad_scalars, slicer.axis, slicer.coordinate)
            {
                push_cut_segment(
                    &mut segments,
                    &mut upper_curve,
                    &mut lower_curve,
                    SectionSegment3D {
                        a,
                        b,
                        normal: mnrm,
                        scalar_a: sa * sign_convention,
                        scalar_b: sb * sign_convention,
                        panel_idx: p_idx,
                        is_lower_surface: p.is_lower_surface,
                    },
                    slicer,
                    sign_convention,
                );
            }
        }
    }

    upper_curve = merge_adjacent_curve_points(upper_curve);
    lower_curve = merge_adjacent_curve_points(lower_curve);

    SectionCutResult {
        segments,
        upper_curve,
        lower_curve,
    }
}

fn push_cut_segment(
    segments: &mut Vec<SectionSegment3D>,
    upper_curve: &mut Vec<[f64; 2]>,
    lower_curve: &mut Vec<[f64; 2]>,
    seg: SectionSegment3D,
    slicer: &SectionSlicerConfig,
    sign_convention: f32,
) {
    let to_plot_y = |scaled: f32| -> f64 {
        let raw = scaled * sign_convention;
        if sign_convention < 0.0 {
            (-raw * slicer.scale_2) as f64
        } else {
            (raw * slicer.scale_2) as f64
        }
    };
    let pt_a = [slicer.axis.abscissa(seg.a) as f64, to_plot_y(seg.scalar_a)];
    let pt_b = [slicer.axis.abscissa(seg.b) as f64, to_plot_y(seg.scalar_b)];
    let target = if seg.is_lower_surface {
        lower_curve
    } else {
        upper_curve
    };
    target.push(pt_a);
    target.push(pt_b);
    segments.push(seg);
}

/// Sort 2D section vertices by abscissa and merge coincident shared-edge endpoints within `1e-5`.
fn merge_adjacent_curve_points(mut pts: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    if pts.len() <= 1 {
        return pts;
    }
    pts.sort_by(|a, b| a[0].partial_cmp(&b[0]).unwrap_or(std::cmp::Ordering::Equal));
    let mut merged: Vec<[f64; 2]> = Vec::with_capacity(pts.len());
    let mut i = 0usize;
    while i < pts.len() {
        let mut x_sum = pts[i][0];
        let mut y_sum = pts[i][1];
        let mut cnt = 1.0_f64;
        let x0 = pts[i][0];
        i += 1;
        while i < pts.len() && (pts[i][0] - x0).abs() < 1.0e-5 {
            x_sum += pts[i][0];
            y_sum += pts[i][1];
            cnt += 1.0;
            i += 1;
        }
        merged.push([x_sum / cnt, y_sum / cnt]);
    }
    merged
}

/// Directly intersect a quad perimeter `[v0, v1, v2, v3]` with the cutting plane `axis = coord`,
/// emitting one exact segment across the quad (never splitting a single quad into two triangle halves).
fn intersect_quad_plane(
    verts: [[f32; 3]; 4],
    scalars: [f32; 4],
    axis: SectionAxis,
    coord: f32,
) -> Vec<([f32; 3], [f32; 3], f32, f32)> {
    let d = [
        axis.extract(verts[0]) - coord,
        axis.extract(verts[1]) - coord,
        axis.extract(verts[2]) - coord,
        axis.extract(verts[3]) - coord,
    ];
    let mut hits: Vec<([f32; 3], f32)> = Vec::with_capacity(4);
    let push_unique = |hits: &mut Vec<([f32; 3], f32)>, p: [f32; 3], s: f32| {
        let duplicate = hits.iter().any(|(hp, _)| {
            let dx = hp[0] - p[0];
            let dy = hp[1] - p[1];
            let dz = hp[2] - p[2];
            dx * dx + dy * dy + dz * dz < 1.0e-10
        });
        if !duplicate {
            hits.push((p, s));
        }
    };

    let edges = [(0usize, 1usize), (1, 2), (2, 3), (3, 0)];
    for (i, j) in edges {
        let di = d[i];
        let dj = d[j];
        if di.abs() < 1.0e-6 && dj.abs() < 1.0e-6 {
            push_unique(&mut hits, verts[i], scalars[i]);
            push_unique(&mut hits, verts[j], scalars[j]);
            continue;
        }
        if (di <= 0.0 && dj >= 0.0) || (di >= 0.0 && dj <= 0.0) {
            let denom = di - dj;
            if denom.abs() > 1.0e-7 {
                let t = (di / denom).clamp(0.0, 1.0);
                let p = [
                    verts[i][0] + t * (verts[j][0] - verts[i][0]),
                    verts[i][1] + t * (verts[j][1] - verts[i][1]),
                    verts[i][2] + t * (verts[j][2] - verts[i][2]),
                ];
                let s = scalars[i] + t * (scalars[j] - scalars[i]);
                push_unique(&mut hits, p, s);
            }
        }
    }

    if hits.len() < 2 {
        return Vec::new();
    }
    if hits.len() == 2 {
        return vec![(hits[0].0, hits[1].0, hits[0].1, hits[1].1)];
    }

    // Rare non-convex saddle crossing (>2 hits): order along abscissa and pair adjacent crossings.
    hits.sort_by(|(pa, _), (pb, _)| {
        axis.abscissa(*pa)
            .partial_cmp(&axis.abscissa(*pb))
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let mut out = Vec::with_capacity(hits.len() / 2);
    for pair in hits.as_chunks::<2>().0 {
        out.push((pair[0].0, pair[1].0, pair[0].1, pair[1].1));
    }
    out
}

/// Summary of mesh quality & duplicate/suspect node inspection.
#[derive(Debug, Clone, Default)]
pub struct MeshDiagnosticsReport {
    pub tolerance: f32,
    pub total_panels: usize,
    pub total_corners: usize,
    pub unique_welded_nodes: usize,
    /// Pairs of distinct nodes separated by `0 < dist <= tolerance` (unwelded micro-gaps / T-nodes).
    pub suspect_near_duplicate_nodes: usize,
    /// Panels having two or more coincident corners (`dist <= tolerance`, i.e. collapsed/triangular).
    pub collapsed_edge_panels: Vec<usize>,
    /// Panels with near-zero area (`area < 1e-8`).
    pub zero_area_panels: Vec<usize>,
    /// Panels whose two sub-triangles have normal twist > `25 deg` (non-planar warpage).
    pub warped_panels: Vec<usize>,
    /// 3D positions of suspect / duplicate / collapsed nodes to highlight in the 3D viewport.
    pub highlight_points: Vec<[f32; 3]>,
    /// Per-element summary lines (`Group <name>. Panels: <count>`).
    pub group_summaries: Vec<String>,
}

/// Run duplicate-node & mesh quality inspection across the active document.
pub fn run_mesh_diagnostics(doc: &StudioDocument, tolerance: f32) -> MeshDiagnosticsReport {
    let eps = tolerance.max(1.0e-7);
    let eps_sq = (eps as f64) * (eps as f64);
    let exact_sq = 1.0e-16_f64;

    let mut collapsed_edge_panels = Vec::new();
    let mut zero_area_panels = Vec::new();
    let mut warped_panels = Vec::new();
    let mut highlight_points: Vec<[f32; 3]> = Vec::new();

    // Spatial hash cell size = eps
    let inv_cell = 1.0 / (eps as f64);
    let mut grid: BTreeMap<(i64, i64, i64), Vec<Vec3>> = BTreeMap::new();
    let mut unique_nodes: Vec<Vec3> = Vec::new();
    let mut suspect_near_duplicate_nodes = 0usize;

    let push_highlight = |pts: &mut Vec<[f32; 3]>, p: Vec3| {
        let pf = v3f(doc.base_transform.apply_point(p));
        let exists = pts.iter().any(|q| {
            let d = sub3(*q, pf);
            dot3(d, d) < (eps * eps * 4.0).max(1.0e-8)
        });
        if !exists && pts.len() < 1500 {
            pts.push(pf);
        }
    };

    for (p_idx, panel) in doc.mesh.panels.iter().enumerate() {
        if panel.area < 1.0e-8 {
            zero_area_panels.push(p_idx);
            push_highlight(&mut highlight_points, panel.centroid);
        }

        // Check collapsed quad edges: perimeter (P0-P1, P1-P3, P3-P2, P2-P0)
        let perim = [
            panel.corners[0],
            panel.corners[1],
            panel.corners[3],
            panel.corners[2],
        ];
        let mut has_collapsed = false;
        for edge_i in 0..4 {
            let a = perim[edge_i];
            let b = perim[(edge_i + 1) % 4];
            let d = a.sub(b);
            if d.dot(d) <= eps_sq {
                has_collapsed = true;
                push_highlight(&mut highlight_points, a);
            }
        }
        if has_collapsed {
            collapsed_edge_panels.push(p_idx);
        }

        // Check quad non-planarity (angle between triangle (P0,P1,P3) and (P0,P3,P2) normals)
        let c0 = v3f(perim[0]);
        let c1 = v3f(perim[1]);
        let c2 = v3f(perim[2]);
        let c3 = v3f(perim[3]);
        let n1 = cross3(sub3(c1, c0), sub3(c2, c0));
        let n2 = cross3(sub3(c2, c0), sub3(c3, c0));
        let l1 = dot3(n1, n1).sqrt();
        let l2 = dot3(n2, n2).sqrt();
        if l1 > 1.0e-7 && l2 > 1.0e-7 {
            let cos_ang = dot3(normalize3(n1), normalize3(n2)).clamp(-1.0, 1.0);
            if cos_ang < 25.0_f32.to_radians().cos() {
                warped_panels.push(p_idx);
                push_highlight(&mut highlight_points, panel.centroid);
            }
        }

        // Register corners in spatial grid to count welded nodes and near-duplicate micro-gaps
        for &corner in &panel.corners {
            let cx = (corner.x * inv_cell).floor() as i64;
            let cy = (corner.y * inv_cell).floor() as i64;
            let cz = (corner.z * inv_cell).floor() as i64;

            let mut matched_exact = false;
            let mut matched_near = false;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(bucket) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                            for &existing in bucket {
                                let diff = corner.sub(existing);
                                let d2 = diff.dot(diff);
                                if d2 <= exact_sq {
                                    matched_exact = true;
                                    break;
                                } else if d2 <= eps_sq {
                                    matched_near = true;
                                }
                            }
                        }
                    }
                }
            }
            if !matched_exact {
                if matched_near {
                    suspect_near_duplicate_nodes += 1;
                    push_highlight(&mut highlight_points, corner);
                }
                unique_nodes.push(corner);
                grid.entry((cx, cy, cz)).or_default().push(corner);
            }
        }
    }

    let group_summaries = doc
        .elements
        .iter()
        .enumerate()
        .map(|(i, el)| format!("{}. Group '{}': {} panels", i + 1, el.name, el.panel_count))
        .collect();

    MeshDiagnosticsReport {
        tolerance: eps,
        total_panels: doc.mesh.panels.len(),
        total_corners: doc.mesh.panels.len() * 4,
        unique_welded_nodes: unique_nodes.len(),
        suspect_near_duplicate_nodes,
        collapsed_edge_panels,
        zero_area_panels,
        warped_panels,
        highlight_points,
        group_summaries,
    }
}

#[inline]
fn v3f(v: Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::io_legacy::parse_geo_str;
    use std::path::Path;

    #[test]
    fn section_slicer_cuts_quad_and_extracts_3d_segments_and_2d_curve() {
        let geo = "\
Section Wing
     4     1     1
     0.0   0.0   0.0  -0.8
     0.0   0.0   2.0  -0.4
     1.0   0.0   2.0   0.2
     1.0   0.0   0.0   0.0
  1 # Wing
     1
     4   1   2   3   4
";
        let doc = parse_geo_str(geo, Path::new("sec.dat")).expect("parse");
        let slicer = SectionSlicerConfig {
            enabled: true,
            axis: SectionAxis::SpanZ,
            coordinate: 1.0,
            ..SectionSlicerConfig::default()
        };
        let cut = compute_section_cut(
            &doc,
            0,
            ScalarField::CustomGeoScalar,
            &slicer,
            &BTreeSet::new(),
            &SpatialFilter::default(),
            false,
        );
        assert_eq!(
            cut.segments.len(),
            1,
            "direct quad perimeter intersection must produce exactly 1 segment per quad"
        );
        assert_eq!(cut.upper_curve.len(), 2);
        assert!((cut.upper_curve[0][0] - 0.0).abs() < 1e-5);
        assert!((cut.upper_curve[1][0] - 1.0).abs() < 1e-5);
        // At Z=1.0: leading edge (x=0) interpolates (-0.8, -0.4) -> -0.6; trailing edge (x=1) interpolates (0.0, 0.2) -> +0.1
        assert!((cut.upper_curve[0][1] - (-0.6)).abs() < 1e-4);
        assert!((cut.upper_curve[1][1] - 0.1).abs() < 1e-4);
    }

    #[test]
    fn mesh_diagnostics_detects_near_duplicate_and_collapsed_nodes() {
        let geo = "\
Suspect Mesh
     5     1     1
     0.0   0.0   0.0
     0.0   0.0   1.0
     1.0   0.0   1.0
     1.0   0.0   0.00002
     1.0   0.0   0.0
  1 # Test
     1
     4   1   2   3   4
";
        let mut doc = parse_geo_str(geo, Path::new("dup.geo")).expect("parse");
        // Add a second panel referencing vertex 5 (0.00002 away from vertex 4!) and a collapsed edge
        let mut p2 = doc.mesh.panels[0];
        p2.corners[2] = Vec3::new(1.0, 0.0, 0.0);
        p2.corners[3] = Vec3::new(1.0, 0.0, 0.0);
        doc.mesh.panels.push(p2);

        let rep = run_mesh_diagnostics(&doc, 1.0e-3);
        assert!(rep.suspect_near_duplicate_nodes >= 1);
        assert!(!rep.collapsed_edge_panels.is_empty());
        assert!(!rep.highlight_points.is_empty());
    }
}
