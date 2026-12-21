//! Unified document loader for `.in`, 3- & 4-column `.geo` / `.dat`, `.3dr`, `.3do`,
//! and `.ou` files, 15-field aerodynamic scalar extraction & spatial filtering,
//! scalar `.GEO`/`.DAT` exporter, and multi-object 3D overlay scene.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use pansym98::geometry::build_aircraft_mesh;
use pansym98::geometry::normals::quad_metrics;
use pansym98::input::parse_input_str;
use pansym98::model::{
    AircraftMesh, ElementSpec, FlightRegime, Panel, PanelFlow, PansymInput, ProbeResult, RefDims,
    RegimeSolution, StreamlineBandResult, Strip, StripAero, StripKind, Vec3,
};

/// Aerodynamic scalar field projected onto 3D surface panels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScalarField {
    /// Compressible pressure coefficient `Cp`.
    Cp,
    /// Suction pressure coefficient `-Cp` (positive upward on lifting upper surface).
    NegCp,
    /// Incompressible Bernoulli pressure coefficient `1 - |V|^2`.
    CpIncompressible,
    /// Total velocity magnitude `|V| / V_inf`.
    Speed,
    /// Longitudinal velocity component `U`.
    Vx,
    /// Vertical velocity component `V`.
    Vy,
    /// Lateral velocity component `W`.
    Vz,
    /// Residual / transpiration normal velocity `Vn`.
    Vn,
    /// Spanwise strip lift coefficient `Cy_strip`.
    StripCy,
    /// Spanwise strip normal-force coefficient `Cn_strip`.
    StripCn,
    /// Spanwise strip bound circulation `Gamma` (`GVOR`).
    StripGamma,
    /// Normalized spanwise circulation `Gamma / mean(|Gamma|)`.
    StripGammaNorm,
    /// Strip pitching-moment / center-of-pressure ratio `-Mz_strip / Cy_strip`.
    StripMomentRatio,
    /// Nodal / panel scalar values loaded directly from a 4-column `.GEO` or `.DAT` file.
    CustomGeoScalar,
    /// Solid per-element architectural coloring (geometry inspection mode).
    ElementId,
}

impl ScalarField {
    pub const ALL: [ScalarField; 15] = [
        ScalarField::Cp,
        ScalarField::NegCp,
        ScalarField::CpIncompressible,
        ScalarField::Speed,
        ScalarField::Vx,
        ScalarField::Vy,
        ScalarField::Vz,
        ScalarField::Vn,
        ScalarField::StripCy,
        ScalarField::StripCn,
        ScalarField::StripGamma,
        ScalarField::StripGammaNorm,
        ScalarField::StripMomentRatio,
        ScalarField::CustomGeoScalar,
        ScalarField::ElementId,
    ];

    pub fn label(self) -> &'static str {
        match self {
            ScalarField::Cp => "Cp (Pressure Coefficient)",
            ScalarField::NegCp => "-Cp (Suction Peak Up)",
            ScalarField::CpIncompressible => "Cp_incomp (1 - |V|²)",
            ScalarField::Speed => "|V| (Velocity Magnitude)",
            ScalarField::Vx => "U (Axial Velocity Vx)",
            ScalarField::Vy => "V (Vertical Velocity Vy)",
            ScalarField::Vz => "W (Spanwise Velocity Vz)",
            ScalarField::Vn => "Vn (Normal Residual V.n)",
            ScalarField::StripCy => "Cy_strip (Strip Lift)",
            ScalarField::StripCn => "Cn_strip (Strip Normal Force)",
            ScalarField::StripGamma => "Gamma (Bound Circulation)",
            ScalarField::StripGammaNorm => "_Gamma (Normalized Circulation)",
            ScalarField::StripMomentRatio => "-Mz/Cy (Strip Center of Pressure)",
            ScalarField::CustomGeoScalar => "GEO/DAT Scalar (File Values)",
            ScalarField::ElementId => "Element Color (Geometry)",
        }
    }

    pub fn short_unit(self) -> &'static str {
        match self {
            ScalarField::Cp => "Cp",
            ScalarField::NegCp => "-Cp",
            ScalarField::CpIncompressible => "Cp0",
            ScalarField::Speed => "|V|",
            ScalarField::Vx => "U",
            ScalarField::Vy => "V",
            ScalarField::Vz => "W",
            ScalarField::Vn => "Vn",
            ScalarField::StripCy => "Cy",
            ScalarField::StripCn => "Cn",
            ScalarField::StripGamma => "Γ",
            ScalarField::StripGammaNorm => "Γ_n",
            ScalarField::StripMomentRatio => "x_cp",
            ScalarField::CustomGeoScalar => "Val",
            ScalarField::ElementId => "ID",
        }
    }

    pub fn default_range(self) -> (f32, f32) {
        match self {
            ScalarField::Cp | ScalarField::NegCp | ScalarField::CpIncompressible => (-1.5, 1.0),
            ScalarField::Speed | ScalarField::Vx => (0.5, 1.5),
            ScalarField::Vy | ScalarField::Vz => (-0.4, 0.4),
            ScalarField::Vn => (-0.02, 0.02),
            ScalarField::StripCy | ScalarField::StripCn => (-0.2, 1.2),
            ScalarField::StripGamma => (-0.1, 0.5),
            ScalarField::StripGammaNorm => (0.0, 1.6),
            ScalarField::StripMomentRatio => (-0.5, 1.0),
            ScalarField::CustomGeoScalar => (-1.5, 1.0),
            ScalarField::ElementId => (1.0, 6.0),
        }
    }
}

/// Upper / lower lifting-surface side filter.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SurfaceSideFilter {
    #[default]
    All,
    UpperOnly,
    LowerOnly,
}

impl SurfaceSideFilter {
    pub fn label(self) -> &'static str {
        match self {
            SurfaceSideFilter::All => "All Surfaces (Upper + Lower)",
            SurfaceSideFilter::UpperOnly => "Upper Surface Only",
            SurfaceSideFilter::LowerOnly => "Lower Surface Only",
        }
    }
}

/// Spatial domain planform bounding filter (`[Xmin..Xmax] x [Zmin..Zmax]` + surface side).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpatialFilter {
    pub enabled: bool,
    pub x_min: f32,
    pub x_max: f32,
    pub z_min: f32,
    pub z_max: f32,
    pub side: SurfaceSideFilter,
}

impl Default for SpatialFilter {
    fn default() -> Self {
        Self {
            enabled: false,
            x_min: -100.0,
            x_max: 100.0,
            z_min: -100.0,
            z_max: 100.0,
            side: SurfaceSideFilter::All,
        }
    }
}

impl SpatialFilter {
    /// Evaluate the spatial/surface filter in displayed world coordinates using signed `X` and `Z`.
    pub fn accepts_world_point(&self, pt: Vec3, is_lower_surface: bool) -> bool {
        match self.side {
            SurfaceSideFilter::All => {}
            SurfaceSideFilter::UpperOnly if is_lower_surface => return false,
            SurfaceSideFilter::LowerOnly if !is_lower_surface => return false,
            _ => {}
        }
        if !self.enabled {
            return true;
        }
        let cx = pt.x as f32;
        let cz = pt.z as f32;
        let x_lo = self.x_min.min(self.x_max);
        let x_hi = self.x_min.max(self.x_max);
        let z_lo = self.z_min.min(self.z_max);
        let z_hi = self.z_min.max(self.z_max);
        cx >= x_lo && cx <= x_hi && cz >= z_lo && cz <= z_hi
    }

    /// Evaluate the filter against `panel` after applying `transform` (and optional `Z -> -Z` mirror half).
    pub fn accepts_panel_in_world(
        &self,
        panel: &Panel,
        transform: &Transform3D,
        mirrored_z: bool,
    ) -> bool {
        let mut ctr = transform.apply_point(panel.centroid);
        if mirrored_z {
            ctr.z = -ctr.z;
        }
        self.accepts_world_point(ctr, panel.is_lower_surface)
    }
}

/// 3D rigid/affine object transformation (`Move`, `Rotate`, `Scale`, `Mirror`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transform3D {
    pub translate: [f32; 3],
    pub rotate_deg: [f32; 3],
    pub scale: [f32; 3],
    pub mirror_xy: bool,
    pub mirror_xz: bool,
    pub mirror_yz: bool,
}

impl Default for Transform3D {
    fn default() -> Self {
        Self {
            translate: [0.0, 0.0, 0.0],
            rotate_deg: [0.0, 0.0, 0.0],
            scale: [1.0, 1.0, 1.0],
            mirror_xy: false,
            mirror_xz: false,
            mirror_yz: false,
        }
    }
}

impl Transform3D {
    pub fn is_identity(&self) -> bool {
        self.translate == [0.0, 0.0, 0.0]
            && self.rotate_deg == [0.0, 0.0, 0.0]
            && self.scale == [1.0, 1.0, 1.0]
            && !self.mirror_xy
            && !self.mirror_xz
            && !self.mirror_yz
    }

    pub fn determinant_negative(&self) -> bool {
        let mut neg = false;
        if self.mirror_xy {
            neg = !neg;
        }
        if self.mirror_xz {
            neg = !neg;
        }
        if self.mirror_yz {
            neg = !neg;
        }
        for &s in &self.scale {
            if s < 0.0 {
                neg = !neg;
            }
        }
        neg
    }

    pub fn apply_point(&self, p: Vec3) -> Vec3 {
        if self.is_identity() {
            return p;
        }
        let mut x = p.x * (self.scale[0] as f64);
        let mut y = p.y * (self.scale[1] as f64);
        let mut z = p.z * (self.scale[2] as f64);

        if self.mirror_yz {
            x = -x;
        }
        if self.mirror_xz {
            y = -y;
        }
        if self.mirror_xy {
            z = -z;
        }

        let rx = (self.rotate_deg[0] as f64).to_radians();
        let ry = (self.rotate_deg[1] as f64).to_radians();
        let rz = (self.rotate_deg[2] as f64).to_radians();

        if rx.abs() > 1.0e-9 {
            let (s, c) = rx.sin_cos();
            let (ny, nz) = (y * c - z * s, y * s + z * c);
            y = ny;
            z = nz;
        }
        if ry.abs() > 1.0e-9 {
            let (s, c) = ry.sin_cos();
            let (nx, nz) = (x * c + z * s, -x * s + z * c);
            x = nx;
            z = nz;
        }
        if rz.abs() > 1.0e-9 {
            let (s, c) = rz.sin_cos();
            let (nx, ny) = (x * c - y * s, x * s + y * c);
            x = nx;
            y = ny;
        }

        Vec3::new(
            x + self.translate[0] as f64,
            y + self.translate[1] as f64,
            z + self.translate[2] as f64,
        )
    }

    pub fn apply_normal(&self, n: Vec3) -> Vec3 {
        if self.is_identity() {
            return n;
        }
        let inv_sx = if self.scale[0].abs() > 1.0e-6 {
            1.0 / (self.scale[0] as f64)
        } else {
            1.0
        };
        let inv_sy = if self.scale[1].abs() > 1.0e-6 {
            1.0 / (self.scale[1] as f64)
        } else {
            1.0
        };
        let inv_sz = if self.scale[2].abs() > 1.0e-6 {
            1.0 / (self.scale[2] as f64)
        } else {
            1.0
        };
        let mut x = n.x * inv_sx;
        let mut y = n.y * inv_sy;
        let mut z = n.z * inv_sz;
        if self.mirror_yz {
            x = -x;
        }
        if self.mirror_xz {
            y = -y;
        }
        if self.mirror_xy {
            z = -z;
        }
        let rx = (self.rotate_deg[0] as f64).to_radians();
        let ry = (self.rotate_deg[1] as f64).to_radians();
        let rz = (self.rotate_deg[2] as f64).to_radians();
        if rx.abs() > 1.0e-9 {
            let (s, c) = rx.sin_cos();
            let (ny, nz) = (y * c - z * s, y * s + z * c);
            y = ny;
            z = nz;
        }
        if ry.abs() > 1.0e-9 {
            let (s, c) = ry.sin_cos();
            let (nx, nz) = (x * c + z * s, -x * s + z * c);
            x = nx;
            z = nz;
        }
        if rz.abs() > 1.0e-9 {
            let (s, c) = rz.sin_cos();
            let (nx, ny) = (x * c - y * s, x * s + y * c);
            x = nx;
            y = ny;
        }
        let len = (x * x + y * y + z * z).sqrt();
        if len > 1.0e-12 {
            Vec3::new(x / len, y / len, z / len)
        } else {
            Vec3::new(0.0, 1.0, 0.0)
        }
    }
}

/// Additional overlaid 3D geometry object.
#[derive(Debug, Clone)]
pub struct OverlayObject {
    pub name: String,
    pub path: Option<PathBuf>,
    pub visible: bool,
    pub wireframe_only: bool,
    pub tint_rgb: [f32; 3],
    pub transform: Transform3D,
    pub mesh: AircraftMesh,
    pub polylines: Vec<Vec<Vec3>>,
    pub corner_scalars: Option<Vec<[f32; 4]>>,
}

/// Source kind of the currently loaded studio document.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DocumentSource {
    Empty,
    InputDeck(Option<PathBuf>),
    LegacyGeo(PathBuf),
    LegacyOu(PathBuf),
}

/// Element metadata for the left-sidebar visibility tree.
#[derive(Debug, Clone)]
pub struct ElementInfo {
    pub id: i32,
    pub name: String,
    pub panel_count: usize,
}

/// Unified loaded studio document (`AircraftMesh` + optional `PansymInput` + `RegimeSolution`s + overlays).
#[derive(Debug, Clone)]
pub struct StudioDocument {
    pub title: String,
    pub source: DocumentSource,
    pub in_text: String,
    pub parsed_input: Option<PansymInput>,
    pub mesh: AircraftMesh,
    pub elements: Vec<ElementInfo>,
    pub regimes: Vec<RegimeSolution>,
    /// Optional per-panel 4-corner nodal scalars loaded from a 4-column `.GEO` or `.DAT` file.
    pub geo_corner_scalars: Option<Vec<[f32; 4]>>,
    /// Optional 3D polylines loaded from `.3DO` / `.PEL` files.
    pub polylines: Vec<Vec<Vec3>>,
    /// Base object rigid/affine transformation.
    pub base_transform: Transform3D,
    /// Overlaid secondary geometries.
    pub overlays: Vec<OverlayObject>,
}

const OVERLAY_TINTS: [[f32; 3]; 6] = [
    [0.98, 0.62, 0.22],
    [0.28, 0.90, 0.62],
    [0.86, 0.45, 0.96],
    [0.96, 0.86, 0.28],
    [0.32, 0.84, 0.96],
    [0.95, 0.42, 0.52],
];

impl StudioDocument {
    /// Construct a clean, empty studio workspace document (default when launched without a file argument).
    pub fn empty() -> Self {
        Self {
            title: "No Model Loaded".into(),
            source: DocumentSource::Empty,
            in_text: String::new(),
            parsed_input: None,
            mesh: AircraftMesh {
                panels: Vec::new(),
                strips: Vec::new(),
                wake_panels: Vec::new(),
                wake_filaments: Vec::new(),
                strip_wake_links: Vec::new(),
                carry_through_wake_links: Vec::new(),
                ref_dims: RefDims::default(),
                symmetry: 1,
                angle_report_offset: Vec3::default(),
                wake_aux_vec: Vec3::default(),
                jets: Vec::new(),
            },
            elements: Vec::new(),
            regimes: Vec::new(),
            geo_corner_scalars: None,
            polylines: Vec::new(),
            base_transform: Transform3D::default(),
            overlays: Vec::new(),
        }
    }

    /// True if no primary 3D mesh, polylines, or overlay objects are currently loaded.
    pub fn is_empty(&self) -> bool {
        self.mesh.panels.is_empty() && self.polylines.is_empty() && self.overlays.is_empty()
    }

    /// Recompute the sidebar `ElementSummary` table after in-memory parametric mesh updates.
    pub fn refresh_element_summaries(&mut self) {
        self.elements = collect_elements(self.parsed_input.as_ref(), &self.mesh);
    }

    /// Construct a document from `.in` text (instant 3D geometry preview prior to solving).
    pub fn from_in_str(text: &str, path: Option<PathBuf>) -> Result<Self, String> {
        let input = parse_input_str(text).map_err(|e| format!("Failed to parse .in deck: {e}"))?;
        let mesh = build_aircraft_mesh(&input);
        let elements = collect_elements(Some(&input), &mesh);
        let title = if input.config.title.trim().is_empty() {
            path.as_ref()
                .and_then(|p| p.file_name())
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_else(|| "Untitled .in".into())
        } else {
            input.config.title.clone()
        };
        Ok(Self {
            title,
            source: DocumentSource::InputDeck(path),
            in_text: text.to_string(),
            parsed_input: Some(input),
            mesh,
            elements,
            regimes: Vec::new(),
            geo_corner_scalars: None,
            polylines: Vec::new(),
            base_transform: Transform3D::default(),
            overlays: Vec::new(),
        })
    }

    /// Open any supported file (`.in`, `.geo`, `.dat`, `.3dr`, `.3do`, `.pel`, `.ou`) from disk.
    pub fn load_file(path: &Path) -> Result<Self, String> {
        let bytes = fs::read(path)
            .map_err(|e| format!("Failed to read {}: {e}", path.display()))?;
        let text = decode_text_smart(&bytes);
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();

        match ext.as_str() {
            "geo" | "dat" | "3dr" | "pel" => parse_geo_str(&text, path),
            "3do" => parse_3do_str(&text, path),
            "ou" => load_legacy_ou(&text, path).or_else(|ou_err| {
                Self::from_in_str(&text, Some(path.to_path_buf())).map_err(|_| ou_err)
            }),
            _ => Self::from_in_str(&text, Some(path.to_path_buf()))
                .or_else(|in_err| parse_geo_str(&text, path).map_err(|_| in_err)),
        }
    }

    /// Load another geometry file (`.geo`, `.dat`, `.3dr`, `.3do`, `.in`) as an overlay object
    /// on top of the current scene.
    pub fn add_overlay_from_path(&mut self, path: &Path) -> Result<String, String> {
        let sub = Self::load_file(path)?;
        let idx = self.overlays.len();
        let tint_rgb = OVERLAY_TINTS[idx % OVERLAY_TINTS.len()];
        let name = path
            .file_name()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_else(|| sub.title.clone());
        self.overlays.push(OverlayObject {
            name: name.clone(),
            path: Some(path.to_path_buf()),
            visible: true,
            wireframe_only: false,
            tint_rgb,
            transform: Transform3D::default(),
            mesh: sub.mesh,
            polylines: sub.polylines,
            corner_scalars: sub.geo_corner_scalars,
        });
        Ok(name)
    }

    /// True if this document carries nodal/panel scalar values from a 4-column `.GEO` / `.DAT`.
    pub fn has_geo_scalars(&self) -> bool {
        self.geo_corner_scalars.is_some()
    }

    /// Evaluate the requested scalar field for every panel in `self.mesh.panels`.
    pub fn evaluate_panel_scalars(&self, regime_idx: usize, field: ScalarField) -> Vec<f32> {
        let n = self.mesh.panels.len();
        if field == ScalarField::CustomGeoScalar {
            if let Some(ref corners) = self.geo_corner_scalars {
                return corners
                    .iter()
                    .map(|c| 0.25 * (c[0] + c[1] + c[2] + c[3]))
                    .collect();
            }
        }

        if field == ScalarField::ElementId
            || (self.regimes.is_empty() && self.geo_corner_scalars.is_none())
        {
            return self
                .mesh
                .panels
                .iter()
                .map(|p| {
                    let elem_id = self
                        .mesh
                        .strips
                        .get(p.strip_idx)
                        .map(|s| s.element_id)
                        .unwrap_or(1);
                    elem_id as f32
                })
                .collect();
        }

        if self.regimes.is_empty() {
            if let Some(ref corners) = self.geo_corner_scalars {
                return corners
                    .iter()
                    .map(|c| 0.25 * (c[0] + c[1] + c[2] + c[3]))
                    .collect();
            }
            return vec![0.0; n];
        }

        let Some(sol) = self.regimes.get(regime_idx) else {
            return vec![0.0; n];
        };

        // Precompute mean |GVOR| across lifting strips for normalized circulation (`_Gamma`)
        let lifting_gvors: Vec<f64> = sol
            .strip_aero
            .iter()
            .filter(|s| s.kgss != 3 && s.gvor.abs() > 1.0e-8)
            .map(|s| s.gvor.abs())
            .collect();
        let mean_gvor = if lifting_gvors.is_empty() {
            1.0
        } else {
            (lifting_gvors.iter().sum::<f64>() / (lifting_gvors.len() as f64)).max(1.0e-8)
        };

        let mut out = vec![0.0_f32; n];
        for (i, p) in self.mesh.panels.iter().enumerate() {
            let val = match field {
                ScalarField::Cp | ScalarField::CustomGeoScalar => {
                    sol.panel_flows.get(i).map(|pf| pf.cp).unwrap_or(0.0)
                }
                ScalarField::NegCp => sol.panel_flows.get(i).map(|pf| -pf.cp).unwrap_or(0.0),
                ScalarField::CpIncompressible => sol
                    .panel_flows
                    .get(i)
                    .map(|pf| {
                        let v2 = pf.velocity.dot(pf.velocity);
                        1.0 - v2
                    })
                    .unwrap_or(0.0),
                ScalarField::Speed => sol
                    .panel_flows
                    .get(i)
                    .map(|pf| pf.velocity.norm())
                    .unwrap_or(0.0),
                ScalarField::Vx => sol
                    .panel_flows
                    .get(i)
                    .map(|pf| pf.velocity.x)
                    .unwrap_or(0.0),
                ScalarField::Vy => sol
                    .panel_flows
                    .get(i)
                    .map(|pf| pf.velocity.y)
                    .unwrap_or(0.0),
                ScalarField::Vz => sol
                    .panel_flows
                    .get(i)
                    .map(|pf| pf.velocity.z)
                    .unwrap_or(0.0),
                ScalarField::Vn => sol.panel_flows.get(i).map(|pf| pf.vn).unwrap_or(0.0),
                ScalarField::StripCy => sol
                    .strip_aero
                    .get(p.strip_idx)
                    .map(|sa| sa.cy)
                    .unwrap_or(0.0),
                ScalarField::StripCn => sol
                    .strip_aero
                    .get(p.strip_idx)
                    .map(|sa| sa.cn)
                    .unwrap_or(0.0),
                ScalarField::StripGamma => sol
                    .strip_aero
                    .get(p.strip_idx)
                    .map(|sa| sa.gvor)
                    .unwrap_or(0.0),
                ScalarField::StripGammaNorm => sol
                    .strip_aero
                    .get(p.strip_idx)
                    .map(|sa| sa.gvor / mean_gvor)
                    .unwrap_or(0.0),
                ScalarField::StripMomentRatio => sol
                    .strip_aero
                    .get(p.strip_idx)
                    .map(|sa| {
                        if sa.cy.abs() > 1.0e-3 {
                            (-sa.mz / sa.cy).clamp(-5.0, 5.0)
                        } else {
                            0.0
                        }
                    })
                    .unwrap_or(0.0),
                ScalarField::ElementId => self
                    .mesh
                    .strips
                    .get(p.strip_idx)
                    .map(|s| s.element_id as f64)
                    .unwrap_or(1.0),
            };
            out[i] = if val.is_finite() { val as f32 } else { 0.0 };
        }
        out
    }
}

/// Export a 4-column scalar `.GEO` / `.DAT` file (`x y z scalar`),
/// optionally filtered by `SpatialFilter` (`Xmin..Xmax, Zmin..Zmax, upper/lower`).
pub fn write_scalar_geo_file(
    path: &Path,
    doc: &StudioDocument,
    regime_idx: usize,
    field: ScalarField,
    filter: &SpatialFilter,
) -> Result<(), String> {
    let panel_scalars = doc.evaluate_panel_scalars(regime_idx, field);
    let include_mirrored_port = doc.mesh.symmetry > 0
        && filter.enabled
        && filter.z_min.min(filter.z_max) < 0.0;
    let mut active_panels: Vec<(i32, [Vec3; 4], [f32; 4])> = Vec::new();

    for (p_idx, p) in doc.mesh.panels.iter().enumerate() {
        let elem_id = doc
            .mesh
            .strips
            .get(p.strip_idx)
            .map(|s| s.element_id)
            .unwrap_or(1);
        let c_vals = if field == ScalarField::CustomGeoScalar {
            doc.geo_corner_scalars
                .as_ref()
                .and_then(|v| v.get(p_idx).copied())
                .unwrap_or([panel_scalars[p_idx]; 4])
        } else {
            let s = panel_scalars.get(p_idx).copied().unwrap_or(0.0);
            [s, s, s, s]
        };

        let world_corners = [
            doc.base_transform.apply_point(p.corners[0]),
            doc.base_transform.apply_point(p.corners[1]),
            doc.base_transform.apply_point(p.corners[2]),
            doc.base_transform.apply_point(p.corners[3]),
        ];

        if filter.accepts_panel_in_world(p, &doc.base_transform, false) {
            active_panels.push((elem_id, world_corners, c_vals));
        }
        if include_mirrored_port && filter.accepts_panel_in_world(p, &doc.base_transform, true) {
            let mir_corners = [
                Vec3::new(world_corners[1].x, world_corners[1].y, -world_corners[1].z),
                Vec3::new(world_corners[0].x, world_corners[0].y, -world_corners[0].z),
                Vec3::new(world_corners[3].x, world_corners[3].y, -world_corners[3].z),
                Vec3::new(world_corners[2].x, world_corners[2].y, -world_corners[2].z),
            ];
            let mir_vals = [c_vals[1], c_vals[0], c_vals[3], c_vals[2]];
            active_panels.push((elem_id, mir_corners, mir_vals));
        }
    }

    if active_panels.is_empty() {
        return Err("No panels remain after applying the spatial/surface filter".into());
    }

    // Group panels by element_id to preserve per-element blocks
    type ExportQuad = ([Vec3; 4], [f32; 4]);
    let mut groups: BTreeMap<i32, (String, Vec<ExportQuad>)> = BTreeMap::new();
    for (elem_id, corners, c_vals) in active_panels {
        let entry = groups.entry(elem_id).or_insert_with(|| {
            let ename = doc
                .elements
                .iter()
                .find(|e| e.id == elem_id)
                .map(|e| e.name.clone())
                .unwrap_or_else(|| format!("{elem_id} # Element"));
            (ename, Vec::new())
        });
        entry.1.push((corners, c_vals));
    }

    let total_faces: usize = groups.values().map(|(_, v)| v.len()).sum();
    let total_verts = total_faces * 4;

    let mut out = String::with_capacity(total_verts * 56 + 512);
    let clean_title = doc.title.lines().next().unwrap_or("KSE Aero").trim();
    let _ = writeln!(out, "{clean_title} [{}]", field.short_unit());
    let _ = writeln!(
        out,
        "{:6} {:6} {:6}",
        total_verts,
        total_faces,
        groups.len()
    );

    // Emit 4-column vertices `(x, y, z, scalar)` in perimeter order `(P0, P1, P3, P2)`
    for (_gname, quads) in groups.values() {
        for (corners, c_vals) in quads {
            let perim = [
                (corners[0], c_vals[0]),
                (corners[1], c_vals[1]),
                (corners[3], c_vals[3]),
                (corners[2], c_vals[2]),
            ];
            for (tp, val) in perim {
                let _ = writeln!(
                    out,
                    " {:12.5} {:12.5} {:12.5} {:12.5}",
                    tp.x, tp.y, tp.z, val
                );
            }
        }
    }

    let mut v_base = 1usize;
    for (gname, quads) in groups.values() {
        let _ = writeln!(out, "  {gname}");
        let _ = writeln!(out, "{:6}", quads.len());
        for _ in quads {
            let _ = writeln!(
                out,
                "     4 {:5} {:5} {:5} {:5}",
                v_base,
                v_base + 1,
                v_base + 2,
                v_base + 3
            );
            v_base += 4;
        }
    }

    fs::write(path, out).map_err(|e| format!("Failed to write {}: {e}", path.display()))
}

fn collect_elements(input: Option<&PansymInput>, mesh: &AircraftMesh) -> Vec<ElementInfo> {
    let mut name_map: BTreeMap<i32, String> = BTreeMap::new();
    if let Some(inp) = input {
        for el in &inp.elements {
            match el {
                ElementSpec::Wing(w) => {
                    name_map.insert(w.id, format!("#{} Wing ({})", w.id, w.name.trim()));
                }
                ElementSpec::Fuselage(f) => {
                    name_map.insert(f.id, format!("#{} Fuselage ({})", f.id, f.name.trim()));
                }
                ElementSpec::Nacelle(n) => {
                    name_map.insert(n.id, format!("#{} Nacelle ({})", n.id, n.name.trim()));
                }
                ElementSpec::Jet(j) => {
                    name_map.insert(j.id, format!("#{} Jet ({})", j.id, j.name.trim()));
                }
            }
        }
    }

    let mut counts: BTreeMap<i32, usize> = BTreeMap::new();
    for st in &mesh.strips {
        *counts.entry(st.element_id).or_insert(0) += st.panel_count;
    }

    counts
        .into_iter()
        .map(|(id, panel_count)| ElementInfo {
            id,
            name: name_map
                .remove(&id)
                .unwrap_or_else(|| format!("Element #{id}")),
            panel_count,
        })
        .collect()
}

const MAX_GEO_VERTS: usize = 2_000_000;
const MAX_GEO_GROUPS: usize = 50_000;
const MAX_GEO_FACES_PER_GROUP: usize = 2_000_000;

/// Parse a 3- or 4-column `.GEO`, `.DAT`, or `.3DR` quadrilateral mesh file.
/// Supports both 3-column geometry vertices (`x y z`) and 4-column scalar vertices (`x y z value`),
/// as well as 3-node triangles (`3 i1 i2 i3`) and 4-node quads (`4 i1 i2 i3 i4 [panel_val]`).
pub fn parse_geo_str(text: &str, path: &Path) -> Result<StudioDocument, String> {
    let lines: Vec<&str> = text.lines().collect();
    if lines.len() < 4 {
        return Err("Geometry file is too short".into());
    }
    let title = lines[0].trim().to_string();
    let counts = split_fortran_floats(lines[1]);
    if counts.len() < 2 {
        return Err("Invalid vertex/face count header on line 2 of geometry file".into());
    }
    let raw_verts = counts[0];
    let raw_groups = counts.get(2).copied().unwrap_or(1.0);
    if !raw_verts.is_finite() || raw_verts <= 0.0 || raw_verts > MAX_GEO_VERTS as f64 {
        return Err(format!(
            "Invalid vertex count ({raw_verts}) on line 2 (must be 1..={MAX_GEO_VERTS})"
        ));
    }
    if !raw_groups.is_finite() || raw_groups < 1.0 || raw_groups > MAX_GEO_GROUPS as f64 {
        return Err(format!(
            "Invalid group count ({raw_groups}) on line 2 (must be 1..={MAX_GEO_GROUPS})"
        ));
    }
    let n_verts = raw_verts.round() as usize;
    let n_groups = raw_groups.round() as usize;

    let verts_end = 2usize
        .checked_add(n_verts)
        .ok_or_else(|| "Vertex count overflow in geometry file header".to_string())?;
    if lines.len() < verts_end {
        return Err(format!(
            "Expected {n_verts} vertices in geometry file, found {} lines",
            lines.len().saturating_sub(2)
        ));
    }

    let mut verts = Vec::with_capacity(n_verts);
    let mut vert_scalars = Vec::with_capacity(n_verts);
    let mut has_vertex_scalars = false;

    for (v_idx, l) in lines[2..verts_end].iter().enumerate() {
        let xyz = split_fortran_floats(l);
        if xyz.len() < 3 || !xyz[0].is_finite() || !xyz[1].is_finite() || !xyz[2].is_finite() {
            return Err(format!(
                "Invalid vertex coordinate row on line {}: '{l}'",
                v_idx + 3
            ));
        }
        verts.push(Vec3::new(xyz[0], xyz[1], xyz[2]));
        if let Some(&sv) = xyz.get(3) {
            if sv.is_finite() {
                vert_scalars.push(sv as f32);
                has_vertex_scalars = true;
            } else {
                return Err(format!(
                    "Non-finite vertex scalar on line {}: '{l}'",
                    v_idx + 3
                ));
            }
        } else {
            vert_scalars.push(0.0);
        }
    }

    let mut cursor = verts_end;
    let mut panels = Vec::new();
    let mut corner_scalars: Vec<[f32; 4]> = Vec::new();
    let mut has_face_scalars = false;
    let mut strips = Vec::new();
    let mut elements = Vec::new();

    for g_idx in 0..n_groups {
        while cursor < lines.len() && lines[cursor].trim().is_empty() {
            cursor += 1;
        }
        if cursor >= lines.len() {
            break;
        }

        // Some compact .3dr/.dat variants omit the group title line and go straight to face count
        let maybe_cnt = split_fortran_floats(lines[cursor]);
        let (group_name, n_faces) = if maybe_cnt.len() == 1
            && lines[cursor]
                .trim()
                .chars()
                .all(|c| c.is_ascii_digit())
        {
            let raw_nf = maybe_cnt[0];
            if !raw_nf.is_finite() || raw_nf < 0.0 || raw_nf > MAX_GEO_FACES_PER_GROUP as f64 {
                return Err(format!(
                    "Invalid face count ({raw_nf}) on line {} (limit {MAX_GEO_FACES_PER_GROUP})",
                    cursor + 1
                ));
            }
            let nf = raw_nf.round() as usize;
            cursor += 1;
            (format!("Group #{}", g_idx + 1), nf)
        } else {
            if cursor + 1 >= lines.len() {
                return Err(format!(
                    "Truncated geometry group header at line {}",
                    cursor + 1
                ));
            }
            let gname = lines[cursor].trim().to_string();
            cursor += 1;
            let face_cnt_vals = split_fortran_floats(lines[cursor]);
            let raw_nf = face_cnt_vals.first().copied().ok_or_else(|| {
                format!(
                    "Missing face count for group '{gname}' on line {}",
                    cursor + 1
                )
            })?;
            if !raw_nf.is_finite() || raw_nf < 0.0 || raw_nf > MAX_GEO_FACES_PER_GROUP as f64 {
                return Err(format!(
                    "Invalid face count ({raw_nf}) for group '{gname}' on line {}",
                    cursor + 1
                ));
            }
            let nf = raw_nf.round() as usize;
            cursor += 1;
            (gname, nf)
        };

        let elem_id = (g_idx + 1) as i32;
        let panel_start = panels.len();
        let strip_idx = strips.len();

        let parse_1based_idx = |raw: f64, line_no: usize| -> Result<usize, String> {
            if !raw.is_finite() || raw < 1.0 || (raw - raw.round()).abs() > 1.0e-3 {
                return Err(format!(
                    "Invalid 1-based vertex index ({raw}) on line {line_no}"
                ));
            }
            let idx = (raw.round() as usize) - 1;
            if idx >= verts.len() {
                return Err(format!(
                    "Vertex index {} out of bounds (1..={}) on line {line_no}",
                    idx + 1,
                    verts.len()
                ));
            }
            Ok(idx)
        };

        for local_i in 0..n_faces {
            if cursor >= lines.len() {
                return Err(format!(
                    "Unexpected end of geometry file in group '{}' (expected {n_faces} faces, got {local_i})",
                    group_name
                ));
            }
            let line_no = cursor + 1;
            let idx_vals = split_fortran_floats(lines[cursor]);
            cursor += 1;
            let arity_raw = idx_vals
                .first()
                .copied()
                .ok_or_else(|| format!("Empty or non-numeric face row on line {line_no}"))?;
            if !arity_raw.is_finite() || arity_raw < 3.0 {
                return Err(format!(
                    "Unsupported face vertex count ({arity_raw}) on line {line_no}"
                ));
            }
            let arity = arity_raw.round() as usize;
            if arity == 4 && idx_vals.len() >= 5 {
                let i0 = parse_1based_idx(idx_vals[1], line_no)?;
                let i1 = parse_1based_idx(idx_vals[2], line_no)?;
                let i2 = parse_1based_idx(idx_vals[3], line_no)?;
                let i3 = parse_1based_idx(idx_vals[4], line_no)?;
                // Native .geo quad perimeter order is (P0, P1, P3, P2) -> internal (P0, P1, P2, P3)
                let corners = [verts[i0], verts[i1], verts[i3], verts[i2]];
                let m = quad_metrics(&corners);
                panels.push(Panel {
                    corners,
                    centroid: m.centroid,
                    normal: m.normal,
                    area: m.area,
                    chord_len: corners[2].sub(corners[0]).norm(),
                    span_len: corners[1].sub(corners[0]).norm(),
                    strip_idx,
                    local_idx: local_i,
                    is_lower_surface: m.normal.y < 0.0,
                });
                if let Some(&face_val) = idx_vals.get(5) {
                    if !face_val.is_finite() {
                        return Err(format!("Non-finite face scalar on line {line_no}"));
                    }
                    has_face_scalars = true;
                    let fv = face_val as f32;
                    corner_scalars.push([fv, fv, fv, fv]);
                } else {
                    corner_scalars.push([
                        vert_scalars[i0],
                        vert_scalars[i1],
                        vert_scalars[i3],
                        vert_scalars[i2],
                    ]);
                }
            } else if arity == 3 && idx_vals.len() >= 4 {
                let i0 = parse_1based_idx(idx_vals[1], line_no)?;
                let i1 = parse_1based_idx(idx_vals[2], line_no)?;
                let i2 = parse_1based_idx(idx_vals[3], line_no)?;
                let corners = [verts[i0], verts[i1], verts[i2], verts[i2]];
                let m = quad_metrics(&corners);
                panels.push(Panel {
                    corners,
                    centroid: m.centroid,
                    normal: m.normal,
                    area: m.area,
                    chord_len: corners[2].sub(corners[0]).norm(),
                    span_len: corners[1].sub(corners[0]).norm(),
                    strip_idx,
                    local_idx: local_i,
                    is_lower_surface: m.normal.y < 0.0,
                });
                if let Some(&face_val) = idx_vals.get(4) {
                    if !face_val.is_finite() {
                        return Err(format!("Non-finite face scalar on line {line_no}"));
                    }
                    has_face_scalars = true;
                    let fv = face_val as f32;
                    corner_scalars.push([fv, fv, fv, fv]);
                } else {
                    corner_scalars.push([
                        vert_scalars[i0],
                        vert_scalars[i1],
                        vert_scalars[i2],
                        vert_scalars[i2],
                    ]);
                }
            } else {
                return Err(format!(
                    "Malformed face row on line {line_no}: expected 3 or 4 vertex indices, got arity={arity} with {} tokens",
                    idx_vals.len()
                ));
            }
        }

        let panel_count = panels.len() - panel_start;
        if panel_count > 0 {
            let strip_area: f64 = panels[panel_start..].iter().map(|p| p.area).sum();
            strips.push(Strip {
                id: strip_idx + 1,
                element_id: elem_id,
                kind: StripKind::NonLifting,
                kgss: 3,
                wake_panel_count: 0,
                panel_start,
                panel_count,
                strip_area,
                chord: 1.0,
                le_mid: panels[panel_start].centroid,
                te_mid: panels[panel_start].centroid,
                nbl_ref_pt: panels[panel_start].centroid,
                local_moment_origin: panels[panel_start].centroid,
                span_width: 1.0,
                is_mirrored: false,
                fin: 0,
                ibo: 0,
                carry_through_quads: None,
            });
            elements.push(ElementInfo {
                id: elem_id,
                name: if group_name.is_empty() {
                    format!("Group #{elem_id}")
                } else {
                    group_name
                },
                panel_count,
            });
        }
    }

    if panels.is_empty() {
        return Err("No valid panels found in geometry file".into());
    }

    let has_any_scalars = has_vertex_scalars || has_face_scalars;
    let regimes = if has_any_scalars {
        let panel_flows: Vec<PanelFlow> = corner_scalars
            .iter()
            .map(|c| PanelFlow {
                velocity: Vec3::new(1.0, 0.0, 0.0),
                cp: 0.25 * ((c[0] + c[1] + c[2] + c[3]) as f64),
                vn: 0.0,
                strength: 0.0,
            })
            .collect();
        vec![RegimeSolution {
            regime: FlightRegime {
                mach: 0.0,
                alpha_deg: 0.0,
                beta_deg: 0.0,
                ground_height: 0.0,
                w1: 0.5,
                w2: 0.5,
                v8: 1.0,
                reynolds_millions: 0.0,
                probes: Vec::new(),
                streamline_bands: Vec::new(),
            },
            body_coeffs: [0.0; 6],
            wind_coeffs: [0.0; 6],
            cx_friction: 0.0,
            cx_sky: 0.0,
            cx_ind: 0.0,
            cy_ind: 0.0,
            lambda_eff: 0.0,
            cx_total_prof: 0.0,
            panel_flows,
            strip_aero: Vec::new(),
            solver_iters: 0,
            solver_residual: 0.0,
            probe_results: Vec::new(),
            streamline_results: Vec::new(),
            pel_wake_text: None,
            inviscid_pass: None,
            viscous_history: Vec::new(),
        }]
    } else {
        Vec::new()
    };

    // Detect if geometry already spans negative Z significantly (full-span .geo -> symmetry = 0)
    let min_z = panels
        .iter()
        .flat_map(|p| p.corners.iter().map(|c| c.z))
        .fold(f64::INFINITY, f64::min);
    let max_z = panels
        .iter()
        .flat_map(|p| p.corners.iter().map(|c| c.z))
        .fold(f64::NEG_INFINITY, f64::max);
    let symmetry = if min_z < -0.05 * max_z.abs().max(1.0) {
        0
    } else {
        1
    };

    let mesh = AircraftMesh {
        panels,
        strips,
        wake_panels: Vec::new(),
        wake_filaments: Vec::new(),
        strip_wake_links: Vec::new(),
        carry_through_wake_links: Vec::new(),
        ref_dims: RefDims::default(),
        symmetry,
        angle_report_offset: Vec3::default(),
        wake_aux_vec: Vec3::default(),
        jets: Vec::new(),
    };

    Ok(StudioDocument {
        title: if title.is_empty() {
            path.file_name()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_else(|| "Legacy .geo".into())
        } else {
            title
        },
        source: DocumentSource::LegacyGeo(path.to_path_buf()),
        in_text: String::new(),
        parsed_input: None,
        mesh,
        elements,
        regimes,
        geo_corner_scalars: if has_any_scalars {
            Some(corner_scalars)
        } else {
            None
        },
        polylines: Vec::new(),
        base_transform: Transform3D::default(),
        overlays: Vec::new(),
    })
}

/// Parse a `.3DO` 3D primitives file (`<Polyline 3D>` and `<Polygon 3D>` blocks).
pub fn parse_3do_str(text: &str, path: &Path) -> Result<StudioDocument, String> {
    let lines: Vec<&str> = text.lines().collect();
    let mut polylines: Vec<Vec<Vec3>> = Vec::new();
    let mut panels: Vec<Panel> = Vec::new();
    let mut i = 0;

    while i < lines.len() {
        let l = lines[i].trim();
        let upper = l.to_ascii_uppercase();
        if upper.contains("POLYLINE 3D") || upper.contains("POLYGON 3D") {
            let is_poly = upper.contains("POLYGON 3D");
            i += 1;
            // Skip optional primitive name/color header lines until count line
            let mut pts = Vec::new();
            while i < lines.len() {
                let cnt_vals = split_fortran_floats(lines[i]);
                if cnt_vals.len() == 1 && cnt_vals[0] >= 2.0 {
                    let count = cnt_vals[0].round() as usize;
                    i += 1;
                    for _ in 0..count {
                        if i >= lines.len() {
                            break;
                        }
                        let xyz = split_fortran_floats(lines[i]);
                        if xyz.len() >= 3 {
                            pts.push(Vec3::new(xyz[0], xyz[1], xyz[2]));
                            i += 1;
                        } else {
                            break;
                        }
                    }
                    break;
                }
                i += 1;
            }
            if is_poly && pts.len() >= 3 {
                let c0 = pts[0];
                let mut k = 1;
                while k + 1 < pts.len() {
                    let c1 = pts[k];
                    let c2 = pts[k + 1];
                    let c3 = if k + 2 < pts.len() {
                        k += 1;
                        pts[k + 1]
                    } else {
                        c2
                    };
                    let corners = [c0, c1, c3, c2];
                    let m = quad_metrics(&corners);
                    let idx = panels.len();
                    panels.push(Panel {
                        corners,
                        centroid: m.centroid,
                        normal: m.normal,
                        area: m.area,
                        chord_len: corners[2].sub(corners[0]).norm(),
                        span_len: corners[1].sub(corners[0]).norm(),
                        strip_idx: 0,
                        local_idx: idx,
                        is_lower_surface: false,
                    });
                    k += 1;
                }
            } else if pts.len() >= 2 {
                polylines.push(pts);
            }
        } else {
            i += 1;
        }
    }

    if panels.is_empty() && polylines.is_empty() {
        return Err("No 3D primitives (<Polyline 3D> / <Polygon 3D>) found in .3do file".into());
    }

    let mut strips = Vec::new();
    let mut elements = Vec::new();
    if !panels.is_empty() {
        let strip_area: f64 = panels.iter().map(|p| p.area).sum();
        strips.push(Strip {
            id: 1,
            element_id: 1,
            kind: StripKind::NonLifting,
            kgss: 3,
            wake_panel_count: 0,
            panel_start: 0,
            panel_count: panels.len(),
            strip_area,
            chord: 1.0,
            le_mid: panels[0].centroid,
            te_mid: panels[0].centroid,
            nbl_ref_pt: panels[0].centroid,
            local_moment_origin: panels[0].centroid,
            span_width: 1.0,
            is_mirrored: false,
            fin: 0,
            ibo: 0,
            carry_through_quads: None,
        });
        elements.push(ElementInfo {
            id: 1,
            name: "3DO Polygons".into(),
            panel_count: panels.len(),
        });
    }

    let mesh = AircraftMesh {
        panels,
        strips,
        wake_panels: Vec::new(),
        wake_filaments: Vec::new(),
        strip_wake_links: Vec::new(),
        carry_through_wake_links: Vec::new(),
        ref_dims: RefDims::default(),
        symmetry: 0,
        angle_report_offset: Vec3::default(),
        wake_aux_vec: Vec3::default(),
        jets: Vec::new(),
    };

    let title = path
        .file_name()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "Primitives .3do".into());

    Ok(StudioDocument {
        title,
        source: DocumentSource::LegacyGeo(path.to_path_buf()),
        in_text: String::new(),
        parsed_input: None,
        mesh,
        elements,
        regimes: Vec::new(),
        geo_corner_scalars: None,
        polylines,
        base_transform: Transform3D::default(),
        overlays: Vec::new(),
    })
}

/// Parse an aerodynamic `.ou` solver output report and attach
/// exact 3D panel geometry from a sibling `.in`/`.geo` if present, or synthesize 3D panel patches.
pub fn load_legacy_ou(text: &str, ou_path: &Path) -> Result<StudioDocument, String> {
    let regimes = parse_legacy_ou_str(text)?;
    let expected_panels = regimes.first().map(|r| r.panel_flows.len()).unwrap_or(0);

    for candidate in discover_companion_inputs(ou_path) {
        if let Ok(bytes) = fs::read(&candidate) {
            let in_text = decode_text_smart(&bytes);
            let ext = candidate
                .extension()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            let maybe_doc = if ext == "geo" {
                parse_geo_str(&in_text, &candidate)
            } else {
                StudioDocument::from_in_str(&in_text, Some(candidate))
            };
            if let Ok(mut doc) = maybe_doc {
                if expected_panels == 0 || doc.mesh.panels.len() == expected_panels {
                    doc.source = DocumentSource::LegacyOu(ou_path.to_path_buf());
                    doc.regimes = regimes;
                    return Ok(doc);
                }
            }
        }
    }

    // Standalone `.ou`: synthesize local 3D quad patches around IBLOCK centroids
    let (mesh, elements) = synthesize_mesh_from_ou(&regimes[0]);
    let title = text
        .lines()
        .next()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or("Legacy .ou")
        .to_string();

    Ok(StudioDocument {
        title,
        source: DocumentSource::LegacyOu(ou_path.to_path_buf()),
        in_text: String::new(),
        parsed_input: None,
        mesh,
        elements,
        regimes,
        geo_corner_scalars: None,
        polylines: Vec::new(),
        base_transform: Transform3D::default(),
        overlays: Vec::new(),
    })
}

/// Locate a companion `.in` or `.geo` file for a `.ou` result file, including sibling
/// input subdirectories up to three ancestor levels above the `.ou` output folder.
fn discover_companion_inputs(ou_path: &Path) -> Vec<PathBuf> {
    let mut out = vec![
        ou_path.with_extension("in"),
        ou_path.with_extension("IN"),
        ou_path.with_extension("geo"),
        ou_path.with_extension("GEO"),
    ];

    if let Some(stem) = ou_path.file_stem().and_then(|s| s.to_str()) {
        let mut anc = ou_path.parent();
        for _ in 0..3 {
            let Some(dir) = anc else {
                break;
            };
            out.push(dir.join(format!("{stem}.in")));
            out.push(dir.join(format!("{stem}.geo")));
            if let Ok(entries) = fs::read_dir(dir) {
                for entry in entries.flatten() {
                    let sub = entry.path();
                    if sub.is_dir() {
                        out.push(sub.join(format!("{stem}.in")));
                        out.push(sub.join(format!("{stem}.IN")));
                        out.push(sub.join(format!("{stem}.geo")));
                    }
                }
            }
            anc = dir.parent();
        }
    }
    out.into_iter().filter(|p| p.is_file()).collect()
}

const MAX_OU_IBLOCK_PANELS: usize = 500_000;

#[derive(Debug, Clone, Copy)]
struct OuCoeffSnapshot {
    body_coeffs: [f64; 6],
    wind_coeffs: [f64; 6],
    has_body: bool,
    has_wind: bool,
    cx_friction: f64,
    cx_sky: f64,
    is_viscous: bool,
}

impl OuCoeffSnapshot {
    fn new(is_viscous: bool) -> Self {
        Self {
            body_coeffs: [0.0; 6],
            wind_coeffs: [0.0; 6],
            has_body: false,
            has_wind: false,
            cx_friction: 0.0,
            cx_sky: 0.0,
            is_viscous,
        }
    }

    fn coeffs_finite(&self) -> bool {
        self.body_coeffs.iter().all(|v| v.is_finite())
            && self.wind_coeffs.iter().all(|v| v.is_finite())
            && self.cx_friction.is_finite()
            && self.cx_sky.is_finite()
    }
}

#[derive(Debug, Clone, Copy)]
struct NblTable1Row {
    x: f64,
    y: f64,
    z: f64,
    mx: f64,
    my: f64,
    mz: f64,
    cx: f64,
    cy: f64,
    cz: f64,
    kgss: i32,
}

#[derive(Debug, Clone, Copy)]
struct NblTable2Row {
    mx: f64,
    my: f64,
    mz: f64,
    cn: f64,
    chord: f64,
    area: f64,
    xb: f64,
    yb: f64,
    zb: f64,
    kgss: i32,
}

fn select_converged_snapshot(snapshots: &[OuCoeffSnapshot]) -> Option<OuCoeffSnapshot> {
    let base = snapshots.iter().find(|s| s.has_body && s.coeffs_finite()).copied()?;
    if snapshots.len() == 1 {
        return Some(base);
    }

    // Walk backward to select the last completed converged viscous iteration.
    for snap in snapshots.iter().rev() {
        if !snap.has_body || !snap.coeffs_finite() {
            continue;
        }
        if !snap.is_viscous {
            return Some(*snap);
        }
        let wind_ok = !snap.has_wind
            || !base.has_wind
            || (snap.wind_coeffs[0] - base.wind_coeffs[0]).abs() < 0.12;
        let lift_ok = (snap.body_coeffs[1] - base.body_coeffs[1]).abs() < 0.25;
        let drag_ok = snap.cx_friction >= 0.0
            && snap.cx_friction < 0.25
            && snap.cx_sky >= 0.0
            && snap.cx_sky < 0.25;
        if wind_ok && lift_ok && drag_ok {
            return Some(*snap);
        }
    }

    // All viscous iterations diverged: retain baseline potential coeffs + latest valid viscous drag.
    let mut fallback = base;
    for snap in snapshots.iter().rev() {
        if snap.is_viscous && snap.cx_friction.is_finite() && snap.cx_friction > 0.0 && snap.cx_friction < 0.25 {
            fallback.cx_friction = snap.cx_friction;
            if snap.cx_sky.is_finite() && snap.cx_sky >= 0.0 && snap.cx_sky < 0.25 {
                fallback.cx_sky = snap.cx_sky;
            }
            break;
        }
    }
    Some(fallback)
}

fn same_regime_condition(a: &FlightRegime, b: &FlightRegime) -> bool {
    (a.mach - b.mach).abs() < 1e-5
        && (a.alpha_deg - b.alpha_deg).abs() < 1e-5
        && (a.beta_deg - b.beta_deg).abs() < 1e-5
        && (a.ground_height - b.ground_height).abs() < 1e-4
}

/// Consolidate consecutive multi-pass `.ou` records sharing identical `(Mach, Alpha, Beta, H)`
/// (e.g., inviscid pass followed by converged viscous pass) regardless of total pass parity.
fn consolidate_regime_passes(
    raw: Vec<(RegimeSolution, Vec<OuBlock>)>,
) -> (Vec<RegimeSolution>, Vec<OuBlock>) {
    let mut out_regs: Vec<RegimeSolution> = Vec::with_capacity(raw.len());
    let mut first_blocks: Vec<OuBlock> = Vec::new();

    let mut idx = 0usize;
    while idx < raw.len() {
        let mut end = idx + 1;
        while end < raw.len() && same_regime_condition(&raw[idx].0.regime, &raw[end].0.regime) {
            end += 1;
        }

        let (base_sol, base_blks) = &raw[idx];
        let chosen = if end == idx + 1 {
            (base_sol.clone(), base_blks.clone())
        } else {
            let mut picked: Option<(RegimeSolution, Vec<OuBlock>)> = None;
            for (cand_sol, cand_blks) in raw[idx + 1..end].iter().rev() {
                let finite = cand_sol.body_coeffs.iter().all(|v| v.is_finite())
                    && cand_sol.wind_coeffs.iter().all(|v| v.is_finite());
                let converged = finite
                    && (cand_sol.wind_coeffs[0] - base_sol.wind_coeffs[0]).abs() < 0.12
                    && (cand_sol.body_coeffs[1] - base_sol.body_coeffs[1]).abs() < 0.25;
                if converged {
                    picked = Some((cand_sol.clone(), cand_blks.clone()));
                    break;
                }
            }
            if let Some(p) = picked {
                p
            } else {
                let mut inv = base_sol.clone();
                if let Some((last_visc, _)) = raw[idx + 1..end].last() {
                    if last_visc.cx_friction.is_finite()
                        && last_visc.cx_friction > 0.0
                        && last_visc.cx_friction < 0.25
                    {
                        inv.cx_friction = last_visc.cx_friction;
                    }
                    if last_visc.cx_sky.is_finite()
                        && last_visc.cx_sky > 0.0
                        && last_visc.cx_sky < 0.25
                        && inv.cx_sky == 0.0
                    {
                        inv.cx_sky = last_visc.cx_sky;
                    }
                }
                (inv, base_blks.clone())
            }
        };

        if out_regs.is_empty() {
            first_blocks = chosen.1;
        }
        out_regs.push(chosen.0);
        idx = end;
    }

    (out_regs, first_blocks)
}

#[derive(Debug, Clone)]
struct OuBlock {
    id: usize,
    kgss: i32,
    area: f64,
    pts: Vec<(Vec3, PanelFlow)>,
}

/// Parse aerodynamic regimes, `IBLOCK` panel tables, both `NBL` strip tables, `CX/CY/MZ`,
/// `CXV/CYV/MZV`, `CX_TREN`, `CXIND/GVOR`, `plV` probes, and `lnT` streamlines from a `.ou` report.
pub fn parse_legacy_ou_str(text: &str) -> Result<Vec<RegimeSolution>, String> {
    let lines: Vec<&str> = text.lines().collect();
    let mut raw_passes: Vec<(RegimeSolution, Vec<OuBlock>)> = Vec::new();
    let mut i = 0;

    while i < lines.len() {
        let line = lines[i];
        if line.contains("MACH=") && line.contains("ALPHA=") {
            let mach = extract_after(line, "MACH=").unwrap_or(0.0);
            let alpha_deg = extract_after(line, "ALPHA=").unwrap_or(0.0);
            let beta_deg = extract_after(line, "BETA=").unwrap_or(0.0);
            let ground_height = extract_after(line, "H =").unwrap_or(0.0);

            let mut snapshots: Vec<OuCoeffSnapshot> = Vec::new();
            let mut cur_snap = OuCoeffSnapshot::new(false);
            let mut solver_iters = 0usize;
            let mut solver_residual = 0.0f64;
            let mut cx_ind = 0.0;
            let mut cy_ind = 0.0;
            let mut lambda_eff = 0.0;
            let mut cx_total_prof = 0.0;
            let mut trefftz_rows: Vec<(f64, f64, f64, f64, f64)> = Vec::new();
            let mut nbl_table1: BTreeMap<usize, NblTable1Row> = BTreeMap::new();
            let mut nbl_table2: BTreeMap<usize, NblTable2Row> = BTreeMap::new();
            let mut blocks: Vec<OuBlock> = Vec::new();
            let mut probes: Vec<ProbeResult> = Vec::new();
            let mut streamline_map: BTreeMap<usize, Vec<Vec3>> = BTreeMap::new();

            let mut j = i + 1;
            while j < lines.len() {
                let l = lines[j];
                if l.contains("MACH=") && l.contains("ALPHA=") {
                    break;
                }
                if l.contains("WQZKIJ ZAHOD") {
                    if cur_snap.has_body {
                        snapshots.push(cur_snap);
                    }
                    cur_snap = OuCoeffSnapshot::new(true);
                } else if l.contains("TOCNOSTX") {
                    if let Some(res) = extract_after(l, "TOCNOSTX =").or_else(|| extract_after(l, "TOCNOSTX=")) {
                        if res.is_finite() {
                            solver_residual = res;
                        }
                    }
                    if let Some(it) = extract_after(l, "CISLO ITERACIJ =").or_else(|| extract_after(l, "CISLO ITERACIJ=")) {
                        if it.is_finite() && it >= 0.0 {
                            solver_iters = it.round() as usize;
                        }
                    }
                } else if l.contains("IBLOCK=") && l.contains("AREA=") {
                    let bid_raw = extract_after(l, "IBLOCK=").unwrap_or(1.0);
                    if !bid_raw.is_finite() || bid_raw < 0.0 {
                        return Err(format!("Invalid IBLOCK id on line {}", j + 1));
                    }
                    let bid = bid_raw.round() as usize;
                    let kgss = extract_after(l, "KGSS=").unwrap_or(1.0).round() as i32;
                    let area = extract_after(l, "AREA=").unwrap_or(0.1);
                    let isize_raw = extract_after(l, "ISIZE=").unwrap_or(0.0);
                    if !isize_raw.is_finite()
                        || isize_raw < 0.0
                        || isize_raw > MAX_OU_IBLOCK_PANELS as f64
                    {
                        return Err(format!(
                            "Invalid or oversized ISIZE ({isize_raw}) on line {} (limit {MAX_OU_IBLOCK_PANELS})",
                            j + 1
                        ));
                    }
                    let isize = isize_raw.round() as usize;
                    let prealloc = isize.min(lines.len().saturating_sub(j + 2));
                    let mut pts = Vec::with_capacity(prealloc);
                    let mut k = j + 2;
                    while k < lines.len() && pts.len() < isize {
                        let vals = split_fortran_floats(lines[k]);
                        if vals.len() >= 9 {
                            let pos = Vec3::new(vals[1], vals[2], vals[3]);
                            let pf = PanelFlow {
                                strength: 0.0,
                                velocity: Vec3::new(vals[4], vals[5], vals[6]),
                                cp: vals[7],
                                vn: vals[8],
                            };
                            pts.push((pos, pf));
                        } else {
                            break;
                        }
                        k += 1;
                    }
                    if let Some(existing) = blocks.iter_mut().find(|b| b.id == bid) {
                        existing.kgss = kgss;
                        existing.area = area;
                        existing.pts = pts;
                    } else {
                        blocks.push(OuBlock {
                            id: bid,
                            kgss,
                            area,
                            pts,
                        });
                    }
                    j = k;
                    continue;
                } else if l.contains("NBL")
                    && l.contains("CX")
                    && l.contains("CY")
                    && l.contains("CZ")
                {
                    nbl_table1.clear();
                    let mut k = j + 1;
                    while k < lines.len() {
                        let vals = split_fortran_floats(lines[k]);
                        if vals.len() >= 11 && vals[0].is_finite() && vals[0] >= 1.0 {
                            let nbl = vals[0].round() as usize;
                            nbl_table1.insert(
                                nbl,
                                NblTable1Row {
                                    x: vals[1],
                                    y: vals[2],
                                    z: vals[3],
                                    mx: vals[4],
                                    my: vals[5],
                                    mz: vals[6],
                                    cx: vals[7],
                                    cy: vals[8],
                                    cz: vals[9],
                                    kgss: vals[10].round() as i32,
                                },
                            );
                            k += 1;
                        } else {
                            break;
                        }
                    }
                    j = k;
                    continue;
                } else if l.contains("NBL")
                    && l.contains("CN")
                    && l.contains("CHORD")
                    && l.contains("AREA")
                {
                    nbl_table2.clear();
                    let mut k = j + 1;
                    while k < lines.len() {
                        let vals = split_fortran_floats(lines[k]);
                        if vals.len() >= 11 && vals[0].is_finite() && vals[0] >= 1.0 {
                            let nbl = vals[0].round() as usize;
                            nbl_table2.insert(
                                nbl,
                                NblTable2Row {
                                    mx: vals[1],
                                    my: vals[2],
                                    mz: vals[3],
                                    cn: vals[4],
                                    chord: vals[5],
                                    area: vals[6],
                                    xb: vals[7],
                                    yb: vals[8],
                                    zb: vals[9],
                                    kgss: vals[10].round() as i32,
                                },
                            );
                            k += 1;
                        } else {
                            break;
                        }
                    }
                    j = k;
                    continue;
                } else if l.contains("cxcymz:SHAR") && j + 1 < lines.len() {
                    let vals = split_fortran_floats(lines[j + 1]);
                    if vals.len() >= 6 {
                        if cur_snap.has_body {
                            snapshots.push(cur_snap);
                            cur_snap = OuCoeffSnapshot::new(cur_snap.is_viscous);
                        }
                        cur_snap.body_coeffs.copy_from_slice(&vals[..6]);
                        cur_snap.has_body = true;
                    }
                } else if l.contains("CXV") && l.contains("CYV") && j + 1 < lines.len() {
                    let vals = split_fortran_floats(lines[j + 1]);
                    if vals.len() >= 6 {
                        cur_snap.wind_coeffs.copy_from_slice(&vals[..6]);
                        cur_snap.has_wind = true;
                    }
                } else if l.contains("CX_TREN=") {
                    if let Some(v) = extract_after(l, "CX_TREN=") {
                        if v.is_finite() && v >= 0.0 {
                            cur_snap.cx_friction = v;
                        }
                    }
                    if let Some(v) = extract_after(l, "CX_SK-Y=") {
                        if v.is_finite() && v >= 0.0 {
                            cur_snap.cx_sky = v;
                        }
                    }
                } else if l.contains("RASCET INDUKTIWNOGO SOPROTIWLENIQ") {
                    trefftz_rows.clear();
                    let mut k = j + 2;
                    while k < lines.len() {
                        if lines[k].contains("CXIND=") {
                            break;
                        }
                        let vals = split_fortran_floats(lines[k]);
                        if vals.len() >= 6 {
                            trefftz_rows.push((vals[1], vals[2], vals[3], vals[4], vals[5]));
                            k += 1;
                        } else {
                            break;
                        }
                    }
                } else if l.contains("CXIND=") {
                    cx_ind = extract_after(l, "CXIND=").unwrap_or(cx_ind);
                    cy_ind = extract_after(l, "CYIND=").unwrap_or(cy_ind);
                    lambda_eff = extract_after(l, "LAMBDAEF=").unwrap_or(lambda_eff);
                    cx_total_prof = extract_after(l, "Cxind+lqmbd.prof=")
                        .unwrap_or(cx_ind + cur_snap.cx_friction + cur_snap.cx_sky);
                } else if l.contains("POLE SKOROST") {
                    let mut k = j + 1;
                    if k < lines.len() && lines[k].contains("VX") {
                        k += 1;
                    }
                    while k < lines.len() {
                        let vals = split_fortran_floats(lines[k]);
                        if vals.len() >= 13 {
                            probes.push(ProbeResult {
                                point: Vec3::new(vals[0], vals[1], vals[2]),
                                velocity: Vec3::new(vals[3], vals[4], vals[5]),
                                cp: vals[6],
                                shifted_vel: Vec3::new(vals[7], vals[8], vals[9]),
                                angles_deg: Vec3::new(vals[10], vals[11], vals[12]),
                            });
                            k += 1;
                        } else {
                            break;
                        }
                    }
                } else if l.contains("LINII TOKA") || l.contains("ISHODNOE SECENIE") {
                    let mut k = j + 2;
                    while k < lines.len() {
                        let vals = split_fortran_floats(lines[k]);
                        if vals.len() == 4 {
                            let idx = vals[0].round() as i32;
                            if idx < 0 {
                                break;
                            }
                            streamline_map
                                .entry(idx as usize)
                                .or_default()
                                .push(Vec3::new(vals[1], vals[2], vals[3]));
                            k += 1;
                        } else {
                            break;
                        }
                    }
                }
                j += 1;
            }

            if cur_snap.has_body {
                snapshots.push(cur_snap);
            }

            if let Some(chosen_snap) = select_converged_snapshot(&snapshots) {
                let mut panel_flows = Vec::new();
                for blk in &blocks {
                    for (_pos, pf) in &blk.pts {
                        panel_flows.push(*pf);
                    }
                }

                // Populate exact strip loads strictly from parsed NBL tables (never fabricate mean(-Cp)).
                let mut strip_aero = Vec::new();
                if !nbl_table1.is_empty() || !nbl_table2.is_empty() {
                    let mut nbl_ids: Vec<usize> = nbl_table1
                        .keys()
                        .chain(nbl_table2.keys())
                        .copied()
                        .collect();
                    nbl_ids.sort_unstable();
                    nbl_ids.dedup();

                    let mut trefftz_cursor = 0usize;
                    for nbl_id in nbl_ids {
                        let r1 = nbl_table1.get(&nbl_id).copied();
                        let r2 = nbl_table2.get(&nbl_id).copied();
                        let kgss = r1.map(|r| r.kgss).or_else(|| r2.map(|r| r.kgss)).unwrap_or(1);
                        let mut te_mid = r2
                            .map(|r| Vec3::new(r.xb, r.yb, r.zb))
                            .unwrap_or_default();
                        let mut gvor = 0.0;
                        let mut ind_x = 0.0;
                        let mut ind_y = 0.0;
                        if kgss == 1 && trefftz_cursor < trefftz_rows.len() {
                            let (zkt, ykt, gv, ix, iy) = trefftz_rows[trefftz_cursor];
                            trefftz_cursor += 1;
                            if r2.is_none() {
                                te_mid = Vec3::new(0.0, ykt, zkt);
                            }
                            gvor = gv;
                            ind_x = ix;
                            ind_y = iy;
                        }
                        let force_xyz = r1
                            .map(|r| Vec3::new(r.x, r.y, r.z))
                            .unwrap_or_default();
                        let moment_cg = r1
                            .map(|r| Vec3::new(r.mx, r.my, r.mz))
                            .unwrap_or_default();
                        let moment_local = r2
                            .map(|r| Vec3::new(r.mx, r.my, r.mz))
                            .unwrap_or(moment_cg);
                        let cx_v = r1.map(|r| r.cx).unwrap_or(0.0);
                        let cy_v = r1.map(|r| r.cy).unwrap_or(0.0);
                        let cz_v = r1.map(|r| r.cz).unwrap_or(0.0);
                        let area_v = r2.map(|r| r.area).unwrap_or(0.0);
                        let nbl_cn_v = r2.map(|r| r.cn).unwrap_or_else(|| force_xyz.norm());
                        let cn_dimless = if r1.is_some() {
                            (cx_v * cx_v + cy_v * cy_v + cz_v * cz_v).sqrt()
                        } else if area_v > 1.0e-12 {
                            nbl_cn_v / area_v
                        } else {
                            nbl_cn_v
                        };
                        strip_aero.push(StripAero {
                            strip_id: nbl_id,
                            kgss,
                            area: area_v,
                            chord: r2.map(|r| r.chord).unwrap_or(0.0),
                            te_mid,
                            ref_pt: te_mid,
                            force_xyz,
                            moment_cg,
                            moment_local,
                            cx: cx_v,
                            cy: cy_v,
                            cz: cz_v,
                            mx: moment_cg.x,
                            my: moment_cg.y,
                            mz: moment_cg.z,
                            cn: cn_dimless,
                            nbl_cn: nbl_cn_v,
                            gvor,
                            ind_x,
                            ind_y,
                        });
                    }
                }

                let streamline_results = if streamline_map.is_empty() {
                    Vec::new()
                } else {
                    vec![StreamlineBandResult {
                        lines: streamline_map.into_values().collect(),
                    }]
                };

                let sol = RegimeSolution {
                    regime: FlightRegime {
                        mach,
                        alpha_deg,
                        beta_deg,
                        ground_height,
                        w1: 0.5,
                        w2: 0.5,
                        v8: 1.0,
                        reynolds_millions: 0.0,
                        probes: probes.iter().map(|p| p.point).collect(),
                        streamline_bands: Vec::new(),
                    },
                    solver_iters,
                    solver_residual,
                    panel_flows,
                    strip_aero,
                    body_coeffs: chosen_snap.body_coeffs,
                    wind_coeffs: chosen_snap.wind_coeffs,
                    cx_friction: chosen_snap.cx_friction,
                    cx_sky: chosen_snap.cx_sky,
                    cx_ind,
                    cy_ind,
                    lambda_eff,
                    cx_total_prof,
                    probe_results: probes,
                    streamline_results,
                    pel_wake_text: None,
                    inviscid_pass: None,
                    viscous_history: Vec::new(),
                };
                raw_passes.push((sol, blocks));
            }
            i = j;
        } else {
            i += 1;
        }
    }

    if raw_passes.is_empty() {
        return Err("No solved flight regimes found in .ou report".into());
    }

    let (regimes, first_blocks) = consolidate_regime_passes(raw_passes);
    LAST_PARSED_OU_BLOCKS.with(|cell| {
        *cell.borrow_mut() = first_blocks;
    });
    Ok(regimes)
}

thread_local! {
    static LAST_PARSED_OU_BLOCKS: std::cell::RefCell<Vec<OuBlock>> = const { std::cell::RefCell::new(Vec::new()) };
}

fn synthesize_mesh_from_ou(_reg0: &RegimeSolution) -> (AircraftMesh, Vec<ElementInfo>) {
    let blocks = LAST_PARSED_OU_BLOCKS.with(|c| c.borrow().clone());
    let mut panels = Vec::new();
    let mut strips = Vec::new();

    for (s_idx, blk) in blocks.iter().enumerate() {
        let panel_start = panels.len();
        let dz = if s_idx + 1 < blocks.len() {
            let z0 = blk.pts.first().map(|p| p.0.z).unwrap_or(0.0);
            let z1 = blocks[s_idx + 1].pts.first().map(|p| p.0.z).unwrap_or(z0 + 0.1);
            ((z1 - z0).abs() * 0.48).clamp(0.02, 0.5)
        } else {
            0.08
        };

        let n_pts = blk.pts.len();
        let half = n_pts / 2;
        for (local_i, (pt, _pf)) in blk.pts.iter().enumerate() {
            let is_lower = blk.kgss == 1 && half >= 2 && local_i >= half;
            let (seg_start, seg_end) = if blk.kgss == 1 && half >= 2 {
                if is_lower {
                    (half, n_pts)
                } else {
                    (0, half)
                }
            } else {
                (0, n_pts)
            };

            let prev_pt = if local_i > seg_start {
                Some(blk.pts[local_i - 1].0)
            } else {
                None
            };
            let next_pt = if local_i + 1 < seg_end {
                Some(blk.pts[local_i + 1].0)
            } else {
                None
            };

            let (p_fore, p_aft) = match (prev_pt, next_pt) {
                (Some(pr), Some(nx)) => (
                    Vec3::new(0.5 * (pr.x + pt.x), 0.5 * (pr.y + pt.y), pt.z),
                    Vec3::new(0.5 * (pt.x + nx.x), 0.5 * (pt.y + nx.y), pt.z),
                ),
                (None, Some(nx)) => {
                    let mid = Vec3::new(0.5 * (pt.x + nx.x), 0.5 * (pt.y + nx.y), pt.z);
                    let fore = Vec3::new(2.0 * pt.x - mid.x, 2.0 * pt.y - mid.y, pt.z);
                    (fore, mid)
                }
                (Some(pr), None) => {
                    let mid = Vec3::new(0.5 * (pr.x + pt.x), 0.5 * (pr.y + pt.y), pt.z);
                    let aft = Vec3::new(2.0 * pt.x - mid.x, 2.0 * pt.y - mid.y, pt.z);
                    (mid, aft)
                }
                (None, None) => (
                    Vec3::new(pt.x - 0.04, pt.y, pt.z),
                    Vec3::new(pt.x + 0.04, pt.y, pt.z),
                ),
            };

            let mut corners = [
                Vec3::new(p_fore.x, p_fore.y, pt.z - dz),
                Vec3::new(p_fore.x, p_fore.y, pt.z + dz),
                Vec3::new(p_aft.x, p_aft.y, pt.z - dz),
                Vec3::new(p_aft.x, p_aft.y, pt.z + dz),
            ];
            if is_lower {
                corners.swap(0, 1);
                corners.swap(2, 3);
            }
            let m = quad_metrics(&corners);
            panels.push(Panel {
                corners,
                centroid: m.centroid,
                normal: m.normal,
                area: m.area,
                chord_len: p_aft.sub(p_fore).norm().max(1.0e-4),
                span_len: 2.0 * dz,
                strip_idx: s_idx,
                local_idx: local_i,
                is_lower_surface: is_lower,
            });
        }

        let panel_count = panels.len() - panel_start;
        let te_mid = blk
            .pts
            .last()
            .map(|p| p.0)
            .unwrap_or_else(|| Vec3::new(0.0, 0.0, s_idx as f64 * 0.2));
        let le_mid = blk.pts.first().map(|p| p.0).unwrap_or(te_mid);
        let elem_id = if blk.kgss == 3 { 2 } else { 1 };
        strips.push(Strip {
            id: blk.id,
            element_id: elem_id,
            kind: if blk.kgss == 3 {
                StripKind::NonLifting
            } else {
                StripKind::LiftingClosed
            },
            kgss: blk.kgss,
            wake_panel_count: 0,
            panel_start,
            panel_count,
            strip_area: blk.area,
            chord: 1.0,
            le_mid,
            te_mid,
            nbl_ref_pt: te_mid,
            local_moment_origin: le_mid,
            span_width: 2.0 * dz,
            is_mirrored: false,
            fin: 0,
            ibo: 0,
            carry_through_quads: None,
        });
    }

    let mesh = AircraftMesh {
        panels,
        strips,
        wake_panels: Vec::new(),
        wake_filaments: Vec::new(),
        strip_wake_links: Vec::new(),
        carry_through_wake_links: Vec::new(),
        ref_dims: RefDims::default(),
        symmetry: 1,
        angle_report_offset: Vec3::default(),
        wake_aux_vec: Vec3::default(),
        jets: Vec::new(),
    };
    let elements = collect_elements(None, &mesh);
    (mesh, elements)
}

/// Decode UTF-8 text as-is, or gracefully decode legacy Windows-1251 Cyrillic files
/// so Russian/Ukrainian element names and titles never produce replacement garbage.
pub fn decode_text_smart(bytes: &[u8]) -> String {
    if let Ok(s) = std::str::from_utf8(bytes) {
        return s.to_owned();
    }
    let mut out = String::with_capacity(bytes.len());
    for &b in bytes {
        let ch = match b {
            0x00..=0x7F => b as char,
            0xA8 => '\u{0401}',
            0xB8 => '\u{0451}',
            0xAA => '\u{0404}',
            0xBA => '\u{0454}',
            0xAF => '\u{0407}',
            0xBF => '\u{0457}',
            0xB2 => '\u{0406}',
            0xB3 => '\u{0456}',
            0xA5 => '\u{0490}',
            0xB4 => '\u{0491}',
            0xB9 => '\u{2116}',
            0xC0..=0xFF => char::from_u32(0x0410 + ((b - 0xC0) as u32)).unwrap_or('?'),
            _ => ' ',
        };
        out.push(ch);
    }
    out
}

/// Split Fortran numeric tokens (handling `-.123` and concatenated `0.123E-02-0.456`).
pub fn split_fortran_floats(line: &str) -> Vec<f64> {
    let mut out = Vec::new();
    let bytes = line.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() {
            break;
        }
        let start = i;
        if bytes[i] == b'+' || bytes[i] == b'-' {
            i += 1;
        }
        while i < bytes.len() && !bytes[i].is_ascii_whitespace() {
            let b = bytes[i];
            if (b == b'+' || b == b'-') && i > start {
                let prev = bytes[i - 1];
                if prev != b'E' && prev != b'e' && prev != b'D' && prev != b'd' {
                    break;
                }
            }
            i += 1;
        }
        let tok = line[start..i].replace(['D', 'd'], "E");
        if let Ok(v) = tok.parse::<f64>() {
            out.push(v);
        }
    }
    out
}

fn extract_after(line: &str, key: &str) -> Option<f64> {
    let idx = line.find(key)?;
    split_fortran_floats(&line[idx + key.len()..])
        .into_iter()
        .next()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_geo_3col_and_4col_scalar_dat_work() {
        let geo4 = "\
Scalar Colored Wing
     4     1     1
     0.00000      0.00000      0.00000     -0.80000
     0.00000      0.00000      1.00000     -0.60000
     1.00000      0.00000      1.00000      0.20000
     1.00000      0.00000      0.00000      0.00000
  1 # Wing
     1
     4     1     2     3     4
";
        let doc = parse_geo_str(geo4, Path::new("colored.dat")).expect("valid 4-col .dat");
        assert_eq!(doc.mesh.panels.len(), 1);
        assert!(doc.has_geo_scalars());
        let vals = doc.evaluate_panel_scalars(0, ScalarField::CustomGeoScalar);
        assert!((vals[0] - (-0.30)).abs() < 1e-5);
    }

    #[test]
    fn parse_3do_primitives_and_transform3d_work() {
        let s3do = "\
<Polyline 3D>
WakeLine
3
0.0 0.0 0.0
1.0 0.1 0.2
2.0 0.2 0.4
<Polygon 3D>
Patch
4
0.0 0.0 0.0
0.0 0.0 1.0
1.0 0.0 1.0
1.0 0.0 0.0
";
        let doc = parse_3do_str(s3do, Path::new("prim.3do")).expect("valid .3do");
        assert_eq!(doc.polylines.len(), 1);
        assert_eq!(doc.mesh.panels.len(), 1);

        let tf = Transform3D {
            translate: [1.0, 2.0, -3.0],
            mirror_xy: true,
            ..Transform3D::default()
        };
        let p = tf.apply_point(Vec3::new(0.5, 0.0, 2.0));
        assert!((p.x - 1.5).abs() < 1e-6 && (p.z - (-5.0)).abs() < 1e-6);
    }

    #[test]
    fn parse_ou_extracts_regimes_coeffs_and_iblock_panels() {
        let ou = "\
Test OU
 MACH=  0.200000  ALPHA=  5.000000  BETA=  0.000000  H =     0.000000
 SHAR= 3.000      BHAR= 1.000      RAZMAH= 6.000
 IBLOCK=  1 KGSS=  1  AREA= 0.450000      ISIZE=   2
 I         X          Y          Z          U          V          W          CP          VN
    1 0.1000     0.0200     0.2250       1.20000   0.10000   0.00000  -0.45000 0.10000E-05
    2 0.8000    -.0200      0.2250       0.95000  -0.05000   0.00000   0.10000 0.10000E-05
   CX        CY          CZ            MX         MY         MZ
cxcymz:SHAR      3.0000
 -0.11986E-01 0.40215     0.00000     0.00000    0.00000   -0.52212E-02
   CXV       CYV         CZV           MXV        MYV        MZV
  0.23106E-01 0.40166     0.00000     0.00000    0.00000   -0.52212E-02
   CX_TREN=  0.00365       CX_SK-Y=  0.00555
 CXIND= 0.00916   CYIND= 0.40915 LAMBDAEF= 5.81926
";
        let regs = parse_legacy_ou_str(ou).expect("valid .ou");
        assert_eq!(regs.len(), 1);
        assert!((regs[0].body_coeffs[1] - 0.40215).abs() < 1e-6);
        assert!((regs[0].cx_friction - 0.00365).abs() < 1e-6);
        assert_eq!(regs[0].panel_flows.len(), 2);
        assert!((regs[0].panel_flows[0].cp - (-0.45)).abs() < 1e-6);
        assert!(
            regs[0].strip_aero.is_empty(),
            "without NBL tables, parser must not fabricate mean(-Cp) strip loads"
        );
    }

    #[test]
    fn parse_ou_selects_last_converged_viscous_iteration_and_parses_nbl_tables() {
        let ou = "\
Viscous Multi-Pass Test
 MACH=  0.300000  ALPHA= -5.000000  BETA=  0.000000  H =     0.000000
 NBL     X         Y           Z         MX         MY         MZ         CX          CY          CZ    KGSS
   1 0.1087E-02 -.8704E-01  0.0000E+00 0.2176E-02 -.2719E-04 -.1216E-01 0.2417E-02 -.1934      0.0000E+00  1
 NBL       MX         MY     MZ         CN         CHORD       AREA      XB       YB         ZB        KGSS
    1  0.0000E+00  0.0000E+00 -.1216E-01 0.8705E-01  1.000     0.4500      1.000      0.000     0.2250      1
   CX        CY          CZ            MX         MY         MZ
 cxcymz:SHAR      4.5000
  0.35947E-02-0.16478     0.00000     0.36661E-01-0.10894E-02-0.33923E-01
   CXV       CYV         CZV           MXV        MYV        MZV
  0.17941E-01-0.16384     0.00000     0.36426E-01-0.42802E-02-0.33923E-01
   CX_TREN=  0.0000        CX_SK-Y=  0.0000

   WQZKIJ ZAHOD NOMER 1
   CX        CY          CZ            MX         MY         MZ
 cxcymz:SHAR      4.5000
  0.38910E-02-0.16159     0.00000     0.35965E-01-0.11558E-02-0.34602E-01
   CXV       CYV         CZV           MXV        MYV        MZV
  0.17958E-01-0.16063     0.00000     0.35727E-01-0.42857E-02-0.34602E-01
   CX_TREN= 0.46291E-02    CX_SK-Y= 0.38200E-02

   WQZKIJ ZAHOD NOMER 2
   CX        CY          CZ            MX         MY         MZ
 cxcymz:SHAR      4.5000
  0.38930E-02-0.16174     0.00000     0.36000E-01-0.11565E-02-0.34537E-01
   CXV       CYV         CZV           MXV        MYV        MZV
  0.17974E-01-0.16079     0.00000     0.35762E-01-0.42894E-02-0.34537E-01
   CX_TREN= 0.46326E-02    CX_SK-Y= 0.38030E-02
";
        let regs = parse_legacy_ou_str(ou).expect("valid multi-iter .ou");
        assert_eq!(regs.len(), 1);
        let r = &regs[0];
        assert!((r.body_coeffs[0] - 0.38930e-2).abs() < 1e-8);
        assert!((r.body_coeffs[1] - (-0.16174)).abs() < 1e-6);
        assert!((r.wind_coeffs[0] - 0.17974e-1).abs() < 1e-7);
        assert!((r.cx_friction - 0.46326e-2).abs() < 1e-8);
        assert!((r.cx_sky - 0.38030e-2).abs() < 1e-8);
        assert_eq!(r.strip_aero.len(), 1);
        assert!((r.strip_aero[0].cy - (-0.1934)).abs() < 1e-6);
        assert!((r.strip_aero[0].nbl_cn - 0.08705).abs() < 1e-6);
        assert!((r.strip_aero[0].cn - 0.19365).abs() < 1e-3);
        assert!((r.strip_aero[0].mz - (-0.01216)).abs() < 1e-6);
        assert!((r.strip_aero[0].chord - 1.0).abs() < 1e-6);
        assert!((r.strip_aero[0].area - 0.45).abs() < 1e-6);
        assert!((r.strip_aero[0].te_mid.z - 0.225).abs() < 1e-6);
        assert!((r.strip_aero[0].ref_pt.z - 0.225).abs() < 1e-6);
    }

    #[test]
    fn native_ou_export_round_trips_nbl_tables_and_viscous_passes() {
        use pansym98::output::report::format_ou_report;
        use pansym98::solver::{solve_all_regimes_with_options, SolveOptions};

        let mut doc = StudioDocument::from_in_str(crate::app::DEFAULT_DEMO_DECK, None)
            .expect("parse demo deck");
        let inp = doc.parsed_input.clone().expect("parsed input");
        doc.regimes = solve_all_regimes_with_options(&inp, &doc.mesh, SolveOptions::default())
            .expect("solve demo");
        let ou_text = format_ou_report(&inp, &doc.mesh, &doc.regimes);

        assert!(ou_text.contains("NBLOCK    NBLKS    NBLKL    KGSS    KGSL"));
        assert!(ou_text.contains("re{enie"));
        assert!(ou_text.contains("NBL     X"));
        assert!(ou_text.contains("CHORD       AREA      XB"));
        assert!(ou_text.contains("SUMMARNYE HARAKTERISTIKI"));
        assert!(ou_text.contains("WQZKIJ ZAHOD NOMER"));

        let parsed = parse_legacy_ou_str(&ou_text).expect("round-trip parse .ou");
        assert_eq!(parsed.len(), doc.regimes.len());
        let orig0 = &doc.regimes[3];
        let back0 = &parsed[3];
        assert_eq!(back0.strip_aero.len(), orig0.strip_aero.len());
        assert!(!back0.strip_aero.is_empty());
        for (a, b) in orig0.strip_aero.iter().zip(back0.strip_aero.iter()) {
            assert_eq!(a.strip_id, b.strip_id);
            assert_eq!(a.kgss, b.kgss);
            assert!((a.chord - b.chord).abs() < 1e-3);
            assert!((a.area - b.area).abs() < 1e-3);
            assert!((a.cy - b.cy).abs() < 2e-3);
            assert!((a.nbl_cn - b.nbl_cn).abs() < 2e-3);
            assert!((a.force_xyz.y - b.force_xyz.y).abs() < 2e-3);
            assert!((a.moment_local.z - b.moment_local.z).abs() < 2e-3);
            assert!((a.ref_pt.z - b.ref_pt.z).abs() < 1e-3);
        }
    }

    #[test]
    fn parsers_reject_oversized_counts_and_invalid_geo_indices_with_line_numbers() {
        let huge_isize = "\
Bad OU
 MACH=  0.200000  ALPHA=  5.000000  BETA=  0.000000  H = 0.0
 IBLOCK= 1 KGSS= 1 AREA= 0.5 ISIZE= 999999999
";
        assert!(parse_legacy_ou_str(huge_isize).is_err());

        let bad_geo_idx = "\
Corrupt GEO
     4     1     1
     0.0 0.0 0.0
     0.0 0.0 1.0
     1.0 0.0 1.0
     1.0 0.0 0.0
  1 # Wing
     1
     4     1     2     99     4
";
        let err = parse_geo_str(bad_geo_idx, Path::new("bad.geo")).unwrap_err();
        assert!(
            err.contains("line 9") && err.contains("99"),
            "expected line number & bad vertex index in error: {err}"
        );
    }

    #[test]
    fn spatial_filter_respects_signed_z_and_world_transform() {
        let mut p_port = Panel {
            corners: [
                Vec3::new(0.0, 0.0, -2.0),
                Vec3::new(0.0, 0.0, -1.0),
                Vec3::new(1.0, 0.0, -2.0),
                Vec3::new(1.0, 0.0, -1.0),
            ],
            centroid: Vec3::new(0.5, 0.0, -1.5),
            normal: Vec3::new(0.0, 1.0, 0.0),
            area: 1.0,
            chord_len: 1.0,
            span_len: 1.0,
            strip_idx: 0,
            local_idx: 0,
            is_lower_surface: false,
        };
        let p_stbd = Panel {
            centroid: Vec3::new(0.5, 0.0, 1.5),
            ..p_port
        };

        let filter_port = SpatialFilter {
            enabled: true,
            x_min: -10.0,
            x_max: 10.0,
            z_min: -2.0,
            z_max: -1.0,
            side: SurfaceSideFilter::All,
        };
        let id = Transform3D::default();
        assert!(filter_port.accepts_panel_in_world(&p_port, &id, false));
        assert!(!filter_port.accepts_panel_in_world(&p_stbd, &id, false));
        // On a half-model mirrored to -Z, the mirrored copy of starboard (+1.5 -> -1.5) is accepted!
        assert!(filter_port.accepts_panel_in_world(&p_stbd, &id, true));

        // Translated model: centroid at z = +0.5 shifted by -2.0 -> displayed z = -1.5
        p_port.centroid = Vec3::new(0.5, 0.0, 0.5);
        let shifted = Transform3D {
            translate: [0.0, 0.0, -2.0],
            ..Transform3D::default()
        };
        assert!(filter_port.accepts_panel_in_world(&p_port, &shifted, false));
    }
}
