//! Aerodynamic scalar colormaps, interactive `BORDER` table editor, `.CFG` parser/writer,
//! and grayscale print mode.
//!
//! Includes classic 27/25/16-band `.CFG` palettes (`RED_BLUE.CFG`, `REDBLUE1.CFG`,
//! `BR_01.CFG`, `VISUAL.CFG`) alongside modern scientific colormaps (`Coolwarm`, `Turbo`,
//! `Viridis`), discrete stepped `BORDER` bands, and monotonic grayscale print mode.

use std::fmt::Write as _;

/// Built-in and custom colormap presets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PaletteKind {
    /// Original 27-level `RED_BLUE.CFG` / `BR_02.CFG` (`-2..+2`, blue suction -> white 0 -> red pressure).
    ClassicRedBlue,
    /// Original 27-level `REDBLUE1.CFG` (`-6..+1`, high-suction leading-edge peak scale).
    ClassicRedBlueSuction,
    /// Original 16-level `BR_01.CFG` (`-1..+1`, symmetric cyan-blue / white / yellow-red).
    ClassicBr01,
    /// Original 25-level `VISUAL.CFG` (`-2..+2`, dark maroon -> red -> yellow -> cream).
    ClassicVisual,
    /// Smooth scientific diverging blue–white–red colormap.
    Coolwarm,
    /// High-contrast rainbow `Turbo` colormap.
    Turbo,
    /// Perceptually uniform `Viridis` colormap.
    Viridis,
    /// User-imported or interactively edited `.CFG` `BORDER` table.
    CustomCfg,
}

impl PaletteKind {
    pub const ALL_BUILTINS: [PaletteKind; 7] = [
        PaletteKind::ClassicRedBlue,
        PaletteKind::ClassicRedBlueSuction,
        PaletteKind::ClassicBr01,
        PaletteKind::ClassicVisual,
        PaletteKind::Coolwarm,
        PaletteKind::Turbo,
        PaletteKind::Viridis,
    ];

    pub fn label(self) -> &'static str {
        match self {
            PaletteKind::ClassicRedBlue => "Classic Red-Blue (RED_BLUE.CFG)",
            PaletteKind::ClassicRedBlueSuction => "High Suction -6..+1 (REDBLUE1.CFG)",
            PaletteKind::ClassicBr01 => "Classic 16-Band (BR_01.CFG)",
            PaletteKind::ClassicVisual => "Classic Thermal (VISUAL.CFG)",
            PaletteKind::Coolwarm => "Coolwarm (Diverging)",
            PaletteKind::Turbo => "Turbo (Rainbow)",
            PaletteKind::Viridis => "Viridis (Perceptual)",
            PaletteKind::CustomCfg => "Custom / Edited (.CFG)",
        }
    }

    /// Native physical `BORDER` threshold range `(min, max)` for built-in `.CFG` presets.
    pub fn native_range(self) -> Option<(f32, f32)> {
        match self {
            PaletteKind::ClassicRedBlue => Some((-2.0, 2.0)),
            PaletteKind::ClassicRedBlueSuction => Some((-6.0, 1.0)),
            PaletteKind::ClassicBr01 => Some((-1.0, 1.0)),
            PaletteKind::ClassicVisual => Some((-2.0, 2.0)),
            PaletteKind::Coolwarm
            | PaletteKind::Turbo
            | PaletteKind::Viridis
            | PaletteKind::CustomCfg => None,
        }
    }
}

/// One threshold/color control point `(value, [r, g, b])`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ColorStop {
    pub value: f32,
    pub rgb: [u8; 3],
}

/// Active colormap configuration controlling scalar-to-RGB mapping.
#[derive(Debug, Clone)]
pub struct ColormapConfig {
    pub kind: PaletteKind,
    pub min_val: f32,
    pub max_val: f32,
    pub auto_range: bool,
    pub stepped: bool,
    pub invert: bool,
    /// Grayscale B&W mode for printed engineering reports.
    pub grayscale: bool,
    pub show_isolines: bool,
    pub isoline_count: u32,
    pub custom_stops: Vec<ColorStop>,
    pub custom_name: String,
}

impl Default for ColormapConfig {
    fn default() -> Self {
        Self {
            kind: PaletteKind::ClassicRedBlue,
            min_val: -2.0,
            max_val: 2.0,
            auto_range: false,
            stepped: false,
            invert: false,
            grayscale: false,
            show_isolines: false,
            isoline_count: 16,
            custom_stops: Vec::new(),
            custom_name: String::new(),
        }
    }
}

/// Built-in 27-stop `RED_BLUE.CFG` diverging pressure palette (`-2.0 .. +2.0`).
const RED_BLUE_STOPS: [ColorStop; 27] = [
    ColorStop { value: -2.0, rgb: [0x00, 0x00, 0x55] },
    ColorStop { value: -1.5, rgb: [0x00, 0x00, 0xaa] },
    ColorStop { value: -1.0, rgb: [0x00, 0x00, 0xff] },
    ColorStop { value: -0.9, rgb: [0x00, 0x20, 0xff] },
    ColorStop { value: -0.8, rgb: [0x00, 0x40, 0xff] },
    ColorStop { value: -0.7, rgb: [0x00, 0x60, 0xff] },
    ColorStop { value: -0.6, rgb: [0x00, 0x80, 0xff] },
    ColorStop { value: -0.5, rgb: [0x00, 0xa0, 0xff] },
    ColorStop { value: -0.4, rgb: [0x00, 0xb0, 0xff] },
    ColorStop { value: -0.3, rgb: [0x00, 0xc0, 0xff] },
    ColorStop { value: -0.2, rgb: [0x00, 0xd0, 0xff] },
    ColorStop { value: -0.1, rgb: [0x00, 0xe0, 0xff] },
    ColorStop { value: -0.05, rgb: [0x00, 0xf0, 0xff] },
    ColorStop { value: 0.0, rgb: [0xff, 0xff, 0xff] },
    ColorStop { value: 0.05, rgb: [0xff, 0xff, 0x00] },
    ColorStop { value: 0.1, rgb: [0xff, 0xe0, 0x00] },
    ColorStop { value: 0.2, rgb: [0xff, 0xd0, 0x00] },
    ColorStop { value: 0.3, rgb: [0xff, 0xc0, 0x00] },
    ColorStop { value: 0.4, rgb: [0xff, 0xb0, 0x00] },
    ColorStop { value: 0.5, rgb: [0xff, 0xa0, 0x00] },
    ColorStop { value: 0.6, rgb: [0xff, 0x90, 0x00] },
    ColorStop { value: 0.7, rgb: [0xff, 0x80, 0x00] },
    ColorStop { value: 0.8, rgb: [0xff, 0x70, 0x00] },
    ColorStop { value: 0.9, rgb: [0xff, 0x60, 0x00] },
    ColorStop { value: 1.0, rgb: [0xff, 0x40, 0x00] },
    ColorStop { value: 1.5, rgb: [0xff, 0x20, 0x00] },
    ColorStop { value: 2.0, rgb: [0xff, 0x00, 0x00] },
];

/// Built-in 27-stop `REDBLUE1.CFG` high-suction palette (`-6.0 .. +1.0`).
const REDBLUE1_STOPS: [ColorStop; 27] = [
    ColorStop { value: -6.0, rgb: [0xff, 0x00, 0x00] },
    ColorStop { value: -4.0, rgb: [0xff, 0x20, 0x00] },
    ColorStop { value: -2.5, rgb: [0xff, 0x40, 0x00] },
    ColorStop { value: -1.5, rgb: [0xff, 0x60, 0x00] },
    ColorStop { value: -1.0, rgb: [0xff, 0x70, 0x00] },
    ColorStop { value: -0.9, rgb: [0xff, 0x80, 0x00] },
    ColorStop { value: -0.8, rgb: [0xff, 0x90, 0x00] },
    ColorStop { value: -0.7, rgb: [0xff, 0xa0, 0x00] },
    ColorStop { value: -0.6, rgb: [0xff, 0xb0, 0x00] },
    ColorStop { value: -0.5, rgb: [0xff, 0xc0, 0x00] },
    ColorStop { value: -0.4, rgb: [0xff, 0xd0, 0x00] },
    ColorStop { value: -0.3, rgb: [0xff, 0xe0, 0x00] },
    ColorStop { value: -0.2, rgb: [0xff, 0xff, 0x00] },
    ColorStop { value: -0.1, rgb: [0xff, 0xff, 0xff] },
    ColorStop { value: -0.05, rgb: [0x00, 0xf0, 0xff] },
    ColorStop { value: 0.0, rgb: [0x00, 0xe0, 0xff] },
    ColorStop { value: 0.05, rgb: [0x00, 0xd0, 0xff] },
    ColorStop { value: 0.1, rgb: [0x00, 0xc0, 0xff] },
    ColorStop { value: 0.2, rgb: [0x00, 0xb0, 0xff] },
    ColorStop { value: 0.3, rgb: [0x00, 0xa0, 0xff] },
    ColorStop { value: 0.4, rgb: [0x00, 0x80, 0xff] },
    ColorStop { value: 0.5, rgb: [0x00, 0x60, 0xff] },
    ColorStop { value: 0.6, rgb: [0x00, 0x40, 0xff] },
    ColorStop { value: 0.7, rgb: [0x00, 0x20, 0xff] },
    ColorStop { value: 0.8, rgb: [0x00, 0x00, 0xff] },
    ColorStop { value: 0.9, rgb: [0x00, 0x00, 0xaa] },
    ColorStop { value: 1.0, rgb: [0x00, 0x00, 0x55] },
];

/// Built-in 16-stop `BR_01.CFG` symmetric palette (`-1.0 .. +1.0`).
const BR_01_STOPS: [ColorStop; 16] = [
    ColorStop { value: -1.0, rgb: [0x00, 0x27, 0xff] },
    ColorStop { value: -0.8, rgb: [0x00, 0x4b, 0xff] },
    ColorStop { value: -0.6, rgb: [0x00, 0x6f, 0xff] },
    ColorStop { value: -0.4, rgb: [0x00, 0x93, 0xff] },
    ColorStop { value: -0.2, rgb: [0x00, 0xb7, 0xff] },
    ColorStop { value: -0.1, rgb: [0x00, 0xdb, 0xff] },
    ColorStop { value: -0.05, rgb: [0x00, 0xff, 0xff] },
    ColorStop { value: 0.0, rgb: [0xff, 0xff, 0xff] },
    ColorStop { value: 0.05, rgb: [0xff, 0xff, 0x00] },
    ColorStop { value: 0.1, rgb: [0xff, 0xd8, 0x00] },
    ColorStop { value: 0.2, rgb: [0xff, 0xb4, 0x00] },
    ColorStop { value: 0.3, rgb: [0xff, 0x90, 0x00] },
    ColorStop { value: 0.4, rgb: [0xff, 0x6c, 0x00] },
    ColorStop { value: 0.6, rgb: [0xff, 0x48, 0x00] },
    ColorStop { value: 0.8, rgb: [0xff, 0x24, 0x00] },
    ColorStop { value: 1.0, rgb: [0xff, 0x00, 0x00] },
];

/// Built-in 25-stop `VISUAL.CFG` thermal palette (`0x00BBGGRR` -> `[R, G, B]`).
const VISUAL_CFG_STOPS: [ColorStop; 25] = [
    ColorStop { value: -2.0, rgb: [0x10, 0x00, 0x00] },
    ColorStop { value: -1.5, rgb: [0x20, 0x00, 0x00] },
    ColorStop { value: -1.0, rgb: [0x30, 0x00, 0x00] },
    ColorStop { value: -0.9, rgb: [0x40, 0x00, 0x00] },
    ColorStop { value: -0.8, rgb: [0x50, 0x00, 0x00] },
    ColorStop { value: -0.7, rgb: [0x60, 0x00, 0x00] },
    ColorStop { value: -0.6, rgb: [0x70, 0x00, 0x00] },
    ColorStop { value: -0.5, rgb: [0x80, 0x00, 0x00] },
    ColorStop { value: -0.4, rgb: [0x90, 0x00, 0x00] },
    ColorStop { value: -0.3, rgb: [0xa0, 0x00, 0x00] },
    ColorStop { value: -0.2, rgb: [0xb0, 0x00, 0x00] },
    ColorStop { value: -0.1, rgb: [0xc0, 0x00, 0x00] },
    ColorStop { value: 0.0, rgb: [0xd0, 0x00, 0x00] },
    ColorStop { value: 0.1, rgb: [0xe0, 0x00, 0x00] },
    ColorStop { value: 0.2, rgb: [0xf0, 0x00, 0x00] },
    ColorStop { value: 0.3, rgb: [0xff, 0x20, 0x00] },
    ColorStop { value: 0.4, rgb: [0xff, 0x40, 0x00] },
    ColorStop { value: 0.5, rgb: [0xff, 0x60, 0x00] },
    ColorStop { value: 0.6, rgb: [0xff, 0x80, 0x00] },
    ColorStop { value: 0.7, rgb: [0xff, 0xa0, 0x00] },
    ColorStop { value: 0.8, rgb: [0xff, 0xc0, 0x00] },
    ColorStop { value: 0.9, rgb: [0xff, 0xe0, 0x00] },
    ColorStop { value: 1.0, rgb: [0xff, 0xff, 0x00] },
    ColorStop { value: 1.5, rgb: [0xff, 0xff, 0x60] },
    ColorStop { value: 2.0, rgb: [0xff, 0xff, 0xd0] },
];

const COOLWARM_STOPS: [[u8; 3]; 9] = [
    [59, 76, 192],
    [98, 130, 234],
    [141, 176, 254],
    [184, 208, 249],
    [221, 221, 221],
    [245, 196, 173],
    [244, 154, 123],
    [222, 96, 77],
    [180, 4, 38],
];

const TURBO_STOPS: [[u8; 3]; 9] = [
    [48, 18, 59],
    [70, 107, 227],
    [40, 188, 235],
    [50, 242, 152],
    [164, 252, 60],
    [238, 207, 58],
    [251, 126, 33],
    [208, 47, 5],
    [122, 4, 3],
];

const VIRIDIS_STOPS: [[u8; 3]; 9] = [
    [68, 1, 84],
    [71, 44, 122],
    [59, 81, 139],
    [44, 113, 142],
    [33, 144, 141],
    [39, 173, 129],
    [92, 200, 99],
    [170, 220, 50],
    [253, 231, 37],
];

/// Parse a `.CFG` palette file (`BORDER N` + `<val> 0x00BBGGRR` rows).
pub fn parse_visual_cfg_str(text: &str) -> Result<Vec<ColorStop>, String> {
    let mut stops = Vec::new();
    for raw_line in text.lines() {
        let line = raw_line.trim();
        if line.is_empty()
            || line.starts_with('#')
            || line.starts_with(';')
            || line.starts_with('"')
        {
            continue;
        }
        let parts: Vec<&str> = line.split_whitespace().collect();
        if parts.len() < 2 {
            continue;
        }
        let upper = parts[0].to_ascii_uppercase();
        if upper == "GRAPHIC_SCALE" || upper == "BORDER" {
            continue;
        }
        let Ok(val) = parts[0].parse::<f32>() else {
            continue;
        };
        if !val.is_finite() {
            continue;
        }
        let hex_tok = parts[1].trim_start_matches("0x").trim_start_matches("0X");
        let Ok(color_ref) = u32::from_str_radix(hex_tok, 16) else {
            return Err(format!("invalid COLORREF hex '{}' in .CFG file", parts[1]));
        };
        // Win32 COLORREF: 0x00BBGGRR
        let r = (color_ref & 0xFF) as u8;
        let g = ((color_ref >> 8) & 0xFF) as u8;
        let b = ((color_ref >> 16) & 0xFF) as u8;
        stops.push(ColorStop {
            value: val,
            rgb: [r, g, b],
        });
    }
    if stops.len() < 2 {
        return Err("expected at least 2 color stops in .CFG file".into());
    }
    stops.sort_by(|a, b| a.value.partial_cmp(&b.value).unwrap_or(std::cmp::Ordering::Equal));
    Ok(stops)
}

/// Format a `.CFG` `BORDER` color-stop table (`0x00BBGGRR` hexadecimal RGB encoding).
pub fn format_visual_cfg(stops: &[ColorStop]) -> String {
    let active = if stops.len() >= 2 {
        stops
    } else {
        &RED_BLUE_STOPS
    };
    let mut out = String::with_capacity(active.len() * 32 + 48);
    let _ = writeln!(out, "GRAPHIC_SCALE       1.00000");
    let _ = writeln!(out, "BORDER  {}", active.len());
    for st in active {
        let [r, g, b] = st.rgb;
        let color_ref: u32 = ((b as u32) << 16) | ((g as u32) << 8) | (r as u32);
        let _ = writeln!(out, "{:9.4}   0x{:08X}", st.value, color_ref);
    }
    out
}

impl ColormapConfig {
    /// Return the active `ColorStop` table for display or export in the `BORDER` editor.
    pub fn effective_stops(&self) -> Vec<ColorStop> {
        match self.kind {
            PaletteKind::ClassicRedBlue => RED_BLUE_STOPS.to_vec(),
            PaletteKind::ClassicRedBlueSuction => REDBLUE1_STOPS.to_vec(),
            PaletteKind::ClassicBr01 => BR_01_STOPS.to_vec(),
            PaletteKind::ClassicVisual => VISUAL_CFG_STOPS.to_vec(),
            PaletteKind::CustomCfg if self.custom_stops.len() >= 2 => self.custom_stops.clone(),
            PaletteKind::Coolwarm | PaletteKind::CustomCfg => {
                uniform_lut_to_stops(&COOLWARM_STOPS, self.min_val, self.max_val)
            }
            PaletteKind::Turbo => uniform_lut_to_stops(&TURBO_STOPS, self.min_val, self.max_val),
            PaletteKind::Viridis => uniform_lut_to_stops(&VIRIDIS_STOPS, self.min_val, self.max_val),
        }
    }

    /// Materialize the current palette into `custom_stops` and switch `kind` to `CustomCfg`
    /// so the user can edit individual `BORDER` thresholds and colors interactively (`DIALOG 4800`).
    pub fn materialize_custom_stops(&mut self) {
        if self.kind != PaletteKind::CustomCfg || self.custom_stops.len() < 2 {
            self.custom_stops = self.effective_stops();
            if self.custom_name.is_empty() {
                self.custom_name = "Edited_Border.cfg".into();
            }
            self.kind = PaletteKind::CustomCfg;
            self.sync_range_from_custom_stops();
        }
    }

    /// Sync `min_val` and `max_val` safely from `custom_stops` without any panics.
    pub fn sync_range_from_custom_stops(&mut self) {
        if let (Some(first), Some(last)) = (self.custom_stops.first(), self.custom_stops.last()) {
            self.min_val = first.value;
            self.max_val = if (last.value - first.value).abs() < 1.0e-6 {
                first.value + 1.0
            } else {
                last.value
            };
        }
    }

    /// Update an existing `BORDER` stop `(value, rgb)` and keep stops sorted.
    pub fn update_stop(&mut self, index: usize, value: f32, rgb: [u8; 3]) {
        if !value.is_finite() {
            return;
        }
        self.materialize_custom_stops();
        if let Some(st) = self.custom_stops.get_mut(index) {
            st.value = value;
            st.rgb = rgb;
        }
        self.custom_stops
            .sort_by(|a, b| a.value.partial_cmp(&b.value).unwrap_or(std::cmp::Ordering::Equal));
        if !self.auto_range {
            self.sync_range_from_custom_stops();
        }
    }

    /// Insert a new `BORDER` stop (deduplicating identical threshold values).
    pub fn add_stop(&mut self, value: f32, rgb: [u8; 3]) {
        if !value.is_finite() {
            return;
        }
        self.materialize_custom_stops();
        self.custom_stops
            .retain(|s| (s.value - value).abs() > 1.0e-5);
        self.custom_stops.push(ColorStop { value, rgb });
        self.custom_stops
            .sort_by(|a, b| a.value.partial_cmp(&b.value).unwrap_or(std::cmp::Ordering::Equal));
        if !self.auto_range {
            self.sync_range_from_custom_stops();
        }
    }

    /// Remove a `BORDER` stop if more than 2 stops remain (prevents degenerate <2-stop palettes).
    pub fn remove_stop(&mut self, index: usize) -> bool {
        self.materialize_custom_stops();
        if self.custom_stops.len() <= 2 || index >= self.custom_stops.len() {
            return false;
        }
        self.custom_stops.remove(index);
        if !self.auto_range {
            self.sync_range_from_custom_stops();
        }
        true
    }

    /// Serialize the current palette into `.CFG` text.
    pub fn export_cfg_string(&self) -> String {
        let stops = self.effective_stops();
        format_visual_cfg(&stops)
    }

    /// Sample `[r, g, b]` in `0..=255` for physical scalar value `val`.
    pub fn sample_rgb_u8(&self, val: f32) -> [u8; 3] {
        let clean_val = if val.is_finite() { val } else { self.min_val };
        let lo = self.min_val;
        let hi = if (self.max_val - lo).abs() < 1.0e-6 {
            lo + 1.0
        } else {
            self.max_val
        };
        let mut t = ((clean_val - lo) / (hi - lo)).clamp(0.0, 1.0);
        if self.invert {
            t = 1.0 - t;
        }
        if self.stepped {
            let levels = self.isoline_count.max(4) as f32;
            t = ((t * levels).floor() / (levels - 1.0)).clamp(0.0, 1.0);
        }

        // Monotonic B&W print mode (Color / Grayscale):
        // maps min..max unambiguously from dark charcoal (22) to bright paper-safe light gray (245)
        // so negative suction and positive stagnation never collapse to identical luminance.
        if self.grayscale {
            let lum = (22.0 + t * (245.0 - 22.0)).round().clamp(0.0, 255.0) as u8;
            return [lum, lum, lum];
        }

        match self.kind {
            PaletteKind::ClassicRedBlue => {
                sample_stops_zero_anchored(&RED_BLUE_STOPS, clean_val, lo, hi, self.invert, self.stepped, self.isoline_count)
            }
            PaletteKind::ClassicRedBlueSuction => {
                sample_stops_zero_anchored(&REDBLUE1_STOPS, clean_val, lo, hi, self.invert, self.stepped, self.isoline_count)
            }
            PaletteKind::ClassicBr01 => {
                sample_stops_zero_anchored(&BR_01_STOPS, clean_val, lo, hi, self.invert, self.stepped, self.isoline_count)
            }
            PaletteKind::ClassicVisual => {
                sample_stops_zero_anchored(&VISUAL_CFG_STOPS, clean_val, lo, hi, self.invert, self.stepped, self.isoline_count)
            }
            PaletteKind::CustomCfg if self.custom_stops.len() >= 2 => {
                sample_stops_zero_anchored(&self.custom_stops, clean_val, lo, hi, self.invert, self.stepped, self.isoline_count)
            }
            PaletteKind::Coolwarm | PaletteKind::CustomCfg => {
                let mut tc = zero_anchored_unit_t(clean_val, lo, hi);
                if self.invert {
                    tc = 1.0 - tc;
                }
                if self.stepped {
                    let levels = self.isoline_count.max(4) as f32;
                    tc = ((tc * levels).floor() / (levels - 1.0)).clamp(0.0, 1.0);
                }
                sample_uniform_lut(&COOLWARM_STOPS, tc)
            }
            PaletteKind::Turbo => sample_uniform_lut(&TURBO_STOPS, t),
            PaletteKind::Viridis => sample_uniform_lut(&VIRIDIS_STOPS, t),
        }
    }

    /// Sample normalized `[r, g, b]` in `[0.0, 1.0]` for OpenGL shaders.
    pub fn sample_rgb_f32(&self, val: f32) -> [f32; 3] {
        let [r, g, b] = self.sample_rgb_u8(val);
        [r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0]
    }

    /// Build a 256-texel RGBA8 lookup table over `[min_val, max_val]`.
    pub fn build_lut_rgba8(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(256 * 4);
        for i in 0..256 {
            let t = i as f32 / 255.0;
            let val = self.min_val + t * (self.max_val - self.min_val);
            let [r, g, b] = self.sample_rgb_u8(val);
            out.extend_from_slice(&[r, g, b, 255]);
        }
        out
    }
}

fn uniform_lut_to_stops(lut: &[[u8; 3]], lo: f32, hi: f32) -> Vec<ColorStop> {
    let span = if (hi - lo).abs() < 1.0e-6 { 1.0 } else { hi - lo };
    let denom = (lut.len().saturating_sub(1)).max(1) as f32;
    lut.iter()
        .enumerate()
        .map(|(i, &rgb)| ColorStop {
            value: lo + (i as f32 / denom) * span,
            rgb,
        })
        .collect()
}

fn zero_anchored_unit_t(val: f32, lo: f32, hi: f32) -> f32 {
    if lo < -1.0e-5 && hi > 1.0e-5 {
        if val <= 0.0 {
            (0.5 * (val - lo) / (-lo)).clamp(0.0, 0.5)
        } else {
            (0.5 + 0.5 * (val / hi)).clamp(0.5, 1.0)
        }
    } else {
        ((val - lo) / (hi - lo).max(1.0e-6)).clamp(0.0, 1.0)
    }
}

fn sample_stops_zero_anchored(
    stops: &[ColorStop],
    val: f32,
    lo: f32,
    hi: f32,
    invert: bool,
    stepped: bool,
    isoline_count: u32,
) -> [u8; 3] {
    let (Some(first), Some(last)) = (stops.first(), stops.last()) else {
        return [200, 200, 200];
    };
    let s_min = first.value;
    let s_max = last.value;
    let s_span = (s_max - s_min).max(1.0e-6);

    // Map physical `val` in `[lo, hi]` onto the stop table domain `[s_min, s_max]`,
    // preserving the `0.0` zero-crossing anchor whenever both `[lo, hi]` and `[s_min, s_max]`
    // straddle zero (so freestream `Cp = 0.0` is always white in RED_BLUE / BR_01!).
    let mut v = if lo < -1.0e-5 && hi > 1.0e-5 && s_min < -1.0e-5 && s_max > 1.0e-5 {
        if val <= 0.0 {
            let frac = (val / lo).clamp(0.0, 1.0); // 0 at val=0, 1 at val=lo
            frac * s_min
        } else {
            let frac = (val / hi).clamp(0.0, 1.0); // 0 at val=0, 1 at val=hi
            frac * s_max
        }
    } else {
        let t = ((val - lo) / (hi - lo).max(1.0e-6)).clamp(0.0, 1.0);
        s_min + t * s_span
    };

    if invert {
        v = s_max - (v - s_min);
    }
    if stepped {
        let levels = isoline_count.max(4) as f32;
        let t_norm = ((v - s_min) / s_span).clamp(0.0, 1.0);
        let t_step = ((t_norm * levels).floor() / (levels - 1.0)).clamp(0.0, 1.0);
        v = s_min + t_step * s_span;
    }

    if v <= s_min {
        return first.rgb;
    }
    if v >= s_max {
        return last.rgb;
    }
    for w in stops.windows(2) {
        if v >= w[0].value && v <= w[1].value {
            let span = (w[1].value - w[0].value).max(1.0e-6);
            let f = ((v - w[0].value) / span).clamp(0.0, 1.0);
            return lerp_rgb(w[0].rgb, w[1].rgb, f);
        }
    }
    last.rgb
}

fn sample_uniform_lut(lut: &[[u8; 3]], t: f32) -> [u8; 3] {
    if lut.is_empty() {
        return [200, 200, 200];
    }
    if lut.len() == 1 {
        return lut[0];
    }
    let n = lut.len();
    let scaled = (t.clamp(0.0, 1.0)) * ((n - 1) as f32);
    let idx = (scaled.floor() as usize).min(n - 2);
    let frac = scaled - (idx as f32);
    lerp_rgb(lut[idx], lut[idx + 1], frac)
}

#[inline]
fn lerp_rgb(a: [u8; 3], b: [u8; 3], t: f32) -> [u8; 3] {
    [
        (a[0] as f32 + (b[0] as f32 - a[0] as f32) * t).round() as u8,
        (a[1] as f32 + (b[1] as f32 - a[1] as f32) * t).round() as u8,
        (a[2] as f32 + (b[2] as f32 - a[2] as f32) * t).round() as u8,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_and_roundtrip_red_blue_cfg_converts_win32_colorref() {
        let cfg = "\
BORDER   5
-2   0x00550000
-1   0x00ff0000
0    0x00ffffff
0.05 0x0000ffff
2    0x000000ff
";
        let stops = parse_visual_cfg_str(cfg).expect("valid .CFG");
        assert_eq!(stops.len(), 5);
        assert_eq!(stops[1].rgb, [0, 0, 255]);
        assert_eq!(stops[2].rgb, [255, 255, 255]);
        assert_eq!(stops[3].rgb, [255, 255, 0]);
        assert_eq!(stops[4].rgb, [255, 0, 0]);

        let written = format_visual_cfg(&stops);
        let reparsed = parse_visual_cfg_str(&written).expect("roundtrip .CFG");
        assert_eq!(reparsed.len(), 5);
        for (a, b) in stops.iter().zip(reparsed.iter()) {
            assert!((a.value - b.value).abs() < 1e-4);
            assert_eq!(a.rgb, b.rgb);
        }
    }

    #[test]
    fn classic_red_blue_endpoints_grayscale_and_border_editor_work() {
        let mut cm = ColormapConfig {
            kind: PaletteKind::ClassicRedBlue,
            min_val: -2.0,
            max_val: 2.0,
            ..ColormapConfig::default()
        };
        assert_eq!(cm.sample_rgb_u8(-2.0), [0x00, 0x00, 0x55]);
        assert_eq!(cm.sample_rgb_u8(0.0), [0xff, 0xff, 0xff]);
        assert_eq!(cm.sample_rgb_u8(2.0), [0xff, 0x00, 0x00]);
        assert_eq!(cm.build_lut_rgba8().len(), 256 * 4);

        // Grayscale B&W print mode must distinguish -2.0 from +2.0 monotonically
        cm.grayscale = true;
        let g_lo = cm.sample_rgb_u8(-2.0);
        let g_hi = cm.sample_rgb_u8(2.0);
        assert_eq!(g_lo[0], g_lo[1]);
        assert!(g_lo[0] < 40 && g_hi[0] > 230);
        cm.grayscale = false;

        // Interactive BORDER stop editing & non-empty safety
        cm.add_stop(0.25, [12, 34, 56]);
        assert_eq!(cm.kind, PaletteKind::CustomCfg);
        assert_eq!(cm.custom_stops.len(), 28);
        while cm.remove_stop(0) {}
        assert_eq!(cm.custom_stops.len(), 2, "must never drop below 2 stops");
    }

    #[test]
    fn asymmetric_cp_range_preserves_zero_white_anchor() {
        let cm = ColormapConfig {
            kind: PaletteKind::ClassicRedBlue,
            min_val: -3.5,
            max_val: 1.0,
            ..ColormapConfig::default()
        };
        assert_eq!(cm.sample_rgb_u8(0.0), [255, 255, 255]);
        assert_eq!(cm.sample_rgb_u8(-3.5), [0x00, 0x00, 0x55]);
        assert_eq!(cm.sample_rgb_u8(1.0), [0xff, 0x00, 0x00]);
    }
}
