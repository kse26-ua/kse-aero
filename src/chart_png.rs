//! Pure-Rust anti-aliased 2D aerodynamic chart renderer and `.PNG` exporter.
//!
//! Produces crisp `1400x860` publication-ready multi-run polar and local distribution
//! charts directly from [`ChartSeries2D`] data without depending on OS screen capture
//! or active OpenGL viewport cropping.

use std::fs::File;
use std::io::BufWriter;
use std::path::Path;

/// Default export width in pixels for saved 2D aerodynamic charts.
pub const DEFAULT_CHART_PNG_WIDTH: u32 = 1400;
/// Default export height in pixels for saved 2D aerodynamic charts.
pub const DEFAULT_CHART_PNG_HEIGHT: u32 = 860;

/// Single 2D curve or marker series for interactive plotting and PNG export.
#[derive(Debug, Clone)]
pub struct ChartSeries2D {
    pub name: String,
    pub color_rgb: [u8; 3],
    pub points: Vec<[f64; 2]>,
    pub line_width: f32,
    pub dashed: bool,
    pub markers_only: bool,
}

impl ChartSeries2D {
    pub fn line(name: impl Into<String>, color_rgb: [u8; 3], points: Vec<[f64; 2]>) -> Self {
        Self {
            name: name.into(),
            color_rgb,
            points,
            line_width: 2.4,
            dashed: false,
            markers_only: false,
        }
    }

    pub fn dashed_line(
        name: impl Into<String>,
        color_rgb: [u8; 3],
        points: Vec<[f64; 2]>,
    ) -> Self {
        Self {
            name: name.into(),
            color_rgb,
            points,
            line_width: 2.1,
            dashed: true,
            markers_only: false,
        }
    }

    pub fn marker(name: impl Into<String>, color_rgb: [u8; 3], point: [f64; 2]) -> Self {
        Self {
            name: name.into(),
            color_rgb,
            points: vec![point],
            line_width: 3.0,
            dashed: false,
            markers_only: true,
        }
    }
}

/// Export a 2D aerodynamic chart to a `.png` file at `1400x860` resolution.
pub fn export_2d_chart_png(
    path: &Path,
    title: &str,
    x_label: &str,
    y_label: &str,
    series: &[ChartSeries2D],
) -> Result<(), String> {
    let rgba = render_2d_chart_rgba(
        DEFAULT_CHART_PNG_WIDTH,
        DEFAULT_CHART_PNG_HEIGHT,
        title,
        x_label,
        y_label,
        series,
    )?;

    let file = File::create(path)
        .map_err(|e| format!("Failed to create chart PNG '{}': {e}", path.display()))?;
    let writer = BufWriter::new(file);
    let mut encoder = png::Encoder::new(writer, DEFAULT_CHART_PNG_WIDTH, DEFAULT_CHART_PNG_HEIGHT);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut png_writer = encoder
        .write_header()
        .map_err(|e| format!("Failed to write PNG header: {e}"))?;
    png_writer
        .write_image_data(&rgba)
        .map_err(|e| format!("Failed to encode chart PNG data: {e}"))?;
    Ok(())
}

/// Render a multi-series 2D chart into an `RGBA8` pixel buffer of `width x height`.
pub fn render_2d_chart_rgba(
    width: u32,
    height: u32,
    title: &str,
    x_label: &str,
    y_label: &str,
    series: &[ChartSeries2D],
) -> Result<Vec<u8>, String> {
    if width < 320 || height < 240 {
        return Err("Chart PNG dimensions must be at least 320x240".into());
    }
    let mut canvas = RgbaCanvas::new(width, height, [13, 19, 30, 255]);

    let margin_left = 112i32;
    let margin_right = 330i32;
    let margin_top = 74i32;
    let margin_bottom = 86i32;

    let plot_x0 = margin_left;
    let plot_y0 = margin_top;
    let plot_x1 = (width as i32 - margin_right).max(plot_x0 + 120);
    let plot_y1 = (height as i32 - margin_bottom).max(plot_y0 + 100);
    let plot_w = (plot_x1 - plot_x0) as f64;
    let plot_h = (plot_y1 - plot_y0) as f64;

    // Fill plot area & outer border
    canvas.fill_rect(plot_x0, plot_y0, plot_x1, plot_y1, [19, 28, 43, 255]);

    // Compute finite data bounds across all series
    let mut x_min = f64::INFINITY;
    let mut x_max = f64::NEG_INFINITY;
    let mut y_min = f64::INFINITY;
    let mut y_max = f64::NEG_INFINITY;

    for s in series {
        for &[x, y] in &s.points {
            if x.is_finite() && y.is_finite() {
                x_min = x_min.min(x);
                x_max = x_max.max(x);
                y_min = y_min.min(y);
                y_max = y_max.max(y);
            }
        }
    }

    if !x_min.is_finite() || !x_max.is_finite() || !y_min.is_finite() || !y_max.is_finite() {
        x_min = -5.0;
        x_max = 15.0;
        y_min = -0.5;
        y_max = 1.5;
    }

    let dx_raw = (x_max - x_min).abs();
    let dy_raw = (y_max - y_min).abs();
    let pad_x = if dx_raw < 1.0e-9 { 1.0 } else { dx_raw * 0.06 };
    let pad_y = if dy_raw < 1.0e-9 { 0.5 } else { dy_raw * 0.08 };
    x_min -= pad_x;
    x_max += pad_x;
    y_min -= pad_y;
    y_max += pad_y;

    let x_ticks = compute_nice_ticks(x_min, x_max, 8);
    let y_ticks = compute_nice_ticks(y_min, y_max, 7);

    let map_x = |x: f64| -> f32 {
        let t = ((x - x_min) / (x_max - x_min).max(1.0e-12)).clamp(0.0, 1.0);
        (plot_x0 as f64 + t * plot_w) as f32
    };
    let map_y = |y: f64| -> f32 {
        let t = ((y - y_min) / (y_max - y_min).max(1.0e-12)).clamp(0.0, 1.0);
        (plot_y1 as f64 - t * plot_h) as f32
    };

    // Gridlines and tick labels
    for &xt in &x_ticks {
        let px = map_x(xt).round() as i32;
        if px >= plot_x0 && px <= plot_x1 {
            canvas.draw_vline(px, plot_y0, plot_y1, [34, 48, 70, 255]);
            canvas.draw_vline(px, plot_y1, plot_y1 + 6, [120, 145, 180, 255]);
            let lbl = format_tick(xt);
            let tw = text_pixel_width(&lbl, 2);
            canvas.draw_text(px - tw / 2, plot_y1 + 12, &lbl, 2, [160, 180, 208, 255]);
        }
    }
    for &yt in &y_ticks {
        let py = map_y(yt).round() as i32;
        if py >= plot_y0 && py <= plot_y1 {
            canvas.draw_hline(plot_x0, plot_x1, py, [34, 48, 70, 255]);
            canvas.draw_hline(plot_x0 - 6, plot_x0, py, [120, 145, 180, 255]);
            let lbl = format_tick(yt);
            let tw = text_pixel_width(&lbl, 2);
            canvas.draw_text(
                (plot_x0 - 12 - tw).max(6),
                py - 7,
                &lbl,
                2,
                [160, 180, 208, 255],
            );
        }
    }

    // Highlight X=0 and Y=0 reference axes when inside domain
    if x_min <= 0.0 && x_max >= 0.0 {
        let px0 = map_x(0.0).round() as i32;
        canvas.draw_vline(px0, plot_y0, plot_y1, [66, 92, 130, 255]);
    }
    if y_min <= 0.0 && y_max >= 0.0 {
        let py0 = map_y(0.0).round() as i32;
        canvas.draw_hline(plot_x0, plot_x1, py0, [66, 92, 130, 255]);
    }

    // Plot curves & data markers
    for s in series {
        let rgba = [s.color_rgb[0], s.color_rgb[1], s.color_rgb[2], 255];
        let valid: Vec<[f32; 2]> = s
            .points
            .iter()
            .filter(|p| p[0].is_finite() && p[1].is_finite())
            .map(|p| [map_x(p[0]), map_y(p[1])])
            .collect();

        if !s.markers_only {
            for seg in valid.windows(2) {
                canvas.draw_line_aa(
                    seg[0][0],
                    seg[0][1],
                    seg[1][0],
                    seg[1][1],
                    s.line_width.max(1.4),
                    rgba,
                    s.dashed,
                );
            }
            if valid.len() <= 36 {
                for pt in &valid {
                    canvas.draw_disc_aa(pt[0], pt[1], (s.line_width * 1.35).max(3.1), rgba);
                }
            }
        } else {
            for pt in &valid {
                canvas.draw_disc_aa(pt[0], pt[1], 6.2, [255, 255, 255, 235]);
                canvas.draw_disc_aa(pt[0], pt[1], 4.6, rgba);
            }
        }
    }

    // Crisp plot frame border
    canvas.stroke_rect(plot_x0, plot_y0, plot_x1, plot_y1, [88, 114, 152, 255]);

    // Header title + KSE Aero watermark badge (auto-scale long titles so they never overlap the badge)
    let badge = "KSE Aero Studio";
    let bw = text_pixel_width(badge, 2);
    let badge_x = width as i32 - bw - 24;
    let max_title_px = (badge_x - plot_x0 - 20).max(160);

    let mut clean_title = sanitize_ascii(title);
    let title_scale = if text_pixel_width(&clean_title, 3) <= max_title_px {
        3
    } else {
        2
    };
    while clean_title.len() > 10 && text_pixel_width(&clean_title, title_scale) > max_title_px {
        clean_title.pop();
    }
    let title_y = if title_scale == 3 { 24 } else { 28 };
    canvas.draw_text(
        plot_x0,
        title_y,
        &clean_title,
        title_scale,
        [232, 240, 252, 255],
    );
    canvas.draw_text(badge_x, 28, badge, 2, [102, 178, 255, 255]);

    // Axis titles
    let clean_x = sanitize_ascii(x_label);
    let xw = text_pixel_width(&clean_x, 2);
    canvas.draw_text(
        plot_x0 + ((plot_x1 - plot_x0) - xw) / 2,
        plot_y1 + 44,
        &clean_x,
        2,
        [214, 226, 244, 255],
    );

    let clean_y = sanitize_ascii(y_label);
    canvas.draw_text(18, plot_y0 - 26, &clean_y, 2, [214, 226, 244, 255]);

    // Right-hand multi-run legend panel
    let leg_x0 = plot_x1 + 18;
    let leg_x1 = width as i32 - 18;
    let leg_rows = series.len().clamp(1, 18) as i32;
    let leg_y0 = plot_y0;
    let leg_y1 = (leg_y0 + 44 + leg_rows * 30).min(plot_y1);
    if leg_x1 > leg_x0 + 80 {
        canvas.fill_rect(leg_x0, leg_y0, leg_x1, leg_y1, [18, 26, 40, 255]);
        canvas.stroke_rect(leg_x0, leg_y0, leg_x1, leg_y1, [62, 84, 118, 255]);
        canvas.draw_text(leg_x0 + 14, leg_y0 + 12, "RUNS & SERIES", 2, [185, 204, 232, 255]);
        canvas.draw_hline(leg_x0 + 10, leg_x1 - 10, leg_y0 + 34, [46, 64, 92, 255]);

        for (idx, s) in series.iter().take(18).enumerate() {
            let ry = leg_y0 + 46 + (idx as i32) * 28;
            if ry + 18 > leg_y1 {
                break;
            }
            let col = [s.color_rgb[0], s.color_rgb[1], s.color_rgb[2], 255];
            if s.markers_only {
                canvas.draw_disc_aa((leg_x0 + 26) as f32, (ry + 7) as f32, 4.8, col);
            } else {
                canvas.draw_line_aa(
                    (leg_x0 + 14) as f32,
                    (ry + 7) as f32,
                    (leg_x0 + 40) as f32,
                    (ry + 7) as f32,
                    2.6,
                    col,
                    s.dashed,
                );
                canvas.draw_disc_aa((leg_x0 + 27) as f32, (ry + 7) as f32, 3.2, col);
            }
            let mut label = sanitize_ascii(&s.name);
            if label.len() > 19 {
                label.truncate(18);
                label.push('.');
            }
            canvas.draw_text(leg_x0 + 48, ry, &label, 2, [220, 230, 245, 255]);
        }
    }

    Ok(canvas.rgba)
}

fn sanitize_ascii(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 8);
    for ch in s.chars() {
        match ch {
            '\u{03B1}' => out.push_str("alpha"),
            '\u{03B2}' => out.push_str("beta"),
            '\u{0393}' => out.push_str("Gamma"),
            '\u{00B0}' => out.push_str(" deg"),
            '\u{00B2}' => out.push('2'),
            '\u{2014}' | '\u{2013}' => out.push('-'),
            c if (' '..='~').contains(&c) => out.push(c),
            _ => {}
        }
    }
    out
}

fn compute_nice_ticks(min_v: f64, max_v: f64, target_count: usize) -> Vec<f64> {
    let span = (max_v - min_v).abs();
    if !span.is_finite() || span < 1.0e-12 {
        return vec![min_v];
    }
    let raw_step = span / (target_count.max(2) as f64);
    let mag = 10.0_f64.powf(raw_step.log10().floor());
    let norm = raw_step / mag.max(1.0e-30);
    let nice_norm = if norm < 1.5 {
        1.0
    } else if norm < 2.25 {
        2.0
    } else if norm < 3.5 {
        2.5
    } else if norm < 7.5 {
        5.0
    } else {
        10.0
    };
    let step = (nice_norm * mag).max(1.0e-12);
    let first = (min_v / step).ceil() as i64;
    let last = (max_v / step).floor() as i64;
    let mut ticks = Vec::new();
    for k in first..=last.min(first + 32) {
        let mut val = (k as f64) * step;
        if val.abs() < step * 1.0e-7 {
            val = 0.0;
        }
        ticks.push(val);
    }
    ticks
}

fn format_tick(v: f64) -> String {
    let av = v.abs();
    if av < 1.0e-9 {
        "0".to_string()
    } else if av >= 100.0 {
        format!("{v:.0}")
    } else if av >= 10.0 {
        let s = format!("{v:.1}");
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else if av >= 0.1 {
        let s = format!("{v:.3}");
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        let s = format!("{v:.4}");
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    }
}

struct RgbaCanvas {
    w: i32,
    h: i32,
    rgba: Vec<u8>,
}

impl RgbaCanvas {
    fn new(width: u32, height: u32, bg: [u8; 4]) -> Self {
        let total = (width as usize).saturating_mul(height as usize);
        let mut rgba = Vec::with_capacity(total.saturating_mul(4));
        for _ in 0..total {
            rgba.extend_from_slice(&bg);
        }
        Self {
            w: width as i32,
            h: height as i32,
            rgba,
        }
    }

    #[inline]
    fn blend_pixel(&mut self, x: i32, y: i32, col: [u8; 4], coverage: f32) {
        if x < 0 || y < 0 || x >= self.w || y >= self.h {
            return;
        }
        let a = ((col[3] as f32 / 255.0) * coverage).clamp(0.0, 1.0);
        if a <= 0.002 {
            return;
        }
        let idx = ((y as usize) * (self.w as usize) + (x as usize)) * 4;
        let inv = 1.0 - a;
        self.rgba[idx] = (col[0] as f32 * a + self.rgba[idx] as f32 * inv).round() as u8;
        self.rgba[idx + 1] = (col[1] as f32 * a + self.rgba[idx + 1] as f32 * inv).round() as u8;
        self.rgba[idx + 2] = (col[2] as f32 * a + self.rgba[idx + 2] as f32 * inv).round() as u8;
        self.rgba[idx + 3] = 255;
    }

    fn fill_rect(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, col: [u8; 4]) {
        let xa = x0.clamp(0, self.w);
        let xb = x1.clamp(0, self.w);
        let ya = y0.clamp(0, self.h);
        let yb = y1.clamp(0, self.h);
        for y in ya..yb {
            for x in xa..xb {
                let idx = ((y as usize) * (self.w as usize) + (x as usize)) * 4;
                self.rgba[idx..idx + 4].copy_from_slice(&col);
            }
        }
    }

    fn draw_hline(&mut self, x0: i32, x1: i32, y: i32, col: [u8; 4]) {
        if y < 0 || y >= self.h {
            return;
        }
        for x in x0.min(x1).max(0)..=x0.max(x1).min(self.w - 1) {
            self.blend_pixel(x, y, col, 1.0);
        }
    }

    fn draw_vline(&mut self, x: i32, y0: i32, y1: i32, col: [u8; 4]) {
        if x < 0 || x >= self.w {
            return;
        }
        for y in y0.min(y1).max(0)..=y0.max(y1).min(self.h - 1) {
            self.blend_pixel(x, y, col, 1.0);
        }
    }

    fn stroke_rect(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, col: [u8; 4]) {
        self.draw_hline(x0, x1, y0, col);
        self.draw_hline(x0, x1, y1, col);
        self.draw_vline(x0, y0, y1, col);
        self.draw_vline(x1, y0, y1, col);
    }

    fn draw_disc_aa(&mut self, cx: f32, cy: f32, radius: f32, col: [u8; 4]) {
        let r_pad = radius + 1.0;
        let x0 = (cx - r_pad).floor() as i32;
        let x1 = (cx + r_pad).ceil() as i32;
        let y0 = (cy - r_pad).floor() as i32;
        let y1 = (cy + r_pad).ceil() as i32;
        for y in y0..=y1 {
            for x in x0..=x1 {
                let dx = (x as f32 + 0.5) - cx;
                let dy = (y as f32 + 0.5) - cy;
                let dist = (dx * dx + dy * dy).sqrt();
                let cov = (radius + 0.5 - dist).clamp(0.0, 1.0);
                if cov > 0.0 {
                    self.blend_pixel(x, y, col, cov);
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn draw_line_aa(
        &mut self,
        ax: f32,
        ay: f32,
        bx: f32,
        by: f32,
        width: f32,
        col: [u8; 4],
        dashed: bool,
    ) {
        let vx = bx - ax;
        let vy = by - ay;
        let seg_len = (vx * vx + vy * vy).sqrt();
        if seg_len < 0.001 {
            self.draw_disc_aa(ax, ay, width * 0.5, col);
            return;
        }
        let half_w = width * 0.5;
        let pad = half_w + 1.5;
        let x0 = (ax.min(bx) - pad).floor() as i32;
        let x1 = (ax.max(bx) + pad).ceil() as i32;
        let y0 = (ay.min(by) - pad).floor() as i32;
        let y1 = (ay.max(by) + pad).ceil() as i32;
        let inv_len2 = 1.0 / (seg_len * seg_len);

        for y in y0..=y1 {
            for x in x0..=x1 {
                let px = x as f32 + 0.5;
                let py = y as f32 + 0.5;
                let t = (((px - ax) * vx + (py - ay) * vy) * inv_len2).clamp(0.0, 1.0);
                if dashed {
                    let along = t * seg_len;
                    if ((along / 9.0).floor() as i32) % 2 == 1 {
                        continue;
                    }
                }
                let qx = ax + t * vx;
                let qy = ay + t * vy;
                let dist = ((px - qx).powi(2) + (py - qy).powi(2)).sqrt();
                let cov = (half_w + 0.55 - dist).clamp(0.0, 1.0);
                if cov > 0.0 {
                    self.blend_pixel(x, y, col, cov);
                }
            }
        }
    }

    fn draw_text(&mut self, x: i32, y: i32, text: &str, scale: i32, col: [u8; 4]) {
        let s = scale.max(1);
        let mut cursor_x = x;
        for ch in text.chars() {
            let rows = glyph_5x7(ch);
            for (ry, &bits) in rows.iter().enumerate() {
                for rx in 0..5 {
                    if (bits >> (4 - rx)) & 1 == 1 {
                        for sy in 0..s {
                            for sx in 0..s {
                                self.blend_pixel(
                                    cursor_x + rx * s + sx,
                                    y + (ry as i32) * s + sy,
                                    col,
                                    1.0,
                                );
                            }
                        }
                    }
                }
            }
            cursor_x += 6 * s;
        }
    }
}

fn text_pixel_width(text: &str, scale: i32) -> i32 {
    let n = text.chars().count() as i32;
    if n == 0 {
        0
    } else {
        (n * 6 - 1) * scale.max(1)
    }
}

/// Compact 5x7 printable ASCII bitmap font (`0x20..=0x7E`).
fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch.to_ascii_uppercase() {
        ' ' => [0, 0, 0, 0, 0, 0, 0],
        '!' => [0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04],
        '"' => [0x0A, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00],
        '#' => [0x0A, 0x1F, 0x0A, 0x0A, 0x1F, 0x0A, 0x00],
        '%' => [0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03],
        '&' => [0x0C, 0x12, 0x14, 0x08, 0x15, 0x12, 0x0D],
        '\'' => [0x04, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        '*' => [0x00, 0x04, 0x15, 0x0E, 0x15, 0x04, 0x00],
        '+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        ',' => [0x00, 0x00, 0x00, 0x00, 0x04, 0x04, 0x08],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        '/' => [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        '3' => [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        ';' => [0x00, 0x04, 0x04, 0x00, 0x04, 0x04, 0x08],
        '<' => [0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02],
        '=' => [0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00],
        '>' => [0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08],
        '?' => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04],
        '[' => [0x0E, 0x08, 0x08, 0x08, 0x08, 0x08, 0x0E],
        ']' => [0x0E, 0x02, 0x02, 0x02, 0x02, 0x02, 0x0E],
        '_' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F],
        '|' => [0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        _ => [0x0E, 0x0A, 0x0A, 0x0A, 0x0A, 0x0A, 0x0E],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn renders_and_exports_multi_series_chart_png() {
        let series = vec![
            ChartSeries2D::line(
                "Clean Wing",
                [72, 168, 255],
                vec![[-2.0, -0.05], [0.0, 0.14], [4.0, 0.52], [8.0, 0.89]],
            ),
            ChartSeries2D::dashed_line(
                "Slotted Flap +28 deg",
                [255, 145, 75],
                vec![[-2.0, 0.35], [0.0, 0.56], [4.0, 0.96], [8.0, 1.34]],
            ),
            ChartSeries2D::marker("Active", [255, 210, 55], [4.0, 0.96]),
        ];

        let tmp = std::env::temp_dir().join(format!("kse_chart_test_{}.png", std::process::id()));
        export_2d_chart_png(
            &tmp,
            "CY(alpha) — Lift Curve Comparison",
            "Alpha, deg",
            "CY",
            &series,
        )
        .expect("export 2d chart png");

        let bytes = std::fs::read(&tmp).expect("read png");
        assert!(bytes.starts_with(&[137, 80, 78, 71, 13, 10, 26, 10]));
        assert!(bytes.len() > 4000);
        let _ = std::fs::remove_file(&tmp);
    }
}
