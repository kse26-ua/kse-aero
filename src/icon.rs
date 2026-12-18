//! Embedded KSE Aero application icon loader (`256x256` RGBA8) for window titlebars,
//! taskbars/docks (`egui::ViewportBuilder::with_icon`), and area-prefiltered crisp UI badges.

use std::io::Cursor;
use std::sync::Arc;

use eframe::egui::{self, ColorImage, IconData, TextureHandle, TextureOptions};

/// Compile-time embedded `256x256` RGBA8 KSE Aero icon (`src/icons/kse_aero_256.png`).
const ICON_PNG_BYTES: &[u8] = include_bytes!("icons/kse_aero_256.png");

/// Compile-time embedded scalable vector KSE Aero icon (`src/icons/kse_aero.svg`).
#[cfg(target_os = "linux")]
const ICON_SVG_BYTES: &[u8] = include_bytes!("icons/kse_aero.svg");

/// Logical UI sizes (in `egui` points) for pre-filtered 1:1 physical-pixel brand textures.
pub const TOOLBAR_ICON_PT: f32 = 22.0;
pub const ABOUT_ICON_PT: f32 = 48.0;
pub const CARD_ICON_PT: f32 = 58.0;

/// Area-downsampled, DPI-aware `KSE Aero` brand textures avoiding `GL_LINEAR` minification aliasing
/// (`egui_glow` uploads `ColorImage` textures without OpenGL mipmaps).
pub struct BrandTextures {
    pub toolbar_icon: TextureHandle,
    pub about_icon: TextureHandle,
    pub card_icon: TextureHandle,
    pub pixels_per_point: f32,
}

impl BrandTextures {
    /// Load crisp area-filtered brand textures matched to the active display DPI (`pixels_per_point`).
    pub fn load(ctx: &egui::Context) -> Self {
        let ppp = sanitize_ppp(ctx.pixels_per_point());
        Self::load_for_ppp(ctx, ppp)
    }

    /// Rebuild textures automatically if the window moves to a monitor with a different DPI scale.
    pub fn refresh_if_needed(&mut self, ctx: &egui::Context) {
        let ppp = sanitize_ppp(ctx.pixels_per_point());
        if (ppp - self.pixels_per_point).abs() > 0.02 {
            *self = Self::load_for_ppp(ctx, ppp);
        }
    }

    fn load_for_ppp(ctx: &egui::Context, ppp: f32) -> Self {
        let icon = decode_embedded_icon().unwrap_or_else(fallback_procedural_icon);
        let toolbar_px = target_pixel_side(TOOLBAR_ICON_PT, ppp);
        let about_px = target_pixel_side(ABOUT_ICON_PT, ppp);
        let card_px = target_pixel_side(CARD_ICON_PT, ppp);

        let toolbar_icon = ctx.load_texture(
            "kse_aero_brand_toolbar",
            build_downsampled_color_image(&icon, toolbar_px),
            TextureOptions::LINEAR,
        );
        let about_icon = ctx.load_texture(
            "kse_aero_brand_about",
            build_downsampled_color_image(&icon, about_px),
            TextureOptions::LINEAR,
        );
        let card_icon = ctx.load_texture(
            "kse_aero_brand_card",
            build_downsampled_color_image(&icon, card_px),
            TextureOptions::LINEAR,
        );

        Self {
            toolbar_icon,
            about_icon,
            card_icon,
            pixels_per_point: ppp,
        }
    }
}

fn sanitize_ppp(ppp: f32) -> f32 {
    if ppp.is_finite() && ppp > 0.25 {
        ppp.clamp(0.5, 4.0)
    } else {
        1.0
    }
}

fn target_pixel_side(points: f32, ppp: f32) -> u32 {
    (points * ppp).round().clamp(16.0, 256.0) as u32
}

fn build_downsampled_color_image(src: &IconData, target_side: u32) -> ColorImage {
    let side = target_side.clamp(16, 256);
    let expected_src = (src.width as usize)
        .saturating_mul(src.height as usize)
        .saturating_mul(4);
    if src.rgba.len() != expected_src || expected_src == 0 {
        return ColorImage::new(
            [side as usize, side as usize],
            egui::Color32::from_rgb(19, 32, 54),
        );
    }

    if src.width == side && src.height == side {
        return ColorImage::from_rgba_unmultiplied([side as usize, side as usize], &src.rgba);
    }

    let downsampled = downsample_rgba_area(&src.rgba, src.width, src.height, side, side);
    let expected_dst = (side as usize).saturating_mul(side as usize).saturating_mul(4);
    if downsampled.len() == expected_dst {
        ColorImage::from_rgba_unmultiplied([side as usize, side as usize], &downsampled)
    } else {
        ColorImage::new(
            [side as usize, side as usize],
            egui::Color32::from_rgb(19, 32, 54),
        )
    }
}

/// Premultiplied-alpha exact box/area-integrating RGBA8 downsampler (`(sw, sh) -> (dw, dh)`).
///
/// Integrates every fractional source texel overlapping each destination pixel `[sx0, sx1] x [sy0, sy1]`,
/// eliminating aliasing and thin-stroke dropouts when rendering `256x256` icons at `22x22` px without mipmaps.
pub fn downsample_rgba_area(src: &[u8], sw: u32, sh: u32, dw: u32, dh: u32) -> Vec<u8> {
    if sw == 0 || sh == 0 || dw == 0 || dh == 0 {
        return Vec::new();
    }
    let expected_src = (sw as usize)
        .saturating_mul(sh as usize)
        .saturating_mul(4);
    if src.len() < expected_src {
        return Vec::new();
    }

    let mut out = vec![0_u8; (dw as usize).saturating_mul(dh as usize).saturating_mul(4)];
    let scale_x = (sw as f64) / (dw as f64);
    let scale_y = (sh as f64) / (dh as f64);

    for dy in 0..dh {
        let sy0 = (dy as f64) * scale_y;
        let sy1 = ((dy + 1) as f64) * scale_y;
        let iy_start = (sy0.floor() as u32).min(sh.saturating_sub(1));
        let iy_end = (sy1.ceil() as u32).min(sh);

        for dx in 0..dw {
            let sx0 = (dx as f64) * scale_x;
            let sx1 = ((dx + 1) as f64) * scale_x;
            let ix_start = (sx0.floor() as u32).min(sw.saturating_sub(1));
            let ix_end = (sx1.ceil() as u32).min(sw);

            let mut acc_r = 0.0_f64;
            let mut acc_g = 0.0_f64;
            let mut acc_b = 0.0_f64;
            let mut acc_a = 0.0_f64;
            let mut acc_w = 0.0_f64;

            for iy in iy_start..iy_end {
                let y_lo = (iy as f64).max(sy0);
                let y_hi = ((iy + 1) as f64).min(sy1);
                let wy = y_hi - y_lo;
                if wy <= 0.0 {
                    continue;
                }

                let row_offset = (iy as usize).saturating_mul(sw as usize);
                for ix in ix_start..ix_end {
                    let x_lo = (ix as f64).max(sx0);
                    let x_hi = ((ix + 1) as f64).min(sx1);
                    let wx = x_hi - x_lo;
                    if wx <= 0.0 {
                        continue;
                    }

                    let w = wx * wy;
                    let idx = row_offset.saturating_add(ix as usize).saturating_mul(4);
                    if let Some(px) = src.get(idx..idx + 4) {
                        let a = (px[3] as f64) / 255.0;
                        acc_r += (px[0] as f64) * a * w;
                        acc_g += (px[1] as f64) * a * w;
                        acc_b += (px[2] as f64) * a * w;
                        acc_a += a * w;
                        acc_w += w;
                    }
                }
            }

            let dst_idx = ((dy as usize)
                .saturating_mul(dw as usize)
                .saturating_add(dx as usize))
            .saturating_mul(4);

            if let Some(dst) = out.get_mut(dst_idx..dst_idx + 4) {
                if acc_w > 0.0 && acc_a > 1.0e-7 {
                    let out_a = (acc_a / acc_w).clamp(0.0, 1.0);
                    dst[0] = (acc_r / acc_a).round().clamp(0.0, 255.0) as u8;
                    dst[1] = (acc_g / acc_a).round().clamp(0.0, 255.0) as u8;
                    dst[2] = (acc_b / acc_a).round().clamp(0.0, 255.0) as u8;
                    dst[3] = (out_a * 255.0).round().clamp(0.0, 255.0) as u8;
                }
            }
        }
    }

    out
}

/// Register the `kse-aero.desktop` entry and `hicolor` application icons under the user's
/// `$XDG_DATA_HOME` (`~/.local/share`) on Linux so Wayland compositors (GNOME Shell, KDE Plasma)
/// resolve `app_id = "kse-aero"` to the KSE Aero icon in the dock, top bar, Alt-Tab, and app grid.
pub fn ensure_linux_desktop_integration() {
    #[cfg(target_os = "linux")]
    {
        let _ = try_register_linux_xdg_desktop();
    }
}

#[cfg(target_os = "linux")]
fn encode_rgba_png(rgba: &[u8], width: u32, height: u32) -> Option<Vec<u8>> {
    let mut out = Vec::new();
    {
        let mut enc = png::Encoder::new(&mut out, width, height);
        enc.set_color(png::ColorType::Rgba);
        enc.set_depth(png::BitDepth::Eight);
        let mut writer = enc.write_header().ok()?;
        writer.write_image_data(rgba).ok()?;
    }
    Some(out)
}

#[cfg(target_os = "linux")]
fn try_register_linux_xdg_desktop() -> Option<()> {
    use std::env;
    use std::fs;
    use std::path::PathBuf;
    use std::process::{Command, Stdio};

    let exe = env::current_exe().ok()?;
    let exe = fs::canonicalize(&exe).unwrap_or(exe);
    let exe_str = exe.to_str()?;

    let data_home = env::var_os("XDG_DATA_HOME")
        .map(PathBuf::from)
        .or_else(|| env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/share")))?;

    let hicolor_dir = data_home.join("icons/hicolor");
    let icon_48_dir = hicolor_dir.join("48x48/apps");
    let icon_128_dir = hicolor_dir.join("128x128/apps");
    let icon_256_dir = hicolor_dir.join("256x256/apps");
    let icon_svg_dir = hicolor_dir.join("scalable/apps");
    let apps_dir = data_home.join("applications");

    fs::create_dir_all(&icon_48_dir).ok()?;
    fs::create_dir_all(&icon_128_dir).ok()?;
    fs::create_dir_all(&icon_256_dir).ok()?;
    fs::create_dir_all(&icon_svg_dir).ok()?;
    fs::create_dir_all(&apps_dir).ok()?;

    let icon_48_path = icon_48_dir.join("kse-aero.png");
    let icon_128_path = icon_128_dir.join("kse-aero.png");
    let icon_256_path = icon_256_dir.join("kse-aero.png");
    let icon_svg_path = icon_svg_dir.join("kse-aero.svg");
    let desktop_path = apps_dir.join("kse-aero.desktop");

    let mut icons_updated = false;
    if fs::read(&icon_256_path)
        .map(|b| b.as_slice() != ICON_PNG_BYTES)
        .unwrap_or(true)
    {
        fs::write(&icon_256_path, ICON_PNG_BYTES).ok()?;
        icons_updated = true;
    }

    if let Some(src) = decode_embedded_icon() {
        for (side, path) in [(48_u32, &icon_48_path), (128_u32, &icon_128_path)] {
            let scaled = downsample_rgba_area(&src.rgba, src.width, src.height, side, side);
            if let Some(png_bytes) = encode_rgba_png(&scaled, side, side) {
                if fs::read(path)
                    .map(|b| b.as_slice() != png_bytes.as_slice())
                    .unwrap_or(true)
                {
                    let _ = fs::write(path, png_bytes);
                    icons_updated = true;
                }
            }
        }
    }

    if fs::read(&icon_svg_path)
        .map(|b| b.as_slice() != ICON_SVG_BYTES)
        .unwrap_or(true)
    {
        fs::write(&icon_svg_path, ICON_SVG_BYTES).ok()?;
        icons_updated = true;
    }

    let desktop_contents = format!(
        "[Desktop Entry]\n\
         Type=Application\n\
         Version=1.0\n\
         Name=KSE Aero\n\
         GenericName=3D Aerodynamic Studio\n\
         Comment=3D Panel-Vortex Aerodynamic Solver, OpenGL Viewer, Section Slicer, and Polar Studio\n\
         Exec=\"{exe_str}\" %f\n\
         Icon=kse-aero\n\
         Terminal=false\n\
         Categories=Science;Engineering;Physics;\n\
         StartupWMClass=kse-aero\n"
    );

    let desktop_updated = fs::read_to_string(&desktop_path)
        .map(|existing| existing != desktop_contents)
        .unwrap_or(true);
    if desktop_updated {
        fs::write(&desktop_path, desktop_contents).ok()?;
    }

    if icons_updated {
        let _ = Command::new("gtk-update-icon-cache")
            .args(["-f", "-t"])
            .arg(&hicolor_dir)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
    }
    if desktop_updated {
        let _ = Command::new("update-desktop-database")
            .arg(&apps_dir)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
    }

    // Bind GNOME Files (Nautilus) custom-icon metadata directly on the binary so the executable
    // displays the KSE Aero icon inside file managers and keeps it across rebuilds.
    if let Some(icon_256_str) = icon_256_path.to_str() {
        let icon_uri = format!("file://{icon_256_str}");
        let _ = Command::new("gio")
            .args(["set", "-t", "string", exe_str, "metadata::custom-icon", &icon_uri])
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
    }

    Some(())
}

/// Decode the embedded `KSE Aero` application icon into `Arc<egui::IconData>`
/// with a guaranteed zero-panic fallback.
pub fn app_icon_data() -> Arc<IconData> {
    Arc::new(decode_embedded_icon().unwrap_or_else(fallback_procedural_icon))
}

fn decode_embedded_icon() -> Option<IconData> {
    let mut decoder = png::Decoder::new(Cursor::new(ICON_PNG_BYTES));
    decoder.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut reader = decoder.read_info().ok()?;
    let mut buf = vec![0_u8; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buf).ok()?;
    let raw = &buf[..info.buffer_size()];

    let rgba = match info.color_type {
        png::ColorType::Rgba => raw.to_vec(),
        png::ColorType::Rgb => {
            let mut out = Vec::with_capacity((info.width as usize) * (info.height as usize) * 4);
            for chunk in raw.as_chunks::<3>().0 {
                out.extend_from_slice(&[chunk[0], chunk[1], chunk[2], 255]);
            }
            out
        }
        _ => return None,
    };

    let expected = (info.width as usize)
        .checked_mul(info.height as usize)?
        .checked_mul(4)?;
    if rgba.len() != expected {
        return None;
    }

    Some(IconData {
        rgba,
        width: info.width,
        height: info.height,
    })
}

fn fallback_procedural_icon() -> IconData {
    let side: u32 = 64;
    let mut rgba = vec![0_u8; (side * side * 4) as usize];
    for y in 0..side {
        for x in 0..side {
            let idx = ((y * side + x) * 4) as usize;
            let dx = (x as f32 - 31.5).abs();
            let dy = (y as f32 - 31.5).abs();
            if dx < 28.0 && dy < 28.0 {
                rgba[idx] = 19;
                rgba[idx + 1] = 32;
                rgba[idx + 2] = 54;
                rgba[idx + 3] = 255;
            }
        }
    }
    IconData {
        rgba,
        width: side,
        height: side,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn embedded_app_icon_decodes_valid_rgba_dimensions() {
        let decoded = decode_embedded_icon().expect("embedded PNG must decode cleanly");
        assert_eq!(decoded.width, 256);
        assert_eq!(decoded.height, 256);
        assert_eq!(decoded.rgba.len(), 256 * 256 * 4);

        // Center pixel of the UAV fuselage must be opaque
        let center_alpha = decoded.rgba[(128 * 256 + 128) * 4 + 3];
        assert_eq!(center_alpha, 255);
    }

    #[test]
    fn area_downsampled_toolbar_icon_has_exact_dimensions_and_smooth_alpha() {
        let decoded = decode_embedded_icon().expect("embedded PNG must decode cleanly");
        let icon22 = downsample_rgba_area(&decoded.rgba, decoded.width, decoded.height, 22, 22);
        assert_eq!(icon22.len(), 22 * 22 * 4);

        // Exterior corner pixel (0, 0) outside rounded rect must be transparent or semi-transparent
        let corner_alpha = icon22[3];
        assert!(
            corner_alpha < 80,
            "rounded badge corner (0,0) should be anti-aliased transparent, got alpha={corner_alpha}"
        );

        // Center fuselage pixel (11, 11) must remain solid opaque and bright
        let center_idx = (11 * 22 + 11) * 4;
        assert_eq!(icon22[center_idx + 3], 255);
        let luma = (icon22[center_idx] as u32
            + icon22[center_idx + 1] as u32
            + icon22[center_idx + 2] as u32)
            / 3;
        assert!(
            luma > 130,
            "center fuselage pixel at (11,11) should remain bright metallic, got luma={luma}"
        );

        // Count intermediate anti-aliased border pixels (0 < alpha < 255)
        let smooth_edge_pixels = icon22
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|px| px[3] > 4 && px[3] < 251)
            .count();
        assert!(
            smooth_edge_pixels >= 12,
            "22x22 downsampled badge must have smooth anti-aliased perimeter alpha, got {smooth_edge_pixels}"
        );
    }
}
