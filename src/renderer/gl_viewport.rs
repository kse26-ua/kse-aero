//! OpenGL 3.3 Core (`glow`) renderer integrated with `eframe` / `egui_glow`
//! via `egui::PaintCallback`, including shader-based anti-aliased isolines and
//! `.PNG` / OS Clipboard framebuffer capture.

use std::fs::File;
use std::io::BufWriter;
use std::path::{Path, PathBuf};

use glow::HasContext;

use crate::dialogs::copy_rgba_to_clipboard;
use crate::renderer::mesh_gpu::{LineVertex, PanelVertex};

const PANEL_VERT_SRC: &str = r#"#version 330 core
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec3 a_normal;
layout(location = 2) in vec3 a_color;
layout(location = 3) in float a_scalar;
layout(location = 4) in float a_highlight;

uniform mat4 u_mvp;

out vec3 v_normal;
out vec3 v_color;
out float v_scalar;
out float v_highlight;

void main() {
    gl_Position = u_mvp * vec4(a_pos, 1.0);
    v_normal = a_normal;
    v_color = a_color;
    v_scalar = a_scalar;
    v_highlight = a_highlight;
}
"#;

const PANEL_FRAG_SRC: &str = r#"#version 330 core
in vec3 v_normal;
in vec3 v_color;
in float v_scalar;
in float v_highlight;

uniform vec3 u_eye_dir;
uniform int u_lighting;
uniform int u_isolines;
uniform float u_iso_levels;

out vec4 frag_color;

void main() {
    vec3 col = v_color;

    if (u_lighting != 0) {
        vec3 V = normalize(u_eye_dir);
        vec3 n = normalize(v_normal);
        if (dot(n, V) < 0.0) {
            n = -n;
        }
        vec3 key_dir = normalize(vec3(-0.38, 0.82, 0.43));
        vec3 fill_dir = normalize(vec3(0.60, -0.25, -0.76));
        float diff = max(dot(n, key_dir), 0.0);
        float fill = max(dot(n, fill_dir), 0.0);
        float hemi = 0.5 + 0.5 * n.y;
        float rim = 1.0 - max(dot(n, V), 0.0);
        vec3 H = normalize(key_dir + V);
        float spec = pow(max(dot(n, H), 0.0), 30.0) * 0.22;
        float shade = 0.28 + 0.54 * diff + 0.12 * fill + 0.10 * hemi + 0.04 * rim * rim;
        col = clamp(col * shade + vec3(spec), 0.0, 1.0);
    }

    if (u_isolines != 0) {
        float scaled = v_scalar * max(u_iso_levels, 2.0);
        float dist = abs(fract(scaled - 0.5) - 0.5);
        float fw = max(fwidth(scaled), 1.0e-4);
        float line_alpha = 1.0 - smoothstep(0.0, 1.35 * fw, dist);
        col = mix(col, vec3(0.05, 0.06, 0.08), 0.76 * line_alpha);
    }

    if (v_highlight > 0.8) {
        col = mix(col, vec3(1.0, 0.90, 0.20), 0.45);
    } else if (v_highlight > 0.1) {
        col = mix(col, vec3(0.95, 0.97, 1.0), 0.16);
    }

    frag_color = vec4(col, 1.0);
}
"#;

const LINE_VERT_SRC: &str = r#"#version 330 core
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec4 a_color;

uniform mat4 u_mvp;

out vec4 v_color;

void main() {
    gl_Position = u_mvp * vec4(a_pos, 1.0);
    v_color = a_color;
}
"#;

const LINE_FRAG_SRC: &str = r#"#version 330 core
in vec4 v_color;
out vec4 frag_color;

void main() {
    frag_color = v_color;
}
"#;

/// Requested framebuffer raster capture action executed at the end of a 3D GL draw pass.
#[derive(Debug, Clone)]
pub enum FrameCaptureRequest {
    SavePng(PathBuf),
    CopyToClipboard,
}

/// Persistent OpenGL GPU resources owned inside `Arc<Mutex<GlViewportRenderer>>`.
pub struct GlViewportRenderer {
    panel_prog: glow::Program,
    panel_vao: glow::VertexArray,
    panel_vbo: glow::Buffer,
    line_prog: glow::Program,
    line_vao: glow::VertexArray,
    line_vbo: glow::Buffer,
    tri_count: i32,
    line_count: i32,
    /// Status/error message produced by the most recent framebuffer capture request.
    pub last_capture_result: Option<Result<String, String>>,
}

/// Per-frame draw parameters passed into `GlViewportRenderer::paint`.
#[derive(Clone)]
pub struct GlPaintParams {
    pub mvp: [f32; 16],
    pub eye_dir: [f32; 3],
    pub bg_color: [f32; 4],
    pub lighting: bool,
    pub show_isolines: bool,
    pub isoline_levels: f32,
    pub viewport_px: [i32; 4],
}

impl GlViewportRenderer {
    /// Compile GLSL programs and allocate VAOs/VBOs.
    pub fn new(gl: &glow::Context) -> Result<Self, String> {
        unsafe {
            let panel_prog = compile_program(gl, PANEL_VERT_SRC, PANEL_FRAG_SRC)?;
            let line_prog = compile_program(gl, LINE_VERT_SRC, LINE_FRAG_SRC)?;

            let panel_vao = gl
                .create_vertex_array()
                .map_err(|e| format!("create panel VAO: {e}"))?;
            let panel_vbo = gl
                .create_buffer()
                .map_err(|e| format!("create panel VBO: {e}"))?;

            gl.bind_vertex_array(Some(panel_vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(panel_vbo));
            let stride = std::mem::size_of::<PanelVertex>() as i32;
            gl.enable_vertex_attrib_array(0);
            gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, stride, 0);
            gl.enable_vertex_attrib_array(1);
            gl.vertex_attrib_pointer_f32(1, 3, glow::FLOAT, false, stride, 12);
            gl.enable_vertex_attrib_array(2);
            gl.vertex_attrib_pointer_f32(2, 3, glow::FLOAT, false, stride, 24);
            gl.enable_vertex_attrib_array(3);
            gl.vertex_attrib_pointer_f32(3, 1, glow::FLOAT, false, stride, 36);
            gl.enable_vertex_attrib_array(4);
            gl.vertex_attrib_pointer_f32(4, 1, glow::FLOAT, false, stride, 40);

            let line_vao = gl
                .create_vertex_array()
                .map_err(|e| format!("create line VAO: {e}"))?;
            let line_vbo = gl
                .create_buffer()
                .map_err(|e| format!("create line VBO: {e}"))?;

            gl.bind_vertex_array(Some(line_vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(line_vbo));
            let l_stride = std::mem::size_of::<LineVertex>() as i32;
            gl.enable_vertex_attrib_array(0);
            gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, l_stride, 0);
            gl.enable_vertex_attrib_array(1);
            gl.vertex_attrib_pointer_f32(1, 4, glow::FLOAT, false, l_stride, 12);

            gl.bind_vertex_array(None);
            gl.bind_buffer(glow::ARRAY_BUFFER, None);

            Ok(Self {
                panel_prog,
                panel_vao,
                panel_vbo,
                line_prog,
                line_vao,
                line_vbo,
                tri_count: 0,
                line_count: 0,
                last_capture_result: None,
            })
        }
    }

    /// Upload rebuilt triangle and line vertex arrays to GPU VBOs.
    pub fn upload(&mut self, gl: &glow::Context, tris: &[PanelVertex], lines: &[LineVertex]) {
        unsafe {
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.panel_vbo));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, cast_slice_bytes(tris), glow::DYNAMIC_DRAW);
            self.tri_count = tris.len() as i32;

            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.line_vbo));
            gl.buffer_data_u8_slice(
                glow::ARRAY_BUFFER,
                cast_slice_bytes(lines),
                glow::DYNAMIC_DRAW,
            );
            self.line_count = lines.len() as i32;

            gl.bind_buffer(glow::ARRAY_BUFFER, None);
        }
    }

    /// Render the 3D scene inside the `egui` clip/viewport rect and optionally capture raster output.
    pub fn paint(
        &mut self,
        gl: &glow::Context,
        params: &GlPaintParams,
        capture: Option<&FrameCaptureRequest>,
    ) {
        unsafe {
            let [vx, vy, vw, vh] = params.viewport_px;
            if vw <= 1 || vh <= 1 {
                return;
            }

            gl.enable(glow::SCISSOR_TEST);
            gl.scissor(vx, vy, vw, vh);
            gl.viewport(vx, vy, vw, vh);

            gl.clear_color(
                params.bg_color[0],
                params.bg_color[1],
                params.bg_color[2],
                params.bg_color[3],
            );
            gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);

            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LEQUAL);
            gl.disable(glow::CULL_FACE);

            if self.tri_count > 0 {
                gl.enable(glow::POLYGON_OFFSET_FILL);
                gl.polygon_offset(1.0, 1.0);

                gl.use_program(Some(self.panel_prog));
                if let Some(loc) = gl.get_uniform_location(self.panel_prog, "u_mvp") {
                    gl.uniform_matrix_4_f32_slice(Some(&loc), false, &params.mvp);
                }
                if let Some(loc) = gl.get_uniform_location(self.panel_prog, "u_eye_dir") {
                    gl.uniform_3_f32_slice(Some(&loc), &params.eye_dir);
                }
                if let Some(loc) = gl.get_uniform_location(self.panel_prog, "u_lighting") {
                    gl.uniform_1_i32(Some(&loc), i32::from(params.lighting));
                }
                if let Some(loc) = gl.get_uniform_location(self.panel_prog, "u_isolines") {
                    gl.uniform_1_i32(Some(&loc), i32::from(params.show_isolines));
                }
                if let Some(loc) = gl.get_uniform_location(self.panel_prog, "u_iso_levels") {
                    gl.uniform_1_f32(Some(&loc), params.isoline_levels);
                }

                gl.bind_vertex_array(Some(self.panel_vao));
                gl.draw_arrays(glow::TRIANGLES, 0, self.tri_count);
                gl.disable(glow::POLYGON_OFFSET_FILL);
            }

            if self.line_count > 0 {
                gl.enable(glow::BLEND);
                gl.blend_func(glow::SRC_ALPHA, glow::ONE_MINUS_SRC_ALPHA);

                gl.use_program(Some(self.line_prog));
                if let Some(loc) = gl.get_uniform_location(self.line_prog, "u_mvp") {
                    gl.uniform_matrix_4_f32_slice(Some(&loc), false, &params.mvp);
                }
                gl.bind_vertex_array(Some(self.line_vao));
                gl.draw_arrays(glow::LINES, 0, self.line_count);
            }

            if let Some(req) = capture {
                self.last_capture_result = Some(execute_frame_capture(gl, vx, vy, vw, vh, req));
            }

            gl.bind_vertex_array(None);
            gl.use_program(None);
            gl.disable(glow::DEPTH_TEST);
        }
    }

    pub fn destroy(&self, gl: &glow::Context) {
        unsafe {
            gl.delete_program(self.panel_prog);
            gl.delete_vertex_array(self.panel_vao);
            gl.delete_buffer(self.panel_vbo);
            gl.delete_program(self.line_prog);
            gl.delete_vertex_array(self.line_vao);
            gl.delete_buffer(self.line_vbo);
        }
    }
}

unsafe fn compile_program(
    gl: &glow::Context,
    vert_src: &str,
    frag_src: &str,
) -> Result<glow::Program, String> {
    unsafe {
        let prog = gl
            .create_program()
            .map_err(|e| format!("create program: {e}"))?;
        let vs = compile_shader(gl, glow::VERTEX_SHADER, vert_src)?;
        let fs = compile_shader(gl, glow::FRAGMENT_SHADER, frag_src)?;
        gl.attach_shader(prog, vs);
        gl.attach_shader(prog, fs);
        gl.link_program(prog);
        let ok = gl.get_program_link_status(prog);
        let log = gl.get_program_info_log(prog);
        gl.detach_shader(prog, vs);
        gl.detach_shader(prog, fs);
        gl.delete_shader(vs);
        gl.delete_shader(fs);
        if !ok {
            gl.delete_program(prog);
            return Err(format!("GLSL link error: {log}"));
        }
        Ok(prog)
    }
}

unsafe fn compile_shader(
    gl: &glow::Context,
    shader_type: u32,
    src: &str,
) -> Result<glow::Shader, String> {
    unsafe {
        let sh = gl
            .create_shader(shader_type)
            .map_err(|e| format!("create shader: {e}"))?;
        gl.shader_source(sh, src);
        gl.compile_shader(sh);
        if !gl.get_shader_compile_status(sh) {
            let log = gl.get_shader_info_log(sh);
            gl.delete_shader(sh);
            return Err(format!("GLSL compile error: {log}"));
        }
        Ok(sh)
    }
}

fn cast_slice_bytes<T>(slice: &[T]) -> &[u8] {
    if slice.is_empty() {
        &[]
    } else {
        unsafe {
            std::slice::from_raw_parts(
                slice.as_ptr() as *const u8,
                std::mem::size_of_val(slice),
            )
        }
    }
}

unsafe fn execute_frame_capture(
    gl: &glow::Context,
    vx: i32,
    vy: i32,
    vw: i32,
    vh: i32,
    req: &FrameCaptureRequest,
) -> Result<String, String> {
    let w = vw.max(1) as usize;
    let h = vh.max(1) as usize;
    let mut raw_bottom_up = vec![0_u8; w * h * 4];
    unsafe {
        gl.pixel_store_i32(glow::PACK_ALIGNMENT, 1);
        gl.read_pixels(
            vx,
            vy,
            vw,
            vh,
            glow::RGBA,
            glow::UNSIGNED_BYTE,
            glow::PixelPackData::Slice(Some(&mut raw_bottom_up)),
        );
    }

    // Flip OpenGL bottom-to-top rows into top-to-bottom RGBA8
    let row_bytes = w * 4;
    let mut top_down = vec![0_u8; raw_bottom_up.len()];
    for y in 0..h {
        let src = (h - 1 - y) * row_bytes;
        let dst = y * row_bytes;
        top_down[dst..dst + row_bytes].copy_from_slice(&raw_bottom_up[src..src + row_bytes]);
    }

    match req {
        FrameCaptureRequest::SavePng(path) => {
            write_rgba_png(path, w as u32, h as u32, &top_down)?;
            Ok(format!("Saved PNG screenshot: {}", path.display()))
        }
        FrameCaptureRequest::CopyToClipboard => {
            copy_rgba_to_clipboard(w, h, &top_down)?;
            Ok(format!("Copied 3D render ({w}x{h}) to clipboard"))
        }
    }
}

/// Write an RGBA8 top-down buffer as a PNG image.
pub fn write_rgba_png(path: &Path, width: u32, height: u32, rgba_top_down: &[u8]) -> Result<(), String> {
    let file = File::create(path).map_err(|e| format!("Failed to create PNG {}: {e}", path.display()))?;
    let mut encoder = png::Encoder::new(BufWriter::new(file), width, height);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder
        .write_header()
        .map_err(|e| format!("PNG header error: {e}"))?;
    writer
        .write_image_data(rgba_top_down)
        .map_err(|e| format!("PNG write error: {e}"))?;
    Ok(())
}
