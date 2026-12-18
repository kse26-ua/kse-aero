//! 3D turntable / arcball camera with Perspective & Orthographic projections
//! and screen-to-world ray unprojection for exact 3D panel picking.
//!
//! Uses Pansym98 aircraft body axes: `+X` aft, `+Y` up, `+Z` starboard wingtip.

use std::f32::consts::{FRAC_PI_2, PI};

/// Standard engineering camera view presets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraPreset {
    Isometric,
    TopXZ,
    BottomXZ,
    SideXY,
    FrontYZ,
    RearYZ,
}

/// Interactive 3D orbit camera state.
#[derive(Debug, Clone)]
pub struct OrbitCamera {
    pub target: [f32; 3],
    pub distance: f32,
    pub yaw: f32,
    pub pitch: f32,
    pub roll: f32,
    pub fov_y_rad: f32,
    pub orthographic: bool,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self {
            target: [0.5, 0.0, 0.0],
            distance: 5.0,
            // Front-starboard-above 3/4 aerospace view showcasing leading-edge 3D curvature & planform
            yaw: -2.34,
            pitch: 0.35,
            roll: 0.0,
            fov_y_rad: 36.0_f32.to_radians(),
            orthographic: false,
        }
    }
}

impl OrbitCamera {
    pub fn apply_preset(&mut self, preset: CameraPreset) {
        self.roll = 0.0;
        match preset {
            CameraPreset::Isometric => {
                self.yaw = -2.34;
                self.pitch = 0.35;
            }
            CameraPreset::TopXZ => {
                self.yaw = -FRAC_PI_2;
                self.pitch = 1.53;
            }
            CameraPreset::BottomXZ => {
                self.yaw = -FRAC_PI_2;
                self.pitch = -1.53;
            }
            CameraPreset::SideXY => {
                self.yaw = FRAC_PI_2;
                self.pitch = 0.0;
            }
            CameraPreset::FrontYZ => {
                self.yaw = PI;
                self.pitch = 0.0;
            }
            CameraPreset::RearYZ => {
                self.yaw = 0.0;
                self.pitch = 0.0;
            }
        }
    }

    /// Frame an axis-aligned bounding box `[bmin, bmax]` cleanly inside a default widescreen viewport.
    pub fn fit_bounds(&mut self, bmin: [f32; 3], bmax: [f32; 3]) {
        self.fit_bounds_aspect(bmin, bmax, 1.72);
    }

    /// Aspect-aware 8-corner view-space camera framing so high-aspect-ratio wings fill ~82%
    /// of the viewport width/height without being pushed 2x too far back by vertical FOV alone.
    pub fn fit_bounds_aspect(&mut self, bmin: [f32; 3], bmax: [f32; 3], aspect: f32) {
        self.target = [
            0.5 * (bmin[0] + bmax[0]),
            0.5 * (bmin[1] + bmax[1]),
            0.5 * (bmin[2] + bmax[2]),
        ];

        let aspect = aspect.clamp(0.4, 4.0);
        let half_tan_y = (0.5 * self.fov_y_rad).tan().max(0.15);
        let half_tan_x = (half_tan_y * aspect).max(0.15);

        // Compute camera view basis vectors independent of current distance
        let cp = self.pitch.cos();
        let sp = self.pitch.sin();
        let cy = self.yaw.cos();
        let sy = self.yaw.sin();
        let fwd = normalize3([-cp * cy, -sp, -cp * sy]);
        let right0 = normalize3(cross3(fwd, [0.0, 1.0, 0.0]));
        let up0 = cross3(right0, fwd);
        let (sr, cr) = self.roll.sin_cos();
        let right = add3(scale3(right0, cr), scale3(up0, sr));
        let up = sub3(scale3(up0, cr), scale3(right0, sr));

        let xs = [bmin[0], bmax[0]];
        let ys = [bmin[1], bmax[1]];
        let zs = [bmin[2], bmax[2]];
        let mut req_dist = 0.35_f32;

        for &x in &xs {
            for &y in &ys {
                for &z in &zs {
                    let rel = sub3([x, y, z], self.target);
                    let rx = dot3(rel, right).abs();
                    let ry = dot3(rel, up).abs();
                    let depth_toward_cam = -dot3(rel, fwd);
                    let d_x = rx / half_tan_x * 1.16 + depth_toward_cam;
                    let d_y = ry / half_tan_y * 1.18 + depth_toward_cam;
                    req_dist = req_dist.max(d_x).max(d_y);
                }
            }
        }

        // Guard against degenerate flat single-point bounds
        let dx = bmax[0] - bmin[0];
        let dy = bmax[1] - bmin[1];
        let dz = bmax[2] - bmin[2];
        let min_radius_dist = 0.35 * (dx * dx + dy * dy + dz * dz).sqrt() / half_tan_x;
        self.distance = req_dist.max(min_radius_dist).clamp(0.35, 5000.0);
    }

    /// Camera eye position in world space.
    pub fn eye(&self) -> [f32; 3] {
        let cp = self.pitch.cos();
        let sp = self.pitch.sin();
        let cy = self.yaw.cos();
        let sy = self.yaw.sin();
        [
            self.target[0] + self.distance * cp * cy,
            self.target[1] + self.distance * sp,
            self.target[2] + self.distance * cp * sy,
        ]
    }

    pub fn orbit(&mut self, delta_x: f32, delta_y: f32) {
        self.yaw += delta_x * 0.0085;
        self.pitch = (self.pitch + delta_y * 0.0085).clamp(-1.54, 1.54);
    }

    pub fn pan(&mut self, delta_x: f32, delta_y: f32, viewport_h: f32) {
        let eye = self.eye();
        let fwd = normalize3(sub3(self.target, eye));
        let world_up = [0.0_f32, 1.0, 0.0];
        let right = normalize3(cross3(fwd, world_up));
        let up = normalize3(cross3(right, fwd));

        let scale = 2.0 * self.distance * (0.5 * self.fov_y_rad).tan() / viewport_h.max(64.0);
        let shift = add3(scale3(right, -delta_x * scale), scale3(up, delta_y * scale));
        self.target = add3(self.target, shift);
    }

    pub fn zoom(&mut self, scroll_factor: f32) {
        self.distance = (self.distance * scroll_factor).clamp(0.15, 10000.0);
    }

    /// Return `(rot_x_roll_deg, rot_y_yaw_deg, rot_z_pitch_deg)` for the `Set User View` dialog.
    pub fn user_angles_deg(&self) -> [f32; 3] {
        [
            self.roll.to_degrees(),
            self.yaw.to_degrees(),
            self.pitch.to_degrees(),
        ]
    }

    /// Apply exact Euler view angles in degrees (`Set User View`).
    pub fn set_user_angles_deg(&mut self, angles_deg: [f32; 3]) {
        self.roll = angles_deg[0].to_radians();
        self.yaw = angles_deg[1].to_radians();
        self.pitch = angles_deg[2].to_radians().clamp(-1.54, 1.54);
    }

    /// Column-major `4x4` `View` matrix for OpenGL.
    pub fn view_matrix(&self) -> [f32; 16] {
        look_at_rh_rolled(self.eye(), self.target, [0.0, 1.0, 0.0], self.roll)
    }

    /// Column-major `4x4` `Projection` matrix for OpenGL.
    pub fn proj_matrix(&self, aspect: f32) -> [f32; 16] {
        let aspect = aspect.max(0.05);
        let near = (self.distance * 0.005).clamp(1.0e-3, 1.0);
        let far = (self.distance * 25.0).max(100.0);
        if self.orthographic {
            let half_h = self.distance * (0.5 * self.fov_y_rad).tan();
            let half_w = half_h * aspect;
            ortho_rh(-half_w, half_w, -half_h, half_h, near, far)
        } else {
            perspective_rh(self.fov_y_rad, aspect, near, far)
        }
    }

    /// Combined column-major `Proj * View` matrix.
    pub fn view_proj_matrix(&self, aspect: f32) -> [f32; 16] {
        mul_mat4(self.proj_matrix(aspect), self.view_matrix())
    }

    /// Unproject a 2D pixel coordinate `(px, py)` inside `viewport = [x, y, w, h]`
    /// (top-left origin, matching `egui` screen coordinates) into a world-space ray `(origin, unit_dir)`.
    pub fn unproject_ray(&self, pixel: [f32; 2], viewport: [f32; 4]) -> Option<([f32; 3], [f32; 3])> {
        let [vx, vy, vw, vh] = viewport;
        if vw < 2.0 || vh < 2.0 {
            return None;
        }
        let ndc_x = 2.0 * (pixel[0] - vx) / vw - 1.0;
        let ndc_y = 1.0 - 2.0 * (pixel[1] - vy) / vh;

        let vp = self.view_proj_matrix(vw / vh);
        let inv_vp = invert_mat4(&vp)?;

        let p_near = transform_point4(&inv_vp, [ndc_x, ndc_y, -1.0]);
        let p_far = transform_point4(&inv_vp, [ndc_x, ndc_y, 1.0]);
        let dir = normalize3(sub3(p_far, p_near));
        Some((p_near, dir))
    }

    /// Project a 3D world point to 2D `egui` screen coordinates `[x, y]` inside `viewport`.
    pub fn project_to_screen(&self, pt: [f32; 3], viewport: [f32; 4]) -> Option<[f32; 2]> {
        let [vx, vy, vw, vh] = viewport;
        let vp = self.view_proj_matrix((vw / vh).max(0.05));
        let clip_x = vp[0] * pt[0] + vp[4] * pt[1] + vp[8] * pt[2] + vp[12];
        let clip_y = vp[1] * pt[0] + vp[5] * pt[1] + vp[9] * pt[2] + vp[13];
        let clip_w = vp[3] * pt[0] + vp[7] * pt[1] + vp[11] * pt[2] + vp[15];
        if clip_w <= 1.0e-6 {
            return None;
        }
        let ndc_x = clip_x / clip_w;
        let ndc_y = clip_y / clip_w;
        Some([
            vx + (ndc_x * 0.5 + 0.5) * vw,
            vy + (0.5 - ndc_y * 0.5) * vh,
        ])
    }
}

#[inline]
pub fn add3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
pub fn sub3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
pub fn scale3(a: [f32; 3], s: f32) -> [f32; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
pub fn dot3(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
pub fn normalize3(v: [f32; 3]) -> [f32; 3] {
    let n = dot3(v, v).sqrt();
    if n > 1.0e-12 {
        [v[0] / n, v[1] / n, v[2] / n]
    } else {
        [0.0, 0.0, 1.0]
    }
}

fn look_at_rh_rolled(eye: [f32; 3], center: [f32; 3], up: [f32; 3], roll: f32) -> [f32; 16] {
    let f = normalize3(sub3(center, eye));
    let s0 = normalize3(cross3(f, up));
    let u0 = cross3(s0, f);
    let (sr, cr) = roll.sin_cos();
    let s = add3(scale3(s0, cr), scale3(u0, sr));
    let u = sub3(scale3(u0, cr), scale3(s0, sr));

    [
        s[0],
        u[0],
        -f[0],
        0.0,
        s[1],
        u[1],
        -f[1],
        0.0,
        s[2],
        u[2],
        -f[2],
        0.0,
        -dot3(s, eye),
        -dot3(u, eye),
        dot3(f, eye),
        1.0,
    ]
}

fn perspective_rh(fov_y: f32, aspect: f32, near: f32, far: f32) -> [f32; 16] {
    let f = 1.0 / (0.5 * fov_y).tan();
    let nf = 1.0 / (near - far);
    [
        f / aspect,
        0.0,
        0.0,
        0.0,
        0.0,
        f,
        0.0,
        0.0,
        0.0,
        0.0,
        (far + near) * nf,
        -1.0,
        0.0,
        0.0,
        2.0 * far * near * nf,
        0.0,
    ]
}

fn ortho_rh(left: f32, right: f32, bottom: f32, top: f32, near: f32, far: f32) -> [f32; 16] {
    let rl = 1.0 / (right - left);
    let tb = 1.0 / (top - bottom);
    let fn_ = 1.0 / (far - near);
    [
        2.0 * rl,
        0.0,
        0.0,
        0.0,
        0.0,
        2.0 * tb,
        0.0,
        0.0,
        0.0,
        0.0,
        -2.0 * fn_,
        0.0,
        -(right + left) * rl,
        -(top + bottom) * tb,
        -(far + near) * fn_,
        1.0,
    ]
}

fn mul_mat4(a: [f32; 16], b: [f32; 16]) -> [f32; 16] {
    let mut out = [0.0_f32; 16];
    for col in 0..4 {
        for row in 0..4 {
            let mut sum = 0.0;
            for k in 0..4 {
                sum += a[k * 4 + row] * b[col * 4 + k];
            }
            out[col * 4 + row] = sum;
        }
    }
    out
}

fn transform_point4(m: &[f32; 16], p: [f32; 3]) -> [f32; 3] {
    let x = m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12];
    let y = m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13];
    let z = m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14];
    let w = (m[3] * p[0] + m[7] * p[1] + m[11] * p[2] + m[15]).max(1.0e-8);
    [x / w, y / w, z / w]
}

fn invert_mat4(m: &[f32; 16]) -> Option<[f32; 16]> {
    let mut inv = [0.0_f32; 16];
    inv[0] = m[5] * m[10] * m[15] - m[5] * m[11] * m[14] - m[9] * m[6] * m[15]
        + m[9] * m[7] * m[14] + m[13] * m[6] * m[11] - m[13] * m[7] * m[10];
    inv[4] = -m[4] * m[10] * m[15] + m[4] * m[11] * m[14] + m[8] * m[6] * m[15]
        - m[8] * m[7] * m[14] - m[12] * m[6] * m[11] + m[12] * m[7] * m[10];
    inv[8] = m[4] * m[9] * m[15] - m[4] * m[11] * m[13] - m[8] * m[5] * m[15]
        + m[8] * m[7] * m[13] + m[12] * m[5] * m[11] - m[12] * m[7] * m[9];
    inv[12] = -m[4] * m[9] * m[14] + m[4] * m[10] * m[13] + m[8] * m[5] * m[14]
        - m[8] * m[6] * m[13] - m[12] * m[5] * m[10] + m[12] * m[6] * m[9];

    inv[1] = -m[1] * m[10] * m[15] + m[1] * m[11] * m[14] + m[9] * m[2] * m[15]
        - m[9] * m[3] * m[14] - m[13] * m[2] * m[11] + m[13] * m[3] * m[10];
    inv[5] = m[0] * m[10] * m[15] - m[0] * m[11] * m[14] - m[8] * m[2] * m[15]
        + m[8] * m[3] * m[14] + m[12] * m[2] * m[11] - m[12] * m[3] * m[10];
    inv[9] = -m[0] * m[9] * m[15] + m[0] * m[11] * m[13] + m[8] * m[1] * m[15]
        - m[8] * m[3] * m[13] - m[12] * m[1] * m[11] + m[12] * m[3] * m[9];
    inv[13] = m[0] * m[9] * m[14] - m[0] * m[10] * m[13] - m[8] * m[1] * m[14]
        + m[8] * m[2] * m[13] + m[12] * m[1] * m[10] - m[12] * m[2] * m[9];

    inv[2] = m[1] * m[6] * m[15] - m[1] * m[7] * m[14] - m[5] * m[2] * m[15]
        + m[5] * m[3] * m[14] + m[13] * m[2] * m[7] - m[13] * m[3] * m[6];
    inv[6] = -m[0] * m[6] * m[15] + m[0] * m[7] * m[14] + m[4] * m[2] * m[15]
        - m[4] * m[3] * m[14] - m[12] * m[2] * m[7] + m[12] * m[3] * m[6];
    inv[10] = m[0] * m[5] * m[15] - m[0] * m[7] * m[13] - m[4] * m[1] * m[15]
        + m[4] * m[3] * m[13] + m[12] * m[1] * m[7] - m[12] * m[3] * m[5];
    inv[14] = -m[0] * m[5] * m[14] + m[0] * m[6] * m[13] + m[4] * m[1] * m[14]
        - m[4] * m[2] * m[13] - m[12] * m[1] * m[6] + m[12] * m[2] * m[5];

    inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11]
        - m[5] * m[3] * m[10] - m[9] * m[2] * m[7] + m[9] * m[3] * m[6];
    inv[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11]
        + m[4] * m[3] * m[10] + m[8] * m[2] * m[7] - m[8] * m[3] * m[6];
    inv[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11]
        - m[4] * m[3] * m[9] - m[8] * m[1] * m[7] + m[8] * m[3] * m[5];
    inv[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10]
        + m[4] * m[2] * m[9] + m[8] * m[1] * m[6] - m[8] * m[2] * m[5];

    let det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
    if det.abs() < 1.0e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    for v in &mut inv {
        *v *= inv_det;
    }
    Some(inv)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn center_pixel_ray_hits_camera_target() {
        let cam = OrbitCamera {
            target: [1.2, -0.3, 0.8],
            ..OrbitCamera::default()
        };
        let vp = [0.0, 0.0, 800.0, 600.0];
        let (orig, dir) = cam.unproject_ray([400.0, 300.0], vp).expect("valid ray");
        let to_target = normalize3(sub3(cam.target, orig));
        let cos_angle = dot3(dir, to_target);
        assert!(
            cos_angle > 0.9999,
            "center ray should point straight at target, dot={cos_angle}"
        );

        let proj = cam.project_to_screen(cam.target, vp).expect("visible");
        assert!((proj[0] - 400.0).abs() < 1.0e-2);
        assert!((proj[1] - 300.0).abs() < 1.0e-2);
    }
}
