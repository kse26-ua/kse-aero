//! ICAO International Standard Atmosphere (ISA) calculator and 3D off-body streamline rake builder.
//!
//! Computes atmospheric thermodynamic properties `(T, p, rho, a, mu, nu)` from `-500 m` up to
//! `20,000 m`, derives Mach / true airspeed, dynamic pressure `q_inf`, and reference chord
//! Reynolds number `Re (10^6)`, and constructs ready-to-trace `lnT` streamline rakes aligned
//! with any loaded 3D aircraft mesh.

use pansym98::model::{AircraftMesh, StreamlineBandSpec};

/// Standard ISA atmospheric state at a given geometric altitude.
#[derive(Debug, Clone, Copy)]
pub struct IsaState {
    pub altitude_m: f64,
    pub temperature_k: f64,
    pub pressure_pa: f64,
    pub density_kg_m3: f64,
    pub speed_of_sound_mps: f64,
    pub dynamic_viscosity_pa_s: f64,
    pub kinematic_viscosity_m2_s: f64,
}

impl IsaState {
    /// Evaluate ICAO Standard Atmosphere (`-500..=20_000 m` troposphere + lower stratosphere)
    /// with Sutherland's law for air dynamic viscosity.
    pub fn at_altitude_m(altitude_m: f64) -> Self {
        const T0: f64 = 288.15;
        const P0: f64 = 101_325.0;
        const G0: f64 = 9.806_65;
        const R_AIR: f64 = 287.052_87;
        const GAMMA: f64 = 1.4;
        const LAPSE: f64 = 0.0065;
        const H_TROP: f64 = 11_000.0;
        const T_TROP: f64 = T0 - LAPSE * H_TROP; // 216.65 K

        let h = altitude_m.clamp(-500.0, 20_000.0);
        let (t, p) = if h <= H_TROP {
            let t = T0 - LAPSE * h;
            let p = P0 * (t / T0).powf(G0 / (LAPSE * R_AIR));
            (t, p)
        } else {
            let p_trop = P0 * (T_TROP / T0).powf(G0 / (LAPSE * R_AIR));
            let p = p_trop * (-G0 * (h - H_TROP) / (R_AIR * T_TROP)).exp();
            (T_TROP, p)
        };

        let rho = p / (R_AIR * t);
        let a = (GAMMA * R_AIR * t).sqrt();
        // Sutherland's formula for air dynamic viscosity (Pa*s)
        let mu = 1.458e-6 * t.powf(1.5) / (t + 110.4);
        let nu = mu / rho.max(1.0e-12);

        Self {
            altitude_m: h,
            temperature_k: t,
            pressure_pa: p,
            density_kg_m3: rho,
            speed_of_sound_mps: a,
            dynamic_viscosity_pa_s: mu,
            kinematic_viscosity_m2_s: nu,
        }
    }
}

/// Complete aerodynamic flight condition derived from ISA altitude, speed/Mach, and chord `Bk`.
#[derive(Debug, Clone, Copy)]
pub struct IsaFlightCondition {
    pub isa: IsaState,
    pub mach: f64,
    pub airspeed_mps: f64,
    pub dynamic_pressure_pa: f64,
    pub reynolds_millions: f64,
}

impl IsaFlightCondition {
    /// Compute flight condition from altitude (`m`), Mach number, and reference chord `Bk` (`m`).
    pub fn from_altitude_and_mach(altitude_m: f64, mach: f64, ref_chord_m: f64) -> Self {
        let isa = IsaState::at_altitude_m(altitude_m);
        let m = mach.clamp(0.0, 0.95);
        let v = m * isa.speed_of_sound_mps;
        let q = 0.5 * isa.density_kg_m3 * v * v;
        let chord = ref_chord_m.abs().max(1.0e-4);
        let re_m = (v * chord / isa.kinematic_viscosity_m2_s) / 1.0e6;
        Self {
            isa,
            mach: m,
            airspeed_mps: v,
            dynamic_pressure_pa: q,
            reynolds_millions: re_m,
        }
    }

    /// Compute flight condition from altitude (`m`), true airspeed (`m/s`), and reference chord `Bk` (`m`).
    pub fn from_altitude_and_speed(altitude_m: f64, airspeed_mps: f64, ref_chord_m: f64) -> Self {
        let isa = IsaState::at_altitude_m(altitude_m);
        let v = airspeed_mps.max(0.0);
        let m = (v / isa.speed_of_sound_mps.max(1.0)).clamp(0.0, 0.95);
        let q = 0.5 * isa.density_kg_m3 * v * v;
        let chord = ref_chord_m.abs().max(1.0e-4);
        let re_m = (v * chord / isa.kinematic_viscosity_m2_s) / 1.0e6;
        Self {
            isa,
            mach: m,
            airspeed_mps: v,
            dynamic_pressure_pa: q,
            reynolds_millions: re_m,
        }
    }
}

/// Built-in 3D off-body streamline seed rake presets (`lnT = 1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StreamlineRakePreset {
    WingtipVortex,
    FullSpanWing,
    HighLiftFlap,
}

impl StreamlineRakePreset {
    pub const ALL: [StreamlineRakePreset; 3] = [
        StreamlineRakePreset::WingtipVortex,
        StreamlineRakePreset::FullSpanWing,
        StreamlineRakePreset::HighLiftFlap,
    ];

    pub fn label(self) -> &'static str {
        match self {
            StreamlineRakePreset::WingtipVortex => "Wingtip Vortex Rake",
            StreamlineRakePreset::FullSpanWing => "Full-Span Wing Rake",
            StreamlineRakePreset::HighLiftFlap => "Inboard Flap & Slot Rake",
        }
    }
}

/// Construct a ready-to-trace `StreamlineBandSpec` (`lnT = 1`) scaled automatically to the
/// lifting wing geometry and axial bounds of `mesh`.
pub fn build_streamline_band_for_mesh(
    mesh: &AircraftMesh,
    preset: StreamlineRakePreset,
) -> StreamlineBandSpec {
    let mut x_min = f64::INFINITY;
    let mut x_max = f64::NEG_INFINITY;
    let mut wing_y_sum = 0.0_f64;
    let mut wing_y_cnt = 0usize;
    let mut z_max = 0.0_f64;
    let mut wing_x_le = f64::INFINITY;
    let mut wing_x_te = f64::NEG_INFINITY;

    for p in &mesh.panels {
        for c in &p.corners {
            x_min = x_min.min(c.x);
            x_max = x_max.max(c.x);
        }
    }
    for st in &mesh.strips {
        if st.kgss != 3 && st.fin < 1 {
            z_max = z_max.max(st.te_mid.z.abs());
            wing_y_sum += st.le_mid.y;
            wing_y_cnt += 1;
            wing_x_le = wing_x_le.min(st.le_mid.x);
            wing_x_te = wing_x_te.max(st.te_mid.x);
        }
    }

    if !x_min.is_finite() || !x_max.is_finite() {
        x_min = 0.0;
        x_max = 2.0;
    }
    let length = (x_max - x_min).max(0.5);
    let y_wing = if wing_y_cnt > 0 {
        wing_y_sum / (wing_y_cnt as f64)
    } else {
        0.0
    };
    let span = z_max.max(0.4);
    let chord_est = if wing_x_le.is_finite() && wing_x_te.is_finite() {
        (wing_x_te - wing_x_le).max(0.2)
    } else {
        0.5
    };

    let x_start = x_min - 0.12 * chord_est;
    let x_end = x_max + 0.45 * length;
    let dx_step = ((x_end - x_start) / 10.0).clamp(0.05, 1.5);

    let (y_init, z_init): (Vec<f64>, Vec<f64>) = match preset {
        StreamlineRakePreset::WingtipVortex => {
            // 7 streamlines clustered around the wingtip & winglet to reveal tip-vortex rollup
            let offsets_z = [0.76, 0.84, 0.90, 0.95, 0.99, 1.02, 0.94];
            let offsets_y = [0.06, 0.05, 0.04, 0.02, 0.00, 0.10, -0.05];
            (
                offsets_y.iter().map(|dy| y_wing + dy * chord_est).collect(),
                offsets_z.iter().map(|zf| zf * span).collect(),
            )
        }
        StreamlineRakePreset::FullSpanWing => {
            // 8 streamlines evenly spaced from inboard root to wingtip slightly above leading edge
            let n = 8usize;
            let mut ys = Vec::with_capacity(n);
            let mut zs = Vec::with_capacity(n);
            for i in 0..n {
                let frac = 0.12 + 0.86 * (i as f64) / ((n - 1) as f64);
                ys.push(y_wing + 0.05 * chord_est);
                zs.push(frac * span);
            }
            (ys, zs)
        }
        StreamlineRakePreset::HighLiftFlap => {
            // Vertical + spanwise rake through the inboard flap bay (Z = 22..52% span)
            let z_fracs = [0.22, 0.30, 0.36, 0.36, 0.36, 0.44, 0.52];
            let y_offs = [0.06, 0.06, 0.12, 0.03, -0.05, 0.05, 0.05];
            (
                y_offs.iter().map(|dy| y_wing + dy * chord_est).collect(),
                z_fracs.iter().map(|zf| zf * span).collect(),
            )
        }
    };

    StreamlineBandSpec {
        n_streamlines: y_init.len(),
        n_x_stations: 3,
        dir_sign: 1.0,
        x_start,
        x_end,
        dx_step,
        step_scale: 0.75,
        tol: 1.0e-3,
        y_init,
        z_init,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isa_standard_atmosphere_matches_icao_table_values() {
        let sl = IsaState::at_altitude_m(0.0);
        assert!((sl.temperature_k - 288.15).abs() < 1e-6);
        assert!((sl.pressure_pa - 101_325.0).abs() < 1.0);
        assert!((sl.density_kg_m3 - 1.225).abs() < 1e-3);
        assert!((sl.speed_of_sound_mps - 340.294).abs() < 0.05);

        let h4000 = IsaState::at_altitude_m(4000.0);
        assert!((h4000.temperature_k - 262.15).abs() < 1e-6);
        assert!((h4000.density_kg_m3 - 0.81935).abs() < 1e-3);

        let h11000 = IsaState::at_altitude_m(11_000.0);
        assert!((h11000.temperature_k - 216.65).abs() < 1e-6);
        assert!((h11000.density_kg_m3 - 0.3639).abs() < 1e-3);

        let h15000 = IsaState::at_altitude_m(15_000.0);
        assert!((h15000.temperature_k - 216.65).abs() < 1e-6);
        assert!(h15000.pressure_pa < h11000.pressure_pa);
    }

    #[test]
    fn isa_flight_condition_computes_consistent_reynolds_and_dynamic_pressure() {
        // Sea level, M = 0.30, chord = 1.0 m -> V ~= 102.09 m/s, Re ~= 6.99e6
        let cond = IsaFlightCondition::from_altitude_and_mach(0.0, 0.30, 1.0);
        assert!((cond.airspeed_mps - 102.09).abs() < 0.2);
        assert!((cond.dynamic_pressure_pa - 6383.0).abs() < 20.0);
        assert!((cond.reynolds_millions - 6.99).abs() < 0.1);

        let roundtrip = IsaFlightCondition::from_altitude_and_speed(0.0, cond.airspeed_mps, 1.0);
        assert!((roundtrip.mach - 0.30).abs() < 1e-5);
        assert!((roundtrip.reynolds_millions - cond.reynolds_millions).abs() < 1e-5);
    }
}
