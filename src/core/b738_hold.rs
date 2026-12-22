//! Airborne, clean-configuration hold for the stock X-Plane 737-800.
//! Experimental simulator gains for a level turn near 230 KIAS.

use crate::config::{ConfigBundle, PIDGains};
use crate::core::mission_manager::PilotCore;
use crate::core::profiles::{AxisSet, GuidanceProfile, ProfileContribution, ProfileTick};
use crate::types::{wrap_degrees_180, AircraftState, LateralMode, VerticalMode};

pub struct B738Hold {
    heading_deg: f64,
    altitude_ft: f64,
    speed_kt: f64,
    level_pitch_deg: f64,
    trim_throttle: f64,
}

impl B738Hold {
    pub fn new(heading_deg: f64, altitude_ft: f64, speed_kt: f64) -> Self {
        Self {
            heading_deg,
            altitude_ft,
            speed_kt,
            level_pitch_deg: 3.0,
            trim_throttle: 0.30,
        }
    }

    /// Inner-loop gains for the stock jet.
    /// The normal C172 pattern and offline model remain aircraft-specific.
    pub fn configure(cfg: &mut ConfigBundle) {
        cfg.performance.aircraft = "b738".into();
        cfg.performance.cruise_speed_kt = 230.0;
        cfg.performance.vso_landing_kt = 114.0;
        cfg.controllers.bank = PIDGains {
            kp: 0.046,
            kd: 0.042,
            ki: 0.004,
        };
        cfg.controllers.pitch = PIDGains {
            kp: 0.13,
            kd: 0.085,
            ki: 0.022,
        };
    }

    /// Rudder gains for the jet's takeoff and landing rolls.
    pub fn tune_rollout(core: &mut PilotCore) {
        core.rollout_controller.centerline_gain = 0.003;
        core.rollout_controller.track_gain = 0.06;
        core.rollout_controller.yaw_rate_gain = 0.045;
        core.rollout_controller.track_integrator_gain = 0.002;
    }
}

impl GuidanceProfile for B738Hold {
    fn name(&self) -> &'static str {
        "b738_hold"
    }
    fn owns(&self) -> AxisSet {
        AxisSet::ALL
    }
    fn contribute(&mut self, s: &AircraftState, dt: f64) -> ProfileTick {
        let bank = (1.6 * wrap_degrees_180(self.heading_deg - s.heading_deg)).clamp(-18.0, 18.0);
        let altitude_error = self.altitude_ft - s.alt_msl_ft;
        let speed_error = self.speed_kt - s.ias_kt;
        // Integrate out the trim offset. Vertical speed damps the altitude
        // loop. Limit the pitch correction during air-start transients.
        self.level_pitch_deg =
            (self.level_pitch_deg + 0.00065 * altitude_error * dt).clamp(-1., 7.);
        let pitch =
            self.level_pitch_deg + (0.017 * altitude_error - 0.0011 * s.vs_fpm).clamp(-4., 4.);
        self.trim_throttle = (self.trim_throttle + 0.0008 * speed_error * dt).clamp(0.15, 0.7);
        let throttle = (self.trim_throttle + 0.023 * speed_error).clamp(0.08, 0.88);
        ProfileTick::contribution_only(ProfileContribution {
            lateral_mode: Some(LateralMode::BankHold),
            target_heading_deg: Some(self.heading_deg),
            target_bank_deg: Some(bank),
            vertical_mode: Some(VerticalMode::PitchHold),
            target_pitch_deg: Some(pitch),
            target_altitude_ft: Some(self.altitude_ft),
            target_speed_kt: Some(self.speed_kt),
            throttle_limit: Some((throttle, throttle)),
            gear_down: Some(false),
            flaps_cmd: Some(0),
            ..Default::default()
        })
    }
}
