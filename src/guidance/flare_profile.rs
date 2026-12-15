//! Flare-phase pitch schedule.

use crate::config::FlareConfig;
use crate::types::{clamp, AircraftState};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Roundout {
    Powered,
    DeadStick,
}

impl Roundout {
    /// In a steep descent allow 1.5 s for the attitude and flight path to
    /// respond. Cap the lead so a sink spike cannot start a high flare.
    /// On a powered approach the transition also cuts power.
    /// Starting at 20 ft left the simulated C172 floating near 17 ft
    /// and losing airspeed. Only delay for the tested full-flap configuration.
    pub fn height_ft(self, config: &FlareConfig, state: &AircraftState) -> f64 {
        let nominal = config.roundout_height_ft;
        let sink_fps = -state.vs_fpm / 60.0;
        let floor = if self == Self::Powered && state.flap_index == 30 {
            // Keep at least 40% of the configured roundout-to-flare band.
            let low = config.flare_start_ft + 0.4 * (nominal - config.flare_start_ft);
            (2.25 * sink_fps).clamp(low, nominal)
        } else {
            nominal
        };
        (1.5 * sink_fps).clamp(floor, nominal + 5.0)
    }

    /// A powered, full-flap final arrives with residual thrust. An
    /// immediate pitch-up to the glide attitude can arrest the descent
    /// well above the runway. Blend into the flare's 1° base instead.
    pub fn pitch_deg(self, config: &FlareConfig, state: &AircraftState) -> f64 {
        let agl = state.landing_agl_ft();
        let glide = 1.5 + (config.roundout_height_ft - agl).max(0.0) * 0.08;
        if self == Self::DeadStick || state.flap_index != 30 {
            return glide;
        }
        let above_flare = (agl - config.flare_start_ft).max(0.0);
        let shallow = (1.0 - 0.35 * above_flare).max(-1.0);
        let steep = ((-state.vs_fpm - 450.0) / 250.0).clamp(0.0, 1.0);
        shallow + steep * (glide - shallow)
    }
}

#[derive(Debug, Clone)]
pub struct FlareController {
    pub config: FlareConfig,
}

impl FlareController {
    pub fn new(config: FlareConfig) -> Self {
        Self { config }
    }

    pub fn target_pitch_deg(&self, alt_agl_ft: f64, sink_rate_fpm: f64, ias_error_kt: f64) -> f64 {
        // Lower base + gentler ramp keep the aircraft settling through the
        // flare instead of leveling off. The old 2.5° base pitched up
        // immediately at flare-start and held the plane in ground effect
        // for 800+ ft of float. 1.0° base with a 3.5° ramp peaks at ~4.5°
        // at touchdown, matching real C172 technique.
        let ratio = clamp(
            (self.config.flare_start_ft - alt_agl_ft) / self.config.flare_start_ft,
            0.0,
            1.0,
        );
        let sink_bias = clamp(((-sink_rate_fpm) - 200.0) / 250.0, 0.0, 2.0);
        // Fast: raise the nose a little more to bleed it off. Slow: never
        // lower it this close to the ground; that only drives the
        // aircraft onto the runway (a live X-Plane landing arrived at
        // the flare 10 kt slow and sank in at -430 fpm).
        let speed_bias = clamp(-ias_error_kt * 0.12, 0.0, 1.0);
        let pitch = 1.0 + ratio * 3.5 + sink_bias + speed_bias;
        clamp(pitch, 0.5, self.config.max_flare_pitch_deg)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::load_default_config_bundle;

    #[test]
    fn powered_roundout_eases_into_flare_and_retains_steep_response() {
        let config = load_default_config_bundle().flare;
        let mut s = AircraftState::synthetic_default();
        s.flap_index = 30;
        s.vs_fpm = -360.;
        s.alt_radio_agl_ft = Some(14.);
        let shallow = Roundout::Powered.pitch_deg(&config, &s);
        assert!(shallow < 0.);
        s.alt_radio_agl_ft = Some(10.);
        assert_eq!(Roundout::Powered.pitch_deg(&config, &s), 1.);
        s.alt_radio_agl_ft = Some(14.);
        let glide = Roundout::DeadStick.pitch_deg(&config, &s);
        assert!((glide - 1.98).abs() < 1e-6);
        s.vs_fpm = -600.;
        let intermediate = Roundout::Powered.pitch_deg(&config, &s);
        assert!(shallow < intermediate && intermediate < glide);
        s.vs_fpm = -850.;
        assert!((Roundout::Powered.pitch_deg(&config, &s) - glide).abs() < 1e-6);
    }
}
