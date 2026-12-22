//! Experimental C172 ILS tracking for a short, nearly aligned intercept.
//! Feed one validated NAV1 observation per tick. The caller owns the
//! altitude floor and terminates the test if the signal drops out.

use crate::core::profiles::{AxisSet, GuidanceProfile, ProfileContribution, ProfileTick};
use crate::types::{wrap_degrees_180, AircraftState, FlightPhase, LateralMode, VerticalMode};

#[derive(Debug, Clone, Copy)]
pub struct Needles {
    /// Positive when the aircraft is right of course.
    pub localizer: f64,
    /// Positive when the aircraft is above the beam.
    pub glideslope: f64,
}

pub struct IlsProfile {
    course_true_deg: f64,
    intercept_msl_ft: f64,
    sample: Option<Needles>,
    captured: bool,
}

impl IlsProfile {
    pub fn new(course_true_deg: f64, intercept_msl_ft: f64) -> Self {
        Self {
            course_true_deg,
            intercept_msl_ft,
            sample: None,
            captured: false,
        }
    }

    pub fn observe(&mut self, needles: Needles) {
        self.sample = Some(needles);
    }

    pub fn captured(&self) -> bool {
        self.captured
    }
}

impl GuidanceProfile for IlsProfile {
    fn name(&self) -> &'static str {
        "ils"
    }
    fn owns(&self) -> AxisSet {
        AxisSet::ALL
    }
    fn contribute(&mut self, state: &AircraftState, _: f64) -> ProfileTick {
        let mut track = self.course_true_deg;
        let mut altitude = self.intercept_msl_ft;
        let mut mode = VerticalMode::Tecs;
        let mut phase = FlightPhase::Cruise;
        if let Some(n) = self.sample.take() {
            track -= (n.localizer * 11.0).clamp(-15.0, 15.0);
            // Stay level until established laterally and the glideslope
            // comes down to meet us. Don't dive to capture from above.
            if n.localizer.abs() < 0.45 && (-0.15..=0.1).contains(&n.glideslope) {
                self.captured = true;
            }
            if self.captured {
                // Gain schedule for a 3-degree beam. One vertical dot is
                // roughly 0.35 degrees. Sensitivity rises on short final.
                let feet_per_dot = (state.alt_agl_ft * 0.35 / 3.0).clamp(25.0, 120.0);
                altitude = state.alt_msl_ft - (n.glideslope * feet_per_dot).clamp(-35.0, 35.0);
                mode = VerticalMode::GlidepathTrack;
                phase = FlightPhase::Final;
            }
        } else {
            self.captured = false;
        }
        let bank = wrap_degrees_180(track - state.track_deg).clamp(-15.0, 15.0);
        ProfileTick::contribution_only(ProfileContribution {
            lateral_mode: Some(LateralMode::TrackHold),
            target_track_deg: Some(track.rem_euclid(360.0)),
            target_bank_deg: Some(bank),
            vertical_mode: Some(mode),
            target_altitude_ft: Some(altitude),
            target_speed_kt: Some(80.0),
            tecs_phase_override: Some(phase),
            throttle_limit: Some((0.0, 1.0)),
            flaps_cmd: Some(0),
            ..Default::default()
        })
    }
}
