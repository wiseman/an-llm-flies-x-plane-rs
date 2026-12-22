//! Stock 737 X-Plane experiment. Pilot-selected glide to a runway or river axis.
//! This profile receives no simulator failure state.
use super::b738_route::{B738Route, Stage};
use anyhow::{ensure, Result};
use xplane_pilot::core::profiles::{AxisSet, GuidanceProfile, ProfileContribution, ProfileTick};
use xplane_pilot::guidance::geo::along_track_ft;
use xplane_pilot::types::{
    wrap_degrees_180, AircraftState, LateralMode, Vec2, VerticalMode, KT_TO_FPS,
};

#[derive(Clone, Copy, Debug)]
pub struct Axis {
    pub point: Vec2,
    pub course: f64,
    pub water: bool,
}

impl Axis {
    pub fn intercept(self, pos: Vec2, speed_fps: f64) -> f64 {
        let ahead = along_track_ft(pos, self.course, self.point);
        let right = along_track_ft(self.point, self.course + 90., pos);
        // Aim ahead on the river. Begin rounding the turn before crossing it.
        let lead = (speed_fps * 16.).max(2300.);
        let look = if self.water { lead } else { ahead.max(lead) };
        self.course - right.atan2(look).to_degrees().clamp(-83., 83.)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Glide {
    axis: Axis,
    speed: f64,
    detent: u8,
    gear: bool,
}

pub struct Departure {
    pub powered: B738Route,
    pub target: Option<Glide>,
    flare: Option<(f64, f64)>,
}

impl Departure {
    pub fn new(powered: B738Route) -> Self {
        Self {
            powered,
            target: None,
            flare: None,
        }
    }
    pub fn detent(&self) -> u8 {
        self.target.map_or(self.powered.flap_detent, |g| g.detent)
    }
    pub fn restore_flare(&mut self, initial_pitch: f64, elapsed: f64) {
        self.flare = Some((initial_pitch, elapsed));
    }
    pub fn glide(&mut self, axis: Axis, speed: f64, flaps: u8, gear: bool, ias: f64) -> Result<()> {
        ensure!(
            matches!(self.powered.stage, Stage::Cruise | Stage::Climb),
            "not airborne"
        );
        ensure!(!axis.water || !gear, "water option requires gear up");
        let detent = match flaps {
            0 if (180.0..=230.).contains(&speed) => 0,
            5 if (170.0..=210.).contains(&speed) && ias <= 225. => 3,
            15 if (155.0..=190.).contains(&speed) && ias <= 200. => 5,
            _ => anyhow::bail!("incompatible speed or flaps"),
        };
        self.target = Some(Glide {
            axis,
            speed,
            detent,
            gear,
        });
        Ok(())
    }
}

impl GuidanceProfile for Departure {
    fn name(&self) -> &'static str {
        "b738_departure"
    }
    fn owns(&self) -> AxisSet {
        AxisSet::ALL
    }
    fn sync_to_aircraft(&mut self, s: &AircraftState) {
        self.powered.sync_to_aircraft(s);
    }
    fn contribute(&mut self, s: &AircraftState, dt: f64) -> ProfileTick {
        let Some(Glide {
            axis,
            speed: target_speed,
            gear,
            ..
        }) = self.target
        else {
            return self.powered.contribute(s, dt);
        };
        let speed = (s.gs_kt * KT_TO_FPS).max(140.);
        let height = s.landing_agl_ft();
        let track = axis.intercept(s.position_ft, speed);
        let max_bank = (height * 0.06).clamp(0., 27.);
        let bank = (wrap_degrees_180(track - s.track_deg) * 1.65).clamp(-max_bank, max_bank);
        let slope = (s.vs_fpm / 60.).atan2(speed).to_degrees();
        let alpha = (s.pitch_deg - slope).clamp(-1., 12.);
        // Trade speed for descent rate with the throttles closed. Use measured
        // angle of attack so a bank or a flap change does not force a pitch step.
        let desired = (-3.9 + 0.19 * (s.ias_kt - target_speed)).clamp(-8., 1.5);
        let mut pitch = (alpha + desired + 0.22 * (desired - slope)).clamp(-6., 10.);
        if height < 80. || self.flare.is_some() {
            let (initial, time) = self.flare.get_or_insert((s.pitch_deg, 0.));
            *time += dt;
            let vs_goal = -140. - height.clamp(0., 80.) * 11.;
            pitch = (*initial
                + (*time * 1.15).min(4.8)
                + ((vs_goal - s.vs_fpm) * 0.002).clamp(-2., 2.))
            .clamp(0., 10.);
        }
        ProfileTick::contribution_only(ProfileContribution {
            lateral_mode: Some(LateralMode::TrackHold),
            target_track_deg: Some(track),
            target_bank_deg: Some(bank),
            vertical_mode: Some(VerticalMode::PitchHold),
            target_pitch_deg: Some(pitch),
            gear_down: Some(gear),
            brakes: Some(if s.on_ground && !axis.water { 0.7 } else { 0. }),
            parking_brake: Some(0.),
            throttle_limit: Some((0., 0.)),
            ..Default::default()
        })
    }
}
