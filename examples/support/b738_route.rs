//! Experimental stock X-Plane 737-800 departure and geometric straight-in
//! arrival, shared by the 737 demos. The schedule flown without pilot
//! selections is tuned only for KLAX 7L to KSBD 6.
#![allow(dead_code)] // Each demo and test uses a part of this.
use super::b738_selections::{Mode, Selections};
use xplane_pilot::core::profiles::{AxisSet, GuidanceProfile, ProfileContribution, ProfileTick};
use xplane_pilot::guidance::runway_geometry::RunwayFrame;
use xplane_pilot::types::{
    wrap_degrees_180, AircraftState, LateralMode, VerticalMode, KT_TO_FPS, NM_TO_FT,
};

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Stage {
    Configure,
    Roll,
    Rotate,
    Climb,
    Cruise,
    Approach,
    Final,
    Flare,
    Rollout,
}

pub struct B738Route {
    pub stage: Stage,
    pub arrival: RunwayFrame,
    pub flap_detent: u8,
    pub target_speed: f64,
    pub target_alt: f64,
    pub target_pitch: f64,
    pub target_track: f64,
    pub wheel_height: f64,
    pub touchdown: Option<(f64, f64, f64)>,
    selections: Option<Selections>,
    /// Along-axis distance of the fix flown to directly in join mode.
    direct_fix_nm: Option<f64>,
    glide_deg: f64,
    departure_course: f64,
    threshold_msl: f64,
    elapsed: f64,
    level_pitch: f64,
    thrust: f64,
    previous_vs: f64,
    flare_pitch: f64,
}

const CRUISE: f64 = 5700.;
const VAPP: f64 = 155.;

impl B738Route {
    pub fn new(
        departure_course: f64,
        arrival: RunwayFrame,
        threshold_msl: f64,
        final_only: bool,
    ) -> Self {
        Self {
            stage: if final_only {
                Stage::Final
            } else {
                Stage::Configure
            },
            arrival,
            flap_detent: if final_only { 7 } else { 3 },
            target_speed: if final_only { VAPP } else { 0. },
            target_alt: 0.,
            target_pitch: 0.,
            target_track: departure_course,
            wheel_height: 0.,
            touchdown: None,
            selections: None,
            direct_fix_nm: None,
            glide_deg: 3.,
            departure_course,
            threshold_msl,
            elapsed: 0.,
            level_pitch: 4.,
            thrust: 0.36,
            previous_vs: 0.,
            flare_pitch: 0.,
        }
    }

    /// Fly these pilot selections instead of the scripted schedule.
    pub fn with_selections(mut self, selections: Selections) -> Self {
        self.selections = Some(selections);
        self
    }

    /// Final approach path, 3 degrees unless set.
    pub fn with_glide(mut self, deg: f64) -> Self {
        self.glide_deg = deg;
        self
    }

    /// Hold on the runway for the first pilot selections.
    pub fn await_pilot(self) -> Self {
        let track_true = self.departure_course;
        self.with_selections(Selections {
            mode: Mode::Hold,
            track_true,
            altitude_ft: 0.,
            speed_kt: 0.,
            flaps: 5,
            gear_down: true,
        })
    }

    /// For the coupled route, fly to the IF while climbing so the aircraft
    /// can capture the FMC inbound course without a large intercept.
    pub fn with_direct_to(mut self, fix_nm: f64) -> Self {
        self.direct_fix_nm = Some(fix_nm);
        self
    }

    pub fn selections(&self) -> Option<Selections> {
        self.selections
    }

    /// Change the pilot's selections. Each demo checks them against its own
    /// clearances and limits first.
    pub fn select(&mut self, next: Selections) {
        if next.mode == Mode::Takeoff && self.selections.is_some_and(|p| p.mode == Mode::Hold) {
            self.elapsed = 0.;
        }
        self.selections = Some(next);
    }

    fn enter(&mut self, stage: Stage) {
        self.stage = stage;
        self.elapsed = 0.;
    }

    // Track a slope or a level segment. Use vertical speed feedback to
    // adapt the level-flight pitch to speed, flap and gear changes.
    fn path_pitch(&mut self, s: &AircraftState, slope: f64, dt: f64) -> f64 {
        let speed = (s.gs_kt * KT_TO_FPS).max(160.);
        let actual = (s.vs_fpm / 60.).atan2(speed).to_degrees();
        let correction = ((self.target_alt - s.alt_msl_ft) / (speed * 10.))
            .atan()
            .to_degrees();
        let desired = (slope + correction.clamp(-3., 5.)).clamp(-5.5, 6.);
        let error = desired - actual;
        self.level_pitch = (self.level_pitch + 0.17 * error * dt).clamp(-2., 9.);
        (self.level_pitch + desired + 0.35 * error).clamp(-4., 12.)
    }

    fn speed_thrust(&mut self, s: &AircraftState, dt: f64) -> f64 {
        let error = self.target_speed - s.ias_kt;
        self.thrust = (self.thrust + 0.0015 * error.clamp(-10., 10.) * dt).clamp(0.12, 0.7);
        (self.thrust + 0.026 * error).clamp(0., 0.92)
    }
}

impl GuidanceProfile for B738Route {
    fn name(&self) -> &'static str {
        "b738_route"
    }
    fn owns(&self) -> AxisSet {
        AxisSet::ALL
    }
    /// Discard integrator history from the inactive controller. Start the
    /// hand-flown segment at the pitch and thrust supporting the current path.
    fn sync_to_aircraft(&mut self, s: &AircraftState) {
        let angle = (s.vs_fpm / 60.)
            .atan2((s.gs_kt * KT_TO_FPS).max(160.))
            .to_degrees();
        self.level_pitch = (s.pitch_deg - angle).clamp(-2., 9.);
        self.thrust = s.throttle_pos.clamp(0.12, 0.7);
        self.target_pitch = s.pitch_deg;
    }
    fn contribute(&mut self, s: &AircraftState, dt: f64) -> ProfileTick {
        use Stage::*;
        self.elapsed += dt;
        let pos = self.arrival.to_runway_frame(s.position_ft);
        let nm = -pos.x / NM_TO_FT;
        let height = s.landing_agl_ft() - self.wheel_height;
        let path = self.threshold_msl + 61. - pos.x * self.glide_deg.to_radians().tan();
        let course = self.arrival.runway.course_deg;

        let pilot = self.selections;
        let hold = pilot.is_some_and(|p| p.mode == Mode::Hold);
        let level = pilot.map_or(CRUISE, |p| p.altitude_ft);
        let capture = pilot.is_none_or(|p| p.captures_path());
        let land = pilot.is_none_or(|p| p.mode == Mode::Land);
        match self.stage {
            Configure => {
                self.wheel_height = s.landing_agl_ft();
                if !hold && self.elapsed >= 16. {
                    self.enter(Roll);
                }
            }
            Roll if s.ias_kt >= 146. => self.enter(Rotate),
            Rotate if !s.on_ground && height > 35. => self.enter(Climb),
            Climb if s.alt_msl_ft > level - 650. => {
                self.level_pitch = 3.;
                self.enter(Cruise);
            }
            Cruise
                if pilot.map_or(nm < 27., |p| {
                    p.captures_path() || p.flaps > 0 && p.mode != Mode::Takeoff
                }) =>
            {
                self.enter(Approach)
            }
            Approach if capture && path <= level => self.enter(Final),
            Final if land && height < 51. && pos.x > -800. => {
                self.flare_pitch = self.target_pitch;
                self.enter(Flare);
            }
            _ => {}
        }
        if matches!(self.stage, Final | Flare) && s.on_ground {
            self.touchdown = Some((pos.x, pos.y, self.previous_vs));
            self.enter(Rollout);
        }
        self.previous_vs = s.vs_fpm;

        // Initially steer toward the extended centerline. Gradually reduce
        // lookahead as the aircraft slows and approaches the threshold.
        let lookahead =
            (nm - 18.).clamp(0., 25.) * NM_TO_FT + (s.gs_kt * KT_TO_FPS * 13.).max(3000.);
        let intercept = pos.y.atan2(lookahead).to_degrees().clamp(-25., 25.);
        self.target_track = if matches!(self.stage, Configure | Roll | Rotate)
            || (self.stage == Climb && height < 450.)
        {
            self.departure_course
        } else {
            match (pilot, self.direct_fix_nm) {
                (Some(p), _) if matches!(p.mode, Mode::Track | Mode::Takeoff) => p.track_true,
                (Some(p), Some(fix_nm)) if p.mode == Mode::Join && nm > fix_nm => {
                    course
                        - pos
                            .y
                            .atan2((nm - fix_nm) * NM_TO_FT)
                            .to_degrees()
                            .clamp(-25., 25.)
                }
                _ => course - intercept,
            }
        };
        let bank_limit = if height < 150. { 5. } else { 20. };
        let bank = (wrap_degrees_180(self.target_track - s.track_deg) * 2.0)
            .clamp(-bank_limit, bank_limit);

        let mut brake = 0.;
        let mut gear = true;
        let (pitch, throttle) = match self.stage {
            Configure => {
                brake = 1.;
                (
                    s.pitch_deg,
                    if !hold && self.elapsed > 11. {
                        0.42
                    } else {
                        0.
                    },
                )
            }
            Roll => (s.pitch_deg, 0.94),
            Rotate => ((self.elapsed * 3.0).min(10.), 0.94),
            Climb => {
                gear = false;
                if s.ias_kt > 185. && height > 600. {
                    self.flap_detent = 0;
                }
                self.target_speed = pilot.map_or(230., |p| p.speed_kt);
                self.target_alt = level;
                let desired = (4.5 + 0.065 * (s.ias_kt - 175.)).clamp(3., 7.);
                let angle = (s.vs_fpm / 60.).atan2(s.gs_kt * KT_TO_FPS).to_degrees();
                let pitch = (s.pitch_deg + 0.65 * (desired - angle)).clamp(6., 12.);
                (
                    pitch,
                    (0.85 + (self.target_speed - 15. - s.ias_kt) * 0.014).clamp(0.43, 0.94),
                )
            }
            Cruise | Approach | Final => {
                let (speed, flap) = if let Some(p) = pilot {
                    // Takeoff includes positive-climb gear retraction and cleanup.
                    gear = p.mode != Mode::Takeoff && p.gear_down;
                    (
                        p.speed_kt,
                        if p.mode == Mode::Takeoff {
                            0
                        } else {
                            p.detent().unwrap()
                        },
                    )
                } else {
                    gear = nm < 16.5;
                    if nm > 27. {
                        (230., 0)
                    } else if nm > 23. {
                        (205., 1)
                    } else if nm > 19. {
                        (189., 3)
                    } else if nm > 16.5 {
                        (178., 4)
                    } else if nm > 13. {
                        (167., 5)
                    } else if nm > 10. {
                        (160., 6)
                    } else {
                        (VAPP, 7)
                    }
                };
                self.target_speed = speed;
                self.flap_detent = flap;
                self.target_alt = if capture { path.min(level) } else { level };
                let slope = if self.stage == Final {
                    -self.glide_deg
                } else {
                    0.
                };
                (self.path_pitch(s, slope, dt), self.speed_thrust(s, dt))
            }
            Flare => {
                // Trade descent rate for pitch smoothly, then settle on
                // the mains. Don't chase rising ground after the threshold.
                let desired_vs = -170. - 12. * height.clamp(0., 39.);
                let correction = ((desired_vs - s.vs_fpm) * 0.002).clamp(-1., 1.5);
                let pitch = self.flare_pitch + (self.elapsed * 1.40).min(3.7) + correction;
                (pitch.clamp(0.8, 7.), 0.)
            }
            Rollout => {
                brake = if s.on_ground {
                    (self.elapsed * 0.28).min(0.78)
                } else {
                    0.
                };
                ((s.pitch_deg - self.elapsed * 0.7).max(-0.6), 0.)
            }
        };
        self.target_pitch = pitch;
        let ground = matches!(self.stage, Configure | Roll | Rotate | Rollout);
        ProfileTick::contribution_only(ProfileContribution {
            lateral_mode: Some(if ground {
                LateralMode::RolloutCenterline
            } else {
                LateralMode::TrackHold
            }),
            target_bank_deg: Some(if ground { 0. } else { bank }),
            target_track_deg: Some(self.target_track),
            vertical_mode: Some(VerticalMode::PitchHold),
            target_pitch_deg: Some(pitch),
            throttle_limit: Some((throttle, throttle)),
            gear_down: Some(gear),
            parking_brake: Some(0.),
            brakes: Some(brake),
            ..Default::default()
        })
    }
}
