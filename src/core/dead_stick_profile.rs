//! Dead-stick (engine-out) landing profile.
//!
//! Owns all three axes and runs a phase machine subset of `PatternFlyProfile`'s,
//! with throttle pinned to zero throughout. Models the FAA Power-Off 180
//! technique: glide at best-glide speed (`vbg_kt`) toward the **Low Key**
//! fix — abeam touchdown on the pattern side at ~1000 ft AGL — then run
//! Downwind → Base → Final → Roundout → Flare → Rollout via the same
//! `ModeManager` / `SafetyMonitor` machinery `PatternFlyProfile` uses.
//!
//! Two important deltas vs. `PatternFlyProfile`:
//!
//! 1. Throttle is locked at `(0.0, 0.0)` on every phase. TECS reduces to
//!    "pitch for airspeed" since it has no throttle authority.
//! 2. Go-around requests from `SafetyMonitor` are *suppressed* — a powerless
//!    aircraft can't climb. The reason is captured for telemetry but the
//!    phase machine is not allowed to dispatch to `GoAround`.
//!
//! The Descent → PatternEntry transition is handled inside this profile
//! rather than by `ModeManager`, because the standard transition requires
//! altitude convergence (within 450 ft of pattern altitude) which a glide
//! cannot guarantee. This profile transitions purely on horizontal range
//! to the Low Key fix.

use crate::config::ConfigBundle;
use crate::core::landing_rollout::{touchdown_debounce, touchdown_handoff, LandingRolloutProfile};
use crate::core::mode_manager::{
    ModeManager, ModeManagerUpdate, PatternClearances, PatternTriggers,
};
use crate::core::profiles::{
    guidance_to_contribution, AxisSet, GuidanceProfile, PatternMetadata, ProfileTick,
    TransitionHint,
};
use crate::core::safety_monitor::SafetyMonitor;
use crate::core::spatial::{LabeledLeg, SpatialOverlay};
use crate::guidance::dead_stick::final_slip;
use crate::guidance::flare_profile::Roundout;
use crate::guidance::geo::orbit_target_world_ft;
use crate::guidance::lateral::{slip_fade, L1PathFollower};
use crate::guidance::pattern_manager::{
    build_pattern_geometry, PatternGeometry,
};
use crate::guidance::route_manager::RouteManager;
use crate::guidance::runway_geometry::RunwayFrame;
use crate::types::{
    wrap_degrees_180, wrap_degrees_360, AircraftState, FlightPhase, Glidepath, GuidanceTargets,
    LateralMode, TrafficSide, Vec2, VerticalMode, Waypoint,
};

// FAA Power-Off 180, simplified. Glide direct to the LowKey fix (abeam
// touchdown on the pattern side at pattern altitude). On capture, either
// transition straight to Downwind (if heading already aligned) or run
// the spiral (PatternEntry) to bleed altitude and align with downwind
// before joining. The classical HighKey-overhead-the-threshold entry is
// gone — targeting it from a same-side starting position drags the
// glide path across the downwind line and forces an altitude-eating
// recapture turn after capture.

/// Spiral exits to Downwind once below this AGL — pattern path from
/// LowKey to threshold (~8500 ft at the current offset, mixed clean/
/// flap config) bleeds ~1200 ft of altitude, so this exit altitude
/// delivers the aircraft to the threshold with little margin either way.
const SPIRAL_EXIT_AGL_FT: f64 = 1500.0;

/// Heading tolerance (deg) for "already aligned with downwind" — used
/// both to skip the spiral on LowKey capture when arrival heading is
/// good, and as the spiral exit alignment gate.
const DOWNWIND_HEADING_TOLERANCE_DEG: f64 = 30.0;

/// Turn radius for a 30° bank at vbg ≈ V²/(g·tan bank).
const SPIRAL_RADIUS_FT: f64 = 750.0;

/// Engine-out cap on bank — 30°. Steeper turns near vbg eat into stall
/// margin, and there's no power to recover. Clamps the safety-monitor's
/// per-phase limit (enroute 45°, pattern 30°, final 20°) so the
/// enroute value never applies here.
const DEAD_STICK_MAX_BANK_DEG: f64 = 30.0;

/// Arc-length lookahead for orbit following.
const SPIRAL_LOOKAHEAD_FT: f64 = 600.0;

/// Capture radius for declaring the aircraft to have arrived at LowKey.
/// 1500 ft tolerates direct-to overshoot from poor initial alignment
/// and sets the floor for the Descent → PatternEntry/Downwind handoff.
const LOW_KEY_CAPTURE_RADIUS_FT: f64 = 1500.0;

/// Tighter "at LowKey" tolerance for the spiral exit predicate. With
/// 30°-bank orbit physics the aircraft tracks a ~900 ft circle around
/// the spiral center, so the closest LowKey approach per orbit is
/// ~150 ft. 600 ft gives the predicate a comfortable window that fires
/// once per orbit without false positives mid-arc.
const LOW_KEY_EXIT_RADIUS_FT: f64 = 600.0;

/// Extra altitude budget above pattern altitude that still allows the
/// spiral to exit. Without it, an orbit that passes LowKey just above
/// pattern altitude has to spiral one more time and lose ~500 ft before
/// the next aligned LowKey pass.
const SPIRAL_EXIT_AGL_BUFFER_FT: f64 = 600.0;

/// Lateral pattern offset for the dead-stick downwind + base legs. The
/// 30° base-turn radius is ~750 ft (1500 ft diameter); 2500 ft offset
/// leaves ~1000 ft of perpendicular margin so the turn-to-final rolls
/// out on the centerline rather than overshooting it.
pub const DEAD_STICK_PATTERN_OFFSET_FT: f64 = 2500.0;

/// Final-approach AGL at which the speed target steps from vbg to vref.
/// Above this we keep best glide so the runway stays reachable; below
/// it the field is made and we can trade speed for touchdown attitude.
const SHORT_FINAL_AGL_FT: f64 = 300.0;

const BASE_LEG_FRACTION_GATE: f64 = 0.5;


pub struct DeadStickLandingProfile {
    pub config: ConfigBundle,
    pub runway_frame: RunwayFrame,
    pub pattern: PatternGeometry,
    pub mode_manager: ModeManager,
    pub safety_monitor: SafetyMonitor,
    pub lateral_guidance: L1PathFollower,
    pub route_manager: RouteManager,
    pub phase: FlightPhase,
    pub last_safety_reason: Option<String>,
    /// Continuous ground contact since touchdown (debounces the hand-off).
    ground_contact_s: f64,
    /// Highest flap setting commanded so far on base/final.
    flaps_committed: i32,
    /// Disabled only in the forecast sensitivity run.
    allow_slip: bool,
    /// Runway-frame coords of the Low Key fix (abeam touchdown on the
    /// pattern side). Cached for `low_key_runway_ft()`.
    low_key_runway_ft: Vec2,
    /// World-frame coords of fixed dead-stick fixes — derived from
    /// the runway frame, which is constant for the profile's lifetime.
    /// Cached so the per-tick guidance and capture predicates don't
    /// recompute `to_world_frame` calls every cycle.
    low_key_world_ft: Vec2,
    spiral_center_world_ft: Vec2,
    /// Where the Descent phase glides toward — usually LowKey, but
    /// re-routed to the base-turn entry when the aircraft is on the
    /// pattern side and far behind the base turn at low altitude. Picked
    /// once at engage time so the route stays stable.
    descent_target_world_ft: Vec2,
    /// Phase to enter when Descent capture fires AND the aircraft is at
    /// or below the spiral's AGL exit window. Above the window, capture
    /// always enters PatternEntry (spiral) regardless. Tied to the
    /// chosen `descent_target_world_ft`.
    capture_phase_low: FlightPhase,
}

/// Coordinates and height must always belong to the same candidate.
pub fn candidate_state(config: &ConfigBundle, source: &AircraftState) -> AircraftState {
    let frame = RunwayFrame::new(config.airport.runway.clone());
    let mut s = source.clone();
    super::state_estimator::change_reference(&mut s, config, &frame, config.airport.field_elevation_ft);
    s
}

#[derive(Debug, Clone, Copy)]
pub struct GlideForecast {
    pub along_ft: f64,
    /// Alternate touchdown station with no intentional slip. This is
    /// a sensitivity check, not a guaranteed upper bound.
    pub without_slip_along_ft: Option<f64>,
    pub lateral_ft: f64,
    pub impact_fpm: f64,
    pub on_pavement: bool,
    pub elapsed_s: f64,
}

/// Bounded simulation outside the control lock. An estimate for this exact
/// entry, no wind or obstacles. Never treat the direct range as a forecast.
pub fn forecast(config: &ConfigBundle, state: &AircraftState) -> Option<GlideForecast> {
    let (mut predicted, used_slip) = forecast_once(config, state, true)?;
    if used_slip {
        predicted.without_slip_along_ft =
            forecast_once(config, state, false).map(|(alt, _)| alt.along_ft);
    }
    Some(predicted)
}

fn forecast_once(
    config: &ConfigBundle,
    state: &AircraftState,
    allow_slip: bool,
) -> Option<(GlideForecast, bool)> {
    use crate::core::mission_manager::PilotCore;
    use crate::sim::simple_dynamics::SimpleAircraftModel;
    let model = SimpleAircraftModel::new(config.clone(), Vec2::ZERO);
    let mut raw = crate::plan::preview::raw_from_state(state);
    raw.throttle_pos = 0.;
    let mut core = PilotCore::new(config.clone());
    let frame = core.runway_frame.clone();
    let mut profile = DeadStickLandingProfile::new(config.clone(), frame.clone(), state);
    profile.allow_slip = allow_slip;
    core.engage_profile(Box::new(profile)).ok()?;
    let mut used_slip = false;
    for _ in 0..4500 {
        let (_, cmd) = core.update(&raw, 0.2);
        used_slip |= cmd.slip.abs() > 0.01;
        if let Some(impact_fpm) = model.step(&mut raw, &cmd, 0.2) {
            let rf = frame.to_runway_frame(raw.position_ft);
            let prediction = GlideForecast {
                without_slip_along_ft: None,
                along_ft: rf.x - frame.runway.displaced_threshold_ft,
                lateral_ft: rf.y,
                impact_fpm,
                on_pavement: frame.on_runway_surface(raw.position_ft, 0.),
                elapsed_s: raw.time_s,
            };
            return Some((prediction, used_slip));
        }
    }
    None
}

impl DeadStickLandingProfile {
    pub fn new(
        config: ConfigBundle,
        runway_frame: RunwayFrame,
        state: &AircraftState,
    ) -> Self {
        let candidate = candidate_state(&config, state);
        let state = &candidate;
        let pattern = build_pattern_geometry(
            &runway_frame,
            DEAD_STICK_PATTERN_OFFSET_FT,
            0.0,
            0.0,
        );

        let low_key_runway_ft =
            Vec2::new(runway_frame.touchdown_runway_x_ft(), pattern.downwind_y_ft);
        let low_key_world_ft = runway_frame.to_world_frame(low_key_runway_ft);

        // Spiral center sits between LowKey and centerline, offset
        // SPIRAL_RADIUS_FT toward centerline so one tangent of the
        // circle is at LowKey heading downwind direction.
        let side_sign = match runway_frame.runway.traffic_side {
            TrafficSide::Left => -1.0,
            TrafficSide::Right => 1.0,
        };
        let spiral_center_world_ft = runway_frame.to_world_frame(Vec2::new(
            runway_frame.touchdown_runway_x_ft(),
            side_sign * DEAD_STICK_PATTERN_OFFSET_FT - side_sign * SPIRAL_RADIUS_FT,
        ));

        // Pick the Descent target. Default route is LowKey → Downwind.
        // The exception: when the aircraft is at or below the spiral
        // exit window AND already on the pattern side AND far behind
        // the base turn, gliding to LowKey overshoots through the
        // downwind leg and forces a costly recapture. In that case,
        // route direct to the base-turn entry and join Base — saves
        // ~3000 ft of glide path and the alignment turn at LowKey.
        let aircraft_runway = runway_frame.to_runway_frame(state.position_ft);
        let on_pattern_side = side_sign * aircraft_runway.y > 0.0;
        let far_behind_base_turn = aircraft_runway.x <= pattern.base_turn_x_ft - 500.0;
        let high_altitude =
            state.alt_agl_ft > SPIRAL_EXIT_AGL_FT + SPIRAL_EXIT_AGL_BUFFER_FT;

        let (descent_target_runway_ft, capture_phase_low) = if !high_altitude
            && on_pattern_side
            && far_behind_base_turn
        {
            (
                Vec2::new(pattern.base_turn_x_ft, pattern.downwind_y_ft),
                FlightPhase::Base,
            )
        } else {
            (low_key_runway_ft, FlightPhase::Downwind)
        };
        let descent_target_world_ft = runway_frame.to_world_frame(descent_target_runway_ft);

        // The "pattern_entry_start" name matches what ModeManager looks
        // for so the standard PatternEntry → Downwind predicates fire.
        let route_manager = RouteManager::new(vec![Waypoint {
            name: "pattern_entry_start".to_string(),
            position_ft: low_key_world_ft,
            altitude_ft: Some(config.pattern_altitude_msl_ft()),
        }]);

        let phase = decide_entry_phase(state, &runway_frame, &pattern);

        Self {
            mode_manager: ModeManager {
                config: config.clone(),
                roundout: Roundout::DeadStick,
            },
            safety_monitor: SafetyMonitor::new(config.clone()),
            lateral_guidance: L1PathFollower::new(),
            pattern,
            route_manager,
            phase,
            last_safety_reason: None,
            ground_contact_s: 0.0,
            flaps_committed: 0,
            allow_slip: true,
            low_key_runway_ft,
            low_key_world_ft,
            spiral_center_world_ft,
            descent_target_world_ft,
            capture_phase_low,
            config,
            runway_frame,
        }
    }

    /// Glide ratio needed to reach the aim point from here: the remaining
    /// path over height. `via_base` measures the base + final dogleg
    /// (downwind and base); otherwise straight to the aim point (final).
    fn needed_glide_ratio(&self, state: &AircraftState, via_base: bool) -> f64 {
        let aim_x = self.runway_frame.touchdown_runway_x_ft();
        let rx = state.runway_x_ft.unwrap_or(aim_x);
        let y = state.runway_y_ft.unwrap_or(0.0).abs();
        let path_ft = if via_base { y + (aim_x - rx).max(0.0) } else { (aim_x - rx).hypot(y) };
        path_ft / state.landing_agl_ft().max(1.0)
    }

    /// Flaps for the glide still needed on base or final: the committed
    /// path (base + final from here on base, straight to the aim point on
    /// final) over height. Once out, flaps stay out — no retracting or
    /// toggling between settings near a threshold. Downwind stays clean:
    /// there the base-turn rule manages energy by extending the leg.
    fn energy_flaps(&mut self, state: &AircraftState, phase: FlightPhase) -> i32 {
        let needed_ratio = self.needed_glide_ratio(state, phase == FlightPhase::Base);
        // Flaps only come out once there's glide to spare: the power-off
        // rule of "flaps when the runway is made".
        let flaps = self
            .config
            .dead_stick
            .flap_glide_ratio_steps
            .iter()
            .find(|(ratio, _)| needed_ratio > *ratio)
            .map(|(_, flaps)| *flaps)
            .unwrap_or(30);
        self.flaps_committed = self.flaps_committed.max(flaps);
        self.flaps_committed
    }

    fn guidance_for_phase(&mut self, state: &AircraftState, phase: FlightPhase) -> GuidanceTargets {
        let bank_limit = self
            .safety_monitor
            .bank_limit_deg(phase)
            .min(DEAD_STICK_MAX_BANK_DEG);
        let perf = &self.config.performance;
        let course = self.runway_frame.runway.course_deg;
        let side_sign = match self.runway_frame.runway.traffic_side {
            TrafficSide::Left => -1.0,
            TrafficSide::Right => 1.0,
        };

        match phase {
            FlightPhase::Descent => {
                // Glide direct to the chosen pattern entry point —
                // typically Low Key (abeam touchdown on the pattern
                // side), or the base-turn entry when the aircraft is
                // low and far behind the pattern. Same-side aircraft
                // track parallel to the runway and arrive on the
                // downwind axis without crossing centerline; wrong-side
                // aircraft cross naturally en route. The spiral
                // (PatternEntry) only engages after capture, when extra
                // altitude bleed is needed.
                let waypoint = Waypoint {
                    name: "pattern_entry".to_string(),
                    position_ft: self.descent_target_world_ft,
                    altitude_ft: Some(
                        state.field_elevation_ft + SPIRAL_EXIT_AGL_FT,
                    ),
                };
                let (desired_track, bank_cmd) =
                    self.lateral_guidance.direct_to(state, &waypoint, bank_limit);
                GuidanceTargets {
                    lateral_mode: LateralMode::TrackHold,
                    vertical_mode: VerticalMode::PitchForAirspeed,
                    target_bank_deg: Some(bank_cmd),
                    target_track_deg: Some(desired_track),
                    target_heading_deg: Some(desired_track),
                    target_waypoint: Some(waypoint),
                    target_speed_kt: Some(perf.vbg_kt),
                    throttle_limit: Some((0.0, 0.0)),
                    flaps_cmd: Some(0),
                    ..Default::default()
                }
            }
            FlightPhase::PatternEntry => {
                // Orbit a center positioned so one tangent of the
                // circle is at LowKey on downwind heading; circling
                // (CCW for left traffic) bleeds altitude until the
                // exit predicate fires.
                let target = orbit_target_world_ft(
                    state.position_ft,
                    self.spiral_center_world_ft,
                    SPIRAL_RADIUS_FT,
                    SPIRAL_LOOKAHEAD_FT,
                    /* ccw = */ side_sign < 0.0,
                );
                let waypoint = Waypoint {
                    name: "spiral_target".to_string(),
                    position_ft: target,
                    altitude_ft: None,
                };
                let (desired_track, bank_cmd) =
                    self.lateral_guidance.direct_to(state, &waypoint, bank_limit);
                let display_heading = wrap_degrees_360(course + 180.0);
                GuidanceTargets {
                    lateral_mode: LateralMode::TrackHold,
                    vertical_mode: VerticalMode::PitchForAirspeed,
                    target_bank_deg: Some(bank_cmd),
                    target_track_deg: Some(desired_track),
                    target_heading_deg: Some(display_heading),
                    target_waypoint: Some(waypoint),
                    target_speed_kt: Some(perf.vbg_kt),
                    throttle_limit: Some((0.0, 0.0)),
                    flaps_cmd: Some(0),
                    ..Default::default()
                }
            }
            FlightPhase::Downwind => {
                let leg = self.pattern.downwind_leg;
                let (desired_track, bank_cmd) =
                    self.lateral_guidance.follow_leg(state, leg, bank_limit);
                let display_heading = wrap_degrees_360(course + 180.0);
                GuidanceTargets {
                    lateral_mode: LateralMode::PathFollow,
                    vertical_mode: VerticalMode::PitchForAirspeed,
                    target_bank_deg: Some(bank_cmd),
                    target_track_deg: Some(desired_track),
                    target_heading_deg: Some(display_heading),
                    target_path: Some(leg),
                    target_speed_kt: Some(perf.vbg_kt),
                    throttle_limit: Some((0.0, 0.0)),
                    flaps_cmd: Some(0),
                    ..Default::default()
                }
            }
            FlightPhase::Base => {
                let leg = self.pattern.base_leg;
                let (desired_track, bank_cmd) =
                    self.lateral_guidance.follow_leg(state, leg, bank_limit);
                let display_heading = wrap_degrees_360(course - side_sign * 90.0);
                GuidanceTargets {
                    lateral_mode: LateralMode::PathFollow,
                    vertical_mode: VerticalMode::PitchForAirspeed,
                    target_bank_deg: Some(bank_cmd),
                    target_track_deg: Some(desired_track),
                    target_heading_deg: Some(display_heading),
                    target_path: Some(leg),
                    target_speed_kt: Some(perf.vbg_kt),
                    throttle_limit: Some((0.0, 0.0)),
                    flaps_cmd: Some(self.energy_flaps(state, FlightPhase::Base)),
                    ..Default::default()
                }
            }
            FlightPhase::Final => {
                let leg = self.pattern.final_leg;
                let (desired_track, bank_cmd) =
                    self.lateral_guidance.follow_leg(state, leg, bank_limit);
                let glidepath = Glidepath {
                    slope_deg: 3.0,
                    threshold_crossing_height_ft: 0.0,
                    aimpoint_ft_from_threshold: self.runway_frame.touchdown_runway_x_ft(),
                };
                // Hold best glide all the way down final until short
                // final, then step to vref for the flare. Late flap
                // deployment matches: 20° while we're still protecting
                // glide range, full flaps once the runway is made.
                let on_short_final = state.alt_agl_ft <= SHORT_FINAL_AGL_FT;
                let target_speed = if on_short_final {
                    perf.vref_kt
                } else {
                    perf.vbg_kt
                };
                let flaps = self.energy_flaps(state, FlightPhase::Final);
                let slip = if self.allow_slip {
                    final_slip(&self.config, state)
                } else {
                    0.0
                };
                // Offset the slip's side force before the track loop has
                // to correct a lateral displacement. Fade with the rudder.
                let bank_cmd = bank_cmd - 8.0 * slip * slip_fade(state.alt_agl_ft);
                GuidanceTargets {
                    lateral_mode: LateralMode::PathFollow,
                    vertical_mode: VerticalMode::PitchForAirspeed,
                    target_bank_deg: Some(bank_cmd),
                    target_track_deg: Some(desired_track),
                    target_heading_deg: Some(course),
                    target_path: Some(leg),
                    target_speed_kt: Some(target_speed),
                    slip: Some(slip),
                    glidepath: Some(glidepath),
                    throttle_limit: Some((0.0, 0.0)),
                    flaps_cmd: Some(flaps),
                    ..Default::default()
                }
            }
            FlightPhase::Roundout => {
                let (desired_track, bank_cmd) = self.lateral_guidance.follow_leg(
                    state,
                    self.pattern.final_leg,
                    bank_limit.min(8.0),
                );
                let pitch_cmd = self.mode_manager.roundout.pitch_deg(&self.config.flare, state);
                GuidanceTargets {
                    lateral_mode: LateralMode::PathFollow,
                    vertical_mode: VerticalMode::PitchHold,
                    target_path: Some(self.pattern.final_leg),
                    target_bank_deg: Some(bank_cmd),
                    target_track_deg: Some(desired_track),
                    target_pitch_deg: Some(pitch_cmd),
                    target_speed_kt: Some(perf.vref_kt),
                    throttle_limit: Some((0.0, 0.0)),
                    flaps_cmd: Some(30),
                    ..Default::default()
                }
            }
            FlightPhase::Flare => {
                let (desired_track, bank_cmd) = self.lateral_guidance.follow_leg(
                    state,
                    self.pattern.final_leg,
                    bank_limit.min(6.0),
                );
                GuidanceTargets {
                    lateral_mode: LateralMode::PathFollow,
                    // During the contact debounce, stop pulling for a
                    // flare on the wheels. Resume if they lift again.
                    vertical_mode: if state.on_ground {
                        VerticalMode::PitchHold
                    } else {
                        VerticalMode::FlareTrack
                    },
                    target_pitch_deg: state.on_ground.then_some(0.0),
                    target_path: Some(self.pattern.final_leg),
                    target_bank_deg: Some(bank_cmd),
                    target_track_deg: Some(desired_track),
                    target_speed_kt: Some(perf.vref_kt - 2.0),
                    throttle_limit: Some((0.0, 0.0)),
                    flaps_cmd: Some(30),
                    brakes: 0.0,
                    ..Default::default()
                }
            }
            _ => {
                // Phases the dead-stick profile shouldn't enter — Preflight,
                // TakeoffRoll, Rotate, InitialClimb, Crosswind, EnrouteClimb,
                // Cruise, GoAround. Yield safe zeros so the control loop
                // doesn't blow up if we somehow land here.
                GuidanceTargets {
                    lateral_mode: LateralMode::BankHold,
                    vertical_mode: VerticalMode::PitchHold,
                    target_bank_deg: Some(0.0),
                    target_pitch_deg: Some(0.0),
                    throttle_limit: Some((0.0, 0.0)),
                    ..Default::default()
                }
            }
        }
    }

    pub fn low_key_runway_ft(&self) -> Vec2 {
        self.low_key_runway_ft
    }

    fn captured_at_descent_target(&self, state: &AircraftState) -> bool {
        state.position_ft.distance_to(self.descent_target_world_ft)
            <= LOW_KEY_CAPTURE_RADIUS_FT
    }

    /// True iff `state.track_deg` is within `DOWNWIND_HEADING_TOLERANCE_DEG`
    /// of the downwind heading (course + 180°). Drives both the spiral
    /// exit and the "skip the spiral" branch on LowKey capture.
    fn aligned_with_downwind(&self, state: &AircraftState) -> bool {
        let downwind_heading = wrap_degrees_360(self.runway_frame.runway.course_deg + 180.0);
        let track_err = wrap_degrees_180(state.track_deg - downwind_heading).abs();
        track_err <= DOWNWIND_HEADING_TOLERANCE_DEG
    }

    /// Spiral exit predicate: aircraft is near the LowKey fix (so the
    /// CCW tangent naturally points down the downwind heading), aligned
    /// within `DOWNWIND_HEADING_TOLERANCE_DEG`, and AGL has bled into
    /// the exit window.
    ///
    /// Position-based: waiting for both AGL ≤ pattern_alt AND alignment
    /// at any orbit point lets AGL drop ~500 ft per missed alignment
    /// window. Pinning the exit to LowKey passes guarantees the aircraft
    /// is at the right spot to join Downwind, and the AGL window adds
    /// one orbit's worth of buffer so a passage that's just over
    /// pattern altitude still exits.
    fn ready_to_exit_spiral(&self, state: &AircraftState) -> bool {
        let dist_to_low_key = state.position_ft.distance_to(self.low_key_world_ft);
        let near_low_key = dist_to_low_key <= LOW_KEY_EXIT_RADIUS_FT;
        let agl_low_enough =
            state.alt_agl_ft <= SPIRAL_EXIT_AGL_FT + SPIRAL_EXIT_AGL_BUFFER_FT;
        near_low_key && self.aligned_with_downwind(state) && agl_low_enough
    }
}

impl GuidanceProfile for DeadStickLandingProfile {
    fn name(&self) -> &'static str {
        "dead_stick_landing"
    }

    fn preemption(&self) -> Result<(), String> {
        Err(
            "emergency landing active; only operator takeover or internal handoff may displace it"
                .into(),
        )
    }

    fn owns(&self) -> AxisSet {
        AxisSet::ALL
    }

    fn contribute(&mut self, state: &AircraftState, dt: f64) -> ProfileTick {
        // Suppress go-around: powerless aircraft can't climb. Stash
        // the reason for telemetry; zero the request.
        let mut safety = self.safety_monitor.evaluate(state, self.phase);
        if safety.request_go_around {
            self.last_safety_reason = safety.reason.clone();
            safety.request_go_around = false;
        }

        if self.phase == FlightPhase::Descent {
            if self.captured_at_descent_target(state) {
                // Above the spiral exit window — must bleed altitude
                // through the orbit overhead the runway. Otherwise
                // join the leg the descent route was aiming at
                // (Downwind from LowKey, Base from base-turn entry).
                self.phase = if state.alt_agl_ft
                    > SPIRAL_EXIT_AGL_FT + SPIRAL_EXIT_AGL_BUFFER_FT
                {
                    FlightPhase::PatternEntry
                } else {
                    self.capture_phase_low
                };
            }
        } else if self.phase == FlightPhase::PatternEntry {
            if self.ready_to_exit_spiral(state) {
                self.phase = FlightPhase::Downwind;
            }
        } else {
            // Mode_manager's adaptive base-turn relief assumes powered
            // flight: it tightens the pattern when gs is below
            // downwind_speed_kt, but dead-stick is *always* below it,
            // so the relief saturates and base would fire immediately.
            // Gate the turns ourselves on the geometry trigger.
            let mut clearances = PatternClearances::default();
            let rx = state.runway_x_ft.unwrap_or(0.0);
            // Base turn by energy, as in a power-off 180: every foot of
            // downwind past the threshold has to be glided back, so keep
            // going while high and turn once the base + final distance
            // needs a glide ratio of `dead_stick.base_turn_glide_ratio`. That extends
            // the downwind when high and turns early when low. Never
            // before leaving a minimum final, and never farther out than
            // `max_downwind_extension_ft` past the nominal base turn.
            let aim_x = self.runway_frame.touchdown_runway_x_ft();
            let ds = &self.config.dead_stick;
            let energy_says_turn = self.needed_glide_ratio(state, true) >= ds.base_turn_glide_ratio;
            let room_for_final = rx < aim_x - ds.min_final_ft;
            let extension_limit = rx < self.pattern.base_turn_x_ft - ds.max_downwind_extension_ft;
            if !((room_for_final && energy_says_turn) || extension_limit) {
                clearances.turn_base = false;
            }
            // Final turn: only allow when established on final or
            // most of the way along base.
            let on_final = self.pattern.is_established_on_final(
                state.runway_x_ft,
                state.runway_y_ft,
                state.track_deg,
            );
            let along_base_frac = {
                let leg = self.pattern.base_leg;
                let path = leg.end_ft - leg.start_ft;
                let path_len = path.length().max(1.0);
                let rel = state.position_ft - leg.start_ft;
                (rel.dot(path.normalized()) / path_len).clamp(0.0, 1.0)
            };
            if !on_final && along_base_frac < BASE_LEG_FRACTION_GATE {
                clearances.turn_final = false;
            }
            self.phase = self.mode_manager.update(&ModeManagerUpdate {
                phase: self.phase,
                state,
                route_manager: &self.route_manager,
                pattern: &self.pattern,
                safety_status: &safety,
                triggers: &PatternTriggers::default(),
                clearances: &clearances,
                force_go_around: false,
                stay_in_pattern: true,
                touch_and_go: false,
            });
        }

        // Touchdown: hand the ground roll to LandingRolloutProfile, with
        // the throttle locked closed and no exit taxiing.
        self.phase = touchdown_debounce(self.phase, state.on_ground, dt, &mut self.ground_contact_s);
        if self.phase == FlightPhase::Rollout {
            let rollout = LandingRolloutProfile::new(
                self.config.clone(),
                self.runway_frame.clone(),
                None,
            )
            .without_power()
            .with_go_around_reason(self.last_safety_reason.clone());
            return touchdown_handoff(rollout, state, dt);
        }

        let guidance = self.guidance_for_phase(state, self.phase);
        let mut guidance = self.safety_monitor.apply_limits(guidance, self.phase);
        // Belt-and-suspenders: every guidance branch already sets this,
        // but a missing throttle clamp here would re-enable the engine.
        guidance.throttle_limit = Some((0.0, 0.0));

        ProfileTick {
            contribution: guidance_to_contribution(guidance),
            hand_off: None,
        }
    }

    fn spatial_overlay(&self) -> Option<SpatialOverlay> {
        Some(SpatialOverlay {
            runway: Some(self.runway_frame.runway.clone()),
            roundout: (self.phase == FlightPhase::Final).then_some(self.mode_manager.roundout),
            pattern_legs: vec![LabeledLeg::new("FINAL", self.pattern.final_leg)],
            active_pattern_leg: (self.phase == FlightPhase::Final).then_some(0),
            ..Default::default()
        })
    }

    fn pattern_metadata(&self) -> Option<PatternMetadata> {
        Some(PatternMetadata {
            last_go_around_reason: self.last_safety_reason.clone(),
            airport_ident: self.config.airport.airport.clone(),
            runway_id: self.runway_frame.runway.id.clone(),
            phase: self.phase,
        })
    }

    fn next_transition_hint(&self, state: &AircraftState) -> Option<TransitionHint> {
        let eta_from = |distance_ft: f64| -> Option<f64> {
            if state.gs_kt < 5.0 || distance_ft <= 0.0 {
                return None;
            }
            let gs_fps = state.gs_kt * 1.6878;
            let eta = distance_ft / gs_fps;
            (eta.is_finite() && eta > 0.0).then(|| eta.min(900.0))
        };
        match self.phase {
            FlightPhase::Descent => {
                let dist_to_target =
                    state.position_ft.distance_to(self.descent_target_world_ft);
                Some(TransitionHint {
                    next_phase: FlightPhase::PatternEntry,
                    condition_text: format!(
                        "within {:.0} ft of pattern entry fix (now {:.0})",
                        LOW_KEY_CAPTURE_RADIUS_FT, dist_to_target
                    ),
                    eta_s: eta_from(
                        (dist_to_target - LOW_KEY_CAPTURE_RADIUS_FT).max(0.0),
                    ),
                })
            }
            FlightPhase::PatternEntry => Some(TransitionHint {
                next_phase: FlightPhase::Downwind,
                condition_text: format!(
                    "spiral exit: AGL ≤ {:.0} ft and heading toward downwind (now AGL {:.0})",
                    SPIRAL_EXIT_AGL_FT, state.alt_agl_ft
                ),
                eta_s: None,
            }),
            FlightPhase::Downwind => {
                let rx = state.runway_x_ft.unwrap_or(0.0);
                let target_x = self.pattern.base_turn_x_ft;
                let dist_ft = (rx - target_x).max(0.0);
                Some(TransitionHint {
                    next_phase: FlightPhase::Base,
                    condition_text: "abeam base-turn point".to_string(),
                    eta_s: eta_from(dist_ft),
                })
            }
            FlightPhase::Base => Some(TransitionHint {
                next_phase: FlightPhase::Final,
                condition_text: "established on final".to_string(),
                eta_s: None,
            }),
            FlightPhase::Final => {
                let target_agl = self.mode_manager.roundout_height_ft(state);
                let descent_remaining_ft = (state.landing_agl_ft() - target_agl).max(0.0);
                let eta = if state.vs_fpm < -10.0 {
                    let descent_fps = (-state.vs_fpm) / 60.0;
                    if descent_fps > 0.5 && descent_remaining_ft > 0.0 {
                        Some((descent_remaining_ft / descent_fps).min(900.0))
                    } else {
                        None
                    }
                } else {
                    None
                };
                Some(TransitionHint {
                    next_phase: FlightPhase::Roundout,
                    condition_text: format!(
                        "AGL ≤ {:.0} ft (now {:.0})",
                        target_agl, state.landing_agl_ft()
                    ),
                    eta_s: eta,
                })
            }
            FlightPhase::Roundout => Some(TransitionHint {
                next_phase: FlightPhase::Flare,
                condition_text: format!("AGL ≤ {:.0} ft", self.config.flare.flare_start_ft),
                eta_s: None,
            }),
            FlightPhase::Flare => Some(TransitionHint {
                next_phase: FlightPhase::Rollout,
                condition_text: "wheels on the ground".to_string(),
                eta_s: None,
            }),
            _ => None,
        }
    }
}

/// Pick the entry phase for a fresh dead-stick engagement based on the
/// aircraft's runway-frame position. Made `pub(crate)` so unit tests can
/// exercise the geometry table directly.
pub(crate) fn decide_entry_phase(
    state: &AircraftState,
    runway_frame: &RunwayFrame,
    pattern: &PatternGeometry,
) -> FlightPhase {
    let Vec2 { x: rx, y: ry } = runway_frame.to_runway_frame(state.position_ft);
    let side_sign = match runway_frame.runway.traffic_side {
        TrafficSide::Left => -1.0,
        TrafficSide::Right => 1.0,
    };
    let course = runway_frame.runway.course_deg;
    let track_aligned_with_course =
        wrap_degrees_180(course - state.track_deg).abs() <= 30.0;
    let track_reciprocal = wrap_degrees_180(
        wrap_degrees_360(course + 180.0) - state.track_deg,
    )
    .abs()
        <= 30.0;
    let on_pattern_side = side_sign * ry > 0.0;

    // Final: aligned with runway course on or near the extended centerline,
    // approach side (negative x).
    if rx <= -200.0 && rx >= -15000.0 && ry.abs() <= 300.0 && track_aligned_with_course {
        return FlightPhase::Final;
    }

    // Base: past the base-turn point on the pattern side, generally
    // perpendicular-ish to the runway.
    if rx <= pattern.base_turn_x_ft + 500.0
        && rx >= pattern.base_turn_x_ft - 1500.0
        && on_pattern_side
        && ry.abs() <= 1.5 * pattern.downwind_y_ft.abs()
        && ry.abs() >= 0.2 * pattern.downwind_y_ft.abs()
    {
        return FlightPhase::Base;
    }

    // Downwind: between the join point and base-turn point on the pattern
    // side, parallel to runway in the reciprocal direction.
    let downwind_y_abs = pattern.downwind_y_ft.abs();
    if on_pattern_side
        && (ry.abs() - downwind_y_abs).abs() <= 0.5 * downwind_y_abs
        && rx <= pattern.join_point_runway_ft.x + 500.0
        && rx >= pattern.base_turn_x_ft - 200.0
        && (track_reciprocal || track_aligned_with_course)
    {
        return FlightPhase::Downwind;
    }

    FlightPhase::Descent
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::load_default_config_bundle;
    use crate::types::{AircraftState, Vec2};

    fn airborne_state(position_ft: Vec2, alt_msl: f64, track_deg: f64) -> AircraftState {
        let mut s = AircraftState::synthetic_default();
        s.position_ft = position_ft;
        s.alt_msl_ft = alt_msl;
        s.alt_agl_ft = alt_msl - 500.0;
        s.track_deg = track_deg;
        s.heading_deg = track_deg;
        s.on_ground = false;
        s.gs_kt = 70.0;
        s.ias_kt = 70.0;
        s
    }

    fn fixture_runway_frame() -> RunwayFrame {
        let cfg = load_default_config_bundle();
        RunwayFrame::new(cfg.airport.runway)
    }

    #[test]
    fn entry_phase_far_from_runway_is_descent() {
        let cfg = load_default_config_bundle();
        let rf = fixture_runway_frame();
        let pattern = build_pattern_geometry(&rf, cfg.pattern.downwind_offset_ft, 0.0, 0.0);
        // 5 NM east of the threshold at 5000 ft, heading west.
        let pos = rf.to_world_frame(Vec2::new(0.0, -30000.0));
        let state = airborne_state(pos, 5500.0, 270.0);
        // Clear runway-frame coords so decide_entry_phase falls back to its
        // own runway-frame projection (the synthetic default leaves
        // runway_x_ft / runway_y_ft as None which mirrors the bridge state
        // before the runway is installed in PilotCore).
        let mut state = state;
        state.runway_x_ft = None;
        state.runway_y_ft = None;
        assert_eq!(decide_entry_phase(&state, &rf, &pattern), FlightPhase::Descent);
    }

    #[test]
    fn entry_phase_on_extended_centerline_is_final() {
        let cfg = load_default_config_bundle();
        let rf = fixture_runway_frame();
        let pattern = build_pattern_geometry(&rf, cfg.pattern.downwind_offset_ft, 0.0, 0.0);
        // 5000 ft on final, on centerline, heading runway course (0°).
        let pos = rf.to_world_frame(Vec2::new(-5000.0, 0.0));
        let mut state = airborne_state(pos, 1500.0, rf.runway.course_deg);
        state.runway_x_ft = Some(-5000.0);
        state.runway_y_ft = Some(0.0);
        assert_eq!(decide_entry_phase(&state, &rf, &pattern), FlightPhase::Final);
    }

    #[test]
    fn entry_phase_abeam_base_turn_pattern_side_is_base() {
        let cfg = load_default_config_bundle();
        let rf = fixture_runway_frame();
        let pattern = build_pattern_geometry(&rf, cfg.pattern.downwind_offset_ft, 0.0, 0.0);
        // Pattern side (left → y negative), past base turn x, mid-base
        // (between downwind y and centerline).
        let rf_pos = Vec2::new(pattern.base_turn_x_ft, pattern.downwind_y_ft * 0.5);
        let pos = rf.to_world_frame(rf_pos);
        // Track 90° (heading toward the runway from the west side).
        let mut state = airborne_state(pos, 1300.0, 90.0);
        state.runway_x_ft = Some(rf_pos.x);
        state.runway_y_ft = Some(rf_pos.y);
        assert_eq!(decide_entry_phase(&state, &rf, &pattern), FlightPhase::Base);
    }

    #[test]
    fn entry_phase_on_downwind_pattern_side_is_downwind() {
        let cfg = load_default_config_bundle();
        let rf = fixture_runway_frame();
        let pattern = build_pattern_geometry(&rf, cfg.pattern.downwind_offset_ft, 0.0, 0.0);
        // Mid-downwind on pattern side, heading reciprocal of runway course.
        let mid_x = (pattern.join_point_runway_ft.x + pattern.base_turn_x_ft) * 0.5;
        let rf_pos = Vec2::new(mid_x, pattern.downwind_y_ft);
        let pos = rf.to_world_frame(rf_pos);
        let recip = (rf.runway.course_deg + 180.0).rem_euclid(360.0);
        let mut state = airborne_state(pos, 1500.0, recip);
        state.runway_x_ft = Some(rf_pos.x);
        state.runway_y_ft = Some(rf_pos.y);
        assert_eq!(decide_entry_phase(&state, &rf, &pattern), FlightPhase::Downwind);
    }

    #[test]
    fn contribute_pins_throttle_to_zero() {
        let cfg = load_default_config_bundle();
        let rf = fixture_runway_frame();
        let pattern = build_pattern_geometry(&rf, cfg.pattern.downwind_offset_ft, 0.0, 0.0);
        // Mid-downwind seeding so we engage in Downwind.
        let mid_x = (pattern.join_point_runway_ft.x + pattern.base_turn_x_ft) * 0.5;
        let rf_pos = Vec2::new(mid_x, pattern.downwind_y_ft);
        let pos = rf.to_world_frame(rf_pos);
        let recip = (rf.runway.course_deg + 180.0).rem_euclid(360.0);
        let mut state = airborne_state(pos, 1500.0, recip);
        state.runway_x_ft = Some(rf_pos.x);
        state.runway_y_ft = Some(rf_pos.y);

        let mut profile = DeadStickLandingProfile::new(cfg, rf, &state);
        // A few ticks across phase boundaries — throttle stays at zero.
        for _ in 0..5 {
            let tick = profile.contribute(&state, 0.2);
            let limits = tick
                .contribution
                .throttle_limit
                .expect("dead-stick must always set throttle_limit");
            assert_eq!(limits, (0.0, 0.0));
        }
    }
}
