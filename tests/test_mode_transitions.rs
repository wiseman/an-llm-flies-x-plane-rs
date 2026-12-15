mod common;
use common::state_with;

use xplane_pilot::config::load_default_config_bundle;
use xplane_pilot::core::mode_manager::{
    ModeManager, ModeManagerUpdate, PatternClearances, PatternTriggers,
};
use xplane_pilot::core::safety_monitor::SafetyStatus;
use xplane_pilot::guidance::pattern_manager::build_pattern_geometry;
use xplane_pilot::guidance::route_manager::RouteManager;
use xplane_pilot::guidance::runway_geometry::RunwayFrame;
use xplane_pilot::types::FlightPhase;

fn fixtures() -> (
    xplane_pilot::config::ConfigBundle,
    ModeManager,
    xplane_pilot::guidance::pattern_manager::PatternGeometry,
    RouteManager,
    SafetyStatus,
) {
    let config = load_default_config_bundle();
    let mode_manager = ModeManager::new(config.clone());
    let rf = RunwayFrame::new(config.airport.runway.clone());
    let pattern = build_pattern_geometry(&rf, config.pattern.downwind_offset_ft, 0.0, 0.0);
    let route = RouteManager::new(vec![]);
    let safe = SafetyStatus {
        request_go_around: false,
        reason: None,
        bank_limit_deg: config.limits.max_bank_pattern_deg,
    };
    (config, mode_manager, pattern, route, safe)
}

#[allow(clippy::too_many_arguments)]
fn update(
    mm: &ModeManager,
    phase: FlightPhase,
    state: &xplane_pilot::types::AircraftState,
    rm: &RouteManager,
    p: &xplane_pilot::guidance::pattern_manager::PatternGeometry,
    s: &SafetyStatus,
    turn_base_now: bool,
    force_go_around: bool,
    stay_in_pattern: bool,
    touch_and_go: bool,
) -> FlightPhase {
    let triggers = PatternTriggers {
        turn_base: turn_base_now,
        ..Default::default()
    };
    let clearances = PatternClearances::default();
    mm.update(&ModeManagerUpdate {
        phase,
        state,
        route_manager: rm,
        pattern: p,
        safety_status: s,
        triggers: &triggers,
        clearances: &clearances,
        force_go_around,
        stay_in_pattern,
        touch_and_go,
    })
}

#[test]
fn downwind_does_not_skip_directly_to_flare() {
    let (_cfg, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = 8.0;
        s.runway_x_ft = Some(pattern.base_turn_x_ft + 500.0);
        s.runway_y_ft = Some(pattern.downwind_y_ft);
    });
    assert_eq!(
        update(&mm, FlightPhase::Downwind, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Downwind
    );
}

#[test]
fn pattern_sequence_advances_one_phase_at_a_time() {
    let (cfg, mm, pattern, rm, safe) = fixtures();
    let downwind_state = state_with(|s| {
        s.runway_x_ft = Some(pattern.base_turn_x_ft - 10.0);
        s.runway_y_ft = Some(pattern.downwind_y_ft);
        s.track_deg = 180.0;
    });
    assert_eq!(
        update(&mm, FlightPhase::Downwind, &downwind_state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Base
    );
    let base_state = state_with(|s| {
        s.runway_x_ft = Some(-1500.0);
        s.runway_y_ft = Some(40.0);
        s.track_deg = 0.0;
    });
    assert_eq!(
        update(&mm, FlightPhase::Base, &base_state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Final
    );
    let final_state = state_with(|s| {
        s.alt_agl_ft = cfg.flare.roundout_height_ft - 1.0;
        s.runway_x_ft = Some(-300.0);
    });
    assert_eq!(
        update(&mm, FlightPhase::Final, &final_state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Roundout
    );
    let roundout_state = state_with(|s| {
        s.alt_agl_ft = cfg.flare.flare_start_ft - 1.0;
        s.runway_x_ft = Some(50.0);
    });
    assert_eq!(
        update(&mm, FlightPhase::Roundout, &roundout_state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Flare
    );
}

#[test]
fn roundout_persists_between_roundout_and_flare_heights() {
    let (cfg, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = (cfg.flare.roundout_height_ft + cfg.flare.flare_start_ft) * 0.5;
        s.runway_x_ft = Some(0.0);
    });
    assert_eq!(
        update(&mm, FlightPhase::Roundout, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Roundout
    );
}

// The roundout/flare triggers must run off the geometric (mesh) AGL when
// the backend provides one — the field-referenced baro AGL is wrong by
// however far the terrain mesh sits from the apt.dat airport elevation.
#[test]
fn roundout_and_flare_trigger_on_radio_agl_not_field_agl() {
    let (cfg, mm, pattern, rm, safe) = fixtures();
    // Field-referenced AGL says we're at flare height, but the radar
    // altimeter says 40 ft — mesh sits below the database elevation.
    // Must stay on Final rather than round out in mid-air.
    let high_state = state_with(|s| {
        s.alt_agl_ft = cfg.flare.roundout_height_ft - 1.0;
        s.alt_radio_agl_ft = Some(40.0);
        s.runway_x_ft = Some(-300.0);
    });
    assert_eq!(
        update(&mm, FlightPhase::Final, &high_state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Final
    );
    // Opposite sign: baro AGL still reads 30 ft but the wheels are
    // nearly on the pavement. Must round out now, not below ground.
    let low_state = state_with(|s| {
        s.alt_agl_ft = 30.0;
        s.alt_radio_agl_ft = Some(cfg.flare.roundout_height_ft - 1.0);
        s.runway_x_ft = Some(-300.0);
    });
    assert_eq!(
        update(&mm, FlightPhase::Final, &low_state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Roundout
    );
    let flare_state = state_with(|s| {
        s.alt_agl_ft = 25.0;
        s.alt_radio_agl_ft = Some(cfg.flare.flare_start_ft - 1.0);
        s.runway_x_ft = Some(50.0);
    });
    assert_eq!(
        update(&mm, FlightPhase::Roundout, &flare_state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Flare
    );
}

#[test]
fn slow_downwind_can_turn_base_soon_after_abeam() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.runway_x_ft = Some(500.0);
        s.runway_y_ft = Some(pattern.downwind_y_ft);
        s.threshold_abeam = true;
        s.gs_kt = 35.0;
        s.ias_kt = 65.0;
    });
    assert_eq!(
        update(&mm, FlightPhase::Downwind, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Base
    );
}

#[test]
fn normal_speed_downwind_does_not_turn_base_at_abeam() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.runway_x_ft = Some(500.0);
        s.runway_y_ft = Some(pattern.downwind_y_ft);
        s.threshold_abeam = true;
        s.gs_kt = 80.0;
        s.ias_kt = 80.0;
    });
    assert_eq!(
        update(&mm, FlightPhase::Downwind, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Downwind
    );
}

#[test]
fn takeoff_roll_rotates_at_vr_when_on_centerline() {
    let (cfg, mm, pattern, rm, safe) = fixtures();
    let vr = cfg.performance.vr_kt;
    let state = state_with(|s| {
        s.on_ground = true;
        s.alt_agl_ft = 0.0;
        s.runway_x_ft = Some(2000.0);
        s.runway_y_ft = Some(0.0);
        s.centerline_error_ft = Some(5.0);
        s.ias_kt = vr + 1.0;
        s.gs_kt = vr + 1.0;
    });
    assert_eq!(
        update(&mm, FlightPhase::TakeoffRoll, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Rotate
    );
}

#[test]
fn takeoff_roll_does_not_rotate_before_vr() {
    let (cfg, mm, pattern, rm, safe) = fixtures();
    let vr = cfg.performance.vr_kt;
    let state = state_with(|s| {
        s.on_ground = true;
        s.ias_kt = vr - 5.0;
        s.gs_kt = vr - 5.0;
        s.centerline_error_ft = Some(0.0);
    });
    assert_eq!(
        update(&mm, FlightPhase::TakeoffRoll, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::TakeoffRoll
    );
}

#[test]
fn takeoff_roll_rotates_with_moderate_crosswind_centerline_error() {
    let (cfg, mm, pattern, rm, safe) = fixtures();
    let vr = cfg.performance.vr_kt;
    let state = state_with(|s| {
        s.on_ground = true;
        s.ias_kt = vr + 1.0;
        s.gs_kt = vr + 1.0;
        s.centerline_error_ft = Some(40.0);
    });
    assert_eq!(
        update(&mm, FlightPhase::TakeoffRoll, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Rotate
    );
}

#[test]
fn takeoff_roll_does_not_rotate_when_way_off_centerline_on_ground() {
    let (cfg, mm, pattern, rm, safe) = fixtures();
    let vr = cfg.performance.vr_kt;
    let state = state_with(|s| {
        s.on_ground = true;
        s.ias_kt = vr + 1.0;
        s.gs_kt = vr + 1.0;
        s.centerline_error_ft = Some(200.0);
    });
    assert_eq!(
        update(&mm, FlightPhase::TakeoffRoll, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::TakeoffRoll
    );
}

#[test]
fn airborne_bailout_rotates_even_when_way_off_centerline() {
    let (cfg, mm, pattern, rm, safe) = fixtures();
    let vr = cfg.performance.vr_kt;
    let state = state_with(|s| {
        s.on_ground = false;
        s.alt_agl_ft = 5.0;
        s.centerline_error_ft = Some(500.0);
        s.ias_kt = vr + 20.0;
        s.gs_kt = vr + 20.0;
    });
    assert_eq!(
        update(&mm, FlightPhase::TakeoffRoll, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Rotate
    );
}

#[test]
fn preflight_on_ground_goes_to_takeoff_roll() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.on_ground = true;
        s.ias_kt = 0.0;
        s.gs_kt = 0.0;
        s.alt_agl_ft = 0.0;
    });
    assert_eq!(
        update(&mm, FlightPhase::Preflight, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::TakeoffRoll
    );
}

#[test]
fn preflight_airborne_above_vr_skips_straight_to_initial_climb() {
    let (cfg, mm, pattern, rm, safe) = fixtures();
    let vr = cfg.performance.vr_kt;
    let state = state_with(|s| {
        s.on_ground = false;
        s.ias_kt = vr + 40.0;
        s.gs_kt = vr + 40.0;
        s.alt_agl_ft = 300.0;
    });
    assert_eq!(
        update(&mm, FlightPhase::Preflight, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::InitialClimb
    );
}

#[test]
fn initial_climb_below_crosswind_altitude_stays_in_initial_climb_with_stay_in_pattern() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = 500.0;
        s.vs_fpm = 800.0;
        s.on_ground = false;
    });
    assert_eq!(
        update(&mm, FlightPhase::InitialClimb, &state, &rm, &pattern, &safe, false, false, true, false),
        FlightPhase::InitialClimb
    );
}

#[test]
fn initial_climb_above_crosswind_altitude_turns_crosswind() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = 750.0;
        s.vs_fpm = 800.0;
        s.on_ground = false;
    });
    assert_eq!(
        update(&mm, FlightPhase::InitialClimb, &state, &rm, &pattern, &safe, false, false, true, false),
        FlightPhase::Crosswind
    );
}

#[test]
fn level_initial_climb_above_turn_altitude_still_turns_crosswind() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = 900.0;
        s.vs_fpm = 0.0;
        s.on_ground = false;
    });
    assert_eq!(
        update(&mm, FlightPhase::InitialClimb, &state, &rm, &pattern, &safe, false, false, true, false),
        FlightPhase::Crosswind
    );
}

#[test]
fn sinking_initial_climb_above_turn_altitude_holds_runway_heading() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = 900.0;
        s.vs_fpm = -600.0;
        s.on_ground = false;
    });
    assert_eq!(
        update(&mm, FlightPhase::InitialClimb, &state, &rm, &pattern, &safe, false, false, true, false),
        FlightPhase::InitialClimb
    );
    assert_eq!(
        update(&mm, FlightPhase::InitialClimb, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::InitialClimb
    );
}

#[test]
fn level_aircraft_above_rotate_height_enters_initial_climb() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = 25.0;
        s.vs_fpm = 0.0;
        s.on_ground = false;
    });
    assert_eq!(
        update(&mm, FlightPhase::Rotate, &state, &rm, &pattern, &safe, false, false, true, false),
        FlightPhase::InitialClimb
    );
}

#[test]
fn initial_climb_without_stay_in_pattern_uses_enroute_flow() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = 450.0;
        s.vs_fpm = 800.0;
        s.on_ground = false;
    });
    assert_eq!(
        update(&mm, FlightPhase::InitialClimb, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::EnrouteClimb
    );
}

#[test]
fn crosswind_holds_until_heading_captured_and_at_offset() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = 900.0;
        s.runway_x_ft = Some(5000.0);
        s.runway_y_ft = Some(-500.0);
        s.heading_deg = 270.0;
        s.track_deg = 270.0;
        s.on_ground = false;
    });
    assert_eq!(
        update(&mm, FlightPhase::Crosswind, &state, &rm, &pattern, &safe, false, false, true, false),
        FlightPhase::Crosswind
    );
}

#[test]
fn crosswind_transitions_to_downwind_when_captured_and_at_offset() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = 950.0;
        s.runway_x_ft = Some(5000.0);
        s.runway_y_ft = Some(pattern.downwind_y_ft);
        s.heading_deg = 270.0;
        s.track_deg = 270.0;
        s.on_ground = false;
    });
    assert_eq!(
        update(&mm, FlightPhase::Crosswind, &state, &rm, &pattern, &safe, false, false, true, false),
        FlightPhase::Downwind
    );
}

#[test]
fn crosswind_does_not_transition_at_offset_on_wrong_side() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = 950.0;
        s.runway_x_ft = Some(5000.0);
        s.runway_y_ft = Some(-pattern.downwind_y_ft);
        s.heading_deg = 270.0;
        s.track_deg = 270.0;
        s.on_ground = false;
    });
    assert_eq!(
        update(&mm, FlightPhase::Crosswind, &state, &rm, &pattern, &safe, false, false, true, false),
        FlightPhase::Crosswind
    );
}

#[test]
fn touch_and_go_on_ground_goes_to_takeoff_roll() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = 5.0;
        s.on_ground = true;
        s.ias_kt = 55.0;
    });
    assert_eq!(
        update(&mm, FlightPhase::Flare, &state, &rm, &pattern, &safe, false, false, false, true),
        FlightPhase::TakeoffRoll
    );
}

#[test]
fn ground_contact_on_final_goes_to_rollout_even_with_stale_agl() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = 35.0;
        s.on_ground = true;
        s.ias_kt = 50.0;
    });
    assert_eq!(
        update(&mm, FlightPhase::Final, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Rollout
    );
}

#[test]
fn go_around_persists_even_above_400_agl() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let state = state_with(|s| {
        s.alt_agl_ft = 600.0;
        s.vs_fpm = 500.0;
        s.on_ground = false;
    });
    assert_eq!(
        update(&mm, FlightPhase::GoAround, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::GoAround
    );
}

#[test]
fn base_turn_nominal_point_matches_downwind_offset() {
    let (cfg, _, pattern, _, _) = fixtures();
    assert_eq!(pattern.base_turn_x_ft, -cfg.pattern.downwind_offset_ft);
}

#[test]
fn base_does_not_transition_at_start_of_leg() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let base_start = pattern.base_leg.start_ft;
    let state = state_with(|s| {
        s.position_ft = base_start;
        s.runway_x_ft = Some(pattern.base_leg.start_ft.x);
        s.runway_y_ft = Some(pattern.base_leg.start_ft.y);
        s.track_deg = 180.0;
        s.alt_agl_ft = 900.0;
    });
    assert_eq!(
        update(&mm, FlightPhase::Base, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Base
    );
}

#[test]
fn base_transitions_near_end_of_leg() {
    let (_, mm, pattern, rm, safe) = fixtures();
    let leg = pattern.base_leg;
    let delta = leg.end_ft - leg.start_ft;
    let near_end = leg.start_ft + delta * 0.9;
    let state = state_with(|s| {
        s.position_ft = near_end;
        s.runway_x_ft = Some(near_end.x);
        s.runway_y_ft = Some(near_end.y);
        s.track_deg = 90.0;
        s.alt_agl_ft = 600.0;
    });
    assert_eq!(
        update(&mm, FlightPhase::Base, &state, &rm, &pattern, &safe, false, false, false, false),
        FlightPhase::Final
    );
}

#[test]
fn roundout_depends_on_sink_and_approach_configuration() {
    use xplane_pilot::guidance::flare_profile::Roundout;
    let (_, mm, pattern, rm, safe) = fixtures();
    let mut glide = mm.clone();
    glide.roundout = Roundout::DeadStick;
    let mut s = state_with(|s| {
        s.alt_agl_ft = 5.;
        s.alt_radio_agl_ft = Some(17.);
        s.ias_kt = 62.;
        s.flap_index = 30;
        s.vs_fpm = -360.;
    });
    let phase = |state: &xplane_pilot::types::AircraftState, safety: &SafetyStatus| {
        update(
            &mm,
            FlightPhase::Final,
            state,
            &rm,
            &pattern,
            safety,
            false,
            false,
            false,
            false,
        )
    };
    assert_eq!(mm.roundout_height_ft(&s), 14.);
    assert_eq!(glide.roundout_height_ft(&s), 20.);
    assert_eq!(phase(&s, &safe), FlightPhase::Final);
    s.alt_radio_agl_ft = Some(14.);
    assert_eq!(phase(&s, &safe), FlightPhase::Roundout);
    s.flap_index = 20;
    assert_eq!(mm.roundout_height_ft(&s), 20.);
    s.flap_index = 30;
    s.alt_radio_agl_ft = Some(18.);
    s.vs_fpm = -500.;
    assert_eq!(mm.roundout_height_ft(&s), 18.75);
    assert_eq!(glide.roundout_height_ft(&s), 20.);
    assert_eq!(phase(&s, &safe), FlightPhase::Roundout);

    s.alt_radio_agl_ft = Some(22.);
    s.vs_fpm = -900.;
    assert_eq!(mm.roundout_height_ft(&s), 22.5);
    assert_eq!(glide.roundout_height_ft(&s), 22.5);
    assert_eq!(phase(&s, &safe), FlightPhase::Roundout);
    s.vs_fpm = -1800.;
    assert_eq!(mm.roundout_height_ft(&s), 25.);
    assert_eq!(glide.roundout_height_ft(&s), 25.);
    let monitor = xplane_pilot::core::safety_monitor::SafetyMonitor::new(mm.config.clone());
    assert_eq!(
        phase(&s, &monitor.evaluate(&s, FlightPhase::Final)),
        FlightPhase::GoAround
    );
}
