mod common;

use xplane_pilot::config::load_default_config_bundle;
use xplane_pilot::core::b738_hold::B738Hold;
use xplane_pilot::core::mission_manager::PilotCore;
use xplane_pilot::core::profiles::{AltitudeHoldProfile, GuidanceProfile, PatternFlyProfile};
use xplane_pilot::guidance::runway_geometry::RunwayFrame;
use xplane_pilot::sim::datarefs::{GEAR_HANDLE_DOWN, THROTTLE_ALL};
use xplane_pilot::sim::simple_dynamics::SimpleAircraftModel;
use xplane_pilot::sim::xplane_bridge::control_writes;
use xplane_pilot::types::{heading_to_vector, Vec2, KT_TO_FPS};

#[test]
fn turn_takes_short_path_and_corrects_height_and_speed() {
    let mut hold = B738Hold::new(2., 6500., 230.);
    let mut s = common::airborne_state(358., 225.);
    s.alt_msl_ft = 6400.;
    let low = hold.contribute(&s, 0.1).contribution;
    assert!(low.target_bank_deg.unwrap() > 0.);
    s.heading_deg = 60.;
    s.ias_kt = 235.;
    s.alt_msl_ft = 6600.;
    let high = hold.contribute(&s, 0.1).contribution;
    assert_eq!(high.target_bank_deg, Some(-18.));
    assert!(high.throttle_limit.unwrap().1 < low.throttle_limit.unwrap().1);
    assert!(high.target_pitch_deg.unwrap() < low.target_pitch_deg.unwrap());
}

#[test]
fn pilot_sends_gear_up_and_all_engine_throttle() {
    let mut cfg = load_default_config_bundle();
    B738Hold::configure(&mut cfg);
    let mut raw = SimpleAircraftModel::new(cfg.clone(), Vec2::ZERO).initial_state();
    raw.ias_kt = 230.;
    raw.heading_deg = 225.;
    raw.ground_velocity_ft_s = heading_to_vector(225., 230. * KT_TO_FPS);
    raw.on_ground = false;
    raw.altitude_ft = 6500.;
    let mut pilot = PilotCore::new(cfg);
    pilot
        .engage_profile(Box::new(B738Hold::new(270., 6500., 230.)))
        .unwrap();
    let (_, cmd) = pilot.update(&raw, 0.1);
    assert!(cmd.aileron > 0.);
    assert_eq!(cmd.flaps, Some(0));
    let writes = control_writes(&cmd);
    assert!(writes.contains(&(GEAR_HANDLE_DOWN.name.to_string(), 0.)));
    assert!(writes.contains(&(THROTTLE_ALL.name.to_string(), cmd.throttle)));
}

#[test]
fn gear_is_lowered_when_no_profile_asks_for_it_up() {
    let cfg = load_default_config_bundle();
    let mut raw = SimpleAircraftModel::new(cfg.clone(), Vec2::ZERO).initial_state();
    raw.gear_down = false;
    raw.on_ground = false;
    raw.altitude_ft = cfg.pattern_altitude_msl_ft();
    raw.ias_kt = 80.;
    raw.ground_velocity_ft_s = heading_to_vector(raw.heading_deg, 80. * KT_TO_FPS);
    let frame = RunwayFrame::new(cfg.airport.runway.clone());
    let mut pilot = PilotCore::new(cfg.clone());
    let lowers = |cmd| control_writes(&cmd).contains(&(GEAR_HANDLE_DOWN.name.to_string(), 1.));
    pilot
        .engage_profile(Box::new(AltitudeHoldProfile::new(raw.altitude_ft)))
        .unwrap();
    assert!(lowers(pilot.update(&raw, 0.1).1), "altitude hold");
    pilot
        .engage_profile(Box::new(PatternFlyProfile::new(cfg, frame)))
        .unwrap();
    assert!(lowers(pilot.update(&raw, 0.1).1), "pattern");
}
