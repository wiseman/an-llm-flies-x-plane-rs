#[path = "../examples/support/b738_route.rs"]
mod b738_route;
#[path = "../examples/support/b738_selections.rs"]
mod b738_selections;
mod common;
#[allow(dead_code)]
#[path = "../examples/support/ksbd.rs"]
mod ksbd;
#[path = "../examples/support/ksbd_rules.rs"]
mod ksbd_rules;
#[path = "../examples/support/san_rules.rs"]
mod san_rules;

use b738_route::{B738Route, Stage};
use xplane_pilot::config::load_default_config_bundle;
use xplane_pilot::core::profiles::GuidanceProfile;
use xplane_pilot::guidance::runway_geometry::RunwayFrame;
use xplane_pilot::types::{Vec2, NM_TO_FT};

fn route(rehearsal: bool) -> B738Route {
    let mut runway = load_default_config_bundle().airport.runway;
    runway.course_deg = 70.34;
    runway.threshold_ft = Vec2::ZERO;
    B738Route::new(82.96, RunwayFrame::new(runway), 1084., rehearsal)
}

#[test]
fn san_final_requires_clearance_and_compatible_configuration() {
    let mut profile = route(true).with_glide(san_rules::GLIDE_DEG);
    let mut s = common::airborne_state(70.34, 160.);
    s.position_ft = profile
        .arrival
        .to_world_frame(Vec2::new(-6. * NM_TO_FT, 0.));
    s.alt_radio_agl_ft = Some(2000.);
    profile.select(san_rules::selections(70.34, 180., 5, false, false, false, 210.).unwrap());
    for (flaps, gear, cleared, ias) in [
        (15, true, false, 160.),
        (15, false, true, 160.),
        (10, true, true, 160.),
        (30, true, true, 180.),
    ] {
        assert!(san_rules::selections(70.34, 160., flaps, gear, true, cleared, ias).is_err());
    }
    let targets = profile.contribute(&s, 0.1).contribution;
    assert_eq!(targets.gear_down, Some(false));
    assert_eq!(profile.target_speed, 180.);
    assert_eq!(profile.flap_detent, 3);
    assert!(
        (profile.target_alt - (1084. + 61. + 6. * NM_TO_FT * 3.1_f64.to_radians().tan())).abs()
            < 0.1
    );
    for (flaps, detent) in [(15, 5), (30, 7)] {
        profile.select(san_rules::selections(70.34, 160., flaps, true, true, true, 160.).unwrap());
        assert_eq!(
            profile.contribute(&s, 0.1).contribution.gear_down,
            Some(true)
        );
        assert_eq!(profile.flap_detent, detent);
    }
}

#[test]
fn takeoff_and_configuration_follow_speed_height_and_distance() {
    use Stage::*;
    let mut profile = route(false);
    let mut s = common::airborne_state(82.96, 0.);
    s.position_ft = profile
        .arrival
        .to_world_frame(Vec2::new(-58. * NM_TO_FT, -10. * NM_TO_FT));
    s.on_ground = true;
    s.alt_radio_agl_ft = Some(10.);
    let c = profile.contribute(&s, 0.1).contribution;
    assert_eq!(c.brakes, Some(1.));
    assert_eq!(profile.flap_detent, 3);
    for _ in 0..160 {
        profile.contribute(&s, 0.1);
    }
    assert_eq!(profile.stage, Roll);
    s.ias_kt = 147.;
    let c = profile.contribute(&s, 0.1).contribution;
    assert_eq!(profile.stage, Rotate);
    assert_eq!(c.gear_down, Some(true));
    s.on_ground = false;
    s.alt_radio_agl_ft = Some(55.);
    s.alt_msl_ft = 160.;
    let c = profile.contribute(&s, 0.1).contribution;
    assert_eq!(profile.stage, Climb);
    assert_eq!(c.gear_down, Some(false));
    assert_eq!(c.target_track_deg, Some(82.96));
    s.ias_kt = 207.;
    s.alt_radio_agl_ft = Some(1700.);
    profile.contribute(&s, 0.1);
    assert_eq!(profile.flap_detent, 0);
    s.alt_msl_ft = 5400.;
    profile.contribute(&s, 0.1);
    assert_eq!(profile.stage, Cruise);
    s.position_ft = profile
        .arrival
        .to_world_frame(Vec2::new(-16. * NM_TO_FT, -900.));
    let c = profile.contribute(&s, 0.1).contribution;
    assert_eq!(profile.stage, Approach);
    assert_eq!(c.gear_down, Some(true));
    assert!(profile.target_track > 70.34);
    s.position_ft = profile
        .arrival
        .to_world_frame(Vec2::new(-9. * NM_TO_FT, 200.));
    profile.contribute(&s, 0.1);
    assert_eq!(profile.stage, Final);
    assert_eq!(profile.flap_detent, 7);
    assert!(profile.target_track < 70.34);
    assert!((profile.target_alt - 4012.).abs() < 5.);
}

#[test]
fn flare_uses_height_over_pavement_and_rollout_needs_wheel_contact() {
    use Stage::*;
    let mut profile = route(true);
    let mut s = common::airborne_state(70.34, 155.);
    s.alt_radio_agl_ft = Some(42.);
    s.alt_msl_ft = 1140.;
    s.position_ft = profile.arrival.to_world_frame(Vec2::new(-2000., 0.));
    profile.contribute(&s, 0.1);
    assert_eq!(profile.stage, Final);
    s.position_ft = profile.arrival.to_world_frame(Vec2::new(400., 0.));
    s.vs_fpm = -250.;
    let c = profile.contribute(&s, 0.1).contribution;
    assert_eq!(profile.stage, Flare);
    assert_eq!(c.throttle_limit, Some((0., 0.)));
    assert_eq!(c.brakes, Some(0.));
    s.position_ft = profile.arrival.to_world_frame(Vec2::new(1200., 8.));
    s.on_ground = true;
    s.vs_fpm = 0.;
    profile.contribute(&s, 0.1);
    assert_eq!(profile.stage, Rollout);
    let (x, y, vs) = profile.touchdown.unwrap();
    assert!((x - 1200.).abs() < 1. && (y - 8.).abs() < 1.);
    assert_eq!(vs, -250.);
    assert!(profile.contribute(&s, 0.1).contribution.brakes.unwrap() > 0.);
    s.on_ground = false;
    assert_eq!(profile.contribute(&s, 0.1).contribution.brakes, Some(0.));
}

use b738_selections::{Mode, Selections};
use ksbd_rules::{select, Clearances};

fn takeoff() -> Selections {
    Selections {
        mode: Mode::Takeoff,
        track_true: 83.,
        speed_kt: 230.,
        altitude_ft: 6000.,
        flaps: 5,
        gear_down: true,
    }
}

#[test]
fn pilot_needs_clearance_and_an_explicit_departure_command() {
    let mut p = route(false).await_pilot();
    let mut s = common::airborne_state(83., 0.);
    s.on_ground = true;
    s.alt_radio_agl_ft = Some(0.);
    assert!(select(&mut p, takeoff(), Clearances::default(), 0., 58.).is_err());
    for _ in 0..300 {
        assert_eq!(p.contribute(&s, 0.1).contribution.brakes, Some(1.));
    }
    let grants = Clearances {
        takeoff: true,
        ..Default::default()
    };
    select(&mut p, takeoff(), grants, 0., 58.).unwrap();
    assert_eq!(p.contribute(&s, 0.1).contribution.brakes, Some(1.));
    for _ in 0..160 {
        p.contribute(&s, 0.1);
    }
    assert_eq!(p.stage, Stage::Roll);
}

#[test]
fn pilot_flies_assigned_targets_and_must_select_descent_and_landing() {
    use Stage::*;
    let mut p = route(false).await_pilot();
    p.stage = Cruise;
    let mut s = common::airborne_state(83., 210.);
    s.position_ft = p.arrival.to_world_frame(Vec2::new(-25. * NM_TO_FT, -8000.));
    let mut grants = Clearances {
        takeoff: true,
        ..Default::default()
    };
    let mut cmd = Selections {
        mode: Mode::Track,
        track_true: 87.,
        speed_kt: 210.,
        flaps: 0,
        gear_down: false,
        ..takeoff()
    };
    select(&mut p, cmd, grants, 210., 25.).unwrap();
    let c = p.contribute(&s, 0.1).contribution;
    assert_eq!(c.target_track_deg, Some(87.));
    assert_eq!(p.target_alt, 6000.);
    assert_eq!(p.target_speed, 210.);
    assert_eq!(p.flap_detent, 0);
    assert_eq!(p.stage, Cruise);
    cmd.mode = Mode::Join;
    cmd.flaps = 5;
    cmd.speed_kt = 190.;
    select(&mut p, cmd, grants, 210., 23.).unwrap();
    p.contribute(&s, 0.1);
    assert_eq!(p.stage, Approach);
    assert_eq!(p.flap_detent, 3);
    assert!(p.target_track > 70.34);
    s.position_ft = p.arrival.to_world_frame(Vec2::new(-14. * NM_TO_FT, 0.));
    cmd.mode = Mode::Approach;
    assert!(select(&mut p, cmd, grants, 190., 14.).is_err());
    p.contribute(&s, 0.1);
    assert_eq!(p.target_alt, 6000.);
    grants.approach = true;
    select(&mut p, cmd, grants, 190., 14.).unwrap();
    p.contribute(&s, 0.1);
    assert_eq!(p.stage, Final);
    assert!(p.target_alt < 6000.);
    cmd.mode = Mode::Land;
    cmd.gear_down = true;
    cmd.flaps = 30;
    cmd.speed_kt = 155.;
    assert!(select(&mut p, cmd, grants, 155., 6.).is_err());
    grants.land = true;
    assert!(select(&mut p, cmd, grants, 190., 6.).is_err());
    assert_eq!(p.selections().unwrap().mode, Mode::Approach);
    select(&mut p, cmd, grants, 155., 6.).unwrap();
    s.position_ft = p.arrival.to_world_frame(Vec2::new(100., 0.));
    s.alt_radio_agl_ft = Some(42.);
    p.contribute(&s, 0.1);
    assert_eq!(p.stage, Flare);
}

#[test]
fn direct_ucudo_aims_at_the_fix_during_climb_without_starting_descent() {
    use ksbd::UCUDO;
    let mut profile = route(false).await_pilot().with_direct_to(UCUDO);
    profile.stage = Stage::Climb;
    let mut s = common::airborne_state(83., 0.);
    s.alt_radio_agl_ft = Some(2200.);
    s.alt_msl_ft = 2600.;
    s.ias_kt = 230.;
    let nm = 52.;
    s.position_ft = profile
        .arrival
        .to_world_frame(Vec2::new(-nm * NM_TO_FT, -9. * NM_TO_FT));
    let selection = Selections {
        mode: Mode::Join,
        track_true: 70.34,
        altitude_ft: 6000.,
        gear_down: false,
        speed_kt: 230.,
        flaps: 0,
    };
    select(&mut profile, selection, Clearances::default(), 230., nm).unwrap();
    profile.contribute(&s, 0.1);
    assert!((profile.target_track - 70.34 - (9. / (nm - UCUDO)).atan().to_degrees()).abs() < 0.001);
    assert_eq!(profile.stage, Stage::Climb);
    assert!(select(
        &mut profile,
        Selections {
            mode: Mode::Approach,
            ..selection
        },
        Clearances::default(),
        230.,
        nm
    )
    .is_err());
}
