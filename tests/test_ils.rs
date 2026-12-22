mod common;

use xplane_pilot::core::ils_profile::{IlsProfile, Needles};
use xplane_pilot::core::profiles::GuidanceProfile;
use xplane_pilot::types::VerticalMode;

#[test]
fn intercept_requires_both_needles_and_fresh_samples() {
    let mut p = IlsProfile::new(1.0, 925.0);
    let mut state = common::airborne_state(359.0, 80.0);
    state.alt_msl_ft = 920.0;
    state.alt_agl_ft = 860.0;
    for (loc, gs) in [(0.9, 0.0), (0.0, -1.0), (0.0, 1.0)] {
        p.observe(Needles {
            localizer: loc,
            glideslope: gs,
        });
        let c = p.contribute(&state, 0.1).contribution;
        assert_eq!(c.target_altitude_ft, Some(925.0));
        assert_eq!(c.vertical_mode, Some(VerticalMode::Tecs));
        assert!(!p.captured());
        if loc > 0.0 {
            assert!(c.target_bank_deg.unwrap() < 0.0);
        }
    }
    for (loc, gs) in [(-0.1, -0.1), (0.0, 0.4), (0.0, -0.5)] {
        p.observe(Needles {
            localizer: loc,
            glideslope: gs,
        });
        let c = p.contribute(&state, 0.1).contribution;
        assert!(p.captured());
        assert_eq!(c.vertical_mode, Some(VerticalMode::GlidepathTrack));
        assert!(c.target_bank_deg.unwrap() > 0.0);
        let correction = c.target_altitude_ft.unwrap() - state.alt_msl_ft;
        assert!(correction * gs < 0.0 && correction.abs() <= 35.0);
    }
    let c = p.contribute(&state, 0.1).contribution;
    assert!(!p.captured());
    assert_eq!(c.vertical_mode, Some(VerticalMode::Tecs));
}

#[test]
fn pilot_flies_an_offset_intercept_to_the_test_floor() {
    use xplane_pilot::config::load_default_config_bundle;
    use xplane_pilot::core::mission_manager::PilotCore;
    use xplane_pilot::sim::simple_dynamics::SimpleAircraftModel;
    use xplane_pilot::types::{heading_to_vector, Vec2, KT_TO_FPS};

    let mut cfg = load_default_config_bundle();
    cfg.airport.field_elevation_ft = 60.0;
    cfg.airport.runway.course_deg = 314.865;
    let model = SimpleAircraftModel::new(cfg.clone(), Vec2::ZERO);
    let mut pilot = PilotCore::new(cfg);
    let frame = &model.runway_frame;
    let course = frame.runway.course_deg;
    let mut raw =
        model.initial_state_at(frame.to_world_frame(Vec2::new(-17500., 430.)), course, 925.);
    raw.on_ground = false;
    raw.ias_kt = 80.;
    raw.throttle_pos = 0.5;
    raw.ground_velocity_ft_s = heading_to_vector(course, 80. * KT_TO_FPS);
    pilot
        .engage_profile(Box::new(IlsProfile::new(course, 925.)))
        .unwrap();

    // Synthetic transmitters intentionally offset from the configured
    // runway. Following the geometric final would miss the radio course.
    let mut stable_ticks = 0;
    for _ in 0..1600 {
        let pos = frame.to_runway_frame(raw.position_ft);
        let loc = (pos.y + 90.).atan2(10500. - pos.x).to_degrees();
        let gs = ((raw.altitude_ft - 32.).atan2(2900. - pos.x).to_degrees() - 3.) / 0.3;
        let p = pilot.profile_mut::<IlsProfile>().unwrap();
        p.observe(Needles {
            localizer: loc,
            glideslope: gs,
        });
        let (s, commands) = pilot.update(&raw, 0.1);
        if pilot.profile_mut::<IlsProfile>().unwrap().captured()
            && loc.abs() < 0.5
            && gs.abs() < 0.5
        {
            stable_ticks += 1;
        } else {
            stable_ticks = 0;
        }
        if s.alt_agl_ft <= 250. {
            assert!(
                stable_ticks >= 200,
                "stable ticks {stable_ticks}, LOC {loc}, GS {gs}"
            );
            assert!((pos.y + 90.).abs() < 25., "y = {}", pos.y);
            assert!((75.0..85.0).contains(&s.ias_kt));
            return;
        }
        model.step(&mut raw, &commands, 0.1);
    }
    panic!("did not reach test floor");
}
