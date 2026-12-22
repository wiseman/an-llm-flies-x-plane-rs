#[allow(dead_code)]
#[path = "../examples/support/b738_departure.rs"]
mod b738_departure;
#[path = "../examples/support/b738_route.rs"]
mod b738_route;
#[path = "../examples/support/b738_selections.rs"]
mod b738_selections;
mod common;
use b738_departure::{Axis, Departure};
use b738_route::{B738Route, Stage};
use b738_selections::{Mode, Selections};
use xplane_pilot::{
    config::load_default_config_bundle, core::profiles::GuidanceProfile,
    guidance::runway_geometry::RunwayFrame, types::Vec2,
};

#[test]
fn departure_does_not_begin_a_glide_without_a_pilot_selection() {
    let frame = RunwayFrame::new(load_default_config_bundle().airport.runway);
    let powered = B738Route::new(32., frame, 17., false).with_selections(Selections {
        mode: Mode::Takeoff,
        track_true: 347.5,
        altitude_ft: 2310.,
        speed_kt: 220.,
        flaps: 5,
        gear_down: true,
    });
    let mut profile = Departure::new(powered);
    let river = Axis {
        point: Vec2::ZERO,
        course: 0.,
        water: true,
    };
    assert!(profile.glide(river, 200., 0, false, 220.).is_err());
    profile.powered.stage = Stage::Cruise;
    let mut s = common::airborne_state(347.5, 210.);
    s.alt_msl_ft = 2310.;
    s.alt_radio_agl_ft = Some(2000.);
    s.position_ft = Vec2::new(5000., 0.);
    let before = profile.contribute(&s, 0.1).contribution;
    assert!(before.throttle_limit.unwrap().0 > 0.);
    assert_eq!(before.target_track_deg, Some(347.5));
    assert!(profile.glide(river, 200., 0, true, 210.).is_err());
    assert!(profile.glide(river, 160., 15, false, 210.).is_err());
    assert!(profile.target.is_none());
    profile.glide(river, 200., 0, false, 210.).unwrap();
    let after = profile.contribute(&s, 0.1).contribution;
    assert_eq!(after.throttle_limit, Some((0., 0.)));
    assert_eq!(after.gear_down, Some(false));
    assert!(after.target_bank_deg.unwrap() < 0.);
    s.alt_radio_agl_ft = Some(15.);
    assert!(
        profile
            .contribute(&s, 0.1)
            .contribution
            .target_bank_deg
            .unwrap()
            .abs()
            < 1.
    );
}
