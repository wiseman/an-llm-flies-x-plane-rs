use xplane_pilot::config::load_default_config_bundle;
use xplane_pilot::core::dead_stick_profile::{candidate_state, forecast, DeadStickLandingProfile};
use xplane_pilot::core::mission_manager::PilotCore;
use xplane_pilot::core::profiles::{AxisSet, HeadingHoldProfile};
use xplane_pilot::core::supervisor::Capabilities;
use xplane_pilot::plan::compile::CompiledDelta;
use xplane_pilot::plan::fixtures::{kvny_georef, KvnyFixture};
use xplane_pilot::plan::gazetteer::GAZETTEER;
use xplane_pilot::plan::session::prepare;
use xplane_pilot::sim::simple_dynamics::{DynamicsState, SimpleAircraftModel};
use xplane_pilot::sim::xplane_bridge::{checked_scalar, control_writes};
use xplane_pilot::types::{heading_to_vector, Vec2};

fn airborne() -> (PilotCore, DynamicsState) {
    let cfg = load_default_config_bundle();
    let mut p = PilotCore::new(cfg.clone());
    let mut d = SimpleAircraftModel::new(cfg, Vec2::ZERO).initial_state();
    d.on_ground = false;
    d.altitude_ft = 2350.;
    d.heading_deg = 180.;
    d.roll_deg = 12.;
    d.pitch_deg = 5.;
    d.ias_kt = 75.;
    d.throttle_pos = 0.7;
    d.ground_velocity_ft_s = heading_to_vector(194., 125.);
    p.update(&d, 0.2);
    (p, d)
}
fn delta(code: &str) -> CompiledDelta {
    prepare(
        code,
        "KVNY",
        &load_default_config_bundle(),
        &GAZETTEER,
        &KvnyFixture,
        kvny_georef(),
        None,
    )
    .unwrap()
    .delta
}
const WAIT: &str = "heading(180).until(atc('base')).then(heading(240))";

#[test]
fn idle_partial_engagement_and_takeover_enforce_actual_write_scope() {
    let (mut p, d) = airborne();
    let (_, cmd) = p.update(&d, 0.2);
    assert!(control_writes(&cmd).is_empty());
    assert_eq!(cmd.throttle, d.throttle_pos);
    p.engage_profile(Box::new(HeadingHoldProfile::new(180., 25.)))
        .unwrap();
    let (_, cmd) = p.update(&d, 0.2);
    assert_eq!(cmd.axes, AxisSet::LATERAL);
    assert_eq!(control_writes(&cmd).len(), 2);
    assert_eq!(
        p.latest_snapshot
            .as_ref()
            .unwrap()
            .last_guidance
            .as_ref()
            .unwrap()
            .target_bank_deg,
        Some(0.)
    );
    p.engage_profile(Box::new(
        xplane_pilot::core::profiles::SpeedHoldProfile::new(75.),
    ))
    .unwrap();
    let orphan = p.update(&d, 0.2).1;
    assert_eq!(orphan.axes, AxisSet::LATERAL);
    assert_eq!(orphan.throttle, d.throttle_pos);
    let mut partial = cmd;
    partial.restrict(AxisSet::SPEED, d.throttle_pos);
    assert_eq!(control_writes(&partial).len(), 1);
    let outstanding = p.proposal().unwrap();
    p.take_over("human");
    assert!(p
        .commit_plan(outstanding, delta("heading(120)"), None)
        .is_err());
    assert!(p
        .engage_profile(Box::new(HeadingHoldProfile::new(125., 25.)))
        .is_err());
    for _ in 0..10 {
        assert!(control_writes(&p.update(&d, 0.2).1).is_empty());
    }
}

#[test]
fn grant_is_external_scoped_and_single_use() {
    let (mut p, d) = airborne();
    let wait = delta(WAIT);
    let release = delta("release('base')");
    let old = p.proposal().unwrap();
    p.commit_plan(old, wait.clone(), None).unwrap();
    assert_eq!(p.supervisor.pending, ["base"]);
    let mut change = delta("heading(270)");
    assert!(p
        .commit_plan(p.proposal().unwrap(), change.clone(), None)
        .is_err());
    change.go_around = true;
    assert!(p.commit_plan(p.proposal().unwrap(), change, None).is_err());
    assert!(p.disengage_profile("plan").is_err());
    p.update(&d, 0.2);
    assert_eq!(p.supervisor.pending, ["base"]);
    assert!(p.commit_plan(old, release.clone(), None).is_err());
    assert!(p
        .commit_plan(p.proposal().unwrap(), release.clone(), None)
        .is_err());
    p.supervisor.authorize("base", "controller", 0.).unwrap();
    p.commit_plan(p.proposal().unwrap(), release.clone(), None)
        .unwrap();
    p.update(&d, 0.2);
    assert!(p.supervisor.pending.is_empty());
    p.commit_plan(
        p.proposal().unwrap(),
        CompiledDelta {
            replace: true,
            ..wait
        },
        None,
    )
    .unwrap();
    p.update(&d, 0.2);
    assert_eq!(p.supervisor.pending, ["base"]);
    assert!(p.commit_plan(p.proposal().unwrap(), release, None).is_err());
    let mut later = d.clone();
    later.time_s = 181.;
    let (_, cmd) = p.update(&later, 0.2);
    assert!(p.supervisor.released);
    assert!(control_writes(&cmd).is_empty());
}

#[test]
fn delayed_or_unsupported_proposals_leave_authority_unchanged() {
    let (mut p, mut d) = airborne();
    let ticket = p.proposal().unwrap();
    d.time_s += 6.;
    p.update(&d, 0.2);
    let proposal = delta("heading(180)");
    assert!(p.commit_plan(ticket, proposal.clone(), None).is_err());
    p.supervisor.capabilities = Capabilities::OBSERVE;
    assert!(p
        .commit_plan(p.proposal().unwrap(), proposal, None)
        .is_err());
    assert!(p.control_axes().is_empty());
}

#[test]
fn no_agent_midflight_power_loss_invalidates_plan_and_preserves_glide() {
    let (mut p, mut d) = airborne();
    let proposal = delta("heading(180)\nmaintain(2350)");
    p.commit_plan(p.proposal().unwrap(), proposal.clone(), None)
        .unwrap();
    let stale = p.proposal().unwrap();
    let model = SimpleAircraftModel::new(p.config.clone(), Vec2::ZERO);
    for tick in 0..160 {
        if tick >= 25 {
            d.throttle_pos = 0.;
        }
        p.observe_power(tick < 25, d.time_s, false);
        let (_, mut cmd) = p.update(&d, 0.2);
        if tick >= 28 {
            assert_eq!(cmd.throttle, 0.);
            assert!(p.has_profile("emergency_glide"));
            assert!(!p.has_profile("plan"));
        }
        if tick >= 25 {
            cmd.throttle = 0.;
        }
        model.step(&mut d, &cmd, 0.2);
    }
    assert!(p
        .supervisor
        .intervention
        .as_ref()
        .unwrap()
        .contains("overdue"));
    assert!(p.commit_plan(stale, proposal.clone(), None).is_err());
    assert!(p
        .commit_plan(p.proposal().unwrap(), proposal, None)
        .is_err());
    assert!(p.disengage_profile("emergency_glide").is_err());
    assert!(p
        .engage_profile(Box::new(HeadingHoldProfile::new(90., 25.)))
        .is_err());
    assert!(p.has_profile("emergency_glide"));
    assert!((d.ias_kt - p.config.performance.vbg_kt).abs() < 12.);
}

#[test]
fn diversion_reprojects_position_and_elevation_and_locks_emergency_profile() {
    let (mut p, _) = airborne();
    let mut s = p.latest_snapshot.clone().unwrap().state;
    s.position_ft = p.runway_frame.to_world_frame(Vec2::new(-3600., 0.));
    s.alt_msl_ft = p.config.airport.field_elevation_ft + 720.;
    s.runway_x_ft = Some(8000.);
    s.runway_y_ft = Some(4000.);
    s.alt_agl_ft = 3000.;
    s.heading_deg = p.runway_frame.runway.course_deg;
    s.track_deg = s.heading_deg;
    let clean = candidate_state(&p.config, &s);
    assert_eq!(clean.alt_agl_ft, 720.);
    assert!((clean.runway_x_ft.unwrap() + 3600.).abs() < 0.1);
    assert!(clean.runway_dist_remaining_ft.is_none());
    let mut alternate = p.config.clone();
    alternate.airport.field_elevation_ft += 400.;
    alternate.airport.runway.course_deg += 90.;
    let mut other = airborne().0;
    other.latest_snapshot.as_mut().unwrap().state = s.clone();
    other.set_reference_config(alternate);
    let changed = &other.latest_snapshot.as_ref().unwrap().state;
    assert_eq!(changed.alt_agl_ft, 320.);
    assert!(changed.runway_x_ft.unwrap().abs() < 0.1);
    assert!((changed.runway_y_ft.unwrap().abs() - 3600.).abs() < 0.1);
    assert_ne!(
        changed.distance_to_touchdown_ft,
        clean.distance_to_touchdown_ft
    );
    let a = forecast(&p.config, &s).unwrap();
    let b = forecast(&p.config, &clean).unwrap();
    assert_eq!(a.along_ft, b.along_ft);
    let profile = DeadStickLandingProfile::new(p.config.clone(), p.runway_frame.clone(), &s);
    p.engage_profile(Box::new(profile)).unwrap();
    assert!(p
        .commit_plan(p.proposal().unwrap(), delta("heading(120)"), None)
        .is_err());
    assert!(p.disengage_profile("dead_stick_landing").is_err());
}

#[test]
fn invalid_sensor_values_are_not_zero_and_impact_precedes_clamp() {
    for v in [
        serde_json::json!([]),
        serde_json::json!("bad"),
        serde_json::Value::Null,
    ] {
        assert!(checked_scalar(&v).is_err());
    }
    let (mut p, mut d) = airborne();
    let model = SimpleAircraftModel::new(p.config.clone(), Vec2::ZERO);
    d.altitude_ft = p.config.airport.field_elevation_ft + 0.01;
    d.pitch_deg = -10.;
    d.ias_kt = 100.;
    let cmd = p.update(&d, 0.2).1;
    let impact = model.step(&mut d, &cmd, 0.2).unwrap();
    assert!(impact < -1500.);
    assert_eq!(d.vertical_speed_ft_s, 0.);
}

#[test]
fn limited_adapter_and_failed_transport_never_silently_accept_a_write() {
    use std::cell::Cell;
    use xplane_pilot::core::aircraft::AircraftOutput;
    use xplane_pilot::types::ActuatorCommands;
    struct Sink {
        sends: Cell<u32>,
        releases: Cell<u32>,
        capabilities: Capabilities,
    }
    impl AircraftOutput for Sink {
        fn capabilities(&self) -> Capabilities {
            self.capabilities
        }
        fn send(&self, _: &ActuatorCommands) -> anyhow::Result<()> {
            self.sends.set(self.sends.get() + 1);
            anyhow::bail!("simulated link failure")
        }
        fn relinquish(&self) -> anyhow::Result<()> {
            self.releases.set(self.releases.get() + 1);
            Ok(())
        }
    }
    for mode in [Capabilities::SIM, Capabilities::OBSERVE] {
        let sink = Sink {
            sends: Cell::default(),
            releases: Cell::default(),
            capabilities: mode,
        };
        let (mut p, d) = airborne();
        let stale = p.supervisor.revision;
        p.engage_airborne_holds(180., 2350., 75.);
        let (_, cmd) = p.update(&d, 0.2);
        let rev = p.supervisor.revision;
        p.deliver(&sink, stale, &cmd).unwrap();
        assert_eq!(sink.sends.get(), 0);
        assert!(p.deliver(&sink, rev, &cmd).is_err());
        assert!(p.supervisor.released);
        assert_eq!(sink.releases.get(), 1);
        p.deliver(&sink, rev, &cmd).unwrap();
        assert_eq!(sink.sends.get(), u32::from(mode.lateral));
    }
}

#[test]
fn partial_authority_does_not_expand_when_power_is_lost() {
    let (mut p, d) = airborne();
    p.engage_profile(Box::new(HeadingHoldProfile::new(180., 25.)))
        .unwrap();
    p.lose_power();
    let (_, cmd) = p.update(&d, 0.2);
    assert!(p.supervisor.released);
    assert!(control_writes(&cmd).is_empty());
}

#[test]
fn loss_of_combustion_triggers_glide_while_propeller_is_still_turning() {
    let (mut p, mut d) = airborne();
    p.engage_airborne_holds(180., 2350., 75.);
    // A short interruption that clears must not accumulate toward failure.
    p.observe_engine(1505., false, 0., false);
    p.observe_engine(1400., true, 0.4, false);
    p.observe_engine(1505., false, 1., false);
    p.observe_engine(893., false, 1.4, false);
    assert!(p.supervisor.capabilities.power);
    p.observe_engine(893., false, 1.5, false);
    d.time_s = 1.5;
    let (_, command) = p.update(&d, 0.1);
    assert!(!p.supervisor.capabilities.power);
    assert!(p.has_profile("emergency_glide"));
    assert_eq!(command.throttle, 0.);
}

#[test]
fn wheel_unloading_after_dead_stick_handoff_preserves_centerline_control() {
    use xplane_pilot::core::landing_rollout::LandingRolloutProfile;
    let (mut pilot, mut d) = airborne();
    let rollout =
        LandingRolloutProfile::new(pilot.config.clone(), pilot.runway_frame.clone(), None)
            .without_power();
    pilot.engage_profile(Box::new(rollout)).unwrap();
    d.position_ft = pilot.runway_frame.touchdown_point_ft();
    d.altitude_ft = pilot.config.airport.field_elevation_ft;
    d.throttle_pos = 0.;
    d.on_ground = true;
    pilot.lose_power();
    for grounded in [true, false, false, true] {
        d.time_s += 0.15;
        d.on_ground = grounded;
        d.agl_ft = Some(0.4);
        let (_, cmd) = pilot.update(&d, 0.15);
        assert!(pilot.has_profile("landing_rollout"));
        assert_eq!(cmd.brakes > 0., grounded);
        assert_eq!(cmd.throttle, 0.);
        assert!(pilot.supervisor.decision_due_s.is_none());
    }
    // Above the flare band the normal engine-out fallback still applies.
    d.on_ground = false;
    d.agl_ft = Some(50.);
    d.time_s += 0.15;
    pilot.update(&d, 0.15);
    assert!(pilot.has_profile("emergency_glide"));
}

#[test]
fn an_emergency_display_name_does_not_confer_emergency_authority() {
    use xplane_pilot::core::profiles::{GuidanceProfile, ProfileTick};
    use xplane_pilot::types::AircraftState;

    struct Impostor;
    impl GuidanceProfile for Impostor {
        fn name(&self) -> &'static str {
            "dead_stick_landing"
        }
        fn owns(&self) -> AxisSet {
            AxisSet::ALL
        }
        fn contribute(&mut self, _: &AircraftState, _: f64) -> ProfileTick {
            unreachable!()
        }
    }

    let (mut pilot, state) = airborne();
    pilot.engage_airborne_holds(180., 2350., 75.);
    pilot.lose_power();
    pilot.update(&state, 0.2);
    assert!(pilot.engage_profile(Box::new(Impostor)).is_err());
    assert!(pilot.has_profile("emergency_glide"));
}

#[test]
fn all_taxi_modes_require_ground_authority() {
    use xplane_pilot::core::profiles::TaxiProfile;
    let mut pilot = PilotCore::new(load_default_config_bundle());
    pilot.supervisor.capabilities.ground = false;
    for profile in [
        TaxiProfile::new(vec![], vec![]),
        TaxiProfile::new(vec![], vec![]).parking_at("Ramp"),
        TaxiProfile::new_line_up(vec![], vec![]),
    ] {
        assert!(pilot.engage_profile(Box::new(profile)).is_err());
    }
}
