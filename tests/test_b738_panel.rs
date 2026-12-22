// Exercise the same cockpit stream as the live example without a simulator.
#[path = "../examples/support/b738_panel.rs"]
mod b738_panel;

use b738_panel::{Sample, Trends};

fn sample(t: f64, n2_pct: [f64; 2], active_annunciators: Vec<&'static str>) -> Sample {
    Sample {
        t,
        n2_pct,
        active_annunciators,
        ias_kt: 210.,
        vs_fpm: -1300.,
        n1_pct: [65., 65.],
        egt_c: [600., 600.],
        fuel_flow_kg_s: [0.39657, 0.39657],
    }
}

#[test]
fn cockpit_subscriptions_do_not_include_fault_injection() {
    let refs: Vec<_> = b738_panel::subscriptions().map(|d| d.name).collect();
    assert!(refs.contains(&"laminar/B738/annunciator/master_caution_light"));
    assert!(refs.contains(&"laminar/B738/annunciator/six_pack_eng"));
    assert!(refs.contains(&"laminar/B738/annunciator/fire_bell_annun"));
    assert!(refs
        .iter()
        .all(|name| name.starts_with("laminar/B738/annunciator/")
            || name.starts_with("sim/cockpit2/annunciators/")
            || name.starts_with("sim/cockpit2/engine/indicators/")));
}

#[test]
fn one_spool_down_only_interrupts_once_and_retains_the_baseline() {
    let mut trends = Trends::default();
    for (t, left, right, wake) in [
        (8., 89., 89., false),
        (10.1, 89., 89., false),
        (10.6, 74., 89., true),
        (11.2, 62., 88., false),
        (15., 40., 81., false),
        (28., 40., 76., false),
    ] {
        assert_eq!(trends.observe(sample(t, [left, right], vec![])), wake);
    }
    assert_eq!(trends.samples()[1].n2_pct, [89., 89.]);
    assert_eq!(trends.samples()[2].t, 10.6);
    assert_eq!(trends.samples().back().unwrap().n2_pct, [40., 76.]);
    assert!(!trends.observe(sample(30., [66., 76.], vec![])));
    assert!(!trends.observe(sample(31., [60., 76.], vec![])));
    assert!(!trends.observe(sample(32., [75., 76.], vec![])));
    assert!(trends.observe(sample(33., [60., 76.], vec![])));
    assert!(trends.observe(sample(34., [76., 60.], vec![])));
}

#[test]
fn brief_annunciations_survive_between_regular_samples_then_expire() {
    let mut trends = Trends::default();
    let mut record = |t, lights| trends.observe(sample(t, [85., 85.], lights));
    assert!(!record(0., vec![]));
    assert!(record(0.1, vec!["MASTER CAUTION"]));
    assert!(!record(0.2, vec!["MASTER CAUTION"]));
    assert!(record(0.3, vec!["MASTER CAUTION", "ELEC"]));
    assert!(!record(0.5, vec![]));
    assert_eq!(trends.samples().len(), 4);
    assert_eq!(
        trends.samples()[2].active_annunciators,
        ["MASTER CAUTION", "ELEC"]
    );
    for t in 1..=60 {
        trends.observe(sample(t as f64, [85., 85.], vec![]));
    }
    assert!(trends
        .samples()
        .iter()
        .all(|s| s.t >= 30. && s.active_annunciators.is_empty()));
    assert!(trends.samples().len() <= 16);
}

#[test]
fn dim_lights_bell_and_per_engine_indicators_follow_simulator_values() {
    let active = b738_panel::active(
        |d| {
            Ok(match d.name {
                "laminar/B738/annunciator/master_caution_light" => 0.2,
                "laminar/B738/annunciator/gen_off_bus1" => 0.5,
                "laminar/B738/annunciator/fire_bell_annun" => 1.,
                _ => 0.,
            })
        },
        [0., 1.],
    )
    .unwrap();
    assert_eq!(
        active,
        [
            "MASTER CAUTION",
            "GEN OFF BUS 1",
            "FIRE BELL",
            "LOW OIL PRESS 2"
        ]
    );
    assert!(b738_panel::active(|_| Ok(0.), [0.; 2]).unwrap().is_empty());
    assert!(b738_panel::active(|_| anyhow::bail!("missing lamp"), [0.; 2]).is_err());
}
