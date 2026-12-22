#[path = "../examples/support/ksbd.rs"]
mod ksbd;
use ksbd::*;

#[test]
fn distinguish_turn_anticipation_from_crossing() {
    assert_eq!(Leg::Ucudo.sequence(Leg::Widad, 13.1).unwrap(), Leg::Widad);
    assert!(crossing(13.15, 13.1, 4200., -100.).unwrap().is_none());
    assert_eq!(
        crossing(12.71, 12.69, 4050., 150.).unwrap(),
        Some(Leg::Ucudo)
    );
    assert!(crossing(12.71, 12.69, 3999., 0.).is_err());
    assert_eq!(crossing(6.81, 6.79, 3300., 15.).unwrap(), Some(Leg::Widad));
    assert!(crossing(6.81, 6.79, 3300., 2000.).is_err());
    assert!(crossing(6.81, 6.79, 3290., 0.).is_err());
}

#[test]
fn reject_skips_reversals_and_stale_fmc_legs() {
    assert!(Leg::parse("SUDOC").is_err());
    assert!(Leg::Ucudo.sequence(Leg::Rw06, 12.).is_err());
    assert!(Leg::Widad.sequence(Leg::Ucudo, 12.).is_err());
    assert!(Leg::Ucudo.sequence(Leg::Ucudo, 11.).is_err());
    assert!(Leg::Widad.sequence(Leg::Rw06, 10.).is_err());
    assert!(Leg::Widad.sequence(Leg::Rw06, 6.85).is_ok());
}

#[test]
fn selected_speed_keeps_a_floor_until_the_fix() {
    let (alt, rate) = selected_descent(19., 6000., 205.);
    assert_eq!(alt, 4100.);
    assert_eq!(rate, -1000.);
    assert_eq!(selected_descent(UCUDO + 0.01, 4200., 190.).0, 4100.);
    assert_eq!(selected_descent(UCUDO - 0.01, 4200., 190.).0, 3400.);
    assert_eq!(selected_descent(WIDAD + 0.01, 3350., 165.).0, 3400.);
    let (alt, rate) = selected_descent(5., 2727., 160.);
    assert!(alt >= LNAV_MDA);
    assert_eq!(rate, -800.);
    assert!(selected_descent(5., 2850., 160.).1 < rate);
}

#[test]
fn only_reselect_the_verified_successor_of_a_crossed_fix() {
    use Leg::*;
    // First eligible samples from the live test, before reselection.
    assert_eq!(
        Ucudo.recovery(Some(Ucudo), 12.5591, 105.8, 0.1363867),
        Some(Widad)
    );
    assert_eq!(
        Widad.recovery(Some(Widad), 6.6709, 42.1, 0.12502702),
        Some(Rw06)
    );
    assert!(Widad.recovery(None, 6.6, 100., 0.2).is_none());
    assert!(Widad.recovery(Some(Ucudo), 6.6, 100., 0.2).is_none());
    assert!(Widad.recovery(Some(Widad), 6.6, 600., 0.2).is_none());
    assert!(Widad.recovery(Some(Widad), 6.6, 100., 1.2).is_none());
    assert!(Widad.recovery(Some(Widad), 6.96, 100., 0.16).is_none());
    assert!(Rw06.recovery(Some(Rw06), -0.2, 0., 0.2).is_none());
}

#[test]
fn vnav_entry_sequences_only_to_the_if_on_the_inbound_course() {
    use Leg::*;
    assert_eq!(Leg::parse("UCUDO0").unwrap(), Ucudo0);
    assert_eq!(Ucudo0.sequence(Ucudo, 22.4).unwrap(), Ucudo);
    assert!(Ucudo0.sequence(Ucudo, 30.).is_err());
    assert!(Ucudo0.sequence(Widad, 22.4).is_err());
    assert!(Ucudo0.sequence(Ucudo0, 21.8).is_err());
    assert!(Ucudo.sequence(Ucudo0, 22.4).is_err());
    assert!(Ucudo0.recovery(Some(Ucudo0), 22.2, 0., 0.18).is_none());
}

#[test]
fn wait_for_valid_tod_but_detect_missing_or_missed_capture() {
    let path = Vnav {
        enabled: true,
        captured: false,
        target_ft: 4900.,
        tod_nm: 1.7,
    };
    assert!(!path.needs_backup(18.7, 6000., 0.));
    for (target_ft, tod_nm) in [(-1000., 0.), (4900., -0.7), (4900., 10.)] {
        assert!(Vnav {
            target_ft,
            tod_nm,
            ..path
        }
        .needs_backup(18.7, 6000., 0.));
    }
    assert!(Vnav {
        enabled: false,
        ..path
    }
    .needs_backup(25., 6000., 0.));
    let captured = Vnav {
        captured: true,
        tod_nm: -1.,
        ..path
    };
    assert!(!captured.needs_backup(18.1, 5900., -200.));
    assert!(captured.needs_backup(14.3, 5750., -400.));
    assert!(captured.needs_backup(6.1, 3300., -850.));
    assert!(!captured.needs_backup(6.1, 3080., -850.));
}

#[test]
fn stock_fms_can_level_off_and_rearm_at_ucudo() {
    // Samples from the stock B738. At the altitude constraint the pitch
    // mode changes to ALT HOLD with the path armed until the fix sequences.
    for (nm, altitude, vs, captured, target_ft, tod_nm) in [
        (19.69, 6001., 1., true, 4900., 1.18),
        (18.03, 5652., 992., true, 4900., -0.51),
        (14.53, 5369., -730., true, 4900., -4.1),
        (13.18, 4993., -730., false, 4900., -5.5),
        (12.44, 4900., 110., true, 1135., -4.58),
        (6.39, 3225., -951., true, 1135., -1.),
    ] {
        let path = Vnav {
            enabled: true,
            captured,
            target_ft,
            tod_nm,
        };
        assert!(
            !path.needs_backup(nm, altitude, vs),
            "unexpected V/S at {nm}"
        );
    }
}
