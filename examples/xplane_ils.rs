//! Live C172 instrument approach test. Replaces the current X-Plane flight.
//! Run with cargo run --example xplane_ils. Ctrl-C pauses and releases.

mod support;
use anyhow::{ensure, Context, Result};
use xplane_pilot::core::ils_profile::{IlsProfile, Needles};
use xplane_pilot::core::mission_manager::PilotCore;
use xplane_pilot::sim::datarefs::{DatarefSpec, ENGINE_BURNING_FUEL, ENGINE_RPM, HAS_CRASHED};
const FREQ: DatarefSpec = DatarefSpec::new("sim/cockpit2/radios/actuators/nav1_frequency_hz");
const LOC: DatarefSpec = DatarefSpec::new("sim/cockpit2/radios/indicators/nav1_hdef_dots_pilot");
const GS: DatarefSpec = DatarefSpec::new("sim/cockpit2/radios/indicators/nav1_vdef_dots_pilot");
const LOC_OK: DatarefSpec =
    DatarefSpec::new("sim/cockpit2/radios/indicators/nav1_display_horizontal");
const GS_OK: DatarefSpec = DatarefSpec::new("sim/cockpit2/radios/indicators/nav1_display_vertical");
// ILGB, KLGB runway 30 in X-Plane's default earth_nav.dat.
const ILGB: f64 = 11030.0;
const STOP_ABOVE_FIELD_FT: f64 = 250.0;
fn main() -> Result<()> {
    std::fs::create_dir_all("output")?;
    let mut log = csv::Writer::from_path("output/klgb-ils.csv")?;
    log.write_record([
        "t_s",
        "msl_ft",
        "above_field_ft",
        "x_ft",
        "right_ft",
        "ias_kt",
        "vs_fpm",
        "track_deg",
        "bank_deg",
        "loc_dots",
        "gs_dots",
        "valid",
        "captured",
    ])?;
    println!("Starting C172 on KLGB 30, NAV1 110.30. Ctrl-C to pause.");
    support::run(
        include_str!("klgb-ils.yaml"),
        &[FREQ, LOC, GS, LOC_OK, GS_OK],
        |bridge, cfg, fix| {
            let mut pilot = PilotCore::new(cfg);
            pilot.engage_profile(Box::new(IlsProfile::new(fix.heading_deg, fix.alt_msl_ft)))?;
            let read = |s: DatarefSpec| bridge.get_dataref_value(s.name).context(s.name);
            bridge.write_dataref_values(&[
                (FREQ.name.into(), ILGB),
                (
                    "sim/cockpit2/radios/actuators/nav1_obs_deg_mag_pilot".into(),
                    301.0,
                ),
            ])?;
            let mut next_print = 0.0;
            let mut acquired = false;
            let mut captured = false;
            let mut stable_s = 0.0;
            let mut retry_s = 1.0;
            support::ticks(bridge, |raw, t, dt| {
                if !acquired && read(FREQ)? != ILGB && t >= retry_s {
                    bridge.write_dataref_values(&[(FREQ.name.into(), ILGB)])?;
                    retry_s = t + 1.0;
                }
                // At air start the panel briefly reports the previous needles
                // and zero indicated airspeed while the aircraft is moving.
                if t < 2.0 && (raw.ias_kt < 60.0 || t < 0.6) {
                    return Ok(false);
                }
                let valid = read(FREQ)? == ILGB && read(LOC_OK)? > 0.5 && read(GS_OK)? > 0.5;
                // X-Plane reports lateral needle displacement (fly right
                // positive), but vertical deviation is positive above path.
                let loc = -read(LOC)?;
                let gs = read(GS)?;
                ensure!(
                    valid || (!acquired && t < 12.0),
                    "NAV1 signal missing at {t:.1}s"
                );
                if valid {
                    acquired = true;
                    pilot
                        .profile_mut::<IlsProfile>()
                        .context("ILS disengaged")?
                        .observe(Needles {
                            localizer: loc,
                            glideslope: gs,
                        });
                }
                pilot.observe_engine(
                    read(ENGINE_RPM)?,
                    read(ENGINE_BURNING_FUEL)? > 0.5,
                    raw.time_s,
                    raw.on_ground,
                );
                let (s, commands) = pilot.update(raw, dt);
                let profile = pilot
                    .profile_mut::<IlsProfile>()
                    .context("ILS disengaged")?;
                let just_captured = !captured && profile.captured();
                captured = profile.captured();
                let pos = pilot.runway_frame.to_runway_frame(s.position_ft);
                log.serialize((
                    t,
                    s.alt_msl_ft,
                    s.alt_agl_ft,
                    pos.x,
                    pos.y,
                    s.ias_kt,
                    s.vs_fpm,
                    s.track_deg,
                    s.roll_deg,
                    loc,
                    gs,
                    valid,
                    captured,
                ))?;
                if t >= next_print || just_captured {
                    let mode = if captured {
                        "TRACK"
                    } else if valid {
                        "INTERCEPT"
                    } else {
                        "TUNING"
                    };
                    println!(
                        "{t:5.1}s {:4.0} MSL {:4.0}kt VS {:+5.0} x {:6.0} right {:+4.0} \
                 track {:5.1} bank {:+4.1} LOC {loc:+.2} GS {gs:+.2} {mode}",
                        s.alt_msl_ft, s.ias_kt, s.vs_fpm, pos.x, pos.y, s.track_deg, s.roll_deg
                    );
                    next_print = t + 3.0;
                    log.flush()?;
                }
                ensure!(
                    !s.on_ground
                        && read(HAS_CRASHED)? == 0.0
                        && (60.0..105.0).contains(&s.ias_kt)
                        && s.roll_deg.abs() < 30.0,
                    "outside approach test limits"
                );
                ensure!(
                    pos.x < 0.0 && pos.y.abs() < 1100.0 && t < 210.0,
                    "missed intercept"
                );
                ensure!(
                    !valid || (loc.abs() < 2.4 && (!captured || gs.abs() < 1.5)),
                    "excessive needle deflection"
                );
                stable_s = if captured && loc.abs() < 0.5 && gs.abs() < 0.5 {
                    stable_s + dt
                } else {
                    0.0
                };
                if s.alt_agl_ft <= STOP_ABOVE_FIELD_FT {
                    ensure!(stable_s >= 20.0, "unstable at test floor");
                    println!(
                        "PASS at {:.0} ft above field, within half a dot for {stable_s:.1}s",
                        s.alt_agl_ft
                    );
                    return Ok(true);
                }
                bridge.write_commands(&commands)?;
                Ok(false)
            })
        },
    )?;
    log.flush()?;
    Ok(())
}
