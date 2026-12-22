//! Live stock 737-800 level turn. Replaces the current X-Plane flight.
//! Run with cargo run --example xplane_b738. Ctrl-C pauses and releases.
#[path = "support/b738.rs"]
mod b738;
mod support;

use anyhow::{ensure, Context, Result};
use b738::{engines, AP, AT, N1};
use xplane_pilot::core::b738_hold::B738Hold;
use xplane_pilot::core::mission_manager::PilotCore;
use xplane_pilot::sim::datarefs::{DatarefSpec, HAS_CRASHED};
use xplane_pilot::types::wrap_degrees_180;

const HEADING: f64 = 270.0;
const IAS: f64 = 230.0;

fn main() -> Result<()> {
    std::fs::create_dir_all("output")?;
    let mut log = csv::Writer::from_path("output/b738-turn.csv")?;
    log.write_record([
        "t_s",
        "msl_ft",
        "ias_kt",
        "vs_fpm",
        "heading_deg",
        "bank_deg",
        "pitch_deg",
        "elevator",
        "aileron",
        "throttle",
        "n1_left",
        "n1_right",
        "gear_down",
        "ap",
        "at",
    ])?;
    println!("Starting 737-800 turn from 225 to 270 true, 6500 ft, 230 KIAS. Ctrl-C to pause.");
    support::run(
        include_str!("b738-turn.yaml"),
        &[N1, AP, AT],
        |bridge, mut cfg, fix| {
            B738Hold::configure(&mut cfg);
            let mut pilot = PilotCore::new(cfg);
            pilot.engage_profile(Box::new(B738Hold::new(HEADING, fix.alt_msl_ft, IAS)))?;
            let mut next_print = 0.0;
            let mut stable_s = 0.0;
            let read = |s: DatarefSpec| bridge.get_dataref_value(s.name).context(s.name);
            support::ticks(bridge, |raw, t, dt| {
                // The panel starts at zero and takes a couple of seconds
                // to register airspeed after the airborne spawn.
                if t < 2.5 && raw.ias_kt < 215.0 {
                    return Ok(false);
                }
                let [left, right] = engines(bridge, N1)?;
                let (ap, at) = (read(AP)?, read(AT)?);
                let (s, cmd) = pilot.update(raw, dt);
                log.serialize((
                    t,
                    s.alt_msl_ft,
                    s.ias_kt,
                    s.vs_fpm,
                    s.heading_deg,
                    s.roll_deg,
                    s.pitch_deg,
                    cmd.elevator,
                    cmd.aileron,
                    cmd.throttle,
                    left,
                    right,
                    s.gear_down,
                    ap,
                    at,
                ))?;
                if t >= next_print {
                    println!(
                        "{t:5.1}s {:4.0} ft {:3.0}kt VS {:+5.0} HDG {:5.1} bank {:+4.1} \
                         pitch {:+4.1} elev {:+.2} thr {:.2} N1 {left:.0}/{right:.0} AP {ap} AT {at}",
                        s.alt_msl_ft, s.ias_kt, s.vs_fpm, s.heading_deg, s.roll_deg, s.pitch_deg,
                        cmd.elevator, cmd.throttle
                    );
                    next_print = t + 2.0;
                    log.flush()?;
                }
                ensure!(
                    ap == 0. && at == 0.,
                    "X-Plane autopilot or autothrottle active"
                );
                ensure!(t < 6. || (left > 15. && right > 15.), "lost engine");
                let alt_err = (s.alt_msl_ft - fix.alt_msl_ft).abs();
                let hdg_err = wrap_degrees_180(HEADING - s.heading_deg).abs();
                ensure!(
                    pilot.has_profile("b738_hold")
                        && !s.on_ground
                        && read(HAS_CRASHED)? == 0.
                        && alt_err < 1200.
                        && (175.0..295.0).contains(&s.ias_kt)
                        && s.roll_deg.abs() < 35.
                        && s.pitch_deg.abs() < 16.,
                    "outside test limits"
                );
                let settled = hdg_err < 2.
                    && alt_err < 100.
                    && (s.ias_kt - IAS).abs() < 5.
                    && s.roll_deg.abs() < 3.
                    && s.vs_fpm.abs() < 300.
                    && !s.gear_down;
                stable_s = if settled { stable_s + dt } else { 0.0 };
                if stable_s >= 15.0 {
                    println!("PASS holding heading, altitude and speed for {stable_s:.1}s");
                    return Ok(true);
                }
                ensure!(t < 140.0, "failed to settle");
                bridge.write_commands(&cmd)?;
                Ok(false)
            })
        },
    )?;
    log.flush()?;
    Ok(())
}
