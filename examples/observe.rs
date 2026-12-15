//! Read-only X-Plane smoke test. No model, control delivery, or flight setup.
use anyhow::{ensure, Result};
use std::{thread::sleep, time::Duration};
use xplane_pilot::{
    config::load_default_config_bundle,
    core::{mission_manager::PilotCore, supervisor::Capabilities},
    live_runner::bootstrap_config_from_sample,
    sim::xplane_bridge::{
        control_writes, probe_bootstrap_sample, GeoReference, XPlaneWebBridge, DEFAULT_WEB_PORT,
    },
};

fn main() -> Result<()> {
    let host = "127.0.0.1";
    let sample = probe_bootstrap_sample(host, DEFAULT_WEB_PORT, 5)?;
    let geo = GeoReference {
        threshold_lat_deg: sample.posi.lat_deg,
        threshold_lon_deg: sample.posi.lon_deg,
    };
    let mut pilot = PilotCore::new(bootstrap_config_from_sample(
        load_default_config_bundle(),
        sample,
    ));
    pilot.supervisor.capabilities = Capabilities::OBSERVE;
    let bridge = XPlaneWebBridge::new(geo, host, DEFAULT_WEB_PORT, 5)?;
    println!("sim_time_s,altitude_msl_ft,ias_kt,ground,control_writes");
    for _ in 0..30 {
        let raw = bridge.read_state()?;
        let (s, c) = pilot.update(&raw, 0.1);
        let writes = control_writes(&c);
        ensure!(writes.is_empty(), "unexpected control authority");
        println!(
            "{:.3},{:.1},{:.1},{},{}",
            s.t_sim,
            s.alt_msl_ft,
            s.ias_kt,
            s.on_ground,
            writes.len()
        );
        sleep(Duration::from_millis(100));
    }
    bridge.close();
    Ok(())
}
