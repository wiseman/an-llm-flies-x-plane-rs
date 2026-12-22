//! Shared X-Plane air start, timing, and cleanup for live controller tests.
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::sleep;
use std::time::{Duration, Instant};

use anyhow::{ensure, Context, Result};
use xplane_pilot::config::load_default_config_bundle;
use xplane_pilot::config::ConfigBundle;
use xplane_pilot::data::{apt_dat, parquet};
use xplane_pilot::demo::{script::DemoScript, xplane};
use xplane_pilot::eval_scenario::Start;
use xplane_pilot::sim::datarefs::DatarefSpec;
use xplane_pilot::sim::simple_dynamics::DynamicsState;
use xplane_pilot::sim::xplane_bridge::{
    activate_command, GeoReference, XPlaneWebBridge, DEFAULT_WEB_PORT,
};
use xplane_pilot::types::Vec2;

pub const HOST: &str = "127.0.0.1";
pub const PORT: u16 = DEFAULT_WEB_PORT;
const CLOCK: DatarefSpec = DatarefSpec::new("sim/time/total_flight_time_sec");
static STOP: AtomicBool = AtomicBool::new(false);

#[allow(dead_code)]
pub fn run(
    yaml: &str,
    instruments: &[DatarefSpec],
    fly: impl FnOnce(&XPlaneWebBridge, ConfigBundle, &xplane::StartFix) -> Result<()>,
) -> Result<()> {
    let mut cfg = load_default_config_bundle();
    let script: DemoScript = serde_yaml_ng::from_str(yaml)?;
    let Start::Airborne { airborne } = &script.start else {
        anyhow::bail!("expected air start")
    };
    let apt = apt_dat::default_apt_dat_path().context("X-Plane apt.dat not found")?;
    let cache = parquet::resolve(&apt, None)?;
    let fix = xplane::start_fix(&script, &cache.dir, cfg.pattern.altitude_agl_ft)?;
    let end = &fix.runway;
    let origin = end.georef();
    cfg.airport.airport = Some(script.airport.clone());
    cfg.airport.field_elevation_ft = end.elevation_ft;
    cfg.airport.runway = end.runway(&airborne.runway, Vec2::ZERO, airborne.side());
    with_flight(
        origin,
        instruments,
        || {
            xplane::init_flight_with(HOST, PORT, &script, &fix, wait)?;
            Ok(())
        },
        |bridge| fly(bridge, cfg, &fix),
    )
}

/// Sleep in short steps so Ctrl-C also works while loading and during setup.
pub fn wait(duration: Duration) -> Result<()> {
    let end = Instant::now() + duration;
    loop {
        ensure!(!STOP.load(Ordering::Acquire), "operator stopped test");
        let left = end.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Ok(());
        }
        sleep(left.min(Duration::from_millis(100)));
    }
}

pub fn with_flight(
    origin: GeoReference,
    instruments: &[DatarefSpec],
    init: impl FnOnce() -> Result<()>,
    fly: impl FnOnce(&XPlaneWebBridge) -> Result<()>,
) -> Result<()> {
    ctrlc::set_handler(|| STOP.store(true, Ordering::Release))?;
    let mut extra = instruments.to_vec();
    extra.push(CLOCK);
    let result = (|| {
        init()?;
        // Flight init reports the new position while the aircraft and
        // radios are still loading. Early tuning and resume may be ignored.
        wait(Duration::from_secs(5))?;
        let bridge = XPlaneWebBridge::with_extra_state(origin, HOST, PORT, 5, &extra)?;
        let flight = fly(&bridge);
        let pause = activate_command(HOST, PORT, "sim/operation/pause_on");
        bridge.close();
        flight.and(pause)
    })();
    if result.is_err() {
        let _ = activate_command(HOST, PORT, "sim/operation/pause_on");
    }
    result
}

/// Give the controller each fresh snapshot and stop on a paused or stalled sim.
pub fn ticks(
    bridge: &XPlaneWebBridge,
    mut tick: impl FnMut(&DynamicsState, f64, f64) -> Result<bool>,
) -> Result<()> {
    let read = |s: DatarefSpec| bridge.get_dataref_value(s.name).context(s.name);
    activate_command(HOST, PORT, "sim/operation/pause_off")?;
    let start = read(CLOCK)?;
    let mut retry = Instant::now() + Duration::from_secs(1);
    let mut last = start;
    let mut last_update = Instant::now();
    loop {
        wait(Duration::from_millis(80))?;
        let raw = bridge.read_state()?;
        let now = read(CLOCK)?;
        let dt = now - last;
        ensure!(
            last_update.elapsed().as_secs_f64() < 5.0,
            "flight clock stopped"
        );
        if dt == 0.0 && last == start && Instant::now() >= retry {
            activate_command(HOST, PORT, "sim/operation/pause_off")?;
            retry = Instant::now() + Duration::from_secs(1);
        }
        if dt == 0.0 {
            continue;
        }
        ensure!(dt > 0.0 && dt < 1.0, "flight clock jumped {dt:.2}s");
        last = now;
        last_update = Instant::now();
        let t = now - start;
        if tick(&raw, t, dt)? {
            return Ok(());
        }
    }
}
