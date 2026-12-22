//! Shared by the stock 737-800 examples: cockpit datarefs, X-Plane commands,
//! and the ATC console and model workers. Each example uses a part of it.
#![allow(dead_code)]
use super::support::{HOST, PORT};
use anyhow::{ensure, Context, Result};
use crossbeam_channel::{unbounded, Receiver, Sender};
use serde_json::Value;
use std::{
    collections::HashMap,
    io::{self, BufRead},
    sync::Mutex,
    thread,
    time::{SystemTime, UNIX_EPOCH},
};
use xplane_pilot::{
    config::{load_default_config_bundle, load_dotenv, ConfigBundle},
    core::{b738_hold::B738Hold, mission_manager::PilotCore},
    data::{apt_dat, parquet},
    guidance::runway_geometry::RunwayFrame,
    llm::{
        backend::{LlmBackend, LlmRequest, Message, Part, ReasoningEffort, ToolDef},
        openai::OpenAiBackend,
        tools::{open_apt_dat_parquet, query_runway_end, RunwayEnd},
    },
    sim::{
        datarefs::{DatarefSpec as D, YOKE_HEADING_RATIO, YOKE_PITCH_RATIO, YOKE_ROLL_RATIO},
        xplane_bridge::{
            activate_command_id, command_id, fetch_dataref_value, resolve_dataref_ids,
            write_dataref_value, XPlaneWebBridge,
        },
    },
};

pub const N1: D = D::new("sim/cockpit2/engine/indicators/N1_percent");
pub const N2: D = D::new("sim/cockpit2/engine/indicators/N2_percent");
pub const GEAR: D = D::new("sim/flightmodel2/gear/deploy_ratio");
pub const AP: D = D::new("sim/cockpit2/autopilot/servos_on");
pub const AT: D = D::new("sim/cockpit2/autopilot/autothrottle_on");
pub const HEADING_DIAL: D = D::new("sim/cockpit2/autopilot/heading_dial_deg_mag_pilot");
pub const ALTITUDE_DIAL: D = D::new("sim/cockpit2/autopilot/altitude_dial_ft");
pub const SPOILERS: D = D::new("sim/cockpit2/controls/speedbrake_ratio");
pub const RATE: D = D::new("sim/time/ground_speed");
pub const PAUSE: D = D::new("sim/time/paused");

pub const LEG: D = D::new("sim/cockpit2/radios/indicators/gps_nav_id");
pub const LNAV: D = D::new("sim/cockpit2/autopilot/gpss_status");
pub const SPEED_DIAL: D = D::new("sim/cockpit2/autopilot/airspeed_dial_kts");
pub const SPEED_OPEN: D = D::new("sim/cockpit2/autopilot/vnav_speed_window_open");
pub const ICAO: D = D::new("sim/aircraft/view/acf_ICAO");

/// Ids last for the X-Plane session.
type Ids = Mutex<Option<HashMap<String, i64>>>;
static COMMANDS: Ids = Mutex::new(None);
static DATAREFS: Ids = Mutex::new(None);

fn cached(ids: &Ids, name: &str, find: impl FnOnce() -> Result<i64>) -> Result<i64> {
    let known = ids
        .lock()
        .unwrap()
        .as_ref()
        .and_then(|m| m.get(name).copied());
    if let Some(id) = known {
        return Ok(id);
    }
    let id = find()?;
    let mut ids = ids.lock().unwrap();
    ids.get_or_insert_default().insert(name.into(), id);
    Ok(id)
}

fn command(name: &str) -> Result<i64> {
    cached(&COMMANDS, name, || command_id(HOST, PORT, name))
}

pub fn dataref(d: D) -> Result<i64> {
    cached(&DATAREFS, d.name, || {
        Ok(resolve_dataref_ids(HOST, PORT, &[d], 2)?[d.name])
    })
}

/// Look up commands beforehand, so `press` in flight is a single request.
pub fn find_commands(names: &[&str]) -> Result<()> {
    names.iter().try_for_each(|name| command(name).map(|_| ()))
}

pub fn press(name: &str) -> Result<()> {
    activate_command_id(HOST, PORT, command(name)?, 0.)
        .map_err(|e| anyhow::anyhow!("command activate for {name:?} failed: {e}"))
}

/// CMD A in heading and altitude hold.
pub const CMD_A_HOLD: [&str; 3] = [
    "laminar/B738/autopilot/cmd_a_press",
    "sim/autopilot/heading",
    "sim/autopilot/altitude_hold",
];
pub fn press_cmd_a_hold() -> Result<()> {
    CMD_A_HOLD.iter().try_for_each(|name| press(name))
}

pub fn automation_off() -> Result<()> {
    press("sim/autopilot/servos_off_any")?;
    press("sim/autopilot/autothrottle_hard_off")
}

pub const YOKE: [D; 3] = [YOKE_PITCH_RATIO, YOKE_ROLL_RATIO, YOKE_HEADING_RATIO];
pub fn neutral_yoke() -> [(String, f64); 3] {
    YOKE.map(|d| (d.name.into(), 0.))
}

/// Set failure dataref `id` over REST, which works after the flight loop has
/// ended, and check that it took.
pub fn set_failure(id: i64, value: i32) -> Result<()> {
    write_dataref_value(HOST, PORT, id, value, 3)?;
    ensure!(
        fetch_dataref_value(HOST, PORT, id, 3)? == value,
        "failure dataref did not change to {value}"
    );
    Ok(())
}

/// The default configuration with the 737's gains, at `runway`'s airport.
pub fn config(airport: &str, runway: &RunwayFrame, elevation_ft: f64) -> ConfigBundle {
    let mut cfg = load_default_config_bundle();
    B738Hold::configure(&mut cfg);
    cfg.airport.runway = runway.runway.clone();
    cfg.airport.airport = Some(airport.into());
    cfg.airport.field_elevation_ft = elevation_ft;
    cfg
}

pub fn pilot_core(cfg: ConfigBundle) -> PilotCore {
    let mut core = PilotCore::new(cfg);
    B738Hold::tune_rollout(&mut core);
    core
}

pub fn require_openai_key() -> Result<()> {
    load_dotenv(std::path::Path::new(".env"));
    ensure!(
        std::env::var("OPENAI_API_KEY").is_ok_and(|v| !v.is_empty()),
        "set OPENAI_API_KEY in .env"
    );
    Ok(())
}

/// Create a timestamped directory for one trial's logs.
pub fn trial_dir(name: &str) -> Result<String> {
    let now = SystemTime::now().duration_since(UNIX_EPOCH)?.as_secs();
    let dir = format!("output/{name}-{now}");
    std::fs::create_dir_all(&dir)?;
    Ok(dir)
}

pub fn engines(b: &XPlaneWebBridge, d: D) -> Result<[f64; 2]> {
    let a = b.get_dataref_array(d.name).context(d.name)?;
    ensure!(a.len() >= 2, "need two engines");
    Ok([a[0], a[1]])
}

/// The least extended of the three legs, 0 to 1.
pub fn gear_fraction(b: &XPlaneWebBridge) -> Result<f64> {
    let legs = b.get_dataref_array(GEAR.name).context("missing gear")?;
    ensure!(legs.len() >= 3, "missing 737 landing gear readings");
    Ok(legs.into_iter().take(3).fold(1., f64::min))
}

/// Runway ends from X-Plane's scenery, as (airport, runway).
pub fn runway_ends<const N: usize>(ids: [(&str, &str); N]) -> Result<[RunwayEnd; N]> {
    let apt = apt_dat::default_apt_dat_path().context("X-Plane apt.dat not found")?;
    let cache = parquet::resolve(&apt, None)?;
    let conn = open_apt_dat_parquet(&cache.airports(), &cache.runways(), &cache.comms())?;
    let ends: Vec<_> = ids
        .iter()
        .map(|(airport, runway)| query_runway_end(&conn, airport, runway))
        .collect::<Result<_>>()?;
    Ok(ends.try_into().expect("one end per id"))
}

/// Lines typed on stdin, as ATC transmissions.
pub fn console() -> Receiver<String> {
    let (tx, lines) = unbounded();
    thread::spawn(move || {
        for line in io::stdin().lock().lines().map_while(Result::ok) {
            if tx.send(line).is_err() {
                break;
            }
        }
    });
    lines
}

/// Model workers off the flight thread. Observations and replies are tagged
/// with the time of the observation.
#[allow(clippy::type_complexity)]
pub fn workers<T: Send + 'static>(
    model: &str,
    count: usize,
    decide: fn(&dyn LlmBackend, &Value) -> Result<T>,
) -> (Sender<(f64, Value)>, Receiver<(f64, Result<T>)>) {
    let (send, observations) = unbounded::<(f64, Value)>();
    let (out, replies) = unbounded();
    for _ in 0..count {
        let backend = OpenAiBackend::new(model);
        let (observations, out) = (observations.clone(), out.clone());
        thread::spawn(move || {
            for (t, observation) in observations {
                if out.send((t, decide(&backend, &observation))).is_err() {
                    break;
                }
            }
        });
    }
    (send, replies)
}

/// Ask for a single call to `tool` and return its JSON arguments, or None if
/// the reply was anything else.
pub fn forced_call(
    backend: &dyn LlmBackend,
    system: &str,
    input: &Value,
    tool: ToolDef,
    timeout_secs: u64,
) -> Result<Option<String>> {
    let response = backend.create_response(&LlmRequest {
        messages: &[
            Message::system(system),
            Message::user_text(input.to_string()),
        ],
        tools: std::slice::from_ref(&tool),
        reasoning_effort: Some(ReasoningEffort::Low),
        timeout_secs,
        cache_anchor_idx: None,
    })?;
    Ok(match response.output.as_slice() {
        [Part::ToolCall {
            name, arguments, ..
        }] if *name == tool.name => Some(arguments.clone()),
        _ => None,
    })
}
