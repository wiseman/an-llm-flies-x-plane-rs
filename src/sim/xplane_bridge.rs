//! X-Plane 12 web API bridge (REST + WebSocket).
//!
//! One-shot REST resolves dataref IDs via `/api/capabilities` +
//! `/datarefs?filter[name]=...`, then a WebSocket on `/api/v3` streams
//! `dataref_update_values` deltas which we merge into a
//! cache; writes go out as `dataref_set_values`. Runtime behavior that
//! requires a live X-Plane — the full `XPlaneWebBridge` struct — is behind
//! the `new` constructor and left as a thin wrapper; the pure helpers
//! (`geodetic_offset_ft`, `coerce_scalar`, `select_index`, flap conversions,
//! georef) are exported so tests and tools can use them directly.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

use anyhow::{anyhow, bail, Context, Result};
use serde::Deserialize;
use serde_json::{json, Value};
use tungstenite::{client::IntoClientRequest, stream::MaybeTlsStream, Message, WebSocket};

use crate::sim::datarefs::{
    DatarefSpec, ACF_TAILNUM, BOOTSTRAP_DATAREFS, COMMAND_DATAREFS, ELEVATION_M,
    FLAP_HANDLE_DEPLOY_RATIO, FLAP_HANDLE_REQUEST_RATIO, GEAR_HANDLE_DOWN, HEADING_DEG, IAS_KT,
    LATITUDE_DEG, LEFT_BRAKE_RATIO, LOCAL_VX_M_S, LOCAL_VZ_M_S, LONGITUDE_DEG, ON_GROUND_ANY,
    OVERRIDE_JOYSTICK_HEADING, OVERRIDE_TOE_BRAKES, PARKING_BRAKE_RATIO, PITCH_DEG, P_DEG_S, Q_DEG_S, RESOLVE_ONLY_DATAREFS,
    RIGHT_BRAKE_RATIO, ROLL_DEG, R_DEG_S, SIM_TIME_S, STATE_DATAREFS, THROTTLE_ALL, VS_FPM,
    YOKE_HEADING_RATIO, YOKE_PITCH_RATIO, YOKE_ROLL_RATIO, Y_AGL_M,
};
use crate::sim::simple_dynamics::DynamicsState;
use crate::types::{clamp, ActuatorCommands, Vec2};

pub use crate::types::M_TO_FT;
pub const EARTH_RADIUS_FT: f64 = 20_925_524.9;
pub const DEFAULT_WEB_PORT: u16 = 8086;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeoReference {
    pub threshold_lat_deg: f64,
    pub threshold_lon_deg: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PositionSample {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub altitude_msl_m: f64,
    pub roll_deg: f64,
    pub pitch_deg: f64,
    pub heading_deg: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BootstrapSample {
    pub posi: PositionSample,
    pub alt_agl_ft: f64,
    pub on_ground: bool,
}

pub fn geodetic_offset_ft(lat_deg: f64, lon_deg: f64, georef: GeoReference) -> Vec2 {
    let lat_delta_rad = (lat_deg - georef.threshold_lat_deg).to_radians();
    let lon_delta_rad = (lon_deg - georef.threshold_lon_deg).to_radians();
    let mean_lat_rad = ((lat_deg + georef.threshold_lat_deg) * 0.5).to_radians();
    let east_ft = EARTH_RADIUS_FT * lon_delta_rad * mean_lat_rad.cos();
    let north_ft = EARTH_RADIUS_FT * lat_delta_rad;
    Vec2::new(east_ft, north_ft)
}

/// Inverse of `geodetic_offset_ft`: convert an east/north offset in feet
/// from a `GeoReference` anchor back into (lat, lon) in degrees. Shares
/// the same flat-earth assumption; good for the sub-100 nm scales we
/// operate on.
pub fn latlon_from_offset_ft(offset_ft: Vec2, georef: GeoReference) -> (f64, f64) {
    let anchor_lat_rad = georef.threshold_lat_deg.to_radians();
    let lat_delta_rad = offset_ft.y / EARTH_RADIUS_FT;
    let new_lat_rad = anchor_lat_rad + lat_delta_rad;
    let mean_lat_rad = (anchor_lat_rad + new_lat_rad) * 0.5;
    let cos_mean = mean_lat_rad.cos().max(1e-9);
    let lon_delta_rad = offset_ft.x / (EARTH_RADIUS_FT * cos_mean);
    let new_lon_rad = georef.threshold_lon_deg.to_radians() + lon_delta_rad;
    (new_lat_rad.to_degrees(), new_lon_rad.to_degrees())
}

pub fn checked_scalar(value: &Value) -> Result<f64> {
    let v = match value {
        Value::Array(a) => a.first().ok_or_else(|| anyhow!("empty dataref array"))?,
        _ => value,
    };
    match v {
        Value::Bool(b) => Ok(if *b { 1. } else { 0. }),
        _ => v
            .as_f64()
            .filter(|x| x.is_finite())
            .ok_or_else(|| anyhow!("invalid dataref")),
    }
}

/// `checked_scalar`, with anything unreadable as zero.
pub fn coerce_scalar(value: &Value) -> f64 {
    checked_scalar(value).unwrap_or(0.0)
}

pub fn select_index(value: &Value, index: Option<i32>) -> Result<f64> {
    if let Some(arr) = value.as_array() {
        let idx = index.unwrap_or(0);
        if idx < 0 || idx as usize >= arr.len() {
            bail!("index {} out of range for array of length {}", idx, arr.len());
        }
        return checked_scalar(&arr[idx as usize]);
    }
    checked_scalar(value)
}

pub fn flap_ratio_to_setting(ratio: f64) -> i32 {
    let settings = [0, 10, 20, 30];
    let target = ratio * 30.0;
    *settings
        .iter()
        .min_by(|a, b| {
            ((**a as f64) - target)
                .abs()
                .partial_cmp(&((**b as f64) - target).abs())
                .unwrap()
        })
        .unwrap()
}

pub fn flap_setting_to_ratio(setting: i32) -> f64 {
    clamp(setting as f64 / 30.0, 0.0, 1.0)
}

// -------- REST helpers --------

#[derive(Deserialize)]
struct CapabilitiesPayload {
    api: ApiCapabilities,
}
#[derive(Deserialize)]
struct ApiCapabilities {
    versions: Vec<String>,
}
#[derive(Deserialize)]
struct DatarefLookupPayload {
    data: Vec<DatarefLookupEntry>,
}
#[derive(Deserialize)]
struct DatarefLookupEntry {
    name: String,
    id: i64,
}

fn rest_base(host: &str, port: u16) -> String {
    format!("http://{}:{}/api/v3", host, port)
}

fn check_capabilities(host: &str, port: u16, timeout_secs: u64) -> Result<()> {
    let url = format!("http://{}:{}/api/capabilities", host, port);
    let resp = ureq::get(&url)
        .timeout(std::time::Duration::from_secs(timeout_secs))
        .call()
        .with_context(|| format!("reaching X-Plane web API at {}", url))?;
    let payload: CapabilitiesPayload = resp.into_json()?;
    if !payload.api.versions.iter().any(|v| v == "v3") {
        bail!("X-Plane web API does not advertise v3 support");
    }
    Ok(())
}

pub fn resolve_dataref_ids(
    host: &str,
    port: u16,
    specs: &[DatarefSpec],
    timeout_secs: u64,
) -> Result<HashMap<String, i64>> {
    let base = rest_base(host, port);
    let mut query = String::new();
    for (i, s) in specs.iter().enumerate() {
        if i > 0 {
            query.push('&');
        }
        query.push_str("filter[name]=");
        query.push_str(&url_encode(s.name));
    }
    let url = format!("{}/datarefs?{}", base, query);
    let payload: DatarefLookupPayload = ureq::get(&url)
        .timeout(std::time::Duration::from_secs(timeout_secs))
        .call()?
        .into_json()?;
    let mut resolved = HashMap::new();
    for entry in payload.data {
        resolved.insert(entry.name, entry.id);
    }
    for s in specs {
        if !resolved.contains_key(s.name) {
            bail!("X-Plane did not return id for dataref {}", s.name);
        }
    }
    Ok(resolved)
}

fn url_encode(s: &str) -> String {
    let mut out = String::new();
    for byte in s.bytes() {
        match byte {
            b'-' | b'_' | b'.' | b'~' | b'a'..=b'z' | b'A'..=b'Z' | b'0'..=b'9' => {
                out.push(byte as char)
            }
            b'/' => out.push_str("%2F"),
            b'[' => out.push_str("%5B"),
            b']' => out.push_str("%5D"),
            _ => out.push_str(&format!("%{:02X}", byte)),
        }
    }
    out
}

/// One-shot REST fetch of `/datarefs/{id}/value`, returning the raw
/// `data` payload (or `Value::Null` if absent). Shared by the bootstrap
/// scalar reads and the byte-array tail-number decode.
pub fn fetch_dataref_value(host: &str, port: u16, id: i64, timeout_secs: u64) -> Result<Value> {
    let url = format!("{}/datarefs/{}/value", rest_base(host, port), id);
    let payload: Value = ureq::get(&url)
        .timeout(std::time::Duration::from_secs(timeout_secs))
        .call()?
        .into_json()?;
    Ok(payload.get("data").cloned().unwrap_or(Value::Null))
}

/// Set dataref `id`. The JSON type of `value` is sent as is.
pub fn write_dataref_value(
    host: &str,
    port: u16,
    id: i64,
    value: impl serde::Serialize,
    timeout_secs: u64,
) -> Result<()> {
    ureq::patch(&format!("{}/datarefs/{}/value", rest_base(host, port), id))
        .timeout(std::time::Duration::from_secs(timeout_secs))
        .send_json(json!({ "data": value }))?;
    Ok(())
}

/// Read byte-array dataref `id`.
pub fn fetch_dataref_bytes(host: &str, port: u16, id: i64, timeout_secs: u64) -> Result<Vec<u8>> {
    use base64::{engine::general_purpose::STANDARD, Engine as _};
    let raw = fetch_dataref_value(host, port, id, timeout_secs)?;
    // X-Plane web API v3 returns byte-array (`value_type:"data"`)
    // datarefs as a base64-encoded string. Older revs / some forks
    // returned a raw integer array, so accept that shape too.
    if let Some(s) = raw.as_str() {
        STANDARD.decode(s).context("base64-decoding dataref value")
    } else if let Some(arr) = raw.as_array() {
        Ok(arr.iter().map_while(|v| v.as_u64().map(|n| n as u8)).collect())
    } else {
        bail!("unexpected byte-dataref value shape: {raw}");
    }
}

fn fetch_tailnum_by_id(host: &str, port: u16, id: i64, timeout_secs: u64) -> Result<Option<String>> {
    let bytes = fetch_dataref_bytes(host, port, id, timeout_secs)?;
    let end = bytes.iter().position(|b| *b == 0).unwrap_or(bytes.len());
    let text = String::from_utf8_lossy(&bytes[..end]).trim().to_string();
    if text.is_empty() { Ok(None) } else { Ok(Some(text)) }
}

pub fn probe_bootstrap_sample(host: &str, port: u16, timeout_secs: u64) -> Result<BootstrapSample> {
    check_capabilities(host, port, timeout_secs)?;
    let resolved = resolve_dataref_ids(host, port, BOOTSTRAP_DATAREFS, timeout_secs)?;
    let mut values: HashMap<String, f64> = HashMap::new();
    for spec in BOOTSTRAP_DATAREFS {
        let id = *resolved.get(spec.name).unwrap();
        let raw = fetch_dataref_value(host, port, id, timeout_secs)?;
        values.insert(spec.name.to_string(), select_index(&raw, spec.index)?);
    }
    Ok(BootstrapSample {
        posi: PositionSample {
            lat_deg: values[LATITUDE_DEG.name],
            lon_deg: values[LONGITUDE_DEG.name],
            altitude_msl_m: values[ELEVATION_M.name],
            roll_deg: values[ROLL_DEG.name],
            pitch_deg: values[PITCH_DEG.name],
            heading_deg: values[HEADING_DEG.name],
        },
        alt_agl_ft: values[Y_AGL_M.name] * M_TO_FT,
        on_ground: values[ON_GROUND_ANY.name] >= 0.5,
    })
}

/// POST `/api/v3/flight` with an `lle_air_start`. Spawns the C172 SP at
/// the given lat/lon/elevation/heading/speed with engines running.
/// Used by the live test binaries; the live pilot uses
/// `probe_bootstrap_sample` against an existing flight instead.
pub fn post_air_start(
    host: &str,
    port: u16,
    lat_deg: f64,
    lon_deg: f64,
    elevation_m: f64,
    heading_true_deg: f64,
    speed_mps: f64,
) -> Result<()> {
    let data = air_start_data(C172_PATH, lat_deg, lon_deg, elevation_m, heading_true_deg, speed_mps);
    post_flight_init(host, port, &serde_json::json!({ "data": data }))
}

/// X-Plane 12's default Cessna 172.
pub const C172_PATH: &str = "Aircraft/Laminar Research/Cessna 172 SP/Cessna_172SP.acf";
/// X-Plane 12's default Boeing 737-800.
pub const B738_PATH: &str = "Aircraft/Laminar Research/Boeing 737-800/b738.acf";

/// The `data` of a flight-init request for an air start, engine running.
pub fn air_start_data(
    aircraft_path: &str,
    lat_deg: f64,
    lon_deg: f64,
    elevation_m: f64,
    heading_true_deg: f64,
    speed_mps: f64,
) -> serde_json::Value {
    serde_json::json!({
        "aircraft": {"path": aircraft_path},
        "lle_air_start": {
            "latitude": lat_deg,
            "longitude": lon_deg,
            "elevation_in_meters": elevation_m,
            "heading_true": heading_true_deg,
            "speed_in_meters_per_second": speed_mps,
            "pitch_in_degrees": 0.0
        },
        "engine_status": {"all_engines": {"running": true}}
    })
}

/// POST `/api/v3/flight` with a full flight-init body (`{"data": {...}}`:
/// aircraft, a start, engine status, local time, weather).
pub fn post_flight_init(host: &str, port: u16, body: &serde_json::Value) -> Result<()> {
    let url = format!("http://{host}:{port}/api/v3/flight");
    match ureq::post(&url).set("Content-Type", "application/json").send_string(&body.to_string()) {
        Ok(_) => Ok(()),
        Err(ureq::Error::Status(code, r)) => {
            bail!("X-Plane returned {code} on flight init: {}", r.into_string().unwrap_or_default())
        }
        Err(e) => bail!("X-Plane flight POST failed: {e}"),
    }
}

/// After a flight init, check the aircraft once a second until `ready`
/// accepts it. `wait` sleeps between checks and can end the wait early with
/// an error.
pub fn await_start(
    host: &str,
    port: u16,
    limit_s: u64,
    wait: impl Fn(std::time::Duration) -> Result<()>,
    ready: impl Fn(&BootstrapSample) -> Result<()>,
) -> Result<BootstrapSample> {
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(limit_s);
    let mut last = String::from("no sample");
    while std::time::Instant::now() < deadline {
        wait(std::time::Duration::from_secs(1))?;
        match probe_bootstrap_sample(host, port, 5).and_then(|s| ready(&s).map(|()| s)) {
            Ok(s) => return Ok(s),
            Err(e) => last = e.to_string(),
        }
    }
    bail!("X-Plane didn't put the aircraft at the start within {limit_s} s ({last})")
}

/// Resolve a named X-Plane command and fire it once.
pub fn activate_command(host: &str, port: u16, name: &str) -> Result<()> {
    activate_command_for(host, port, name, 0.0)
}

/// Resolve a named X-Plane command and hold it `duration_s` (0 = one
/// press).
pub fn activate_command_for(host: &str, port: u16, name: &str, duration_s: f64) -> Result<()> {
    activate_command_id(host, port, command_id(host, port, name)?, duration_s)
        .map_err(|e| anyhow!("command activate for {name:?} failed: {e}"))
}

/// A named command's session id (stable for the X-Plane session, so
/// callers firing the same commands repeatedly can cache it).
pub fn command_id(host: &str, port: u16, name: &str) -> Result<i64> {
    let lookup = format!("http://{host}:{port}/api/v3/commands");
    let resp = ureq::get(&lookup)
        .query("filter[name]", name)
        .call()
        .map_err(|e| anyhow!("command lookup for {name:?} failed: {e}"))?;
    let payload: serde_json::Value = resp.into_json()?;
    payload["data"][0]["id"].as_i64().ok_or_else(|| anyhow!("command {name:?} not found"))
}

/// Fire command `id`, held `duration_s` (0 = one press).
pub fn activate_command_id(host: &str, port: u16, id: i64, duration_s: f64) -> Result<()> {
    let url = format!("http://{host}:{port}/api/v3/command/{id}/activate");
    ureq::post(&url)
        .set("Content-Type", "application/json")
        .send_string(&serde_json::json!({"duration": duration_s}).to_string())?;
    Ok(())
}

// -------- bridge --------

/// X-Plane sends deltas. Even if one reading is bad, later entries in
/// the same message may be the only notification of a change.
fn merge_datarefs(
    cache: &mut HashMap<&'static str, f64>,
    arrays: &mut HashMap<&'static str, Vec<f64>>,
    names: &HashMap<String, &'static str>,
    data: &serde_json::Map<String, Value>,
) -> Result<()> {
    let mut result = Ok(());
    for (id, raw) in data {
        let Some(&name) = names.get(id) else { continue };
        // Only opted-in instruments need all elements. The normal
        // single-engine feed continues to use just its scalar reading.
        let reading = match (arrays.get_mut(name), raw.as_array()) {
            (Some(values), Some(items)) => items.iter().map(checked_scalar).collect::<Result<_>>().and_then(|all| {
                *values = all;
                values.first().copied().context("empty dataref array")
            }),
            _ => checked_scalar(raw),
        };
        match reading {
            Ok(value) => {
                cache.insert(name, value);
            }
            Err(e) => {
                cache.remove(name);
                if let Some(values) = arrays.get_mut(name) { values.clear(); }
                if result.is_ok() {
                    result = Err(e.context(format!("invalid sample for {name}")));
                }
            }
        }
    }
    result
}

pub struct XPlaneWebBridge {
    pub georef: GeoReference,
    host: String,
    port: u16,
    read_ids: Arc<Mutex<HashMap<String, i64>>>,
    command_ids: Arc<Mutex<HashMap<String, i64>>>,
    read_names: HashMap<String, &'static str>,
    cached_values: Mutex<HashMap<&'static str, f64>>,
    arrays: Mutex<HashMap<&'static str, Vec<f64>>>,
    overrides: Mutex<(bool, bool)>,
    delivery: Mutex<Delivery>,
    req_id: Arc<Mutex<i64>>,
    ws: Arc<Mutex<WebSocket<MaybeTlsStream<std::net::TcpStream>>>>,
    tail_number: Option<String>,
}

impl XPlaneWebBridge {
    pub fn new(georef: GeoReference, host: &str, port: u16, timeout_secs: u64) -> Result<Self> {
        Self::with_extra_state(georef, host, port, timeout_secs, &[])
    }

    /// Subscribe to additional instruments on the same stream as the aircraft.
    /// Read them with get_dataref_value after each read_state.
    pub fn with_extra_state(
        georef: GeoReference,
        host: &str,
        port: u16,
        timeout_secs: u64,
        extra: &[DatarefSpec],
    ) -> Result<Self> {
        check_capabilities(host, port, timeout_secs)?;
        let state: Vec<_> = STATE_DATAREFS.iter().chain(extra).copied().collect();
        let mut specs_vec: Vec<DatarefSpec> = Vec::new();
        for s in state
            .iter()
            .chain(COMMAND_DATAREFS.iter())
            .chain(RESOLVE_ONLY_DATAREFS.iter())
        {
            if !specs_vec.iter().any(|x| x.name == s.name) {
                specs_vec.push(*s);
            }
        }
        let resolved = resolve_dataref_ids(host, port, &specs_vec, timeout_secs)?;
        let mut read_ids = HashMap::new();
        for s in &state {
            read_ids.insert(s.name.to_string(), resolved[s.name]);
        }
        let mut command_ids = HashMap::new();
        for s in COMMAND_DATAREFS {
            command_ids.insert(s.name.to_string(), resolved[s.name]);
        }

        let url = format!("ws://{}:{}/api/v3", host, port);
        let request = url.into_client_request()?;
        let (mut ws, _) = tungstenite::connect(request)?;
        if let MaybeTlsStream::Plain(s) = ws.get_mut() {
            s.set_write_timeout(Some(std::time::Duration::from_millis(250)))?;
        }

        // Best-effort: a missing tail just means no registration shows
        // up in the initial status / keyterms. Log fetch errors via
        // eprintln so they're visible without forcing the bus through.
        let tail_number = match fetch_tailnum_by_id(
            host,
            port,
            resolved[ACF_TAILNUM.name],
            timeout_secs,
        ) {
            Ok(t) => t,
            Err(e) => {
                eprintln!("acf_tailnum fetch failed: {e:#}");
                None
            }
        };

        let bridge = Self {
            georef,
            host: host.to_string(),
            port,
            read_ids: Arc::new(Mutex::new(read_ids)),
            command_ids: Arc::new(Mutex::new(command_ids)),
            read_names: state
                .iter()
                .map(|s| (resolved[s.name].to_string(), s.name))
                .collect(),
            cached_values: Mutex::default(),
            arrays: Mutex::new(extra.iter().filter(|s| s.index.is_none()).map(|s| (s.name, Vec::new())).collect()),
            overrides: Default::default(),
            delivery: Default::default(),
            req_id: Arc::new(Mutex::new(0)),
            ws: Arc::new(Mutex::new(ws)),
            tail_number,
        };
        bridge.subscribe_state(&state)?;
        bridge.wait_for_initial_snapshot(timeout_secs)?;
        Ok(bridge)
    }

    pub fn host(&self) -> &str { &self.host }
    pub fn port(&self) -> u16 { self.port }

    fn next_req_id(&self) -> i64 {
        let mut id = self.req_id.lock().unwrap();
        *id += 1;
        *id
    }

    fn send_message(&self, payload: Value) -> Result<()> {
        let mut ws = self.ws.lock().unwrap();
        if payload["type"] == "dataref_set_values" {
            let id = payload["req_id"].as_i64().unwrap();
            self.delivery
                .lock()
                .unwrap()
                .pending
                .insert(id, std::time::Instant::now());
        }
        ws.send(Message::Text(payload.to_string()))?;
        Ok(())
    }

    fn subscribe_state(&self, state: &[DatarefSpec]) -> Result<()> {
        let read_ids = self.read_ids.lock().unwrap();
        let datarefs: Vec<Value> = state
            .iter()
            .map(|s| {
                let mut entry = json!({ "id": read_ids[s.name] });
                if let Some(idx) = s.index {
                    entry["index"] = json!(idx);
                }
                entry
            })
            .collect();
        drop(read_ids);
        self.send_message(json!({
            "req_id": self.next_req_id(),
            "type": "dataref_subscribe_values",
            "params": { "datarefs": datarefs }
        }))
    }

    fn wait_for_initial_snapshot(&self, timeout_secs: u64) -> Result<()> {
        use std::time::{Duration, Instant};
        let deadline = Instant::now() + Duration::from_secs(timeout_secs);
        let needed: std::collections::BTreeSet<_> = self.read_names.values().copied().collect();
        loop {
            if Instant::now() >= deadline {
                let missing: Vec<_> = {
                    let cache = self.cached_values.lock().unwrap();
                    needed.iter().filter(|n| !cache.contains_key(*n)).collect::<Vec<_>>()
                };
                bail!("timed out waiting for initial dataref snapshot; missing {:?}", missing);
            }
            {
                let mut ws = self.ws.lock().unwrap();
                set_stream_read_timeout(ws.get_mut(), Some(Duration::from_millis(200)))?;
                if let Ok(msg) = ws.read() {
                    drop(ws); // release lock before handling
                    self.handle_message(msg)?;
                }
            }
            if { self.cached_values.lock().unwrap().len() } >= needed.len() {
                let cache = self.cached_values.lock().unwrap();
                if needed.iter().all(|n| cache.contains_key(*n)) {
                    return Ok(());
                }
            }
        }
    }

    fn drain_pending(&self) -> Result<()> {
        use std::time::{Duration, Instant};
        let start = Instant::now();
        loop {
            // A continuous stream must not starve the live watchdog.
            anyhow::ensure!(start.elapsed() < Duration::from_millis(250), "telemetry backlog");
            let msg_opt = {
                let mut ws = self.ws.lock().unwrap();
                set_stream_read_timeout(ws.get_mut(), Some(Duration::from_millis(1)))?;
                match ws.read() {
                    Ok(m) => Some(m),
                    Err(tungstenite::Error::Io(ref e)) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        None
                    }
                    Err(tungstenite::Error::Io(ref e)) if e.kind() == std::io::ErrorKind::TimedOut => {
                        None
                    }
                    Err(e) => return Err(anyhow!(e)),
                }
            };
            match msg_opt {
                Some(m) => self.handle_message(m)?,
                None => return Ok(()),
            }
        }
    }

    fn handle_message(&self, msg: Message) -> Result<()> {
        let text = match msg {
            Message::Text(t) => t,
            Message::Binary(b) => String::from_utf8_lossy(&b).into_owned(),
            _ => return Ok(()),
        };
        let value: Value = serde_json::from_str(&text)?;
        let msg_type = value.get("type").and_then(|v| v.as_str()).unwrap_or("");
        match msg_type {
            "dataref_update_values" => {
                let data = value["data"].as_object().context("missing dataref update map")?;
                merge_datarefs(
                    &mut self.cached_values.lock().unwrap(),
                    &mut self.arrays.lock().unwrap(),
                    &self.read_names,
                    data,
                )?;
            }
            "result" => {
                let success = value.get("success").and_then(|v| v.as_bool()) == Some(true);
                if let Some(id) = value["req_id"].as_i64() {
                    let mut d = self.delivery.lock().unwrap();
                    if d.pending.remove(&id).is_some() {
                        if success {
                            d.ack = Some(id);
                        } else {
                            d.failed = Some(id);
                        }
                    }
                }
                if !success {
                    bail!("X-Plane web API returned failure: {}", value);
                }
            }
            _ => {}
        }
        Ok(())
    }

    pub fn read_state(&self) -> Result<DynamicsState> {
        self.drain_pending()?;
        {
            let d = self.delivery.lock().unwrap();
            anyhow::ensure!(d.failed.is_none(), "simulator write rejected");
            anyhow::ensure!(
                !d.pending.values().any(|t| t.elapsed().as_secs_f64() > 2.),
                "simulator write acknowledgement timeout"
            );
        }
        let cache = self.cached_values.lock().unwrap();
        for spec in STATE_DATAREFS {
            if !cache.contains_key(spec.name) {
                bail!("missing dataref value after drain: {}", spec.name);
            }
        }
        let lat_deg = cache[LATITUDE_DEG.name];
        let lon_deg = cache[LONGITUDE_DEG.name];
        let altitude_m = cache[ELEVATION_M.name];
        let local_vx = cache[LOCAL_VX_M_S.name];
        let local_vz = cache[LOCAL_VZ_M_S.name];
        let vh_ind = cache[VS_FPM.name];
        let y_agl_m = cache[Y_AGL_M.name];
        let sim_time = cache[SIM_TIME_S.name];
        let on_ground = cache[ON_GROUND_ANY.name] >= 0.5;
        let throttle = clamp(cache[THROTTLE_ALL.name], 0.0, 1.0);
        let flap_ratio = clamp(cache[FLAP_HANDLE_DEPLOY_RATIO.name], 0.0, 1.0);
        let gear_down = cache[GEAR_HANDLE_DOWN.name] >= 0.5;

        let position_ft = geodetic_offset_ft(lat_deg, lon_deg, self.georef);
        let ground_vel = Vec2::new(local_vx * M_TO_FT, -local_vz * M_TO_FT);
        Ok(DynamicsState {
            position_ft,
            altitude_ft: altitude_m * M_TO_FT,
            agl_ft: Some(y_agl_m * M_TO_FT),
            heading_deg: cache[HEADING_DEG.name],
            roll_deg: cache[ROLL_DEG.name],
            pitch_deg: cache[PITCH_DEG.name],
            ias_kt: cache[IAS_KT.name],
            throttle_pos: throttle,
            on_ground,
            time_s: sim_time,
            p_rad_s: cache[P_DEG_S.name].to_radians(),
            q_rad_s: cache[Q_DEG_S.name].to_radians(),
            r_rad_s: cache[R_DEG_S.name].to_radians(),
            ground_velocity_ft_s: ground_vel,
            vertical_speed_ft_s: vh_ind / 60.0,
            flap_index: flap_ratio_to_setting(flap_ratio),
            gear_down,
            // X-Plane flies its own sideslip; nothing reads this field.
            sideslip_deg: 0.0,
            parking_brake: cache.get(PARKING_BRAKE_RATIO.name).copied().unwrap_or(0.0),
        })
    }

    pub fn write_commands(&self, commands: &ActuatorCommands) -> Result<()> {
        anyhow::ensure!(commands.finite(), "invalid control output");
        let mut held = self.overrides.lock().unwrap();
        let next = required_overrides(commands.axes);
        let mut updates = override_changes(*held, next);
        updates.extend(control_writes(commands));
        // A partial transport failure must still trigger best-effort release.
        *held = (held.0 || next.0, held.1 || next.1);
        self.write_dataref_values(&updates)?;
        *held = next;
        Ok(())
    }

    /// For full-array subscriptions such as per-engine N1.
    pub fn get_dataref_array(&self, name: &str) -> Option<Vec<f64>> {
        self.arrays.lock().unwrap().get(name).filter(|a| !a.is_empty()).cloned()
    }

    pub fn get_dataref_value(&self, name: &str) -> Option<f64> {
        self.cached_values.lock().unwrap().get(name).copied()
    }

    pub fn write_dataref_values(&self, updates: &[(String, f64)]) -> Result<()> {
        if updates.is_empty() {
            return Ok(());
        }
        let mut unresolved: Vec<DatarefSpec> = Vec::new();
        {
            let cmd = self.command_ids.lock().unwrap();
            let read = self.read_ids.lock().unwrap();
            for (name, _) in updates {
                if !cmd.contains_key(name) && !read.contains_key(name) {
                    unresolved.push(DatarefSpec { name: leak_str(name), index: None });
                }
            }
        }
        if !unresolved.is_empty() {
            let resolved = resolve_dataref_ids(&self.host, self.port, &unresolved, 5)?;
            let mut cmd = self.command_ids.lock().unwrap();
            for (name, id) in resolved {
                cmd.insert(name, id);
            }
        }
        let mut writes: Vec<Value> = Vec::new();
        {
            let cmd = self.command_ids.lock().unwrap();
            let read = self.read_ids.lock().unwrap();
            for (name, value) in updates {
                let id = cmd
                    .get(name)
                    .or_else(|| read.get(name))
                    .ok_or_else(|| anyhow!("failed to resolve dataref id for {}", name))?;
                writes.push(json!({ "id": id, "value": value }));
            }
        }
        self.send_message(json!({
            "req_id": self.next_req_id(),
            "type": "dataref_set_values",
            "params": { "datarefs": writes }
        }))?;
        // Observations only change on a simulator message.
        Ok(())
    }

    pub fn release(&self) -> Result<()> {
        self.release_unowned(crate::core::profiles::AxisSet::NONE)
    }

    /// While paused only surrender overrides. New ownership must wait
    /// until the controller has a fresh observation and command.
    pub(crate) fn release_unowned(&self, axes: crate::core::profiles::AxisSet) -> Result<()> {
        let mut held = self.overrides.lock().unwrap();
        let allowed = required_overrides(axes);
        let next = (held.0 && allowed.0, held.1 && allowed.1);
        let updates = override_changes(*held, next);
        self.write_dataref_values(&updates)?;
        *held = next;
        Ok(())
    }
    pub fn close(&self) {
        let _ = self.release();
        let _ = self.ws.lock().unwrap().close(None);
    }

    pub fn delivery(&self) -> String {
        let p = self.delivery.lock().unwrap();
        format!(
            "{} pending, last ack {:?}, failure {:?}",
            p.pending.len(),
            p.ack,
            p.failed
        )
    }
}

#[derive(Default)]
struct Delivery {
    pending: HashMap<i64, std::time::Instant>,
    ack: Option<i64>,
    failed: Option<i64>,
}

fn required_overrides(axes: crate::core::profiles::AxisSet) -> (bool, bool) {
    use crate::core::profiles::{Axis, AxisSet};
    (axes.contains(Axis::Lateral), axes == AxisSet::ALL)
}

fn override_changes(before: (bool, bool), after: (bool, bool)) -> Vec<(String, f64)> {
    [
        (OVERRIDE_JOYSTICK_HEADING, before.0, after.0),
        (OVERRIDE_TOE_BRAKES, before.1, after.1),
    ]
    .into_iter()
    .filter(|(_, a, b)| a != b)
    .map(|(s, _, b)| (s.name.to_string(), if b { 1. } else { 0. }))
    .collect()
}

/// The only translation of guidance authority into simulator writes.
pub fn control_writes(c: &ActuatorCommands) -> Vec<(String, f64)> {
    use crate::core::profiles::Axis;
    let mut writes = Vec::new();
    let mut set = |s: DatarefSpec, v: f64| writes.push((s.name.to_string(), v));
    if c.axes.contains(Axis::Lateral) {
        set(YOKE_ROLL_RATIO, c.aileron.clamp(-1., 1.));
        set(YOKE_HEADING_RATIO, c.rudder.clamp(-1., 1.));
    }
    if c.axes.contains(Axis::Vertical) {
        set(YOKE_PITCH_RATIO, c.elevator.clamp(-1., 1.));
        if let Some(gear) = c.gear_down {
            set(GEAR_HANDLE_DOWN, if gear { 1. } else { 0. });
        }
        if let Some(f) = c.flaps {
            set(FLAP_HANDLE_REQUEST_RATIO, flap_setting_to_ratio(f));
        }
        if let Some(b) = c.parking_brake {
            set(PARKING_BRAKE_RATIO, b);
        }
    }
    if c.axes.contains(Axis::Speed) {
        set(THROTTLE_ALL, c.throttle.clamp(0., 1.));
    }
    // Differential braking combines lateral and vertical guidance. A
    // speed hold alone must not claim either toe brake.
    if c.axes == crate::core::profiles::AxisSet::ALL {
        set(LEFT_BRAKE_RATIO, (c.brakes - c.pivot_brake).clamp(0., 1.));
        set(RIGHT_BRAKE_RATIO, (c.brakes + c.pivot_brake).clamp(0., 1.));
    }
    writes
}

impl crate::llm::tools::ToolBridge for XPlaneWebBridge {
    fn georef(&self) -> GeoReference { self.georef }
    fn get_dataref_value(&self, name: &str) -> Option<f64> {
        self.get_dataref_value(name)
    }
    fn write_dataref_values(&self, updates: &[(String, f64)]) -> anyhow::Result<()> {
        self.write_dataref_values(updates)
    }
    fn aircraft_tail_number(&self) -> Option<&str> {
        self.tail_number.as_deref()
    }
}

fn leak_str(s: &str) -> &'static str {
    Box::leak(s.to_string().into_boxed_str())
}

fn set_stream_read_timeout(
    stream: &mut MaybeTlsStream<std::net::TcpStream>,
    timeout: Option<std::time::Duration>,
) -> Result<()> {
    if let MaybeTlsStream::Plain(s) = stream { s.set_read_timeout(timeout)? }
    Ok(())
}

impl crate::core::aircraft::AircraftOutput for XPlaneWebBridge {
    fn capabilities(&self) -> crate::core::supervisor::Capabilities {
        crate::core::supervisor::Capabilities::SIM
    }
    fn send(&self, c: &ActuatorCommands) -> Result<()> {
        self.write_commands(c)
    }
    fn relinquish(&self) -> Result<()> {
        self.release()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_array_preserves_both_engines_and_invalidates_a_bad_update() {
        let names = HashMap::from([("1".into(), "n1"), ("2".into(), "roll")]);
        let mut cache = HashMap::new();
        let mut arrays = HashMap::from([("n1", Vec::new())]);
        let delta = json!({"1": [64.0, 71.0]});
        merge_datarefs(&mut cache, &mut arrays, &names, delta.as_object().unwrap()).unwrap();
        assert_eq!(arrays["n1"], [64., 71.]);
        assert_eq!(cache["n1"], 64.);
        let bad = json!({"1": [62., null], "2": 8.});
        assert!(merge_datarefs(&mut cache, &mut arrays, &names, bad.as_object().unwrap()).is_err());
        assert!(arrays["n1"].is_empty());
        assert_eq!(cache, HashMap::from([("roll", 8.)]));
    }

    #[test]
    fn bad_sample_does_not_hide_other_changes_in_a_delta() {
        let names = HashMap::from([
            ("1".into(), "pitch"),
            ("2".into(), "burning"),
            ("3".into(), "roll"),
        ]);
        let mut cache = HashMap::from([("pitch", 2.), ("burning", 1.), ("roll", 3.)]);
        let delta = json!({"1": null, "2": [false], "3": []});
        assert!(merge_datarefs(&mut cache, &mut HashMap::new(), &names, delta.as_object().unwrap()).is_err());
        assert_eq!(cache, HashMap::from([("burning", 0.)]));

        // The recovered sensors change again, but combustion stays off.
        let recovery = json!({"1": 4., "3": 5.});
        merge_datarefs(&mut cache, &mut HashMap::new(), &names, recovery.as_object().unwrap()).unwrap();
        assert_eq!(
            cache,
            HashMap::from([("pitch", 4.), ("burning", 0.), ("roll", 5.)])
        );
    }
}
