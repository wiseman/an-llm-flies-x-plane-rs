//! Live X-Plane runner: bootstrap probe, bridge, pilot core, LLM worker
//! thread, heartbeat pump, control loop, and (optionally) interactive TUI.

use std::sync::{
    atomic::{AtomicU64, Ordering},
    Arc, Mutex,
};

use crossbeam_channel::Sender;

use crate::bus::{LogKind, SimBus};
use crate::config::{AirportConfig, ConfigBundle};
use crate::core::mission_manager::PilotCore;
use crate::llm::conversation::{IncomingMessage, IncomingSource};
use crate::sim::xplane_bridge::{BootstrapSample, M_TO_FT};
use crate::types::{FlightPhase, Runway};

/// A trivial monotonic clock abstraction so tests can advance virtual time.
pub trait Clock: Send + Sync {
    fn now_secs_f64(&self) -> f64;
}

pub struct RealClock;
impl Clock for RealClock {
    fn now_secs_f64(&self) -> f64 {
        static START: once_cell::sync::Lazy<std::time::Instant> =
            once_cell::sync::Lazy::new(std::time::Instant::now);
        START.elapsed().as_secs_f64()
    }
}

/// Test clock: a mutable counter in fractional seconds.
pub struct FakeClock {
    pub now_ms: AtomicU64,
}
impl Default for FakeClock {
    fn default() -> Self {
        Self::new()
    }
}

impl FakeClock {
    pub fn new() -> Self { Self { now_ms: AtomicU64::new(0) } }
    pub fn advance_secs(&self, dt: f64) {
        let ms = (dt * 1000.0) as u64;
        self.now_ms.fetch_add(ms, Ordering::Relaxed);
    }
}
impl Clock for FakeClock {
    fn now_secs_f64(&self) -> f64 {
        self.now_ms.load(Ordering::Relaxed) as f64 / 1000.0
    }
}

/// Sim clock for the eval harness. Unlike `FakeClock`, this is
/// `Clone`able and advances atomically so the control-loop thread and
/// the heartbeat pump can share the same time source.
#[derive(Clone)]
pub struct SimClock {
    now_ms: Arc<AtomicU64>,
}

impl Default for SimClock {
    fn default() -> Self {
        Self::new()
    }
}

impl SimClock {
    pub fn new() -> Self {
        Self { now_ms: Arc::new(AtomicU64::new(0)) }
    }

    pub fn advance_secs(&self, dt: f64) {
        if dt <= 0.0 {
            return;
        }
        let ms = (dt * 1000.0) as u64;
        self.now_ms.fetch_add(ms, Ordering::Relaxed);
    }

    pub fn seconds(&self) -> f64 {
        self.now_ms.load(Ordering::Relaxed) as f64 / 1000.0
    }
}

impl Clock for SimClock {
    fn now_secs_f64(&self) -> f64 {
        self.seconds()
    }
}

#[derive(Default)]
struct HeartbeatState {
    last_user_input_s: f64,
    last_heartbeat_s: f64,
    /// Wall-clock seconds when the LLM worker last finished a
    /// `create_response` round-trip. The idle-cadence heartbeat waits
    /// `heartbeat_interval_s` after this point before firing again, so a
    /// long turn doesn't immediately re-wake the model.
    last_llm_end_s: f64,
    /// Tracks the previous tick's busy state so we can detect the
    /// busy→idle edge and stamp `last_llm_end_s`.
    was_llm_busy: bool,
    last_seen_phase: Option<FlightPhase>,
    last_seen_profiles: Option<Vec<String>>,
    last_seen_completed: Option<Vec<String>>,
    last_seen_has_crashed: Option<bool>,
    /// Highest profile-event sequence number already delivered. Only
    /// advanced when a heartbeat actually goes out, so a throttled tick
    /// doesn't drop events.
    last_seen_event_seq: Option<u64>,
    /// Highest profile-event sequence number already shown in the log
    /// pane (every tick, unlike the throttled heartbeat).
    last_logged_event_seq: u64,
    /// While `clock.now_secs_f64() < idle_suppress_until_s`, the idle-cadence
    /// heartbeat is suppressed. Set by the LLM via `sleep(suppress_idle_heartbeat_s=...)`
    /// when it's confident the current state is stable for a while. State-change
    /// heartbeats (phase/profile/crash-edge) and inbound user/ATC messages still
    /// wake the LLM immediately regardless of this field.
    idle_suppress_until_s: f64,
}

pub struct HeartbeatPump {
    pub pilot: Arc<parking_lot::Mutex<PilotCore>>,
    pub bus: Option<SimBus>,
    pub bridge: Option<Arc<dyn crate::llm::tools::ToolBridge>>,
    pub input_queue: Sender<IncomingMessage>,
    pub heartbeat_interval_s: f64,
    pub poll_interval_s: f64,
    pub min_interval_s: f64,
    pub clock: Arc<dyn Clock>,
    state: Mutex<HeartbeatState>,
}

impl HeartbeatPump {
    pub fn new(
        pilot: Arc<parking_lot::Mutex<PilotCore>>,
        bus: Option<SimBus>,
        input_queue: Sender<IncomingMessage>,
        heartbeat_interval_s: f64,
        clock: Arc<dyn Clock>,
    ) -> Self {
        let now = clock.now_secs_f64();
        Self {
            pilot,
            bus,
            bridge: None,
            input_queue,
            heartbeat_interval_s,
            poll_interval_s: 0.5,
            min_interval_s: 2.0,
            clock,
            state: Mutex::new(HeartbeatState {
                last_user_input_s: now,
                last_heartbeat_s: now,
                last_llm_end_s: now,
                was_llm_busy: false,
                last_seen_phase: None,
                last_seen_profiles: None,
                last_seen_completed: None,
                last_seen_has_crashed: None,
                last_seen_event_seq: None,
                last_logged_event_seq: 0,
                idle_suppress_until_s: 0.0,
            }),
        }
    }

    /// LLM hint (via `sleep(suppress_idle_heartbeat_s=N)`): skip the idle-cadence
    /// heartbeat for `seconds` of wall time. Non-positive values clear any
    /// existing suppression; the newest call always wins (no min/max merging)
    /// so the LLM can shorten an earlier, over-eager hint.
    pub fn suppress_idle_heartbeat_for_seconds(&self, seconds: f64) {
        let now = self.clock.now_secs_f64();
        let mut st = self.state.lock().unwrap();
        st.idle_suppress_until_s = if seconds > 0.0 { now + seconds } else { 0.0 };
    }

    pub fn with_bridge(mut self, bridge: Arc<dyn crate::llm::tools::ToolBridge>) -> Self {
        self.bridge = Some(bridge);
        self
    }

    pub fn record_user_input(&self) {
        let now = self.clock.now_secs_f64();
        self.state.lock().unwrap().last_user_input_s = now;
    }

    pub fn check_and_emit(&self) {
        let now = self.clock.now_secs_f64();
        let snapshot_opt = self.pilot.lock().latest_snapshot.clone();
        let Some(snapshot) = snapshot_opt else { return };
        let current_phase = snapshot.phase;
        let current_profiles: Vec<String> = snapshot.active_profiles.clone();
        let current_completed: Vec<String> = snapshot.completed_profiles.clone();
        let current_has_crashed = self
            .bridge
            .as_deref()
            .and_then(|b| b.get_dataref_value(crate::sim::datarefs::HAS_CRASHED.name))
            .map(|v| v >= 0.5);
        let llm_busy = self.bus.as_ref().map(|b| b.is_llm_busy()).unwrap_or(false);

        let mut st = self.state.lock().unwrap();
        if st.was_llm_busy && !llm_busy {
            st.last_llm_end_s = now;
        }
        st.was_llm_busy = llm_busy;
        let latest_event_seq = snapshot.events.last().map(|e| e.0).unwrap_or(0);
        if st.last_seen_profiles.is_none() {
            st.last_seen_phase = current_phase;
            st.last_seen_profiles = Some(current_profiles);
            st.last_seen_completed = Some(current_completed);
            st.last_seen_has_crashed = current_has_crashed;
            st.last_seen_event_seq = Some(latest_event_seq);
            st.last_logged_event_seq = latest_event_seq;
            return;
        }
        let seen_seq = st.last_seen_event_seq.unwrap_or(0);
        let new_events: Vec<String> = snapshot
            .events
            .iter()
            .filter(|(seq, _)| *seq > seen_seq)
            .map(|(_, text)| text.clone())
            .collect();
        let phase_changed = st.last_seen_phase != current_phase;
        let profiles_changed = st.last_seen_profiles.as_deref() != Some(current_profiles.as_slice());
        // New completions only — if a profile that was already complete
        // stays complete, no need to re-wake the LLM.
        let prev_completed = st.last_seen_completed.as_deref().unwrap_or(&[]);
        let new_completions: Vec<String> = current_completed
            .iter()
            .filter(|n| !prev_completed.contains(n))
            .cloned()
            .collect();
        let completions_changed = !new_completions.is_empty();
        // For the operator, as they happen (the heartbeat to the LLM is
        // throttled): the plan's events, phase changes and completions.
        if let Some(bus) = &self.bus {
            let logged = st.last_logged_event_seq;
            for (_, text) in snapshot.events.iter().filter(|(seq, _)| *seq > logged) {
                bus.push_log_kind(LogKind::Plan, text.clone());
            }
            st.last_logged_event_seq = latest_event_seq;
            if phase_changed {
                bus.push_log_kind(
                    LogKind::Plan,
                    format!("{} → {}", phase_name(st.last_seen_phase), phase_name(current_phase)),
                );
            }
            for c in &new_completions {
                bus.push_log_kind(LogKind::System, format!("completed: {c}"));
            }
        }
        let crash_edge = matches!(
            (st.last_seen_has_crashed, current_has_crashed),
            (Some(false), Some(true)) | (None, Some(true))
        );

        if phase_changed || profiles_changed || completions_changed || crash_edge || !new_events.is_empty() {
            if phase_changed
                && current_phase == Some(FlightPhase::GoAround)
                && st.last_seen_phase != Some(FlightPhase::GoAround)
            {
                if let Some(bus) = &self.bus {
                    let reason = snapshot.go_around_reason.clone().unwrap_or_else(|| "unknown".to_string());
                    bus.push_log_kind(
                        LogKind::Safety,
                        format!("go_around triggered: {}", reason),
                    );
                }
            }
            if crash_edge {
                if let Some(bus) = &self.bus {
                    bus.push_log_kind(
                        LogKind::Safety,
                        "has_crashed -> 1 (X-Plane reports aircraft crashed)",
                    );
                }
            }
            // Crashes bypass the min-interval throttle — we always want the
            // LLM to hear about a crash the moment it happens.
            if crash_edge || now - st.last_heartbeat_s >= self.min_interval_s {
                let mut reason = describe_change(
                    st.last_seen_phase,
                    current_phase,
                    st.last_seen_profiles.as_deref().unwrap_or(&[]),
                    &current_profiles,
                    &new_completions,
                    snapshot.go_around_reason.as_deref(),
                );
                if !new_events.is_empty() {
                    let plan = format!("plan: {}", new_events.join("; "));
                    reason = if reason == "state changed" { plan } else { format!("{reason}; {plan}") };
                }
                st.last_seen_event_seq = Some(latest_event_seq);
                if crash_edge {
                    if reason == "state changed" {
                        reason = "aircraft crashed".to_string();
                    } else {
                        reason = format!("aircraft crashed; {}", reason);
                    }
                }
                st.last_heartbeat_s = now;
                // The status rides along at delivery (`with_status`),
                // so it's fresh however long the heartbeat waited.
                let _ = self.input_queue.send(IncomingMessage::heartbeat(reason));
            }
            st.last_seen_phase = current_phase;
            st.last_seen_profiles = Some(current_profiles);
            st.last_seen_completed = Some(current_completed);
            st.last_seen_has_crashed = current_has_crashed;
            return;
        }

        // Idle heartbeat is suppressed while the LLM is mid-call, and the
        // interval is measured from whichever anchor is latest: last user
        // input, last heartbeat we already sent, or the moment the LLM
        // finished its most recent call. That last term is what prevents
        // queuing a new turn the instant a long one finishes.
        if llm_busy {
            return;
        }
        let last_input = st
            .last_user_input_s
            .max(st.last_heartbeat_s)
            .max(st.last_llm_end_s);
        if now - last_input >= self.heartbeat_interval_s && now >= st.idle_suppress_until_s {
            st.last_heartbeat_s = now;
            let _ = self.input_queue.send(IncomingMessage::heartbeat("periodic check-in"));
        }
    }
}

fn phase_name(p: Option<FlightPhase>) -> &'static str {
    p.map(FlightPhase::value).unwrap_or("none")
}

fn describe_change(
    old_phase: Option<FlightPhase>,
    new_phase: Option<FlightPhase>,
    old_profiles: &[String],
    new_profiles: &[String],
    new_completions: &[String],
    go_around_reason: Option<&str>,
) -> String {
    let mut parts: Vec<String> = Vec::new();
    if old_phase != new_phase {
        let (old, new) = (phase_name(old_phase), phase_name(new_phase));
        if let (Some(FlightPhase::GoAround), Some(reason)) = (new_phase, go_around_reason) {
            parts.push(format!("phase changed: {old} -> {new} ({reason})"));
        } else {
            parts.push(format!("phase changed: {} -> {}", old, new));
        }
    }
    if old_profiles != new_profiles {
        use std::collections::BTreeSet;
        let olds: BTreeSet<&String> = old_profiles.iter().collect();
        let news: BTreeSet<&String> = new_profiles.iter().collect();
        let added: Vec<String> = news.difference(&olds).map(|s| s.to_string()).collect();
        let removed: Vec<String> = olds.difference(&news).map(|s| s.to_string()).collect();
        let mut profile_parts: Vec<String> = Vec::new();
        if !added.is_empty() {
            profile_parts.push(format!("engaged: {}", added.join(", ")));
        }
        if !removed.is_empty() {
            profile_parts.push(format!("disengaged: {}", removed.join(", ")));
        }
        if !profile_parts.is_empty() {
            parts.push(format!("profiles {}", profile_parts.join("; ")));
        }
    }
    if !new_completions.is_empty() {
        parts.push(format!("completed: {}", new_completions.join(", ")));
    }
    if parts.is_empty() {
        "state changed".to_string()
    } else {
        parts.join("; ")
    }
}

/// Derive a live `ConfigBundle` from a one-shot probe of the running sim.
///
/// The runway frame anchors at the current aircraft heading / position; the
/// airport/runway IDs are cleared (the agent looks them up via sql_query);
/// field elevation falls out as `MSL - AGL` at the probe moment.
pub fn bootstrap_config_from_sample(
    base: ConfigBundle,
    sample: BootstrapSample,
) -> ConfigBundle {
    let course_deg = sample.posi.heading_deg;
    let field_elevation_ft = sample.posi.altitude_msl_m * M_TO_FT - sample.alt_agl_ft;
    let new_runway = Runway {
        id: None,
        course_deg,
        ..base.airport.runway.clone()
    };
    let airport = AirportConfig {
        airport: None,
        field_elevation_ft,
        runway: new_runway,
        mission: base.airport.mission.clone(),
    };
    ConfigBundle { airport, ..base }
}

// ---------------------------------------------------------------------------
// Full live X-Plane runtime glue
// ---------------------------------------------------------------------------

use std::path::PathBuf;
use std::sync::atomic::AtomicBool;
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use crossbeam_channel::unbounded;
use parking_lot::Mutex as PLMutex;

use crate::bus::FileLog;
use crate::demo::director::{DemoCommand, DemoDirector, Stage};
use crate::demo::obs::ObsHandle;
use crate::demo::xplane::XpCommander;
use crate::core::dead_stick_profile::DeadStickLandingProfile;
use crate::core::profiles::PatternFlyProfile;
use crate::llm::backend::{LlmProvider, ReasoningEffort};
use crate::llm::brain::{PilotBrain, WorkerArgs};
use crate::llm::conversation::PilotMode;
use crate::llm::tools::{ToolBridge, ToolContext};
use crate::sim::xplane_bridge::{probe_bootstrap_sample, GeoReference, XPlaneWebBridge};
use crate::tui::{format_snapshot_display, run_tui};
use crate::types::clamp;

#[derive(Debug, Clone)]
pub struct LiveRunConfig {
    pub xplane_host: String,
    pub xplane_port: u16,
    pub llm_provider: LlmProvider,
    pub llm_model: String,
    /// When `Some`, passed through to the backend as its reasoning/thinking
    /// knob. OpenAI sees it as `reasoning.effort`; Anthropic as a
    /// `thinking.budget_tokens` derived from the level; Gemini as
    /// `thinkingConfig.thinkingBudget`. `None` omits the knob.
    pub llm_reasoning_effort: Option<String>,
    /// `--atc-message` / `--operator-message` values, interleaved in the
    /// order they appeared on the command line.
    pub startup_messages: Vec<IncomingMessage>,
    pub interactive: bool,
    pub control_hz: f64,
    pub status_interval_s: f64,
    pub engage_profile: String,
    pub apt_dat_cache_dir: Option<PathBuf>,
    pub log_file_path: Option<PathBuf>,
    /// CSV + KML target paths for the flight-track recorder. `None`
    /// disables the recorder. CSV is streamed once per second; KML is
    /// emitted on clean shutdown.
    pub track_paths: Option<(PathBuf, PathBuf)>,
    /// Session name used in the KML Document/name element. Lines up with
    /// the timestamp in the log/csv/kml filenames.
    pub session_stem: String,
    pub heartbeat_interval_s: f64,
    pub heartbeat_enabled: bool,
    pub voice_enabled: bool,
    /// Initial pilot persona. Can be swapped at runtime via the `/mode`
    /// TUI command.
    pub pilot_mode: PilotMode,
    /// A scripted demo take (`--demo`).
    pub demo: Option<DemoRunConfig>,
}

#[derive(Debug, Clone)]
pub struct DemoRunConfig {
    pub script: PathBuf,
    /// Start the flight from the script (else fly the loaded one).
    pub init_flight: bool,
    pub audio: bool,
    pub obs: bool,
}

pub fn run_live_xplane(base_config: ConfigBundle, runtime: LiveRunConfig) -> Result<()> {
    // A demo take: its options and its script, loaded once.
    let demo = match &runtime.demo {
        Some(d) => Some((d.clone(), crate::demo::script::DemoScript::load(&d.script)?)),
        None => None,
    };
    // A demo starts its own flight, and the sample it waits for is the
    // bootstrap sample.
    anyhow::ensure!(
        !runtime.engage_profile.eq_ignore_ascii_case("observe") || demo.is_none(),
        "observation mode cannot run scripted demo commands"
    );
    let mut started = None;
    if let Some((_, script)) = demo.as_ref().filter(|(d, _)| d.init_flight) {
        let dir = runtime
            .apt_dat_cache_dir
            .as_ref()
            .ok_or_else(|| anyhow::anyhow!("a demo needs the apt.dat cache to place the start"))?;
        let fix = crate::demo::xplane::start_fix(script, dir, base_config.pattern.altitude_agl_ft)?;
        eprintln!(
            "demo: starting the flight at {:.5},{:.5} {:.0} ft, heading {:.0}...",
            fix.lat_deg, fix.lon_deg, fix.alt_msl_ft, fix.heading_deg
        );
        started = Some(crate::demo::xplane::init_flight(&runtime.xplane_host, runtime.xplane_port, script, &fix)?);
    }
    let sample = match started {
        Some(s) => s,
        None => probe_bootstrap_sample(&runtime.xplane_host, runtime.xplane_port, 5)
            .context("probing X-Plane bootstrap sample")?,
    };
    let live_config = bootstrap_config_from_sample(base_config, sample);

    let bridge = Arc::new(
        XPlaneWebBridge::new(
            GeoReference {
                threshold_lat_deg: sample.posi.lat_deg,
                threshold_lon_deg: sample.posi.lon_deg,
            },
            &runtime.xplane_host,
            runtime.xplane_port,
            5,
        )
        .context("opening X-Plane web bridge")?,
    );
    let tool_bridge: Arc<dyn ToolBridge> = bridge.clone();

    let pilot_arc = Arc::new(PLMutex::new(PilotCore::new(live_config.clone())));
    pilot_arc.lock().supervisor.confirm_departures = true;
    // Even the initial mode must be based on an actual observation.
    let initial = bridge.read_state()?;
    pilot_arc
        .lock()
        .update(&initial, 1. / runtime.control_hz.max(1.));
    engage_startup_profile(&pilot_arc, &live_config, &runtime.engage_profile)?;
    // A demo hands over in the air with the autopilot holding heading,
    // altitude and speed, as an airborne eval does.
    if let Some((_, script)) = &demo {
        let ias = match &script.start {
            crate::eval_scenario::Start::Airborne { airborne } => airborne.ias_kt,
            _ => live_config.performance.downwind_speed_kt,
        };
        pilot_arc.lock().engage_airborne_holds(
            sample.posi.heading_deg,
            sample.posi.altitude_msl_m * crate::types::M_TO_FT,
            ias,
        );
        if !script.xplane.datarefs.is_empty() {
            let w: Vec<(String, f64)> = script.xplane.datarefs.iter().map(|(k, v)| (k.clone(), *v)).collect();
            if let Err(e) = bridge.write_dataref_values(&w) {
                eprintln!("demo: writing datarefs: {e}");
            }
        }
    }

    let file_log = runtime
        .log_file_path
        .as_ref()
        .map(|p| FileLog::new(p).map(Arc::new))
        .transpose()
        .context("opening file log")?;
    let mut bus = match file_log {
        Some(f) => SimBus::with_file_log(!runtime.interactive, f),
        None => SimBus::new(!runtime.interactive),
    };
    if runtime.track_paths.is_some() {
        bus.replay = Some(Arc::new(crate::replay::Recorder::default()));
    }
    if let Some(p) = &runtime.log_file_path {
        bus.push_log_kind(LogKind::System, format!("log_file={}", p.display()));
    }
    bus.push_log_kind(
        LogKind::System,
        format!(
            "bridge connected host={} port={}",
            runtime.xplane_host, runtime.xplane_port
        ),
    );
    let airport_label = live_config
        .airport
        .airport
        .clone()
        .unwrap_or_else(|| "(unset)".to_string());
    let runway_label = live_config
        .airport
        .runway
        .id
        .clone()
        .unwrap_or_else(|| "(unset)".to_string());
    bus.push_log_kind(
        LogKind::System,
        format!(
            "pilot_reference airport={} runway={} course={:.0} field_elev={:.0}ft",
            airport_label,
            runway_label,
            live_config.airport.runway.course_deg,
            live_config.airport.field_elevation_ft,
        ),
    );
    if runtime.engage_profile != "idle" {
        bus.push_log_kind(
            LogKind::System,
            format!("startup profile engaged: {}", runtime.engage_profile),
        );
    }

    let (input_tx, input_rx) = unbounded::<IncomingMessage>();
    if let Some(tail) = bridge.aircraft_tail_number() {
        // Heartbeats deliberately omit the tail number — it doesn't
        // change during the session, so a single mention here keeps it
        // in conversation history without bloating every recurring
        // status payload.
        bus.push_log_kind(LogKind::System, format!("aircraft_tail={}", tail));
        let _ = input_tx.send(IncomingMessage::system(format!(
            "initial status: aircraft tail number {}",
            tail
        )));
    }
    // Startup messages arrive in command-line order. ATC lines are echoed
    // to the radio pane by the LLM worker; operator lines are echoed here,
    // matching what the TUI does for typed input.
    for msg in &runtime.startup_messages {
        match msg.source {
            IncomingSource::Operator => bus.push_log_kind(LogKind::Operator, msg.text.clone()),
            IncomingSource::Atc => bus.push_radio(format!("[atc] {}", msg.text)),
            _ => {}
        }
        let _ = input_tx.send(msg.clone());
    }

    // Per-session transcript file alongside the .log/.csv/.kml
    // artifacts (e.g. output/sim_pilot-20260420-175613.txt). The
    // backend overwrites it on every API call — before the HTTP
    // request with a `(pending)` response marker and again after the
    // response arrives. Parent dir is derived from the log path when
    // present, otherwise defaults to `output/` in the CWD.
    let transcript_path = {
        let parent = runtime
            .log_file_path
            .as_ref()
            .and_then(|p| p.parent().map(|p| p.to_path_buf()))
            .unwrap_or_else(|| std::path::PathBuf::from("output"));
        Some(parent.join(format!("{}.txt", runtime.session_stem)))
    };
    let reasoning_effort: Option<ReasoningEffort> = runtime
        .llm_reasoning_effort
        .as_deref()
        .and_then(|s| s.parse::<ReasoningEffort>().ok());
    let brain = PilotBrain::build(runtime.llm_provider, &runtime.llm_model, transcript_path.as_ref());
    bus.push_log_kind(
        LogKind::System,
        format!(
            "pilot llm: provider={} model={}{}",
            runtime.llm_provider.as_str(),
            runtime.llm_model,
            match reasoning_effort {
                Some(e) => format!(" reasoning={}", e.as_str()),
                None => String::new(),
            }
        ),
    );
    let cache_stats = brain.cache_stats();
    // One DuckDB connection slot, shared between the LLM's tool handlers
    // (via ToolContext.runway_conn) and the heartbeat airspace query. Both
    // serialize on the mutex — DuckDB connections aren't safe for
    // concurrent use across threads.
    let shared_duck_conn: Arc<Mutex<Option<duckdb::Connection>>> = Arc::new(Mutex::new(None));
    if runtime
        .apt_dat_cache_dir
        .as_ref()
        .is_some_and(|dir| dir.join(crate::data::parquet::AIRSPACES_FILE).exists())
    {
        bus.push_log_kind(LogKind::System, "airspace awareness enabled");
    }
    let heartbeat_pump = if runtime.heartbeat_enabled {
        let clock: Arc<dyn Clock> = Arc::new(RealClock);
        let pump_builder = HeartbeatPump::new(
            pilot_arc.clone(),
            Some(bus.clone()),
            input_tx.clone(),
            runtime.heartbeat_interval_s,
            clock,
        )
        .with_bridge(bridge.clone() as Arc<dyn ToolBridge>);
        let pump = Arc::new(pump_builder);
        bus.push_log_kind(
            LogKind::System,
            format!(
                "heartbeat pump started interval={:.0}s",
                runtime.heartbeat_interval_s
            ),
        );
        Some(pump)
    } else {
        None
    };

    // A demo's radio and the channel the pilot's tools tell it things on.
    let (demo_events_tx, demo_events_rx) = unbounded::<crate::demo::director::DemoEvent>();
    let demo_radio = demo
        .as_ref()
        .filter(|(d, _)| d.audio)
        .map(|(_, script)| crate::demo::radio_voice::RadioHandle::spawn(script.audio.clone(), bus.clone()));
    let demo_hooks = demo.as_ref().map(|_| {
        Arc::new(crate::demo::director::DemoHooks { radio: demo_radio.clone(), events: demo_events_tx.clone() })
    });

    let tool_ctx = Arc::new(ToolContext {
        observed_revision: Default::default(),
        pilot: pilot_arc.clone(),
        bridge: Some(tool_bridge),
        config: Arc::new(PLMutex::new(live_config.clone())),
        recent_broadcasts: Arc::new(PLMutex::new(Vec::new())),
        radio_log: Arc::new(PLMutex::new(Vec::new())),
        apt_dat_cache_dir: runtime.apt_dat_cache_dir.clone(),
        bus: Some(bus.clone()),
        runway_conn: shared_duck_conn.clone(),
        heartbeat_pump: heartbeat_pump.clone(),
        mission_complete_tx: None,
        turn_counter: None,
        tool_counters: None,
        taxi_graphs: Default::default(),
        sim_atc: None,
        demo: demo_hooks.clone(),
    });

    // The demo director: the script's runway as the pilot's reference,
    // its cues resolved, and the stage (X-Plane, radio, OBS, the TUI).
    let (demo_control_tx, demo_control_rx) = unbounded::<DemoCommand>();
    let (demo_ui_tx, demo_ui_rx) = unbounded::<crate::demo::script::TuiView>();
    let mut demo_director: Option<DemoDirector> = None;
    if let Some((d, script)) = demo {
        if let crate::eval_scenario::Start::Airborne { airborne } = &script.start {
            match crate::llm::tools::runway_config(&tool_ctx, &script.airport, &airborne.runway, airborne.side()) {
                Ok(cfg) => {
                    pilot_arc.lock().set_reference_config(cfg.clone());
                    *tool_ctx.config.lock() = cfg;
                }
                Err(e) => bus.push_log_kind(LogKind::Error, format!("[demo] reference runway: {e:#}")),
            }
        }
        let schedule = {
            let airports = crate::llm::tools::DuckAirports { ctx: &tool_ctx };
            let mut r = crate::plan::resolve::Resolver::new(bridge.georef, &crate::plan::gazetteer::GAZETTEER, &airports);
            crate::eval_scenario::MessageSchedule::with_order(&script.messages(), &mut r, script.sequential)
                .context("resolving the demo's cues")?
        };
        let stage = Stage {
            xp: Some(XpCommander::spawn(
                runtime.xplane_host.clone(),
                runtime.xplane_port,
                tool_ctx.bridge.clone(),
                bus.clone(),
            )),
            radio: demo_radio.clone(),
            obs: d.obs.then(|| ObsHandle::spawn(bus.clone())),
            ui: runtime.interactive.then(|| demo_ui_tx.clone()),
        };
        let timeline = runtime
            .log_file_path
            .as_ref()
            .and_then(|p| p.parent().map(|p| p.to_path_buf()))
            .unwrap_or_else(|| PathBuf::from("output"))
            .join(format!("{}.demo.jsonl", runtime.session_stem));
        let mut director = DemoDirector::new(
            script,
            schedule,
            input_tx.clone(),
            bus.clone(),
            tool_ctx.radio_log.clone(),
            demo_control_rx,
            demo_events_rx,
            stage,
            Some(&timeline),
        );
        director.prepare();
        bus.push_log_kind(LogKind::Demo, format!("timeline={}", timeline.display()));
        demo_director = Some(director);
    }
    let demo_link = demo_director.is_some();

    let llm_stop = Arc::new(AtomicBool::new(false));
    let llm_thread = brain.spawn_worker(WorkerArgs {
        tool_context: tool_ctx.clone(),
        input_queue: input_rx.clone(),
        stop: llm_stop.clone(),
        per_request_timeout_s: 60,
        total_wall_budget_s: 120,
        pilot_mode: runtime.pilot_mode,
        reasoning_effort,
        bus: bus.clone(),
    })?;

    let track_recorder: Option<Arc<PLMutex<crate::track::TrackRecorder>>> =
        match &runtime.track_paths {
            Some((csv, _kml)) => match crate::track::TrackRecorder::new(csv) {
                Ok(r) => {
                    bus.push_log_kind(
                        LogKind::System,
                        format!("track_csv={} (1 Hz)", csv.display()),
                    );
                    Some(Arc::new(PLMutex::new(r)))
                }
                Err(e) => {
                    bus.push_log_kind(
                        LogKind::Error,
                        format!("track recorder disabled: {e}"),
                    );
                    None
                }
            },
            None => None,
        };

    let control_stop = Arc::new(AtomicBool::new(false));

    // Install a SIGINT/SIGTERM handler that sets the same stop flags the
    // TUI/headless drain path already uses. This way `kill -TERM <pid>`
    // and Ctrl-C in a headless terminal both trigger the normal cleanup
    // sequence (control loop exits → track KML is finalized → bridge
    // closes → bus closes) instead of tearing down mid-write.
    // A second signal arms a hard-exit fallback so a hung shutdown can
    // still be killed by the operator.
    {
        let control_stop = control_stop.clone();
        let llm_stop = llm_stop.clone();
        let bus = bus.clone();
        let armed = Arc::new(AtomicBool::new(false));
        let _ = ctrlc::set_handler(move || {
            if armed.swap(true, Ordering::AcqRel) {
                // Second signal — user wants out now.
                bus.push_log_kind(
                    LogKind::System,
                    "[shutdown] second signal received, exiting hard",
                );
                std::process::exit(130);
            }
            bus.push_log_kind(LogKind::System, "[shutdown] signal received, draining...");
            control_stop.store(true, Ordering::Release);
            llm_stop.store(true, Ordering::Release);
        });
    }

    if runtime.interactive {
        let pilot_for_loop = pilot_arc.clone();
        let bridge_for_loop = bridge.clone();
        let bus_for_loop = bus.clone();
        let runtime_for_loop = runtime.clone();
        let stop_for_loop = control_stop.clone();
        let pump_for_loop = heartbeat_pump.clone();
        let track_for_loop = track_recorder.clone();
        let demo_for_loop = demo_director.take();
        let control_thread = thread::Builder::new().name("control-loop".into()).spawn(move || {
            run_control_loop(
                bridge_for_loop,
                pilot_for_loop,
                bus_for_loop,
                runtime_for_loop,
                stop_for_loop,
                pump_for_loop,
                track_for_loop,
                demo_for_loop,
            );
        })?;
        let ptt = if runtime.voice_enabled {
            match std::env::var("DEEPGRAM_API_KEY").ok() {
                Some(key) if !key.is_empty() => {
                    match crate::transcribe::PttController::spawn(
                        key,
                        Some(bus.clone()),
                        pilot_arc.clone(),
                        tool_ctx.clone(),
                        tool_ctx.bridge.clone(),
                    ) {
                        Ok(c) => {
                            bus.push_log_kind(
                                LogKind::Voice,
                                "voice: ptt ready (deepgram, hold space / tab)",
                            );
                            Some(Arc::new(c))
                        }
                        Err(e) => {
                            bus.push_log_kind(
                                LogKind::Voice,
                                format!("voice: disabled ({e})"),
                            );
                            None
                        }
                    }
                }
                _ => {
                    bus.push_log_kind(LogKind::Voice, "voice: disabled (no DEEPGRAM_API_KEY)");
                    None
                }
            }
        } else {
            None
        };
        let aircraft_label = pilot_arc.lock().config.performance.aircraft.clone();
        let tui_result = run_tui(
            bus.clone(),
            input_tx.clone(),
            control_stop.clone(),
            pilot_arc.clone(),
            heartbeat_pump.clone(),
            cache_stats.clone(),
            ptt,
            aircraft_label,
            runtime.llm_model.clone(),
            demo_link.then(|| crate::tui::DemoTuiLink {
                control_tx: demo_control_tx.clone(),
                ui_rx: demo_ui_rx,
                events_tx: demo_events_tx.clone(),
            }),
        );
        control_stop.store(true, Ordering::Release);
        llm_stop.store(true, Ordering::Release);
        let _ = control_thread.join();
        pilot_arc.lock().take_over("shutdown");
        bridge.close();
        let _ = llm_thread.join();
        finalize_track(&track_recorder, &runtime, &bus);
        bus.close();
        tui_result?;
    } else {
        // Headless demo: `next`, `hold` and `skip` on stdin drive the cues.
        if demo_director.is_some() {
            let tx = demo_control_tx.clone();
            thread::spawn(move || {
                use std::io::BufRead;
                for line in std::io::stdin().lock().lines().map_while(Result::ok) {
                    let cmd = match line.trim() {
                        "next" | "n" => DemoCommand::Next,
                        "hold" | "h" => DemoCommand::Hold,
                        "skip" | "s" => DemoCommand::Skip,
                        _ => continue,
                    };
                    let _ = tx.send(cmd);
                }
            });
        }
        run_control_loop(
            bridge.clone(),
            pilot_arc.clone(),
            bus.clone(),
            runtime.clone(),
            control_stop.clone(),
            heartbeat_pump.clone(),
            track_recorder.clone(),
            demo_director.take(),
        );
        llm_stop.store(true, Ordering::Release);
        pilot_arc.lock().take_over("shutdown");
        bridge.close();
        let _ = llm_thread.join();
        finalize_track(&track_recorder, &runtime, &bus);
        bus.close();
    }
    Ok(())
}

/// Flush the in-memory point buffer to KML and log the outcome. Called
/// from both the interactive and headless shutdown paths. Best-effort:
/// failures are logged but not propagated, since the CSV is the durable
/// artifact.
fn finalize_track(
    recorder: &Option<Arc<PLMutex<crate::track::TrackRecorder>>>,
    runtime: &LiveRunConfig,
    bus: &SimBus,
) {
    let Some((_, kml_path)) = &runtime.track_paths else {
        return;
    };
    if let Some(replay) = &bus.replay {
        let meta = serde_json::json!({"session_stem":runtime.session_stem, "llm_model":runtime.llm_model, "latency":"X-Plane"});
        if let Err(e) = replay.write(&kml_path.with_extension("html"), &meta) {
            bus.push_log_kind(LogKind::Error, format!("flight replay: {e:#}"));
        }
    }
    let Some(rec) = recorder else { return };
    let guard = rec.lock();
    match guard.write_kml(kml_path, &runtime.session_stem) {
        Ok(_) => bus.push_log_kind(
            LogKind::System,
            format!("track_kml={} ({} points)", kml_path.display(), guard.len()),
        ),
        Err(e) => bus.push_log_kind(
            LogKind::Error,
            format!("track_kml write failed: {e}"),
        ),
    }
}

#[allow(clippy::too_many_arguments)]
fn run_control_loop(
    bridge: Arc<XPlaneWebBridge>,
    pilot: Arc<PLMutex<PilotCore>>,
    bus: SimBus,
    runtime: LiveRunConfig,
    stop: Arc<AtomicBool>,
    heartbeat_pump: Option<Arc<HeartbeatPump>>,
    track_recorder: Option<Arc<PLMutex<crate::track::TrackRecorder>>>,
    mut demo: Option<DemoDirector>,
) {
    // Runs even while unwinding. Never wait on the LLM or recorder to release.
    struct Release<'a>(&'a XPlaneWebBridge, &'a AtomicBool);
    impl Drop for Release<'_> {
        fn drop(&mut self) {
            self.1.store(true, Ordering::Release);
            let _ = self.0.release();
        }
    }
    let _release = Release(&bridge, &stop);
    let mut last_progress = Instant::now();
    let mut last_state_time_s: Option<f64> = None;
    let target_period = Duration::from_secs_f64(1.0 / runtime.control_hz.max(1.0));
    let mut next_status_s = Instant::now() + Duration::from_secs_f64(runtime.status_interval_s);
    let track_period = Duration::from_secs(1);
    let mut next_track_s = Instant::now();
    // A failing bridge read repeats every tick; log the first of a run
    // and a summary when it changes or the bridge recovers, so a dropped
    // connection doesn't flood the log.
    let mut read_errors: Option<(String, usize, Instant)> = None;
    while !stop.load(Ordering::Acquire) {
        let loop_start = Instant::now();
        if last_progress.elapsed() > Duration::from_secs(2)
            && (!pilot.lock().control_axes().is_empty() || read_errors.is_some())
        {
            pilot.lock().take_over("telemetry stalled or simulation paused for >2s");
        }
        if pilot.lock().supervisor.released {
            let result = bridge.release();
            let reason = pilot.lock().supervisor.intervention.clone();
            bus.push_log_kind(LogKind::System,format!("authority revoked ({reason:?}), simulator override release request: {result:?}"));
            break;
        }
        let raw_state = match bridge.read_state() {
            Ok(s) => {
                if let Some((e, n, since)) = read_errors.take() {
                    if n > 1 {
                        bus.push_log_kind(
                            LogKind::Error,
                            format!("[bridge] read error ×{n} over {:.0} s, now recovered: {e}", since.elapsed().as_secs_f64()),
                        );
                    }
                }
                s
            }
            Err(e) => {
                let e = e.to_string();
                match &mut read_errors {
                    Some((last, n, _)) if *last == e => *n += 1,
                    _ => {
                        bus.push_log_kind(LogKind::Error, format!("[bridge] read error: {e}"));
                        read_errors = Some((e, 1, Instant::now()));
                    }
                }
                thread::sleep(target_period);
                continue;
            }
        };
        let dt = resolve_dt(raw_state.time_s, last_state_time_s, target_period.as_secs_f64());
        // X-Plane paused (or a demo's standby, which pauses it): sim time
        // hasn't moved, so leave the controls alone. Updating on a frozen
        // state winds the controllers up.
        let frozen = last_state_time_s == Some(raw_state.time_s);
        if !frozen {
            last_progress = Instant::now();
        }
        if last_state_time_s.is_some_and(|prev| raw_state.time_s < prev) {
            pilot.lock().take_over("sim clock went backwards");
            continue;
        }
        last_state_time_s = Some(raw_state.time_s);
        let sample = {
            // Keep the revision stable until delivery. update consumes discrete
            // flap and brake requests, so dropping a stale packet here would
            // lose the only copy of a setting change.
            let mut p = pilot.lock();
            if stop.load(Ordering::Acquire) || p.supervisor.released {
                break;
            }
            if !frozen {
                use crate::sim::datarefs::{ENGINE_BURNING_FUEL, ENGINE_RPM};
                // read_state requires both subscribed values for the C172.
                if let (Some(rpm), Some(burning)) = (
                    bridge.get_dataref_value(ENGINE_RPM.name),
                    bridge.get_dataref_value(ENGINE_BURNING_FUEL.name),
                ) {
                    p.observe_engine(rpm, burning >= 0.5, raw_state.time_s, raw_state.on_ground);
                }
                p.supervisor.last_delivery = Some(bridge.delivery());
                let commands = p.update(&raw_state, dt).1;
                let revision = p.supervisor.revision;
                if stop.load(Ordering::Acquire) {
                    break;
                }
                if let Err(e) = p.deliver(bridge.as_ref(), revision, &commands) {
                    // `deliver` has already taken over and relinquished.
                    drop(p);
                    bus.push_log_kind(
                        LogKind::Error,
                        format!("[bridge] write failed, control released: {e}"),
                    );
                    break;
                }
                if p.supervisor.released {
                    continue;
                }
                // Never blocks: a busy recorder drops the frame.
                if let (Some(rec), Some(snapshot)) = (&bus.replay, &p.latest_snapshot) {
                    rec.try_sample(&raw_state, snapshot, &p.runway_frame);
                }
            } else {
                // A tool may disengage one or more axes during a pause.
                if let Err(e) = bridge.release_unowned(p.control_axes()) {
                    p.take_over(&format!("release failed: {e}"));
                    continue;
                }
            }
            let sample = demo.as_ref().and(p.latest_snapshot.as_ref()).map(|snap| {
                crate::eval_scenario::Sample::from_state(&snap.state, snap.phase, raw_state.time_s)
            });
            sample
        };
        if let (Some(d), Some(sample)) = (demo.as_mut(), sample) {
            d.tick(&sample, if frozen { 0.0 } else { dt });
        }
        if let Some(pump) = heartbeat_pump.as_ref() {
            pump.check_and_emit();
        }
        if Instant::now() >= next_status_s {
            let snap = pilot.lock().latest_snapshot.clone();
            bus.push_status(format_snapshot_display(snap.as_ref()));
            next_status_s = Instant::now() + Duration::from_secs_f64(runtime.status_interval_s);
        }
        if let Some(recorder) = track_recorder.as_ref() {
            if Instant::now() >= next_track_s {
                sample_track(recorder, &bridge, &pilot, &bus);
                next_track_s = Instant::now() + track_period;
            }
        }
        let elapsed = loop_start.elapsed();
        if elapsed < target_period {
            thread::sleep(target_period - elapsed);
        }
    }
}

/// Pull a single position fix from the bridge + pilot snapshot and hand
/// it to the track recorder. Runs on the control-loop cadence, throttled
/// by the caller to ~1 Hz. Bridge lookup misses (pre-dataref resolution,
/// or just before the first update arrives) silently skip the sample —
/// the recorder will catch the next tick.
fn sample_track(
    recorder: &Arc<PLMutex<crate::track::TrackRecorder>>,
    bridge: &Arc<XPlaneWebBridge>,
    pilot: &Arc<PLMutex<PilotCore>>,
    bus: &SimBus,
) {
    let tool_bridge: &dyn crate::llm::tools::ToolBridge = bridge.as_ref();
    let lat = tool_bridge.get_dataref_value(crate::sim::datarefs::LATITUDE_DEG.name);
    let lon = tool_bridge.get_dataref_value(crate::sim::datarefs::LONGITUDE_DEG.name);
    let (Some(lat), Some(lon)) = (lat, lon) else {
        return;
    };
    let snap = pilot.lock().latest_snapshot.clone();
    let Some(snap) = snap else { return };
    let state = &snap.state;
    let pt = crate::track::TrackPoint {
        wall_time: chrono::Utc::now(),
        t_sim: state.t_sim,
        lat_deg: lat,
        lon_deg: lon,
        alt_msl_ft: state.alt_msl_ft,
        alt_agl_ft: state.alt_agl_ft,
        heading_deg: state.heading_deg,
        track_deg: state.track_deg,
        ias_kt: state.ias_kt,
        gs_kt: state.gs_kt,
        vs_fpm: state.vs_fpm,
        phase: snap
            .phase
            .map(|p| p.value().to_string())
            .unwrap_or_else(|| "none".to_string()),
        on_ground: state.on_ground,
    };
    if let Err(e) = recorder.lock().record(pt) {
        bus.push_log_kind(LogKind::Error, format!("[track] write error: {e}"));
    }
}

fn engage_startup_profile(
    pilot: &Arc<PLMutex<PilotCore>>,
    config: &ConfigBundle,
    name: &str,
) -> Result<()> {
    match name.to_ascii_lowercase().as_str() {
        "observe" => {
            pilot.lock().supervisor.capabilities=crate::core::supervisor::Capabilities::OBSERVE;
            Ok(())
        }
        "idle" => Ok(()),
        "pattern_fly" => {
            let rf = pilot.lock().runway_frame.clone();
            pilot
                .lock()
                .engage_profile(Box::new(PatternFlyProfile::new(config.clone(), rf)))?;
            Ok(())
        }
        "dead_stick" | "dead_stick_landing" => {
            let state = pilot.lock().latest_snapshot.as_ref().context("missing initial observation")?.state.clone();
            anyhow::ensure!(!state.on_ground,"dead-stick startup requires an airborne observation");
            let rf = pilot.lock().runway_frame.clone();
            pilot
                .lock()
                .engage_profile(Box::new(DeadStickLandingProfile::new(
                    config.clone(),
                    rf,
                    &state,
                )))?;
            Ok(())
        }
        other => Err(anyhow::anyhow!(
            "Unknown --engage-profile value {:?}; expected one of: observe, idle, pattern_fly, dead_stick",
            other
        )),
    }
}

fn resolve_dt(current: f64, last: Option<f64>, fallback: f64) -> f64 {
    let Some(last) = last else { return fallback };
    let dt = current - last;
    if dt <= 1e-6 {
        return fallback;
    }
    clamp(dt, 0.02, 0.5)
}
