//! Eval-harness plumbing tests. Uses a scripted `LlmBackend` stub
//! (no real API calls) and an inline `ResolvedStart` (no apt.dat cache
//! needed) to exercise the control-loop, outcome channel, and
//! mission_complete tool wiring end-to-end without burning wall time
//! or tokens.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::Result;
use serde_json::{json, Value};
use tempfile::TempDir;

mod common;

use common::{kwhp_resolved, make_eval_config};
use xplane_pilot::config::load_default_config_bundle;
use xplane_pilot::eval_runner::{
    run_eval_with_brain, OutcomeSource,
};
use xplane_pilot::llm::brain::PilotBrain;
use xplane_pilot::llm::backend::{
    CacheSnapshot, CacheStats, LlmBackend, LlmRequest, LlmResponse, LlmUsage, Part,
};

/// Scripted backend — returns pre-built responses in order. Each entry
/// becomes one `create_response` turn. Usage counts on the scripted
/// response flow into the shared `CacheStats`, so tests can drive the
/// token-budget path.
struct StubClient {
    delay: Duration,
    scripted: Mutex<Vec<LlmResponse>>,
    call_count: Mutex<usize>,
    default: LlmResponse,
    stats: Arc<CacheStats>,
}

impl StubClient {
    fn new(scripted: Vec<LlmResponse>) -> Self {
        Self {
            delay: Duration::from_millis(1),
            scripted: Mutex::new(scripted),
            call_count: Mutex::new(0),
            default: empty_response(),
            stats: Arc::new(CacheStats::default()),
        }
    }

    fn calls(&self) -> usize {
        *self.call_count.lock().unwrap()
    }
}

impl LlmBackend for StubClient {
    fn create_response(&self, _req: &LlmRequest<'_>) -> Result<LlmResponse> {
        // Tiny pause to mimic network latency — without it, fast
        // scripted bursts run on a single thread slice and the control
        // loop never gets a chance to enforce its budgets between
        // turns. Production LLM calls take seconds, so a 1 ms sleep
        // here is still ~1000x faster than reality.
        std::thread::sleep(self.delay);
        *self.call_count.lock().unwrap() += 1;
        let mut s = self.scripted.lock().unwrap();
        let resp = if s.is_empty() {
            self.default.clone()
        } else {
            s.remove(0)
        };
        self.stats.record(&resp.usage);
        Ok(resp)
    }

    fn cache_snapshot(&self) -> CacheSnapshot {
        self.stats.snapshot()
    }

    fn cache_stats_arc(&self) -> Option<Arc<CacheStats>> {
        Some(self.stats.clone())
    }
}

fn empty_response() -> LlmResponse {
    LlmResponse {
        output: Vec::new(),
        usage: LlmUsage::default(),
        raw: Value::Null,
        thoughts: Vec::new(),
    }
}

fn tool_call(name: &str, args: Value, id: &str) -> LlmResponse {
    LlmResponse {
        output: vec![Part::ToolCall {
            id: id.to_string(),
            name: name.to_string(),
            arguments: args.to_string(),
        }],
        usage: LlmUsage::default(),
        raw: Value::Null,
        thoughts: Vec::new(),
    }
}

fn tool_call_with_usage(name: &str, args: Value, id: &str, out_tokens: u64) -> LlmResponse {
    LlmResponse {
        output: vec![Part::ToolCall {
            id: id.to_string(),
            name: name.to_string(),
            arguments: args.to_string(),
        }],
        usage: LlmUsage {
            input_tokens: 100,
            cached_tokens: 0,
            cache_creation_tokens: 0,
            output_tokens: out_tokens,
        },
        raw: Value::Null,
        thoughts: Vec::new(),
    }
}

#[test]
fn mission_complete_tool_drives_outcome_through_channel() {
    let tmp = TempDir::new().unwrap();
    let backend = Arc::new(StubClient::new(vec![tool_call(
        "mission_complete",
        json!({"success": true, "summary": "test ok"}),
        "call_mc_1",
    )]));
    let cfg = make_eval_config(&tmp, "eval-stub-success");

    let start = std::time::Instant::now();
    let result = run_eval_with_brain(
        load_default_config_bundle(),
        cfg,
        kwhp_resolved(),
        PilotBrain::Api(backend.clone() as Arc<dyn LlmBackend>),
    )
    .expect("eval should succeed");
    let wall = start.elapsed();

    assert_eq!(
        result.outcome.source,
        OutcomeSource::LlmReport,
        "outcome should come from mission_complete tool"
    );
    assert!(result.outcome.success, "stub reported success");
    assert_eq!(result.outcome.summary, "test ok");
    assert_eq!(
        result.turn_count, 1,
        "stub scripted one create_response call"
    );
    assert_eq!(
        backend.calls(),
        1,
        "backend.create_response called exactly once"
    );
    assert!(
        wall < Duration::from_secs(5),
        "test should complete in well under 5s; took {:?}",
        wall
    );
    assert!(
        result.summary_json.as_ref().is_some_and(|p| p.exists()),
        "summary JSON should be on disk"
    );
    assert!(!result.crashed, "no crash in happy path");
}

#[test]
fn turn_budget_triggers_timeout_outcome() {
    let tmp = TempDir::new().unwrap();
    // Stub always returns empty — but the conversation loop exits when
    // there are no tool calls, so we need the stub to keep emitting
    // tool calls that don't end the eval. A sequence of `get_status`
    // calls does the trick: each call round-trips a tool result and
    // prompts another model turn.
    let mut script = Vec::new();
    for i in 0..20 {
        script.push(tool_call(
            "get_status",
            json!({}),
            &format!("call_{}", i),
        ));
    }
    let backend = Arc::new(StubClient::new(script));
    let mut cfg = make_eval_config(&tmp, "eval-stub-turn-budget");
    cfg.max_turns = 3;
    cfg.max_sim_seconds = 10_000.0; // ensure sim timeout doesn't win

    let result = run_eval_with_brain(
        load_default_config_bundle(),
        cfg,
        kwhp_resolved(),
        PilotBrain::Api(backend as Arc<dyn LlmBackend>),
    )
    .expect("eval should succeed");

    assert_eq!(
        result.outcome.source,
        OutcomeSource::TimeoutTurns,
        "expected turn budget to fire first, got outcome={:?} summary={}",
        result.outcome.source, result.outcome.summary
    );
    assert!(!result.outcome.success);
    assert!(
        result.turn_count >= 3,
        "turn_count should be at least the budget; got {}",
        result.turn_count
    );
}

#[test]
fn output_token_budget_triggers_timeout() {
    let tmp = TempDir::new().unwrap();
    // 10 get_status calls each charging 2_000 output tokens → 20k
    // cumulative. With max_output_tokens=5_000 the budget fires
    // after roughly the third turn.
    let mut script = Vec::new();
    for i in 0..10 {
        script.push(tool_call_with_usage(
            "get_status",
            json!({}),
            &format!("call_{}", i),
            2_000,
        ));
    }
    let backend = Arc::new(StubClient::new(script));
    let mut cfg = make_eval_config(&tmp, "eval-stub-token-budget");
    cfg.max_turns = 100;
    cfg.max_sim_seconds = 10_000.0;
    cfg.max_output_tokens = 5_000;

    let result = run_eval_with_brain(
        load_default_config_bundle(),
        cfg,
        kwhp_resolved(),
        PilotBrain::Api(backend.clone() as Arc<dyn LlmBackend>),
    )
    .expect("eval should succeed");

    assert_eq!(
        result.outcome.source,
        OutcomeSource::TimeoutTokens,
        "expected token budget timeout, got {:?}: {}",
        result.outcome.source, result.outcome.summary
    );
    assert!(
        result.total_output_tokens >= 5_000,
        "output tokens should exceed the budget; got {}",
        result.total_output_tokens
    );
    assert!(
        result.turn_count < 10,
        "should fire before all 10 scripted turns run; got {}",
        result.turn_count
    );
}

#[test]
fn sim_budget_triggers_timeout_when_llm_idle() {
    let tmp = TempDir::new().unwrap();
    // Stub returns a single sleep(600) tool call that suppresses
    // heartbeats for 10 minutes of sim time. With max_sim_seconds=5
    // the sim-time budget fires long before heartbeats resume.
    let backend = Arc::new(StubClient::new(vec![tool_call(
        "sleep",
        json!({"suppress_idle_heartbeat_s": 600}),
        "call_sleep_1",
    )]));
    let mut cfg = make_eval_config(&tmp, "eval-stub-sim-budget");
    cfg.max_sim_seconds = 5.0;
    cfg.max_turns = 100;

    let result = run_eval_with_brain(
        load_default_config_bundle(),
        cfg,
        kwhp_resolved(),
        PilotBrain::Api(backend as Arc<dyn LlmBackend>),
    )
    .expect("eval should succeed");

    assert_eq!(
        result.outcome.source,
        OutcomeSource::TimeoutSim,
        "expected sim-time timeout, got {:?}: {}",
        result.outcome.source, result.outcome.summary
    );
    assert!(result.sim_duration_s >= 5.0);
}

#[test]
fn tool_failures_are_counted_in_eval_result() {
    // Script a mix: one bad call (unknown tool) + one good call
    // (get_status) + mission_complete. Counters should record 3 total
    // calls, 1 failure, with a breakdown per tool name.
    let tmp = TempDir::new().unwrap();
    let script = vec![
        tool_call("not_a_real_tool", json!({}), "call_bad_1"),
        tool_call("get_status", json!({}), "call_good_1"),
        tool_call(
            "mission_complete",
            json!({"success": true, "summary": "done"}),
            "call_mc_1",
        ),
    ];
    let backend = Arc::new(StubClient::new(script));
    let cfg = make_eval_config(&tmp, "eval-stub-tool-failures");

    let result = run_eval_with_brain(
        load_default_config_bundle(),
        cfg,
        kwhp_resolved(),
        PilotBrain::Api(backend as Arc<dyn LlmBackend>),
    )
    .expect("eval should succeed");

    assert_eq!(result.tool_stats.total, 3, "three tools called");
    assert_eq!(result.tool_stats.failed, 1, "one tool failed");
    let bad = result
        .tool_stats
        .per_tool
        .iter()
        .find(|(n, _)| n == "not_a_real_tool")
        .expect("bad tool recorded");
    assert_eq!(bad.1.calls, 1);
    assert_eq!(bad.1.failures, 1);
    let good = result
        .tool_stats
        .per_tool
        .iter()
        .find(|(n, _)| n == "get_status")
        .expect("good tool recorded");
    assert_eq!(good.1.calls, 1);
    assert_eq!(good.1.failures, 0);
}

fn read_replay(result: &xplane_pilot::eval_runner::EvalResult) -> Value {
    let html =
        std::fs::read_to_string(result.summary_json.as_ref().unwrap().with_extension("html"))
            .unwrap();
    assert!(html.contains("Flight review"));
    let payload = html
        .split_once("id=\"data\">")
        .unwrap()
        .1
        .split_once("</script>")
        .unwrap()
        .0;
    serde_json::from_str(payload).unwrap()
}

#[test]
fn fixed_latency_charges_one_delay_per_message_and_records_tools() {
    use xplane_pilot::eval_runner::PilotLatency;
    let tmp = TempDir::new().unwrap();
    let mut cfg = make_eval_config(&tmp, "delayed");
    cfg.latency = PilotLatency::Fixed(2.5);
    let backend = StubClient::new(vec![
        tool_call("get_status", json!({}), "status"),
        tool_call(
            "mission_complete",
            json!({"success":true,"summary":"</script><script>bad()"}),
            "done",
        ),
    ]);
    let result = run_eval_with_brain(
        load_default_config_bundle(),
        cfg,
        kwhp_resolved(),
        PilotBrain::Api(Arc::new(backend)),
    )
    .unwrap();
    let data = read_replay(&result);
    assert!((result.sim_duration_s - 2.6).abs() < 1e-6);
    assert_eq!(data[0]["latency"]["fixed"], 2.5);
    assert_eq!(data[1]["turns"].as_array().unwrap().len(), 1);
    assert_eq!(data[1]["turns"][0]["end"], result.sim_duration_s);
    let frames = data[1]["frames"].as_array().unwrap();
    assert_eq!(frames.last().unwrap()["t"], result.sim_duration_s);
    assert!(frames.windows(2).all(|w| w[0]["t"].as_f64() < w[1]["t"].as_f64()));
    assert!(data[1]["events"]
        .as_array()
        .unwrap()
        .iter()
        .any(|e| { e["kind"] == "ToolCall" && e["t"] == result.sim_duration_s }));
    assert!(data[0]["outcome"]["summary"]
        .as_str()
        .unwrap()
        .contains("</script>"));
}

#[test]
fn fixed_delay_can_outlast_the_flight_without_dispatching() {
    use xplane_pilot::eval_runner::PilotLatency;
    let tmp = TempDir::new().unwrap();
    let mut cfg = make_eval_config(&tmp, "late");
    cfg.latency = PilotLatency::Fixed(20.);
    cfg.max_sim_seconds = 1.;
    let backend = Arc::new(StubClient::new(vec![]));
    let result = run_eval_with_brain(
        load_default_config_bundle(),
        cfg,
        kwhp_resolved(),
        PilotBrain::Api(backend.clone()),
    )
    .unwrap();
    assert_eq!(result.outcome.source, OutcomeSource::TimeoutSim);
    assert_eq!(backend.calls(), 0);
}

#[test]
fn measured_latency_advances_during_a_slow_pilot_call() {
    use xplane_pilot::eval_runner::PilotLatency;
    let tmp = TempDir::new().unwrap();
    let mut cfg = make_eval_config(&tmp, "measured");
    cfg.latency = PilotLatency::Measured;
    cfg.dt = 0.02;
    let mut backend = StubClient::new(vec![tool_call(
        "mission_complete",
        json!({"success": true,"summary":"done"}),
        "done",
    )]);
    backend.delay = Duration::from_millis(130);
    let result = run_eval_with_brain(
        load_default_config_bundle(),
        cfg,
        kwhp_resolved(),
        PilotBrain::Api(Arc::new(backend)),
    )
    .unwrap();
    assert_eq!(result.outcome.source, OutcomeSource::LlmReport);
    assert!(
        result.sim_duration_s >= 0.06 && result.sim_duration_s <= result.wall_duration_s + 0.02
    );
    let data = read_replay(&result);
    assert!(data[1]["turns"][0]["wall"].as_f64().unwrap() >= 0.12);
}

#[test]
fn engine_out_is_physical_even_before_the_pilot_responds() {
    let tmp = TempDir::new().unwrap();
    let mut cfg = make_eval_config(&tmp, "engine-out");
    let mut scenario: xplane_pilot::eval_scenario::Scenario =
        serde_yaml_ng::from_str(include_str!("../evals/deadstick/DS1-short-final.yaml")).unwrap();
    scenario.checks.clear();
    cfg.scenario = Some(scenario);
    cfg.max_sim_seconds = 4.;
    let backend = StubClient::new(vec![
        tool_call("get_status", json!({}), "status"),
        tool_call("sleep", json!({}), "sleep"),
    ]);
    let result = run_eval_with_brain(
        load_default_config_bundle(),
        cfg,
        kwhp_resolved(),
        PilotBrain::Api(Arc::new(backend)),
    )
    .unwrap();
    let data = read_replay(&result);
    assert!(data[1]["events"]
        .as_array()
        .unwrap()
        .iter()
        .any(|e| { e["text"].as_str().unwrap().contains("\"engine_rpm\":0") }));
    let frames = data[1]["frames"].as_array().unwrap();
    assert!(frames.iter().all(|f| f["power"] == 0.0));
    let initial = &data[1]["plans"][frames[0]["plan"].as_u64().unwrap() as usize];
    assert_eq!(initial["capabilities"]["power"], false);
    assert_eq!(initial["profiles"], json!(["emergency_glide"]));
    assert!(frames.last().unwrap()["ias"].as_f64().unwrap() < 74.);
}
