# Flight review and experiments

[Project overview](../README.md) · [Operator guide](operator-guide.md) · [Sample replay](replays/DS6-high-entry.html)

A flight can end with the airplane stopped and still miss the assigned
runway. The replay lets you compare what the pilot asked for, what the
harness accepted, and where the aircraft actually went.

## Read a replay

Download [the Van Nuys engine-out replay](replays/DS6-high-entry.html)
and open the HTML file in a browser. On GitHub, select **Download raw file**.
The file works offline. No server, simulator, or model account is required.

1. Select **Tools** in the event log. Click the first landing preview and
   its error at 00:03. The model tried a left pattern for runway 34L.
2. Compare the right pattern at 00:06 with the commitment at 00:08.
   The harness ran the forecast again from the newer aircraft position.
3. Switch to **Highlights** and select **Touchdown** at 03:13.6.
   The ground track, instruments, and active guidance follow the selection.
4. Drag across the altitude and airspeed chart. **Follow** centers the
   aircraft. Amber bands show when the model was busy.

This recording comes from an earlier run of [DS6](../evals/deadstick/DS6-high-entry.yaml)
using measured pilot latency. It preserves the recorded telemetry and
selected events. System messages, heartbeats, and bulky status and airport
query results are omitted. In this recording the supervisor recognized
the initial failure on the first few ticks. Current engine-out starts
engage emergency glide before the pilot gets the briefing.

### Where files go

Live flights use a common `output/sim_pilot-YYYYMMDD-HHMMSS` stem by
default. Offline model flights get their own `output/eval-…/` directory.
The `eval` binary prints the paths when it finishes.

| File | Use |
| --- | --- |
| `.html` | Interactive replay saved at shutdown. The flight data and event log are embedded. |
| `.log` | Transcript streamed during the flight, including operator messages, radio, plan changes, and tools. |
| `.csv` | Position, altitude, speed, heading, ground track, and phase. Live tracking records one fix per second. |
| `.kml` | Track with altitude for Google Earth, written at shutdown. |
| `.txt` | Latest request and response for direct API backends, overwritten each round. |
| `.json` | Offline summary with outcome, scenario checks, tool counts, and `pilot_turns`. |

For live runs, `--no-track` disables the CSV, KML, and replay.
Use `--log-file` to choose a transcript path or `--no-log-file` to disable
the log. **Inspect files before sharing.** Replays and transcripts can
contain your messages and tool results.

## Fly a scripted scenario

The offline `eval` binary uses a model, the pilot tools, and a simplified
aircraft model. It needs [provider credentials, Python, and airport data](operator-guide.md#model-providers).
X-Plane can stay closed. Use `--apt-dat-path` if autodetection fails.

```bash
cargo run --release --bin eval -- \
  --scenario evals/deadstick/DS6-high-entry.yaml \
  --pilot-llm-provider claude-code --pilot-llm-model claude-opus-5-5 \
  --latency measured
```

Explore the [ATC and navigation scenarios](../evals/plan) or the
[seven engine-out scenarios](../evals/deadstick). To fly the full
engine-out set with two concurrent sessions and a fixed delay, run

```bash
uv run scripts/eval/run_plan_scenarios.py --suite deadstick \
  --provider claude-code --model claude-opus-5-5 --latency 12 -j 2
```

### What happens while the model thinks?

| `--latency` | Simulation behavior |
| --- | --- |
| `paused` (default) | The aircraft waits while the model works. Useful for isolating planning and guidance. |
| `measured` | The aircraft flies at wall-clock speed while messages wait or the pilot works, including provider startup and tool calls. |
| Seconds, e.g. `12` | Advance by that many simulated seconds after receiving each message, rounded up to a whole tick. Then pause for the response. All tool calls in that response share one delay. |

Between messages the simulator runs as fast as it can, except while
waiting for simulated ATC. The summary's `pilot_turns` records start and
end times in simulated seconds and duration in wall seconds for every
incoming message, including heartbeats. One message can trigger several
model calls.

### Try a different mission

Give the pilot a starting spot and a goal instead of a scenario file.

```bash
cargo run --release --bin eval -- \
  --airport KWHP --parking "FBO Parking" \
  --initial-prompt "Take off, fly one lap in the pattern, land, then park." \
  --pilot-llm-provider claude-code --sim-atc
```

Without scripted messages or `--sim-atc`, nobody answers radio calls.
With `--sim-atc`, a separate Claude Code session plays the controllers.
Use `--sim-atc-model` to override the [default](../src/llm/sim_atc.rs).
The simulation runs at wall-clock speed while the controller composes a
reply. The default turn budget rises from 100 to 120. A radio reply alone
cannot grant a runway crossing or release a named ATC decision. For those
experiments, use a scenario with a matching `grant`, as in
[A1](../evals/plan/A1-extend-downwind-call-base.yaml).

### Interpret an engine-out flight

Use `engine_out: true` for a known failure at airborne handover. Use
`engine_out_at_s: 15` for a failure during the flight, as in
[DS7](../evals/deadstick/DS7-power-loss.yaml). Pick one setting per flight.

With all three axes engaged in flight, a loss of combustion or nonpositive
RPM lasting 0.5 simulated seconds invalidates powered plans. The supervisor
engages `emergency_glide` while the model assesses landing options. A
reminder fires after 15 simulated seconds. The glide continues if the model
has yet to select a site. With partial control, the harness releases
authority and requests intervention.

The pilot can preview a runway and pattern side before committing.
The forecast uses still air, flat terrain, and the same landing guidance
as the maneuver. It cannot establish obstacle clearance. Powered and
engine-out approaches share the [flare controller](../src/guidance/flare_profile.rs)
and [rollout](../src/core/landing_rollout.rs).

Read each scenario check in the summary. Stopping below 3 kt can end a
flight off the runway. The `landed` check requires touchdown within 50 ft
of the centerline and between 50 ft before the landing threshold and one
third of the runway length beyond it. A long landing on pavement can fail.

## Test the controllers without a model

```bash
cargo run --release -- --backend simple --crosswind-kt 10 \
  --log-csv output/flight.csv --plots-dir output/plots
cargo test --test test_plan_profile a1_open_downwind_waits_for_the_call
cargo test --test test_supervisor
```

The first command writes a CSV trace and SVG plots using only the local
dynamics model. The tests exercise the plan vocabulary and supervision,
including stale changes and authority limits. They need Python for plans.
Run `cargo test` for the full suite.

## Historical model trials

An early experiment gave each model three attempts at the same offline
mission from FBO Parking at Whiteman. The prompt was “Take off, do a lap
in the pattern, land, then park.”

| Model | Success | Avg turns | Avg cost | Avg distance to parking |
| --- | ---: | ---: | ---: | ---: |
| Claude Opus 4.6 | 3 / 3 | 32.7 | $0.604 | 105 ft |
| Claude Haiku 4.5 | 2 / 3 | 28.0 | $0.097 | 75,912 ft |
| GPT-5.4 | 0 / 3 | 9.3 | $0.064 | 127 ft |
| GPT-5.4 mini | 2 / 3 | 33.7 | $0.067 | 201 ft |
| Gemini 3.1 Pro | 1 / 3 | 29.3 | $0.357 | 634 ft |
| Gemini 3.1 Flash Lite | 2 / 3 | 27.0 | $0.032 | 104 ft |

Cost estimates used the provider's input, output, and cache prices at the
time. Distance is the average great-circle distance from the final position
to the starting spot. One Haiku flight timed out about 43 miles away. The
other two parked within 3 ft. Two GPT-5.4 flights ended at zero distance
because the model stopped before the airplane moved.

These three-trial samples predate changes to ground physics, glide modeling,
approach guidance, runway exits, and parking. New flights aren't directly
comparable.
