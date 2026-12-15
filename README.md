# An LLM Flies X-Plane

An LLM Flies X-Plane is an LLM-driven pilot for X-Plane 12 that handles radio
work, taxi and pattern decisions, and high-level mission intent while a
deterministic flight-control stack flies the airplane.

![The AI Pilot Console just after landing at Whiteman (KWHP), with the radio exchange on the left and the action log on the right](docs/screenshots/tui-console.png)

*The pilot console just after a closed-traffic circuit at Whiteman (KWHP).
The radio pane shows the pilot catching a callsign mix-up before it accepts
the takeoff clearance.*

<p>
  <img src="docs/screenshots/tui-view-pattern.png" width="49%" alt="Spatial view on downwind: a heading-up radar scope showing the pattern legs and the runway">
  <img src="docs/screenshots/tui-view-approach.png" width="49%" alt="Spatial view on short final: a glidepath tunnel with lock brackets on the aim point and a side profile of the descent">
</p>

*Ctrl-V adds a spatial view that follows the phase of flight: a radar scope
of the pattern on downwind (left), and a glidepath tunnel on final (right).*

## Concept

The model never writes elevator, aileron, rudder, or throttle directly. A 10 Hz
deterministic control loop writes only the engaged control axes. The LLM reads
operator and ATC messages, reasons about the current situation, and in the air
flies by writing *plans*: a few lines of Python in a pilot and controller
vocabulary (`fly(code)`), such as "extend downwind, turn base at the 118,
remain at or below 1800 until north of the field". A deterministic executor
flies the plan, sequencing its steps and turning when its conditions are met.
On the ground, tools engage taxi, line-up and parking profiles.

Guidance profiles own flight-control axes and are merged into a single command
set every tick. The plan profile owns all three axes in the air and flies the
traffic pattern through the same pattern machinery for takeoffs, go-arounds
and landings; `engage_taxi` and `engage_line_up` use deterministic ground
controllers to drive the airplane across the airport surface and onto the
runway centerline.

The live backend talks to X-Plane through the built-in web API and uses
X-Plane's own data files as the source of truth. That data is parsed into
DuckDB-backed parquet views for airports, runways, comms, taxiways, parking
spots, and airspaces, so the LLM can query real airport geometry instead of
guessing runway numbers, frequencies, or taxi routes.

## Supervised flight in the simulator

The agent can inspect the aircraft, assess a proposed maneuver, submit a
change and follow progress through status and events. A small supervisor
inside `PilotCore` checks each plan against the current aircraft capabilities,
pending obligations and authority revision. It has no background worker or
second flight plan. Accepted profiles keep executing if the conversation
stops. The simulator remains the only supported environment.

- Run `cargo run --example observe` to read 30 samples from an already loaded
  X-Plane flight without starting a model or sending controls.
  `--backend xplane --engage-profile observe` runs the agent with read-only
  aircraft capabilities. The default `idle` leaves axes unwritten until
  engagement. Disengaging all profiles also stops flight-control writes.
- **F12** in the live TUI revokes control for the session. The loop requests
  release of simulator overrides before model shutdown and replay export.
  This is a software control. It cannot guarantee that a disconnected
  simulator receives the request. A stalled clock or link for over two
  wall seconds while engaged also ends the session, including during a pause.
- `get_status` includes `supervision`, the accepted plan, recent events,
  mission goal and the agent's clearance note. Check the revision,
  capabilities, pending decisions and intervention reason after a restart
  or stale proposal. Print-only queries and previews leave authority unchanged.
  Heading and track use true degrees. Height over the reference field and
  local radio altitude are different observations.
- A simulated clearance note grants no permission. Confirm a pending ATC gate
  from the TUI with `/grant base` or use a scenario message with `grant: base`
  as in [A1](evals/plan/A1-extend-downwind-call-base.yaml). The agent may then
  submit `release("base")`. A grant belongs to one revision, expires after
  30 simulated seconds and is consumed on use. An unresolved named gate
  requests operator intervention after 180 simulated seconds. The simulator
  timeout is a research parameter, independent of the aircraft's actual range.
- Live departures through `fly` need a separate operator confirmation such
  as `/grant takeoff:KVNY:16R`. To confirm one runway crossing on an
  installed taxi route use `/grant cross:16R` followed by the agent's
  `cross_runway` call. Each subsequent crossing needs a new confirmation,
  even on the same runway. Leaving the runway under the aircraft at the
  start of a taxi clears only that initial encounter. These are delegation checks. There is no automated
  verification of what a controller said or complete enforcement of ATC rules.
- In the simulated C172 with full guidance engaged in flight, loss of combustion
  or nonpositive RPM for 0.5 simulated seconds invalidates powered plans and engages
  `emergency_glide`. The agent has a 15-second decision reminder. The glide
  continues without a site if no response arrives. This fallback requires
  all three axes to be engaged. With partial authority the harness releases
  control and requests operator intervention. A runway engagement
  requires a bounded still-air trajectory forecast. The same profile flies
  the forecast and actual maneuver, so both can share modeling errors.
  Wind, terrain, and obstacle clearance remain outside the forecast.

The [supervisor tests](tests/test_supervisor.rs) cover an absent agent,
operator takeover, stale changes, limited aircraft capabilities, delivery
failure, single-use permissions and runway reference changes. The tests
exercise software behavior only. The monitor and fallback share the same
process, sensors, clock and control software. There is no independent
hardware protection or airworthiness assurance.

## Model evals

Three trials per model on a single scenario — cold start at KWHP "FBO
Parking", prompt: *"Take off, do a lap in the pattern, land, then park."*
The deterministic backend (no X-Plane) drives the airplane; only the LLM
varies. Cost is per-run, computed from each provider's published
input / cache-read / cache-write / output prices.

"Avg dist" is the great-circle distance from the aircraft's final
position to the FBO Parking spot (the spawn point), averaged across the
three trials — the practical "did the airplane end up where it was
supposed to?" metric. A trial that ended within roughly a wingspan of the
spot reads as ~3 ft.

| Model                 | Success | Avg turns | Avg cost | Avg dist |
| --------------------- | ------- | --------- | -------- | --------:|
| Claude Opus 4.6       | 3 / 3   | 32.7      | $0.604   |   105 ft |
| Claude Haiku 4.5      | 2 / 3   | 28.0      | $0.097   | 75,912 ft\* |
| GPT-5.4               | 0 / 3   |  9.3      | $0.064   |   127 ft |
| GPT-5.4 mini          | 2 / 3   | 33.7      | $0.067   |   201 ft |
| Gemini 3.1 Pro        | 1 / 3   | 29.3      | $0.357   |   634 ft |
| Gemini 3.1 Flash Lite | 2 / 3   | 27.0      | $0.032   |   104 ft |

\* Haiku's average is blown by a single timeout where the aircraft drifted
~43 mi off-airport before the sim-time budget ran out; the other two
trials parked within 3 ft. Two of GPT-5.4's three runs ended at exactly
0 ft because the model bailed before the sim ever ticked — the airplane
spawned at the spot and never moved.

Opus 4.6 was the only clean sweep, at ~10× the cost of Haiku/Mini and ~20×
Flash Lite. Three trials is a small sample — treat the success and
distance columns as rough signal, not a ranking.

These results predate several changes to the deterministic backend:
ground physics (kinematic nose-wheel steering, tire grip limits, rolling
and breakaway friction, a parking brake that holds), descent physics
recalibrated to X-Plane's measured glide (idle descents and power-off
glides were too steep), approach fixes that put touchdowns near the aim
point instead of thousands of feet long, and the post-landing
`landing_rollout` / `plan_arrival` changes. New runs aren't directly
comparable to this table.

The offline sim has no ATC, so a model that waits for a clearance at a
towered field waits forever. Pass `--sim-atc` to the `eval` binary to have
a simulated controller (Claude Haiku 5.5 via Claude Code by default;
`--sim-atc-model` to change it) answer the pilot's radio calls. The sim
runs at real time while a call waits for its answer, and the default turn
budget rises from 100 to 120 to cover the readbacks.

### Pilot latency and flight review

The offline `eval` binary accepts `--latency` for both scripted scenarios and
free-form missions. Flight runs as fast as possible between pilot messages,
except while waiting for simulated ATC.

| Value | What happens while the pilot works |
| --- | --- |
| `paused` (default) | The aircraft waits for the pilot. Use this to isolate planning and guidance. |
| `measured` | The aircraft flies at 1× wall time while messages wait or the pilot processes them, including provider startup and tool calls. |
| A number, e.g. `12` | After the worker receives each message, advance that many simulated seconds, rounded up to a whole tick, then pause for the response. All the tools in that response share one delay. |

Run a single flight or compare all seven engine-out scenarios with Claude Code.

```bash
cargo run --release --bin eval -- --scenario evals/deadstick/DS5-downwind.yaml \
  --pilot-llm-provider claude-code --pilot-llm-model claude-opus-5-5 --latency measured
uv run scripts/eval/run_plan_scenarios.py --suite deadstick --provider claude-code \
  --model claude-opus-5-5 --latency 12 -j 2
```

Open the generated `.html` file directly in a browser. Scrub the altitude
and airspeed chart, select a radio or tool event, or use **Follow** for a
closer look at the aircraft. Amber bands mark pilot message processing.
The JSON summary's `pilot_turns` records start and end in simulation seconds
and duration in wall seconds per incoming message, including heartbeats.
A message may involve several model calls. The chart and log use simulation
time, so multiple actions can share a timestamp. The replay embeds the log
and flight data locally. Review the contents before sharing.

Use `engine_out_at_s: 15` to fail the engine during a flight, as in
[DS7](evals/deadstick/DS7-power-loss.yaml). Alternatively,
`engine_out: true` starts the airplane airborne with zero RPM and keeps
thrust at zero. The supervisor engages `emergency_glide` before the
pilot receives the briefing, even if the sim is paused. The first status
and replay frame both show the power loss. The sim has flat terrain.
Completion below 3 kt can occur off the runway, so check the touchdown
position and rollout. The `landed` check uses a window from 50 ft before
the landing threshold to one third of runway length beyond it, within
50 ft of the centerline. A long landing on pavement can fail that check.

## Getting the binary

### Download a prebuilt binary

The pilot runs as a standalone executable — no Rust toolchain required. Grab the
latest release from [GitHub
Releases](https://github.com/wiseman/an-llm-flies-x-plane-rs/releases/latest),
extract the archive, and run `./sim-pilot` (or `sim-pilot.exe` on Windows).

### Building from source

Requires a recent stable Rust toolchain. Always build with `--release` — the
live backend is much less bursty when optimized, and the offline simulator runs
far faster.

```bash
cargo build --release
cargo test  --release        # ~450 tests, runs in ~4 seconds
```

## Running

### Live X-Plane

By default the executable connects to a running X-Plane 12 and needs an API key
for one of the supported LLM model providers in a `.env` file — `OPENAI_API_KEY`
for OpenAI, `ANTHROPIC_API_KEY` for Claude, or `GEMINI_API_KEY` for Gemini.
Or skip the key and fly with Claude Code on your Claude subscription (below).
`DEEPGRAM_API_KEY` is optional, but if you add it then you get voice
transcription.

```bash
cargo run --release --                                      # default: --backend xplane, interactive TUI, OpenAI
cargo run --release -- \
  --pilot-llm-model gpt-5.4-mini-2026-03-17

# Claude (Anthropic)
cargo run --release -- --pilot-llm-provider anthropic
cargo run --release -- --pilot-llm-provider anthropic \
  --pilot-llm-model claude-opus-4-7

# Gemini
cargo run --release -- --pilot-llm-provider gemini
cargo run --release -- --pilot-llm-provider gemini \
  --pilot-llm-model gemini-2.5-pro

# Claude Code on your subscription (no API key; needs `claude` installed and logged in)
cargo run --release -- --pilot-llm-provider claude-code                  # model: opus
cargo run --release -- --pilot-llm-provider claude-code --pilot-llm-model claude-opus-5-5
```

`--pilot-llm-reasoning-effort low|medium|high` maps to each provider's native
knob: `reasoning.effort` on OpenAI, `thinking.budget_tokens` on Anthropic,
`thinkingConfig.thinkingBudget` on Gemini, `--effort` on Claude Code.

With `claude-code`, sim-pilot runs one headless `claude -p` process for the
session and serves the pilot tools to it over a local MCP server. Claude Code
runs the tool loop itself. Your own Claude Code settings, hooks, plugins and
CLAUDE.md files are kept out of the pilot's context, and its built-in tools
are turned off. Each response takes a little longer than a direct API call,
and live X-Plane keeps flying while it thinks. Token counts in the log come
from Claude Code; the `equiv_cost` it reports is what the same usage would
cost on the API, not what your subscription is charged.

### Offline simulator testing (no X-Plane, no LLM)

Runs a deterministic pattern mission against a point-mass dynamics model. No LLM
of any flavor is invoked — the flight-control stack runs standalone. Nothing to
configure beyond the flag.

```bash
cargo run --release -- --backend simple                     # zero-wind pattern → landing
cargo run --release -- --backend simple --crosswind-kt 10   # 10 kt crosswind
cargo run --release -- --backend simple \
                       --log-csv out/flight.csv \
                       --plots-dir out/plots                # CSV trace + SVG plots
```

Common flags:

| Flag                                                          | Effect                                                                                                                                                                                                                                                                               |
| ------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `--headless`                                                  | Skip the TUI; log to stdout and read startup messages from `--atc-message` / `--operator-message` (both repeatable, sent in command-line order). Default is the interactive TUI.                                                                                                      |
| `--apt-dat-path <path>`                                       | Override the autodetected X-Plane 12 `apt.dat`. Caches to `~/.cache/sim_pilot/apt-<hash>/`.                                                                                                                                                                                          |
| `--airspace-txt-path <path>`                                  | Override the autodetected X-Plane 12 `airspace.txt`. Enables the heartbeat `airspace` awareness field.                                                                                                                                                                               |
| `--heartbeat-interval <s>`                                    | Idle cadence for the LLM heartbeat pump (default 30 s). The pump also wakes on phase/profile events.                                                                                                                                                                                 |
| `--no-heartbeat`, `--no-voice`, `--no-track`, `--no-log-file` | Disable individual subsystems.                                                                                                                                                                                                                                                       |
| `--engage-profile pattern_fly`                                | Start with `pattern_fly` already engaged instead of leaving axes idle.                                                                                                                                                                                                                      |
| `--pilot-mode normal\|realistic`                              | Pick the pilot persona at startup. `normal` (default) is the base prompt; `realistic` layers on real-world ATC phraseology, mandatory readbacks, stabilized-approach criteria, and procedural discipline. The mode can also be switched at runtime from the TUI with `/mode <name>`. |

### TUI

The interactive TUI is the AI Pilot Console — pinned chrome on top and bottom,
a flexing dialog area in the middle:

- **Header** — title, current phase, sim-time clock, model + aircraft labels, prompt-cache stats (input/output tokens, cache hit %, request count).
- **MISSION INTENT** — the pilot's declared top-level goal (set via the `set_goal` tool).
- **AUTHORITY** — clearances and authority gates: who/what is in control of which axis.
- **NAV** — position, altitude, speed, heading, flap/gear, throttle, control surfaces.
- **ENERGY · RISK** — energy state and live risk indicators.
- **RADIO** — radio transmissions only, labeled with the frequency they went out on.
- **LLM / ACTION LOG** — the conversation (operator, ATC, LLM replies), the plan code the pilot flies and the plan it builds, the plan's events and phase changes, one line per action, and errors. Compact by default; Ctrl-T shows everything (every tool call, queries, sleeps, token counts, heartbeats). Scrollable.
- **INPUT** — type instructions to the LLM pilot, or act as ATC. emacs/bash-style keybindings; long lines wrap onto additional visual rows.
- **Footer** — status badges (alerts, etc.).

On terminals narrower than 100 columns the radio and action-log split stacks
vertically (radio on top at 1/4 height, log below) instead of side by side, so
ATC stays visible without crowding the assistant text.

**Spatial view (TARGETING).** Ctrl-V (or `/view`) toggles an animated,
targeting-computer-style picture of what the aircraft is doing. It is off by
default. When on, it takes the left half of the dialog area on terminals at
least 120 columns wide, or the top 55% on narrower ones, and the radio and log
keep the rest. The view picks itself from the flight phase:

- **APPROACH** (final, roundout, flare): a perspective tunnel down the
  glidepath, with gates that stream toward you as range closes. Lock brackets
  on the aim point tighten and turn magenta (`TGT LOCK`) when glidepath and
  centerline errors are small. They drift and blink red (`NO LOCK`) when the
  errors are large. A side-profile strip shows the 3° path, the roundout and
  flare heights, the runway and your recent altitude trail.
- **PATTERN**: a heading-up radar scope with a sweeping beam. It shows the
  pattern legs, with chevrons marching along the active leg, and brackets on
  the runway.
- **RUNWAY** (takeoff roll, rollout, runway exit): a runway-up plan view with
  distance-remaining markers. It also shows the selected exit, with a bracket
  on its clear-of-runway point.
- **TAXI** (taxi, line-up, park): a heading-up scope with the taxi route,
  taxiway names, the nearby runway, and the hold-short line or parking spot,
  bracketed until reached.
- **SCOPE** (enroute, idle): a heading-up radar scope with heading and track
  bugs, the active runway as a contact (or an edge arrow if it is out of
  range), and any target waypoint.

Colour carries meaning: green for your aircraft and its trail, cyan for
guidance, blue for context and scan, magenta for lock-on and designated
targets, amber for caution, and red for warnings. `NO_COLOR` switches the view
to plain monochrome. `/view on|off|auto` sets the view state, and
`/view approach|pattern|runway|taxi|scope` pins one view until you send
`/view auto`.

Keys:

| Key               | Action                                                                                                     |
| ----------------- | ---------------------------------------------------------------------------------------------------------- |
| Enter             | Send the typed line. Prefix with `[atc]` (or the `atc:` colon form) to inject as ATC; default is operator. |
| Hold Space        | Push-to-talk as operator. Releasing finalizes the transcription.                                           |
| Hold Tab          | Push-to-talk as ATC (auto-prefixed `[atc]`).                                                               |
| Ctrl-T            | Toggle log-pane detail (compact, the default, vs full).                                                    |
| Ctrl-V            | Toggle the spatial TARGETING view (see above). `/view` does the same and can pin a specific view.          |
| PgUp / PgDn / End | Scroll the log pane. Home view auto-pins to the tail.                                                      |

The input pane shows a steady (non-blinking) block cursor when idle. During PTT
the cursor is replaced by an animated audio-level glyph, and a live dimmed
transcription preview streams alongside the text you've typed.

Push-to-talk transcription requires the `DEEPGRAM_API_KEY` environment variable
be set. Disable with `--no-voice` or by omitting the key.

### Outputs

Every live run produces five timestamped artifacts in `output/`, sharing one
stem (`sim_pilot-YYYYMMDD-HHMMSS`):

| File   | When written                                        | Contents                                                                                                                                                                |
| ------ | --------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `.log` | Streamed live                                       | Full transcript (operator, ATC, LLM, radio, heartbeats, tool dispatch, system).                                                                                         |
| `.csv` | Streamed live at 1 Hz, flushed per row (crash-safe) | Per-second fixes: wall time, t_sim, lat, lon, alt MSL/AGL, heading, track, IAS, GS, VS, phase, on-ground.                                                               |
| `.html` | Written on clean shutdown | Self-contained flight review with ground track, flight instruments, guidance, radio, tool calls and pilot latency. |
| `.kml` | Written on clean shutdown                           | Google-Earth `gx:Track` with absolute MSL altitudes — drag into Earth for 3D replay.                                                                                    |
| `.txt` | Overwritten on every LLM API round                  | Latest pilot-LLM request + response JSON (in the selected provider's native shape) — useful for inspecting tool calls, reasoning, and prompt-cache stats between turns. |

## Tool Catalog

### State And Profile Control

| Tool                   | What it does                                                                                         |
| ---------------------- | ---------------------------------------------------------------------------------------------------- |
| `get_status`           | Returns a JSON snapshot of aircraft state, phase, active profiles, and live position when available. |
| `sleep`                | Ends the current LLM turn while the deterministic pilot keeps flying the active profiles.            |
| `set_goal`             | Declares the pilot's top-level mission goal; surfaces verbatim on the Mission Intent pane.            |
| `fly`                  | Flies (or previews) a plan written in the pilot vocabulary: headings, turns, roads and landmarks, the traffic pattern and its turn triggers, altitude limits, reports, traffic to follow. |
| `disengage_profile`    | Removes a named profile and lets uncovered axes fall back to idle profiles.                          |
| `list_profiles`        | Lists the currently active profile names.                                                            |

### Takeoff, Pattern, And Landing

| Tool                    | What it does                                                                                                                                      |
| ----------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------- |
| `takeoff_checklist`     | Reports takeoff readiness, including parking brake, flaps, and other live-state checks.                                                           |
| `list_runway_exits`     | Lists candidate exit taxiways for a landing runway with their stationing from the threshold.                                                       |
| `choose_runway_exit`    | Records a preferred runway-exit taxiway; the rollout slows to turnoff speed at that exit and hands off the aircraft stopped clear of the runway.  |
| `plan_arrival`          | Before touchdown: picks the exit and pre-plans the taxi to a parking spot, so the landing rolls out, exits, and parks with no further calls.      |

### Ground, Radio, And Airport Data

| Tool                 | What it does                                                                                                                    |
| -------------------- | ------------------------------------------------------------------------------------------------------------------------------- |
| `tune_radio`         | Tunes `com1` or `com2` to a frequency in MHz.                                                                                   |
| `broadcast_on_radio` | Sends an actual radio transmission; plain text alone does not transmit to ATC.                                                  |
| `set_parking_brake`  | Engages or releases the parking brake.                                                                                          |
| `set_flaps`          | Sets flap handle position to `0`, `10`, `20`, or `30` degrees.                                                                  |
| `engage_line_up`     | Crosses the hold short, enters the runway, aligns to runway heading, and stops in line-up position.                             |
| `engage_taxi`        | Plans and then flies a taxi route to a runway hold-short point with deterministic ground steering.                              |
| `plan_taxi_route`    | Plans a taxi route only, including legs, taxiway sequence, distance, and runway conflict zones.                                 |
| `engage_park`        | Taxis to a named parking spot and stops with the nose on the spot's painted heading.                                            |
| `plan_park_route`    | Plan-only variant of `engage_park` — previews the taxi route to the parking spot without engaging.                              |
| `sql_query`          | Runs read-only SQL against the apt.dat-derived DuckDB views for airports, runways, comms, taxi network, parking spots, and optional airspaces. |
