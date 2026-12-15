# Flying with the pilot console

[Project overview](../README.md) · [Flight review](flight-review.md) · [Pilot tools](#pilot-tools)

The console connects to a flight already loaded in X-Plane 12. Use the
[C172 configuration](../config/aircraft_c172.yaml) and start somewhere
you recognize. The default setup assumes the simulator runs on the same
machine and listens on port 8086. Use `--xplane-host` and `--xplane-port`
to change the connection.

From a source checkout, you can check the connection before starting a
model. The [observe example](../examples/observe.rs) reads 30 samples and
verifies that the controller produces no simulator writes.

```bash
cargo run --release --example observe
```

## Model providers

Choose a provider with `--pilot-llm-provider`. For a direct API connection,
put the corresponding key in your environment or in a local `.env` file in
the working directory. Keep that file private.

| Provider | What to configure |
| --- | --- |
| `claude-code` | Install the `claude` CLI and sign in with a Claude subscription. |
| `anthropic` | `ANTHROPIC_API_KEY` |
| `openai` (default) | `OPENAI_API_KEY` |
| `gemini` | `GEMINI_API_KEY` |

```bash
cargo run --release -- --pilot-llm-provider claude-code --pilot-llm-model claude-opus-5-5
cargo run --release -- --pilot-llm-provider anthropic
cargo run --release -- --pilot-llm-provider openai
cargo run --release -- --pilot-llm-provider gemini
```

Each command starts a separate session. Omit `--pilot-llm-model` to use
the [provider default](../src/llm/backend.rs). The optional
`--pilot-llm-reasoning-effort` accepts `low`, `medium`, or `high`.

The [Claude Code adapter](../src/llm/claude_code.rs) launches a headless
`claude -p` session with built-in tools disabled and supplies the pilot
tools through a local MCP server. It removes inherited
`ANTHROPIC_API_KEY`, `ANTHROPIC_AUTH_TOKEN`, and `CLAUDE_CODE_USE_BEDROCK`
from the child environment. Look for `auth=none` in the session log to
check that the CLI reported no API key source. The logged `equiv_cost`
estimates API usage at equivalent rates. It does not report a subscription
charge.

### Airport data and Python

The harness looks for X-Plane's `Global Scenery/Global Airports/Earth nav data/apt.dat`.
If the console can't find it, pass `--apt-dat-path "/path/to/apt.dat"`.
Airport queries and taxi planning depend on this file. The first run
builds a DuckDB-readable Parquet cache under `~/.cache/sim_pilot/apt-<hash>/`.
Use `--airspace-txt-path` for a nonstandard `airspace.txt` location.

The names controllers use for local roads and landmarks come from
[regional place lists](../config/places). Coverage includes the San
Fernando Valley and Santa Monica. A plan can use `latlon(lat, lon)`
elsewhere.

The [plan runner](../src/plan/python.rs) starts a local CPython subprocess
for each `fly` call. It uses `python3` on your path or the executable named
by `SIM_PILOT_PYTHON`. The vocabulary ships in the binary. The runner
limits built-ins, imports, and file access but does **not** provide a
security sandbox. Treat model-generated plans as code running on your machine.

## Who has control?

**F12 revokes the pilot's authority for the session.** The harness requests
release of simulator overrides before shutting down the model and exporting
the replay. Check X-Plane directly if the link drops. A disconnected
simulator may never receive the request. A stalled link or simulation clock
for over two wall seconds while engaged also triggers takeover. This includes
pausing X-Plane.

The normal startup mode is `idle`. The harness leaves unassigned axes alone,
so an airborne airplane can drift. To run the model with read-only aircraft
access, start with `--engage-profile observe`. The other startup options,
`pattern_fly` and `dead_stick`, engage guidance immediately. The latter
requires an airborne start.

### Confirming a clearance

An ATC message tells the model what the controller said. A readback goes
to the simulated radio. A clearance note records what the model understood.
The supervisor requires a separate confirmation for the actions below.

| Situation | Operator input | What the pilot can do next |
| --- | --- | --- |
| Lined up for a live departure from Van Nuys 16R | `/grant takeoff:KVNY:16R` | Submit a takeoff or closed-traffic plan with `fly`. |
| The installed taxi route crosses 16R | `/grant cross:16R` | Call `cross_runway` for one crossing. Taxiing along the runway needs its own route clearance. |
| The plan is waiting for Tower to call base | `/grant base` | Submit `release("base")` through `fly`. |

Use the exact airport, runway, or pending name shown in the console. Grant
permission after the route is installed or line-up is complete. Each grant
applies to the current revision, lasts up to 30 simulated seconds, and is
consumed on use. A later crossing of the same runway needs a fresh grant.
The exception for leaving a runway at the start of a taxi applies only to
that initial encounter.

A named ATC decision left pending for 180 simulated seconds causes the
supervisor to release control and request intervention. Only the operator
or a scripted scenario can confirm a pending decision. The harness cannot
verify a spoken clearance or enforce every ATC rule.

### What the pilot can see

The console shows the mission, current plan, authority, navigation, energy,
risk, radio traffic, and action log. The pilot gets a fresh observation on
a heartbeat. Changes to phases and profiles wake it immediately. The idle
interval defaults to 30 seconds and can be changed with
`--heartbeat-interval` or disabled along with event heartbeats using
`--no-heartbeat`.

The model can call `get_status` after an interruption or rejected change.
Its `supervision` field reports capabilities, revision, pending decisions,
deadlines, and the reason for intervention. Headings and tracks use true
degrees. `alt_agl_ft` uses the reference field elevation, while
`radio_alt_ft` reports local height when available.

## Console controls

| Input | Action |
| --- | --- |
| Enter | Send a message as the operator. Use `[atc]` or `atc:` at the start to speak as the controller. |
| Hold Space / Hold Tab | Speak as the operator / controller. Release to finish transcription. |
| F2 / F3 / F4 / F5 | Ask the pilot to extend the current leg, turn base, go around, or abort and hold position. These are messages to the model. |
| **F12** | Revoke authority directly, without waiting for a model response. |
| Ctrl-T | Toggle the full log, including tool calls, queries, sleeps, usage, and heartbeats. |
| Ctrl-V or `/view` | Toggle the spatial view. |
| PgUp / PgDn / End | Scroll the log or return to the latest entry. |
| `/mode realistic` or `/mode normal` | Switch the pilot prompt. The [realistic overlay](../src/llm/system_prompt_realistic_overlay.md) adds phraseology, readbacks, and procedural checks. |
| Esc, Ctrl-C, or Ctrl-D | End the session. |

Push-to-talk uses Deepgram. Set `DEEPGRAM_API_KEY` to enable transcription,
or pass `--no-voice` to disable it. To start in realistic mode, use
`--pilot-mode realistic`.

The spatial view follows the flight phase. Use `/view taxi` for the ground
route, `/view runway` for runway remaining and exits, `/view pattern` for
the traffic pattern, `/view approach` for the descent and aim point, or
`/view scope` for en route navigation. Use `/view auto` to resume automatic
switching. Green marks the aircraft and trail, cyan shows guidance, and
amber and red signal cautions and warnings. Set `NO_COLOR` for monochrome.

For scripted starts, `--headless` logs to stdout and skips the console.
Repeat `--operator-message` and `--atc-message` to send startup messages
in command-line order. Headless sessions have no interactive grant input.
See [scripted scenarios](flight-review.md#fly-a-scripted-scenario) for
repeatable flights that need confirmations.

## Pilot tools

The [system prompt](../src/llm/system_prompt.md) explains how the pilot
uses these tools. [Tool schemas and handlers](../src/llm/tools.rs) define
the exact arguments.

| Task | Tools |
| --- | --- |
| Observe and wait | `get_status`, `list_profiles`, `sleep` |
| Track the mission and ATC instructions | `set_goal`, `clear_goal`, `record_clearance`, `clear_clearance` |
| Query airports, frequencies, routes, parking, and airspace | `sql_query` runs read-only queries against the local airport cache. |
| Use the simulated radio | `tune_radio` selects COM1 or COM2. `broadcast_on_radio` puts a transmission on the harness radio channel. Ordinary assistant text goes to the operator. |
| Inspect and configure the aircraft | `takeoff_checklist`, `set_parking_brake`, `set_flaps` |
| Preview ground routes | `plan_taxi_route`, `plan_park_route` |
| Move on the ground | `engage_taxi`, `cross_runway`, `engage_line_up`, `engage_park` |
| Fly or amend a plan | `fly` accepts [pilot vocabulary](../src/llm/system_prompt.md#flying-with-plans) for takeoff, navigation, traffic, altitude limits, approaches, and go-arounds. Use `preview=true` to simulate a change first. |
| Prepare the arrival | `list_runway_exits`, `choose_runway_exit`, `plan_arrival` |
| Assess an engine-out landing | `find_dead_stick_candidates` estimates reach. `engage_dead_stick_landing` previews or commits a runway and pattern side. |
| Stop an active profile | `disengage_profile` releases its axes if the supervisor and profile allow it. |
| End a free-form offline mission | `mission_complete` reports the pilot's outcome. Scripted scenarios have their own stopping conditions. |
