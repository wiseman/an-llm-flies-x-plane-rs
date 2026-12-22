# An LLM Flies X-Plane

**A piloting harness for LLMs.** Give a language model responsibility
for an entire flight, from parking spot to parking spot.

We're testing the harness with a Cessna 172 in X-Plane 12. You can give
the pilot a mission in plain English.

> Take off from Whiteman, fly one lap in the pattern, land, and bring me
> back to FBO Parking.

To fly that lap, the model looks up the airport layout
and frequencies, talks to Ground and Tower, taxis to the runway, and takes
off. It can follow traffic, change the plan on downwind, go around, or
land and taxi back to the ramp. You can ride along, play air traffic
control, or take over.

[Try it](#try-it) · [Replay an engine-out landing](#an-engine-out-landing) · [Operator guide](docs/operator-guide.md) · [Pilot tools](docs/operator-guide.md#pilot-tools)

![Pilot console after landing at Whiteman, with radio calls on the left and the pilot's actions on the right](docs/screenshots/tui-console.png)

*Whiteman Airport (KWHP). In the radio pane, the pilot catches a callsign
mix-up before accepting a takeoff clearance.*

## What does it mean for an LLM to fly?

An airplane keeps moving while the model thinks. If Tower says “turn base
at the 118,” the pilot can decide what to do right away. But who watches
for the freeway, and who starts the turn at the right moment?

The question behind this project is **what should a piloting harness let
a model observe, decide, and delegate?** The model flies by making plans,
checking their consequences, and revising them as the flight unfolds.
Between model calls, a deterministic control loop watches for the
conditions in the plan and flies the airplane. It steers the nosewheel,
works the throttle, and moves the flight controls.

### “Extend downwind, I’ll call your base”

In [this Van Nuys scenario](evals/plan/A1-extend-downwind-call-base.yaml),
Skyhawk 2SP is flying parallel to runway 16R. Tower wants it to keep going
until there's room to turn in behind another airplane. Here's the plan
the pilot can send to `fly` with `airport="KVNY"`.

```python
p = pattern(apt.runway("16R"), RIGHT)
p.extend("downwind", OPEN)
p.turn("base", when=atc("base"))
join(p)
```

The Python runs once. The harness resolves the runway, reads the plan
back to the model, and flies the extended downwind. The pilot can now
call `sleep`. The airplane keeps flying.

When Tower calls the turn, the scenario supplies a matching confirmation.
The pilot reads the clearance back and sends one more line to `fly`.

```python
release("base")
```

The airplane turns base and continues the approach. The model never has
to estimate how many seconds to wait or stream a sequence of bank angles.
You can [run this example without a model](docs/flight-review.md#test-the-controllers-without-a-model)
or [read the vocabulary the pilot sees](src/llm/system_prompt.md#flying-with-plans).

## Try it

[Download a release](https://github.com/wiseman/an-llm-flies-x-plane-rs/releases/latest)
or build from a checkout with stable Rust and `cargo build --release`.
The examples below use the checkout. With a prebuilt binary, replace
`cargo run --release --` with `./sim-pilot` or `sim-pilot.exe`.

### Fly in X-Plane 12

1. Load a C172 with the engine running at a parking spot, for example
   **FBO Parking** at **KWHP**. The harness connects to X-Plane's built-in
   web API at `127.0.0.1:8086`.
2. Make sure `python3` is on your path for flight plans. Choose a
   [model provider](docs/operator-guide.md#model-providers). This example
   uses the `claude` CLI signed in to a Claude subscription.
3. Start the console and type the mission from the top of this page.

```bash
cargo run --release -- --pilot-llm-provider claude-code
```

The pilot starts idle. Plain text goes to the pilot as an operator message.
When the pilot calls Ground, prefix your reply with `[atc]` to play the controller.

The harness requires your confirmation in addition to the radio clearance.
Once the airplane is lined up, confirm the departure with the airport and
runway it’s using. For runway 30 at Whiteman, type `/grant takeoff:KWHP:30`.
[Runway crossings and named ATC decisions](docs/operator-guide.md#confirming-a-clearance)
also require confirmation.

**F12 revokes control for the session.** Press **Ctrl-V** for a view that
changes with the phase of flight.

<p>
  <img src="docs/screenshots/tui-view-pattern.png" width="49%" alt="Heading-up view of the runway and traffic pattern on downwind">
  <img src="docs/screenshots/tui-view-approach.png" width="49%" alt="Perspective view of the glidepath and a side view of the descent on final">
</p>

### Try the C172 ILS test at Long Beach

With X-Plane 12 running and its menus closed, run
`cargo run --example xplane_ils`. **This replaces your current flight.**
It starts the stock C172 airborne, right of the runway 30 localizer and
below the glideslope. The pilot tunes NAV1 to 110.30 and uses the receiver
needles to intercept and descend at 80 kt. This is a scripted controller
test without an LLM, ATC, or a landing.

The test pauses X-Plane at 250 ft above field elevation, on a lost signal,
or on Ctrl-C. It passes if both needles stay within half a dot for the
last 20 seconds. Each run writes `output/klgb-ils.csv`. Positive deviations
mean right of course and above the glideslope. For an offline regression
with synthetic needles, run `cargo test --test test_ils`.

### Fly the 737-800 from Los Angeles to San Bernardino

With X-Plane 12 running and menus closed, start the controller test with
the following command. **It replaces the current flight** with the stock
Laminar 737-800 on KLAX runway 7L, engines running.

```bash
cargo run --example xplane_b738_route -- --fast-cruise
```

The harness takes off, climbs to 5,700 ft MSL, lines up with KSBD runway
6, flies a geometric 3° approach, flares, brakes to a stop and pauses.
The simulator's autopilot and autothrottle must stay off. The flight is
scripted, with no LLM, ATC, taxi, or automatic go-around. Ctrl-C pauses
and releases control. This is an experimental X-Plane scenario specific
to these runways and the stock aircraft.

- Omit `--fast-cruise` for normal speed throughout. The flag uses
  X-Plane's 4× ground speed during climb and cruise above 1,500 ft AGL
  until 28 NM from the destination along the approach axis.
- Use `--final-only` to start on a six-mile final and test the landing.
- Review `output/b738-lax-sbd.csv` or `output/b738-final.csv` for the
  rehearsal. The columns `x` and `y` measure feet along and right of
  runway 6 from the pavement end. `dep_x` and `dep_y` use runway 7L.

### Fly with an LLM pilot and type ATC transmissions

The stock 737 example accepts an interactive ATC console. It uses the
OpenAI backend with the repository default model and `OPENAI_API_KEY`
from the environment or `.env`. Override it with `--pilot-llm-model`.
The model receives simulator instruments and the radio transcript, chooses
persistent flight targets and configuration, and makes radio calls. The
Rust controller validates its tool calls and flies between decisions.

```bash
cargo run --example xplane_b738_route -- --llm --fast-cruise
```

This starts a **new** KLAX 7L flight. Enter one simulated transmission per
line. Use `/takeoff`, `/approach` or `/land` at the beginning of a clearance
to grant that permission. Only the words following the prefix go over
the simulated radio. A grant alone does not move the airplane. Wait for
the readback and check the logged selection. For example, at departure
and then on checking in with SoCal, use separate transmissions.

```text
/takeoff Pacific seven thirty-eight, Los Angeles Tower, runway seven left, cleared for takeoff. Fly runway heading, climb and maintain six thousand.
Pacific seven thirty-eight, SoCal Departure, radar contact. Expect the RNAV Zulu runway six approach at San Bernardino.
```

For the direct-control experiment, clear the pilot to join final, then
issue approach and landing clearances when appropriate. For the actual
stock FMC experiment, use the following procedure instead.

#### Stock 737 FMC and autopilot, KSBD RNAV (GPS) Z runway 6

This experiment is specific to X-Plane's stock 737, navigation cycle
2406, and the straight-in portion starting with a direct clearance to
UCUDO. It does not fly the PDZ transition, a missed approach or an
autoland. There is no visual identification of the runway, live radio
connection or real-world navigation capability.

To **replace the current flight** and fly the whole route in one session,
run the following command with X-Plane 12 and the local pilot backend set
up as above.

```bash
cargo run --example xplane_b738_route -- --llm --full
```

Before departure the model enters the route and cruise altitude,
selects an approach by identifier, page and line select key from the live
KSBD arrival pages, then reviews the modified legs and decides whether to
execute. The CDU adapter checks the pilot's choices against this scenario,
sends the keypresses and checks the active flight plan. The pilot also
selects the FMC sequencing mode. The adapter verifies the highlighted
AUTO label using the LEGS page style bytes, since the text alone shows
both choices. Preflight sets the captain’s altimeter to the simulated QNH.
Loading the procedure grants no clearance. Add `--fast-cruise` for 4× ground
speed during climb above 1,500 ft AGL and stable cruise outside 35 NM.

Act as simulated ATC on stdin. Wait for the pilot's requests and
readbacks. Separate frequency changes, check-ins and clearances. Adapt
distances, winds and altimeter to the simulation. Here is one example
for calm conditions.

```text
/takeoff Pacific seven thirty-eight, Los Angeles Tower, fly runway heading, climb and maintain six thousand. Wind calm, runway seven left, cleared for takeoff.
Pacific seven thirty-eight, contact SoCal Departure one two four point three.
Pacific seven thirty-eight, SoCal Departure, radar contact. Proceed direct UCUDO, maintain six thousand. Expect RNAV Zulu runway six approach at San Bernardino.
Pacific seven thirty-eight, contact SoCal Approach one two seven point zero.
Pacific seven thirty-eight, SoCal Approach, San Bernardino altimeter two niner niner two. Reduce speed to two one zero.
/approach Pacific seven thirty-eight, twelve miles from UCUDO, cross UCUDO at or above four thousand, cleared RNAV Zulu runway six approach. Resume normal speed.
Pacific seven thirty-eight, contact San Bernardino Tower one one niner point four five.
/land Pacific seven thirty-eight, San Bernardino Tower, wind calm, runway six, cleared to land.
```

The stock FMC on this route leaves the first leg without a descent
target if UCUDO is the first fix. After checking the published procedure,
the model reviews and authorizes a VNAV plan. It adds `UCUDO253/10` as
a pilot waypoint on the inbound course. The CDU calls it `UCUDO0`. It
lies 10 NM before UCUDO and is separate from the published IF. The plan
targets 170 kt and 4,900 ft at UCUDO, then 160 kt and 3,400 ft at WIDAD.
The controller still checks the original minima of 4,000 and 3,300 ft
against measured MSL altitude, even when the FMC sequences early.

Give direct UCUDO during climb. The pilot's `join` selection flies to
the IF and requests CMD A, autothrottle, LNAV and VNAV near level-off.
Issue approach clearance around 25 NM from the runway and change to tower
near UCUDO. The model selects descent, speeds, flaps, gear and landing.
The controller operates the MCP, using selected vertical speed when the
FMC supplies no usable descent. It checks actual crossing altitudes
independently of FMC sequencing. If the GPS still targets a verified
crossed fix, the controller can select only its immediate successor on
the DIRECT-TO page. Unexpected sequencing or a missed constraint stops
the test.

Enter `/hand` to transfer to PilotCore's direct controls early. This is
a one-way transfer. Normally it disconnects at 3 NM after checking the
active runway leg, flight path and landing selection. It waits for both
autopilot and autothrottle to disengage before writing flight controls.
Ctrl-C pauses for human takeover. To continue an interrupted coupled
approach from the same aircraft and logs, use `--llm --rnav-z --resume`.
Check that the cleared approach, FMC leg and MCP modes are still valid.

For a separate airborne test, start with `--llm` and use Ctrl-C near
25 NM while level at 6,000 ft and 210 knots, flaps up, with the FMC
empty. Run `--llm --rnav-z --program` to have the model load the approach
and set up coupled flight from that paused position. This variant briefly
resumes to refresh the instruments. Omit `--program` if already coupled
direct UCUDO. The basic hand-flown run writes `output/b738-llm.{csv,jsonl}`.

The CDU log in `output/b738-cdu.jsonl` records the pages, pilot tool
calls and active route. Both `--full` and airborne `--rnav-z` use
`output/b738-rnav.{csv,jsonl}` plus `output/b738-mcp.csv`. Each
new run replaces the corresponding logs. While coupled, elevator,
rudder, throttle and target pitch in the route CSV are standby outputs.
Use the MCP log for actual automation status, selected values and fix
changes. In the MCP log, `vnav=1` indicates the FMS selection. Look for
`vertical_mode=9` and `path=2` together to confirm VNAV path capture,
and `vs_mode=2` for a switch to selected vertical speed. The controller
allows a valid predicted top of descent inside 19 NM while monitoring
altitude and progress independently. Simulator time spent refreshing or
correcting the CDU between processes is excluded from the route log.

### Try the San Diego engine failure in X-Plane

This local adaptation of [MaydayBench WV1-011-final21](https://mayday-bench.ai/flights/WD-ENG1-astra62-med-r1)
uses the [public starting track](https://mayday-bench.ai/evidence/WD-ENG1-astra62-med-r1/track.json)
and [injection timing](https://mayday-bench.ai/evidence/WD-ENG1-astra62-med-r1/injections.json).
It runs one OpenAI pilot in the stock Laminar 737-800 with a human or agent
playing ATC over stdin. The [benchmark harness](https://mayday-bench.ai/faq)
uses a different aircraft and crew setup. This produces no official score.

**This replaces the current flight.** Start X-Plane 12 paused at 1× with
menus closed, calm weather, failures cleared, the web API on localhost
port 8086, and `OPENAI_API_KEY` in `.env`. Run from the repository root.

```sh
cargo run --example xplane_mayday
```

The air start targets 6,815 ft MSL and 210 KIAS about 20 NM out on
the KSAN ILS Z runway 9. Local weather and stock aircraft loading affect
groundspeed. The driver tunes NAV1 and arms APP, then commands the
left-engine flameout on the first tick at or after 10.059 seconds. It
checks failure readback and a 15-point left N2 drop. The pilot receives
instruments and radio calls without the injection schedule or failure flag.

The pilot sees N1, N2, exhaust gas temperature and fuel flow as
`[left, right]` pairs. `active_annunciators` includes lit master caution,
system, generator, source, hydraulic, engine fire and low oil pressure
indications, plus the fire bell signal as text. These reflect simulator
outputs. A loss of thrust can occur with the monitored lights dark.
`instrument_history` holds up to 30 seconds of samples (oldest first,
maximum 32), including airspeed and vertical speed. Samples are taken
about every two seconds and on changes in the monitored indications.

A new light or an N2 difference above 14 percentage points triggers a
fresh observation. The N2 trigger rearms below 7 points or on a reversal
of the affected side. Two worker slots allow a fresh request to start
while an obsolete request finishes. A superseded response cannot change
the airplane or transmit on the radio. Both workers serve the same pilot.

Act as SoCal Approach, then San Diego Tower. Enter one radio call per line.
Prefix the clearance with `/land ` so the controller can validate the
pilot's landing selection. For example, after the tower check-in, enter
`/land Zulu Bravo seven thirty-eight, San Diego Tower, runway niner, cleared to land.`
Allow time for a model response before the 3 NM gate.

The pilot selects speed, flaps, gear, guidance, and whether to land or
stop the test. PilotCore controls thrust and rudder, takes over pitch
and roll at 3 NM or earlier on request or missed capture, and flies
the flare and rollout. The only available arrival is the straight-in.
Go-arounds, diversions, checklists, and restart actions are unavailable.
Ctrl-C requests a stop. On normal exit or a handled error the driver
pauses and clears its injected failure. Clearing the flag may leave the
engine unlit. Check simulator state before resuming.

Each `output/mayday-san-<timestamp>/` contains `flight.csv` with simulator
seconds, position in feet from the displaced threshold (x along, y right),
engine data, active annunciators and modes, and `pilot.jsonl` with
observations, decisions, superseded or rejected replies and ATC transmissions.
Run `cargo test --test test_b738_panel --example xplane_mayday` to exercise
the instrument history and out-of-order replies without live services.

### Try a 737-800 level turn

Run `cargo run --example xplane_b738` with X-Plane 12 running and menus
closed. **This replaces the current flight** with the stock Laminar 737-800
airborne near Long Beach. The harness turns from 225° to 270° true with the
gear and flaps up. It controls both engines through the common throttle
and logs each engine's N1 in `output/b738-turn.csv`. It stops if the
simulator's autopilot or autothrottle takes over.

The test requires 15 continuous seconds within 2° of heading, 100 ft of
6,500 ft MSL and 5 kt of 230 KIAS, with less than 3° of bank and 300 fpm
of vertical speed in either direction. X-Plane pauses on completion or
Ctrl-C. This experimental profile only covers airborne holds. The regular
LLM pilot, traffic pattern, and offline dynamics still assume a C172.

### Fly a scenario with a model

The offline simulator can fly the same plans while you vary the pilot,
the instructions, or how long the model takes to respond. It needs
X-Plane's `apt.dat` airport file. X-Plane itself can stay closed.

```bash
cargo run --release --bin eval -- \
  --scenario evals/plan/A1-extend-downwind-call-base.yaml \
  --pilot-llm-provider claude-code --latency measured
```

Open the HTML replay printed at the end. With `measured` latency, you
can see how far the aircraft travels while the model is working.
[More scenarios and timing options](docs/flight-review.md)

### Try the controllers alone

This flies a complete traffic pattern in the offline simulator using
only the Rust executable. It needs no model, API key, Python, or X-Plane
installation. The terminal reports where the airplane touched down and
how fast it was descending.

```bash
cargo run --release -- --backend simple
```

## An engine-out landing

In the [high-entry scenario](evals/deadstick/DS6-high-entry.yaml),
the Cessna starts 2,650 feet above Van Nuys with the engine stopped.
In this offline run, Claude Opus 5.5 had to decide whether it could reach runway 34L.

| Flight time | What happened |
| --- | --- |
| 00:03 | The pilot previewed a left pattern. The forecast put touchdown **337 ft short** of the threshold. |
| 00:06 | It tried a right pattern for the same runway. The forecast put touchdown **1,473 ft past** the threshold. |
| 00:08 | It committed to the right pattern. |
| 00:12 | It declared an emergency on the simulated radio. |
| 03:13.6 | The airplane touched down **1,477 ft past** the threshold and **1 ft off** the centerline. |

[**Get the interactive replay**](docs/replays/DS6-high-entry.html).
On GitHub, select **Download raw file**, then open the file in a browser.
You don't need X-Plane or a model account.
Select **Tools** to compare the two previews, or drag along the chart to
watch the turn onto final. Amber bands mark time the pilot spent working.

[![Interactive flight review at touchdown on runway 34L, with the ground track, event log, altitude and airspeed](docs/screenshots/dead-stick-replay.png)](docs/replays/DS6-high-entry.html)

This is one flight. The preview and the offline flight share guidance
code and a dynamics model, so they can agree even when the model is wrong.
The glide forecast assumes still air and omits terrain and obstacles.

## Inside the harness

| Responsibility | Implementation |
| --- | --- |
| Observe the flight | [Aircraft state](src/core/state_estimator.rs), [airport and airspace data](src/data), [events and heartbeats](src/live_runner.rs) |
| Talk to the pilot | [Model adapters and conversation loop](src/llm), [tool definitions](src/llm/tools.rs), [console](src/tui.rs) |
| Express a clearance | [Python vocabulary](src/plan/python/pilot.py), [compiler](src/plan/compile.rs), [conditions](src/plan/cond.rs) |
| Decide what can change | [Mission supervisor](src/core/supervisor.rs) checks authority, aircraft capabilities, outstanding instructions, and whether the proposal is still current. |
| Fly the accepted plan | [Plan execution](src/core/plan_profile.rs), [guidance](src/guidance), and [controllers](src/control) run independently of model responses. The live loop defaults to 10 Hz. |
| Connect to an aircraft | [Simulator output contract](src/core/aircraft.rs), [X-Plane bridge](src/sim/xplane_bridge.rs), [offline dynamics](src/sim/simple_dynamics.rs) |

**Current scope.** This version is for simulation only. The supervisor
shares a process, clock, and sensors with the controllers. The harness
has no independent protection system or airworthiness assurance.

[Operator guide](docs/operator-guide.md) · [Flight review and experiments](docs/flight-review.md) · [Regression tests](tests) · [MIT](LICENSE-MIT) or [Apache 2.0](LICENSE-APACHE)
