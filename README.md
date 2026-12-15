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
