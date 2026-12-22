//! Local ATC console and asynchronous model decisions. Stdin never sends
//! control targets, only radio transmissions and explicit clearance flags.
use super::{
    b738::{console, forced_call, workers},
    b738_route::{B738Route, Stage},
    b738_selections::{Mode, Selections},
    ksbd_rules::{self, Clearances},
};
use anyhow::{ensure, Context, Result};
use crossbeam_channel::{Receiver, Sender};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{fs::File, io::Write};
use xplane_pilot::{
    llm::backend::{LlmBackend, ToolDef},
    types::AircraftState,
};

const BRIEF: &str = r#"You are the pilot of Pacific 738, a stock 737-800 in X-Plane. Fly KLAX 7L to KSBD 6 from the runway to a full stop. Respond with exactly one fly_737 tool call per observation. You control the flight through persistent selections. No automatic route, approach, configuration changes or landing unless selected by you. ATC is another participant. Only actual ATC messages are clearances. Read back new instructions with callsign, request missing clearances early, avoid unnecessary radio calls on instrument updates. Never invent a clearance, position or accomplishment. The pilot radio field is for ATC only. Use an empty string when silent.
Every new ATC clearance or speed assignment requires a concise spoken readback in radio. On a frequency change, acknowledge and then check in with the next controller. Never claim visual contact based on instrument data.
When fmc_plan is present you programmed and executed that approach before takeoff. Loading does not grant clearance. Upon direct UCUDO clearance select join promptly even during climb, which commands direct and couples CMD A/LNAV/VNAV at level off. Maintain 6000 and join until cleared approach. Only change frequencies on ATC instruction. After handoff to direct controls stay in land.
UCUDO0 is the pilot-created point on the inbound course ten miles before UCUDO. It establishes the first VNAV leg. It is not UCUDO. The planned 4900 and 3400 ft targets comply with the published minima. Configure early enough to be at 170 kt or less by UCUDO and 155 kt by WIDAD. Never dial your own descent altitude.
When coupled_rnav_z is true the actual stock 737 CMD A and LNAV own the flight controls. Already cleared direct UCUDO. Keep join with 6000 selected until ATC approach clearance, then use approach to authorize descent via FMC with MCP vertical speed backup. Keep altitude_ft at 6000 (pre-descent assignment) for this whole procedure. UCUDO IF 12.7 NM at/above 4000, WIDAD FAF 6.8 NM at/above 3300, then RW06. These are along-axis distances. Use measured remaining_nm for radio reports. Select speeds with flaps yourself. Select land when cleared and configured. The controller disconnects AP and AT for hand flight at 3 NM.
Sim controls and limits:
* hold keeps brakes on before takeoff. Request takeoff when ready. takeoff requires a clearance and commands a runway roll, rotation at 146, positive rate gear up, cleanup above 600 ft at >185 kt, then selected track, altitude and climb speed. Select flaps 5, gear down, runway track 083 true, 220–240 kt and assigned altitude for takeoff. During climb keep clean and gear up with track or join, at 220–240 kt. After takeoff never reselect takeoff.
* track flies selected ground track in true degrees (65–100). join intercepts KSBD 6 extended centerline automatically, then tracks it level. approach does the same plus arms and captures a geometric 3 degree descent from the assigned level. land continues approach and arms idle thrust, flare, spoilers and braking to a stop. Landing requires BOTH approach and landing clearance plus gear down, 30 flaps, speed 150–160. Keep approach or land selected throughout descent. Maintain last assigned altitude selection (5500–6500 ft MSL) even while descending. Use 70.34 true in modes tracking runway 6. No go-around capability.
* You choose when to slow, extend gear and change flaps. Set all fields every time. Flap setting and compatible selected IAS ranges in kt: 0 200–245, 1 185–240, 2 180–235, 5 170–220, 10 160–205, 15 155–195, 25 150–175, 30 150–170. Actual IAS must be no more than 5 kt above upper limit before extending. Allow time for deceleration. Plan to slow ~27 miles out, gear by glide intercept, 155 kt flaps 30 by 9 NM. No automatic speed or flap schedule after climb. Landing clearance may arrive before configuration is complete; keep approach armed until ready, then select land. 
* next_nm is distance remaining along final axis to wake you again. Select the next useful point below current remaining distance, allow for a few seconds lag. You also receive new ATC and periodic telemetry. No need for repeated radio reports unless requested. Sim can advance 4x en route. Keep track of ATC, ask if clearance needed. The sim will pause if no approach by 13 NM, no landing configuration by 7 NM or no land by 2 NM. When coupled_rnav_z is true the limit for land is 3 NM, where the autopilot disconnects, so have landing clearance, configuration and land selected before then."#;

#[derive(Debug, Deserialize, Serialize)]
pub struct Decision {
    #[serde(flatten)]
    pub controls: Selections,
    pub radio: String,
    pub next_nm: f64,
}

fn tool() -> ToolDef {
    ToolDef{name:"fly_737".into(),description:"Set persistent simulator flight targets, schedule the next observation and optionally transmit to simulated ATC.".into(),parameters:json!({
        "type":"object","additionalProperties":false,
        "properties":{
            "mode":{"type":"string","enum":["hold","takeoff","track","join","approach","land"]},
            "track_true":{"type":"number"},"altitude_ft":{"type":"number"},
            "speed_kt":{"type":"number"},"flaps":{"type":"integer","enum":[0,1,2,5,10,15,25,30]},
            "gear_down":{"type":"boolean"},"next_nm":{"type":"number"},"radio":{"type":"string"}
        },
        "required":["mode","track_true","altitude_ft","speed_kt","flaps","gear_down","next_nm","radio"]
    })}
}

pub fn decide(backend: &dyn LlmBackend, observation: &Value) -> Result<Decision> {
    let arguments = forced_call(backend, BRIEF, observation, tool(), 25)?
        .context("expected exactly one fly_737 call")?;
    Ok(serde_json::from_str(&arguments)?)
}

pub struct Instruments {
    pub nm: f64,
    pub offset: f64,
    pub gear: f64,
    pub flaps: f64,
}
pub struct Radio {
    pub manual: bool,
    pub fmc_plan: Option<Value>,
    readback_due: bool,
    atc: Receiver<String>,
    request: Sender<(f64, Value)>,
    reply: Receiver<(f64, Result<Decision>)>,
    log: File,
    grants: Clearances,
    history: Vec<String>,
    messages: Vec<String>,
    waiting: bool,
    next_nm: f64,
    next_time: f64,
    attempts: u32,
    turns: u32,
    airborne: bool,
    previous: Option<Stage>,
}

impl Radio {
    pub fn new(model: &str, path: &str, rnav: bool, resume: bool) -> Result<Self> {
        let atc = console();
        let (request, reply) = workers(model, 1, decide);
        println!("Pilot {model}. Type ATC transmissions. Prefix clearance lines with /takeoff, /approach or /land.");
        let mut log = File::options()
            .create(true)
            .write(true)
            .append(resume)
            .truncate(!resume)
            .open(path)?;
        if !resume {
            writeln!(log, "{}", json!({"model":model,"t":0.}))?;
        }
        let messages = if rnav {
            vec!["Airborne on SoCal Approach, already assigned 6000 ft and 210 kt. Direct UCUDO in LNAV. Report position and request RNAV Z runway 6.".into()]
        } else {
            vec!["On runway at LAX. Check in with tower when ready.".to_string()]
        };
        Ok(Self::from_channels(
            request, reply, atc, log, messages, rnav,
        ))
    }

    fn from_channels(
        request: Sender<(f64, Value)>,
        reply: Receiver<(f64, Result<Decision>)>,
        atc: Receiver<String>,
        log: File,
        messages: Vec<String>,
        airborne: bool,
    ) -> Self {
        Self {
            manual: false,
            fmc_plan: None,
            readback_due: false,
            atc,
            request,
            reply,
            log,
            grants: Clearances::default(),
            history: vec![],
            messages,
            waiting: false,
            next_nm: 0.,
            next_time: 0.,
            attempts: 0,
            turns: 0,
            airborne,
            previous: None,
        }
    }

    /// Restore only an interrupted, already cleared approach. The runner
    /// independently checks position and autopilot state before unpausing.
    pub fn restore(&mut self, path: &str, route: &mut B738Route, ias: f64, nm: f64) -> Result<()> {
        let mut last = None;
        for line in std::fs::read_to_string(path)?.lines() {
            let e: Value = serde_json::from_str(line)?;
            if let Some(text) = e["atc"].as_str() {
                self.grants = serde_json::from_value(e["grants"].clone())?;
                self.history.push(format!("ATC: {text}"));
            }
            if e["decision"].is_object() {
                let d: Decision = serde_json::from_value(e["decision"].clone())?;
                if !d.radio.is_empty() {
                    self.history.push(format!("Pilot: {}", d.radio));
                }
                last = Some(d.controls);
            }
            if let Some(turn) = e["turn"].as_u64() {
                self.turns = turn as u32;
            }
        }
        let selection = last.ok_or_else(|| anyhow::anyhow!("no pilot decisions"))?;
        ensure!(selection.captures_path(), "no active approach");
        route.stage = if nm < 15.25 {
            Stage::Final
        } else {
            Stage::Approach
        };
        ksbd_rules::select(route, selection, self.grants, ias, nm)?;
        self.previous = Some(route.stage);
        self.messages=vec!["Resume the existing approach after simulator pause. Keep latest clearances and selections.".into()];
        Ok(())
    }

    pub fn update(
        &mut self,
        r: &mut B738Route,
        s: &AircraftState,
        t: f64,
        instruments: Instruments,
        panel: Option<impl FnOnce() -> Value>,
    ) -> Result<()> {
        use Stage::*;
        let coupled = panel.is_some();
        let Instruments {
            nm,
            offset,
            gear,
            flaps,
        } = instruments;
        let stage = r.stage;
        if matches!(stage, Flare | Rollout) {
            return Ok(());
        }
        for line in self.atc.try_iter() {
            if line.trim() == "/hand" {
                self.manual = true;
                continue;
            }
            let (tag, msg) = line.trim().split_once(' ').unwrap_or(("", line.trim()));
            if msg.is_empty() {
                continue;
            }
            let text = match tag {
                "/takeoff" if stage == Configure => {
                    self.grants.takeoff = true;
                    msg
                }
                "/approach" if !s.on_ground => {
                    self.grants.approach = true;
                    msg
                }
                "/land" if self.grants.approach => {
                    self.grants.land = true;
                    msg
                }
                _ if tag.starts_with('/') => {
                    println!("Invalid clearance for this phase");
                    continue;
                }
                _ => line.trim(),
            };
            self.readback_due |= matches!(tag, "/takeoff" | "/approach" | "/land");
            println!("{t:.1} ATC > {text}");
            writeln!(
                self.log,
                "{}",
                json!({"t":t,"atc":text,"grants":self.grants})
            )?;
            let message = format!("ATC: {text}");
            self.history.push(message.clone());
            self.messages.push(message);
        }
        if let Ok((start, result)) = self.reply.try_recv() {
            self.waiting = false;
            if !self.messages.is_empty() {
                // Newer events made this reply obsolete, which is not a pilot
                // error. The next turn, sent below, carries those events.
                println!("{t:.1} Pilot turn {} superseded", self.turns);
                writeln!(
                    self.log,
                    "{}",
                    json!({"t":t,"turn":self.turns,"superseded":start})
                )?;
                self.messages.push("Last call NOT executed: superseded by new events. Check current state and radio log, submit new selections.".into());
            } else {
                let result = result.and_then(|d| {
                    ensure!(t - start < 25., "stale reply");
                    ensure!(
                        !self.readback_due || !d.radio.trim().is_empty(),
                        "clearance requires a radio readback before execution"
                    );
                    if coupled {
                        ensure!(
                            matches!(d.controls.mode, Mode::Join | Mode::Approach | Mode::Land)
                                && d.controls.altitude_ft == 6000.,
                            "use join, approach, or land with 6000 ft pre-descent altitude"
                        );
                    }
                    ksbd_rules::select(r, d.controls, self.grants, s.ias_kt, nm)?;
                    Ok(d)
                });
                match result {
                    Ok(d) => {
                        self.attempts = 0;
                        self.readback_due = false;
                        self.next_time = t + 55.;
                        self.next_nm = d.next_nm.clamp(0., (nm - 0.6).max(0.));
                        if !d.radio.trim().is_empty() {
                            println!("{t:.1} PILOT > {}", d.radio);
                            self.history.push(format!("Pilot: {}", d.radio));
                        }
                        println!("{t:.1} FLY {:?} next {:.1} nm", d.controls, self.next_nm);
                        writeln!(
                            self.log,
                            "{}",
                            json!({"t":t,"turn":self.turns,"decision":d,"latency":t-start})
                        )?;
                    }
                    Err(e) => {
                        self.attempts += 1;
                        // Transport errors can contain provider response bodies.
                        let reason = if e.is::<ureq::Error>() || e.to_string().contains("sk-") {
                            "provider request failed".to_string()
                        } else {
                            e.to_string()
                        };
                        println!("Pilot turn rejected: {reason}");
                        writeln!(
                            self.log,
                            "{}",
                            json!({"t":t,"turn":self.turns,"rejected":reason})
                        )?;
                        ensure!(self.attempts < 4, "four consecutive pilot errors");
                        self.messages.push(format!("Last call NOT executed: {reason}. Check current state and radio log, submit corrected selections."));
                    }
                }
            }
        }
        let current = r.selections().unwrap();
        if !s.on_ground && nm < 13. {
            ensure!(current.captures_path(), "no approach selected by 13 NM");
            ensure!(
                nm >= 7. || (gear > 0.96 && flaps >= 0.86 && s.ias_kt < 171.),
                "configuration incomplete at 7 NM"
            );
            ensure!(
                nm >= 2. || current.mode == Mode::Land,
                "no landing selected by 2 NM"
            );
        }
        if stage == Climb && s.landing_agl_ft() > 800. && !self.airborne {
            self.airborne = true;
            self.messages
                .push("Positive climb, departure check.".into());
        }
        if self.previous != Some(stage) && matches!(stage, Cruise | Final) {
            self.messages.push(format!("Entered {stage:?}."));
        }
        self.previous = Some(stage);
        let due = !s.on_ground && (t >= self.next_time || nm <= self.next_nm);
        if !self.waiting
            && (!self.messages.is_empty() || due)
            && (stage == Configure || self.airborne)
            && !(stage == Configure && current.mode == Mode::Takeoff)
            && (nm > 2. || !self.messages.is_empty())
        {
            self.turns += 1;
            ensure!(self.turns <= 48, "pilot turn budget exhausted");
            let obs = json!({"fmc_plan":self.fmc_plan,"autoflight":panel.map(|read|read()),"coupled_rnav_z":coupled,"sim_s":t.round(),"phase":format!("{stage:?}"),"on_ground":s.on_ground,
                "msl_ft":s.alt_msl_ft.round(),"agl_ft":s.landing_agl_ft().round(),"ias":s.ias_kt.round(),"vs_fpm":s.vs_fpm.round(),"track_true":(s.track_deg*10.).round()/10.,
                "remaining_nm":(nm*100.).round()/100.,"right_of_final_ft":offset.round(),"gear_fraction":gear,"flap_detent_0_to_8":(flaps*8.).round(),
                "current":current,"grants":self.grants,"radio_log":self.history,"new_events":self.messages});
            println!("{t:.1} Pilot turn {} at {nm:.2} NM", self.turns);
            writeln!(
                self.log,
                "{}",
                json!({"t":t,"turn":self.turns,"observation":obs})
            )?;
            self.request.send((t, obs))?;
            self.waiting = true;
            self.messages.clear();
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crossbeam_channel::unbounded;
    use xplane_pilot::{
        config::load_default_config_bundle, guidance::runway_geometry::RunwayFrame,
    };

    #[test]
    fn replies_overtaken_by_atc_are_not_pilot_errors() {
        let (send, requests) = unbounded();
        let (responses, reply) = unbounded();
        let (tower, atc) = unbounded();
        let mut radio = Radio::from_channels(
            send,
            reply,
            atc,
            tempfile::tempfile().unwrap(),
            vec!["Check in.".into()],
            false,
        );
        let runway = RunwayFrame::new(load_default_config_bundle().airport.runway);
        let mut route = B738Route::new(83., runway, 1084., false).await_pilot();
        let before = format!("{:?}", route.selections());
        let mut state = AircraftState::synthetic_default();
        state.on_ground = true;
        let mut tick = |radio: &mut Radio, t| {
            let instruments = Instruments {
                nm: 55.,
                offset: 0.,
                gear: 1.,
                flaps: 0.375,
            };
            radio.update(&mut route, &state, t, instruments, None::<fn() -> Value>)
        };
        let reply = || -> Decision {
            serde_json::from_value(json!({
                "mode":"track","track_true":83.,"altitude_ft":6000.,"speed_kt":230.,
                "flaps":5,"gear_down":true,"next_nm":40.,"radio":"Pacific 738."
            }))
            .unwrap()
        };
        tick(&mut radio, 1.).unwrap();
        for i in 0..6 {
            let t = 2. + f64::from(i);
            let (start, _) = requests.try_recv().unwrap();
            responses.send((start, Ok(reply()))).unwrap();
            tower.send(format!("Pacific 738, advisory {i}")).unwrap();
            tick(&mut radio, t).unwrap();
            assert_eq!(radio.attempts, 0);
        }
        let (_, obs) = requests.try_recv().unwrap();
        assert!(obs["new_events"].to_string().contains("advisory 5"));
        assert!(obs["new_events"].to_string().contains("NOT executed"));
        // Genuine failures still end the flight on the fourth in a row.
        for i in 0..4 {
            let t = 10. + f64::from(i);
            responses
                .send((t, Err(anyhow::anyhow!("no call"))))
                .unwrap();
            assert_eq!(tick(&mut radio, t).is_err(), i == 3);
        }
        assert_eq!(format!("{:?}", route.selections()), before);
    }
}
