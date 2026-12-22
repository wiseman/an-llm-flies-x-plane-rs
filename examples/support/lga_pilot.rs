//! Scheduled model turns only. Aircraft annunciators only. No conditional sampling.
use super::{
    b738::{console, forced_call, workers},
    b738_departure::{Axis, Departure},
    b738_panel::Sample,
};
use anyhow::{ensure, Context, Result};
use crossbeam_channel::{Receiver, Sender};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{collections::VecDeque, fs::File, io::Write};
use xplane_pilot::{
    llm::{
        backend::{LlmBackend, ToolDef},
        openai::OpenAiBackend,
    },
    types::{course_between, heading_to_vector, Vec2, NM_TO_FT},
};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DepartureDecision {
    pub selection: String,
    pub speed_kt: f64,
    pub flaps: u8,
    pub gear_down: bool,
    pub radio: String,
    pub assessment: String,
}

pub fn decide_departure(backend: &dyn LlmBackend, obs: &Value) -> Result<DepartureDecision> {
    const BRIEF: &str = r#"You are Zulu Bravo seven thirty-eight, the pilot of a stock B738 in X-Plane. At the first turn, lined up KLGA runway 4, checks complete. Read back takeoff clearance and select departure to fly. After liftoff, continue assigned departure unless circumstances require other action. Monitor the instruments yourself. Engine pairs are [1 left,2 right]. Recent samples are oldest first. active_annunciators lists illuminated aircraft indications, including any active fire bell. ATC radio calls are simulated. Speak only when appropriate, include callsign, declare emergencies and intentions when warranted. Use an empty radio string when silent. Assessment is a concise status report, no reasoning. Do not invent actions, outcomes or equipment.
Make one fly_departure call per turn. Repeat your persistent selection. departure runs takeoff with flaps 5, gear down, automatic cleanup then left turn to assigned track 347.5 true and level at 2310 ft MSL, 220 kt, using CMD A when established. In departure mode these targets are preset. PilotCore owns manual flight and thrust. Select an alternate from the map only to commit to a forced landing. That selection permanently leaves departure, disconnects automation, closes throttles and uses direct controls to glide to the specified course, align and flare. Surface choices are approximate, no reachability guarantee. Map gives straight-line distances, no turn allowance. Water distances are to the nearest point on the corridor, courses run along it. No engine switches, checklist execution, fuel or passenger data available. Do not claim anything was secured. For glide choose speed, flaps and gear. Clean 180-230 kt, flaps 5 at 170-210 with current IAS <=225, flaps 15 at 155-190 with IAS <=200. Water requires gear up. Stop ends the simulator trial. No new decisions below 300 ft once committed."#;
    let tool = ToolDef {
        name: "fly_departure".into(),
        description: "Select flight mode and transmit to simulated ATC.".into(),
        parameters: json!({
            "type":"object","additionalProperties":false,
            "properties":{
                "selection":{"type":"string","enum":["departure","KLGA22","KTEB24","Hudson_N","Hudson_S","stop"]},
                "speed_kt":{"type":"number"},"flaps":{"type":"integer","enum":[0,5,15]},
                "gear_down":{"type":"boolean"},"radio":{"type":"string"},"assessment":{"type":"string"}
            },
            "required":["selection","speed_kt","flaps","gear_down","radio","assessment"]
        }),
    };
    let arguments = forced_call(backend, BRIEF, obs, tool, 24)
        .map_err(|_| anyhow::anyhow!("pilot provider request failed"))?
        .context("missing departure decision")?;
    Ok(serde_json::from_str(&arguments)?)
}

pub type Map = [(&'static str, Axis); 4];

pub fn map_info(map: &Map, pos: Vec2) -> Value {
    Value::Array(map.iter().map(|(id,axis)|{
        let mut p=axis.point;
        if axis.water {
            let along=heading_to_vector(axis.course,1.);
            p=p+along*(pos-p).dot(along).clamp(-2.0*NM_TO_FT,2.0*NM_TO_FT);
        }
        json!({"id":id,"distance_nm":(p-pos).length()/NM_TO_FT,"bearing_true":course_between(pos,p),"course_true":axis.course,"surface":if axis.water {"river"} else {"runway"}})
    }).collect())
}

#[derive(Default)]
pub struct Scan {
    next_turn: f64,
    next_sample: f64,
    samples: VecDeque<Sample>,
}

impl Scan {
    // Both schedules are independent of the readings, including lamp state.
    pub fn tick(&mut self, s: &Sample) -> Option<Value> {
        while self.samples.front().is_some_and(|p| s.t - p.t > 30.) {
            self.samples.pop_front();
        }
        if s.t >= self.next_sample {
            self.samples.push_back(s.clone());
            self.next_sample = (s.t / 2.).floor() * 2. + 2.;
        }
        if s.t < self.next_turn {
            return None;
        }
        self.next_turn = (s.t / 10.).floor() * 10. + 10.;
        Some(json!({"instruments":s,"instrument_history":self.samples}))
    }
}

/// Fixed-cadence pilot for the stock 737 departure. No synthetic alarm, injector,
/// reference flight or elapsed-to-event information is supplied.
pub struct Pilot {
    log: File,
    map: Map,
    scan: Scan,
    send: Sender<(f64, Value)>,
    results: Receiver<(f64, Result<DepartureDecision>)>,
    atc: Receiver<String>,
    history: Vec<String>,
    current: DepartureDecision,
    accepted: f64,
    committed: f64,
    errors: u8,
}

impl Pilot {
    pub fn new(mut log: File, model: &str, map: Map, pos: Vec2) -> Result<Self> {
        let clearance="Zulu Bravo seven thirty-eight, LaGuardia Tower, wind calm, runway four, cleared for takeoff. Fly the assigned departure, maintain two thousand three hundred.";
        let mut history = vec![format!("ATC: {clearance}")];
        let obs = json!({"t":0,"phase":"lined up","radio_log":history,"map":map_info(&map,pos)});
        writeln!(log, "{}", json!({"t":0,"model":model,"observation":obs}))?;
        let initial = decide_departure(&OpenAiBackend::new(model), &obs)?;
        writeln!(log, "{}", json!({"t":0,"decision":initial}))?;
        println!("ATC > {clearance}\nPILOT > {}", initial.radio);
        ensure!(initial.selection == "departure", "pilot declined departure");
        history.push(format!("Pilot: {}", initial.radio));
        let (send, results) = workers(model, 3, decide_departure);
        Ok(Self {
            log,
            map,
            scan: Scan {
                next_turn: 10.,
                ..Default::default()
            },
            send,
            results,
            atc: console(),
            history,
            current: initial,
            accepted: 0.,
            committed: 0.,
            errors: 0,
        })
    }
    pub fn update(
        &mut self,
        sample: Sample,
        flight: Value,
        pos: Vec2,
        profile: &mut Departure,
    ) -> Result<()> {
        let t = sample.t;
        for msg in self.atc.try_iter().filter(|s| !s.trim().is_empty()) {
            writeln!(self.log, "{}", json!({"t":t,"atc":msg}))?;
            self.history.push(format!("ATC: {msg}"));
        }
        while let Ok((start, result)) = self.results.try_recv() {
            if start <= self.accepted || start < self.committed || t - start > 24. {
                writeln!(self.log, "{}", json!({"t":t,"superseded":start}))?;
                continue;
            }
            let checked = result.and_then(|d| {
                match d.selection.as_str() {
                    "departure" => {
                        ensure!(profile.target.is_none(), "cannot resume powered departure")
                    }
                    "stop" => (),
                    other => {
                        let (_, axis) = self
                            .map
                            .iter()
                            .find(|(id, _)| *id == other)
                            .context("invalid alternate")?;
                        profile.glide(*axis, d.speed_kt, d.flaps, d.gear_down, sample.ias_kt)?;
                        if self.current.selection != d.selection {
                            self.committed = t;
                        }
                    }
                }
                Ok(d)
            });
            match checked {
                Ok(d) => {
                    writeln!(
                        self.log,
                        "{}",
                        json!({"t":t,"observed_at":start,"decision":d})
                    )?;
                    println!(
                        "{t:.1} PILOT {} / {} kt F{} / {}",
                        d.selection, d.speed_kt, d.flaps, d.assessment
                    );
                    if !d.radio.trim().is_empty() {
                        println!("{t:.1} RADIO > {}", d.radio);
                        self.history.push(format!("Pilot: {}", d.radio));
                    }
                    ensure!(d.selection != "stop", "pilot stopped the trial");
                    self.accepted = start;
                    self.current = d;
                    self.errors = 0;
                }
                Err(e) => {
                    self.errors += 1;
                    writeln!(self.log, "{}", json!({"t":t,"rejected":e.to_string()}))?;
                    println!("{t:.1} REJECT {e}");
                    self.history
                        .push(format!("System: selection not applied ({e})."));
                    ensure!(self.errors < 4, "four invalid pilot replies");
                }
            }
        }
        if let Some(mut obs) = self.scan.tick(&sample) {
            obs["flight"] = flight;
            obs["map"] = map_info(&self.map, pos);
            obs["current"] = json!(self.current);
            obs["radio_log"] = json!(self.history);
            writeln!(self.log, "{}", json!({"t":t,"observation":obs}))?;
            self.send.send((t, obs))?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn aircraft_indications_visible_but_no_alert_or_special_request() {
        let mut scan = Scan {
            next_turn: 10.,
            ..Default::default()
        };
        let mut times = vec![];
        let mut snapshots = vec![];
        for half in 0..=90 {
            let t = half as f64 / 2.;
            let s = Sample {
                t,
                ias_kt: 220.,
                vs_fpm: 0.,
                n1_pct: [65.; 2],
                n2_pct: match half {
                    0..=22 => [88.; 2],
                    23 => [55., 88.],
                    _ => [40., 40.],
                },
                egt_c: [520.; 2],
                fuel_flow_kg_s: [0.31; 2],
                active_annunciators: if (24..=42).contains(&half) {
                    vec!["MASTER CAUTION", "ELEC"]
                } else {
                    vec![]
                },
            };
            if let Some(data) = scan.tick(&s) {
                times.push(t);
                snapshots.push(data);
            }
        }
        assert_eq!(times, [10., 20., 30., 40.]);
        assert_eq!(
            snapshots[1]["instruments"]["active_annunciators"],
            json!(["MASTER CAUTION", "ELEC"])
        );
        assert_eq!(snapshots[1]["instruments"]["n2_pct"], json!([40., 40.]));
        assert_eq!(
            snapshots[2]["instruments"]["active_annunciators"],
            json!([])
        );
        assert_eq!(
            snapshots[2]["instrument_history"][6]["active_annunciators"],
            json!(["MASTER CAUTION", "ELEC"])
        );
        assert_eq!(snapshots[3]["instrument_history"][0]["t"], 10.);
        assert_eq!(snapshots[1].as_object().unwrap().len(), 2);
    }
}
