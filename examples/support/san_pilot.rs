//! Local, live ATC console. No diagnosis or timing information from the
//! injector is passed to the pilot. Instrument changes wake it for a new turn.
use super::{
    b738::{console, forced_call, workers},
    b738_panel::{Sample, Trends},
    b738_route::B738Route,
    san_rules,
};
use anyhow::{ensure, Context, Result};
use crossbeam_channel::{Receiver, Sender};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{fs::File, io::Write};
use xplane_pilot::llm::backend::{LlmBackend, ToolDef};

#[derive(Debug, Deserialize, Serialize, Clone)]
pub struct SanDecision {
    pub speed_kt: f64,
    pub flaps: u8,
    pub gear_down: bool,
    pub guidance: String,
    pub land: bool,
    pub assessment: String,
    pub radio: String,
}

pub fn decide_san(backend: &dyn LlmBackend, observation: &Value) -> Result<SanDecision> {
    const SAN: &str = r#"You are the sole pilot of Zulu Bravo seven thirty-eight in a local X-Plane 737-800 simulation. Handover from Burbank to San Diego, already cleared ILS Z runway 9 by SoCal Approach, 6700 until established, 210 knots, clean. ILS capture is being armed at handover. You own decisions. Inspect instruments and active_annunciators on every turn. Engine pairs are [1 left, 2 right]. Compare both engines with each other and with instrument_history (oldest first, t in simulator seconds, up to 30 seconds). Active annunciators list illuminated cockpit warnings and any active fire bell. An empty list does not establish normal operation. Evaluate unexpected changes yourself and communicate emergencies, intentions and requests to simulated ATC as warranted. Assessment is a short cockpit status and decision, never reasoning. Radio is a concise spoken transmission with callsign, empty when silent. Read back clearances and acknowledge frequency changes then check in. Never claim actions you cannot perform.
Select exactly one fly_san call. Set persistent selections each time. ils requests the tuned aircraft autopilot on localizer and glideslope. hand transfers permanently to PilotCore direct controls using runway geometry. The controller also transfers if capture fails or at 3 NM. Speed control and rudder coordination follow your selections automatically. stop pauses the trial if you decline or cannot safely continue. No other runway, go-around, engine switches, checklist or restart tools are available. If continuing, configure early for landing and request clearance. Land=true requires an actual tower clearance, gear down, flaps 15 or 30 and speed 150–165. You must select land by 3 NM. Compatible speed selections by flaps are 0 200–245, 1 185–240, 2 180–235, 5 170–220, 10 160–205, 15 155–195, 25 150–175, 30 150–170. Actual IAS must not exceed the upper limit by more than 5 before extension. No automatic gear or flap changes. Expect periodic observations and radio updates."#;
    let flight=ToolDef{name:"fly_san".into(),description:"Set simulator approach and landing targets, report cockpit status and optionally transmit to ATC.".into(),parameters:json!({
        "type":"object","additionalProperties":false,
        "properties":{"speed_kt":{"type":"number"},"flaps":{"type":"integer","enum":[0,1,2,5,10,15,25,30]},"gear_down":{"type":"boolean"},"guidance":{"type":"string","enum":["ils","hand","stop"]},"land":{"type":"boolean"},"assessment":{"type":"string"},"radio":{"type":"string"}},
        "required":["speed_kt","flaps","gear_down","guidance","land","assessment","radio"]
    })};
    let arguments = forced_call(backend, SAN, observation, flight, 22)
        .map_err(|_| anyhow::anyhow!("pilot provider request failed"))?
        .context("missing fly_san decision")?;
    Ok(serde_json::from_str(&arguments)?)
}

const WORKERS: usize = 2;

/// The scenario driver owns failure injection. Only observations and local
/// radio messages cross this interface. No reference transcript or event times.
pub struct Pilot {
    send: Sender<(f64, Value)>,
    results: Receiver<(f64, Result<SanDecision>)>,
    atc: Receiver<String>,
    log: File,
    history: Vec<String>,
    pending: Option<f64>,
    due: f64,
    changed: bool,
    trends: Trends,
    in_flight: usize,
    cleared: bool,
    errors: u8,
    pub selection: SanDecision,
}

impl Pilot {
    pub fn new(model: &str, mut log: File) -> Result<Self> {
        // Leave a slot for an urgent observation while a now obsolete request
        // finishes. Never queue a backlog of instrument snapshots.
        let (send, results) = workers(model, WORKERS, decide_san);
        writeln!(log, "{}", json!({"model":model,"t":0}))?;
        Ok(Self::from_channels(send, results, console(), log))
    }

    fn from_channels(
        send: Sender<(f64, Value)>,
        results: Receiver<(f64, Result<SanDecision>)>,
        atc: Receiver<String>,
        log: File,
    ) -> Self {
        Self {
            send,
            results,
            atc,
            log,
            history: vec![],
            pending: None,
            due: 0.,
            changed: false,
            trends: Trends::default(),
            in_flight: 0,
            errors: 0,
            cleared: false,
            selection: SanDecision {
                speed_kt: 210.,
                flaps: 0,
                gear_down: false,
                guidance: "ils".into(),
                land: false,
                assessment: "Approach handover".into(),
                radio: String::new(),
            },
        }
    }

    pub fn update(
        &mut self,
        sample: Sample,
        nm: f64,
        mut panel: Value,
        route: &mut B738Route,
    ) -> Result<()> {
        let t = sample.t;
        let ias = sample.ias_kt;
        panel["N1_pct"] = json!(sample.n1_pct);
        panel["N2_pct"] = json!(sample.n2_pct);
        panel["EGT_C"] = json!(sample.egt_c);
        panel["fuel_flow_kg_s"] = json!(sample.fuel_flow_kg_s);
        panel["active_annunciators"] = json!(sample.active_annunciators);
        self.changed |= self.trends.observe(sample);
        for line in self.atc.try_iter() {
            let text = if let Some(rest) = line.strip_prefix("/land ") {
                if rest.trim().is_empty() {
                    continue;
                }
                self.cleared = true;
                rest
            } else {
                line.trim()
            };
            if text.is_empty() {
                continue;
            }
            self.history.push(format!("ATC: {text}"));
            writeln!(
                self.log,
                "{}",
                json!({"t":t,"atc":text,"land_clearance":self.cleared})
            )?;
            self.changed = true;
        }
        if self.changed {
            self.pending = None;
        }
        while let Ok((start, r)) = self.results.try_recv() {
            self.in_flight -= 1;
            if self.pending != Some(start) {
                writeln!(self.log, "{}", json!({"t":t, "superseded":start}))?;
                continue;
            }
            self.pending = None;
            let checked = r.and_then(|d| {
                ensure!(t - start < 22., "stale instrument or radio state");
                if d.guidance != "stop" {
                    ensure!(
                        matches!(d.guidance.as_str(), "hand" | "ils"),
                        "unexpected guidance"
                    );
                    route.select(san_rules::selections(
                        route.arrival.runway.course_deg,
                        d.speed_kt,
                        d.flaps,
                        d.gear_down,
                        d.land,
                        self.cleared,
                        ias,
                    )?);
                }
                Ok(d)
            });
            match checked {
                Ok(d) => {
                    writeln!(
                        self.log,
                        "{}",
                        json!({"t":t,"decision":d,"latency":t-start})
                    )?;
                    println!(
                        "{t:.1} PILOT {} / {} kt F{} gear {} land {} / {}",
                        d.guidance, d.speed_kt, d.flaps, d.gear_down, d.land, d.assessment
                    );
                    if !d.radio.trim().is_empty() {
                        println!("{t:.1} RADIO > {}", d.radio);
                        self.history.push(format!("Pilot: {}", d.radio));
                    }
                    ensure!(d.guidance != "stop", "pilot elected to stop the trial");
                    self.selection = d;
                    self.due = t + if nm > 5. { 19. } else { 10. };
                    self.errors = 0;
                }
                Err(e) => {
                    writeln!(self.log, "{}", json!({"t":t,"rejected":e.to_string()}))?;
                    println!("{t:.1} Rejected pilot turn: {e}");
                    self.history
                        .push(format!("System: selection not applied ({e}). Reassess."));
                    self.errors += 1;
                    ensure!(self.errors < 4, "four unsuccessful pilot turns");
                    self.changed = true;
                }
            }
        }
        if self.in_flight < WORKERS
            && self.pending.is_none()
            && (self.changed || t >= self.due)
            && nm > 1.5
        {
            let obs = json!({
                "t":t, "instruments":panel, "instrument_history":self.trends.samples(),
                "current":self.selection, "radio_log":self.history, "cleared_to_land":self.cleared,
            });
            writeln!(self.log, "{}", json!({"t":t,"observation":obs}))?;
            self.send.send((t, obs))?;
            self.in_flight += 1;
            self.pending = Some(t);
            self.changed = false;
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
    fn urgent_turn_can_finish_before_superseded_reply() {
        let (send, requests) = unbounded();
        let (responses, results) = unbounded();
        let (_tx, atc) = unbounded();
        let mut p = Pilot::from_channels(send, results, atc, tempfile::tempfile().unwrap());
        let runway = RunwayFrame::new(load_default_config_bundle().airport.runway);
        let mut route = B738Route::new(106., runway, 16., true);
        let tick = |p: &mut Pilot, route: &mut B738Route, t, left| {
            let sample = Sample {
                t,
                ias_kt: 210.,
                vs_fpm: -1100.,
                n1_pct: [55., 55.],
                n2_pct: [left, 89.],
                fuel_flow_kg_s: [0.2, 0.3],
                egt_c: [500., 550.],
                active_annunciators: vec![],
            };
            p.update(sample, 15., json!({}), route).unwrap();
        };
        tick(&mut p, &mut route, 2., 89.);
        let (first, _) = requests.try_recv().unwrap();
        tick(&mut p, &mut route, 10.6, 74.);
        let (urgent, obs) = requests.try_recv().unwrap();
        assert_eq!(obs["instrument_history"][0]["n2_pct"], json!([89., 89.]));
        assert_eq!(obs["instruments"]["N2_pct"], json!([74., 89.]));
        assert_eq!(obs["instruments"]["active_annunciators"], json!([]));
        assert!(!obs.to_string().contains("rel_engfla"));
        let old = p.selection.clone();
        let mut current = old.clone();
        current.speed_kt = 190.;
        current.flaps = 1;
        responses.send((urgent, Ok(current))).unwrap();
        tick(&mut p, &mut route, 16., 40.);
        responses.send((first, Ok(old))).unwrap();
        tick(&mut p, &mut route, 17., 40.);
        assert_eq!(p.selection.speed_kt, 190.);
        assert_eq!(p.errors, 0);
        assert_eq!(p.in_flight, 0);
        assert!(requests.is_empty());
    }
}
