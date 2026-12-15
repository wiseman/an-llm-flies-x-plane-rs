//! Self-contained flight replays. Timestamp events at their source, since
//! wall timestamps in the text log cannot reconstruct a variable-rate sim.
use crate::core::mission_manager::PilotCore;
use crate::sim::simple_dynamics::DynamicsState;
use crate::types::Runway;
use parking_lot::Mutex;
use serde::Serialize;
use serde_json::{json, Value};
use std::path::Path;
use std::time::Instant;

#[derive(Default)]
pub(crate) struct Recorder(Mutex<Flight>);

#[derive(Default, Serialize)]
struct Flight {
    frames: Vec<Frame>,
    dropped_frames: u64,
    #[serde(skip)]
    clock: f64,
    #[serde(skip)]
    impact_fpm: Option<f64>,
    runways: Vec<Value>,
    plans: Vec<Value>,
    events: Vec<Event>,
    turns: Vec<Turn>,
    #[serde(skip)]
    last_runway: Option<Runway>,
    #[serde(skip)]
    origin: Option<f64>,
    #[serde(skip)]
    start: Option<Instant>,
}

#[derive(Serialize)]
struct Frame {
    t: f64,
    tick: u64,
    revision: u64,
    x: f64,
    y: f64,
    alt: f64,
    agl: f64,
    ias: f64,
    gs: f64,
    vs: f64,
    hdg: f64,
    roll: f64,
    pitch: f64,
    power: f64,
    flap: i32,
    ground: bool,
    runway: usize,
    plan: usize,
    phase: &'static str,
}

#[derive(Serialize)]
struct Event {
    t: f64,
    kind: String,
    text: String,
}

#[derive(Serialize)]
struct Turn {
    start: f64,
    end: f64,
    wall: f64,
}

impl Recorder {
    pub fn advance(&self, time: f64, impact_fpm: Option<f64>) {
        let mut f = self.0.lock();
        f.clock = time - *f.origin.get_or_insert(time);
        f.impact_fpm = impact_fpm;
    }

    pub fn event(&self, kind: &str, text: &str) {
        let mut f = self.0.lock();
        let t = f.clock;
        f.events.push(Event {
            t,
            kind: kind.into(),
            text: text.into(),
        });
    }

    pub fn turn(&self, busy: bool) {
        let mut f = self.0.lock();
        let t = f.clock;
        if busy {
            f.start = Some(Instant::now());
            f.turns.push(Turn {
                start: t,
                end: t,
                wall: 0.,
            });
        } else if let Some(start) = f.start.take() {
            let turn = f.turns.last_mut().unwrap();
            turn.end = t;
            turn.wall = start.elapsed().as_secs_f64();
        }
    }

    pub fn sample(&self, d: &DynamicsState, p: &PilotCore) {
        let Some(s) = &p.latest_snapshot else { return };
        self.record(d, s, &p.runway_frame, &mut self.0.lock());
    }

    pub fn try_sample(
        &self,
        d: &DynamicsState,
        s: &crate::core::mission_manager::StatusSnapshot,
        frame: &crate::guidance::runway_geometry::RunwayFrame,
    ) {
        if let Some(mut f) = self.0.try_lock() {
            if let Some(last_tick) = f.frames.last().map(|s| s.tick) {
                f.dropped_frames += s.supervision.tick.saturating_sub(last_tick + 1);
            }
            self.record(d, s, frame, &mut f);
        }
    }

    fn record(
        &self,
        d: &DynamicsState,
        s: &crate::core::mission_manager::StatusSnapshot,
        frame: &crate::guidance::runway_geometry::RunwayFrame,
        f: &mut Flight,
    ) {
        let t = d.time_s - *f.origin.get_or_insert(d.time_s);
        if f.frames.last().is_some_and(|prev| t <= prev.t) {
            return;
        }
        f.clock = t;
        let r = &frame.runway;
        if f.last_runway.as_ref() != Some(r) {
            f.runways.push(
                json!({"id":r.id,"airport":s.airport_ident,"x":r.threshold_ft.x,
                "y":r.threshold_ft.y,"course":r.course_deg,"length":r.length_ft,
                "width":r.width_ft,"threshold":r.displaced_threshold_ft}),
            );
            f.last_runway = Some(r.clone());
        }
        let plan = json!({"profiles":s.active_profiles,"status":s.plan_status,
            "intervention":s.supervision.intervention,"due":s.supervision.decision_due_s,
            "capabilities":s.supervision.capabilities,"released":s.supervision.released,
            "pending":s.supervision.pending,"alert":s.supervision.alert});
        if f.plans.last() != Some(&plan) {
            f.plans.push(plan);
        }
        let runway = f.runways.len() - 1;
        let plan = f.plans.len() - 1;
        let phase = s.phase.map_or("idle", |x| x.value());
        if f.frames
            .last()
            .is_some_and(|prev| !prev.ground && d.on_ground)
        {
            let rf = frame.to_runway_frame(d.position_ft);
            let speed = match f.impact_fpm.take() {
                Some(v) => format!("{v:.0} fpm at contact"),
                None => {
                    // The simulated VSI lags a rapid flare. Estimate the
                    // change in height relative to the runway over two
                    // airborne intervals, excluding the contact sample.
                    let last = f.frames.last().unwrap();
                    let mut text = format!("{:.0} fpm indicated before contact", last.vs);
                    if let [.., a, b, c] = &f.frames[..] {
                        let dt = c.t - a.t;
                        if d.agl_ft.is_some()
                            && !a.ground
                            && !b.ground
                            && (0.05..=0.5).contains(&dt)
                            && t - c.t <= 0.3
                        {
                            let rate = (c.agl - a.agl) * 60.0 / dt;
                            text.push_str(&format!(" · {rate:.0} fpm AGL trend over {dt:.2} s"));
                        }
                    }
                    text
                }
            };
            f.events.push(Event {
                t,
                kind: "Touchdown".into(),
                text: format!(
                    "{:.0} ft from threshold · {:+.0} ft lateral · {speed}",
                    rf.x - r.displaced_threshold_ft,
                    rf.y
                ),
            });
        }
        f.frames.push(Frame {
            t,
            tick: s.supervision.tick,
            revision: s.supervision.revision,
            x: d.position_ft.x,
            y: d.position_ft.y,
            alt: d.altitude_ft,
            agl: d
                .agl_ft
                .unwrap_or(d.altitude_ft - s.state.field_elevation_ft)
                .max(0.),
            ias: d.ias_kt,
            gs: d.ground_velocity_ft_s.length() / crate::types::KT_TO_FPS,
            vs: d.vertical_speed_ft_s * 60.,
            hdg: d.heading_deg,
            roll: d.roll_deg,
            pitch: d.pitch_deg,
            power: d.throttle_pos,
            flap: d.flap_index,
            ground: d.on_ground,
            runway,
            plan,
            phase,
        });
    }

    pub fn turns(&self) -> Value {
        json!(self.0.lock().turns)
    }

    pub fn write(&self, path: &Path, meta: &Value) -> anyhow::Result<()> {
        // Inline data must never be able to close the JSON script element.
        let data = serde_json::to_string(&(meta, &*self.0.lock()))?.replace('<', "\\u003c");
        std::fs::write(
            path,
            include_str!("replay.html").replacen("/*FLIGHT_DATA*/", &data, 1),
        )?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::load_default_config_bundle;
    use crate::sim::simple_dynamics::SimpleAircraftModel;
    use crate::types::Vec2;

    #[test]
    fn live_contact_distinguishes_height_trend_from_lagging_instrument() {
        let config = load_default_config_bundle();
        let model = SimpleAircraftModel::new(config.clone(), Vec2::ZERO);
        let mut pilot = PilotCore::new(config);
        let mut state = model.initial_state();
        let rec = Recorder::default();
        for (i, h) in [1.1, 0.9, 0.7, 0.3].into_iter().enumerate() {
            state.time_s = i as f64 * 0.1;
            state.agl_ft = Some(h);
            state.on_ground = i == 3;
            state.vertical_speed_ft_s = -10.0;
            pilot.update(&state, 0.1);
            rec.advance(state.time_s, None);
            rec.sample(&state, &pilot);
        }
        let f = rec.0.lock();
        assert!(f.events[0].text.contains("-600 fpm indicated"));
        assert!(f.events[0].text.contains("-120 fpm AGL trend"));
    }

    #[test]
    fn terminal_contact_preserves_impact_instead_of_previous_vertical_speed() {
        let config = load_default_config_bundle();
        let model = SimpleAircraftModel::new(config.clone(), Vec2::ZERO);
        let mut pilot = PilotCore::new(config);
        let mut state = model.initial_state();
        state.on_ground = false;
        state.altitude_ft += 1.;
        let rec = Recorder::default();
        pilot.update(&state, 0.2);
        rec.sample(&state, &pilot);
        state.time_s += 0.2;
        state.on_ground = true;
        rec.advance(state.time_s, Some(-1750.));
        rec.sample(&state, &pilot);
        rec.sample(&state, &pilot);
        let f = rec.0.lock();
        assert_eq!(f.frames.len(), 2);
        assert_eq!(f.events.len(), 1);
        assert_eq!(f.events[0].t, state.time_s);
        assert!(f.events[0].text.contains("-1750 fpm at contact"));
    }
}
