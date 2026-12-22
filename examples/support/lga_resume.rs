//! Continue only a recorded post-contact bounce, without reloading X-Plane.
use super::{
    b738_departure::Departure,
    b738_route::Stage,
    lga_pilot::{DepartureDecision, Map},
};
use anyhow::{ensure, Context, Result};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use xplane_pilot::{
    sim::xplane_bridge::{geodetic_offset_ft, GeoReference},
    types::Vec2,
};

/// One line of flight.csv.
#[derive(Serialize, Deserialize)]
pub struct Row {
    pub t: f64,
    pub phase: String,
    pub lat: f64,
    pub lon: f64,
    pub msl: f64,
    pub agl: f64,
    pub ias: f64,
    pub gs: f64,
    pub vs: f64,
    pub hdg: f64,
    pub track: f64,
    pub bank: f64,
    pub pitch: f64,
    pub flap: f64,
    pub gear: f64,
    pub n1l: f64,
    pub n1r: f64,
    pub n2l: f64,
    pub n2r: f64,
    pub ffl: f64,
    pub ffr: f64,
    pub ap: f64,
    pub fail1: f64,
    pub fail2: f64,
    pub water: f64,
    pub contact: bool,
    pub ground: bool,
    pub crashed: f64,
    pub lights: String,
}

pub struct Resume {
    pub offset: f64,
    pub first: f64,
    pub pos: Vec2,
    pub ias: f64,
}

pub fn restore(dir: &str, origin: GeoReference, map: Map, r: &mut Departure) -> Result<Resume> {
    let mut last = None;
    let mut first = None;
    let mut flare = None;
    for row in csv::Reader::from_path(format!("{dir}/flight.csv"))?.deserialize() {
        let row: Row = row?;
        if row.phase != "Glide" {
            continue;
        }
        if row.agl < 80. {
            flare.get_or_insert((row.pitch, row.t));
        }
        if row.ground || row.contact {
            first.get_or_insert(row.t);
        }
        last = Some(row);
    }
    let row = last.context("no glide recorded")?;
    let first = first.context("no contact recorded")?;
    ensure!(
        row.agl < 60. && row.crashed == 0. && row.fail1 == 6. && row.fail2 == 6. && row.gs > 10.,
        "invalid contact state"
    );
    let mut decision = None;
    for line in std::fs::read_to_string(format!("{dir}/pilot.jsonl"))?.lines() {
        let m: Value = serde_json::from_str(line)?;
        if let Some(d) = m.get("decision") {
            decision = Some(serde_json::from_value::<DepartureDecision>(d.clone())?);
        }
    }
    let d = decision.context("missing decision")?;
    let (_, axis) = map
        .iter()
        .find(|(id, _)| *id == d.selection)
        .context("invalid site")?;
    r.powered.stage = Stage::Cruise;
    r.glide(*axis, d.speed_kt, d.flaps, d.gear_down, row.ias)?;
    let (pitch, at) = flare.context("no flare")?;
    r.restore_flare(pitch, row.t - at);
    Ok(Resume {
        offset: row.t,
        first,
        pos: geodetic_offset_ft(row.lat, row.lon, origin),
        ias: row.ias,
    })
}
