//! Cockpit indications for the 737 emergency demos. No failure datarefs or
//! scenario clock triggers.
#![allow(dead_code)] // Only the KSAN pilot uses Trends.
use anyhow::Result;
use serde::Serialize;
use std::collections::VecDeque;
use xplane_pilot::sim::datarefs::DatarefSpec as D;

macro_rules! lamps {
    ($($name:literal => $label:literal),+ $(,)?) => {
        &[$((D::new(concat!("laminar/B738/annunciator/", $name)), $label)),+]
    };
}

// These are the actual Laminar lamp intensities, including dimmed settings.
// The fire bell uses the same nonzero signal as the aircraft's sound bank.
const LIGHTS: &[(D, &str)] = lamps! {
    "master_caution_light" => "MASTER CAUTION",
    "six_pack_eng" => "ENG",
    "six_pack_elec" => "ELEC",
    "six_pack_hyd" => "HYD",
    "six_pack_fuel" => "FUEL",
    "six_pack_fire" => "OVHT/DET",
    "six_pack_flt_cont" => "FLT CONT",
    "six_pack_apu" => "APU",
    "six_pack_irs" => "IRS",
    "six_pack_ice" => "ANTI ICE",
    "six_pack_doors" => "DOORS",
    "six_pack_air_cond" => "AIR COND",
    "six_pack_overhead" => "OVERHEAD",
    "gen_off_bus1" => "GEN OFF BUS 1",
    "gen_off_bus2" => "GEN OFF BUS 2",
    "source_off1" => "SOURCE OFF 1",
    "source_off2" => "SOURCE OFF 2",
    "hyd_press_a" => "HYD LOW PRESS A",
    "hyd_press_b" => "HYD LOW PRESS B",
    "engine1_fire" => "ENGINE 1 FIRE",
    "engine2_fire" => "ENGINE 2 FIRE",
    "fire_bell_annun" => "FIRE BELL",
};
pub const OIL: D = D::new("sim/cockpit2/annunciators/oil_pressure_low");
pub const EGT: D = D::new("sim/cockpit2/engine/indicators/EGT_deg_C");

pub fn subscriptions() -> impl Iterator<Item = D> {
    LIGHTS.iter().map(|(d, _)| *d).chain([OIL, EGT])
}

pub fn active(read: impl Fn(D) -> Result<f64>, oil: [f64; 2]) -> Result<Vec<&'static str>> {
    let mut labels = vec![];
    for &(d, label) in LIGHTS {
        if read(d)? > 0. {
            labels.push(label);
        }
    }
    for (value, label) in oil.iter().zip(["LOW OIL PRESS 1", "LOW OIL PRESS 2"]) {
        if *value > 0. {
            labels.push(label);
        }
    }
    Ok(labels)
}

#[derive(Clone, Serialize)]
pub struct Sample {
    pub t: f64,
    pub ias_kt: f64,
    pub vs_fpm: f64,
    pub n1_pct: [f64; 2],
    pub n2_pct: [f64; 2],
    pub egt_c: [f64; 2],
    pub fuel_flow_kg_s: [f64; 2],
    pub active_annunciators: Vec<&'static str>,
}

#[derive(Default)]
pub struct Trends {
    samples: VecDeque<Sample>,
    // Hysteresis keeps a single spool-down from repeatedly invalidating decisions.
    imbalance: i8,
}

impl Trends {
    pub fn samples(&self) -> &VecDeque<Sample> {
        &self.samples
    }

    /// Record a sample every two simulator seconds and at indication changes.
    /// Request a fresh decision on a new alert or a new side of N2 asymmetry.
    pub fn observe(&mut self, mut s: Sample) -> bool {
        while self.samples.front().is_some_and(|p| s.t - p.t > 30.) {
            self.samples.pop_front();
        }
        let delta = s.n2_pct[0] - s.n2_pct[1];
        let before = self.imbalance;
        if delta.abs() > 14. {
            self.imbalance = delta.signum() as i8;
        } else if delta.abs() < 7. {
            self.imbalance = 0;
        }
        let new_split = before != self.imbalance && self.imbalance != 0;
        let previous = self.samples.back();
        let new_light = previous.is_some_and(|p| {
            s.active_annunciators
                .iter()
                .any(|label| !p.active_annunciators.contains(label))
        });
        if new_split
            || previous
                .is_none_or(|p| s.t - p.t >= 2. || p.active_annunciators != s.active_annunciators)
        {
            // Compact history without losing sub-idle fuel flow or timing precision.
            s.ias_kt = s.ias_kt.round();
            s.vs_fpm = s.vs_fpm.round();
            s.n1_pct = s.n1_pct.map(|v| (v * 10.).round() / 10.);
            s.n2_pct = s.n2_pct.map(|v| (v * 10.).round() / 10.);
            s.egt_c = s.egt_c.map(f64::round);
            s.fuel_flow_kg_s = s.fuel_flow_kg_s.map(|v| (v * 1000.).round() / 1000.);
            if self.samples.len() == 32 {
                self.samples.pop_front();
            }
            self.samples.push_back(s);
        }
        new_light || new_split
    }
}
