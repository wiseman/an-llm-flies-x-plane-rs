//! What a pilot can select for the stock 737-800, and its flap speeds.
#![allow(dead_code)] // Each demo and test uses a part of this.
use anyhow::{ensure, Result};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    Hold,
    Takeoff,
    Track,
    Join,
    Approach,
    Land,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
pub struct Selections {
    pub mode: Mode,
    pub track_true: f64,
    pub altitude_ft: f64,
    pub speed_kt: f64,
    pub flaps: u8,
    pub gear_down: bool,
}

/// Flap setting with the slowest and fastest speed to select, by detent.
const FLAPS: [(u8, f64, f64); 8] = [
    (0, 200., 245.),
    (1, 185., 240.),
    (2, 180., 235.),
    (5, 170., 220.),
    (10, 160., 205.),
    (15, 155., 195.),
    (25, 150., 175.),
    (30, 150., 170.),
];

impl Selections {
    pub fn detent(self) -> Option<u8> {
        FLAPS
            .iter()
            .position(|&(f, ..)| f == self.flaps)
            .map(|n| n as u8)
    }
    pub fn captures_path(self) -> bool {
        matches!(self.mode, Mode::Approach | Mode::Land)
    }
    pub fn validate_configuration(self, ias: f64) -> Result<()> {
        let detent = self
            .detent()
            .ok_or_else(|| anyhow::anyhow!("invalid flap setting"))? as usize;
        let (_, min, max) = FLAPS[detent];
        ensure!(
            (min..=max).contains(&self.speed_kt),
            "select {min}–{max} kt for these flaps"
        );
        ensure!(ias <= max + 5., "too fast to extend those flaps");
        Ok(())
    }
}
