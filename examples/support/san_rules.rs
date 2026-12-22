//! The KSAN 9 demo starts on an already-cleared final.
use super::b738_selections::{Mode, Selections};
use anyhow::{ensure, Result};

pub const GLIDE_DEG: f64 = 3.1;

/// Selections for the final, if its landing configuration allows them.
pub fn selections(
    course: f64,
    speed_kt: f64,
    flaps: u8,
    gear_down: bool,
    land: bool,
    cleared: bool,
    ias: f64,
) -> Result<Selections> {
    let next = Selections {
        mode: if land { Mode::Land } else { Mode::Approach },
        track_true: course,
        altitude_ft: 6700.,
        speed_kt,
        flaps,
        gear_down,
    };
    next.validate_configuration(ias)?;
    ensure!(
        !land
            || (cleared
                && gear_down
                && matches!(flaps, 15 | 30)
                && (150.0..=165.).contains(&speed_kt)),
        "landing requires clearance, gear down, flaps 15 or 30 and 150–165 kt"
    );
    Ok(next)
}
