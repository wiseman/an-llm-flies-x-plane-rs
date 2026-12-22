//! Limits and clearances for the KLAX to KSBD demo. ATC grants permission.
//! Only the pilot's validated selections move the jet.
use super::{
    b738_route::{B738Route, Stage},
    b738_selections::{Mode, Selections},
};
use anyhow::{ensure, Result};
use serde::{Deserialize, Serialize};

#[derive(Default, Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Clearances {
    pub takeoff: bool,
    pub approach: bool,
    pub land: bool,
}

/// Fly `next` if the clearances and the flight's present state allow it.
pub fn select(
    route: &mut B738Route,
    next: Selections,
    grants: Clearances,
    ias: f64,
    nm: f64,
) -> Result<()> {
    validate(next, route.stage, grants, ias, nm)?;
    route.select(next);
    Ok(())
}

fn validate(p: Selections, stage: Stage, grants: Clearances, ias: f64, nm: f64) -> Result<()> {
    use Mode::*;
    if p.mode == Hold {
        ensure!(stage == Stage::Configure, "hold only before departure");
        return Ok(());
    }
    ensure!(
        (5500.0..=6500.0).contains(&p.altitude_ft),
        "select 5500–6500 ft"
    );
    ensure!(
        (65.0..=100.0).contains(&p.track_true),
        "select 065–100 true"
    );
    if p.mode == Takeoff {
        ensure!(
            stage == Stage::Configure && grants.takeoff,
            "takeoff clearance required on 7L"
        );
        ensure!(
            p.gear_down && p.flaps == 5 && (220.0..=240.0).contains(&p.speed_kt),
            "takeoff needs gear down, flaps 5 and climb speed 220–240"
        );
        return Ok(());
    }
    ensure!(
        matches!(
            stage,
            Stage::Climb | Stage::Cruise | Stage::Approach | Stage::Final
        ),
        "airborne modes unavailable"
    );
    ensure!(
        p.captures_path() || stage != Stage::Final,
        "cannot cancel descent on final"
    );
    if p.captures_path() {
        ensure!(grants.approach, "approach clearance required");
    }
    if p.mode == Land {
        ensure!(grants.land, "landing clearance required");
    }
    if p.mode == Track {
        ensure!(nm > 20., "use join or approach inside 20 NM");
    }
    p.validate_configuration(ias)?;
    if p.mode == Land || nm < 8. {
        ensure!(
            p.gear_down && p.flaps == 30 && (150.0..=160.0).contains(&p.speed_kt),
            "need gear down flaps 30 and 150–160 kt"
        );
    }
    Ok(())
}
