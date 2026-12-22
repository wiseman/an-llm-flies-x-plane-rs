//! Monitor the stock B738 FMC's RNV06-Z straight-in sequence, from a direct
//! clearance to the IF. This is specific to the KSBD scenery and X-Plane
//! cycle 2406. Distances are projected on the scenery runway axis.
use anyhow::{ensure, Result};
use xplane_pilot::types::NM_TO_FT;
pub const UCUDO: f64 = 12.696;
// Ten NM before UCUDO on the 073 magnetic inbound course. Distances
// in this module are projected onto the runway axis, about 14° away.
pub const UCUDO0: f64 = UCUDO + 9.70;
pub const WIDAD: f64 = 6.797;
pub const LNAV_MDA: f64 = 1740.;

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Leg {
    Ucudo0,
    Ucudo,
    Widad,
    Rw06,
}

impl Leg {
    pub fn parse(id: &str) -> Result<Self> {
        match id {
            "UCUDO0" => Ok(Self::Ucudo0),
            "UCUDO" => Ok(Self::Ucudo),
            "WIDAD" => Ok(Self::Widad),
            "RW06" | "RW6" => Ok(Self::Rw06),
            _ => anyhow::bail!("unexpected active FMC waypoint {id:?}"),
        }
    }
    pub fn id(self) -> &'static str {
        match self {
            Self::Ucudo0 => "UCUDO0",
            Self::Ucudo => "UCUDO",
            Self::Widad => "WIDAD",
            Self::Rw06 => "RW06",
        }
    }
    /// The next leg, if this one was crossed and the FMC failed to sequence.
    /// A stale ID alone is insufficient. Require a validated crossing and
    /// agreement between distance to the active waypoint and runway geometry.
    pub fn recovery(self, crossed: Option<Self>, nm: f64, right_ft: f64, dme: f64) -> Option<Self> {
        use Leg::*;
        let (dist, next) = match self {
            Ucudo => (UCUDO, Widad),
            Widad => (WIDAD, Rw06),
            Ucudo0 | Rw06 => return None,
        };
        let past = dist - nm;
        (crossed == Some(self)
            && (0.12..=0.3).contains(&past)
            && right_ft.abs() < 500.
            && (dme - past).abs() < 0.06)
            .then_some(next)
    }

    pub fn sequence(self, next: Self, nm: f64) -> Result<Self> {
        use Leg::*;
        if self != next {
            ensure!(
                match (self, next) {
                    (Ucudo0, Ucudo) => (nm - UCUDO0).abs() < 1.,
                    (Ucudo, Widad) => (nm - UCUDO).abs() < 1.5,
                    (Widad, Rw06) => (nm - WIDAD).abs() < 1.,
                    _ => false,
                },
                "unexpected FMC sequence {self:?} to {next:?} at {nm:.2} NM"
            );
        }
        ensure!(
            !(next == Ucudo0 && nm < UCUDO0 - 0.3
                || next == Ucudo && nm < UCUDO - 0.3
                || next == Widad && nm < WIDAD - 0.3),
            "FMC missed fix"
        );
        Ok(next)
    }
}

/// Independent of FMC fly-by sequencing, which may change before passage.
pub fn crossing(previous_nm: f64, nm: f64, alt: f64, right_ft: f64) -> Result<Option<Leg>> {
    for (fix, dist, min) in [(Leg::Ucudo, UCUDO, 4000.), (Leg::Widad, WIDAD, 3300.)] {
        if previous_nm > dist && nm <= dist {
            ensure!(
                alt >= min && right_ft.abs() < 0.3 * NM_TO_FT,
                "{} crossing out of bounds: {alt:.0} ft MSL, {right_ft:.0} ft right",
                fix.id()
            );
            return Ok(Some(fix));
        }
    }
    Ok(None)
}

/// Selected vertical speed backup when the stock FMS has no descent path.
/// Level at protected step altitudes until past the corresponding fix.
pub fn selected_descent(nm: f64, alt: f64, gs: f64) -> (f64, f64) {
    let (stop, rate) = if nm > UCUDO {
        (
            4100.,
            -((alt - 4100.).max(0.) * gs / (60. * (nm - UCUDO).max(0.5))).clamp(700., 1250.),
        )
    } else if nm > WIDAD {
        (
            3400.,
            -((alt - 3400.).max(0.) * gs / (60. * (nm - WIDAD).max(0.4))).clamp(300., 1200.),
        )
    } else {
        let gradient = NM_TO_FT * 3_f64.to_radians().tan();
        let deviation = alt - (1135. + nm * gradient);
        (
            1800.,
            (-gs * gradient / 60. - deviation * 1.8).clamp(-1150., -450.),
        )
    };
    (stop, (rate / 100.).round() * 100.)
}

/// In the stock 737, the illuminated VNAV button also covers altitude
/// hold in cruise. Only mode 9 and captured path status prove tracking.
#[derive(Debug, Clone, Copy)]
pub struct Vnav {
    pub enabled: bool,
    pub captured: bool,
    pub target_ft: f64,
    pub tod_nm: f64,
}
impl Vnav {
    pub fn needs_backup(self, nm: f64, altitude: f64, vs: f64) -> bool {
        // A live descent target can legitimately move TOD inside 19 NM.
        // Keep independent geometric limits in case the FMC prediction freezes.
        let waiting = (4000.0..=5200.).contains(&self.target_ft)
            && self.tod_nm >= -0.5
            && self.tod_nm <= nm - UCUDO;
        !self.enabled
            || (nm < 19. && altitude > 5700. && vs > -250. && !self.captured && !waiting)
            || (nm < 14.5 && altitude > 5400.)
            || (nm < 6.5 && (altitude - 1135. - 318.4 * nm).abs() > 125.)
    }
}
