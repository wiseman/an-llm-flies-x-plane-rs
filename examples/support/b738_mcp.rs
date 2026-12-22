//! Aircraft automation owns the control axes until a confirmed disconnect.
use super::{
    b738::{
        automation_off, dataref, find_commands, neutral_yoke, press, ALTITUDE_DIAL as ALT, AP, AT,
        CMD_A_HOLD, ICAO, LEG, LNAV, PAUSE, SPEED_DIAL as IAS, SPEED_OPEN,
    },
    b738_cdu::{advance, preset_dials, press_cmd_a, read, string},
    b738_selections::{Mode, Selections},
    ksbd::{self, Leg},
};
use anyhow::{ensure, Context, Result};
use std::{fs::File, io::Write, thread::JoinHandle};
use xplane_pilot::{
    sim::{
        datarefs::{DatarefSpec as D, GEAR_HANDLE_DOWN},
        xplane_bridge::XPlaneWebBridge,
    },
    types::AircraftState,
};

macro_rules! ap {
    ($name:literal) => {
        D::new(concat!("sim/cockpit2/autopilot/", $name))
    };
}
const CMD: D = D::new("laminar/B738/autopilot/cmd_a_status");
const VNAV: D = ap!("fms_vnav");
const VS: D = ap!("vvi_status");
const VVI: D = ap!("vvi_dial_fpm");
const PATH: D = ap!("vnav_status");
const VPA: D = D::new("sim/cockpit2/radios/indicators/fms_vpa_pilot");
const ERROR: D = D::new("sim/cockpit2/radios/indicators/fms_vtk_pilot");
const DME: D = D::new("sim/cockpit2/radios/indicators/gps_dme_distance_nm");
const VERTICAL: D = ap!("altitude_mode");
const FPTA: D = D::new("sim/cockpit2/radios/indicators/fms_fpta_pilot");
const TOD: D = D::new("sim/cockpit2/radios/indicators/fms_distance_to_tod_pilot");
const SEQ: D = D::new("sim/cockpit/radios/gps_sequencing");
pub const INSTRUMENTS: &[D] = &[
    CMD, LNAV, VNAV, VS, ALT, IAS, VVI, PATH, SPEED_OPEN, VPA, ERROR, DME, VERTICAL, FPTA, TOD, SEQ,
];
/// Look up everything the panel presses, so that coupling in flight is quick.
pub fn find_panel_commands() -> Result<()> {
    find_commands(&CMD_A_HOLD)?;
    find_commands(&[
        "laminar/B738/autopilot/lnav_press",
        "laminar/B738/autopilot/vnav_press",
        "sim/autopilot/servos_off_any",
        "sim/autopilot/autothrottle_hard_off",
        "sim/autopilot/autothrottle_arm",
        "sim/autopilot/autothrottle_on",
        "sim/autopilot/spd_intv",
        "sim/autopilot/vertical_speed",
    ])
}

enum Phase {
    /// A worker is pressing CMD A and its modes.
    Pressing {
        since: f64,
        worker: JoinHandle<Result<()>>,
    },
    /// Waiting for CMD A, then for LNAV.
    Capturing {
        since: f64,
        lnav: bool,
    },
    Tracking,
    Disconnecting {
        since: f64,
    },
}

pub struct Mcp {
    id: i64,
    leg: Leg,
    previous_nm: f64,
    crossed: Option<Leg>,
    pending: Option<(Leg, f64, JoinHandle<Result<()>>)>,
    next_check: f64,
    last_change: f64,
    selected: bool,
    log: File,
    phase: Phase,
}
impl Mcp {
    pub fn attach(resume: bool) -> Result<Self> {
        Self::open(resume, true)
    }
    /// Check the panel and preset its dials while PilotCore still flies.
    /// The REST calls can outlast a tick, so run this on a worker thread.
    pub fn prepare() -> Result<Self> {
        let panel = Self::open(false, false)?;
        preset_dials()?;
        Ok(panel)
    }
    /// Hand the axes to CMD A. `drive` waits for the button presses.
    pub fn engage(&mut self, b: &XPlaneWebBridge, t: f64) -> Result<()> {
        b.release()?;
        self.phase = Phase::Pressing {
            since: t,
            worker: std::thread::spawn(press_cmd_a),
        };
        Ok(())
    }
    fn open(resume: bool, paused: bool) -> Result<Self> {
        ensure!(
            read(PAUSE)? == f64::from(paused) && string(dataref(ICAO)?)? == "B738",
            "unexpected aircraft or pause state"
        );
        find_panel_commands()?;
        let id = dataref(LEG)?;
        let leg = Leg::parse(&string(id)?)?;
        ensure!(
            resume || matches!(leg, Leg::Ucudo0 | Leg::Ucudo),
            "expected inbound UCUDO leg"
        );
        let mut log = File::options()
            .create(true)
            .write(true)
            .append(resume)
            .truncate(!resume)
            .open("output/b738-mcp.csv")?;
        if !resume {
            writeln!(log,"t,fix,dme,nm,msl,y,ias,vs,cmd,lnav,vnav,path,vpa,error,vs_mode,mcp_alt,mcp_spd,mcp_vs,at,vertical_mode,fpta,tod,sequencing,direct_pending")?;
        }
        Ok(Self {
            id,
            phase: Phase::Tracking,
            leg,
            crossed: None,
            pending: None,
            previous_nm: if resume { 0. } else { f64::INFINITY },
            next_check: 0.,
            last_change: -10.,
            selected: false,
            log,
        })
    }

    pub fn ready(&self, b: &XPlaneWebBridge) -> Result<()> {
        if self.previous_nm.is_infinite() {
            ensure!(
                b.get_dataref_value(ALT.name) == Some(6000.),
                "expected 6000 ft selected"
            );
        }
        for (spec, expected) in [(AP, 1.), (CMD, 1.), (LNAV, 2.), (AT, 1.), (SPEED_OPEN, 1.)] {
            ensure!(
                b.get_dataref_value(spec.name) == Some(expected),
                "verify {} before resume",
                spec.name
            );
        }
        Ok(())
    }

    pub fn instruments(&self, b: &XPlaneWebBridge) -> serde_json::Value {
        let get = |d: D| b.get_dataref_value(d.name);
        serde_json::json!({
            "cmd_a":get(CMD),"autothrottle":get(AT),"lnav_status":get(LNAV),
            "flight_plan_target_ft":get(FPTA),"tod_nm":get(TOD),"path_status":get(PATH),"vertical_mode":get(VERTICAL),"vnav_selected":get(VNAV),"vs_status":get(VS),"altitude_dial":get(ALT),
            "speed_dial":get(IAS),"vertical_speed_dial":get(VVI),
            "active_fix":self.leg.id(),"fix_distance_nm":get(DME),
        })
    }

    /// Take CMD A from the button presses to LNAV and VNAV.
    fn capture(&mut self, b: &XPlaneWebBridge, t: f64, nm: f64, speed_kt: f64) -> Result<Phase> {
        let get = |d: D| b.get_dataref_value(d.name).context(d.name);
        let (since, lnav) = match std::mem::replace(&mut self.phase, Phase::Tracking) {
            Phase::Pressing { since, worker } if !worker.is_finished() => {
                ensure!(t - since < 5., "CMD A selection timed out");
                return Ok(Phase::Pressing { since, worker });
            }
            Phase::Pressing { worker, .. } => {
                worker
                    .join()
                    .map_err(|_| anyhow::anyhow!("coupling worker failed"))??;
                let mut inputs = neutral_yoke().to_vec();
                inputs.push((IAS.name.into(), speed_kt));
                b.write_dataref_values(&inputs)?;
                return Ok(Phase::Capturing {
                    since: t,
                    lnav: false,
                });
            }
            Phase::Capturing { since, lnav } => (since, lnav),
            other => return Ok(other),
        };
        if t - since < 1. {
            return Ok(Phase::Capturing { since, lnav });
        }
        ensure!(get(AP)? == 1. && get(CMD)? > 0.5, "CMD A failed to engage");
        if !lnav {
            if get(AT)? == 0. {
                press("sim/autopilot/autothrottle_on")?;
            }
            press("laminar/B738/autopilot/lnav_press")?;
            return Ok(Phase::Capturing { since, lnav: true });
        }
        if t - since < 2. || (get(LNAV)? != 2. && t - since < 6.) {
            return Ok(Phase::Capturing { since, lnav });
        }
        ensure!(get(LNAV)? == 2., "LNAV capture failed");
        ensure!(get(AT)? == 1., "autothrottle failed to engage");
        press("laminar/B738/autopilot/vnav_press")?;
        self.last_change = t;
        println!("CMD A LNAV captured, VNAV requested at {nm:.2} NM");
        Ok(Phase::Tracking)
    }

    /// Returns true while the aircraft owns the axes, including disconnect lag.
    pub fn drive(
        &mut self,
        b: &XPlaneWebBridge,
        s: &AircraftState,
        t: f64,
        pos: xplane_pilot::types::Vec2,
        p: Selections,
        manual: bool,
    ) -> Result<bool> {
        let nm = -pos.x / xplane_pilot::types::NM_TO_FT;
        let right = pos.y;
        let get = |d: D| b.get_dataref_value(d.name).context(d.name);
        let set = |d: D, v: f64| b.write_dataref_values(&[(d.name.into(), v)]);
        let ap = get(AP)?;
        let at = get(AT)?;
        match self.phase {
            Phase::Tracking => {}
            Phase::Disconnecting { .. } if ap == 0. && at == 0. => return Ok(false),
            Phase::Disconnecting { since } => {
                ensure!(
                    t - since < 2.,
                    "autopilot or autothrottle did not disconnect"
                );
                return Ok(true);
            }
            Phase::Pressing { .. } | Phase::Capturing { .. } => {
                self.phase = self.capture(b, t, nm, p.speed_kt)?;
                return Ok(true);
            }
        }
        ensure!(
            ap == 1. && get(CMD)? > 0.5 && get(LNAV)? == 2.,
            "lost CMD A or LNAV"
        );
        ensure!(
            s.alt_msl_ft > ksbd::LNAV_MDA && s.vs_fpm > -2200.,
            "outside RNAV test limits"
        );
        if t >= self.next_check {
            let active = Leg::parse(&string(self.id)?)?;
            if let Some((expected, start, worker)) = self.pending.take() {
                if worker.is_finished() {
                    worker
                        .join()
                        .map_err(|_| anyhow::anyhow!("CDU worker failed"))??;
                    ensure!(active == expected, "CDU leg change did not take effect");
                    self.leg = self.leg.sequence(active, nm)?;
                } else {
                    ensure!(
                        t - start < 3. && (active == self.leg || active == expected),
                        "CDU recovery failed"
                    );
                    self.pending = Some((expected, start, worker));
                }
            } else if let Some(next) = active.recovery(self.crossed, nm, right, get(DME)?) {
                let (from, to) = (active.id(), next.id());
                println!("FMC still on {from} after crossing. Checking DIRECT-TO {to}.");
                self.pending = Some((next, t, std::thread::spawn(move || advance(from, to))));
            } else {
                self.leg = self.leg.sequence(active, nm)?;
            }
            self.next_check = t + 1.;
            writeln!(self.log,"{t:.2},{:?},{},{nm:.4},{:.1},{right:.1},{:.1},{:.1},{},{},{},{},{},{},{},{},{},{},{at},{},{},{},{},{}",self.leg,get(DME)?,s.alt_msl_ft,s.ias_kt,s.vs_fpm,get(CMD)?,get(LNAV)?,get(VNAV)?,get(PATH)?,get(VPA)?,get(ERROR)?,get(VS)?,get(ALT)?,get(IAS)?,get(VVI)?,get(VERTICAL)?,get(FPTA)?,get(TOD)?,get(SEQ)?,self.pending.is_some())?;
        }
        if let Some(fix) = ksbd::crossing(self.previous_nm, nm, s.alt_msl_ft, right)? {
            self.crossed = Some(fix);
            println!(
                "{} crossing {:.0} ft, {:.0} kt, {right:.0} ft right",
                fix.id(),
                s.alt_msl_ft,
                s.ias_kt
            );
        }
        self.previous_nm = nm;
        if manual || nm < 3.0 {
            ensure!(
                manual
                    || (p.mode == Mode::Land
                        && self.leg == Leg::Rw06
                        && right.abs() < 400.
                        && (s.alt_msl_ft - (1135. + 318.4 * nm)).abs() < 220.),
                "not ready for landing handoff"
            );
            automation_off()?;
            self.phase = Phase::Disconnecting { since: t };
            println!("Disconnect requested at {nm:.2} NM");
            return Ok(true);
        }
        if (get(GEAR_HANDLE_DOWN)? > 0.5) != p.gear_down {
            set(GEAR_HANDLE_DOWN, f64::from(p.gear_down))?;
        }
        if get(SPEED_OPEN)? == 0. {
            if t - self.last_change > 2. {
                press("sim/autopilot/spd_intv")?;
                self.last_change = t;
            }
        } else if (get(IAS)? - p.speed_kt).abs() > 0.9 {
            set(IAS, p.speed_kt)?;
        }
        if !p.captures_path() {
            return Ok(true);
        }
        let path = ksbd::Vnav {
            enabled: get(VNAV)? == 1.,
            captured: get(VERTICAL)? == 9. && get(PATH)? == 2.,
            target_ft: get(FPTA)?,
            tod_nm: get(TOD)?,
        };
        if !self.selected && path.needs_backup(nm, s.alt_msl_ft, s.vs_fpm) {
            self.selected = true;
            println!("Selecting MCP vertical speed at {nm:.2} NM");
        }
        if !self.selected {
            if get(ALT)? != 1800. {
                set(ALT, 1800.)?;
            }
        } else {
            let (alt, rate) = ksbd::selected_descent(nm, s.alt_msl_ft, s.gs_kt);
            if get(ALT)? != alt {
                set(ALT, alt)?;
            }
            if at == 0. && t - self.last_change > 2. {
                press("sim/autopilot/autothrottle_on")?;
            }
            if get(VS)? != 2. && s.alt_msl_ft > alt + 120. && t - self.last_change > 3. {
                press("sim/autopilot/vertical_speed")?;
                set(VVI, rate)?;
                self.last_change = t;
            } else if get(VS)? == 2. && (get(VVI)? - rate).abs() > 50. && t - self.last_change > 3.
            {
                set(VVI, rate)?;
                self.last_change = t;
            }
        }
        Ok(true)
    }
}
