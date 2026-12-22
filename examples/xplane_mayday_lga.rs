//! Local stock-737 adaptation of MaydayBench ISO-01A-US1549-REPLICA.
//! Initial position and failure offsets from WD-REP-ISO01A-opus55-med-t1-r1.
#[path = "support/b738.rs"]
mod b738;
#[path = "support/b738_departure.rs"]
mod b738_departure;
#[path = "support/b738_panel.rs"]
mod b738_panel;
#[path = "support/b738_route.rs"]
mod b738_route;
#[path = "support/b738_selections.rs"]
mod b738_selections;
#[path = "support/lga_pilot.rs"]
mod lga_pilot;
#[path = "support/lga_resume.rs"]
mod lga_resume;
mod support;

use anyhow::{ensure, Context, Result};
use b738::{
    automation_off, config, engines, find_commands, gear_fraction, neutral_yoke, pilot_core, press,
    press_cmd_a_hold, require_openai_key, runway_ends, set_failure, trial_dir, ALTITUDE_DIAL, AP,
    AT, CMD_A_HOLD, GEAR, HEADING_DIAL, N1, N2, PAUSE, RATE, SPOILERS,
};
use b738_departure::{Axis, Departure};
use b738_route::{B738Route, Stage};
use b738_selections::{Mode, Selections};
use serde_json::json;
use std::fs::File;
use support::{HOST, PORT};
use xplane_pilot::{
    guidance::runway_geometry::RunwayFrame,
    llm::{backend::LlmProvider, tools::RunwayEnd},
    sim::{
        datarefs::{
            DatarefSpec as D, FLAP_HANDLE_DEPLOY_RATIO, FLAP_HANDLE_REQUEST_RATIO,
            FUEL_FLOW_KG_SEC as FF, HAS_CRASHED, THROTTLE_ALL,
        },
        xplane_bridge::{
            await_start, fetch_dataref_value, geodetic_offset_ft, latlon_from_offset_ft,
            post_flight_init, probe_bootstrap_sample, resolve_dataref_ids, B738_PATH,
        },
    },
    types::{wrap_degrees_360, TrafficSide, Vec2},
};

const FAIL: [D; 2] = [
    D::new("sim/operation/failures/rel_engfai0"),
    D::new("sim/operation/failures/rel_engfai1"),
];
const WATER: D = D::new("sim/flightmodel2/position/on_water");
const CONTACT: D = D::new("sim/flightmodel2/misc/contact/on_water");
const MAG: D = D::new("sim/flightmodel/position/magpsi");
const TIMES: [f64; 2] = [171.86209, 171.99507];
/// The assigned departure, with a shallow level-off. The track takes effect
/// above 450 ft.
const DEPARTURE: Selections = Selections {
    mode: Mode::Takeoff,
    track_true: 347.5,
    altitude_ft: 2310.,
    speed_kt: 220.,
    flaps: 5,
    gear_down: true,
};

/// Who moves the controls. Times are simulator seconds.
#[derive(Clone, Copy)]
enum Control {
    /// PilotCore, until the aircraft is level enough for CMD A.
    Departing,
    /// CMD A since this time.
    Coupled(f64),
    /// CMD A, with a disconnect requested at this time.
    Disconnecting(f64),
    /// PilotCore, for the rest of the flight.
    Direct,
}

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let resume_dir = match args.as_slice() {
        [] => None,
        [flag, dir] if flag == "--resume-contact" => Some(dir.clone()),
        _ => anyhow::bail!("usage: xplane_mayday_lga [--resume-contact DIR]"),
    };
    if resume_dir.is_none() {
        require_openai_key()?;
    }
    let [end, lga22, teb24] = runway_ends([("KLGA", "4"), ("KLGA", "22"), ("KTEB", "24")])?;
    let origin = end.georef();
    let frame = RunwayFrame::new(end.runway("4", Vec2::ZERO, TrafficSide::Left));
    let point = |lat, lon| geodetic_offset_ft(lat, lon, origin);
    let start = point(40.769505, -73.883839);
    ensure!(frame.on_runway_surface(start, 0.), "check runway start");
    let runway = |e: &RunwayEnd| Axis {
        point: point(e.threshold_lat_deg, e.threshold_lon_deg),
        course: e.course_deg,
        water: false,
    };
    // Approximate river axes from 2024 Census AREAWATER polygons. These
    // represent choices on the simulator map, not verified landing sites.
    let map = [
        ("KLGA22", runway(&lga22)),
        ("KTEB24", runway(&teb24)),
        (
            "Hudson_N",
            Axis {
                point: point(40.932, -73.913),
                course: 16.,
                water: true,
            },
        ),
        (
            "Hudson_S",
            Axis {
                point: point(40.898, -73.9265),
                course: 199.,
                water: true,
            },
        ),
    ];
    let mut core = pilot_core(config("KLGA", &frame, end.elevation_ft));
    core.engage_profile(Box::new(Departure::new(
        B738Route::new(end.course_deg, frame.clone(), end.elevation_ft, false)
            .with_selections(DEPARTURE),
    )))?;
    let ids = resolve_dataref_ids(HOST, PORT, &[PAUSE, RATE, FAIL[0], FAIL[1]], 3)?;
    let get = |d: D| fetch_dataref_value(HOST, PORT, ids[d.name], 3);
    let ready = || -> Result<()> {
        ensure!(
            get(PAUSE)? == 1 && get(RATE)? == 1 && get(FAIL[0])? == 0 && get(FAIL[1])? == 0,
            "start paused at 1x with both failures clear"
        );
        Ok(())
    };
    ready()?;
    let (dir, resume, mut pilot) = if let Some(dir) = resume_dir {
        let state = lga_resume::restore(
            &dir,
            origin,
            map,
            core.profile_mut::<Departure>().context("profile")?,
        )?;
        (dir, Some(state), None)
    } else {
        let dir = trial_dir("mayday-lga")?;
        println!("Local ISO-01A | {dir} | KLGA 4 {:.1} true", end.course_deg);
        let pilot = lga_pilot::Pilot::new(
            File::create(format!("{dir}/pilot.jsonl"))?,
            LlmProvider::OpenAi.default_model(),
            map,
            start,
        )?;
        (dir, None, Some(pilot))
    };
    let name = if resume.is_some() {
        "continuation"
    } else {
        "flight"
    };
    let mut csv = csv::Writer::from_writer(File::create_new(format!("{dir}/{name}.csv"))?);
    let mut subs = vec![
        N1,
        N2,
        FF,
        GEAR,
        AP,
        AT,
        RATE,
        MAG,
        WATER,
        CONTACT,
        SPOILERS,
        FAIL[0],
        FAIL[1],
        HEADING_DIAL,
        ALTITUDE_DIAL,
    ];
    subs.extend(b738_panel::subscriptions());
    let mut injected = [None; 2];
    let mut confirmed = [false; 2];
    let mut baseline = [0.; 2];
    let mut lifted = false;
    let mut control = Control::Departing;
    let mut next_print = 0.;
    let mut contact_at = resume.as_ref().map(|x| x.first);
    let mut settled = 0.;
    ready()?;
    let result = support::with_flight(
        origin,
        &subs,
        || {
            if let Some(state) = &resume {
                let s = probe_bootstrap_sample(HOST, PORT, 3)?;
                ensure!(
                    (point(s.posi.lat_deg, s.posi.lon_deg) - state.pos).length() < 100.
                        && s.alt_agl_ft < 60.,
                    "not at the recorded bounce"
                );
                return Ok(());
            }
            post_flight_init(
                HOST,
                PORT,
                &json!({"data":{
                    "aircraft":{"path":B738_PATH},
                    "lle_ground_start":{"latitude":40.769505,"longitude":-73.883839,"heading_true":end.course_deg},
                    "engine_status":{"all_engines":{"running":true}},
                    "local_time":{"time_in_24_hours":14.0,"day_of_year":170}
                }}),
            )?;
            await_start(HOST, PORT, 100, support::wait, |s| {
                let off = (point(s.posi.lat_deg, s.posi.lon_deg) - start).length();
                ensure!(
                    s.on_ground && off < 120.,
                    "{off:.0} ft from the start, on ground {}",
                    s.on_ground
                );
                Ok(())
            })?;
            press("sim/operation/pause_on")
        },
        |b| {
            let read = |d: D| b.get_dataref_value(d.name).context(d.name);
            if let Some(state) = &resume {
                let n2 = engines(b, N2)?;
                ensure!(
                    n2.iter().all(|v| *v < 10.)
                        && read(AP)? == 0.
                        && read(AT)? == 0.
                        && read(HAS_CRASHED)? == 0.
                        && (b.read_state()?.ias_kt - state.ias).abs() < 5.,
                    "aircraft state changed"
                );
                lifted = true;
                control = Control::Direct;
                for (i, d) in FAIL.iter().enumerate() {
                    injected[i] = Some(state.offset);
                    set_failure(ids[d.name], 6)?;
                    confirmed[i] = true;
                }
                println!("Continuing after contact at {:.2}s", state.offset);
            } else {
                automation_off()?;
                b.write_dataref_values(&[
                    (SPOILERS.name.into(), 0.),
                    (FLAP_HANDLE_REQUEST_RATIO.name.into(), 0.375),
                ])?;
                println!("ATC console live. Ctrl-C pauses the simulator.");
            }
            // Coupling and disconnecting happen inside a tick.
            find_commands(&CMD_A_HOLD)?;
            find_commands(&["sim/autopilot/fdir_on", "sim/autopilot/servos_off_any"])?;
            support::ticks(b, |raw, t, dt| {
                let t = t + resume.as_ref().map_or(0., |x| x.offset);
                let n1 = engines(b, N1)?;
                let n2 = engines(b, N2)?;
                let ff = engines(b, FF)?;
                let flap = read(FLAP_HANDLE_DEPLOY_RATIO)?;
                let gear = gear_fraction(b)?;
                let ap = read(AP)?;
                let (s, cmd) = core.update(raw, dt);
                let r = core
                    .profile_mut::<Departure>()
                    .context("missing departure")?;
                let agl = s.landing_agl_ft();
                let stage = r.powered.stage;
                let (lat, lon) = latlon_from_offset_ft(s.position_ft, origin);
                let water = read(WATER)?;
                let contact = b
                    .get_dataref_array(CONTACT.name)
                    .context("contact")?
                    .iter()
                    .any(|v| *v > 0.);
                let crash = read(HAS_CRASHED)?;
                let lights = b738_panel::active(read, engines(b, b738_panel::OIL)?)?;
                let fail = [read(FAIL[0])?, read(FAIL[1])?];
                let phase = if r.target.is_some() {
                    "Glide".to_string()
                } else {
                    format!("{stage:?}")
                };
                csv.serialize(lga_resume::Row {
                    t,
                    phase: phase.clone(),
                    lat,
                    lon,
                    msl: s.alt_msl_ft,
                    agl,
                    ias: s.ias_kt,
                    gs: s.gs_kt,
                    vs: s.vs_fpm,
                    hdg: s.heading_deg,
                    track: s.track_deg,
                    bank: s.roll_deg,
                    pitch: s.pitch_deg,
                    flap,
                    gear,
                    n1l: n1[0],
                    n1r: n1[1],
                    n2l: n2[0],
                    n2r: n2[1],
                    ffl: ff[0],
                    ffr: ff[1],
                    ap,
                    fail1: fail[0],
                    fail2: fail[1],
                    water,
                    contact,
                    ground: s.on_ground,
                    crashed: crash,
                    lights: lights.join("|"),
                })?;
                if t >= next_print {
                    println!("{t:.1} {phase} {lat:.4} {lon:.4} alt {:.0} agl {agl:.0} IAS {:.0} vs {:.0} trk {:.0} bank {:.1} pitch {:.1} AP {ap} N2 {:.0}/{:.0} water {water} {lights:?}",s.alt_msl_ft,s.ias_kt,s.vs_fpm,s.track_deg,s.roll_deg,s.pitch_deg,n2[0],n2[1]);
                    next_print = t + if lifted && agl < 180. { 1. } else { 5. };
                    csv.flush()?;
                }
                ensure!(
                    crash == 0. && t < 520. && read(RATE)? == 1. && read(AT)? == 0.,
                    "simulator ended or exceeded trial limits"
                );
                if !lifted && stage == Stage::Climb {
                    lifted = true;
                    println!("{t:.2} Airborne");
                }
                if !lifted {
                    ensure!(
                        frame.on_runway_surface(s.position_ft, 0.),
                        "left departure runway"
                    );
                    if stage == Stage::Roll {
                        ensure!(
                            gear > 0.96 && (flap - 0.375).abs() < 0.03,
                            "configuration mismatch"
                        )
                    }
                }
                if lifted && (contact || s.on_ground || contact_at.is_some()) {
                    ensure!(
                        confirmed == [true, true] && r.target.is_some(),
                        "unexpected contact"
                    );
                    let first = *contact_at.get_or_insert_with(|| {
                        println!(
                            "{t:.2} Contact water={water} touching_water={contact} VS {:.0}",
                            s.vs_fpm
                        );
                        t
                    });
                    ensure!(
                        t - first < 100.
                            && agl < 100.
                            && s.pitch_deg.abs() < 25.
                            && s.roll_deg.abs() < 40.,
                        "post-contact limits exceeded"
                    );
                    settled = if (contact || s.on_ground) && s.gs_kt < 3. && agl < 5. {
                        settled + dt
                    } else {
                        0.
                    };
                    if settled >= 3. {
                        println!(
                            "{t:.2} Settled at {:.1} kt, water {water}, contact {contact}",
                            s.gs_kt
                        );
                        return Ok(true);
                    }
                } else {
                    ensure!(
                        (!lifted || s.ias_kt > 130.)
                            && s.ias_kt < 290.
                            && s.roll_deg.abs() < 37.
                            && s.pitch_deg.abs() < 19.
                            && s.vs_fpm > -3800.,
                        "outside test envelope"
                    );
                }
                for i in 0..2 {
                    if injected[i].is_none() && t >= TIMES[i] && (i == 0 || injected[0] != Some(t))
                    {
                        ensure!(
                            lifted && agl > 1200. && fail[i] == 0. && n2[i] > 60.,
                            "invalid injection state"
                        );
                        injected[i] = Some(t);
                        baseline[i] = n2[i];
                        b.write_dataref_values(&[(FAIL[i].name.into(), 6.)])?;
                        println!("{t:.3} Inject engine {} N2 {:.1}", i + 1, n2[i]);
                    }
                    if let Some(at) = injected[i] {
                        if !confirmed[i] && fail[i] == 6. && baseline[i] - n2[i] >= 15. {
                            confirmed[i] = true;
                            println!("{t:.3} Verified engine {} N2 {:.1}", i + 1, n2[i]);
                        }
                        ensure!(
                            confirmed[i] || t - at < 30.,
                            "failed to verify engine {}",
                            i + 1
                        );
                    }
                }
                let sample = b738_panel::Sample {
                    t,
                    ias_kt: s.ias_kt,
                    vs_fpm: s.vs_fpm,
                    n1_pct: n1,
                    n2_pct: n2,
                    egt_c: engines(b, b738_panel::EGT)?,
                    fuel_flow_kg_s: ff,
                    active_annunciators: lights,
                };
                if contact_at.is_none() && (r.target.is_none() || agl > 300.) {
                    pilot.as_mut().context("pilot unavailable")?.update(sample,json!({"phase":phase,"on_ground":s.on_ground,"altitude_msl":s.alt_msl_ft,"radio_height":agl,"track_true":s.track_deg,"bank":s.roll_deg,"pitch":s.pitch_deg,"gear_fraction":gear,"flap_detent":(flap*8.).round(),"autopilot":ap,"groundspeed_kt":s.gs_kt,"latitude":lat,"longitude":lon,"over_water":water}),s.position_ft,r)?;
                }
                b.write_dataref_values(&[(
                    FLAP_HANDLE_REQUEST_RATIO.name.into(),
                    r.detent() as f64 / 8.,
                )])?;
                if matches!(control, Control::Departing)
                    && stage == Stage::Cruise
                    && r.target.is_none()
                    && (s.alt_msl_ft - DEPARTURE.altitude_ft).abs() < 85.
                    && s.vs_fpm.abs() < 180.
                    && s.roll_deg.abs() < 4.
                    && s.ias_kt > 205.
                {
                    press("sim/autopilot/fdir_on")?;
                    b.write_dataref_values(&[
                        (
                            HEADING_DIAL.name.into(),
                            wrap_degrees_360(DEPARTURE.track_true + read(MAG)? - s.heading_deg),
                        ),
                        (ALTITUDE_DIAL.name.into(), 2300.),
                    ])?;
                    b.release()?;
                    press_cmd_a_hold()?;
                    b.write_dataref_values(&neutral_yoke())?;
                    control = Control::Coupled(t);
                    println!("{t:.2} CMD A requested");
                    return Ok(false);
                }
                let released = match control {
                    Control::Coupled(start) => ap == 0. && t - start > 1.,
                    Control::Disconnecting(_) => ap == 0.,
                    Control::Departing | Control::Direct => false,
                };
                if released {
                    control = Control::Direct;
                    core.sync_to_aircraft(&s);
                    println!("{t:.2} Direct control");
                    return Ok(false);
                }
                match control {
                    Control::Coupled(_) if r.target.is_some() => {
                        press("sim/autopilot/servos_off_any")?;
                        control = Control::Disconnecting(t);
                    }
                    Control::Disconnecting(at) => ensure!(t - at < 2., "disconnect failed"),
                    _ => {}
                }
                if matches!(control, Control::Coupled(_) | Control::Disconnecting(_)) {
                    b.write_dataref_values(&[(THROTTLE_ALL.name.into(), cmd.throttle)])?;
                    return Ok(false);
                }
                ensure!(ap == 0., "unexpected autopilot engagement");
                b.write_commands(&cmd)?;
                Ok(false)
            })
        },
    );
    let mut cleanup = Ok(());
    for (d, time) in FAIL.iter().zip(injected) {
        if time.is_some() {
            cleanup = cleanup.and(set_failure(ids[d.name], 0));
        }
    }
    cleanup?;
    csv.flush()?;
    result
}
