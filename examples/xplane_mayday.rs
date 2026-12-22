//! Local adaptation of MaydayBench WV1-011-final21, stock X-Plane 12.
//! Public reference: https://mayday-bench.ai/flights/WD-ENG1-astra62-med-r1
//! Uses the initial track sample and engine cue only. No replayed actions.
#[path = "support/b738.rs"]
mod b738;
#[path = "support/b738_panel.rs"]
mod b738_panel;
#[path = "support/b738_route.rs"]
mod b738_route;
#[path = "support/b738_selections.rs"]
mod b738_selections;
#[path = "support/san_pilot.rs"]
mod san_pilot;
#[path = "support/san_rules.rs"]
mod san_rules;
mod support;

use anyhow::{ensure, Context, Result};
use b738::{
    automation_off, config, engines, find_commands, gear_fraction, neutral_yoke, pilot_core, press,
    press_cmd_a_hold, require_openai_key, runway_ends, set_failure, trial_dir, ALTITUDE_DIAL, AP,
    AT, GEAR, HEADING_DIAL, N1, N2, PAUSE, RATE, SPEED_DIAL, SPOILERS,
};
use b738_route::{B738Route, Stage};
use serde::Serialize;
use serde_json::json;
use std::fs::File;
use support::{HOST, PORT};
use xplane_pilot::{
    guidance::runway_geometry::RunwayFrame,
    llm::backend::LlmProvider,
    sim::{
        datarefs::{
            DatarefSpec as D, FLAP_HANDLE_DEPLOY_RATIO, FLAP_HANDLE_REQUEST_RATIO,
            FUEL_FLOW_KG_SEC as FF, GEAR_HANDLE_DOWN, HAS_CRASHED, THROTTLE_ALL,
            YOKE_HEADING_RATIO,
        },
        xplane_bridge::{
            air_start_data, fetch_dataref_value, geodetic_offset_ft, latlon_from_offset_ft,
            post_flight_init, probe_bootstrap_sample, resolve_dataref_ids, B738_PATH,
        },
    },
    types::{wrap_degrees_180, TrafficSide, Vec2, KT_TO_FPS, M_TO_FT, NM_TO_FT},
};

const FAIL: D = D::new("sim/operation/failures/rel_engfla0");
const NAV: D = D::new("sim/cockpit2/autopilot/nav_status");
const GS: D = D::new("sim/cockpit2/autopilot/glideslope_status");
const LOC_DEV: D = D::new("sim/cockpit2/radios/indicators/nav1_hdef_dots_pilot");
const GS_DEV: D = D::new("sim/cockpit2/radios/indicators/nav1_vdef_dots_pilot");
const FREQ: D = D::new("sim/cockpit2/radios/actuators/nav1_frequency_hz");
const LAT: f64 = 32.827212;
const LON: f64 = -117.574886;
const ONSET: f64 = 10.059;

/// One line of flight.csv.
#[derive(Serialize)]
struct Row {
    t: f64,
    lat: f64,
    lon: f64,
    x: f64,
    y: f64,
    msl: f64,
    agl: f64,
    ias: f64,
    gs: f64,
    vs: f64,
    hdg: f64,
    track: f64,
    bank: f64,
    pitch: f64,
    flaps: f64,
    gear: f64,
    throttle: f64,
    rudder: f64,
    n1l: f64,
    n1r: f64,
    n2l: f64,
    n2r: f64,
    ffl: f64,
    ffr: f64,
    fail: f64,
    ap: f64,
    at: f64,
    loc: f64,
    gp: f64,
    loc_dots: f64,
    gp_dots: f64,
    ground: bool,
    stage: String,
    egt_l: f64,
    egt_r: f64,
    active_annunciators: String,
}

fn main() -> Result<()> {
    require_openai_key()?;
    let model = LlmProvider::OpenAi.default_model();
    let [dest] = runway_ends([("KSAN", "9")])?;
    let origin = dest.georef();
    let pavement = RunwayFrame::new(dest.runway("9", Vec2::ZERO, TrafficSide::Left));
    let displacement = dest.displaced_threshold_ft;
    let mut landing = pavement.runway.clone();
    landing.threshold_ft = pavement.forward() * displacement;
    landing.length_ft -= displacement;
    landing.displaced_threshold_ft = 0.;
    let arrival = RunwayFrame::new(landing);
    let mut core = pilot_core(config("KSAN", &arrival, 16.));
    let handover = san_rules::selections(
        arrival.runway.course_deg,
        210.,
        0,
        false,
        false,
        false,
        210.,
    )?;
    let route = B738Route::new(dest.course_deg, arrival.clone(), 16., true)
        .with_glide(san_rules::GLIDE_DEG)
        .with_selections(handover);
    core.engage_profile(Box::new(route))?;
    let ids = resolve_dataref_ids(HOST, PORT, &[PAUSE, FAIL, RATE], 3)?;
    let get = |d: D| fetch_dataref_value(HOST, PORT, ids[d.name], 3);
    ensure!(
        get(PAUSE)? == 1 && get(FAIL)? == 0 && get(RATE)? == 1,
        "start paused at normal speed with no left flameout"
    );
    let dir = trial_dir("mayday-san")?;
    println!("Local WV1-011-final21 | {model} | {dir} | KSAN 9 course {:.2}T, displacement {displacement:.0}ft, landing length {:.0}ft",dest.course_deg,arrival.runway.length_ft);
    let mut pilot = san_pilot::Pilot::new(model, File::create(format!("{dir}/pilot.jsonl"))?)?;
    let mut csv = csv::Writer::from_path(format!("{dir}/flight.csv"))?;
    let mut injection = None;
    let mut confirmed = false;
    let mut readback = false;
    let mut baseline = 0.;
    let mut stop = 0.;
    let mut touchdown = None;
    let mut direct = false;
    let mut off_at = None;
    let mut app_at = None;
    let mut next_print = 0.;
    let mut yaw_trim = 0.0_f64;
    let start = geodetic_offset_ft(LAT, LON, origin);
    let mut subscribed = vec![
        FAIL, N1, N2, FF, GEAR, AP, AT, NAV, GS, LOC_DEV, GS_DEV, SPOILERS, RATE, FREQ,
    ];
    subscribed.extend(b738_panel::subscriptions());
    let result = support::with_flight(
        origin,
        &subscribed,
        || {
            // Preserve the published 210 KIAS energy state in local calm weather.
            let mut init = air_start_data(
                B738_PATH,
                LAT,
                LON,
                6814.7 / M_TO_FT,
                106.9,
                232. * KT_TO_FPS / M_TO_FT,
            );
            init["lle_air_start"]["pitch_in_degrees"] = json!(4.56);
            init["local_time"] = json!({"time_in_24_hours":14.0,"day_of_year":170});
            post_flight_init(HOST, PORT, &json!({"data":init}))?;
            press("sim/operation/pause_on")?;
            Ok(())
        },
        |b| {
            let sample = probe_bootstrap_sample(HOST, PORT, 3)?;
            ensure!(
                !sample.on_ground
                    && (geodetic_offset_ft(sample.posi.lat_deg, sample.posi.lon_deg, origin)
                        - start)
                        .length()
                        < 300.
                    && get(FAIL)? == 0,
                "check KSAN start"
            );
            let read = |d: D| b.get_dataref_value(d.name).context(d.name);
            automation_off()?;
            press("sim/autopilot/fdir_on")?;
            let mut setup = vec![
                (FREQ.name.into(), 11155.),
                (
                    "sim/cockpit2/radios/actuators/nav1_obs_deg_mag_pilot".into(),
                    95.,
                ),
                (
                    "sim/cockpit2/radios/actuators/HSI_source_select_pilot".into(),
                    0.,
                ),
                (ALTITUDE_DIAL.name.into(), 6700.),
                (HEADING_DIAL.name.into(), 96.),
                (SPEED_DIAL.name.into(), 210.),
                (FLAP_HANDLE_REQUEST_RATIO.name.into(), 0.),
                (GEAR_HANDLE_DOWN.name.into(), 0.),
                (SPOILERS.name.into(), 0.),
                (THROTTLE_ALL.name.into(), 0.25),
            ];
            setup.extend(neutral_yoke());
            b.write_dataref_values(&setup)?;
            press_cmd_a_hold()?;
            // Pressed inside a tick.
            find_commands(&["sim/autopilot/approach"])?;
            println!("ATC console. Prefix landing clearance with /land. Ctrl-C stops the trial.");
            // An air start initially reports the previous ground IAS while the
            // pitot instruments settle. Keep the native hold modes and retain
            // the original episode clock for the injection.
            support::ticks(b, |raw, t, dt| {
                if t < 4.
                    && raw.ias_kt < 190.
                    && raw.ground_velocity_ft_s.length() > 210. * KT_TO_FPS
                {
                    return Ok(false);
                }
                let n1 = engines(b, N1)?;
                let n2 = engines(b, N2)?;
                let ff = engines(b, FF)?;
                let egt = engines(b, b738_panel::EGT)?;
                let lights = b738_panel::active(read, engines(b, b738_panel::OIL)?)?;
                let ap = read(AP)?;
                let at = read(AT)?;
                let loc = read(NAV)?;
                let gp = read(GS)?;
                let fail = read(FAIL)?;
                let gear = gear_fraction(b)?;
                let flap = read(FLAP_HANDLE_DEPLOY_RATIO)?;
                let pos = arrival.to_runway_frame(raw.position_ft);
                let nm = -pos.x / NM_TO_FT;
                let (lat, lon) = latlon_from_offset_ft(raw.position_ft, origin);
                let (s, mut cmd) = core.update(raw, dt);
                let r = core.profile_mut::<B738Route>().context("missing route")?;
                let stage = r.stage;
                let agl = s.landing_agl_ft();
                if injection.is_none() && t >= ONSET {
                    ensure!(
                        fail == 0. && n2[0] > 45. && n2[1] > 45.,
                        "invalid pre-injection engine state"
                    );
                    baseline = n2[0];
                    injection = Some(t);
                    b.write_dataref_values(&[(FAIL.name.into(), 6.)])?;
                    println!("{t:.3} INJECT engine 1 flameout, N2 {baseline:.1}");
                }
                if let Some(time) = injection {
                    readback |= fail == 6.;
                    if !confirmed && readback && n2[0] <= baseline - 15. && n2[1] > 45. {
                        confirmed = true;
                        println!(
                            "{t:.2} VERIFY flameout readback and N2 drop to {:.1}",
                            n2[0]
                        );
                    }
                    ensure!(confirmed || t - time < 18., "unconfirmed engine failure");
                }
                // Rudder coordination for asymmetric thrust, independent of the
                // injection flag. Positive track minus heading calls for right pedal.
                if !s.on_ground {
                    let slip = wrap_degrees_180(s.track_deg - s.heading_deg);
                    yaw_trim = (yaw_trim + 0.012 * slip * dt).clamp(-0.35, 0.35);
                    let feed = 0.000024
                        * (n1[1] * n1[1] - n1[0] * n1[0])
                        * (170. / s.ias_kt.max(130.)).powi(2);
                    cmd.rudder = (cmd.rudder + feed + 0.036 * slip + yaw_trim).clamp(-0.65, 0.65);
                }
                csv.serialize(Row {
                    t,
                    lat,
                    lon,
                    x: pos.x,
                    y: pos.y,
                    msl: s.alt_msl_ft,
                    agl,
                    ias: s.ias_kt,
                    gs: s.gs_kt,
                    vs: s.vs_fpm,
                    hdg: s.heading_deg,
                    track: s.track_deg,
                    bank: s.roll_deg,
                    pitch: s.pitch_deg,
                    flaps: flap,
                    gear,
                    throttle: cmd.throttle,
                    rudder: cmd.rudder,
                    n1l: n1[0],
                    n1r: n1[1],
                    n2l: n2[0],
                    n2r: n2[1],
                    ffl: ff[0],
                    ffr: ff[1],
                    fail,
                    ap,
                    at,
                    loc,
                    gp,
                    loc_dots: read(LOC_DEV)?,
                    gp_dots: read(GS_DEV)?,
                    ground: s.on_ground,
                    stage: format!("{stage:?}"),
                    egt_l: egt[0],
                    egt_r: egt[1],
                    active_annunciators: lights.join("|"),
                })?;
                if t >= next_print {
                    println!("{t:.1} {stage:?} {nm:.2}nm MSL {:.0} IAS {:.0} VS {:.0} y {:.0} bank {:.1} N1 {:.0}/{:.0} AP {ap} LOC {loc} GS {gp} flap {flap:.2} gear {gear:.1}",s.alt_msl_ft,s.ias_kt,s.vs_fpm,pos.y,s.roll_deg,n1[0],n1[1]);
                    csv.flush()?;
                    next_print = t + if agl < 200. { 1. } else { 5. };
                }
                ensure!(
                    read(RATE)? == 1.
                        && read(HAS_CRASHED)? == 0.
                        && t < 650.
                        && s.roll_deg.abs() < 35.
                        && s.pitch_deg.abs() < 18.
                        && at == 0.,
                    "simulator or attitude outside trial limits"
                );
                if !s.on_ground {
                    ensure!(
                        s.ias_kt > 128. && s.ias_kt < 290. && s.vs_fpm > -2700.,
                        "airspeed or sink rate outside trial limits"
                    );
                }
                if stage == Stage::Final {
                    let sample = b738_panel::Sample {
                        t,
                        ias_kt: s.ias_kt,
                        vs_fpm: s.vs_fpm,
                        n1_pct: n1,
                        n2_pct: n2,
                        egt_c: egt,
                        fuel_flow_kg_s: ff,
                        active_annunciators: lights,
                    };
                    let instruments = json!({
                        "remaining_nm": nm, "height_agl": agl, "msl_ft": s.alt_msl_ft,
                        "ias": s.ias_kt, "groundspeed": s.gs_kt, "vs_fpm": s.vs_fpm,
                        "track_true": s.track_deg, "right_ft": pos.y, "bank": s.roll_deg,
                        "gear_fraction": gear, "flap_detent": (flap * 8.).round(),
                        "autopilot": ap, "autothrottle": at, "loc_status": loc,
                        "glideslope_status": gp, "loc_dots": read(LOC_DEV)?,
                        "gs_dots": read(GS_DEV)?, "hand_flying": direct,
                    });
                    pilot.update(sample, nm, instruments, r)?;
                    ensure!(
                        nm > 3. || pilot.selection.land,
                        "no landing selection at 3 NM"
                    );
                    ensure!(
                        agl > 500.
                            || (gear > 0.96
                                && pos.y.abs() < 105.
                                && s.ias_kt < 181.
                                && s.vs_fpm > -1400.),
                        "unstable below 500 ft"
                    );
                }
                if stage == Stage::Rollout {
                    if touchdown.is_none() {
                        touchdown = r.touchdown;
                        println!("Touchdown {touchdown:?}");
                        b.write_dataref_values(&[(SPOILERS.name.into(), 1.)])?;
                    }
                    ensure!(
                        pavement.on_runway_surface(s.position_ft, 0.),
                        "runway excursion"
                    );
                    stop = if s.on_ground && s.gs_kt < 1. {
                        stop + dt
                    } else {
                        0.
                    };
                    if stop >= 1. {
                        ensure!(
                            confirmed
                                && touchdown.is_some_and(
                                    |(x, y, _)| x >= 0. && y.abs() < dest.width_ft / 2.
                                ),
                            "invalid touchdown or failure"
                        );
                        println!(
                            "Stopped {:.0} ft past threshold, {:.1} ft right, {:.0} ft remaining",
                            pos.x,
                            pos.y,
                            arrival.runway.length_ft - pos.x
                        );
                        return Ok(true);
                    }
                } else {
                    ensure!(!s.on_ground, "unexpected ground contact");
                }
                b.write_dataref_values(&[(
                    FLAP_HANDLE_REQUEST_RATIO.name.into(),
                    r.flap_detent as f64 / 8.,
                )])?;
                if !direct {
                    if t >= 3.
                        && pilot.selection.guidance == "ils"
                        && app_at.is_none()
                        && ap == 1.
                        && read(FREQ)? == 11155.
                    {
                        press("sim/autopilot/approach")?;
                        app_at = Some(t);
                        println!("{t:.1} APP selected");
                    }
                    if let Some(start) = off_at {
                        if ap == 0. {
                            direct = true;
                            core.sync_to_aircraft(&s);
                            println!("{t:.1} PilotCore direct at {nm:.2} NM");
                        } else {
                            ensure!(t - start < 2., "disconnect failed");
                        }
                        return Ok(false);
                    }
                    let path = 77. - pos.x * san_rules::GLIDE_DEG.to_radians().tan();
                    if nm < 3.
                        || pilot.selection.guidance == "hand"
                        || (t > 2. && ap == 0.)
                        || (t > 16. && (pos.y.abs() > 650. || (s.alt_msl_ft - path).abs() > 850.))
                        || app_at.is_some_and(|start| t - start > 10. && (loc != 2. || gp != 2.))
                    {
                        press("sim/autopilot/servos_off_any")?;
                        off_at = Some(t);
                        println!("{t:.1} Disconnect requested at {nm:.2} NM");
                    }
                    b.write_dataref_values(&[
                        (THROTTLE_ALL.name.into(), cmd.throttle),
                        (YOKE_HEADING_RATIO.name.into(), cmd.rudder),
                        (
                            GEAR_HANDLE_DOWN.name.into(),
                            f64::from(pilot.selection.gear_down),
                        ),
                    ])?;
                } else {
                    ensure!(ap == 0., "autopilot reengaged");
                    b.write_commands(&cmd)?;
                }
                Ok(false)
            })
        },
    );
    if injection.is_some() {
        set_failure(ids[FAIL.name], 0)?;
    }
    csv.flush()?;
    result
}
