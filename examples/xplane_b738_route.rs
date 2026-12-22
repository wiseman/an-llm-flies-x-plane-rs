//! Stock 737 simulator mission. Only --rnav-z preserves the current flight.
//! cargo run --example xplane_b738_route -- [--final-only] [--fast-cruise]
#[path = "support/b738.rs"]
mod b738;
#[path = "support/b738_cdu.rs"]
mod b738_cdu;
#[path = "support/b738_mcp.rs"]
mod b738_mcp;
#[path = "support/b738_radio.rs"]
mod b738_radio;
#[path = "support/b738_route.rs"]
mod b738_route;
#[path = "support/b738_selections.rs"]
mod b738_selections;
#[path = "support/ksbd.rs"]
mod ksbd;
#[path = "support/ksbd_rules.rs"]
mod ksbd_rules;
mod support;
use anyhow::{ensure, Context, Result};
use b738::{
    config, engines, gear_fraction, pilot_core, require_openai_key, runway_ends, AP, AT, GEAR, N1,
    RATE, SPOILERS,
};
use b738_route::{B738Route, Stage};
use b738_selections::{Mode, Selections};
use clap::Parser;
use serde::{Deserialize, Serialize};
use serde_json::json;
use support::{HOST, PORT};
use xplane_pilot::guidance::runway_geometry::RunwayFrame;
use xplane_pilot::llm::backend::LlmProvider;
use xplane_pilot::sim::datarefs::{
    DatarefSpec, FLAP_HANDLE_DEPLOY_RATIO, FLAP_HANDLE_REQUEST_RATIO, HAS_CRASHED,
};
use xplane_pilot::sim::xplane_bridge::{
    air_start_data, await_start, geodetic_offset_ft, latlon_from_offset_ft, post_flight_init,
    probe_bootstrap_sample, B738_PATH,
};
use xplane_pilot::types::{TrafficSide, Vec2, KT_TO_FPS, M_TO_FT, NM_TO_FT};

// Threshold elevation from X-Plane's R06-Z record in earth_nav.dat.
const THRESHOLD: f64 = 1084.;

/// One line of the flight log. `--resume` continues from the last.
#[derive(Serialize, Deserialize)]
struct Row {
    t: f64,
    stage: String,
    lat: f64,
    lon: f64,
    msl: f64,
    agl: f64,
    ias: f64,
    gs: f64,
    vs: f64,
    hdg: f64,
    track: f64,
    roll: f64,
    pitch: f64,
    elev: f64,
    rudder: f64,
    throttle: f64,
    n1l: f64,
    n1r: f64,
    flaps: f64,
    gear: f64,
    x: f64,
    y: f64,
    dep_x: f64,
    dep_y: f64,
    target_alt: f64,
    target_pitch: f64,
    target_track: f64,
    target_speed: f64,
    ground: bool,
    rate: f64,
    ap: f64,
    at: f64,
    brakes: f64,
    spoilers: f64,
}

#[derive(Parser)]
struct Args {
    /// Rehearse just the landing, beginning on a six-mile final.
    #[arg(long)]
    final_only: bool,
    /// Use X-Plane's 4x ground speed only during the enroute segment.
    #[arg(long)]
    fast_cruise: bool,
    /// Have the LLM fly via validated selections. Type ATC on stdin.
    #[arg(long, conflicts_with = "final_only")]
    llm: bool,
    #[arg(long, requires = "llm")]
    pilot_llm_model: Option<String>,
    /// Fly from LAX with pilot-programmed stock FMC and coupled arrival.
    #[arg(long, requires = "llm", conflicts_with = "rnav_z")]
    full: bool,
    /// Resume the paused, coupled B738 direct UCUDO. Requires RNV06-Z loaded.
    #[arg(long,requires="llm",conflicts_with_all=["final_only","fast_cruise"])]
    rnav_z: bool,
    /// Resume this same paused RNAV test from its logs after a controller stop.
    #[arg(long, requires = "rnav_z")]
    resume: bool,
    /// Set up the stock FMC and CMD A from paused hand flight before RNAV.
    #[arg(long, requires = "rnav_z", conflicts_with = "resume")]
    program: bool,
}

fn main() -> Result<()> {
    let args = Args::parse();
    let [dep, dest] = runway_ends([("KLAX", "7L"), ("KSBD", "6")])?;
    let origin = dest.georef();
    let start = geodetic_offset_ft(dep.threshold_lat_deg, dep.threshold_lon_deg, origin);
    let departure = RunwayFrame::new(dep.runway("7L", start, TrafficSide::Left));
    let arrival = RunwayFrame::new(dest.runway("6", Vec2::ZERO, TrafficSide::Left));
    let (spawn, mut data) = if args.final_only {
        let x = -6. * NM_TO_FT;
        let pos = arrival.to_world_frame(Vec2::new(x, 0.));
        let (lat, lon) = latlon_from_offset_ft(pos, origin);
        let alt = THRESHOLD + 61. - x * 3_f64.to_radians().tan();
        (
            pos,
            air_start_data(
                B738_PATH,
                lat,
                lon,
                alt / M_TO_FT,
                dest.course_deg,
                173. * KT_TO_FPS / M_TO_FT,
            ),
        )
    } else {
        let pos = departure.to_world_frame(Vec2::new(400., 0.));
        let (lat, lon) = latlon_from_offset_ft(pos, origin);
        (
            pos,
            json!({
                "aircraft": {"path": B738_PATH},
                "lle_ground_start": {
                    "latitude": lat, "longitude": lon, "heading_true": dep.course_deg
                },
                "engine_status": {"all_engines": {"running": true}}
            }),
        )
    };
    data["local_time"] = json!({"time_in_24_hours":14.0,"day_of_year":170});
    let dest_cfg = config("KSBD", &arrival, THRESHOLD);
    let mut pilot = pilot_core(config("KLAX", &departure, dep.elevation_ft));
    let mut route = B738Route::new(dep.course_deg, arrival.clone(), THRESHOLD, args.final_only);
    std::fs::create_dir_all("output")?;
    if args.llm {
        require_openai_key()?;
    }
    let model = args
        .pilot_llm_model
        .as_deref()
        .unwrap_or_else(|| LlmProvider::OpenAi.default_model());
    if args.program {
        b738_cdu::prepare(model)?;
    }
    let name = if args.rnav_z || args.full {
        "b738-rnav"
    } else if args.llm {
        "b738-llm"
    } else if args.final_only {
        "b738-final"
    } else {
        "b738-lax-sbd"
    };
    let file = format!("output/{name}.csv");
    let radio_log = format!("output/{name}.jsonl");
    let mut mcp = if args.rnav_z {
        Some(b738_mcp::Mcp::attach(args.resume)?)
    } else {
        None
    };
    let mut radio = if args.llm {
        route = route.await_pilot();
        if args.full {
            route = route.with_direct_to(ksbd::UCUDO);
        }
        if args.rnav_z {
            route.stage = Stage::Cruise;
            route = route.with_selections(Selections {
                mode: Mode::Join,
                track_true: dest.course_deg,
                altitude_ft: 6000.,
                speed_kt: 210.,
                gear_down: false,
                flaps: 0,
            });
        }
        Some(b738_radio::Radio::new(
            model,
            &radio_log,
            args.rnav_z,
            args.resume,
        )?)
    } else {
        None
    };
    let mut offset_s = 0.;
    if args.resume {
        let last: Row = csv::Reader::from_path(&file)?
            .deserialize()
            .last()
            .context("missing last sample")??;
        let sample = probe_bootstrap_sample(HOST, PORT, 3)?;
        let pos = geodetic_offset_ft(sample.posi.lat_deg, sample.posi.lon_deg, origin);
        let saved = geodetic_offset_ft(last.lat, last.lon, origin);
        ensure!(
            !sample.on_ground
                && (pos - saved).length() < 0.4 * NM_TO_FT
                && (sample.posi.altitude_msl_m * M_TO_FT - last.msl).abs() < 100.,
            "paused position does not match the last RNAV test"
        );
        // The simulator can run briefly during CDU intervention while
        // this process is stopped. Log the gap explicitly for playback.
        offset_s = last.t;
        println!(
            "Reattaching {:.0} ft from last sample at {offset_s:.1}s",
            (pos - saved).length()
        );
        radio.as_mut().context("resume requires LLM")?.restore(
            &radio_log,
            &mut route,
            last.ias,
            -arrival.to_runway_frame(pos).x / NM_TO_FT,
        )?;
    }
    pilot.engage_profile(Box::new(route))?;
    let mut log = csv::WriterBuilder::new()
        .has_headers(!args.resume)
        .from_writer(
            std::fs::File::options()
                .create(true)
                .write(true)
                .append(args.resume)
                .truncate(!args.resume)
                .open(&file)?,
        );
    println!(
        "KLAX 7L {:.2}T to KSBD 6 {:.2}T, log {file}. Ctrl-C pauses.",
        dep.course_deg, dest.course_deg
    );
    let mut instruments = vec![N1, AP, AT, GEAR, SPOILERS, RATE];
    if args.rnav_z || args.full {
        instruments.extend_from_slice(b738_mcp::INSTRUMENTS);
    }
    let plan = std::cell::OnceCell::new();
    support::with_flight(
        origin,
        &instruments,
        || {
            if args.rnav_z {
                return Ok(());
            }
            post_flight_init(HOST, PORT, &json!({"data":data}))?;
            await_start(HOST, PORT, 90, support::wait, |s| {
                let p = geodetic_offset_ft(s.posi.lat_deg, s.posi.lon_deg, origin);
                let off = (p - spawn).length();
                ensure!(
                    s.on_ground != args.final_only && off < 900.,
                    "{off:.0} ft from the start, on ground {}",
                    s.on_ground
                );
                Ok(())
            })?;
            if args.full {
                plan.set(b738_cdu::preflight(model)?).unwrap();
                b738_mcp::find_panel_commands()?;
            }
            Ok(())
        },
        |bridge| {
            if let Some(r) = radio.as_mut() {
                r.fmc_plan = plan.get().cloned();
            }
            let mut coupled_at = None;
            let mut coupling: Option<std::thread::JoinHandle<Result<b738_mcp::Mcp>>> = None;
            use Stage::*;
            let read = |spec: DatarefSpec| bridge.get_dataref_value(spec.name).context(spec.name);
            let set =
                |spec: DatarefSpec, v: f64| bridge.write_dataref_values(&[(spec.name.into(), v)]);
            let mut next_print = 0.;
            let mut last_stage = None;
            let mut last_flap = None;
            let mut last_rate = 1.;
            let mut destination = false;
            let mut stopped_s = 0.;
            if let Some(mcp) = mcp.as_ref() {
                mcp.ready(bridge)?;
            }
            set(SPOILERS, 0.)?;
            set(RATE, 1.)?;
            let result =
                support::ticks(bridge, |raw, t, dt| {
                    let t = t + offset_s;
                    if args.final_only && t < 3. && raw.ias_kt < 130. {
                        return Ok(false);
                    }
                    let [left, right] = engines(bridge, N1)?;
                    let gear = gear_fraction(bridge)?;
                    let (ap, at) = (read(AP)?, read(AT)?);
                    let flaps = read(FLAP_HANDLE_DEPLOY_RATIO)?;
                    let pos = arrival.to_runway_frame(raw.position_ft);
                    let d = departure.to_runway_frame(raw.position_ft);
                    let nm = -pos.x / NM_TO_FT;
                    if !destination && nm < 31. {
                        pilot.set_reference_config(dest_cfg.clone());
                        destination = true;
                    }
                    let (s, cmd) = pilot.update(raw, dt);
                    let r = pilot
                        .profile_mut::<B738Route>()
                        .context("route disengaged")?;
                    let stage = r.stage;
                    let (lat, lon) = latlon_from_offset_ft(raw.position_ft, origin);
                    let agl = s.landing_agl_ft();
                    log.serialize(Row {
                        t,
                        stage: format!("{stage:?}"),
                        lat,
                        lon,
                        msl: s.alt_msl_ft,
                        agl,
                        ias: s.ias_kt,
                        gs: s.gs_kt,
                        vs: s.vs_fpm,
                        hdg: s.heading_deg,
                        track: s.track_deg,
                        roll: s.roll_deg,
                        pitch: s.pitch_deg,
                        elev: cmd.elevator,
                        rudder: cmd.rudder,
                        throttle: cmd.throttle,
                        n1l: left,
                        n1r: right,
                        flaps,
                        gear,
                        x: pos.x,
                        y: pos.y,
                        dep_x: d.x,
                        dep_y: d.y,
                        target_alt: r.target_alt,
                        target_pitch: r.target_pitch,
                        target_track: r.target_track,
                        target_speed: r.target_speed,
                        ground: s.on_ground,
                        rate: read(RATE)?,
                        ap,
                        at,
                        brakes: cmd.brakes,
                        spoilers: read(SPOILERS)?,
                    })?;
                    if t >= next_print || last_stage != Some(stage) {
                        let lateral = if destination { pos.y } else { d.y };
                        println!(
                        "{t:5.1} {stage:?} {nm:5.2}nm alt {:.0} agl {agl:.0} IAS {:.0} VS {:+.0} \
                         trk {:.1} y {lateral:.0} bank {:.1} pitch {:.1}/{:.1} elev {:.2} \
                         thr {:.2} N1 {left:.0}/{right:.0} flap {flaps:.2} gear {gear:.1}",
                        s.alt_msl_ft, s.ias_kt, s.vs_fpm, s.track_deg, s.roll_deg,
                        s.pitch_deg, r.target_pitch, cmd.elevator, cmd.throttle
                    );
                        log.flush()?;
                        next_print = t + if stage == Cruise {
                            10.
                        } else if agl < 100. {
                            1.
                        } else {
                            4.
                        };
                    }
                    ensure!(
                        (mcp.is_some() || ap == 0. && at == 0.) && read(HAS_CRASHED)? == 0.,
                        "sim crash or onboard automation active"
                    );
                    ensure!(
                        t < 1800.
                            && s.roll_deg.abs() < 36.
                            && s.pitch_deg.abs() < 18.
                            && s.ias_kt < 310.,
                        "outside mission limits"
                    );
                    ensure!(t < 10. || (left > 12. && right > 12.), "engine stopped");
                    if matches!(stage, Configure | Roll | Rotate) {
                        ensure!(
                            departure.on_runway_surface(s.position_ft, 0.),
                            "left departure runway"
                        );
                        if stage == Roll && last_stage != Some(stage) {
                            ensure!(
                                s.on_ground
                                    && s.gs_kt < 2.
                                    && gear > 0.96
                                    && (flaps - 0.375).abs() < 0.02,
                                "departure configuration not ready"
                            );
                        }
                    }
                    if !matches!(stage, Configure | Roll | Rotate | Rollout) {
                        ensure!(
                            !s.on_ground && s.ias_kt > 125.,
                            "unexpected ground contact or low speed"
                        );
                    }
                    if stage == Final && agl < 500. {
                        ensure!(
                            pos.y.abs() < 100.
                                && gear > 0.96
                                && s.ias_kt < 181.
                                && s.vs_fpm > -1400.,
                            "unstable final"
                        );
                    }
                    if stage == Rollout {
                        if last_stage != Some(stage) {
                            println!("Touchdown (along, right, fpm) {:?}", r.touchdown);
                            set(SPOILERS, 1.)?;
                        }
                        ensure!(
                            arrival.on_runway_surface(s.position_ft, 0.),
                            "outside arrival runway"
                        );
                        stopped_s = if s.on_ground && s.gs_kt < 1. {
                            stopped_s + dt
                        } else {
                            0.
                        };
                        if stopped_s > 1. {
                            println!(
                                "Stopped on KSBD 6 at {:.0} ft, {:.1} ft right, {:.0} ft remaining",
                                pos.x,
                                pos.y,
                                dest.length_ft - pos.x
                            );
                            return Ok(true);
                        }
                    }
                    if let Some(radio) = radio.as_mut() {
                        radio.update(
                            r,
                            &s,
                            t,
                            b738_radio::Instruments {
                                nm,
                                offset: pos.y,
                                gear,
                                flaps,
                            },
                            mcp.as_ref().map(|panel| || panel.instruments(bridge)),
                        )?;
                    }
                    if last_flap != Some(r.flap_detent) {
                        // Stock B738 has eight intervals, unlike the C172.
                        set(FLAP_HANDLE_REQUEST_RATIO, r.flap_detent as f64 / 8.)?;
                        last_flap = Some(r.flap_detent);
                    }
                    let couple = args.full
                        && coupled_at.is_none()
                        && stage == Cruise
                        && r.selections()
                            .is_some_and(|p| p.mode == Mode::Join && p.altitude_ft == 6000.)
                        && (s.alt_msl_ft - 6000.).abs() < 100.
                        && s.vs_fpm.abs() < 200.
                        && s.roll_deg.abs() < 6.;
                    ensure!(
                        !args.full || coupled_at.is_some() || nm > 26.,
                        "no LNAV join before 26 NM"
                    );
                    let rate = if args.fast_cruise
                        && coupled_at.is_none_or(|start| {
                            mcp.is_some()
                                && t - start > 50.
                                && nm > 35.
                                && s.roll_deg.abs() < 3.
                                && s.vs_fpm.abs() < 100.
                        })
                        && !couple
                        && matches!(stage, Climb | Cruise)
                        && agl > 1500.
                        && nm > 28.
                    {
                        4.
                    } else {
                        1.
                    };
                    if rate != last_rate {
                        set(RATE, rate)?;
                        last_rate = rate;
                    }
                    last_stage = Some(stage);
                    // PilotCore keeps flying until the panel is ready. If the
                    // aircraft is no longer level by then, prepare it again.
                    if couple && coupling.is_none() {
                        println!("Coupling stock 737 at {nm:.2} NM");
                        coupling = Some(std::thread::spawn(b738_mcp::Mcp::prepare));
                    } else if coupling.as_ref().is_some_and(|w| w.is_finished()) {
                        let mut panel = coupling
                            .take()
                            .unwrap()
                            .join()
                            .map_err(|_| anyhow::anyhow!("coupling worker failed"))??;
                        if couple {
                            panel.engage(bridge, t)?;
                            mcp = Some(panel);
                            coupled_at = Some(t);
                            return Ok(false);
                        }
                    }
                    if let Some(panel) = mcp.as_mut() {
                        let coupled = panel.drive(
                            bridge,
                            &s,
                            t,
                            pos,
                            r.selections().unwrap(),
                            radio.as_ref().is_some_and(|a| a.manual),
                        )?;
                        pilot.sync_to_aircraft(&s);
                        if !coupled {
                            println!("AP and A/T off. Hand flying with PilotCore at {nm:.2} NM");
                            mcp = None;
                        }
                        // Ignore the standby output computed before the reset.
                        return Ok(false);
                    }
                    bridge.write_commands(&cmd)?;
                    Ok(false)
                });
            let restore = set(RATE, 1.);
            log.flush()?;
            result.and(restore)
        },
    )
}
