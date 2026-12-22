//! X-Plane 12 stock CDU only. Validate the displayed approach and constraints
//! before EXEC. CDU pages can be stale while paused; reread via a page change.
use super::{
    b738::{
        automation_off, dataref, forced_call, press, press_cmd_a_hold, ALTITUDE_DIAL, AP,
        HEADING_DIAL, ICAO, LEG, LNAV, PAUSE, RATE, SPEED_DIAL, SPEED_OPEN, YOKE,
    },
    support::{wait, HOST, PORT},
};
use anyhow::{ensure, Context, Result};
use serde_json::{json, Value};
use std::{collections::HashMap, fs::File, io::Write, sync::OnceLock, time::Duration};
use xplane_pilot::llm::{backend::ToolDef, openai::OpenAiBackend};
use xplane_pilot::sim::{
    datarefs::{DatarefSpec as D, IAS_KT, ON_GROUND_ANY, PARKING_BRAKE_RATIO},
    xplane_bridge::{
        fetch_dataref_bytes, fetch_dataref_value, resolve_dataref_ids, write_dataref_value,
    },
};

/// `load_plan` starts this file. Later steps append to it.
const LOG: &str = "output/b738-cdu.jsonl";
fn note(entry: Value) -> Result<()> {
    let mut log = File::options().append(true).open(LOG)?;
    writeln!(log, "{entry}")?;
    Ok(())
}

/// Separate cockpit tasks from ATC. The model sees the actual CDU pages and
/// may decline an entry. A host-side interlock validates before any keypress.
fn ask(model: &str, name: &str, task: &str, pages: &Value, fields: Value) -> Result<Value> {
    let required: Vec<_> = fields.as_object().unwrap().keys().collect();
    let tool = ToolDef {
        name: name.into(),
        description: task.into(),
        parameters: json!({
            "type":"object","additionalProperties":false,"properties":fields,"required":required
        }),
    };
    const PREFLIGHT: &str = "You are Pacific 738's pilot in X-Plane. Prepare KLAX to KSBD at 6000 ft. Expect the RNAV (GPS) Z runway 6 approach via UCUDO, no STAR. Chart check: UCUDO at or above 4000, WIDAD at or above 3300, 3 degree final to RW06. Use the supplied CDU displays. Call the provided tool once, or decline if inconsistent. No ATC transmission or descent authorization during setup.";
    let arguments = forced_call(&OpenAiBackend::new(model), PREFLIGHT, pages, tool, 25)
        .map_err(|_| anyhow::anyhow!("pilot CDU request failed"))?
        .with_context(|| format!("pilot declined {name}"))?;
    let reply = serde_json::from_str(&arguments)?;
    println!("PILOT {name} {reply}");
    note(json!({"model":model,"pages":pages,"tool":name,"arguments":reply}))?;
    Ok(reply)
}

fn bytes(id: i64) -> Result<Vec<u8>> {
    fetch_dataref_bytes(HOST, PORT, id, 2)
}
pub fn string(id: i64) -> Result<String> {
    Ok(String::from_utf8_lossy(&bytes(id)?)
        .trim_matches('\0')
        .trim()
        .to_string())
}
pub fn read(d: D) -> Result<f64> {
    fetch_dataref_value(HOST, PORT, dataref(d)?, 2)?
        .as_f64()
        .context(d.name)
}
pub fn set(d: D, v: f64) -> Result<()> {
    write_dataref_value(HOST, PORT, dataref(d)?, v, 2)
}

fn keys(sequence: &str) -> Result<()> {
    for key in sequence.split_whitespace() {
        press(&format!("sim/FMS/{key}"))?;
        wait(Duration::from_millis(70))?;
    }
    wait(Duration::from_millis(150))?;
    Ok(())
}
macro_rules! lines {
    ($($n:literal),*) => {[$(D::new(concat!("sim/cockpit2/radios/indicators/fms_cdu1_text_line",$n))),*]};
}
fn screen() -> Result<String> {
    let lines = lines!(0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13);
    static IDS: OnceLock<HashMap<String, i64>> = OnceLock::new();
    let ids = match IDS.get() {
        Some(ids) => ids,
        None => {
            let ids = resolve_dataref_ids(HOST, PORT, &lines, 2)?;
            IDS.get_or_init(|| ids)
        }
    };
    let rows = lines
        .iter()
        .map(|d| string(ids[d.name]))
        .collect::<Result<Vec<_>>>()?;
    Ok(rows.join("\n"))
}
/// Check the displayed page and return it.
fn expect(rows: &[(usize, &str)]) -> Result<String> {
    let page = screen()?;
    for &(i, text) in rows {
        ensure!(
            page.lines().nth(i).unwrap_or_default().contains(text),
            "expected {text} on CDU line {i}\n{page}"
        );
    }
    Ok(page)
}
/// Force a short instrument refresh while setting up a paused flight.
fn refresh(ms: u64) -> Result<()> {
    press("sim/operation/pause_off")?;
    let waited = wait(Duration::from_millis(ms));
    press("sim/operation/pause_on")?;
    waited?;
    ensure!(read(PAUSE)? == 1., "pause not confirmed");
    Ok(())
}

/// Let the CDU act on an entry. A paused simulator needs a short run.
fn settle(paused: bool, ms: u64) -> Result<()> {
    if paused {
        refresh(ms)
    } else {
        wait(Duration::from_millis(ms))
    }
}

/// Flight director on, present heading and 6000 ft selected.
pub fn preset_dials() -> Result<()> {
    press("sim/autopilot/fdir_on")?;
    let heading = read(D::new("sim/flightmodel/position/magpsi"))?;
    set(HEADING_DIAL, heading.round())?;
    set(ALTITUDE_DIAL, 6000.)
}

/// Engage CMD A in heading and altitude hold, with autothrottle.
pub fn press_cmd_a() -> Result<()> {
    press_cmd_a_hold()?;
    if read(D::new("sim/cockpit2/autopilot/autothrottle_enabled"))? < 0. {
        press("sim/autopilot/autothrottle_arm")?;
    }
    press("sim/autopilot/autothrottle_on")
}

/// LSK row numbers are 1-based. Read both pages before the pilot chooses,
/// then check the actual label at the selected key again before touching it.
fn load_plan(model: &str) -> Result<Value> {
    File::create(LOG)?;
    keys("fpln")?;
    let page = expect(&[(0, "ACT FPLN"), (2, "☐☐☐☐")])?;
    if page.contains("NAV DATA OUT OF DATE") {
        keys("key_clear")?;
    }
    let route = ask(
        model,
        "enter_route",
        "Enter ICAO origin and destination and cruise altitude in feet.",
        &json!({"fpln":screen()?}),
        json!({"origin":{"type":"string"},"destination":{"type":"string"},"cruise_ft":{"type":"integer"}}),
    )?;
    ensure!(
        route["origin"] == "KLAX" && route["destination"] == "KSBD" && route["cruise_ft"] == 6000,
        "unexpected route"
    );
    for (field, lsk) in [("origin", "ls_1l"), ("destination", "ls_1r")] {
        enter(route[field].as_str().context("ICAO")?, lsk)?;
    }
    keys("dep_arr")?;
    expect(&[(4, "KSBD")])?;
    wait(Duration::from_millis(750))?;
    keys("ls_2r")?;
    let first = expect(&[(0, "KSBD ARRIVAL"), (0, "1/2")])?;
    keys("next")?;
    let second = expect(&[(0, "KSBD ARRIVAL"), (0, "2/2")])?;
    let choice=ask(model,"select_approach","Choose the expected APPR from the right column. Return exact identifier, page number, and right line select key number. Count physical right rows 1 through 5 from the top.",
        &json!({"page1":first,"page2":second}),json!({"identifier":{"type":"string"},"page":{"type":"integer"},"right_lsk":{"type":"integer"}}))?;
    ensure!(
        choice["identifier"] == "RNV06-Z",
        "pilot selected wrong approach"
    );
    match choice["page"].as_u64() {
        Some(1) => keys("prev")?,
        Some(2) => (),
        _ => anyhow::bail!("invalid arrival page"),
    }
    let lsk = choice["right_lsk"]
        .as_u64()
        .filter(|v| (1..=5).contains(v))
        .context("invalid LSK")?;
    expect(&[(2 * lsk as usize, "RNV06-Z")])?;
    keys(&format!("ls_{lsk}r legs"))?;
    let review=ask(model,"review_and_execute","Check modified legs against briefing. Report first two approach fixes and their minimum crossing altitudes in feet, runway identifier as shown, and authorize EXEC only if correct.",
        &json!({"selection":choice,"modified_legs":screen()?}),json!({"first_fix":{"type":"string"},"first_min_ft":{"type":"integer"},"faf":{"type":"string"},"faf_min_ft":{"type":"integer"},"runway":{"type":"string"},"execute":{"type":"boolean"}}))?;
    ensure!(
        review["execute"] == true
            && review["first_fix"] == "UCUDO"
            && review["first_min_ft"] == 4000
            && review["faf"] == "WIDAD"
            && review["faf_min_ft"] == 3300
            && review["runway"] == "RW06",
        "approach review failed"
    );
    expect(&[
        (0, "MOD LEGS"),
        (4, "UCUDO"),
        (4, "4000A"),
        (6, "WIDAD"),
        (6, "3300A"),
        (7, "3.0"),
        (8, "RW06"),
    ])?;
    keys("exec fpln")?;
    let active = expect(&[
        (0, "ACT FPLN"),
        (2, "KLAX"),
        (2, "KSBD"),
        (8, "RNV06-Z"),
        (8, "RW06"),
    ])?;
    keys("next")?;
    let continuation = expect(&[(0, "ACT FPLN"), (2, "MISSED APP"), (2, "PDZ")])?;
    let plan = json!({"route":route,"selection":choice,"review":review});
    note(json!({"active":active,"continuation":continuation,"plan":plan}))?;
    Ok(plan)
}

fn enter(value: &str, lsk: &str) -> Result<()> {
    let mut sequence = String::new();
    for c in value.chars() {
        if c == '/' {
            sequence.push_str("key_slash ");
            continue;
        }
        ensure!(c.is_ascii_alphanumeric(), "invalid CDU input");
        sequence.push_str(&format!("key_{c} "));
    }
    keys(&(sequence + lsk))
}

// The stock aircraft overwrites direct writes to the generic altimeter
// dataref on every frame. Turn the captain's knob and verify its indication.
fn set_altimeter() -> Result<()> {
    const BARO: D = D::new("sim/cockpit2/gauges/actuators/barometer_setting_in_hg_pilot");
    let qnh = (read(D::new("sim/weather/aircraft/qnh_pas"))? / 3386.389 * 100.).round() / 100.;
    ensure!((28.0..=31.0).contains(&qnh), "check simulated QNH");
    for _ in 0..3 {
        let current = read(BARO)?;
        ensure!(
            (27.0..=32.0).contains(&current),
            "check captain's altimeter"
        );
        let clicks = ((qnh - current) * 100.).round() as i32;
        if clicks == 0 {
            println!("Verified captain altimeter {current:.2}");
            return Ok(());
        }
        let command = if clicks > 0 {
            "sim/instruments/barometer_up"
        } else {
            "sim/instruments/barometer_down"
        };
        for _ in 0..clicks.unsigned_abs() {
            press(command)?;
            wait(Duration::from_millis(65))?;
        }
        wait(Duration::from_millis(400))?;
    }
    ensure!(
        (read(BARO)? - qnh).abs() < 0.005,
        "altimeter did not settle"
    );
    Ok(())
}

/// With UCUDO first, the stock FMS rejects a constraint at that fix.
/// Review the database legs, then add a place/bearing/distance waypoint
/// on the existing inbound course to give the FMS a leg into UCUDO.
fn program_vnav(model: &str, paused: bool) -> Result<Value> {
    let legs = expect(&[
        (0, "ACT LEGS"),
        (4, "UCUDO"),
        (4, "4000A"),
        (6, "WIDAD"),
        (6, "3300A"),
        (8, "RW06"),
    ])?;
    let obs = json!({"legs":legs,"cruise_ft":6000,"planning_targets":{
        "pilot_fix":"UCUDO253/10","UCUDO":"170/4900","WIDAD":"160/3400"
    }});
    let plan = ask(
        model,
        "program_vnav",
        concat!(
            "Review the active RNAV Z legs and planned speeds/altitudes against the published minimums. ",
            "To give this FMS an inbound descent leg, add the supplied pilot fix on final routing ten miles before UCUDO. ",
            "Return the exact place-bearing/distance and speed/altitude strings for CDU entry. ",
            "Execute only if both targets comply. This is planning, not descent clearance."
        ),
        &obs,
        json!({
            "pilot_fix":{"type":"string"},
            "UCUDO":{"type":"string"},
            "WIDAD":{"type":"string"},
            "execute":{"type":"boolean"}
        }),
    )?;
    ensure!(
        plan["execute"] == true
            && ["pilot_fix", "UCUDO", "WIDAD"]
                .iter()
                .all(|k| plan[*k] == obs["planning_targets"][*k]),
        "pilot did not confirm the VNAV plan"
    );
    enter(
        plan["pilot_fix"].as_str().context("pilot waypoint")?,
        "ls_2l",
    )?;
    expect(&[
        (0, "MOD LEGS"),
        (4, "UCUDO0"),
        (5, "10.0NM"),
        (6, "UCUDO "),
        (8, "WIDAD"),
        (10, "RW06"),
    ])?;
    keys("exec legs")?;
    settle(paused, 750)?;
    expect(&[(0, "ACT LEGS"), (4, "UCUDO0"), (6, "UCUDO "), (8, "WIDAD")])?;
    for (fix, lsk) in [("UCUDO", "ls_3r"), ("WIDAD", "ls_4r")] {
        enter(plan[fix].as_str().context("descent target")?, lsk)?;
        settle(paused, 750)?;
    }
    keys("fpln legs")?;
    settle(paused, 750)?;
    let active = screen()?;
    println!("{active}");
    note(json!({"vnav_legs":active}))?;
    expect(&[
        (0, "ACT LEGS"),
        (4, "UCUDO0"),
        (6, "UCUDO "),
        (6, "170/"),
        (6, "4900"),
        (8, "WIDAD"),
        (8, "160/"),
        (8, "3400"),
        (9, "3.0"),
        (10, "RW06"),
    ])?;
    ensure!(
        sequence_mode()? == "AUTO",
        "AUTO sequencing lost during VNAV setup"
    );
    Ok(plan)
}

pub fn preflight(model: &str) -> Result<Value> {
    wait(Duration::from_secs(5))?;
    ensure!(
        string(dataref(ICAO)?)? == "B738" && read(ON_GROUND_ANY)? == 1.,
        "expected parked 737"
    );
    automation_off()?;
    set(PARKING_BRAKE_RATIO, 1.)?;
    press("sim/operation/pause_off")?;
    wait(Duration::from_secs(1))?;
    set_altimeter()?;
    let mut plan = load_plan(model)?;
    keys("fpln ls_6r")?;
    for _ in 0..4 {
        wait(Duration::from_millis(500))?;
        let page = screen()?;
        if page.contains("VNAV CRUISE") {
            break;
        }
        if page.contains("VNAV DESCENT") {
            keys("prev")?;
        } else if page.contains("VNAV CLIMB") {
            keys("next")?;
        }
    }
    expect(&[(0, "VNAV CRUISE")])?;
    enter(&plan["route"]["cruise_ft"].to_string(), "ls_1r")?;
    keys("exec legs")?;
    let page = screen()?;
    println!("Preflight complete\n{page}");
    ensure!(
        page.contains("UCUDO") && page.contains("WIDAD") && page.contains("RW06"),
        "incomplete legs"
    );
    set_sequence(model, false)?;
    plan["sequence"] = json!("AUTO");
    plan["vnav"] = program_vnav(model, false)?;
    Ok(plan)
}

pub fn prepare(model: &str) -> Result<()> {
    ensure!(
        read(PAUSE)? == 1. && string(dataref(ICAO)?)? == "B738",
        "pause the stock 737"
    );
    let sample = xplane_pilot::sim::xplane_bridge::probe_bootstrap_sample(HOST, PORT, 3)?;
    ensure!(
        !sample.on_ground
            && (5900.0..6100.)
                .contains(&(sample.posi.altitude_msl_m * xplane_pilot::types::M_TO_FT))
            && (33.94..34.04).contains(&sample.posi.lat_deg)
            && (-117.85..-117.68).contains(&sample.posi.lon_deg)
            && (195.0..225.).contains(&read(IAS_KT)?)
            && (65.0..100.).contains(&sample.posi.heading_deg)
            && sample.posi.roll_deg.abs() < 5.,
        "expected level flight near 25 NM on the KLAX test route"
    );
    ensure!(
        read(AP)? == 0. && read(RATE)? == 1.,
        "setup requires hand flight at 1x"
    );
    load_plan(model)?;
    keys("dir_intc")?;
    expect(&[(4, "<UCUDO")])?;
    keys("ls_2l exec legs")?;
    expect(&[(0, "ACT LEGS"), (2, "PPOS"), (4, "UCUDO")])?;

    let setup = || -> Result<()> {
        preset_dials()?;
        press_cmd_a()?;
        for d in YOKE {
            set(d, 0.)?;
        }
        refresh(1200)?;
        ensure!(
            read(AP)? == 1. && string(dataref(LEG)?)? == "UCUDO",
            "CMD A or direct UCUDO missing"
        );
        keys("fpln next")?;
        set(SPEED_DIAL, 210.)?;
        press("laminar/B738/autopilot/lnav_press")?;
        refresh(1300)?;
        expect(&[(0, "ACT FPLN"), (2, "RNV06-Z"), (2, "RW06"), (4, "PDZ")])?;
        ensure!(read(LNAV)? == 2., "LNAV not captured");
        keys("fpln ls_6r")?;
        refresh(650)?;
        let page = screen()?;
        if !page.contains("VNAV CRUISE") {
            keys(if page.contains("VNAV CLIMB") {
                "next"
            } else {
                "prev"
            })?;
            refresh(500)?;
        }
        expect(&[(0, "VNAV CRUISE")])?;
        keys("key_6 key_0 key_0 key_0 ls_1r exec legs")?;
        expect(&[(6, "WIDAD")])?;
        set_sequence(model, true)?;
        program_vnav(model, true)?;
        press("laminar/B738/autopilot/vnav_press")?;
        refresh(850)?;
        if read(SPEED_OPEN)? == 0. {
            press("sim/autopilot/spd_intv")?;
        }
        set(SPEED_DIAL, 210.)?;
        refresh(500)
    };
    let result = setup();
    let pause = press("sim/operation/pause_on");
    result.and(pause)
}

/// Only advance a verified, already crossed leg to the immediately following
/// fix. The paused test observed a stale GPS ID despite normal sequencing.
pub fn advance(from: &str, to: &str) -> Result<()> {
    keys("dir_intc")?;
    let page = screen()?;
    let rows: Vec<_> = page.lines().collect();
    let index = rows
        .iter()
        .position(|line| line.starts_with(&format!("<{to}")))
        .context("next leg missing")?;
    ensure!(
        rows[0].contains("ACT DIRECT-TO")
            && (4..=10).contains(&index)
            && index % 2 == 0
            && rows[index - 2].starts_with(&format!("<{from}")),
        "unexpected DIRECT-TO page: {page}"
    );
    keys(&format!("ls_{}l exec legs", index / 2))
}

/// The two labels never change. On the stock CDU, the green large-font
/// word is selected. The general GPS sequencing dataref can still read 0
/// when the FMC says INHIBIT.
fn sequence_label(row: &str, styles: &[u8]) -> Result<&'static str> {
    let start = row
        .find("AUTO/INHIBIT")
        .context("missing SEQUENCE indication")?;
    let column = row[..start].chars().count();
    let selected = |start: usize, len: usize| {
        styles
            .get(start..start + len)
            .is_some_and(|v| v.iter().all(|byte| byte & 0x8f == 0x84))
    };
    match (selected(column, 4), selected(column + 5, 7)) {
        (true, false) => Ok("AUTO"),
        (false, true) => Ok("INHIBIT"),
        _ => anyhow::bail!("ambiguous SEQUENCE indication"),
    }
}
fn sequence_mode() -> Result<&'static str> {
    let line = |name| bytes(dataref(D::new(name))?);
    let text = line("sim/cockpit2/radios/indicators/fms_cdu1_text_line2")?;
    let style = line("sim/cockpit2/radios/indicators/fms_cdu1_style_line2")?;
    sequence_label(std::str::from_utf8(&text)?, &style)
}
fn set_sequence(model: &str, paused: bool) -> Result<()> {
    let legs = expect(&[(0, "ACT LEGS"), (1, "SEQUENCE"), (2, "AUTO/INHIBIT")])?;
    let observation = json!({"legs":legs,"selected":sequence_mode()?});
    let decision=ask(model,"set_sequence","Choose the FMC sequencing mode for continuous flight from UCUDO through WIDAD to the runway. AUTO advances at fixes. INHIBIT holds the current leg. Select the intended mode even if already active.",&observation,json!({"mode":{"type":"string","enum":["AUTO","INHIBIT"]}}))?;
    ensure!(
        decision["mode"] == "AUTO",
        "pilot did not authorize automatic sequencing"
    );
    if sequence_mode()? == "INHIBIT" {
        keys("ls_1r")?;
        settle(paused, 600)?;
    }
    let verified = sequence_mode()?;
    note(json!({"sequence":verified}))?;
    ensure!(verified == "AUTO", "FMC sequencing inhibited");
    println!("Verified sequencing {verified}");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn decode_highlighted_word_even_when_text_is_identical() {
        let row = "KLAX        AUTO/INHIBIT";
        let mut style = [7; 24];
        assert!(sequence_label(row, &style).is_err());
        style[17..].fill(132);
        assert_eq!(sequence_label(row, &style).unwrap(), "INHIBIT");
        style[12..16].fill(132);
        assert!(sequence_label(row, &style).is_err());
        style[17..].fill(7);
        assert_eq!(sequence_label(row, &style).unwrap(), "AUTO");
        assert!(sequence_label(row, &style[..10]).is_err());
    }
}
