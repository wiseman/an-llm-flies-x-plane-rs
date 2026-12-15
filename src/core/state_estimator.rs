//! Raw dynamics snapshot → normalized `AircraftState`.

use crate::config::ConfigBundle;
use crate::guidance::runway_geometry::RunwayFrame;
use crate::sim::simple_dynamics::DynamicsState;
use crate::types::{vector_to_heading, AircraftState, KT_TO_FPS};

pub fn estimate_aircraft_state(
    raw: &DynamicsState,
    config: &ConfigBundle,
    runway_frame: &RunwayFrame,
    field_elevation_ft: f64,
    dt: f64,
) -> AircraftState {
    let ground_speed_kt = raw.ground_velocity_ft_s.length() / KT_TO_FPS;
    let track_deg = if ground_speed_kt > 1.0 {
        vector_to_heading(raw.ground_velocity_ft_s)
    } else {
        raw.heading_deg
    };
    let mut state = AircraftState {
        t_sim: raw.time_s,
        dt,
        position_ft: raw.position_ft,
        alt_msl_ft: raw.altitude_ft,
        alt_radio_agl_ft: raw.agl_ft.map(|v| v.max(0.0)),
        pitch_deg: raw.pitch_deg,
        roll_deg: raw.roll_deg,
        heading_deg: raw.heading_deg,
        track_deg,
        p_rad_s: raw.p_rad_s,
        q_rad_s: raw.q_rad_s,
        r_rad_s: raw.r_rad_s,
        ias_kt: raw.ias_kt,
        gs_kt: ground_speed_kt,
        vs_fpm: raw.vertical_speed_ft_s * 60.0,
        ground_velocity_ft_s: raw.ground_velocity_ft_s,
        flap_index: raw.flap_index,
        gear_down: raw.gear_down,
        on_ground: raw.on_ground,
        throttle_pos: raw.throttle_pos,
        stall_margin: raw.ias_kt / config.performance.vso_landing_kt,
        // The runway-relative fields, filled in below.
        alt_agl_ft: 0.0,
        field_elevation_ft,
        runway_id: None,
        runway_dist_remaining_ft: None,
        runway_x_ft: None,
        runway_y_ft: None,
        centerline_error_ft: None,
        threshold_abeam: false,
        distance_to_touchdown_ft: None,
    };
    change_reference(&mut state, config, runway_frame, field_elevation_ft);
    state
}

/// Fill in everything measured against the reference runway. Also
/// re-expresses the same observation after a runway change between ticks:
/// the radio height and all other sensor readings stay unchanged.
pub(super) fn change_reference(
    state: &mut AircraftState,
    config: &ConfigBundle,
    frame: &RunwayFrame,
    elevation: f64,
) {
    let pos = frame.to_runway_frame(state.position_ft);
    state.field_elevation_ft = elevation;
    // On the wheels the height above ground is zero, whatever the
    // field's published elevation says about this patch of pavement.
    state.alt_agl_ft = if state.on_ground {
        0.
    } else {
        (state.alt_msl_ft - elevation).max(0.)
    };
    state.runway_id = frame.runway.id.clone();
    state.runway_x_ft = Some(pos.x);
    state.runway_y_ft = Some(pos.y);
    state.centerline_error_ft = Some(pos.y);
    state.threshold_abeam = pos.x.abs() <= config.pattern.abeam_window_ft;
    state.runway_dist_remaining_ft = (0.0..=frame.runway.length_ft)
        .contains(&pos.x)
        .then_some(frame.runway.length_ft - pos.x);
    state.distance_to_touchdown_ft =
        Some(state.position_ft.distance_to(frame.touchdown_point_ft()));
}
