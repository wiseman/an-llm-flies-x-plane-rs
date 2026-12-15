//! Final-approach energy management for the simulated C172.

use crate::config::ConfigBundle;
use crate::types::{wrap_degrees_180, AircraftState};

/// Spend surplus range only once established with full flaps. The powered
/// three-degree glidepath would ask for drag even on a marginal glide.
/// The common slip controller fades the command out above the roundout.
pub fn final_slip(config: &ConfigBundle, state: &AircraftState) -> f64 {
    let runway = &config.airport.runway;
    let (Some(x), Some(y)) = (state.runway_x_ft, state.runway_y_ft) else {
        return 0.0;
    };
    if state.on_ground
        || state.flap_index < 30
        || y.abs() > 150.0
        || wrap_degrees_180(state.track_deg - runway.course_deg).abs() > 10.0
    {
        return 0.0;
    }

    // Full-flap, power-off range near Vref. Discount a headwind and
    // avoid counting the terrain drop before an uphill runway as energy.
    let height = state.alt_agl_ft.min(state.landing_agl_ft()).max(0.0);
    let wind_factor = (state.gs_kt / state.ias_kt.max(1.0)).clamp(0.0, 1.0);
    let range = 6.4 * height * wind_factor;
    let excess_ft = range - (runway.touchdown_x_ft() - x).max(0.0).hypot(y);
    let speed_margin = (state.ias_kt - config.performance.vref_kt + 7.0) / 4.0;
    0.9 * (excess_ft / 300.0).clamp(0.0, 1.0) * speed_margin.clamp(0.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::load_default_config_bundle;

    #[test]
    fn drag_requires_spare_range_to_displaced_aim_point() {
        let mut cfg = load_default_config_bundle();
        cfg.airport.runway.displaced_threshold_ft = 480.;
        let mut s = AircraftState::synthetic_default();
        s.runway_x_ft = Some(-1500.);
        s.runway_y_ft = Some(0.);
        s.alt_agl_ft = 500.;
        s.alt_radio_agl_ft = Some(600.);
        s.flap_index = 30;
        s.gs_kt = 61.;
        s.ias_kt = 61.;
        s.on_ground = false;
        s.track_deg = cfg.airport.runway.course_deg;
        assert!(final_slip(&cfg, &s) > 0.0);
        for case in [
            AircraftState {
                alt_agl_ft: 450.,
                ..s.clone()
            },
            AircraftState {
                alt_radio_agl_ft: Some(400.),
                ..s.clone()
            },
            AircraftState {
                gs_kt: 50.,
                ..s.clone()
            },
            AircraftState {
                ias_kt: 54.,
                ..s.clone()
            },
            AircraftState {
                flap_index: 20,
                ..s.clone()
            },
            AircraftState {
                track_deg: 25.,
                ..s.clone()
            },
            AircraftState {
                runway_y_ft: None,
                ..s.clone()
            },
            AircraftState {
                on_ground: true,
                ..s
            },
        ] {
            assert_eq!(final_slip(&cfg, &case), 0.0, "{case:?}");
        }
    }
}
