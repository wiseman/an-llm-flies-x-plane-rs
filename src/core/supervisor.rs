//! Simulator mission policy. No worker, model, I/O or separate copy of the plan.
//! The PilotCore lock serializes decisions with observations and handoffs.
use super::dead_stick_profile::DeadStickLandingProfile;
use super::landing_rollout::LandingRolloutProfile;
use super::mission_manager::{PilotCore, PreemptionRefused};
use super::plan_profile::PlanProfile;
use super::profiles::{
    Axis, AxisSet, GuidanceProfile, ProfileContribution, ProfileTick, TakeoffRun, TaxiProfile,
};
use crate::config::ConfigBundle;
use crate::plan::compile::{CompiledDelta, RPattern, RStepKind};
use crate::types::{ActuatorCommands, AircraftState, GuidanceTargets, VerticalMode};
use anyhow::{ensure, Result};
use serde::Serialize;

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Capabilities {
    pub lateral: bool,
    pub vertical: bool,
    pub power: bool,
    pub ground: bool,
    pub flaps: bool,
}
impl Capabilities {
    pub const SIM: Self = Self {
        lateral: true,
        vertical: true,
        power: true,
        ground: true,
        flaps: true,
    };
    pub const OBSERVE: Self = Self {
        lateral: false,
        vertical: false,
        power: false,
        ground: false,
        flaps: false,
    };
}
impl Default for Capabilities {
    fn default() -> Self {
        Self::SIM
    }
}

#[derive(Clone, Debug, Serialize)]
struct Grant {
    token: String,
    source: String,
    revision: u64,
    expires_s: f64,
}

#[derive(Default, Clone, Debug, Serialize)]
pub struct Supervisor {
    pub revision: u64,
    pub tick: u64,
    pub capabilities: Capabilities,
    pub released: bool,
    pub confirm_departures: bool,
    pub intervention: Option<String>,
    pub decision_due_s: Option<f64>,
    pub pending: Vec<String>,
    grant: Option<Grant>,
    pub last_delivery: Option<String>,
    pub glide_margin_ft: Option<f64>,
    pub alert: Option<String>,
    #[serde(skip)]
    stopped_since: Option<f64>,
}

#[derive(Debug, Clone, Copy)]
pub struct Proposal {
    revision: u64,
    time: f64,
    ground: bool,
    phase: Option<crate::types::FlightPhase>,
}

impl Supervisor {
    pub fn revise(&mut self) {
        self.revision += 1;
        self.grant = None;
    }
    pub fn writable(&self) -> Result<()> {
        ensure!(
            !self.released,
            "operator has control; flight authority revoked"
        );
        ensure!(
            self.capabilities.lateral || self.capabilities.vertical || self.capabilities.ground,
            "observation only"
        );
        Ok(())
    }
    pub fn authorize(&mut self, token: &str, source: &str, now: f64) -> Result<()> {
        self.writable()?;
        ensure!(
            self.pending.iter().any(|t| t == token)
                || token.starts_with("cross:")
                || token.starts_with("takeoff:"),
            "no pending gate for {token}"
        );
        self.revise();
        self.grant = Some(Grant {
            token: token.to_owned(),
            source: source.to_owned(),
            revision: self.revision,
            expires_s: now + 30.0,
        });
        Ok(())
    }
    pub fn check_grant(&self, token: &str, now: f64) -> Result<()> {
        ensure!(
            self.grant.as_ref().is_some_and(|g| g.token == token
                && g.revision == self.revision
                && now <= g.expires_s),
            "waiting for independent confirmation of {token}; operator can use /grant {token}"
        );
        Ok(())
    }

    fn allow_profiles(
        &self,
        profiles: &[Box<dyn GuidanceProfile>],
    ) -> Result<(), PreemptionRefused> {
        let c = self.capabilities;
        let mut claimed = AxisSet::NONE;
        for p in profiles {
            let a = p.owns();
            let emergency = p.is::<DeadStickLandingProfile>();
            if (!self.pending.is_empty() && !emergency)
                || self.released
                || !a.is_disjoint(claimed)
                || (a.contains(Axis::Lateral) && !c.lateral)
                || (a.contains(Axis::Vertical) && !c.vertical)
                || (a.contains(Axis::Speed) && !c.power && !emergency)
                || (!c.ground && (p.is::<TaxiProfile>() || p.is::<LandingRolloutProfile>()))
            {
                return Err(PreemptionRefused {
                    profile: p.name(),
                    reason:
                        "missing delegation, conflicting axes or unavailable aircraft capability"
                            .into(),
                });
            }
            claimed = claimed.union(a);
        }
        Ok(())
    }
}

// The research aircraft's supported planning range, not a certified envelope.
fn speed_bounds(c: &ConfigBundle) -> (f64, f64) {
    (
        c.performance.vso_landing_kt * c.limits.min_stall_margin,
        c.performance.cruise_speed_kt * 1.5,
    )
}
pub fn validate_delta(delta: &CompiledDelta, c: &ConfigBundle) -> Result<()> {
    let (lo, hi) = speed_bounds(c);
    for step in delta.steps.iter().flatten().chain(&delta.directives) {
        let speed = match &step.kind {
            RStepKind::Climb { speed_kt, .. } | RStepKind::Descend { speed_kt, .. } => *speed_kt,
            RStepKind::Speed { kt } => Some(*kt),
            _ => None,
        };
        if let Some(v) = speed {
            ensure!(
                (lo..=hi).contains(&v),
                "unsupported requested speed {v} kt (simulator planning range {lo:.1}–{hi:.1} kt)"
            );
        }
    }
    Ok(())
}

impl PilotCore {
    pub(crate) fn emergency_guidance_active(&self) -> bool {
        self.has_profile_type::<Glide>() || self.has_profile_type::<DeadStickLandingProfile>()
    }

    pub(super) fn allow_replacement(
        &self,
        profiles: &[Box<dyn GuidanceProfile>],
    ) -> Result<(), PreemptionRefused> {
        if let Some(glide) = self.active_profiles.iter().find(|p| p.is::<Glide>()) {
            if !matches!(profiles, [one] if one.is::<DeadStickLandingProfile>()) {
                return Err(PreemptionRefused {
                    profile: glide.name(),
                    reason: "only a landing or operator takeover can replace emergency glide"
                        .into(),
                });
            }
        }
        self.supervisor.allow_profiles(profiles)
    }

    pub(super) fn allow_disengage(&self, name: &str) -> Result<(), PreemptionRefused> {
        if self.supervisor.released
            || self.active_profiles.iter().any(|p| {
                p.name() == name
                    && (p.is::<Glide>()
                        || (p.is::<PlanProfile>() && !self.supervisor.pending.is_empty()))
            })
        {
            return Err(PreemptionRefused {
                profile: "supervisor",
                reason: "operator takeover required".into(),
            });
        }
        Ok(())
    }

    pub fn proposal(&self) -> Option<Proposal> {
        let s = self.latest_snapshot.as_ref()?;
        Some(Proposal {
            revision: self.supervisor.revision,
            time: s.state.t_sim,
            ground: s.state.on_ground,
            phase: s.phase,
        })
    }
    pub fn revalidate(&self, proposal: Proposal) -> Result<AircraftState> {
        self.supervisor.writable()?;
        let now = self
            .proposal()
            .ok_or_else(|| anyhow::anyhow!("missing observation"))?;
        ensure!(
            now.revision == proposal.revision
                && now.ground == proposal.ground
                && now.phase == proposal.phase
                && (0.0..=5.0).contains(&(now.time - proposal.time)),
            "stale proposal; observe again before replanning"
        );
        Ok(self.latest_snapshot.as_ref().unwrap().state.clone())
    }
    /// Preview and commit share the physical checks. Only a commit needs a
    /// grant. A new brake request can precede the simulator's acknowledgment.
    pub(crate) fn validate_departure<'a>(
        &self,
        state: &AircraftState,
        delta: &'a CompiledDelta,
        observed_brake: Option<f64>,
    ) -> Result<Option<(&'a RPattern, TakeoffRun)>> {
        if !state.on_ground {
            return Ok(None);
        }
        let pattern = delta.steps.as_ref()
            .and_then(|steps| steps.first())
            .and_then(|step| step.kind.pattern())
            .ok_or_else(|| anyhow::anyhow!(
                "on the ground, a plan must start with takeoff(rwy) or join(p) from the runway. Taxi and line up first"
            ))?;
        for ratio in [observed_brake, self.parking_brake.value()]
            .into_iter()
            .flatten()
        {
            ensure!(
                ratio < 0.5,
                "parking brake is SET (ratio={ratio:.2}). Call set_parking_brake(engaged=False) first, then retry fly"
            );
        }
        let run = validate_takeoff_position(state, &pattern.frame, &pattern.spec.runway)
            .map_err(anyhow::Error::msg)?;
        Ok(Some((pattern, run)))
    }

    /// One commit point for both amendments and the first plan. A refusal
    /// leaves the old profile, grants and reference unchanged.
    pub fn commit_plan(
        &mut self,
        proposal: Proposal,
        delta: CompiledDelta,
        observed_brake: Option<f64>,
    ) -> Result<(Option<Vec<String>>, Vec<String>)> {
        let state = self.revalidate(proposal)?;
        ensure!(!delta.is_empty(), "empty proposal");
        validate_delta(&delta, &self.config)?;
        let c = self.supervisor.capabilities;
        ensure!(
            c.power && c.lateral && c.vertical && c.flaps && (!state.on_ground || c.ground),
            "plan requires unavailable aircraft capabilities"
        );
        let takeoff = if let Some((pattern, run)) =
            self.validate_departure(&state, &delta, observed_brake)?
        {
            if self.supervisor.confirm_departures {
                self.supervisor.check_grant(
                    &format!("takeoff:{}:{}", pattern.spec.airport, pattern.spec.runway),
                    state.t_sim,
                )?;
            }
            Some(run)
        } else {
            None
        };
        ensure!(delta.release.len() <= 1, "confirm each gate separately");
        if let Some(g) = delta.release.first() {
            ensure!(
                self.supervisor.pending.contains(g),
                "gate {g} is not pending"
            );
            self.supervisor.check_grant(g, state.t_sim)?;
        }
        if !self.supervisor.pending.is_empty() {
            ensure!(
                !delta.replace && delta.steps.is_none() && delta.pattern.is_none() && delta.cancel.is_empty(),
                "pending ATC obligation; resolve or obtain operator intervention before changing the route"
            );
        }
        let reference = delta.reference_pattern().map(|p| p.config.clone());
        let existing = self.has_profile_type::<PlanProfile>();
        let mut plan = match self.profile_mut::<PlanProfile>() {
            Some(current) => current.preview_copy(Default::default()),
            None => PlanProfile::new(self.config.clone(), &state),
        }
        .with_traffic(self.traffic.clone());
        let mut notes = plan.apply(delta.clone(), &state);
        let (lo, hi) = plan.vertical_limits();
        ensure!(lo <= hi, "conflicting altitude obligations");
        let displaced = if existing {
            // Keep the live landing/exit plan, which preview_copy intentionally omits.
            notes = self
                .profile_mut::<PlanProfile>()
                .unwrap()
                .apply(delta, &state);
            if let Some(cfg) = reference {
                self.set_reference_config(cfg);
            }
            self.supervisor.revise();
            None
        } else {
            Some(match reference {
                Some(cfg) => self.engage_profiles_with_config(cfg, vec![Box::new(plan)])?,
                None => self.engage_profile(Box::new(plan))?,
            })
        };
        if let (Some(run), Some(pf)) = (takeoff, self.pattern_fly_mut()) {
            pf.takeoff_run = Some(run);
        }
        self.sync_gates(state.t_sim, false);
        self.push_event(format!(
            "plan accepted, revision {}",
            self.supervisor.revision
        ));
        Ok((displaced, notes))
    }
    pub fn control_axes(&self) -> AxisSet {
        if self.supervisor.released {
            return AxisSet::NONE;
        }
        let axes = self
            .active_profiles
            .iter()
            .filter(|p| p.drives_controls())
            .fold(AxisSet::NONE, |a, p| a.union(p.owns()));
        // SpeedHold supplies a target to vertical guidance. With an idle
        // vertical profile there is no throttle controller to command it.
        if axes.contains(Axis::Vertical) {
            axes
        } else {
            axes.difference(AxisSet::SPEED)
        }
    }
    /// Latched for this session. Neither a new model turn nor a stale
    /// controller response may silently take authority back.
    pub fn take_over(&mut self, reason: &str) {
        if self.supervisor.released {
            return;
        }
        self.supervisor.released = true;
        self.supervisor.revise();
        self.supervisor.decision_due_s = None;
        self.supervisor.pending.clear();
        self.supervisor.intervention = Some(reason.into());
        self.active_profiles.clear();
        self.push_event(format!("authority released: {reason}"));
    }
    /// C172 simulator signals. A windmilling propeller can show positive
    /// RPM without combustion. These signals cannot detect partial power.
    pub fn observe_engine(&mut self, rpm: f64, burning_fuel: bool, now: f64, on_ground: bool) {
        self.observe_power(burning_fuel && rpm > 0., now, on_ground);
    }

    pub fn observe_power(&mut self, available: bool, now: f64, on_ground: bool) {
        if self.supervisor.released || self.control_axes().is_empty() || available || on_ground {
            self.supervisor.stopped_since = None;
            return;
        }
        let since = *self.supervisor.stopped_since.get_or_insert(now);
        if now - since >= 0.5 {
            self.lose_power();
        }
    }
    pub fn lose_power(&mut self) {
        if !self.supervisor.capabilities.power {
            return;
        }
        self.supervisor.capabilities.power = false;
        self.supervisor.revise();
        if !self.has_profile_type::<DeadStickLandingProfile>() {
            self.supervisor.intervention =
                Some("power lost; assess landing options immediately".into());
        }
        self.push_event("power lost; powered plans invalidated".into());
    }
    pub(super) fn before_guidance(&mut self, state: &AircraftState) {
        self.supervisor.tick += 1;
        if self
            .supervisor
            .grant
            .as_ref()
            .is_some_and(|g| state.t_sim > g.expires_s)
        {
            self.supervisor.revise();
            self.push_event("permission expired without use".into());
        }
        if ![
            state.heading_deg,
            state.ias_kt,
            state.t_sim,
            state.alt_msl_ft,
            state.position_ft.x,
            state.position_ft.y,
            state.pitch_deg,
            state.roll_deg,
            state.vs_fpm,
            state.gs_kt,
            state.track_deg,
            state.alt_radio_agl_ft.unwrap_or(0.),
            state.p_rad_s,
            state.q_rad_s,
            state.r_rad_s,
            state.throttle_pos,
            state.dt,
        ]
        .into_iter()
        .all(f64::is_finite)
        {
            self.take_over("invalid aircraft observation");
            return;
        }
        if self.supervisor.released {
            return;
        }
        if !state.on_ground
            && !self.supervisor.capabilities.power
            && !self.control_axes().is_empty()
            && !self.emergency_guidance_active()
            // Brief wheel unloading after handoff must not erase the
            // selected runway and pitch for best glide over the pavement.
            && !(self.has_profile_type::<LandingRolloutProfile>()
                && state.landing_agl_ft() <= self.config.flare.flare_start_ft)
        {
            if self.control_axes() != AxisSet::ALL {
                self.take_over("power lost under partial control; operator intervention required");
                return;
            }
            self.install_profiles(vec![Box::new(Glide(self.config.performance.vbg_kt))]);
            self.supervisor.pending.clear();
            self.supervisor.decision_due_s = Some(state.t_sim + 15.);
            self.push_event("emergency glide active; select landing site".into());
        }
        if self
            .supervisor
            .decision_due_s
            .is_some_and(|t| state.t_sim >= t)
        {
            self.supervisor.decision_due_s = None;
            if self.has_profile_type::<Glide>() {
                self.supervisor.intervention =
                    Some("landing decision overdue; glide continues, no site selected".into());
                self.push_event("urgent: landing decision overdue, continuing glide".into());
            } else if !self.supervisor.pending.is_empty() {
                self.take_over("ATC decision overdue; operator intervention required");
            }
        }
    }
    // A commit already changed the revision. A transition during execution
    // must also invalidate any outstanding proposal or unused grant.
    fn sync_gates(&mut self, now: f64, during_execution: bool) {
        let pending = self
            .profile_mut::<PlanProfile>()
            .map(|p| p.pending_gates())
            .unwrap_or_default();
        if pending != self.supervisor.pending {
            if during_execution {
                self.supervisor.revise();
            }
            let existing_deadline = self
                .supervisor
                .decision_due_s
                .filter(|_| pending.iter().any(|g| self.supervisor.pending.contains(g)));
            self.supervisor.decision_due_s =
                (!pending.is_empty()).then_some(existing_deadline.unwrap_or(now + 180.));
            self.supervisor.pending = pending;
        }
    }
    pub(super) fn protect_guidance(&mut self, state: &AircraftState, g: &mut GuidanceTargets) {
        self.supervisor.glide_margin_ft = None;
        let mut alert = None;
        if self.has_profile_type::<DeadStickLandingProfile>() && !state.on_ground {
            // An optimistic bound. Even a direct, clean, still-air glide
            // needs this much altitude. The planned path can cost more.
            let distance = state
                .position_ft
                .distance_to(self.runway_frame.touchdown_point_ft());
            let margin = state.alt_agl_ft - distance / self.config.performance.glide_ratio.max(1.);
            self.supervisor.glide_margin_ft = Some(margin.round());
            if margin < 0. && state.alt_agl_ft > 100. {
                alert =
                    Some("even direct glide to aim point has negative nominal margin".to_owned());
            }
        }
        if let Some(plan) = self.profile_mut::<PlanProfile>() {
            if let Some(constraint) = plan.violated_constraints().next() {
                alert = Some(format!("hard obligation violated: {}", constraint.id));
            }
        }
        if alert != self.supervisor.alert {
            if let Some(reason) = &alert {
                self.push_event(reason.clone());
            }
            self.supervisor.alert = alert;
        }
        self.sync_gates(state.t_sim, true);
        if !self.has_profile_type::<Glide>() && self.supervisor.pending.is_empty() {
            self.supervisor.decision_due_s = None;
        }
        if let Some(plan) = self.profile_mut::<PlanProfile>() {
            let (lo, hi) = plan.vertical_limits();
            if lo > hi {
                self.take_over("incompatible active altitude obligations");
                return;
            }
        }
        if let Some(pitch) = &mut g.target_pitch_deg {
            *pitch = pitch.clamp(
                -self.config.limits.max_pitch_down_deg,
                self.config.limits.max_pitch_up_deg,
            );
        }
        if let Some(b) = &mut g.target_bank_deg {
            let max = self.config.limits.max_bank_enroute_deg;
            *b = b.clamp(-max, max);
        }
        if !state.on_ground
            && matches!(
                g.vertical_mode,
                VerticalMode::Tecs
                    | VerticalMode::PitchForAirspeed
                    | VerticalMode::GlidepathTrack
                    | VerticalMode::AltitudeHold
            )
        {
            let (lo, hi) = speed_bounds(&self.config);
            if let Some(v) = &mut g.target_speed_kt {
                if !(lo..=hi).contains(v) {
                    *v = self.config.performance.vbg_kt;
                    const NOTE: &str = "invalid speed target replaced";
                    if self.supervisor.intervention.as_deref() != Some(NOTE) {
                        self.supervisor.intervention = Some(NOTE.into());
                        self.push_event(NOTE.into());
                    }
                }
            }
        }
        if !self.supervisor.capabilities.power {
            g.throttle_limit = Some((0., 0.));
        }
    }
}

struct Glide(f64);
impl GuidanceProfile for Glide {
    fn name(&self) -> &'static str {
        "emergency_glide"
    }
    fn owns(&self) -> AxisSet {
        AxisSet::ALL
    }
    fn contribute(&mut self, state: &AircraftState, _: f64) -> ProfileTick {
        if state.on_ground {
            return ProfileTick::contribution_only(ProfileContribution {
                brakes: Some(1.),
                ..Default::default()
            });
        }
        ProfileTick::contribution_only(ProfileContribution {
            target_bank_deg: Some(0.),
            vertical_mode: Some(VerticalMode::PitchForAirspeed),
            target_speed_kt: Some(self.0),
            throttle_limit: Some((0., 0.)),
            ..Default::default()
        })
    }
}

impl ActuatorCommands {
    pub fn restrict(&mut self, axes: AxisSet, throttle: f64) {
        self.axes = axes;
        if !axes.contains(Axis::Lateral) {
            self.aileron = 0.;
            self.rudder = 0.;
            self.slip = 0.;
        }
        if axes != AxisSet::ALL {
            self.pivot_brake = 0.;
            self.brakes = 0.;
        }
        if !axes.contains(Axis::Vertical) {
            self.elevator = 0.;
            self.flaps = None;
            self.gear_down = None;
            self.parking_brake = None;
        }
        if !axes.contains(Axis::Speed) {
            self.throttle = throttle;
        }
    }
    pub fn finite(&self) -> bool {
        [
            self.aileron,
            self.elevator,
            self.rudder,
            self.slip,
            self.throttle,
            self.brakes,
            self.pivot_brake,
            self.parking_brake.unwrap_or(0.),
        ]
        .into_iter()
        .all(f64::is_finite)
    }
}

/// Takeoff-position gate for a `fly` plan that starts on the ground (a
/// takeoff, or closed traffic), against the runway it takes off from:
/// on the centerline, on the pavement, lined up, stopped, with enough
/// runway ahead. Returns the run ahead on success.
fn validate_takeoff_position(
    state: &AircraftState,
    runway_frame: &crate::guidance::runway_geometry::RunwayFrame,
    runway_ident: &str,
) -> Result<super::profiles::TakeoffRun, String> {
    let pos_rwy = runway_frame.to_runway_frame(state.position_ft);
    let along = pos_rwy.x;
    let cross = pos_rwy.y;
    let length = runway_frame.runway.length_ft;
    let course = runway_frame.runway.course_deg;
    let heading_err = crate::types::wrap_degrees_180(course - state.heading_deg).abs();

    if cross.abs() > runway_frame.half_width_plus_ft(0.).min(100.) {
        return Err(format!(
            "aircraft is {:.0} ft off runway {} centerline (outside the permitted width). Taxi onto the runway first — call engage_line_up runway={} to move into position.",
            cross.abs(), runway_ident, runway_ident
        ));
    }
    if along < 0.0 || along > length {
        return Err(format!(
            "aircraft is at along-track {:.0} ft on runway {} (runway extends 0..{:.0} ft). Position is not on the runway — use engage_taxi or engage_line_up to get here first.",
            along, runway_ident, length
        ));
    }
    if heading_err > 15.0 {
        return Err(format!(
            "aircraft heading {:.0}° is not aligned with runway {} course {:.0}° (Δ={:.0}° > 15°). Call engage_line_up runway={} and wait for it to finish before taking off.",
            state.heading_deg, runway_ident, course, heading_err, runway_ident
        ));
    }
    if state.gs_kt > 3.0 {
        return Err(format!(
            "aircraft moving at {:.1} kt — stop before taking off (usually means engage_line_up is still in progress)",
            state.gs_kt
        ));
    }
    let start_along = along.max(0.0);
    let usable = length - start_along;
    // Existing simulator heuristic only. No takeoff performance prediction.
    const MIN_USABLE_LENGTH_FT: f64 = 1000.0;
    if usable < MIN_USABLE_LENGTH_FT {
        return Err(format!(
            "only {:.0} ft of runway {} available from current position (min {:.0} ft). \
             Not enough room to accelerate to Vr. Taxi back to a position with more runway ahead.",
            usable, runway_ident, MIN_USABLE_LENGTH_FT
        ));
    }
    Ok(super::profiles::TakeoffRun {
        start_along_ft: start_along,
        usable_length_ft: usable,
    })
}
