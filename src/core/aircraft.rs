//! Delivery contract for simulator control-loop commands.
//! Delivery is distinct from aircraft response, even on a reliable transport.
use super::mission_manager::PilotCore;
use super::supervisor::Capabilities;
use crate::types::ActuatorCommands;
use anyhow::{ensure, Result};

pub trait AircraftOutput {
    fn capabilities(&self) -> Capabilities;
    fn send(&self, commands: &ActuatorCommands) -> Result<()>;
    fn relinquish(&self) -> Result<()>;
}

/// The executor serializes emission with commitment and takeover. Late
/// packets are discarded rather than applied to a new mode.
impl PilotCore {
    pub fn deliver(
        &mut self,
        out: &impl AircraftOutput,
        revision: u64,
        commands: &ActuatorCommands,
    ) -> Result<()> {
        if self.supervisor.released {
            return out.relinquish();
        }
        if self.supervisor.revision != revision {
            return Ok(());
        }
        let capabilities = out.capabilities();
        let result = (|| {
            use super::profiles::Axis;
            ensure!(commands.finite(), "invalid command");
            ensure!(
                !commands.axes.contains(Axis::Lateral) || capabilities.lateral,
                "no lateral control"
            );
            ensure!(
                !commands.axes.contains(Axis::Vertical) || capabilities.vertical,
                "no vertical control"
            );
            ensure!(
                !commands.axes.contains(Axis::Speed) || capabilities.power,
                "no throttle control"
            );
            ensure!(
                commands.flaps.is_none() || capabilities.flaps,
                "flaps unavailable"
            );
            ensure!(
                (commands.brakes == 0.
                    && commands.pivot_brake == 0.
                    && commands.parking_brake.is_none())
                    || capabilities.ground,
                "ground controls unavailable"
            );
            if commands.axes.is_empty() {
                return out.relinquish();
            }
            out.send(commands)
        })();
        if let Err(e) = result {
            self.supervisor.last_delivery = Some(format!("failed: {e}"));
            self.take_over("output unavailable; intervention required");
            out.relinquish()?;
            return Err(e);
        }
        Ok(())
    }
}
