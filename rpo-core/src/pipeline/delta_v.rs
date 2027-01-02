//! Δv of a whole plan: the Lambert transfer and the waypoint legs.

use crate::elements::eci_ric_dcm::eci_to_ric_dv;
use crate::mission::burns::{combine_burns, mission_burns, total_dv_km_s};
use crate::mission::types::{Maneuver, WaypointMission};
use crate::pipeline::errors::PipelineError;
use crate::pipeline::types::TransferResult;

/// Total Δv (km/s) of a transfer followed by a waypoint mission.
///
/// The Lambert arrival burn and the first waypoint burn happen at the same
/// instant, so they count as one burn, like every other pair at one epoch (see
/// [`crate::mission::burns`]). The total is therefore at most the transfer Δv
/// plus the mission Δv. Without a transfer it is the mission Δv.
///
/// # Invariants
/// - `mission` starts from the perch state `transfer` delivers
///
/// # Errors
/// Returns [`PipelineError::Frame`] if the chief state at arrival defines no RIC frame.
pub fn plan_total_dv_km_s(
    transfer: &TransferResult,
    mission: &WaypointMission,
) -> Result<f64, PipelineError> {
    let Some(lambert) = &transfer.plan.transfer else {
        return Ok(mission.total_dv_km_s);
    };
    let arrival = Maneuver {
        dv_ric_km_s: eci_to_ric_dv(&lambert.arrival_dv_eci_km_s, &transfer.perch_chief)?,
        epoch: transfer.arrival_epoch,
    };
    let burns = combine_burns(std::iter::once(arrival).chain(mission_burns(&mission.legs)));
    Ok(lambert.departure_dv_eci_km_s.norm() + total_dv_km_s(&burns))
}
