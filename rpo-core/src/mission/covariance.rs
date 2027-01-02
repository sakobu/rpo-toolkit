//! Mission-level covariance propagation orchestration.
//!
//! Threads covariance propagation kernels from `propagation::covariance`
//! across a multi-leg waypoint mission.

use nalgebra::Vector3;
use num_traits::ToPrimitive;

use crate::propagation::covariance::propagate::update_covariance_at_maneuver;
use crate::propagation::covariance::types::{
    CovarianceState, LegCovarianceReport, ManeuverUncertainty, MissionCovarianceReport, NavigationAccuracy,
};
use crate::propagation::covariance::CovarianceError;
use crate::propagation::propagator::PropagationModel;
use crate::types::{Matrix6, QuasiNonsingularROE};

use super::coast_covariance::{CoastCovariance, CovarianceExtremes};
use super::config::SafetyConfig;
use super::types::WaypointMission;

/// Propagate covariance across a complete waypoint mission.
///
/// For each leg in the mission:
/// 1. Update covariance at the burn that starts a coast (add execution error via
///    B matrix): the one that starts the leg, then the COLA and rejoin burns if it
///    has them. At a waypoint this is one burn, the arrival of the leg before
///    plus the departure, with one execution error (see [`crate::mission::burns`])
/// 2. Propagate covariance through that coast, with its share of the `n_steps`
///    samples of the leg. A burn inside the leg has two samples, just before and
///    just after it
/// 3. At each sample: project to RIC, compute 3σ bounds and Mahalanobis distance
/// 4. Search every coast for the largest 3σ bound, the smallest Mahalanobis
///    distance and the largest probability of being inside the keep-out sphere,
///    which do not depend on `n_steps`
///
/// The burn at the last waypoint moves no position inside the mission, so its
/// error does not enter the report.
///
/// The function takes a completed `WaypointMission` as input and produces
/// covariance overlays — it does not modify the mission plan.
///
/// # Invariants
/// - `mission` must be a valid completed waypoint mission (from `plan_waypoint_mission`)
/// - `initial_covariance` must be symmetric PSD (6×6 ROE-space covariance)
/// - `n_steps` of 0 produces a single sample at departure per leg; typical values 50–200
/// - The `propagator` should match the one used to plan the mission
///
/// # Arguments
/// * `mission` - Planned waypoint mission (provides leg TOFs, Δv, chief elements)
/// * `initial_covariance` - Initial ROE covariance (from `ric_accuracy_to_roe_covariance`)
/// * `navigation_accuracy` - Navigation accuracy used to derive `initial_covariance` (recorded in report)
/// * `maneuver_uncertainty` - Optional maneuver execution uncertainty
/// * `propagator` - Propagation model (J2 or J2+Drag, determines which STM to use)
/// * `safety` - Safety limits. Their keep-out radius asks for the probability of being inside it
/// * `n_steps` - Number of covariance sample points per leg
///
/// # Errors
/// Returns `CovarianceError` if propagation or projection fails.
pub fn propagate_mission_covariance(
    mission: &WaypointMission,
    initial_covariance: &Matrix6,
    navigation_accuracy: &NavigationAccuracy,
    maneuver_uncertainty: Option<&ManeuverUncertainty>,
    propagator: &PropagationModel,
    safety: Option<&SafetyConfig>,
    n_steps: usize,
) -> Result<MissionCovarianceReport, CovarianceError> {
    // Convert to u32 for lossless f64 conversion (n_steps is typically 50-200).
    // Rejects absurd inputs rather than silently saturating.
    let n = u32::try_from(n_steps.max(1)).map_err(|_| CovarianceError::TooManySteps { n_steps })?;
    let mut current_p = *initial_covariance;
    let mut leg_reports = Vec::with_capacity(mission.legs.len());
    let mut terminal_ric_position = Vector3::zeros();
    let mut terminal_sigma3 = Vector3::zeros();
    // What is still to burn at the waypoint the leg starts from, and the state there
    let mut arrival: Option<(Vector3<f64>, QuasiNonsingularROE)> = None;

    for leg in &mission.legs {
        let mut states = Vec::with_capacity(n as usize + 1); // u32 to usize: always safe (usize >= 32 bits)
        let mut leg_max_sigma3 = 0.0_f64;
        let mut leg_min_mahal = f64::INFINITY;
        let mut leg_max_keep_out: Option<f64> = None;

        for segment in leg.segments() {
            // 1. Error of the burn that starts the coast. Only the departure burn is
            // combined with the arrival: `take` leaves nothing for the later ones.
            let (burn_dv, roe_before_burn) = arrival
                .take()
                .map_or((segment.burn.dv_ric_km_s, segment.pre_burn_roe), |(arrival_dv, roe)| {
                    (arrival_dv + segment.burn.dv_ric_km_s, roe)
                });
            if let Some(unc) = maneuver_uncertainty {
                current_p = update_covariance_at_maneuver(
                    &current_p,
                    unc,
                    &burn_dv,
                    &roe_before_burn,
                    &segment.coast.chief,
                )?;
            }
            let coast = CoastCovariance {
                departure: segment.coast,
                duration_s: segment.duration_s,
                propagator,
                departure_covariance_roe: current_p,
                keep_out_radius_km: safety.map(|limits| limits.min_distance_3d_km),
            };

            // 2. and 3. Samples of the coast
            let coast_n = (f64::from(n) * segment.duration_s / leg.tof_s)
                .ceil()
                .max(1.0)
                .to_u32()
                .unwrap_or(n);
            for j in 0..=coast_n {
                // The fraction is exactly 1 at the last sample, so that one is not
                // later than the burn after it.
                let fraction = f64::from(j) / f64::from(coast_n);
                let state = coast.state_at(segment.duration_s * fraction)?;
                let sample = state.report();
                // After the last sample of the last leg these are the values at
                // the end of the mission.
                current_p = state.covariance_roe;
                terminal_ric_position = state.nominal.ric.position_ric_km;
                terminal_sigma3 = sample.sigma3_position_ric_km;
                let elapsed_s = segment.start_s + sample.elapsed_s;
                states.push(CovarianceState { elapsed_s, ..sample });
            }

            // 4. Extremes of the whole coast, not of the samples
            let CovarianceExtremes {
                max_sigma3_position_km,
                min_mahalanobis_distance,
                max_keep_out_probability,
            } = coast.extremes()?;
            leg_max_sigma3 = leg_max_sigma3.max(max_sigma3_position_km);
            leg_min_mahal = leg_min_mahal.min(min_mahalanobis_distance);
            leg_max_keep_out =
                leg_max_keep_out.into_iter().chain(max_keep_out_probability).reduce(f64::max);
        }
        arrival = Some((leg.arrival_maneuver.dv_ric_km_s, leg.pre_arrival_roe));

        leg_reports.push(LegCovarianceReport {
            states,
            max_sigma3_position_km: leg_max_sigma3,
            min_mahalanobis_distance: leg_min_mahal,
            max_keep_out_probability: leg_max_keep_out,
        });
    }

    Ok(MissionCovarianceReport {
        navigation_accuracy: *navigation_accuracy,
        maneuver_uncertainty: maneuver_uncertainty.copied(),
        max_sigma3_position_km: leg_reports
            .iter()
            .map(|leg| leg.max_sigma3_position_km)
            .fold(0.0, f64::max),
        min_mahalanobis_distance: leg_reports
            .iter()
            .map(|leg| leg.min_mahalanobis_distance)
            .fold(f64::INFINITY, f64::min),
        max_keep_out_probability: leg_reports
            .iter()
            .filter_map(|leg| leg.max_keep_out_probability)
            .reduce(f64::max),
        legs: leg_reports,
        terminal_position_ric_km: terminal_ric_position,
        terminal_sigma3_position_ric_km: terminal_sigma3,
    })
}

// ── Mission-level covariance tests ──────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;
    use crate::propagation::covariance::ric_accuracy_to_roe_covariance;
    use crate::mission::waypoints::plan_waypoint_mission;
    use crate::test_helpers::{iss_like_elements, test_epoch};
    use crate::mission::avoidance::ColaConfig;
    use crate::mission::config::MissionConfig;
    use crate::mission::types::{ManeuverLeg, Waypoint};
    use crate::propagation::covariance::sphere_probability::probability_inside_sphere;
    use crate::types::{DepartureState, QuasiNonsingularROE};

    /// Monotonicity margin: trace differences below this are numerical
    /// noise from symmetrization. Set to ~machine-epsilon level.
    const MONOTONICITY_MARGIN: f64 = 1e-20;

    /// Leg boundary continuity tolerance: the end-of-coast covariance
    /// and start-of-next-leg covariance are computed via independent
    /// STM evaluations at the same tau, so they should match to
    /// machine precision. 1e-6 accounts for accumulated floating-point
    /// error across a full orbital period of propagation.
    const LEG_BOUNDARY_CONTINUITY_TOL: f64 = 1e-6;

    /// PSD eigenvalue floor: covariance eigenvalues should be non-negative,
    /// but numerical error from STM propagation and matrix operations can
    /// produce small negative values. -1e-10 km² is well below any
    /// physically meaningful variance.
    const PSD_EIGENVALUE_FLOOR: f64 = -1e-10;

    /// Tolerance for terminal sigma3 matching the last state's sigma3.
    /// Both values come from the same computation path (no independent
    /// STM evaluation), so agreement should be exact up to f64 rounding.
    const TERMINAL_SIGMA3_MATCH_TOL: f64 = 1e-15;

    /// Minimum expected terminal position norm (km) for a waypoint mission.
    /// The test targets a 5 km in-track waypoint; 0.1 km is a loose lower
    /// bound that catches only a zero/degenerate result.
    const TERMINAL_POSITION_MIN_NORM_KM: f64 = 0.1;

    fn default_nav() -> NavigationAccuracy {
        NavigationAccuracy::default()
    }

    fn mission_departure() -> DepartureState {
        DepartureState {
            roe: QuasiNonsingularROE::default(),
            chief: iss_like_elements(),
            epoch: test_epoch(),
        }
    }

    fn single_wp_mission() -> (WaypointMission, PropagationModel) {
        let departure = mission_departure();
        let propagator = PropagationModel::J2Stm;
        let config = MissionConfig::default();
        let tof = departure.chief.period().unwrap() * 0.75;

        let waypoints = vec![Waypoint {
            position_ric_km: Vector3::new(0.0, 5.0, 0.0),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(tof),
            cola: None,
        }];

        let mission = plan_waypoint_mission(&departure, &waypoints, &config, &propagator)
            .expect("single waypoint mission should succeed");
        (mission, propagator)
    }

    fn two_wp_mission() -> (WaypointMission, PropagationModel) {
        let departure = mission_departure();
        let propagator = PropagationModel::J2Stm;
        let config = MissionConfig::default();
        let tof = departure.chief.period().unwrap() * 0.75;

        let waypoints = vec![
            Waypoint {
                position_ric_km: Vector3::new(0.0, 5.0, 0.0),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
                cola: None,
            },
            Waypoint {
                position_ric_km: Vector3::new(2.0, 3.0, 0.0),
                velocity_ric_km_s: Some(Vector3::zeros()),
                tof_s: Some(tof),
                cola: None,
            },
        ];

        let mission = plan_waypoint_mission(&departure, &waypoints, &config, &propagator)
            .expect("two waypoint mission should succeed");
        (mission, propagator)
    }

    fn mission_initial_covariance() -> Matrix6 {
        let nav = default_nav();
        let chief = iss_like_elements();
        ric_accuracy_to_roe_covariance(&nav, &mission_departure().roe, &chief).unwrap()
    }

    #[test]
    fn single_leg_covariance_grows() {
        let (mission, propagator) = single_wp_mission();
        let p0 = mission_initial_covariance();
        let nav = default_nav();

        let report =
            propagate_mission_covariance(&mission, &p0, &nav, None, &propagator, None, 50).unwrap();

        assert_eq!(report.legs.len(), 1);
        assert_eq!(report.legs[0].states.len(), 51); // 0..=50

        // Trace should increase monotonically over the coast arc
        for i in 1..report.legs[0].states.len() {
            let trace_prev = report.legs[0].states[i - 1].covariance_roe.trace();
            let trace_curr = report.legs[0].states[i].covariance_roe.trace();
            assert!(
                trace_curr >= trace_prev - MONOTONICITY_MARGIN,
                "Trace should grow monotonically: step {i}, prev={trace_prev}, curr={trace_curr}"
            );
        }

        assert!(
            report.max_sigma3_position_km > 0.0,
            "Max sigma3 should be positive"
        );
    }

    #[test]
    fn multi_leg_covariance_continuity() {
        let (mission, propagator) = two_wp_mission();
        let p0 = mission_initial_covariance();
        let nav = default_nav();

        // Without maneuver uncertainty: covariance should be continuous at leg boundary
        let report =
            propagate_mission_covariance(&mission, &p0, &nav, None, &propagator, None, 20).unwrap();

        assert_eq!(report.legs.len(), 2);

        // End of leg 0 coast (last sample at tau=tof) should match start of leg 1 (tau=0)
        let p_end_leg0 = report.legs[0].states.last().unwrap().covariance_roe;
        let p_start_leg1 = report.legs[1].states[0].covariance_roe;
        let diff = (p_end_leg0 - p_start_leg1).norm();

        assert!(
            diff < LEG_BOUNDARY_CONTINUITY_TOL,
            "Covariance should be continuous at leg boundary (no unc): diff={diff}"
        );
    }

    #[test]
    fn maneuver_uncertainty_jump() {
        let (mission, propagator) = single_wp_mission();
        let p0 = mission_initial_covariance();
        let nav = default_nav();
        let unc = ManeuverUncertainty::default();
        let initial_trace = p0.trace();

        let report = propagate_mission_covariance(
            &mission,
            &p0,
            &nav,
            Some(&unc),
            &propagator,
            None,
            20,
        )
        .unwrap();

        // First sample includes departure maneuver update → trace should increase
        let first_trace = report.legs[0].states[0].covariance_roe.trace();
        assert!(
            first_trace > initial_trace,
            "Departure maneuver should increase trace: initial={initial_trace}, after={first_trace}"
        );
    }

    /// At a waypoint the arrival and the next departure are one burn. If they
    /// cancel, nothing is fired and the waypoint adds no execution error.
    #[test]
    fn cancelling_burns_at_a_waypoint_add_no_error() {
        let (mut mission, propagator) = two_wp_mission();
        mission.legs[1].departure_maneuver.dv_ric_km_s =
            -mission.legs[0].arrival_maneuver.dv_ric_km_s;
        let report = propagate_mission_covariance(
            &mission,
            &mission_initial_covariance(),
            &default_nav(),
            Some(&ManeuverUncertainty::default()),
            &propagator,
            None,
            20,
        )
        .unwrap();
        let arrived = report.legs[0].states.last().unwrap().covariance_roe;
        let departed = report.legs[1].states[0].covariance_roe;
        assert!((arrived - departed).norm() < crate::constants::COVARIANCE_SYMMETRY_TOL);
    }

    #[test]
    fn zero_maneuver_uncertainty_smooth() {
        let (mission, propagator) = single_wp_mission();
        let p0 = mission_initial_covariance();
        let nav = default_nav();
        let initial_trace = p0.trace();

        let report =
            propagate_mission_covariance(&mission, &p0, &nav, None, &propagator, None, 20).unwrap();

        // Without maneuver uncertainty, first sample (tau=0) should match initial covariance
        let first_trace = report.legs[0].states[0].covariance_roe.trace();
        let diff = (first_trace - initial_trace).abs();
        assert!(
            diff < crate::constants::COVARIANCE_SYMMETRY_TOL,
            "Without unc, first trace should match initial: diff={diff}"
        );
    }

    #[test]
    fn j2drag_covariance_path_consistent() {
        let (mission, _) = single_wp_mission();
        let p0 = mission_initial_covariance();
        let nav = default_nav();

        let j2_report = propagate_mission_covariance(
            &mission,
            &p0,
            &nav,
            None,
            &PropagationModel::J2Stm,
            None,
            20,
        )
        .unwrap();

        let drag = crate::test_helpers::test_drag_config();
        let drag_report = propagate_mission_covariance(
            &mission,
            &p0,
            &nav,
            None,
            &PropagationModel::J2DragStm { drag },
            None,
            20,
        )
        .unwrap();

        assert_eq!(
            j2_report.legs[0].states.len(),
            drag_report.legs[0].states.len()
        );

        let j2_end = j2_report.legs[0].states.last().unwrap().covariance_roe;
        let drag_end = drag_report.legs[0].states.last().unwrap().covariance_roe;
        let diff = (j2_end - drag_end).norm();
        assert!(
            diff < crate::constants::COVARIANCE_SYMMETRY_TOL,
            "J2 and J2+drag should match with zero drag-rate uncertainty: diff={diff}"
        );

        let eig = drag_end.symmetric_eigenvalues();
        assert!(
            eig.min() > PSD_EIGENVALUE_FLOOR,
            "Drag path covariance should be PSD: min_eig={}",
            eig.min()
        );
    }

    /// The new `terminal_sigma3_position_ric_km` field must exactly match
    /// the 3-sigma values from the last state of the last leg.
    #[test]
    fn terminal_sigma3_matches_last_state() {
        let (mission, propagator) = single_wp_mission();
        let p0 = mission_initial_covariance();
        let nav = default_nav();

        let report =
            propagate_mission_covariance(&mission, &p0, &nav, None, &propagator, None, 20).unwrap();

        let last_state = report.legs.last().unwrap().states.last().unwrap();
        let diff = (report.terminal_sigma3_position_ric_km - last_state.sigma3_position_ric_km).norm();
        assert!(
            diff < TERMINAL_SIGMA3_MATCH_TOL,
            "terminal_sigma3 should match last state sigma3: diff={diff}"
        );

        // Terminal position should be non-zero (waypoint at 5 km in-track)
        assert!(
            report.terminal_position_ric_km.norm() > TERMINAL_POSITION_MIN_NORM_KM,
            "terminal position should be near the waypoint, got {:?}",
            report.terminal_position_ric_km
        );
    }

    /// Sample count that puts samples closer than 0.002 rad of chief motion, where the
    /// best sample misses the true extreme by less than [`DENSE_SAMPLE_TOL`].
    const DENSE_STEPS: usize = 4000;

    /// Relative gap allowed between an extreme and the best of
    /// [`DENSE_STEPS`] samples. A minimum `d(t) = hypot(d0, rate * t)` half a
    /// sample away is off by `(rate * t / d0)^2 / 2`, measured below 1e-4 here.
    const DENSE_SAMPLE_TOL: f64 = 1.0e-3;

    /// Above the error of the probability itself, 1e-6.
    const PROBABILITY_TOL: f64 = 1.0e-4;

    /// Keep-out sphere of 100 m, which the deputy passes at a few hundred meters.
    const KEEP_OUT: SafetyConfig = SafetyConfig { min_ei_separation_km: 0.1, min_distance_3d_km: 0.1 };

    /// Relative rounding of an extreme that is also a sample.
    const EXTREME_ROUNDING_TOL: f64 = 1.0e-9;

    /// From 350 m behind the chief to 350 m ahead, then 2 km ahead. The deputy
    /// passes the chief between samples on the later legs, the second one with `cola`.
    fn flyby_mission(cola: Option<ColaConfig>) -> WaypointMission {
        let stop_at = |in_track_km, tof_s, cola| Waypoint {
            position_ric_km: Vector3::new(0.0, in_track_km, 0.0),
            velocity_ric_km_s: Some(Vector3::zeros()),
            tof_s: Some(tof_s),
            cola,
        };
        let departure = DepartureState {
            roe: QuasiNonsingularROE { dlambda: -2.0 / iss_like_elements().a_km, ..Default::default() },
            ..mission_departure()
        };
        let waypoints = [
            stop_at(-0.35, 6000.0, None),
            stop_at(0.35, 4500.0, cola),
            stop_at(2.0, 6000.0, None),
        ];
        plan_waypoint_mission(&departure, &waypoints, &MissionConfig::default(), &PropagationModel::J2Stm)
            .expect("flyby mission should succeed")
    }

    fn flyby_report(
        mission: &WaypointMission,
        position_sigma_km: f64,
        velocity_sigma_km_s: f64,
        n_steps: usize,
    ) -> MissionCovarianceReport {
        let nav = NavigationAccuracy {
            position_sigma_ric_km: Vector3::repeat(position_sigma_km),
            velocity_sigma_ric_km_s: Vector3::repeat(velocity_sigma_km_s),
        };
        let leg = &mission.legs[0];
        let p0 = ric_accuracy_to_roe_covariance(&nav, &leg.pre_departure_roe, &leg.departure_chief_mean)
            .unwrap();
        propagate_mission_covariance(mission, &p0, &nav, None, &PropagationModel::J2Stm, Some(&KEEP_OUT), n_steps).unwrap()
    }

    fn planned_position(leg: &ManeuverLeg, elapsed_s: f64) -> Vector3<f64> {
        let segments = leg.segments();
        let segment = segments.iter().rfind(|s| s.start_s <= elapsed_s).unwrap();
        let DepartureState { roe, chief, epoch } = &segment.coast;
        PropagationModel::J2Stm
            .propagate(roe, chief, *epoch, elapsed_s - segment.start_s)
            .unwrap()
            .ric
            .position_ric_km
    }

    /// Few samples give the same extremes as thousands. The second accuracy, 1 mm and
    /// 1 cm/s, shrinks the ellipsoid to a sliver for moments far shorter than
    /// the scan limit on the chief's motion. With the first, the COLA leg is likeliest
    /// to be inside the keep-out sphere after the COLA. With the third it is before.
    #[test]
    fn extremes_do_not_depend_on_the_samples() {
        check_extremes(&flyby_mission(None));
    }

    /// The same with two burns inside the second leg.
    #[test]
    fn extremes_of_a_leg_with_a_cola_do_not_depend_on_the_samples() {
        let mission = flyby_mission(Some(COLA));
        assert!(mission.legs[1].cola.is_some());
        check_extremes(&mission);
    }

    fn check_extremes(mission: &WaypointMission) {
        for (position_sigma_km, velocity_sigma_km_s) in [(1e-3, 1e-6), (1e-6, 1e-5), (5e-2, 5e-5)] {
            let sparse = flyby_report(mission, position_sigma_km, velocity_sigma_km_s, 7);
            let dense = flyby_report(mission, position_sigma_km, velocity_sigma_km_s, DENSE_STEPS);
            for (i, (few, many)) in sparse.legs.iter().zip(&dense.legs).enumerate() {
                let sampled_min =
                    many.states.iter().map(|s| s.mahalanobis_distance).fold(f64::INFINITY, f64::min);
                let sampled_max =
                    many.states.iter().map(|s| s.sigma3_position_ric_km.max()).fold(0.0, f64::max);
                let (min, max) = (few.min_mahalanobis_distance, few.max_sigma3_position_km);
                assert!(
                    min <= sampled_min * (1.0 + EXTREME_ROUNDING_TOL)
                        && min >= sampled_min * (1.0 - DENSE_SAMPLE_TOL),
                    "leg {i}: minimum {min} sigma, densely sampled {sampled_min}"
                );
                assert!(
                    max >= sampled_max * (1.0 - EXTREME_ROUNDING_TOL)
                        && max <= sampled_max * (1.0 + DENSE_SAMPLE_TOL),
                    "leg {i}: maximum {max} km, densely sampled {sampled_max}"
                );
                let inside = many
                    .states
                    .iter()
                    .map(|s| {
                        let position = planned_position(&mission.legs[i], s.elapsed_s);
                        probability_inside_sphere(
                            &position,
                            &s.covariance_ric_position_km2,
                            KEEP_OUT.min_distance_3d_km,
                        )
                    })
                    .fold(0.0, f64::max);
                let found = few.max_keep_out_probability.unwrap();
                assert!(
                    found > inside - EXTREME_ROUNDING_TOL && found < inside + PROBABILITY_TOL,
                    "leg {i}: probability {found}, densely sampled {inside}"
                );
            }
        }
    }

    /// The mission values are the worst of the legs.
    #[test]
    fn mission_extremes_are_the_worst_leg() {
        let report = flyby_report(&flyby_mission(None), 1e-3, 1e-6, 20);
        let min = report.legs.iter().map(|l| l.min_mahalanobis_distance).fold(f64::INFINITY, f64::min);
        let max = report.legs.iter().map(|l| l.max_sigma3_position_km).fold(0.0, f64::max);
        assert!((report.min_mahalanobis_distance - min).abs() < f64::EPSILON);
        assert!((report.max_sigma3_position_km - max).abs() < f64::EPSILON);
        let inside = report.legs.iter().filter_map(|l| l.max_keep_out_probability).fold(0.0, f64::max);
        assert!(inside > 0.0);
        assert!((report.max_keep_out_probability.unwrap() - inside).abs() < f64::EPSILON);
    }

    const COLA: ColaConfig = ColaConfig { target_distance_km: 0.25, max_dv_km_s: 0.002 };

    fn covariance_of(
        mission: &WaypointMission,
        uncertainty: Option<&ManeuverUncertainty>,
    ) -> MissionCovarianceReport {
        propagate_mission_covariance(
            mission,
            &mission_initial_covariance(),
            &default_nav(),
            uncertainty,
            &PropagationModel::J2Stm,
            None,
            100,
        )
        .unwrap()
    }

    /// Without execution errors a burn does not change the covariance, so a leg
    /// flown in three coasts must end with that of a leg flown in one.
    #[test]
    fn perfect_cola_burns_leave_the_covariance_alone() {
        let plain = covariance_of(&flyby_mission(None), None);
        let with_cola = covariance_of(&flyby_mission(Some(COLA)), None);
        let end = |r: &MissionCovarianceReport| r.legs[1].states.last().unwrap().covariance_roe;
        let off = (end(&plain) - end(&with_cola)).norm() / end(&plain).norm();
        // STM of a coast in parts against the whole coast.
        assert!(off < 1e-9, "relative difference {off}");
    }

    /// Each burn on the leg adds its error where it fires.
    #[test]
    fn cola_burns_add_their_execution_errors() {
        let mission = flyby_mission(Some(COLA));
        let cola = mission.legs[1].cola.unwrap();
        let uncertainty = ManeuverUncertainty::default();
        let report = covariance_of(&mission, Some(&uncertainty));
        let states = &report.legs[1].states;
        assert!(states.windows(2).all(|w| w[0].elapsed_s <= w[1].elapsed_s));
        for segment in [cola.avoidance, cola.rejoin] {
            let pair = states
                .windows(2)
                .find(|w| {
                    (w[0].elapsed_s - segment.start_s).abs() < 1e-9
                        && (w[1].elapsed_s - segment.start_s).abs() < 1e-9
                })
                .expect("a sample before and after the burn");
            let expected = update_covariance_at_maneuver(
                &pair[0].covariance_roe,
                &uncertainty,
                &segment.burn.dv_ric_km_s,
                &segment.pre_burn_roe,
                &segment.coast.chief,
            )
            .unwrap();
            assert!(expected.trace() > pair[0].covariance_roe.trace());
            let off = (expected - pair[1].covariance_roe).norm() / expected.norm();
            assert!(off < 1e-12, "relative difference {off}");
        }
        let plain = covariance_of(&flyby_mission(None), Some(&uncertainty));
        let at_waypoint =
            |r: &MissionCovarianceReport| r.legs[1].states.last().unwrap().covariance_roe.trace();
        assert!(at_waypoint(&report) > at_waypoint(&plain));
    }
}
