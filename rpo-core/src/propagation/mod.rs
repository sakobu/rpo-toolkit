//! J2 and J2+drag relative propagation in closed form, plus absolute two-body and J2 propagation of single spacecraft.

pub mod covariance;
pub mod differential_drag;
pub mod j2_numerical;
pub mod j2_params;
pub mod keplerian;
pub mod lambert;
pub mod propagator;
pub mod secular;
pub mod stm;

pub use covariance::{
    ric_accuracy_to_roe_covariance, CovarianceError,
    CovarianceState, LegCovarianceReport, ManeuverUncertainty, MissionCovarianceReport,
    NavigationAccuracy,
};
pub use differential_drag::{
    drag_displacement, drag_sampling, fit_drag_rates, propagate_roe_j2_drag, DragConfig,
    DragFitError, DragSampling, RoeRateHarmonic, RoeRates,
};
pub use j2_numerical::propagate_j2_numerical;
pub use j2_params::{compute_j2_params, J2Params};
pub use keplerian::{propagate_keplerian, sample_orbit_eci};
pub use lambert::{LambertConfig, LambertError, LambertTransfer, TransferDirection};
pub use propagator::{PropagatedState, PropagationError, PropagationModel};
pub use secular::{advance_mean, propagate_roe_j2};
pub use stm::{compute_stm, compute_stm_with_params};
