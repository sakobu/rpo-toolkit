//! Element conversions, ROE computation, frame mapping, and impulsive burns.

pub mod earth_rotation;
pub mod eci_ecef;
pub mod eci_ric_dcm;
pub mod eclipse;
pub mod equator_of_date;
pub mod geodetic;
pub mod keplerian_conversions;
pub mod gve;
pub mod mean_osculating;
pub mod roe_to_ric;
pub mod roe;

pub use earth_rotation::earth_rotation_angle_rad;
pub use eci_ecef::{
    ecef_to_eci_dcm, ecef_to_eci_position_km, ecef_to_eci_state_km, eci_to_ecef_dcm,
    eci_to_ecef_position_km, eci_to_ecef_state_km, EciEcefTransform,
};
pub use eci_ric_dcm::{
    eci_to_ric_dcm, eci_to_ric_dv, eci_to_ric_relative, ric_to_eci_dv, ric_to_eci_position,
    ric_to_eci_state, DcmError,
};
pub use eclipse::{
    compute_celestial_snapshots, compute_eclipse_from_states, compute_eclipse_state,
    find_eclipse_intervals, moon_position_eci_km, sun_position_eci_km, EclipseGeometryError,
};
pub use equator_of_date::{dcm_eci_to_equator_of_date, earth_pole_eci};
pub use geodetic::{ecef_to_geodetic, geodetic_to_ecef_km, GeodeticError};
pub use keplerian_conversions::{keplerian_to_state, state_to_keplerian, ConversionError};
pub use gve::{apply_maneuver, maneuver_jacobian};
pub use mean_osculating::{mean_to_state, state_to_mean};
pub use roe_to_ric::{
    ric_position_to_roe, ric_to_roe, roe_to_ric, roe_to_ric_jacobian, RicError,
};
pub use roe::{compute_roe, deputy_from_roe, wrap_angle};
