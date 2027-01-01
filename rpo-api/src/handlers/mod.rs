//! Handler modules for the 3 server-side operations.

pub mod drag;
pub mod mc;
pub mod validate;

pub(crate) use drag::handle_extract_drag;
pub(crate) use mc::handle_mc;
pub(crate) use validate::handle_validate;
