//! `motion-bridge` converts the output of text-to-motion models, such as SMPL
//! pose parameters and joint positions, into standard animation formats like
//! BVH and glTF.
//!
//! The crate is in early development. See the project roadmap in the
//! repository README for the planned API.

/// Version of this crate, as declared in `Cargo.toml`.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");
