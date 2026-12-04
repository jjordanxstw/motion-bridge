//! `motion-bridge` converts the output of text-to-motion models, such as SMPL
//! pose parameters and joint positions, into standard animation formats like
//! BVH and glTF.
//!
//! The crate is in early development. See the project roadmap in the
//! repository README for the planned API.
//!
//! # Overview
//!
//! Every reader produces, and every writer consumes, one canonical form,
//! starting with a [`Skeleton`]: joint names, parents and rest-pose offsets.
//!
//! The [`rotation`] module converts between quaternions and the rotation
//! encodings used by motion formats.
//!
//! # Conventions
//!
//! - Rotations are unit quaternions in double precision ([`glam::DQuat`]).
//! - Coordinates are right-handed and Y-up, with distances in meters.
//! - Angles are in radians unless a format says otherwise.
//!
//! The crate re-exports [`glam`] so that you can use the same version of its
//! math types.

pub use glam;

pub mod rotation;
mod skeleton;

pub use skeleton::{Joint, Skeleton, SkeletonError};

/// Version of this crate, as declared in `Cargo.toml`.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");
