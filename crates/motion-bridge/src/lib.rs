//! `motion-bridge` converts the output of text-to-motion models, such as SMPL
//! pose parameters and joint positions, into standard animation formats like
//! BVH and glTF.
//!
//! The crate is in early development. See the project roadmap in the
//! repository README for the planned API.
//!
//! # Overview
//!
//! Every reader produces, and every writer consumes, one canonical form:
//!
//! - a [`Skeleton`]: joint names, parents and rest-pose offsets;
//! - a [`MotionClip`]: the frame rate, the root translation per frame and
//!   the local rotation of every joint per frame.
//!
//! The [`rotation`] module converts between quaternions and the rotation
//! encodings used by motion formats, the [`smpl`] module describes the
//! SMPL joint layouts and reads their parameters, the [`joints`] module
//! reads joint positions and the [`ik`] module recovers joint rotations from
//! them, the [`retarget`] module renames joints for common rigs, the
//! [`npy`] module reads NumPy files, and the [`bvh`] and [`gltf`] modules
//! write BVH and GLB files.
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

pub mod bvh;
mod clip;
pub mod gltf;
pub mod ik;
pub mod joints;
pub mod npy;
mod numpy_input;
pub mod retarget;
pub mod rotation;
mod skeleton;
pub mod smpl;

pub use clip::{ClipError, MotionClip, UpAxis};
pub use skeleton::{Joint, Skeleton, SkeletonError, SkeletonJsonError};

/// Version of this crate, as declared in `Cargo.toml`.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");
