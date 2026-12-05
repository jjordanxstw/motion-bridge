//! `motion-bridge` converts the output of text-to-motion models, such as SMPL
//! pose parameters and joint positions, into standard animation formats like
//! BVH and glTF. It is pure Rust: no Blender and no Python are needed.
//!
//! # Quick start
//!
//! ```no_run
//! use motion_bridge::bvh::{self, BvhOptions};
//! use motion_bridge::gltf::{self, GltfOptions};
//! use motion_bridge::joints::{self, JointsOptions};
//! use motion_bridge::retarget::RigNaming;
//! use motion_bridge::smpl::{self, SmplOptions};
//!
//! // SMPL-family pose parameters (SMPL, AMASS, HumanML3D-style output).
//! let clip = smpl::read_file("walk.npz", &SmplOptions::default())?;
//! bvh::write_file(&clip, "walk.bvh", &BvhOptions::default())?;
//!
//! // Joint positions of shape [frames, joints, 3]; rotations are recovered
//! // with inverse kinematics. Rename the joints for Mixamo rigs.
//! let clip = joints::read_file("dance.npy", &JointsOptions::default())?;
//! let clip = RigNaming::Mixamo.joint_map().rename_clip(&clip)?;
//! gltf::write_glb_file(&clip, "dance.glb", &GltfOptions::default())?;
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! The `motion-bridge` command-line tool (crate `motion-bridge-cli`), the
//! Python package `motion-bridge` and a browser previewer are built on this
//! crate; see the repository.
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
//!
//! # Cargo features
//!
//! The crate has no optional features. Its dependencies are pure Rust, so it
//! also builds for WebAssembly.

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
