//! SMPL-family pose parameters.
//!
//! [SMPL](https://smpl.is.tue.mpg.de/) describes a human body with 24 joints
//! in a fixed tree. Its pose parameters are one axis-angle rotation per
//! joint, relative to the parent, plus a translation of the whole body.
//! Related models (SMPL-H, SMPL-X) and datasets derived from them, such as
//! HumanML3D, share the first 22 joints.
//!
//! This module knows the joint names and the tree. It does **not** contain
//! the SMPL body model or anything computed from it: the model files are
//! distributed by the Max Planck Institute under their own license. Rest
//! offsets come from [`SmplLayout::default_skeleton`], an approximate
//! hand-authored humanoid, or from a skeleton definition that you supply.

//!
//! # Example
//!
//! ```no_run
//! use motion_bridge::UpAxis;
//! use motion_bridge::smpl::{self, SmplOptions};
//!
//! // AMASS data is Z-up; HumanML3D-style output is Y-up (the default).
//! let mut options = SmplOptions::default();
//! options.up_axis = UpAxis::Z;
//! let clip = smpl::read_file("amass_walk.npz", &options)?;
//! # Ok::<(), motion_bridge::smpl::SmplError>(())
//! ```

mod layout;
mod reader;

pub use layout::{JOINT_NAMES, PARENTS, SmplLayout};
pub use reader::{DEFAULT_FPS, SmplError, SmplOptions, SmplParams, read_file};
