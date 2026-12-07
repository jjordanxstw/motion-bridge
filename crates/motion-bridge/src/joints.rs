//! Joint positions, as written by HumanML3D-style text-to-motion models.
//!
//! Many text-to-motion models output the world position of every joint in
//! every frame, usually as a NumPy array of shape `[frames, 22, 3]` in the
//! HumanML3D joint layout: the first 22 SMPL joints, Y up, in meters.
//! [`JointPositions`] reads such arrays, and [`JointPositions::to_clip`]
//! turns them into a [`MotionClip`] with the inverse kinematics of the
//! [`ik`] module.
//!
//! # Example
//!
//! ```no_run
//! use motion_bridge::joints::{self, JointsOptions};
//!
//! let clip = joints::read_file("generated.npy", &JointsOptions::default())?;
//! println!("{} frames at {} fps", clip.frame_count(), clip.fps());
//! # Ok::<(), motion_bridge::joints::JointsError>(())
//! ```

use std::fs::File;
use std::io::{BufReader, Read, Seek};
use std::path::Path;

use glam::DVec3;
use thiserror::Error;

use crate::ik::{self, BoneAim, IkError, IkOptions, PositionError, TwistMode};
use crate::npy::{NpyArray, NpyError, NpzArchive};
use crate::numpy_input::{self, FPS_KEYS, NumpyFile, read_first};
use crate::smpl::{DEFAULT_FPS, SmplLayout};
use crate::{MotionClip, Skeleton, UpAxis};

/// Array names that hold the joint positions in a `.npz` archive, in the
/// order they are tried.
const POSITION_KEYS: [&str; 3] = ["joints", "joint_positions", "positions"];

/// The shapes that the reader accepts, for error messages.
const EXPECTED_SHAPES: &str = "expected [frames, joints, 3] or [frames, joints * 3]";

/// The world positions of a skeleton's joints over a number of frames, as
/// stored in a file.
///
/// Call [`JointPositions::to_clip`] to recover joint rotations and get a
/// [`MotionClip`].
///
/// # Supported files
///
/// A `.npy` file holds the positions alone, in meters, as an array of shape
/// `[frames, joints, 3]` or `[frames, joints * 3]`. A leading dimension of
/// length 1, as in `[1, frames, joints, 3]`, is dropped.
///
/// A `.npz` archive holds the positions in an array named `joints`,
/// `joint_positions` or `positions`, and may hold the frame rate in a
/// scalar named `mocap_framerate`, `mocap_frame_rate`, `fps` or
/// `frame_rate`.
#[derive(Debug, Clone, PartialEq)]
pub struct JointPositions {
    positions: Vec<DVec3>,
    joint_count: usize,
    fps: Option<f64>,
}

impl JointPositions {
    /// Creates joint positions from raw data.
    ///
    /// `positions` holds the position of every joint in every frame, in
    /// meters, frame by frame: the position of joint `j` at frame `f` is
    /// `positions[f * joint_count + j]`.
    ///
    /// # Errors
    ///
    /// Returns a [`JointsError`] if the number of positions is not a
    /// positive multiple of a positive `joint_count`, if a position is not
    /// finite, or if the frame rate is not positive.
    pub fn new(
        positions: Vec<DVec3>,
        joint_count: usize,
        fps: Option<f64>,
    ) -> Result<Self, JointsError> {
        if joint_count == 0 || positions.is_empty() || positions.len() % joint_count != 0 {
            return Err(JointsError::PositionCount {
                count: positions.len(),
                joints: joint_count,
            });
        }
        if let Some(index) = positions.iter().position(|p| !p.is_finite()) {
            return Err(JointsError::NonFinite {
                frame: index / joint_count,
                joint: index % joint_count,
            });
        }
        if let Some(fps) = fps {
            if !(fps.is_finite() && fps > 0.0) {
                return Err(JointsError::InvalidFps { fps });
            }
        }
        Ok(Self {
            positions,
            joint_count,
            fps,
        })
    }

    /// Reads joint positions from a `.npy` or `.npz` file.
    ///
    /// The format is detected from the file's contents, not its extension.
    ///
    /// # Errors
    ///
    /// Returns a [`JointsError`] if the file cannot be opened or read, or
    /// does not contain valid joint positions.
    pub fn read_file(path: impl AsRef<Path>) -> Result<Self, JointsError> {
        let file = File::open(path)?;
        Self::read(BufReader::new(file))
    }

    /// Reads joint positions from `.npy` or `.npz` data.
    ///
    /// # Errors
    ///
    /// Returns a [`JointsError`] if reading fails or the data does not
    /// contain valid joint positions.
    pub fn read<R: Read + Seek>(reader: R) -> Result<Self, JointsError> {
        match NumpyFile::open(reader).map_err(open_error)? {
            Some(NumpyFile::Archive(mut archive)) => Self::from_npz(&mut archive),
            Some(NumpyFile::Array(array)) => Self::from_npy(array),
            None => Err(JointsError::UnknownFormat),
        }
    }

    /// Reads joint positions from an open `.npz` archive. See
    /// [`JointPositions`] for the arrays it looks for.
    ///
    /// # Errors
    ///
    /// Returns a [`JointsError`] if no positions are found or the arrays are
    /// invalid.
    pub fn from_npz<R: Read + Seek>(archive: &mut NpzArchive<R>) -> Result<Self, JointsError> {
        let Some((name, array)) = read_first(archive, &POSITION_KEYS)? else {
            return Err(JointsError::MissingPositions {
                found: archive.names().map(str::to_owned).collect(),
            });
        };
        let (positions, joint_count) = position_data(name, array)?;
        let fps = match read_first(archive, &FPS_KEYS)? {
            Some((name, array)) => {
                Some(
                    numpy_input::scalar(&array).ok_or_else(|| JointsError::BadShape {
                        name: name.to_owned(),
                        shape: array.shape().to_vec(),
                        expected: "expected a single number",
                    })?,
                )
            }
            None => None,
        };
        Self::new(positions, joint_count, fps)
    }

    /// Creates joint positions from a single array, as stored in a `.npy`
    /// file. There is no frame rate.
    ///
    /// # Errors
    ///
    /// Returns a [`JointsError`] if the array's shape or values are invalid.
    pub fn from_npy(array: NpyArray) -> Result<Self, JointsError> {
        let (positions, joint_count) = position_data("array", array)?;
        Self::new(positions, joint_count, None)
    }

    /// Returns the number of frames.
    #[must_use]
    pub fn frame_count(&self) -> usize {
        self.positions.len() / self.joint_count
    }

    /// Returns the number of joints per frame in the data.
    #[must_use]
    pub fn joint_count(&self) -> usize {
        self.joint_count
    }

    /// Returns the frame rate stored in the file, if any.
    #[must_use]
    pub fn fps(&self) -> Option<f64> {
        self.fps
    }

    /// Returns the positions, frame by frame and joint by joint, in meters.
    #[must_use]
    pub fn positions(&self) -> &[DVec3] {
        &self.positions
    }

    /// Returns the SMPL layout with exactly as many joints as the data:
    /// [`SmplLayout::Body22`] for 22 joints, as in HumanML3D, and
    /// [`SmplLayout::Smpl24`] for 24.
    #[must_use]
    pub fn natural_layout(&self) -> Option<SmplLayout> {
        SmplLayout::from_joint_count(self.joint_count)
    }

    /// Recovers joint rotations and returns the motion as a clip.
    ///
    /// The options choose the joints and the skeleton:
    ///
    /// - with a [`layout`](JointsOptions::layout), the first joints of the
    ///   data are taken to be that SMPL layout's joints, and any further
    ///   joints, such as the hand joints of SMPL-H, are ignored;
    /// - with only a [`skeleton`](JointsOptions::skeleton), the data must
    ///   have exactly its joints, in its order; its tree may be any tree;
    /// - with neither, the data must have 22 or 24 joints, read as the
    ///   matching SMPL layout.
    ///
    /// The skeleton, or the layout's default skeleton, gives the rest pose
    /// and the joint names; see [`BoneLengths`] for the bone lengths. Knees
    /// and elbows are treated as hinges ([`SmplLayout::hinges`]) when the
    /// skeleton has an SMPL tree.
    ///
    /// # Errors
    ///
    /// Returns a [`JointsError`] if the options do not fit the data or the
    /// frame rate is invalid.
    pub fn to_clip(&self, options: &JointsOptions) -> Result<MotionClip, JointsError> {
        self.to_clip_with_error(options).map(|(clip, _)| clip)
    }

    /// Like [`JointPositions::to_clip`], but also returns how far the joints
    /// of the clip are from the positions in the data.
    ///
    /// The error is zero, up to rounding, when the data comes from a rigid
    /// skeleton and [`BoneLengths::FromData`] is used. Generated motion,
    /// whose bone lengths vary slightly from frame to frame, shows a small
    /// error.
    ///
    /// # Errors
    ///
    /// See [`JointPositions::to_clip`].
    pub fn to_clip_with_error(
        &self,
        options: &JointsOptions,
    ) -> Result<(MotionClip, PositionError), JointsError> {
        let template = self.template(options)?;
        let joints = template.joint_count();
        let to_y_up = options.up_axis.to_y_up();
        let positions: Vec<DVec3> = self
            .positions
            .chunks_exact(self.joint_count)
            .flat_map(|frame| frame[..joints].iter().map(|p| to_y_up * *p))
            .collect();

        let skeleton = match options.bone_lengths {
            BoneLengths::FromData => ik::fit_skeleton(&template, &positions)?,
            BoneLengths::FromSkeleton => template,
        };
        // Knees and elbows are hinges when the skeleton has an SMPL tree.
        let hinges = SmplLayout::from_joint_count(joints)
            .filter(|layout| layout.skeleton_mismatch(&skeleton).is_none())
            .map(SmplLayout::hinges)
            .unwrap_or_default();
        // Bones measured in the data reach for the positions; the
        // skeleton's own bones keep the data's directions, and so the pose.
        let aim = match options.bone_lengths {
            BoneLengths::FromData => BoneAim::Reach,
            BoneLengths::FromSkeleton => BoneAim::Direction,
        };
        let ik_options = IkOptions {
            twist: options.twist,
            hinges,
            aim,
        };
        let fps = options.fps.or(self.fps).unwrap_or(DEFAULT_FPS);
        let clip = ik::solve(&skeleton, &positions, fps, &ik_options)?;
        let error = ik::position_error(&clip, &positions)?;
        Ok((clip, error))
    }

    /// Returns the template skeleton for these options, after checking that
    /// the data has its joints.
    fn template(&self, options: &JointsOptions) -> Result<Skeleton, JointsError> {
        match (options.layout, &options.skeleton) {
            (Some(layout), skeleton) => {
                if self.joint_count < layout.joint_count() {
                    return Err(JointsError::TooFewJoints {
                        layout,
                        joints: self.joint_count,
                    });
                }
                match skeleton {
                    Some(skeleton) => match layout.skeleton_mismatch(skeleton) {
                        Some(reason) => Err(JointsError::SkeletonMismatch { reason }),
                        None => Ok(skeleton.clone()),
                    },
                    None => Ok(layout.default_skeleton()),
                }
            }
            (None, Some(skeleton)) => {
                if skeleton.joint_count() == self.joint_count {
                    Ok(skeleton.clone())
                } else {
                    Err(JointsError::SkeletonMismatch {
                        reason: format!(
                            "it has {} joints, but the data has {}",
                            skeleton.joint_count(),
                            self.joint_count
                        ),
                    })
                }
            }
            (None, None) => self
                .natural_layout()
                .map(SmplLayout::default_skeleton)
                .ok_or(JointsError::UnknownLayout {
                    joints: self.joint_count,
                }),
        }
    }
}

/// Where the bone lengths of the skeleton come from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum BoneLengths {
    /// Measure each bone in the data and use its mean length, keeping the
    /// directions of the skeleton's rest pose ([`ik::fit_skeleton`]). Bones
    /// aim from where their joint landed ([`BoneAim::Reach`]), so the clip
    /// follows the data as closely as a rigid skeleton can, even where the
    /// data's bone lengths change from frame to frame.
    #[default]
    FromData,
    /// Use the skeleton as it is. Bones point the way they do in the data
    /// ([`BoneAim::Direction`]), but joints land on the data only where the
    /// skeleton's proportions match it.
    FromSkeleton,
}

/// Options for [`JointPositions::to_clip`] and [`read_file`].
#[derive(Debug, Clone, Default)]
#[non_exhaustive]
pub struct JointsOptions {
    /// The SMPL layout of the first joints of the data. `None` follows the
    /// [`skeleton`](JointsOptions::skeleton) if one is given, and otherwise
    /// the number of joints in the data (22 or 24).
    pub layout: Option<SmplLayout>,
    /// The frame rate, overriding the one in the file. Without either,
    /// [`DEFAULT_FPS`] is used.
    pub fps: Option<f64>,
    /// The up axis of the data's coordinates.
    pub up_axis: UpAxis,
    /// The rest pose and joint names. `None` uses the layout's approximate
    /// [`SmplLayout::default_skeleton`].
    pub skeleton: Option<Skeleton>,
    /// Where the bone lengths come from.
    pub bone_lengths: BoneLengths,
    /// How to choose the twist of bones, which positions do not show.
    pub twist: TwistMode,
}

/// Reads joint positions from a `.npy` or `.npz` file and converts them
/// into a motion clip.
///
/// This is [`JointPositions::read_file`] followed by
/// [`JointPositions::to_clip`].
///
/// # Errors
///
/// Returns a [`JointsError`] if the file cannot be read or does not contain
/// valid joint positions, or if the options do not fit the data.
pub fn read_file(
    path: impl AsRef<Path>,
    options: &JointsOptions,
) -> Result<MotionClip, JointsError> {
    JointPositions::read_file(path)?.to_clip(options)
}

/// The ways in which reading joint positions can fail.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum JointsError {
    /// Opening or reading the file failed.
    #[error(transparent)]
    Io(#[from] std::io::Error),
    /// The file is not a valid NumPy file.
    #[error(transparent)]
    Npy(#[from] NpyError),
    /// The file is neither a `.npz` archive nor a `.npy` array.
    #[error("not a NumPy file: expected a .npy array or a .npz archive")]
    UnknownFormat,
    /// The `.npy` file holds pickled Python objects instead of an array.
    #[error(
        "the .npy file holds pickled Python objects, not a numeric array; \
         save the joint positions alone with numpy.save"
    )]
    Pickled,
    /// The archive has no array with joint positions.
    #[error(
        "no joint positions found: expected an array named `joints`, `joint_positions` or \
         `positions`; the archive contains {}",
        numpy_input::list_names(found)
    )]
    MissingPositions {
        /// Names of the arrays in the archive.
        found: Vec<String>,
    },
    /// An array has the wrong shape.
    #[error("`{name}` has shape {shape:?}, but {expected}")]
    BadShape {
        /// Name of the array.
        name: String,
        /// Its shape.
        shape: Vec<usize>,
        /// What was expected.
        expected: &'static str,
    },
    /// The array holds several motions.
    #[error(
        "`{name}` holds {count} motions (shape [{count}, frames, joints, 3]); \
         save one of them, for example array[0]"
    )]
    SeveralMotions {
        /// Name of the array.
        name: String,
        /// Number of motions.
        count: usize,
    },
    /// The array looks like `[joints, 3, frames]`, with time last.
    #[error(
        "`{name}` has shape {shape:?}, which looks like [joints, 3, frames]; \
         save it as [frames, joints, 3], for example with numpy.transpose(array, (2, 0, 1))"
    )]
    TimeLast {
        /// Name of the array.
        name: String,
        /// Its shape.
        shape: Vec<usize>,
    },
    /// The number of positions is not a positive multiple of a positive
    /// number of joints.
    #[error("{count} positions are not a whole number of frames of {joints} joints")]
    PositionCount {
        /// Number of positions.
        count: usize,
        /// Joints per frame.
        joints: usize,
    },
    /// A position contains NaN or an infinity.
    #[error("the position of joint {joint} at frame {frame} is not finite")]
    NonFinite {
        /// Index of the frame.
        frame: usize,
        /// Index of the joint.
        joint: usize,
    },
    /// The frame rate in the file is not a positive number.
    #[error("the frame rate in the file must be a positive number, got {fps}")]
    InvalidFps {
        /// The rejected frame rate.
        fps: f64,
    },
    /// The data's joint count is not a known layout, and no layout or
    /// skeleton was given.
    #[error(
        "{joints} joints per frame is not a known layout; expected 22 (HumanML3D, SMPL body) or \
         24 (SMPL), or choose a layout to keep the first 22 or 24 joints, or supply a skeleton \
         with {joints} joints"
    )]
    UnknownLayout {
        /// Joints per frame in the data.
        joints: usize,
    },
    /// The requested layout needs more joints than the data has.
    #[error("the {layout} layout needs {} joints, but the data has {joints}", layout.joint_count())]
    TooFewJoints {
        /// The requested layout.
        layout: SmplLayout,
        /// Joints per frame in the data.
        joints: usize,
    },
    /// The supplied skeleton does not fit the data or the layout.
    #[error("the skeleton does not match: {reason}")]
    SkeletonMismatch {
        /// What does not match.
        reason: String,
    },
    /// Recovering rotations failed.
    #[error(transparent)]
    Ik(#[from] IkError),
}

/// Converts an error from opening a NumPy file, keeping I/O errors as
/// [`JointsError::Io`] and turning the "unsupported type `|O`" error into a
/// hint about pickles.
fn open_error(error: NpyError) -> JointsError {
    match error {
        NpyError::Io(error) => JointsError::Io(error),
        error if numpy_input::is_pickle(&error) => JointsError::Pickled,
        other => JointsError::Npy(other),
    }
}

/// Checks the shape of an array of joint positions and returns the
/// positions and the number of joints.
fn position_data(name: &str, array: NpyArray) -> Result<(Vec<DVec3>, usize), JointsError> {
    let joints = match *array.shape() {
        [1, frames, joints, 3] | [frames, joints, 3] if frames > 0 && joints > 0 => joints,
        [count, frames, joints, 3] if count > 1 && frames > 0 && joints > 0 => {
            return Err(JointsError::SeveralMotions {
                name: name.to_owned(),
                count,
            });
        }
        [joints, 3, frames] if joints > 0 && frames > 0 => {
            return Err(JointsError::TimeLast {
                name: name.to_owned(),
                shape: array.shape().to_vec(),
            });
        }
        [frames, values] if frames > 0 && values > 0 && values % 3 == 0 => values / 3,
        _ => {
            return Err(JointsError::BadShape {
                name: name.to_owned(),
                shape: array.shape().to_vec(),
                expected: EXPECTED_SHAPES,
            });
        }
    };
    let positions = array
        .into_data()
        .chunks_exact(3)
        .map(DVec3::from_slice)
        .collect();
    Ok((positions, joints))
}
