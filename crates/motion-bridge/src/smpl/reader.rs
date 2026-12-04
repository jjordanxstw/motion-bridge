//! Reading SMPL-family pose parameters from NumPy files.

use std::fs::File;
use std::io::{BufReader, Read, Seek};
use std::path::Path;

use glam::DVec3;
use thiserror::Error;

use super::SmplLayout;
use crate::npy::{NpyArray, NpyError, NpzArchive};
use crate::{ClipError, MotionClip, Skeleton, UpAxis, rotation};

/// The frame rate assumed when neither the file nor the options give one:
/// 20 frames per second, the rate of HumanML3D and of the text-to-motion
/// models trained on it.
pub const DEFAULT_FPS: f64 = 20.0;

/// Array names that hold the rotations of all joints, in the order they are
/// tried.
const POSE_KEYS: [&str; 3] = ["poses", "pose", "smpl_poses"];
/// Array names that hold the root rotation when it is stored separately.
const ROOT_KEYS: [&str; 2] = ["global_orient", "root_orient"];
/// Array names that hold the other joints' rotations when the root is stored
/// separately.
const BODY_KEYS: [&str; 2] = ["body_pose", "pose_body"];
/// Array names that hold the root translation.
const TRANSLATION_KEYS: [&str; 3] = ["trans", "transl", "smpl_trans"];
/// Array names that hold the frame rate.
const FPS_KEYS: [&str; 4] = ["mocap_framerate", "mocap_frame_rate", "fps", "frame_rate"];

/// Joint counts that the reader accepts, and the models they come from.
const SUPPORTED_JOINT_COUNTS: &str = "22 (body), 24 (SMPL), 52 (SMPL-H) or 55 (SMPL-X)";

/// SMPL-family pose parameters, as stored in a file.
///
/// The parameters hold one axis-angle rotation per joint and frame, an
/// optional root translation per frame and an optional frame rate. Call
/// [`SmplParams::to_clip`] to turn them into a [`MotionClip`].
///
/// # Supported files
///
/// A `.npz` archive is searched for these arrays:
///
/// | Data | Array names | Shape |
/// |---|---|---|
/// | Rotations of all joints | `poses`, `pose` or `smpl_poses` | `[frames, joints * 3]` or `[frames, joints, 3]` |
/// | ...or root and body separately | `global_orient` or `root_orient`, plus `body_pose` or `pose_body` | `[frames, 3]` and `[frames, (joints - 1) * 3]` |
/// | Root translation (optional) | `trans`, `transl` or `smpl_trans` | `[frames, 3]` |
/// | Frame rate (optional) | `mocap_framerate`, `mocap_frame_rate`, `fps` or `frame_rate` | scalar |
///
/// A `.npy` file holds only the rotations, in either of the shapes above.
/// A single frame may also be given as a one-dimensional array.
///
/// The number of joints must be 22 (the body joints shared by SMPL, SMPL-H
/// and SMPL-X), 24 (SMPL), 52 (SMPL-H) or 55 (SMPL-X). Hand and face joints
/// of SMPL-H and SMPL-X are ignored. Other arrays, such as `betas` or
/// `gender`, are ignored too.
#[derive(Debug, Clone, PartialEq)]
pub struct SmplParams {
    poses: Vec<f64>,
    joint_count: usize,
    translations: Option<Vec<f64>>,
    fps: Option<f64>,
}

impl SmplParams {
    /// Creates parameters from raw arrays.
    ///
    /// `poses` holds `frames * joint_count * 3` axis-angle components, frame
    /// by frame and joint by joint, in radians. `translations`, if present,
    /// holds `frames * 3` components in meters.
    ///
    /// # Errors
    ///
    /// Returns an [`SmplError`] if the joint count is not supported, if the
    /// array lengths do not agree, if a value is not finite or if the frame
    /// rate is not positive.
    pub fn new(
        poses: Vec<f64>,
        joint_count: usize,
        translations: Option<Vec<f64>>,
        fps: Option<f64>,
    ) -> Result<Self, SmplError> {
        if !matches!(joint_count, 22 | 24 | 52 | 55) {
            return Err(SmplError::UnsupportedJointCount { count: joint_count });
        }
        let frame_len = joint_count * 3;
        if poses.is_empty() || poses.len() % frame_len != 0 {
            return Err(SmplError::BadLength {
                name: "poses",
                length: poses.len(),
                multiple: frame_len,
            });
        }
        let frames = poses.len() / frame_len;
        check_finite("poses", &poses, frame_len)?;
        if let Some(translations) = &translations {
            if translations.len() != frames * 3 {
                return Err(SmplError::FrameCountMismatch {
                    name: "translations".into(),
                    expected: frames,
                    actual: translations.len() / 3,
                });
            }
            check_finite("translations", translations, 3)?;
        }
        if let Some(fps) = fps {
            if !(fps.is_finite() && fps > 0.0) {
                return Err(SmplError::InvalidFps { fps });
            }
        }
        Ok(Self {
            poses,
            joint_count,
            translations,
            fps,
        })
    }

    /// Reads parameters from a `.npz` or `.npy` file.
    ///
    /// The format is detected from the file's contents, not its extension.
    ///
    /// # Errors
    ///
    /// Returns an [`SmplError`] if the file cannot be opened or read, or
    /// does not contain valid parameters.
    pub fn read_file(path: impl AsRef<Path>) -> Result<Self, SmplError> {
        let file = File::open(path)?;
        Self::read(BufReader::new(file))
    }

    /// Reads parameters from `.npz` or `.npy` data.
    ///
    /// # Errors
    ///
    /// Returns an [`SmplError`] if reading fails or the data does not
    /// contain valid parameters.
    pub fn read<R: Read + Seek>(mut reader: R) -> Result<Self, SmplError> {
        let mut signature = [0u8; 6];
        let length = read_up_to(&mut reader, &mut signature)?;
        reader.rewind()?;
        let signature = &signature[..length];
        if signature.starts_with(b"PK") {
            Self::from_npz(&mut NpzArchive::new(reader)?)
        } else if signature == b"\x93NUMPY" {
            Self::from_npy(NpyArray::read(reader).map_err(pickle_hint)?)
        } else {
            Err(SmplError::UnknownFormat)
        }
    }

    /// Reads parameters from an open `.npz` archive. See [`SmplParams`] for
    /// the arrays it looks for.
    ///
    /// # Errors
    ///
    /// Returns an [`SmplError`] if no rotations are found or the arrays are
    /// invalid.
    pub fn from_npz<R: Read + Seek>(archive: &mut NpzArchive<R>) -> Result<Self, SmplError> {
        let (poses, joint_count) = if let Some((name, array)) = read_first(archive, &POSE_KEYS)? {
            pose_data(name, array)?
        } else {
            let root = read_first(archive, &ROOT_KEYS)?;
            let body = read_first(archive, &BODY_KEYS)?;
            match (root, body) {
                (Some((root_name, root)), Some((body_name, body))) => {
                    join_root_and_body(root_name, &root, body_name, &body)?
                }
                _ => {
                    return Err(SmplError::MissingPoses {
                        found: archive.names().map(str::to_owned).collect(),
                    });
                }
            }
        };
        let frames = poses.len() / (joint_count * 3);

        let translations = match read_first(archive, &TRANSLATION_KEYS)? {
            Some((name, array)) => Some(translation_data(name, array, frames)?),
            None => None,
        };
        let fps = match read_first(archive, &FPS_KEYS)? {
            Some((name, array)) => Some(scalar(name, &array)?),
            None => None,
        };
        Self::new(poses, joint_count, translations, fps)
    }

    /// Creates parameters from a single array of rotations, as stored in a
    /// `.npy` file. There is no translation and no frame rate.
    ///
    /// # Errors
    ///
    /// Returns an [`SmplError`] if the array's shape or values are invalid.
    pub fn from_npy(array: NpyArray) -> Result<Self, SmplError> {
        let (poses, joint_count) = pose_data("array", array)?;
        Self::new(poses, joint_count, None, None)
    }

    /// Returns the number of frames.
    #[must_use]
    pub fn frame_count(&self) -> usize {
        self.poses.len() / (self.joint_count * 3)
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

    /// Returns the axis-angle rotations, frame by frame and joint by joint.
    #[must_use]
    pub fn poses(&self) -> &[f64] {
        &self.poses
    }

    /// Returns the root translations, frame by frame, if the file has them.
    #[must_use]
    pub fn translations(&self) -> Option<&[f64]> {
        self.translations.as_deref()
    }

    /// Returns the layout that [`SmplParams::to_clip`] uses when the options
    /// choose neither a layout nor a skeleton: [`SmplLayout::Smpl24`] for 24
    /// joints and [`SmplLayout::Body22`] otherwise.
    #[must_use]
    pub fn natural_layout(&self) -> SmplLayout {
        if self.joint_count == 24 {
            SmplLayout::Smpl24
        } else {
            SmplLayout::Body22
        }
    }

    /// Converts the parameters into a motion clip.
    ///
    /// # Errors
    ///
    /// Returns an [`SmplError`] if the requested layout needs joints that
    /// the data does not have, if the skeleton does not match the layout, or
    /// if the frame rate is invalid.
    pub fn to_clip(&self, options: &SmplOptions) -> Result<MotionClip, SmplError> {
        let layout = options
            .layout
            .or_else(|| {
                let skeleton = options.skeleton.as_ref()?;
                SmplLayout::from_joint_count(skeleton.joint_count())
            })
            .unwrap_or_else(|| self.natural_layout());
        if layout == SmplLayout::Smpl24 && self.joint_count != 24 {
            return Err(SmplError::LayoutMismatch {
                layout,
                joints: self.joint_count,
            });
        }
        let skeleton = match &options.skeleton {
            Some(skeleton) => {
                check_skeleton(skeleton, layout)?;
                skeleton.clone()
            }
            None => layout.default_skeleton(),
        };
        let fps = options.fps.or(self.fps).unwrap_or(DEFAULT_FPS);

        let to_y_up = options.up_axis.to_y_up();
        let root_offset = skeleton.joints()[0].offset;
        let frames = self.frame_count();
        let joints = layout.joint_count();

        let mut rotations = Vec::with_capacity(frames * joints);
        for frame in self.poses.chunks_exact(self.joint_count * 3) {
            for (joint, axis_angle) in frame.chunks_exact(3).take(joints).enumerate() {
                let q = rotation::quat_from_axis_angle(DVec3::from_slice(axis_angle));
                rotations.push(if joint == 0 { to_y_up * q } else { q });
            }
        }
        let translations = (0..frames)
            .map(|frame| {
                let t = self
                    .translations
                    .as_ref()
                    .map_or(DVec3::ZERO, |all| DVec3::from_slice(&all[frame * 3..]));
                // The root sits at its rest offset plus the translation;
                // rotate that position, then express it relative to the
                // offset again.
                to_y_up * (root_offset + t) - root_offset
            })
            .collect();

        Ok(MotionClip::new(skeleton, fps, translations, rotations)?)
    }
}

/// Options for [`SmplParams::to_clip`] and [`read_file`].
#[derive(Debug, Clone, Default)]
#[non_exhaustive]
pub struct SmplOptions {
    /// The joints to keep. `None` follows the joint count of
    /// [`SmplOptions::skeleton`] if one is given; otherwise it keeps all 24
    /// SMPL joints when the data has them and the 22 body joints if not.
    pub layout: Option<SmplLayout>,
    /// The frame rate, overriding the one in the file. Without either,
    /// [`DEFAULT_FPS`] is used.
    pub fps: Option<f64>,
    /// The up axis of the data's world coordinates. Use [`UpAxis::Z`] for
    /// AMASS and other Z-up motion capture data.
    pub up_axis: UpAxis,
    /// Rest offsets for the joints. It must have the joints of the layout,
    /// with the same parents; names may differ. `None` uses the approximate
    /// [`SmplLayout::default_skeleton`].
    pub skeleton: Option<Skeleton>,
}

/// Reads SMPL-family pose parameters from a `.npz` or `.npy` file and
/// converts them into a motion clip.
///
/// This is [`SmplParams::read_file`] followed by [`SmplParams::to_clip`].
///
/// # Errors
///
/// Returns an [`SmplError`] if the file cannot be read or does not contain
/// valid parameters, or if the options do not fit the data.
///
/// # Example
///
/// ```no_run
/// use motion_bridge::smpl::{self, SmplOptions};
///
/// let clip = smpl::read_file("walk.npz", &SmplOptions::default())?;
/// println!("{} frames at {} fps", clip.frame_count(), clip.fps());
/// # Ok::<(), motion_bridge::smpl::SmplError>(())
/// ```
pub fn read_file(path: impl AsRef<Path>, options: &SmplOptions) -> Result<MotionClip, SmplError> {
    SmplParams::read_file(path)?.to_clip(options)
}

/// The ways in which reading SMPL-family parameters can fail.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum SmplError {
    /// Opening or reading the file failed.
    #[error(transparent)]
    Io(#[from] std::io::Error),
    /// The file is not a valid NumPy file.
    #[error(transparent)]
    Npy(#[from] NpyError),
    /// The file is neither a `.npz` archive nor a `.npy` array.
    #[error("not a NumPy file: expected a .npz archive or a .npy array")]
    UnknownFormat,
    /// The `.npy` file holds pickled Python objects instead of an array.
    #[error(
        "the .npy file holds pickled Python objects, not a numeric array; \
         save the arrays with numpy.savez instead"
    )]
    Pickled,
    /// The archive has no array with joint rotations.
    #[error(
        "no joint rotations found: expected an array named `poses`, `pose` or `smpl_poses`, \
         or `global_orient` with `body_pose`; the archive contains {}",
        list_names(found)
    )]
    MissingPoses {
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
    /// An array's length is not a whole number of frames.
    #[error("`{name}` has {length} values, which is not a positive multiple of {multiple}")]
    BadLength {
        /// Name of the array.
        name: &'static str,
        /// Its length.
        length: usize,
        /// The number of values per frame.
        multiple: usize,
    },
    /// The data has a number of joints that no supported layout uses.
    #[error(
        "{count} joints per frame is not a supported layout; expected {SUPPORTED_JOINT_COUNTS}"
    )]
    UnsupportedJointCount {
        /// Joints per frame in the data.
        count: usize,
    },
    /// Two arrays disagree on the number of frames.
    #[error("`{name}` has {actual} frames, but the rotations have {expected}")]
    FrameCountMismatch {
        /// Name of the array.
        name: String,
        /// Frames in the rotations.
        expected: usize,
        /// Frames in this array.
        actual: usize,
    },
    /// An array contains NaN or an infinity.
    #[error("`{name}` contains a value that is not finite at frame {frame}")]
    NonFinite {
        /// Name of the array.
        name: &'static str,
        /// Index of the frame.
        frame: usize,
    },
    /// The frame rate in the file is not a positive number.
    #[error("the frame rate in the file must be a positive number, got {fps}")]
    InvalidFps {
        /// The rejected frame rate.
        fps: f64,
    },
    /// The requested layout needs joints that the data does not have.
    #[error("the {layout} layout needs data with 24 joints, but the data has {joints}")]
    LayoutMismatch {
        /// The requested layout.
        layout: SmplLayout,
        /// Joints per frame in the data.
        joints: usize,
    },
    /// The supplied skeleton does not have the layout's joints.
    #[error("the skeleton does not match the {layout} layout: {reason}")]
    SkeletonMismatch {
        /// The layout in use.
        layout: SmplLayout,
        /// What does not match.
        reason: String,
    },
    /// The data does not form a valid motion clip.
    #[error(transparent)]
    Clip(#[from] ClipError),
}

fn list_names(names: &[String]) -> String {
    if names.is_empty() {
        "no arrays".to_owned()
    } else {
        names
            .iter()
            .map(|name| format!("`{name}`"))
            .collect::<Vec<_>>()
            .join(", ")
    }
}

/// Turns the "unsupported type `|O`" error into a hint about pickles.
fn pickle_hint(error: NpyError) -> SmplError {
    match error {
        NpyError::UnsupportedType(descr) if descr == "|O" => SmplError::Pickled,
        other => SmplError::Npy(other),
    }
}

/// Fills as much of `buffer` as the reader allows and returns the number of
/// bytes read.
fn read_up_to(reader: &mut impl Read, buffer: &mut [u8]) -> std::io::Result<usize> {
    let mut filled = 0;
    while filled < buffer.len() {
        match reader.read(&mut buffer[filled..])? {
            0 => break,
            n => filled += n,
        }
    }
    Ok(filled)
}

/// Reads the first array in `names` that the archive contains.
fn read_first<R: Read + Seek>(
    archive: &mut NpzArchive<R>,
    names: &[&'static str],
) -> Result<Option<(&'static str, NpyArray)>, SmplError> {
    for &name in names {
        if let Some(array) = archive.read(name)? {
            return Ok(Some((name, array)));
        }
    }
    Ok(None)
}

/// Checks the shape of an array of rotations for all joints and returns its
/// data and the number of joints.
fn pose_data(name: &str, array: NpyArray) -> Result<(Vec<f64>, usize), SmplError> {
    const EXPECTED: &str = "expected [frames, joints * 3] or [frames, joints, 3]";
    let values_per_frame = match *array.shape() {
        [frames, values] if frames > 0 => values,
        [values] => values,
        [frames, joints, 3] if frames > 0 => joints * 3,
        _ => return Err(bad_shape(name, &array, EXPECTED)),
    };
    if values_per_frame == 0 || values_per_frame % 3 != 0 {
        return Err(bad_shape(name, &array, EXPECTED));
    }
    Ok((array.into_data(), values_per_frame / 3))
}

/// Joins a separate root rotation array and body rotation array into one.
fn join_root_and_body(
    root_name: &str,
    root: &NpyArray,
    body_name: &str,
    body: &NpyArray,
) -> Result<(Vec<f64>, usize), SmplError> {
    let ([root_frames, 3] | [root_frames, 1, 3]) = *root.shape() else {
        return Err(bad_shape(root_name, root, "expected [frames, 3]"));
    };
    let (body_frames, body_values) = match *body.shape() {
        [frames, values] if values % 3 == 0 => (frames, values),
        [frames, joints, 3] => (frames, joints * 3),
        _ => {
            return Err(bad_shape(
                body_name,
                body,
                "expected [frames, joints * 3] or [frames, joints, 3]",
            ));
        }
    };
    if body_frames != root_frames {
        return Err(SmplError::FrameCountMismatch {
            name: body_name.to_owned(),
            expected: root_frames,
            actual: body_frames,
        });
    }
    let mut poses = Vec::with_capacity(root.data().len() + body.data().len());
    for (root_frame, body_frame) in root
        .data()
        .chunks_exact(3)
        .zip(body.data().chunks_exact(body_values.max(1)))
    {
        poses.extend_from_slice(root_frame);
        poses.extend_from_slice(body_frame);
    }
    Ok((poses, 1 + body_values / 3))
}

/// Checks the shape of a translation array and returns its data.
fn translation_data(name: &str, array: NpyArray, frames: usize) -> Result<Vec<f64>, SmplError> {
    match *array.shape() {
        [count, 3] if count == frames => Ok(array.into_data()),
        [count, 3] => Err(SmplError::FrameCountMismatch {
            name: name.to_owned(),
            expected: frames,
            actual: count,
        }),
        _ => Err(bad_shape(name, &array, "expected [frames, 3]")),
    }
}

/// Reads a scalar, stored either with no dimensions or as one element.
fn scalar(name: &str, array: &NpyArray) -> Result<f64, SmplError> {
    match (array.shape(), array.data()) {
        ([] | [1], [value]) => Ok(*value),
        _ => Err(bad_shape(name, array, "expected a single number")),
    }
}

fn bad_shape(name: &str, array: &NpyArray, expected: &'static str) -> SmplError {
    SmplError::BadShape {
        name: name.to_owned(),
        shape: array.shape().to_vec(),
        expected,
    }
}

/// Reports the first frame of `values` that contains a non-finite number.
fn check_finite(name: &'static str, values: &[f64], frame_len: usize) -> Result<(), SmplError> {
    match values.iter().position(|value| !value.is_finite()) {
        Some(index) => Err(SmplError::NonFinite {
            name,
            frame: index / frame_len,
        }),
        None => Ok(()),
    }
}

/// Checks that a user-supplied skeleton has the joints of `layout`.
fn check_skeleton(skeleton: &Skeleton, layout: SmplLayout) -> Result<(), SmplError> {
    let mismatch = |reason: String| SmplError::SkeletonMismatch { layout, reason };
    if skeleton.joint_count() != layout.joint_count() {
        return Err(mismatch(format!(
            "it has {} joints instead of {}",
            skeleton.joint_count(),
            layout.joint_count()
        )));
    }
    for ((joint, &expected), name) in skeleton
        .joints()
        .iter()
        .zip(layout.parents())
        .zip(layout.joint_names())
    {
        if joint.parent != expected {
            let parent_name = |parent: Option<usize>| {
                parent.map_or_else(|| "none".to_owned(), |p| layout.joint_names()[p].to_owned())
            };
            return Err(mismatch(format!(
                "joint `{}` (SMPL `{name}`) should have parent {}, but has {}",
                joint.name,
                parent_name(expected),
                parent_name(joint.parent),
            )));
        }
    }
    Ok(())
}
