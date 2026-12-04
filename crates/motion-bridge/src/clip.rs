//! Animation of a skeleton: root translation and local joint rotations per
//! frame.

use glam::{DQuat, DVec3};
use thiserror::Error;

use crate::Skeleton;

/// How far the length of an input quaternion may be from 1 before
/// [`MotionClip::new`] rejects it. Quaternions within this tolerance are
/// normalized.
const UNIT_TOLERANCE: f64 = 1e-3;

/// An animation of a [`Skeleton`] sampled at a fixed frame rate.
///
/// For every frame, a clip stores the translation of the root joint and the
/// local rotation of every joint, relative to its parent, as a unit
/// quaternion. In the rest pose all rotations are the identity.
///
/// The root's position at a frame is its rest offset plus that frame's root
/// translation. Coordinates are right-handed and Y-up, in meters.
///
/// A clip is always valid:
///
/// - the frame rate is positive and finite;
/// - there is at least one frame;
/// - every translation is finite;
/// - every rotation is a unit quaternion;
/// - the rotations of each joint have continuous signs: the first frame has
///   `w >= 0` and each later quaternion is in the same hemisphere as the one
///   before it (their dot product is non-negative), so that interpolating
///   between frames takes the short way.
///
/// # Example
///
/// ```
/// use motion_bridge::glam::{DQuat, DVec3};
/// use motion_bridge::{Joint, MotionClip, Skeleton};
///
/// let skeleton = Skeleton::new(vec![
///     Joint::new("hips", None, DVec3::ZERO),
///     Joint::new("spine", Some(0), DVec3::new(0.0, 0.5, 0.0)),
/// ])?;
///
/// // Two frames: the rest pose, then the spine bent 90° about X.
/// let bend = DQuat::from_rotation_x(std::f64::consts::FRAC_PI_2);
/// let clip = MotionClip::new(
///     skeleton,
///     30.0,
///     vec![DVec3::ZERO, DVec3::ZERO],
///     vec![DQuat::IDENTITY, DQuat::IDENTITY, bend, DQuat::IDENTITY],
/// )?;
///
/// assert_eq!(clip.frame_count(), 2);
/// let spine = clip.joint_positions(1)[1];
/// assert!(spine.abs_diff_eq(DVec3::new(0.0, 0.0, 0.5), 1e-12));
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Debug, Clone, PartialEq)]
pub struct MotionClip {
    skeleton: Skeleton,
    fps: f64,
    root_translations: Vec<DVec3>,
    rotations: Vec<DQuat>,
}

impl MotionClip {
    /// Creates a clip after checking its data.
    ///
    /// The number of frames is the length of `root_translations`.
    /// `rotations` holds the local rotation of every joint for every frame,
    /// frame by frame: the rotation of joint `j` at frame `f` is
    /// `rotations[f * joint_count + j]`.
    ///
    /// Quaternions whose length is within 0.001 of 1 are normalized, and
    /// their signs are made continuous as described on [`MotionClip`].
    ///
    /// # Errors
    ///
    /// Returns a [`ClipError`] if the frame rate is not positive and finite,
    /// if there are no frames, if the number of rotations does not match, or
    /// if a translation or rotation is invalid.
    pub fn new(
        skeleton: Skeleton,
        fps: f64,
        root_translations: Vec<DVec3>,
        mut rotations: Vec<DQuat>,
    ) -> Result<Self, ClipError> {
        if !(fps.is_finite() && fps > 0.0) {
            return Err(ClipError::InvalidFps { fps });
        }
        let frames = root_translations.len();
        if frames == 0 {
            return Err(ClipError::NoFrames);
        }
        let joints = skeleton.joint_count();
        let expected = frames * joints;
        if rotations.len() != expected {
            return Err(ClipError::RotationCountMismatch {
                frames,
                joints,
                expected,
                actual: rotations.len(),
            });
        }
        if let Some(frame) = root_translations.iter().position(|t| !t.is_finite()) {
            return Err(ClipError::NonFiniteTranslation { frame });
        }

        for (index, q) in rotations.iter_mut().enumerate() {
            let length = q.length();
            if !(length.is_finite() && (length - 1.0).abs() <= UNIT_TOLERANCE) {
                let joint = index % joints;
                return Err(ClipError::InvalidRotation {
                    frame: index / joints,
                    joint,
                    name: skeleton.joints()[joint].name.clone(),
                    length,
                });
            }
            *q /= length;
        }
        make_signs_continuous(&mut rotations, joints);

        Ok(Self {
            skeleton,
            fps,
            root_translations,
            rotations,
        })
    }

    /// Returns the skeleton that this clip animates.
    #[must_use]
    pub fn skeleton(&self) -> &Skeleton {
        &self.skeleton
    }

    /// Returns the frame rate in frames per second.
    #[must_use]
    pub fn fps(&self) -> f64 {
        self.fps
    }

    /// Returns the number of frames, which is always at least one.
    #[must_use]
    pub fn frame_count(&self) -> usize {
        self.root_translations.len()
    }

    /// Returns the time of `frame` in seconds, counting from zero.
    #[must_use]
    pub fn frame_time(&self, frame: usize) -> f64 {
        // Frame counts stay far below 2^52, where the conversion is exact.
        #[allow(clippy::cast_precision_loss)]
        let frame = frame as f64;
        frame / self.fps
    }

    /// Returns the root translation of every frame, in meters.
    #[must_use]
    pub fn root_translations(&self) -> &[DVec3] {
        &self.root_translations
    }

    /// Returns all rotations, frame by frame. See [`MotionClip::new`] for the
    /// layout.
    #[must_use]
    pub fn rotations(&self) -> &[DQuat] {
        &self.rotations
    }

    /// Returns the local rotations of all joints at `frame`.
    ///
    /// # Panics
    ///
    /// Panics if `frame` is not less than [`MotionClip::frame_count`].
    #[must_use]
    pub fn frame_rotations(&self, frame: usize) -> &[DQuat] {
        let joints = self.skeleton.joint_count();
        &self.rotations[frame * joints..(frame + 1) * joints]
    }

    /// Returns the world position of every joint at `frame`, in meters.
    ///
    /// # Panics
    ///
    /// Panics if `frame` is not less than [`MotionClip::frame_count`].
    #[must_use]
    pub fn joint_positions(&self, frame: usize) -> Vec<DVec3> {
        let local_rotations = self.frame_rotations(frame);
        let joints = self.skeleton.joints();
        let mut positions: Vec<DVec3> = Vec::with_capacity(joints.len());
        let mut rotations: Vec<DQuat> = Vec::with_capacity(joints.len());
        for (joint, &local) in joints.iter().zip(local_rotations) {
            match joint.parent {
                None => {
                    positions.push(joint.offset + self.root_translations[frame]);
                    rotations.push(local);
                }
                Some(parent) => {
                    positions.push(positions[parent] + rotations[parent] * joint.offset);
                    rotations.push(rotations[parent] * local);
                }
            }
        }
        positions
    }
}

/// The axis that points up in a coordinate system.
///
/// The canonical form is Y-up. Readers use this to convert data recorded
/// with another up axis, and writers to export to one.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum UpAxis {
    /// +Y points up, as in SMPL, HumanML3D, BVH and glTF.
    #[default]
    Y,
    /// +Z points up, as in AMASS and many motion capture systems.
    Z,
}

impl UpAxis {
    /// Returns the rotation that maps coordinates with this up axis to the
    /// canonical Y-up coordinates.
    ///
    /// For [`UpAxis::Z`] this is a quarter turn about X that takes +Z to +Y
    /// and +Y to -Z, so that both systems stay right-handed.
    ///
    /// # Example
    ///
    /// ```
    /// use motion_bridge::UpAxis;
    /// use motion_bridge::glam::DVec3;
    ///
    /// let up = UpAxis::Z.to_y_up() * DVec3::Z;
    /// assert!(up.abs_diff_eq(DVec3::Y, 1e-12));
    /// ```
    #[must_use]
    pub fn to_y_up(self) -> DQuat {
        match self {
            Self::Y => DQuat::IDENTITY,
            Self::Z => DQuat::from_rotation_x(-std::f64::consts::FRAC_PI_2),
        }
    }
}

/// Puts the first frame's quaternions in the `w >= 0` hemisphere and flips
/// each later quaternion into the hemisphere of the previous frame's.
fn make_signs_continuous(rotations: &mut [DQuat], joints: usize) {
    for q in &mut rotations[..joints] {
        if q.w < 0.0 {
            *q = -*q;
        }
    }
    for index in joints..rotations.len() {
        if rotations[index - joints].dot(rotations[index]) < 0.0 {
            rotations[index] = -rotations[index];
        }
    }
}

/// The ways in which clip data can be invalid.
#[derive(Debug, Clone, PartialEq, Error)]
#[non_exhaustive]
pub enum ClipError {
    /// The frame rate is zero, negative, NaN or infinite.
    #[error("the frame rate must be a positive, finite number of frames per second, got {fps}")]
    InvalidFps {
        /// The rejected frame rate.
        fps: f64,
    },
    /// The clip has no frames.
    #[error("a motion clip needs at least one frame")]
    NoFrames,
    /// The number of rotations is not the number of frames times the number
    /// of joints.
    #[error(
        "expected {expected} rotations ({frames} frames of {joints} joints each), got {actual}"
    )]
    RotationCountMismatch {
        /// Number of frames, given by the number of root translations.
        frames: usize,
        /// Number of joints in the skeleton.
        joints: usize,
        /// Expected number of rotations.
        expected: usize,
        /// Actual number of rotations.
        actual: usize,
    },
    /// A root translation contains NaN or an infinity.
    #[error("the root translation at frame {frame} is not finite")]
    NonFiniteTranslation {
        /// Index of the frame.
        frame: usize,
    },
    /// A rotation is not finite or is too far from unit length.
    #[error(
        "the rotation of joint `{name}` at frame {frame} is not a unit quaternion (length {length})"
    )]
    InvalidRotation {
        /// Index of the frame.
        frame: usize,
        /// Index of the joint.
        joint: usize,
        /// Name of the joint.
        name: String,
        /// Length of the quaternion.
        length: f64,
    },
}
