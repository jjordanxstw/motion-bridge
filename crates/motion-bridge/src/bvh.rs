//! Writing motion clips as BVH (Biovision Hierarchy) files.
//!
//! A BVH file has two sections. `HIERARCHY` describes the skeleton: each
//! joint's offset from its parent and its channels. `MOTION` lists the
//! channel values of every frame, one line per frame.
//!
//! The writer produces:
//!
//! - six channels for the root (position, then rotation) and three rotation
//!   channels for every other joint, with the rotation channels in the
//!   chosen [`EulerOrder`];
//! - a root `OFFSET` of zero, with the root's full position in its position
//!   channels. Tools disagree on whether root positions are relative to the
//!   root offset or absolute; with a zero offset, both readings agree;
//! - an `End Site` for every joint without children, continuing the joint's
//!   bone by half its length;
//! - rotations in degrees that change continuously from frame to frame, so
//!   that no angle jumps by 360° (angles may leave the range ±180°);
//! - lengths in the chosen [`LengthUnit`], Y-up, and `\n` line endings.
//!
//! Output is deterministic: the same clip and options always give the same
//! bytes.
//!
//! # Example
//!
//! ```
//! use motion_bridge::bvh::{self, BvhOptions};
//! use motion_bridge::glam::{DQuat, DVec3};
//! use motion_bridge::{Joint, MotionClip, Skeleton};
//!
//! let skeleton = Skeleton::new(vec![
//!     Joint::new("hips", None, DVec3::ZERO),
//!     Joint::new("spine", Some(0), DVec3::new(0.0, 0.5, 0.0)),
//! ])?;
//! let clip = MotionClip::new(skeleton, 30.0, vec![DVec3::ZERO], vec![DQuat::IDENTITY; 2])?;
//!
//! let text = bvh::to_string(&clip, &BvhOptions::default())?;
//! assert!(text.starts_with("HIERARCHY\nROOT hips\n"));
//! assert!(text.contains("CHANNELS 6 Xposition Yposition Zposition Zrotation Xrotation Yrotation"));
//! assert!(text.contains("Frame Time: 0.03333333333333333\n"));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::fmt::{self, Write as _};
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

use glam::DVec3;
use thiserror::Error;

use crate::rotation::{self, EulerOrder};
use crate::{MotionClip, Skeleton};

/// The unit of length used in a BVH file.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum LengthUnit {
    /// Meters, the unit of the canonical form and of SMPL.
    Meters,
    /// Centimeters, the most common unit in BVH files and the default.
    #[default]
    Centimeters,
    /// Millimeters.
    Millimeters,
}

impl LengthUnit {
    /// Returns the number of these units in one meter.
    #[must_use]
    pub const fn per_meter(self) -> f64 {
        match self {
            Self::Meters => 1.0,
            Self::Centimeters => 100.0,
            Self::Millimeters => 1000.0,
        }
    }
}

impl fmt::Display for LengthUnit {
    /// Formats the unit's symbol: `m`, `cm` or `mm`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Meters => "m",
            Self::Centimeters => "cm",
            Self::Millimeters => "mm",
        })
    }
}

/// Options for writing BVH.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct BvhOptions {
    /// The order of the rotation channels. Defaults to [`EulerOrder::Zxy`].
    pub rotation_order: EulerOrder,
    /// The unit of offsets and positions. Defaults to
    /// [`LengthUnit::Centimeters`].
    pub unit: LengthUnit,
    /// Digits after the decimal point for offsets, positions and angles.
    /// Defaults to 6.
    pub precision: usize,
}

impl Default for BvhOptions {
    fn default() -> Self {
        Self {
            rotation_order: EulerOrder::default(),
            unit: LengthUnit::default(),
            precision: 6,
        }
    }
}

/// Writes `clip` as BVH to `writer`.
///
/// The writer receives one `write_all` call per line, so buffering is not
/// required.
///
/// # Errors
///
/// Returns [`BvhError::InvalidJointName`] if a joint name cannot appear in
/// a BVH file, or [`BvhError::Io`] if writing fails.
pub fn write<W: Write>(
    clip: &MotionClip,
    mut writer: W,
    options: &BvhOptions,
) -> Result<(), BvhError> {
    let skeleton = clip.skeleton();
    check_names(skeleton)?;
    let order = write_hierarchy(skeleton, &mut writer, options)?;
    write_motion(clip, &order, &mut writer, options)?;
    writer.flush()?;
    Ok(())
}

/// Returns `clip` as BVH text.
///
/// # Errors
///
/// Returns [`BvhError::InvalidJointName`] if a joint name cannot appear in
/// a BVH file.
pub fn to_string(clip: &MotionClip, options: &BvhOptions) -> Result<String, BvhError> {
    let mut bytes = Vec::new();
    write(clip, &mut bytes, options)?;
    // The writer only produces UTF-8 (ASCII keywords, numbers and joint
    // names taken from Rust strings), so nothing is replaced here.
    Ok(String::from_utf8_lossy(&bytes).into_owned())
}

/// Writes `clip` as a BVH file at `path`, replacing any existing file.
///
/// # Errors
///
/// Returns [`BvhError::InvalidJointName`] if a joint name cannot appear in
/// a BVH file, or [`BvhError::Io`] if the file cannot be written.
pub fn write_file(
    clip: &MotionClip,
    path: impl AsRef<Path>,
    options: &BvhOptions,
) -> Result<(), BvhError> {
    let skeleton = clip.skeleton();
    // Check names before creating the file, so that nothing is left behind.
    check_names(skeleton)?;
    let file = File::create(path)?;
    write(clip, BufWriter::new(file), options)
}

/// The ways in which writing BVH can fail.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum BvhError {
    /// Writing failed.
    #[error(transparent)]
    Io(#[from] std::io::Error),
    /// A joint name contains whitespace, a control character or a brace,
    /// which BVH readers would split or misread.
    #[error(
        "joint name `{name}` cannot be used in BVH: names must not contain whitespace, \
         control characters or braces"
    )]
    InvalidJointName {
        /// The rejected name.
        name: String,
    },
}

fn check_names(skeleton: &Skeleton) -> Result<(), BvhError> {
    let invalid = |c: char| c.is_whitespace() || c.is_control() || c == '{' || c == '}';
    match skeleton
        .joints()
        .iter()
        .find(|joint| joint.name.contains(invalid))
    {
        Some(joint) => Err(BvhError::InvalidJointName {
            name: joint.name.clone(),
        }),
        None => Ok(()),
    }
}

/// Writes the `HIERARCHY` section and returns the joints in the order their
/// channels appear, which is depth first.
fn write_hierarchy<W: Write>(
    skeleton: &Skeleton,
    writer: &mut W,
    options: &BvhOptions,
) -> Result<Vec<usize>, BvhError> {
    enum Step {
        Open(usize),
        Close(usize),
    }

    let joints = skeleton.joints();
    let mut children: Vec<Vec<usize>> = vec![Vec::new(); joints.len()];
    for (index, joint) in joints.iter().enumerate() {
        if let Some(parent) = joint.parent {
            children[parent].push(index);
        }
    }
    let rotation_channels = options
        .rotation_order
        .axes()
        .map(|axis| format!("{}rotation", axis.letter()))
        .join(" ");
    let scale = options.unit.per_meter();
    let precision = options.precision;

    writer.write_all(b"HIERARCHY\n")?;
    let mut order = Vec::with_capacity(joints.len());
    let mut steps = vec![Step::Open(0)];
    let mut depth = 0;
    let mut line = String::new();
    while let Some(step) = steps.pop() {
        line.clear();
        match step {
            Step::Open(index) => {
                order.push(index);
                let joint = &joints[index];
                let indent = "  ".repeat(depth);
                let (keyword, offset, channels) = match joint.parent {
                    None => (
                        "ROOT",
                        [0.0; 3],
                        format!("6 Xposition Yposition Zposition {rotation_channels}"),
                    ),
                    Some(_) => (
                        "JOINT",
                        (joint.offset * scale).to_array(),
                        format!("3 {rotation_channels}"),
                    ),
                };
                let _ = writeln!(line, "{indent}{keyword} {}", joint.name);
                let _ = writeln!(line, "{indent}{{");
                let _ = write!(line, "{indent}  OFFSET");
                push_numbers(&mut line, &offset, precision);
                let _ = writeln!(line, "\n{indent}  CHANNELS {channels}");
                steps.push(Step::Close(index));
                steps.extend(children[index].iter().rev().map(|&child| Step::Open(child)));
                depth += 1;
            }
            Step::Close(index) => {
                depth -= 1;
                let indent = "  ".repeat(depth);
                if children[index].is_empty() {
                    let joint = &joints[index];
                    let tip = if joint.parent.is_some() {
                        joint.offset * 0.5 * scale
                    } else {
                        DVec3::ZERO
                    };
                    let _ = writeln!(line, "{indent}  End Site");
                    let _ = writeln!(line, "{indent}  {{");
                    let _ = write!(line, "{indent}    OFFSET");
                    push_numbers(&mut line, &tip.to_array(), precision);
                    let _ = writeln!(line, "\n{indent}  }}");
                }
                let _ = writeln!(line, "{indent}}}");
            }
        }
        writer.write_all(line.as_bytes())?;
    }
    Ok(order)
}

/// Writes the `MOTION` section, with joints in `order`.
fn write_motion<W: Write>(
    clip: &MotionClip,
    order: &[usize],
    writer: &mut W,
    options: &BvhOptions,
) -> Result<(), BvhError> {
    let scale = options.unit.per_meter();
    let precision = options.precision;
    let root_offset = clip.skeleton().joints()[0].offset;

    let mut line = String::new();
    let _ = writeln!(
        line,
        "MOTION\nFrames: {}\nFrame Time: {}",
        clip.frame_count(),
        1.0 / clip.fps()
    );
    writer.write_all(line.as_bytes())?;

    let mut previous: Vec<Option<[f64; 3]>> = vec![None; order.len()];
    for frame in 0..clip.frame_count() {
        line.clear();
        let position = (root_offset + clip.root_translations()[frame]) * scale;
        push_numbers(&mut line, &position.to_array(), precision);
        let rotations = clip.frame_rotations(frame);
        for (slot, &joint) in order.iter().enumerate() {
            let q = rotations[joint];
            let angles = match previous[slot] {
                Some(reference) => {
                    rotation::quat_to_euler_near(q, options.rotation_order, reference)
                }
                None => rotation::quat_to_euler(q, options.rotation_order),
            };
            previous[slot] = Some(angles);
            push_numbers(&mut line, &angles.map(f64::to_degrees), precision);
        }
        // Drop the space before the first value.
        line.remove(0);
        line.push('\n');
        writer.write_all(line.as_bytes())?;
    }
    Ok(())
}

/// Appends each value with a leading space and `precision` decimals,
/// writing negative zero as zero.
fn push_numbers(line: &mut String, values: &[f64], precision: usize) {
    for value in values {
        line.push(' ');
        let start = line.len();
        let _ = write!(line, "{value:.precision$}");
        let digits = &line[start..];
        if digits.starts_with('-') && digits[1..].bytes().all(|b| b == b'0' || b == b'.') {
            line.remove(start);
        }
    }
}
