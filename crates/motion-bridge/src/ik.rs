//! Inverse kinematics: recovering joint rotations from joint positions.
//!
//! Some text-to-motion models, and datasets such as HumanML3D, describe a
//! motion by the world position of every joint in every frame. BVH and glTF
//! need joint rotations instead. This module turns positions into a
//! [`MotionClip`] in two steps:
//!
//! 1. [`fit_skeleton`] builds a rest pose from a template skeleton and the
//!    data: bones point the way they do in the template, for example the
//!    T-pose of the default SMPL skeleton, and have the lengths measured in
//!    the data.
//! 2. [`solve`] finds, frame by frame, the rotations that place the joints
//!    of that skeleton at the given positions.
//!
//! [`position_error`] then measures how closely the clip reproduces the
//! positions. When the data comes from a rigid skeleton, the error is zero
//! up to rounding.
//!
//! # How rotations are found
//!
//! Positions fix the direction of every bone, but not how far a bone is
//! turned about its own length, its *twist*. Joints are solved from the root
//! outwards:
//!
//! - a joint with **two or more children**, such as the pelvis, is fully
//!   determined by the directions to its children. Its rotation is the best
//!   fit found by
//!   [`rotation::align_vectors`](crate::rotation::align_vectors);
//! - a joint with **one child** gets the smallest rotation, relative to its
//!   parent, that points its bone at the child (the *swing*), plus a twist
//!   about the bone chosen by the [`TwistMode`];
//! - a joint with **no children**, such as the head or a wrist at the end of
//!   a chain, keeps the orientation of its parent.
//!
//! With [`TwistMode::Natural`], the default:
//!
//! - **hinges** ([`Hinge`]), such as knees and elbows, bend about a single
//!   axis. The twist of the bone above a hinge, the thigh or the upper arm,
//!   is chosen so that the hinge bends about its axis, and the hinge itself
//!   gets no twist. While the limb is almost straight that twist cannot be
//!   measured, so the twist of the previous frame is kept;
//! - in a **chain** of one-child joints that ends at a joint with several
//!   children, such as the spine between the pelvis and the chest, the twist
//!   of the end joint is shared evenly by the joints of the chain.
//!
//! With [`TwistMode::Minimal`], no joint with one child is twisted relative
//! to its parent.
//!
//! Twist that leaves no trace in the positions cannot be recovered: for
//! example turning the head about the neck, turning the forearm about its
//! length, or the twist of a foot or hand at the end of a chain.
//!
//! # Where bones aim
//!
//! A rigid skeleton cannot follow data whose bone lengths change from frame
//! to frame, as they do in the output of most text-to-motion models. With
//! [`BoneAim::Reach`], the default, each bone aims from where its joint
//! landed at the position of the joint below it, so every joint lands as
//! close to its position as its bone length allows and errors do not add up
//! along a limb. With [`BoneAim::Direction`], each bone takes the direction
//! it has in the data instead: the pose keeps its shape on a skeleton with
//! other proportions, but errors in bone length add up towards the hands
//! and feet. On data from a rigid skeleton with the same bone lengths, both
//! give the same rotations.
//!
//! # Example
//!
//! ```
//! use motion_bridge::glam::{DQuat, DVec3};
//! use motion_bridge::ik::{self, IkOptions};
//! use motion_bridge::{Joint, MotionClip, Skeleton};
//!
//! let skeleton = Skeleton::new(vec![
//!     Joint::new("hip", None, DVec3::ZERO),
//!     Joint::new("knee", Some(0), DVec3::new(0.0, -0.4, 0.0)),
//!     Joint::new("ankle", Some(1), DVec3::new(0.0, -0.4, 0.0)),
//! ])?;
//!
//! // One frame with the leg swung forward by 90°.
//! let positions = [
//!     DVec3::new(0.0, 1.0, 0.0),
//!     DVec3::new(0.0, 1.0, 0.4),
//!     DVec3::new(0.0, 1.0, 0.8),
//! ];
//! let clip = ik::solve(&skeleton, &positions, 30.0, &IkOptions::default())?;
//!
//! let error = ik::position_error(&clip, &positions)?;
//! assert!(error.max < 1e-12);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::f64::consts::{FRAC_PI_2, PI};

use glam::{DQuat, DVec3};
use thiserror::Error;

use crate::rotation::{align_vectors, swing_twist};
use crate::{ClipError, Joint, MotionClip, Skeleton, SkeletonError};

/// Bones and vectors shorter than this, in meters, have no usable
/// direction.
const MIN_LENGTH: f64 = 1e-9;

/// Below this sine of the angle between a hinge's two bones, the limb counts
/// as straight and the twist above the hinge is not updated (5°).
const BEND_MIN: f64 = 0.087_155_742_747_658_17;

/// From this sine of the angle between a hinge's two bones, the twist above
/// the hinge follows the hinge fully (15°). In between, it moves part of the
/// way from the previous frame's twist.
const BEND_FULL: f64 = 0.258_819_045_102_520_74;

/// A joint that bends about a single axis, such as a knee or an elbow.
///
/// With [`TwistMode::Natural`], [`solve`] twists the bone above the hinge so
/// that the hinge bends about its axis, and does not twist the hinge
/// itself. This needs the hinge's parent to have only this child, and the
/// hinge to have exactly one child.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hinge {
    /// Index of the hinge joint in the skeleton.
    pub joint: usize,
    /// The axis the joint bends about, in the rest pose. Only its direction
    /// across the bone matters: the part along the bone from the parent to
    /// the hinge is ignored, and so is its sign.
    pub axis: DVec3,
}

impl Hinge {
    /// Creates a hinge.
    #[must_use]
    pub const fn new(joint: usize, axis: DVec3) -> Self {
        Self { joint, axis }
    }
}

/// How [`solve`] chooses the twist of joints that have one child.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum TwistMode {
    /// Twist the bones above hinges so that the hinges bend about their
    /// axes, and share the twist of a chain's end along the chain.
    #[default]
    Natural,
    /// Never twist a joint with one child relative to its parent.
    Minimal,
}

/// Where [`solve`] aims each bone from; see the
/// [module documentation](self#where-bones-aim).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum BoneAim {
    /// Aim each bone from where its joint landed at the position of the
    /// joint below it, so that every joint lands as close to its position
    /// as its bone length allows.
    #[default]
    Reach,
    /// Give each bone the direction it has in the data, between the
    /// positions of its two joints, whatever the bone lengths.
    Direction,
}

/// Options for [`solve`].
#[derive(Debug, Clone, Default, PartialEq)]
#[non_exhaustive]
pub struct IkOptions {
    /// How to choose the twist of joints with one child.
    pub twist: TwistMode,
    /// Joints that bend about a single axis. Used by
    /// [`TwistMode::Natural`]; for SMPL skeletons see
    /// [`SmplLayout::hinges`](crate::smpl::SmplLayout::hinges).
    pub hinges: Vec<Hinge>,
    /// Where bones aim from.
    pub aim: BoneAim,
}

/// How far the joints of a clip are from target positions; see
/// [`position_error`].
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct PositionError {
    /// Mean distance over all joints and frames, in meters.
    pub mean: f64,
    /// Largest distance, in meters.
    pub max: f64,
    /// Frame of the largest distance.
    pub max_frame: usize,
    /// Joint of the largest distance.
    pub max_joint: usize,
}

/// Builds a rest skeleton for `positions` from a template.
///
/// `positions` holds the world position of every joint of `template` in
/// every frame, frame by frame: the position of joint `j` at frame `f` is
/// `positions[f * joint_count + j]`.
///
/// The result has the template's joint names, parents and root offset. The
/// other offsets keep the template's rest pose but take their lengths from
/// the data:
///
/// - the bone to an only child points along the template's offset and has
///   the mean length of that bone over all frames;
/// - the bones to the children of a joint with several children keep the
///   shape they have in the data. In every frame they are turned to best
///   match the template's offsets, and the turned vectors are averaged over
///   all frames.
///
/// If the data comes from a rigid skeleton with the same tree, [`solve`]
/// with the result reproduces the positions exactly, up to rounding.
///
/// # Errors
///
/// Returns an [`IkError`] if the number of positions is not a positive
/// multiple of the number of joints, if a position is not finite, or if a
/// template offset other than the root's is zero, which leaves its bone
/// without a rest direction.
pub fn fit_skeleton(template: &Skeleton, positions: &[DVec3]) -> Result<Skeleton, IkError> {
    let joints = template.joint_count();
    let frames = check_positions(template, positions)?;
    if let Some((index, joint)) = template
        .joints()
        .iter()
        .enumerate()
        .skip(1)
        .find(|(_, joint)| joint.offset.length() < MIN_LENGTH)
    {
        return Err(IkError::ZeroOffset {
            joint: index,
            name: joint.name.clone(),
        });
    }
    // Frame counts stay far below 2^52, where the conversion is exact.
    #[allow(clippy::cast_precision_loss)]
    let frames = frames as f64;

    let mut offsets: Vec<DVec3> = template.joints().iter().map(|joint| joint.offset).collect();
    for (joint, children) in children_of(template).iter().enumerate() {
        match children.as_slice() {
            [] => {}
            [child] => {
                let total: f64 = positions
                    .chunks_exact(joints)
                    .map(|frame| (frame[*child] - frame[joint]).length())
                    .sum();
                offsets[*child] = offsets[*child].normalize() * (total / frames);
            }
            _ => {
                let mut sums = vec![DVec3::ZERO; children.len()];
                let mut pairs = Vec::with_capacity(children.len());
                for frame in positions.chunks_exact(joints) {
                    pairs.clear();
                    pairs.extend(
                        children
                            .iter()
                            .map(|&child| (offsets[child], frame[child] - frame[joint])),
                    );
                    let undo = align_vectors(&pairs).conjugate();
                    for (sum, (_, observed)) in sums.iter_mut().zip(&pairs) {
                        *sum += undo * *observed;
                    }
                }
                for (&child, sum) in children.iter().zip(sums) {
                    offsets[child] = sum / frames;
                }
            }
        }
    }

    let fitted = template
        .joints()
        .iter()
        .zip(offsets)
        .map(|(joint, offset)| Joint::new(joint.name.clone(), joint.parent, offset))
        .collect();
    Ok(Skeleton::new(fitted)?)
}

/// Finds the joint rotations that place the joints of `skeleton` at
/// `positions`.
///
/// `positions` holds the world position of every joint in every frame, laid
/// out as for [`fit_skeleton`]. The clip's root translation places the root
/// at its position in every frame. Every other joint lands on its position
/// when the bone lengths of `skeleton` match the data. Otherwise, with
/// [`BoneAim::Reach`] each joint lands as close to its position as its bone
/// length allows, and with [`BoneAim::Direction`] the bones point the way
/// they do in the data.
///
/// See the [module documentation](self) for how rotations are chosen.
///
/// # Errors
///
/// Returns an [`IkError`] if the number of positions is not a positive
/// multiple of the number of joints, if a position is not finite, if a
/// hinge is invalid, or if the frame rate is not positive and finite.
pub fn solve(
    skeleton: &Skeleton,
    positions: &[DVec3],
    fps: f64,
    options: &IkOptions,
) -> Result<MotionClip, IkError> {
    let joints = skeleton.joint_count();
    let frames = check_positions(skeleton, positions)?;
    let plan = Plan::new(skeleton, options)?;
    let offsets: Vec<DVec3> = skeleton.joints().iter().map(|joint| joint.offset).collect();

    let mut held_twists = vec![0.0; joints];
    let mut world = vec![DQuat::IDENTITY; joints];
    // Where each joint lands, from the rotations found so far.
    let mut placed = vec![DVec3::ZERO; joints];
    let mut pairs = Vec::new();
    let mut translations = Vec::with_capacity(frames);
    let mut rotations = Vec::with_capacity(frames * joints);
    for frame in positions.chunks_exact(joints) {
        for (joint, rule) in plan.rules.iter().enumerate() {
            let parent = plan.parents[joint].map_or(DQuat::IDENTITY, |parent| world[parent]);
            // Parents come before their children, and the twists that
            // `spread_twist` adds later turn bones about their own length,
            // which moves no joint.
            placed[joint] = plan.parents[joint]
                .map_or(frame[joint], |up| placed[up] + world[up] * offsets[joint]);
            // Where this joint's bones start from.
            let origin = match options.aim {
                BoneAim::Reach => placed[joint],
                BoneAim::Direction => frame[joint],
            };
            world[joint] = match *rule {
                Rule::Leaf => parent,
                Rule::Fit => {
                    pairs.clear();
                    pairs.extend(
                        plan.children[joint]
                            .iter()
                            .map(|&child| (offsets[child], frame[child] - origin)),
                    );
                    align_vectors(&pairs)
                }
                Rule::Swing { child, twist } => {
                    let bone = frame[child] - origin;
                    if bone.length() < MIN_LENGTH {
                        parent
                    } else {
                        let axis = plan.directions[child];
                        let minimal =
                            DQuat::from_rotation_arc(parent * axis, bone.normalize()) * parent;
                        let angle = match twist {
                            Twist::None => 0.0,
                            Twist::Hinge { hinge, end, target } => {
                                // Twisting about the bone does not move the
                                // hinge, so the swing alone places it.
                                let hinge_origin = match options.aim {
                                    BoneAim::Reach => origin + minimal * offsets[hinge],
                                    BoneAim::Direction => frame[hinge],
                                };
                                let lower = frame[end] - hinge_origin;
                                let angle =
                                    hinge_twist(minimal, axis, target, lower, held_twists[joint]);
                                held_twists[joint] = angle;
                                angle
                            }
                        };
                        minimal * DQuat::from_axis_angle(axis, angle)
                    }
                }
            };
        }
        for chain in &plan.chains {
            spread_twist(chain, &plan, &mut world);
        }

        translations.push(frame[0] - offsets[0]);
        rotations.extend(world.iter().zip(&plan.parents).map(|(&rotation, parent)| {
            parent.map_or(rotation, |parent| world[parent].conjugate() * rotation)
        }));
    }
    Ok(MotionClip::new(
        skeleton.clone(),
        fps,
        translations,
        rotations,
    )?)
}

/// Measures how far the joints of `clip` are from `positions`.
///
/// `positions` must hold one position per joint and frame of the clip, laid
/// out as for [`fit_skeleton`].
///
/// # Errors
///
/// Returns [`IkError::PositionCountMismatch`] if the number of positions
/// does not match the clip.
pub fn position_error(clip: &MotionClip, positions: &[DVec3]) -> Result<PositionError, IkError> {
    let joints = clip.skeleton().joint_count();
    let expected = clip.frame_count() * joints;
    if positions.len() != expected {
        return Err(IkError::PositionCountMismatch {
            expected,
            actual: positions.len(),
        });
    }
    let mut error = PositionError {
        mean: 0.0,
        max: 0.0,
        max_frame: 0,
        max_joint: 0,
    };
    let mut total = 0.0;
    for (frame, targets) in positions.chunks_exact(joints).enumerate() {
        for (joint, (actual, target)) in clip.joint_positions(frame).iter().zip(targets).enumerate()
        {
            let distance = actual.distance(*target);
            total += distance;
            if distance > error.max {
                error.max = distance;
                error.max_frame = frame;
                error.max_joint = joint;
            }
        }
    }
    // Position counts stay far below 2^52, where the conversion is exact.
    #[allow(clippy::cast_precision_loss)]
    let count = expected as f64;
    error.mean = total / count;
    Ok(error)
}

/// The ways in which recovering rotations from positions can fail.
#[derive(Debug, Clone, PartialEq, Error)]
#[non_exhaustive]
pub enum IkError {
    /// The number of positions is not a positive multiple of the number of
    /// joints.
    #[error(
        "expected a positive multiple of {joints} positions (one per joint and frame), got {actual}"
    )]
    PositionCount {
        /// Number of joints in the skeleton.
        joints: usize,
        /// Number of positions given.
        actual: usize,
    },
    /// The number of positions does not match the clip.
    #[error("expected {expected} positions (one per joint and frame of the clip), got {actual}")]
    PositionCountMismatch {
        /// Number of joints times number of frames of the clip.
        expected: usize,
        /// Number of positions given.
        actual: usize,
    },
    /// A position contains NaN or an infinity.
    #[error("the position of joint `{name}` at frame {frame} is not finite")]
    NonFinitePosition {
        /// Index of the frame.
        frame: usize,
        /// Index of the joint.
        joint: usize,
        /// Name of the joint.
        name: String,
    },
    /// A template offset is zero, so its bone has no rest direction.
    #[error("joint `{name}` has a zero offset in the template, so its bone has no rest direction")]
    ZeroOffset {
        /// Index of the joint.
        joint: usize,
        /// Name of the joint.
        name: String,
    },
    /// A hinge names a joint that is not in the skeleton.
    #[error("a hinge names joint {joint}, but the skeleton has {joints} joints")]
    HingeOutOfRange {
        /// The joint index of the hinge.
        joint: usize,
        /// Number of joints in the skeleton.
        joints: usize,
    },
    /// A hinge axis is zero or not finite.
    #[error("the hinge axis of joint `{name}` must be a finite, non-zero vector")]
    InvalidHingeAxis {
        /// Index of the joint.
        joint: usize,
        /// Name of the joint.
        name: String,
    },
    /// The fitted offsets do not form a valid skeleton.
    #[error(transparent)]
    Skeleton(#[from] SkeletonError),
    /// The rotations do not form a valid clip, for example because the
    /// frame rate is invalid.
    #[error(transparent)]
    Clip(#[from] ClipError),
}

/// Checks the length and values of `positions` and returns the number of
/// frames.
fn check_positions(skeleton: &Skeleton, positions: &[DVec3]) -> Result<usize, IkError> {
    let joints = skeleton.joint_count();
    if positions.is_empty() || positions.len() % joints != 0 {
        return Err(IkError::PositionCount {
            joints,
            actual: positions.len(),
        });
    }
    if let Some(index) = positions.iter().position(|p| !p.is_finite()) {
        let joint = index % joints;
        return Err(IkError::NonFinitePosition {
            frame: index / joints,
            joint,
            name: skeleton.joints()[joint].name.clone(),
        });
    }
    Ok(positions.len() / joints)
}

/// Returns the children of every joint.
fn children_of(skeleton: &Skeleton) -> Vec<Vec<usize>> {
    let mut children = vec![Vec::new(); skeleton.joint_count()];
    for (index, joint) in skeleton.joints().iter().enumerate() {
        if let Some(parent) = joint.parent {
            children[parent].push(index);
        }
    }
    children
}

/// How [`solve`] finds the world rotation of one joint.
#[derive(Debug, Clone, Copy)]
enum Rule {
    /// No child with a bone: keep the parent's orientation.
    Leaf,
    /// Several children: fit the rotation to their directions.
    Fit,
    /// One child: point the bone at it, then twist.
    Swing { child: usize, twist: Twist },
}

/// How [`Rule::Swing`] twists a bone.
#[derive(Debug, Clone, Copy)]
enum Twist {
    /// No twist relative to the parent.
    None,
    /// Twist so that the child `hinge` bends about its axis, judging by the
    /// direction from `hinge` to its child `end`. `target` is the direction,
    /// across the bone in the rest pose, in which the lower bone must lie.
    Hinge {
        hinge: usize,
        end: usize,
        target: DVec3,
    },
}

/// A chain of joints with one child each, ending at `end`, a joint with
/// several children, that shares its twist.
#[derive(Debug, Clone)]
struct Chain {
    /// The chain's joints, from the top down to the parent of `end`.
    joints: Vec<usize>,
    /// The joint whose twist is shared.
    end: usize,
}

/// What [`solve`] needs to know about the skeleton, worked out once.
struct Plan {
    parents: Vec<Option<usize>>,
    /// Children whose offset is long enough to have a direction.
    children: Vec<Vec<usize>>,
    /// Unit direction of each joint's offset, or zero for the root and for
    /// zero offsets.
    directions: Vec<DVec3>,
    rules: Vec<Rule>,
    chains: Vec<Chain>,
}

impl Plan {
    fn new(skeleton: &Skeleton, options: &IkOptions) -> Result<Self, IkError> {
        let joints = skeleton.joint_count();
        let parents: Vec<Option<usize>> = skeleton.joints().iter().map(|j| j.parent).collect();
        let directions: Vec<DVec3> = skeleton
            .joints()
            .iter()
            .map(|joint| match joint.parent {
                Some(_) if joint.offset.length() >= MIN_LENGTH => joint.offset.normalize(),
                _ => DVec3::ZERO,
            })
            .collect();
        let all_children = children_of(skeleton);
        let children: Vec<Vec<usize>> = all_children
            .iter()
            .map(|list| {
                list.iter()
                    .copied()
                    .filter(|&child| directions[child] != DVec3::ZERO)
                    .collect()
            })
            .collect();

        let mut hinge_axes: Vec<Option<DVec3>> = vec![None; joints];
        if options.twist == TwistMode::Natural {
            for hinge in &options.hinges {
                if hinge.joint >= joints {
                    return Err(IkError::HingeOutOfRange {
                        joint: hinge.joint,
                        joints,
                    });
                }
                if !(hinge.axis.is_finite() && hinge.axis.length() >= MIN_LENGTH) {
                    return Err(IkError::InvalidHingeAxis {
                        joint: hinge.joint,
                        name: skeleton.joints()[hinge.joint].name.clone(),
                    });
                }
                hinge_axes[hinge.joint] = Some(hinge.axis.normalize());
            }
        }

        let rules: Vec<Rule> = (0..joints)
            .map(|joint| match children[joint].as_slice() {
                [] => Rule::Leaf,
                [child] => {
                    let child = *child;
                    let twist = if hinge_axes[joint].is_some() {
                        Twist::None
                    } else {
                        hinge_twist_rule(child, hinge_axes[child], &children, &directions)
                    };
                    Rule::Swing { child, twist }
                }
                _ => Rule::Fit,
            })
            .collect();

        let mut chains = Vec::new();
        if options.twist == TwistMode::Natural {
            for end in 1..joints {
                if !matches!(rules[end], Rule::Fit) {
                    continue;
                }
                let mut chain = Vec::new();
                let mut next = parents[end];
                while let Some(joint) = next {
                    let plain = matches!(
                        rules[joint],
                        Rule::Swing {
                            twist: Twist::None,
                            ..
                        }
                    ) && hinge_axes[joint].is_none()
                        && all_children[joint].len() == 1;
                    if !plain {
                        break;
                    }
                    chain.push(joint);
                    next = parents[joint];
                }
                if !chain.is_empty() {
                    chain.reverse();
                    chains.push(Chain { joints: chain, end });
                }
            }
        }

        Ok(Self {
            parents,
            children,
            directions,
            rules,
            chains,
        })
    }
}

/// Returns the twist rule for a joint whose only child is `child`: follow
/// the hinge if `child` is a hinge with exactly one child of its own.
fn hinge_twist_rule(
    child: usize,
    axis: Option<DVec3>,
    children: &[Vec<usize>],
    directions: &[DVec3],
) -> Twist {
    let (Some(axis), [end]) = (axis, children[child].as_slice()) else {
        return Twist::None;
    };
    // The lower bone must lie across the upper bone, perpendicular to the
    // hinge axis.
    let bone = directions[child];
    let target = bone.cross(axis);
    if target.length() < 1e-6 {
        return Twist::None;
    }
    Twist::Hinge {
        hinge: child,
        end: *end,
        target: target.normalize(),
    }
}

/// Returns the twist about the upper bone `axis` (a unit vector in the rest
/// pose) that makes a hinge bend about its axis, given the joint's minimal
/// world rotation, the world vector `lower` of the bone below the hinge and
/// the twist `held` from the previous frame.
fn hinge_twist(minimal: DQuat, axis: DVec3, target: DVec3, lower: DVec3, held: f64) -> f64 {
    if lower.length() < MIN_LENGTH {
        return held;
    }
    // The lower bone in the rest-pose coordinates of the joint, without
    // twist, and its part across the upper bone.
    let lower = minimal.conjugate() * lower.normalize();
    let across = lower - lower.dot(axis) * axis;
    let bend = across.length();
    if bend < BEND_MIN {
        return held;
    }
    // Twisting by `angle` turns `target` onto the lower bone's direction.
    // The hinge axis has no sign, so `angle` and `angle ± π` both work:
    // keep the one with less twist.
    let mut angle = target.cross(across).dot(axis).atan2(target.dot(across));
    if angle > FRAC_PI_2 {
        angle -= PI;
    } else if angle < -FRAC_PI_2 {
        angle += PI;
    }
    let weight = ((bend - BEND_MIN) / (BEND_FULL - BEND_MIN)).clamp(0.0, 1.0);
    let weight = weight * weight * (3.0 - 2.0 * weight);
    held + weight * (angle - held)
}

/// Shares the twist of `chain.end` relative to its parent evenly among the
/// joints of the chain and the end joint.
fn spread_twist(chain: &Chain, plan: &Plan, world: &mut [DQuat]) {
    let Some(&last) = chain.joints.last() else {
        return;
    };
    let axis = plan.directions[chain.end];
    let local = world[last].conjugate() * world[chain.end];
    let (_, twist) = swing_twist(local, axis);
    let total = twist_angle(twist, axis);
    // Chains are a handful of joints long; the conversion is exact.
    #[allow(clippy::cast_precision_loss)]
    let parts = (chain.joints.len() + 1) as f64;
    let mut share = 0.0;
    for &joint in &chain.joints {
        share += total / parts;
        let Rule::Swing { child, .. } = plan.rules[joint] else {
            continue;
        };
        world[joint] *= DQuat::from_axis_angle(plan.directions[child], share);
    }
}

/// Returns the signed angle of `twist`, a rotation about the unit vector
/// `axis` with `w >= 0`, in `[-π, π]`.
fn twist_angle(twist: DQuat, axis: DVec3) -> f64 {
    2.0 * DVec3::new(twist.x, twist.y, twist.z)
        .dot(axis)
        .atan2(twist.w)
}
