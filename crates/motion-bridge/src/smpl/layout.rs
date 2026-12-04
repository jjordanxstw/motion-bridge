//! SMPL joint names, the kinematic tree and the default skeleton.

use std::fmt;

use glam::DVec3;

use crate::ik::Hinge;
use crate::{Joint, Skeleton};

/// Names of the 24 SMPL joints, in SMPL order.
pub const JOINT_NAMES: [&str; 24] = [
    "pelvis",
    "left_hip",
    "right_hip",
    "spine1",
    "left_knee",
    "right_knee",
    "spine2",
    "left_ankle",
    "right_ankle",
    "spine3",
    "left_foot",
    "right_foot",
    "neck",
    "left_collar",
    "right_collar",
    "head",
    "left_shoulder",
    "right_shoulder",
    "left_elbow",
    "right_elbow",
    "left_wrist",
    "right_wrist",
    "left_hand",
    "right_hand",
];

/// Parent of each SMPL joint, in SMPL order. The pelvis is the root.
pub const PARENTS: [Option<usize>; 24] = [
    None,
    Some(0),
    Some(0),
    Some(0),
    Some(1),
    Some(2),
    Some(3),
    Some(4),
    Some(5),
    Some(6),
    Some(7),
    Some(8),
    Some(9),
    Some(9),
    Some(9),
    Some(12),
    Some(13),
    Some(14),
    Some(16),
    Some(17),
    Some(18),
    Some(19),
    Some(20),
    Some(21),
];

/// Rest offsets of the default skeleton, in SMPL order, in meters.
///
/// These numbers are hand-authored round values for an adult of about
/// 1.7 m in a T-pose, facing +Z with Y up and the body's left side towards
/// +X, which is how SMPL is oriented. They are **not** derived from the SMPL
/// model. The pelvis offset is zero, so the root follows the SMPL
/// translation exactly.
const DEFAULT_OFFSETS: [[f64; 3]; 24] = [
    [0.0, 0.0, 0.0],      // pelvis
    [0.09, -0.08, 0.0],   // left_hip
    [-0.09, -0.08, 0.0],  // right_hip
    [0.0, 0.10, -0.01],   // spine1
    [0.0, -0.40, 0.0],    // left_knee
    [0.0, -0.40, 0.0],    // right_knee
    [0.0, 0.13, 0.01],    // spine2
    [0.0, -0.42, -0.03],  // left_ankle
    [0.0, -0.42, -0.03],  // right_ankle
    [0.0, 0.05, 0.02],    // spine3
    [0.0, -0.05, 0.13],   // left_foot
    [0.0, -0.05, 0.13],   // right_foot
    [0.0, 0.22, -0.03],   // neck
    [0.07, 0.14, -0.01],  // left_collar
    [-0.07, 0.14, -0.01], // right_collar
    [0.0, 0.09, 0.05],    // head
    [0.12, 0.04, -0.01],  // left_shoulder
    [-0.12, 0.04, -0.01], // right_shoulder
    [0.26, 0.0, 0.0],     // left_elbow
    [-0.26, 0.0, 0.0],    // right_elbow
    [0.25, 0.0, 0.0],     // left_wrist
    [-0.25, 0.0, 0.0],    // right_wrist
    [0.08, 0.0, 0.0],     // left_hand
    [-0.08, 0.0, 0.0],    // right_hand
];

/// A set of SMPL joints.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SmplLayout {
    /// All 24 joints of the SMPL body model.
    Smpl24,
    /// The first 22 SMPL joints: the body without the two hand joints.
    ///
    /// SMPL-H and SMPL-X use the same 22 body joints before their hand and
    /// face joints, and HumanML3D-style text-to-motion models use exactly
    /// these 22 joints.
    Body22,
}

impl SmplLayout {
    /// Returns the number of joints in this layout.
    #[must_use]
    pub const fn joint_count(self) -> usize {
        match self {
            Self::Smpl24 => 24,
            Self::Body22 => 22,
        }
    }

    /// Returns the layout with exactly `count` joints, if there is one.
    #[must_use]
    pub const fn from_joint_count(count: usize) -> Option<Self> {
        match count {
            24 => Some(Self::Smpl24),
            22 => Some(Self::Body22),
            _ => None,
        }
    }

    /// Returns the joint names, in SMPL order.
    #[must_use]
    pub fn joint_names(self) -> &'static [&'static str] {
        &JOINT_NAMES[..self.joint_count()]
    }

    /// Returns the parent of each joint, in SMPL order.
    #[must_use]
    pub fn parents(self) -> &'static [Option<usize>] {
        &PARENTS[..self.joint_count()]
    }

    /// Returns an approximate humanoid skeleton for this layout.
    ///
    /// The offsets are hand-authored round numbers for an adult of about
    /// 1.7 m, facing +Z in a T-pose, in meters. They are **not** derived
    /// from the SMPL model, so limb proportions only roughly match a real
    /// SMPL body, and the pelvis rest offset is zero: the root follows the
    /// SMPL translation exactly instead of sitting at a shape-dependent
    /// offset from it. Supply your own skeleton when proportions matter.
    ///
    /// # Example
    ///
    /// ```
    /// use motion_bridge::smpl::SmplLayout;
    ///
    /// let skeleton = SmplLayout::Body22.default_skeleton();
    /// assert_eq!(skeleton.joint_count(), 22);
    /// assert_eq!(skeleton.joints()[0].name, "pelvis");
    /// ```
    #[must_use]
    #[allow(
        clippy::missing_panics_doc,
        reason = "the built-in tables form a valid tree, which the tests check"
    )]
    pub fn default_skeleton(self) -> Skeleton {
        let joints = self
            .joint_names()
            .iter()
            .zip(self.parents())
            .zip(&DEFAULT_OFFSETS)
            .map(|((name, parent), offset)| Joint::new(*name, *parent, DVec3::from_array(*offset)))
            .collect();
        Skeleton::new(joints).expect("the default SMPL skeleton is valid")
    }

    /// Returns the knees and elbows as hinges for
    /// [`ik::solve`](crate::ik::solve).
    ///
    /// The axes are given for the T-pose of the default skeleton, facing +Z:
    /// knees bend about X, the left-right axis, and elbows about Y, the
    /// vertical axis, since the arms point sideways with the palms down.
    /// They also suit any skeleton whose upper legs point down and whose
    /// upper arms point sideways in the rest pose.
    ///
    /// # Example
    ///
    /// ```
    /// use motion_bridge::glam::DVec3;
    /// use motion_bridge::smpl::{JOINT_NAMES, SmplLayout};
    ///
    /// let hinges = SmplLayout::Body22.hinges();
    /// assert_eq!(JOINT_NAMES[hinges[0].joint], "left_knee");
    /// assert_eq!(hinges[0].axis, DVec3::X);
    /// ```
    #[must_use]
    pub fn hinges(self) -> Vec<Hinge> {
        // Both layouts share these joints; see JOINT_NAMES.
        vec![
            Hinge::new(4, DVec3::X),  // left_knee
            Hinge::new(5, DVec3::X),  // right_knee
            Hinge::new(18, DVec3::Y), // left_elbow
            Hinge::new(19, DVec3::Y), // right_elbow
        ]
    }

    /// Explains why `skeleton` does not have the joints of this layout, or
    /// returns `None` if it does: the same number of joints, with the same
    /// parents. Names may differ.
    pub(crate) fn skeleton_mismatch(self, skeleton: &Skeleton) -> Option<String> {
        if skeleton.joint_count() != self.joint_count() {
            return Some(format!(
                "it has {} joints instead of {}",
                skeleton.joint_count(),
                self.joint_count()
            ));
        }
        let parent_name = |parent: Option<usize>| {
            parent.map_or_else(|| "none".to_owned(), |p| self.joint_names()[p].to_owned())
        };
        skeleton
            .joints()
            .iter()
            .zip(self.parents())
            .zip(self.joint_names())
            .find(|((joint, expected), _)| joint.parent != **expected)
            .map(|((joint, &expected), name)| {
                format!(
                    "joint `{}` (SMPL `{name}`) should have parent {}, but has {}",
                    joint.name,
                    parent_name(expected),
                    parent_name(joint.parent),
                )
            })
    }
}

impl fmt::Display for SmplLayout {
    /// Formats the layout as `smpl24` or `body22`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Smpl24 => "smpl24",
            Self::Body22 => "body22",
        })
    }
}
