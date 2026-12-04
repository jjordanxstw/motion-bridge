//! Joint hierarchies with rest-pose offsets.

use std::collections::HashMap;

use glam::DVec3;
use thiserror::Error;

/// A joint in a [`Skeleton`].
#[derive(Debug, Clone, PartialEq)]
pub struct Joint {
    /// Name of the joint, unique within its skeleton.
    pub name: String,
    /// Index of the parent joint, or `None` for the root.
    pub parent: Option<usize>,
    /// Position of the joint relative to its parent in the rest pose, in
    /// meters. For the root, this is its rest position.
    ///
    /// In the rest pose every joint has the identity rotation, so the offset
    /// is expressed along the world axes.
    pub offset: DVec3,
}

impl Joint {
    /// Creates a joint.
    #[must_use]
    pub fn new(name: impl Into<String>, parent: Option<usize>, offset: DVec3) -> Self {
        Self {
            name: name.into(),
            parent,
            offset,
        }
    }
}

/// A tree of joints, stored as an array in which every parent comes before
/// its children.
///
/// A skeleton is always valid:
///
/// - it has at least one joint;
/// - the first joint is the root, and it is the only joint without a parent;
/// - every other joint's parent has a smaller index;
/// - joint names are non-empty and unique;
/// - all offsets are finite.
///
/// # Example
///
/// ```
/// use motion_bridge::glam::DVec3;
/// use motion_bridge::{Joint, Skeleton};
///
/// let skeleton = Skeleton::new(vec![
///     Joint::new("hips", None, DVec3::ZERO),
///     Joint::new("spine", Some(0), DVec3::new(0.0, 0.1, 0.0)),
///     Joint::new("head", Some(1), DVec3::new(0.0, 0.5, 0.0)),
/// ])?;
///
/// assert_eq!(skeleton.index_of("head"), Some(2));
/// assert_eq!(skeleton.rest_positions()[2], DVec3::new(0.0, 0.6, 0.0));
/// # Ok::<(), motion_bridge::SkeletonError>(())
/// ```
#[derive(Debug, Clone, PartialEq)]
pub struct Skeleton {
    joints: Vec<Joint>,
}

impl Skeleton {
    /// Creates a skeleton after checking that the joints form a valid tree.
    ///
    /// # Errors
    ///
    /// Returns a [`SkeletonError`] that names the first joint that breaks one
    /// of the rules listed on [`Skeleton`].
    pub fn new(joints: Vec<Joint>) -> Result<Self, SkeletonError> {
        let Some(root) = joints.first() else {
            return Err(SkeletonError::Empty);
        };
        if root.parent.is_some() {
            return Err(SkeletonError::RootHasParent {
                name: root.name.clone(),
            });
        }

        let mut seen: HashMap<&str, usize> = HashMap::with_capacity(joints.len());
        for (index, joint) in joints.iter().enumerate() {
            if joint.name.is_empty() {
                return Err(SkeletonError::EmptyName { index });
            }
            if let Some(&first) = seen.get(joint.name.as_str()) {
                return Err(SkeletonError::DuplicateName {
                    name: joint.name.clone(),
                    first,
                    second: index,
                });
            }
            seen.insert(&joint.name, index);

            match joint.parent {
                None if index > 0 => {
                    return Err(SkeletonError::ExtraRoot {
                        index,
                        name: joint.name.clone(),
                    });
                }
                Some(parent) if parent >= index => {
                    return Err(SkeletonError::ParentNotBefore {
                        index,
                        name: joint.name.clone(),
                        parent,
                    });
                }
                _ => {}
            }
            if !joint.offset.is_finite() {
                return Err(SkeletonError::NonFiniteOffset {
                    index,
                    name: joint.name.clone(),
                });
            }
        }
        Ok(Self { joints })
    }

    /// Returns the joints, root first.
    #[must_use]
    pub fn joints(&self) -> &[Joint] {
        &self.joints
    }

    /// Returns the number of joints, which is always at least one.
    #[must_use]
    pub fn joint_count(&self) -> usize {
        self.joints.len()
    }

    /// Returns the index of the joint with the given name.
    #[must_use]
    pub fn index_of(&self, name: &str) -> Option<usize> {
        self.joints.iter().position(|joint| joint.name == name)
    }

    /// Returns the indices of the direct children of joint `index`, in
    /// ascending order.
    pub fn children(&self, index: usize) -> impl Iterator<Item = usize> + '_ {
        self.joints
            .iter()
            .enumerate()
            .filter(move |(_, joint)| joint.parent == Some(index))
            .map(|(child, _)| child)
    }

    /// Returns the position of every joint in the rest pose, in meters.
    #[must_use]
    pub fn rest_positions(&self) -> Vec<DVec3> {
        let mut positions: Vec<DVec3> = Vec::with_capacity(self.joints.len());
        for joint in &self.joints {
            let base = joint.parent.map_or(DVec3::ZERO, |parent| positions[parent]);
            positions.push(base + joint.offset);
        }
        positions
    }

    /// Consumes the skeleton and returns its joints.
    #[must_use]
    pub fn into_joints(self) -> Vec<Joint> {
        self.joints
    }
}

/// The ways in which a list of joints can fail to form a [`Skeleton`].
#[derive(Debug, Clone, PartialEq, Eq, Error)]
#[non_exhaustive]
pub enum SkeletonError {
    /// The skeleton has no joints.
    #[error("a skeleton needs at least one joint")]
    Empty,
    /// The first joint has a parent.
    #[error("the first joint, `{name}`, must be the root and have no parent")]
    RootHasParent {
        /// Name of the first joint.
        name: String,
    },
    /// A joint other than the first has no parent.
    #[error("joint {index} (`{name}`) has no parent, but only the first joint may be the root")]
    ExtraRoot {
        /// Index of the joint.
        index: usize,
        /// Name of the joint.
        name: String,
    },
    /// A joint's parent does not come before it.
    #[error(
        "joint {index} (`{name}`) has parent {parent}, but a parent must come before its children"
    )]
    ParentNotBefore {
        /// Index of the joint.
        index: usize,
        /// Name of the joint.
        name: String,
        /// Index of the parent.
        parent: usize,
    },
    /// A joint has an empty name.
    #[error("joint {index} has an empty name")]
    EmptyName {
        /// Index of the joint.
        index: usize,
    },
    /// Two joints have the same name.
    #[error("joints {first} and {second} are both named `{name}`")]
    DuplicateName {
        /// The repeated name.
        name: String,
        /// Index of the first joint with this name.
        first: usize,
        /// Index of the second joint with this name.
        second: usize,
    },
    /// A joint's offset contains NaN or an infinity.
    #[error("joint {index} (`{name}`) has an offset that is not finite")]
    NonFiniteOffset {
        /// Index of the joint.
        index: usize,
        /// Name of the joint.
        name: String,
    },
}
