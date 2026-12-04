//! Renaming joints to the naming conventions of common rigs.
//!
//! Retargeting tools, such as Blender add-ons, Unity's humanoid avatars and
//! Unreal Engine's IK Retargeter, match the bones of two skeletons by name
//! before they transfer an animation. Clips read from SMPL data use SMPL
//! joint names (`pelvis`, `left_hip`, ...), which those tools rarely
//! recognize. A [`JointMap`] renames the joints of a clip so that they
//! follow a rig's naming, without changing the skeleton or the motion.
//!
//! Two maps from SMPL names are built in ([`RigNaming`]): Mixamo and the
//! Unreal Engine mannequin. Other maps can be read from JSON:
//!
//! ```json
//! {
//!   "joints": {
//!     "pelvis": "Hips",
//!     "left_hip": "LeftUpLeg"
//!   }
//! }
//! ```
//!
//! # Example
//!
//! ```
//! use motion_bridge::glam::{DQuat, DVec3};
//! use motion_bridge::retarget::RigNaming;
//! use motion_bridge::smpl::SmplLayout;
//! use motion_bridge::MotionClip;
//!
//! let skeleton = SmplLayout::Body22.default_skeleton();
//! let clip = MotionClip::new(skeleton, 30.0, vec![DVec3::ZERO], vec![DQuat::IDENTITY; 22])?;
//!
//! let renamed = RigNaming::Mixamo.joint_map().rename_clip(&clip)?;
//! assert_eq!(renamed.skeleton().joints()[0].name, "Hips");
//! assert_eq!(renamed.rotations(), clip.rotations());
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::fmt::{self, Write as _};

use serde::Deserialize;
use serde::de::{Deserializer, MapAccess, Visitor};
use thiserror::Error;

use crate::{Joint, MotionClip, Skeleton, SkeletonError};

/// SMPL joint names and their Mixamo names, in SMPL order.
const MIXAMO: [(&str, &str); 24] = [
    ("pelvis", "Hips"),
    ("left_hip", "LeftUpLeg"),
    ("right_hip", "RightUpLeg"),
    ("spine1", "Spine"),
    ("left_knee", "LeftLeg"),
    ("right_knee", "RightLeg"),
    ("spine2", "Spine1"),
    ("left_ankle", "LeftFoot"),
    ("right_ankle", "RightFoot"),
    ("spine3", "Spine2"),
    ("left_foot", "LeftToeBase"),
    ("right_foot", "RightToeBase"),
    ("neck", "Neck"),
    ("left_collar", "LeftShoulder"),
    ("right_collar", "RightShoulder"),
    ("head", "Head"),
    ("left_shoulder", "LeftArm"),
    ("right_shoulder", "RightArm"),
    ("left_elbow", "LeftForeArm"),
    ("right_elbow", "RightForeArm"),
    ("left_wrist", "LeftHand"),
    ("right_wrist", "RightHand"),
    ("left_hand", "LeftHandMiddle1"),
    ("right_hand", "RightHandMiddle1"),
];

/// SMPL joint names and their Unreal Engine mannequin names, in SMPL order.
const UNREAL: [(&str, &str); 24] = [
    ("pelvis", "pelvis"),
    ("left_hip", "thigh_l"),
    ("right_hip", "thigh_r"),
    ("spine1", "spine_01"),
    ("left_knee", "calf_l"),
    ("right_knee", "calf_r"),
    ("spine2", "spine_02"),
    ("left_ankle", "foot_l"),
    ("right_ankle", "foot_r"),
    ("spine3", "spine_03"),
    ("left_foot", "ball_l"),
    ("right_foot", "ball_r"),
    ("neck", "neck_01"),
    ("left_collar", "clavicle_l"),
    ("right_collar", "clavicle_r"),
    ("head", "head"),
    ("left_shoulder", "upperarm_l"),
    ("right_shoulder", "upperarm_r"),
    ("left_elbow", "lowerarm_l"),
    ("right_elbow", "lowerarm_r"),
    ("left_wrist", "hand_l"),
    ("right_wrist", "hand_r"),
    ("left_hand", "middle_01_l"),
    ("right_hand", "middle_01_r"),
];

/// A built-in naming convention for the SMPL joints.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RigNaming {
    /// The names of characters rigged by Adobe Mixamo, such as `Hips`,
    /// `LeftUpLeg` and `RightForeArm`, without the `mixamorig:` prefix
    /// that Mixamo's own files add.
    Mixamo,
    /// The names of the Unreal Engine 4 mannequin, such as `pelvis`,
    /// `thigh_l` and `lowerarm_r`.
    Unreal,
}

impl RigNaming {
    /// All built-in naming conventions.
    pub const ALL: [Self; 2] = [Self::Mixamo, Self::Unreal];

    /// Returns the map from SMPL joint names to this naming convention.
    ///
    /// It covers all 24 SMPL joints, so it also renames the 22 joints of
    /// the body layout.
    #[must_use]
    #[allow(
        clippy::missing_panics_doc,
        reason = "the built-in tables have unique, non-empty names, which the tests check"
    )]
    pub fn joint_map(self) -> JointMap {
        let table = match self {
            Self::Mixamo => &MIXAMO,
            Self::Unreal => &UNREAL,
        };
        JointMap::new(table.iter().copied()).expect("the built-in joint maps are valid")
    }
}

impl fmt::Display for RigNaming {
    /// Formats the naming convention as `mixamo` or `unreal`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Mixamo => "mixamo",
            Self::Unreal => "unreal",
        })
    }
}

/// A map from joint names to new joint names.
///
/// Every name in a map is non-empty, no name is renamed twice, and no two
/// names get the same new name. Joints that the map does not mention keep
/// their names.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct JointMap {
    pairs: Vec<(String, String)>,
}

impl JointMap {
    /// Creates a map from `(name, new name)` pairs.
    ///
    /// # Errors
    ///
    /// Returns a [`RetargetError`] if a name is empty, if a name appears
    /// twice, or if two names get the same new name.
    ///
    /// # Example
    ///
    /// ```
    /// use motion_bridge::retarget::JointMap;
    ///
    /// let map = JointMap::new([("pelvis", "Root"), ("head", "Head")])?;
    /// assert_eq!(map.get("pelvis"), Some("Root"));
    /// assert_eq!(map.get("neck"), None);
    /// # Ok::<(), motion_bridge::retarget::RetargetError>(())
    /// ```
    pub fn new<I, S, T>(pairs: I) -> Result<Self, RetargetError>
    where
        I: IntoIterator<Item = (S, T)>,
        S: Into<String>,
        T: Into<String>,
    {
        let mut checked: Vec<(String, String)> = Vec::new();
        for (from, to) in pairs {
            let (from, to) = (from.into(), to.into());
            if from.is_empty() || to.is_empty() {
                return Err(RetargetError::EmptyName);
            }
            if checked.iter().any(|(other, _)| *other == from) {
                return Err(RetargetError::DuplicateName { name: from });
            }
            if let Some((other, _)) = checked.iter().find(|(_, other)| *other == to) {
                return Err(RetargetError::DuplicateNewName {
                    new_name: to,
                    first: other.clone(),
                    second: from,
                });
            }
            checked.push((from, to));
        }
        Ok(Self { pairs: checked })
    }

    /// Parses a map from JSON: an object named `joints` that maps joint
    /// names to new names, as shown in the [module documentation](self).
    ///
    /// # Errors
    ///
    /// Returns a [`RetargetError`] if the text is not valid JSON in this
    /// shape, or if the names break the rules of [`JointMap::new`]. Unknown
    /// fields are rejected to catch typos.
    pub fn from_json(json: &str) -> Result<Self, RetargetError> {
        let file: JointMapFile =
            serde_json::from_str(json).map_err(|error| RetargetError::Parse(error.to_string()))?;
        Self::new(file.joints.0)
    }

    /// Serializes the map to JSON in the format read by
    /// [`JointMap::from_json`], one pair per line, in the map's order.
    #[must_use]
    pub fn to_json(&self) -> String {
        let mut json = String::from("{\n  \"joints\": {\n");
        for (index, (from, to)) in self.pairs.iter().enumerate() {
            let separator = if index + 1 < self.pairs.len() {
                ","
            } else {
                ""
            };
            // Writing to a String cannot fail.
            let _ = writeln!(
                json,
                "    {}: {}{separator}",
                json_string(from),
                json_string(to)
            );
        }
        json.push_str("  }\n}\n");
        json
    }

    /// Returns the new name for `name`, if the map renames it.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<&str> {
        self.pairs
            .iter()
            .find(|(from, _)| from == name)
            .map(|(_, to)| to.as_str())
    }

    /// Returns the `(name, new name)` pairs, in the order they were given.
    pub fn pairs(&self) -> impl Iterator<Item = (&str, &str)> {
        self.pairs
            .iter()
            .map(|(from, to)| (from.as_str(), to.as_str()))
    }

    /// Returns the number of pairs.
    #[must_use]
    pub fn len(&self) -> usize {
        self.pairs.len()
    }

    /// Returns `true` if the map has no pairs.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.pairs.is_empty()
    }

    /// Returns the names in the map that no joint of `skeleton` has.
    #[must_use]
    pub fn unmatched(&self, skeleton: &Skeleton) -> Vec<&str> {
        self.pairs
            .iter()
            .filter(|(from, _)| skeleton.index_of(from).is_none())
            .map(|(from, _)| from.as_str())
            .collect()
    }

    /// Returns a copy of `skeleton` with its joints renamed.
    ///
    /// # Errors
    ///
    /// Returns [`RetargetError::NoMatch`] if the map renames none of the
    /// joints, which usually means that it was made for other names, or
    /// [`RetargetError::Skeleton`] if a new name is already taken by a joint
    /// that keeps its name.
    pub fn rename_skeleton(&self, skeleton: &Skeleton) -> Result<Skeleton, RetargetError> {
        if self.unmatched(skeleton).len() == self.pairs.len() {
            return Err(RetargetError::NoMatch);
        }
        let joints = skeleton
            .joints()
            .iter()
            .map(|joint| {
                let name = self.get(&joint.name).unwrap_or(&joint.name);
                Joint::new(name, joint.parent, joint.offset)
            })
            .collect();
        Ok(Skeleton::new(joints)?)
    }

    /// Returns a copy of `clip` with the joints of its skeleton renamed. The
    /// offsets and the motion stay the same.
    ///
    /// # Errors
    ///
    /// See [`JointMap::rename_skeleton`].
    #[allow(
        clippy::missing_panics_doc,
        reason = "the clip's data was already checked, and renaming keeps it valid"
    )]
    pub fn rename_clip(&self, clip: &MotionClip) -> Result<MotionClip, RetargetError> {
        let skeleton = self.rename_skeleton(clip.skeleton())?;
        Ok(MotionClip::new(
            skeleton,
            clip.fps(),
            clip.root_translations().to_vec(),
            clip.rotations().to_vec(),
        )
        .expect("a renamed copy of a valid clip is valid"))
    }
}

/// The ways in which building or applying a [`JointMap`] can fail.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
#[non_exhaustive]
pub enum RetargetError {
    /// The text is not valid JSON, or does not have the expected fields.
    #[error("invalid joint map JSON: {0}")]
    Parse(String),
    /// A name in the map is empty.
    #[error("joint names in a joint map must not be empty")]
    EmptyName,
    /// A name appears twice in the map.
    #[error("joint `{name}` is renamed twice")]
    DuplicateName {
        /// The repeated name.
        name: String,
    },
    /// Two names get the same new name.
    #[error("joints `{first}` and `{second}` are both renamed to `{new_name}`")]
    DuplicateNewName {
        /// The shared new name.
        new_name: String,
        /// The first name renamed to it.
        first: String,
        /// The second name renamed to it.
        second: String,
    },
    /// The map renames none of the skeleton's joints.
    #[error("none of the skeleton's joint names are in the joint map")]
    NoMatch,
    /// The renamed joints do not form a valid skeleton.
    #[error(transparent)]
    Skeleton(#[from] SkeletonError),
}

/// The JSON document read by [`JointMap::from_json`].
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct JointMapFile {
    joints: Pairs,
}

/// The pairs of a JSON object, in document order, with duplicate keys kept
/// so that [`JointMap::new`] can report them.
struct Pairs(Vec<(String, String)>);

impl<'de> Deserialize<'de> for Pairs {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct PairsVisitor;

        impl<'de> Visitor<'de> for PairsVisitor {
            type Value = Pairs;

            fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
                formatter.write_str("an object that maps joint names to new names")
            }

            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Pairs, A::Error> {
                let mut pairs = Vec::with_capacity(map.size_hint().unwrap_or(0));
                while let Some(pair) = map.next_entry::<String, String>()? {
                    pairs.push(pair);
                }
                Ok(Pairs(pairs))
            }
        }

        deserializer.deserialize_map(PairsVisitor)
    }
}

fn json_string(value: &str) -> String {
    serde_json::Value::from(value).to_string()
}
