//! Tests for `Skeleton` construction, validation and queries.

use motion_bridge::glam::DVec3;
use motion_bridge::{Joint, Skeleton, SkeletonError};

/// A small humanoid-like tree:
///
/// ```text
/// hips ─┬─ spine ── head
///       ├─ left_leg
///       └─ right_leg
/// ```
fn sample_joints() -> Vec<Joint> {
    vec![
        Joint::new("hips", None, DVec3::new(0.0, 1.0, 0.0)),
        Joint::new("spine", Some(0), DVec3::new(0.0, 0.2, 0.0)),
        Joint::new("left_leg", Some(0), DVec3::new(0.1, -0.1, 0.0)),
        Joint::new("head", Some(1), DVec3::new(0.0, 0.4, 0.05)),
        Joint::new("right_leg", Some(0), DVec3::new(-0.1, -0.1, 0.0)),
    ]
}

#[test]
fn accepts_a_valid_tree() {
    let skeleton = Skeleton::new(sample_joints()).unwrap();
    assert_eq!(skeleton.joint_count(), 5);
    assert_eq!(skeleton.joints()[3].name, "head");
    assert_eq!(skeleton.clone().into_joints(), sample_joints());
}

#[test]
fn accepts_a_single_root_joint() {
    let skeleton = Skeleton::new(vec![Joint::new("root", None, DVec3::ZERO)]).unwrap();
    assert_eq!(skeleton.joint_count(), 1);
    assert_eq!(skeleton.children(0).count(), 0);
}

#[test]
fn finds_joints_by_name() {
    let skeleton = Skeleton::new(sample_joints()).unwrap();
    assert_eq!(skeleton.index_of("hips"), Some(0));
    assert_eq!(skeleton.index_of("right_leg"), Some(4));
    assert_eq!(skeleton.index_of("Hips"), None);
    assert_eq!(skeleton.index_of(""), None);
}

#[test]
fn lists_children_in_index_order() {
    let skeleton = Skeleton::new(sample_joints()).unwrap();
    assert_eq!(skeleton.children(0).collect::<Vec<_>>(), [1, 2, 4]);
    assert_eq!(skeleton.children(1).collect::<Vec<_>>(), [3]);
    assert_eq!(skeleton.children(3).count(), 0);
    assert_eq!(skeleton.children(99).count(), 0);
}

#[test]
fn rest_positions_accumulate_offsets_from_the_root() {
    let skeleton = Skeleton::new(sample_joints()).unwrap();
    let positions = skeleton.rest_positions();
    assert_eq!(positions[0], DVec3::new(0.0, 1.0, 0.0));
    assert!(positions[3].abs_diff_eq(DVec3::new(0.0, 1.6, 0.05), 1e-12));
    assert!(positions[4].abs_diff_eq(DVec3::new(-0.1, 0.9, 0.0), 1e-12));
}

#[test]
fn rejects_an_empty_skeleton() {
    assert_eq!(Skeleton::new(Vec::new()), Err(SkeletonError::Empty));
}

#[test]
fn rejects_a_first_joint_with_a_parent() {
    let mut joints = sample_joints();
    joints[0].parent = Some(0);
    assert_eq!(
        Skeleton::new(joints),
        Err(SkeletonError::RootHasParent {
            name: "hips".into()
        })
    );
}

#[test]
fn rejects_a_second_root() {
    let mut joints = sample_joints();
    joints[2].parent = None;
    assert_eq!(
        Skeleton::new(joints),
        Err(SkeletonError::ExtraRoot {
            index: 2,
            name: "left_leg".into()
        })
    );
}

#[test]
fn rejects_parents_that_do_not_come_first() {
    for parent in [3, 4, 10] {
        let mut joints = sample_joints();
        joints[3].parent = Some(parent);
        assert_eq!(
            Skeleton::new(joints),
            Err(SkeletonError::ParentNotBefore {
                index: 3,
                name: "head".into(),
                parent
            }),
            "parent {parent}"
        );
    }
}

#[test]
fn rejects_empty_names() {
    let mut joints = sample_joints();
    joints[1].name.clear();
    assert_eq!(
        Skeleton::new(joints),
        Err(SkeletonError::EmptyName { index: 1 })
    );
}

#[test]
fn rejects_duplicate_names() {
    let mut joints = sample_joints();
    joints[4].name = "left_leg".into();
    assert_eq!(
        Skeleton::new(joints),
        Err(SkeletonError::DuplicateName {
            name: "left_leg".into(),
            first: 2,
            second: 4
        })
    );
}

#[test]
fn rejects_non_finite_offsets() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut joints = sample_joints();
        joints[1].offset.y = bad;
        assert_eq!(
            Skeleton::new(joints),
            Err(SkeletonError::NonFiniteOffset {
                index: 1,
                name: "spine".into()
            })
        );
    }
}

#[test]
fn error_messages_name_the_offending_joint() {
    let mut joints = sample_joints();
    joints[3].parent = Some(4);
    let message = Skeleton::new(joints).unwrap_err().to_string();
    assert_eq!(
        message,
        "joint 3 (`head`) has parent 4, but a parent must come before its children"
    );
}
