//! Tests for the SMPL joint layouts and the default skeleton.

use motion_bridge::Skeleton;
use motion_bridge::smpl::{JOINT_NAMES, PARENTS, SmplLayout};

const LAYOUTS: [SmplLayout; 2] = [SmplLayout::Smpl24, SmplLayout::Body22];

#[test]
fn layouts_have_the_expected_joint_counts() {
    assert_eq!(SmplLayout::Smpl24.joint_count(), 24);
    assert_eq!(SmplLayout::Body22.joint_count(), 22);
    for layout in LAYOUTS {
        assert_eq!(layout.joint_names().len(), layout.joint_count());
        assert_eq!(layout.parents().len(), layout.joint_count());
    }
}

#[test]
fn layouts_are_found_by_joint_count() {
    assert_eq!(SmplLayout::from_joint_count(24), Some(SmplLayout::Smpl24));
    assert_eq!(SmplLayout::from_joint_count(22), Some(SmplLayout::Body22));
    for count in [0, 1, 21, 23, 25, 52, 55] {
        assert_eq!(SmplLayout::from_joint_count(count), None, "{count}");
    }
}

#[test]
fn body22_is_smpl24_without_the_hands() {
    assert_eq!(SmplLayout::Body22.joint_names(), &JOINT_NAMES[..22]);
    assert_eq!(SmplLayout::Body22.parents(), &PARENTS[..22]);
    assert_eq!(&JOINT_NAMES[22..], ["left_hand", "right_hand"]);

    let full = SmplLayout::Smpl24.default_skeleton().into_joints();
    let body = SmplLayout::Body22.default_skeleton().into_joints();
    assert_eq!(body.as_slice(), &full[..22]);
}

#[test]
fn kinematic_tree_follows_smpl() {
    let skeleton = SmplLayout::Smpl24.default_skeleton();
    let parent_of = |name: &str| {
        let index = skeleton.index_of(name).unwrap();
        skeleton.joints()[index]
            .parent
            .map(|parent| skeleton.joints()[parent].name.as_str())
    };
    assert_eq!(parent_of("pelvis"), None);
    assert_eq!(parent_of("left_hip"), Some("pelvis"));
    assert_eq!(parent_of("spine1"), Some("pelvis"));
    assert_eq!(parent_of("right_ankle"), Some("right_knee"));
    assert_eq!(parent_of("neck"), Some("spine3"));
    assert_eq!(parent_of("left_collar"), Some("spine3"));
    assert_eq!(parent_of("head"), Some("neck"));
    assert_eq!(parent_of("left_shoulder"), Some("left_collar"));
    assert_eq!(parent_of("right_wrist"), Some("right_elbow"));
    assert_eq!(parent_of("left_hand"), Some("left_wrist"));
}

#[test]
fn default_skeleton_uses_smpl_names_and_parents() {
    for layout in LAYOUTS {
        let skeleton = layout.default_skeleton();
        for (index, joint) in skeleton.joints().iter().enumerate() {
            assert_eq!(joint.name, layout.joint_names()[index]);
            assert_eq!(joint.parent, layout.parents()[index]);
        }
    }
}

#[test]
fn default_skeleton_root_follows_the_translation() {
    let skeleton = SmplLayout::Smpl24.default_skeleton();
    assert_eq!(skeleton.joints()[0].offset.length(), 0.0);
}

#[test]
fn default_skeleton_is_mirror_symmetric() {
    let skeleton = SmplLayout::Smpl24.default_skeleton();
    let positions = skeleton.rest_positions();
    for (index, name) in JOINT_NAMES.iter().enumerate() {
        let Some(side) = name.strip_prefix("left_") else {
            continue;
        };
        let right = skeleton.index_of(&format!("right_{side}")).unwrap();
        let (left, right) = (positions[index], positions[right]);
        assert!(left.x > 0.0, "{name} should be on the +X side");
        assert_eq!(left.x, -right.x, "{side}");
        assert_eq!((left.y, left.z), (right.y, right.z), "{side}");
    }
}

#[test]
fn default_skeleton_has_humanlike_proportions() {
    let skeleton = SmplLayout::Smpl24.default_skeleton();
    let positions = skeleton.rest_positions();
    let at = |name: &str| positions[skeleton.index_of(name).unwrap()];

    let height = at("head").y - at("left_foot").y;
    assert!((1.3..1.8).contains(&height), "head to foot: {height} m");
    // T-pose: arms stretch sideways at shoulder height.
    let wrist = at("left_wrist");
    assert!(wrist.x > 0.6 && (wrist.y - at("left_shoulder").y).abs() < 1e-12);
    // Feet point forward (+Z) from the ankles.
    assert!(at("left_foot").z > at("left_ankle").z);
}

#[test]
fn default_skeleton_round_trips_through_json() {
    for layout in LAYOUTS {
        let skeleton = layout.default_skeleton();
        assert_eq!(Skeleton::from_json(&skeleton.to_json()), Ok(skeleton));
    }
}

#[test]
fn hinges_are_the_knees_and_elbows() {
    for layout in LAYOUTS {
        let skeleton = layout.default_skeleton();
        let names: Vec<&str> = layout
            .hinges()
            .iter()
            .map(|hinge| JOINT_NAMES[hinge.joint])
            .collect();
        assert_eq!(
            names,
            ["left_knee", "right_knee", "left_elbow", "right_elbow"]
        );
        for hinge in layout.hinges() {
            // Each axis lies across the bone above the hinge and across the
            // bone below it.
            let above = skeleton.joints()[hinge.joint].offset;
            let below = skeleton.children(hinge.joint).next().unwrap();
            let below = skeleton.joints()[below].offset;
            assert!(hinge.axis.dot(above).abs() < 1e-12, "{hinge:?}");
            assert!(hinge.axis.dot(below).abs() < 1e-12, "{hinge:?}");
        }
    }
}
