//! Tests for renaming joints with `JointMap`.

use motion_bridge::glam::{DQuat, DVec3};
use motion_bridge::retarget::{JointMap, RetargetError, RigNaming};
use motion_bridge::smpl::{JOINT_NAMES, SmplLayout};
use motion_bridge::{Joint, MotionClip, Skeleton, SkeletonError};

fn clip(skeleton: Skeleton) -> MotionClip {
    let joints = skeleton.joint_count();
    let rotations = (0..2 * joints)
        .map(|index| {
            #[allow(clippy::cast_precision_loss)]
            let angle = index as f64 * 0.01;
            DQuat::from_rotation_y(angle)
        })
        .collect();
    let translations = vec![DVec3::new(0.0, 0.9, 0.0), DVec3::new(0.1, 0.9, 0.2)];
    MotionClip::new(skeleton, 24.0, translations, rotations).unwrap()
}

fn names(skeleton: &Skeleton) -> Vec<&str> {
    skeleton
        .joints()
        .iter()
        .map(|joint| joint.name.as_str())
        .collect()
}

#[test]
fn built_in_maps_rename_every_smpl_joint() {
    for naming in RigNaming::ALL {
        let map = naming.joint_map();
        assert_eq!(map.len(), 24, "{naming}");
        let sources: Vec<&str> = map.pairs().map(|(from, _)| from).collect();
        assert_eq!(sources, JOINT_NAMES, "{naming}");
        for (_, to) in map.pairs() {
            // Names must survive BVH files, which split on whitespace and
            // braces.
            assert!(
                to.chars().all(|c| c.is_ascii_alphanumeric() || c == '_'),
                "{naming}: {to}"
            );
        }
    }
}

#[test]
fn mixamo_names_follow_the_mixamo_rig() {
    let map = RigNaming::Mixamo.joint_map();
    let expected = [
        ("pelvis", "Hips"),
        ("spine1", "Spine"),
        ("spine3", "Spine2"),
        ("left_hip", "LeftUpLeg"),
        ("left_knee", "LeftLeg"),
        ("left_foot", "LeftToeBase"),
        ("right_collar", "RightShoulder"),
        ("right_shoulder", "RightArm"),
        ("right_elbow", "RightForeArm"),
        ("right_wrist", "RightHand"),
    ];
    for (from, to) in expected {
        assert_eq!(map.get(from), Some(to), "{from}");
    }
}

#[test]
fn unreal_names_follow_the_mannequin() {
    let map = RigNaming::Unreal.joint_map();
    let expected = [
        ("pelvis", "pelvis"),
        ("spine2", "spine_02"),
        ("neck", "neck_01"),
        ("left_hip", "thigh_l"),
        ("right_knee", "calf_r"),
        ("left_foot", "ball_l"),
        ("left_collar", "clavicle_l"),
        ("left_elbow", "lowerarm_l"),
        ("right_wrist", "hand_r"),
    ];
    for (from, to) in expected {
        assert_eq!(map.get(from), Some(to), "{from}");
    }
}

#[test]
fn rig_namings_display_their_cli_names() {
    assert_eq!(RigNaming::Mixamo.to_string(), "mixamo");
    assert_eq!(RigNaming::Unreal.to_string(), "unreal");
}

#[test]
fn renaming_a_clip_keeps_the_skeleton_and_motion() {
    let original = clip(SmplLayout::Body22.default_skeleton());
    let renamed = RigNaming::Mixamo
        .joint_map()
        .rename_clip(&original)
        .unwrap();

    assert_eq!(
        names(renamed.skeleton())[..4],
        ["Hips", "LeftUpLeg", "RightUpLeg", "Spine"]
    );
    for (new, old) in renamed
        .skeleton()
        .joints()
        .iter()
        .zip(original.skeleton().joints())
    {
        assert_eq!(new.parent, old.parent);
        assert_eq!(new.offset, old.offset);
    }
    assert!((renamed.fps() - original.fps()).abs() < f64::EPSILON);
    assert_eq!(renamed.root_translations(), original.root_translations());
    assert_eq!(renamed.rotations(), original.rotations());
}

#[test]
fn reports_names_that_the_skeleton_lacks() {
    let map = RigNaming::Unreal.joint_map();
    let body = SmplLayout::Body22.default_skeleton();
    assert_eq!(map.unmatched(&body), ["left_hand", "right_hand"]);
    let full = SmplLayout::Smpl24.default_skeleton();
    assert_eq!(map.unmatched(&full), Vec::<&str>::new());
}

#[test]
fn joints_outside_the_map_keep_their_names() {
    let map = JointMap::new([("pelvis", "Root"), ("head", "Skull")]).unwrap();
    let renamed = map
        .rename_skeleton(&SmplLayout::Body22.default_skeleton())
        .unwrap();
    let names = names(&renamed);
    assert_eq!(names[0], "Root");
    assert_eq!(names[15], "Skull");
    assert_eq!(names[1], "left_hip");
}

#[test]
fn refuses_a_map_for_other_names() {
    let skeleton = Skeleton::new(vec![
        Joint::new("Hips", None, DVec3::ZERO),
        Joint::new("Spine", Some(0), DVec3::Y),
    ])
    .unwrap();
    let error = RigNaming::Mixamo
        .joint_map()
        .rename_skeleton(&skeleton)
        .unwrap_err();
    assert_eq!(error, RetargetError::NoMatch);
    assert_eq!(
        error.to_string(),
        "none of the skeleton's joint names are in the joint map"
    );
}

#[test]
fn refuses_a_new_name_that_another_joint_has() {
    let map = JointMap::new([("pelvis", "head")]).unwrap();
    let error = map
        .rename_skeleton(&SmplLayout::Body22.default_skeleton())
        .unwrap_err();
    assert!(
        matches!(&error, RetargetError::Skeleton(SkeletonError::DuplicateName { name, .. }) if name == "head"),
        "{error:?}"
    );
}

#[test]
fn checks_the_names_in_a_map() {
    assert_eq!(JointMap::new([("", "a")]), Err(RetargetError::EmptyName));
    assert_eq!(JointMap::new([("a", "")]), Err(RetargetError::EmptyName));

    let error = JointMap::new([("a", "x"), ("a", "y")]).unwrap_err();
    assert_eq!(error, RetargetError::DuplicateName { name: "a".into() });
    assert_eq!(error.to_string(), "joint `a` is renamed twice");

    let error = JointMap::new([("a", "x"), ("b", "x")]).unwrap_err();
    assert_eq!(
        error.to_string(),
        "joints `a` and `b` are both renamed to `x`"
    );

    let empty = JointMap::new(Vec::<(String, String)>::new()).unwrap();
    assert!(empty.is_empty());
    assert_eq!(
        empty.rename_skeleton(&SmplLayout::Body22.default_skeleton()),
        Err(RetargetError::NoMatch)
    );
}

#[test]
fn reads_maps_from_json_in_order() {
    let map = JointMap::from_json(
        r#"{ "joints": { "spine1": "Spine", "pelvis": "Hips", "left_hip": "LeftUpLeg" } }"#,
    )
    .unwrap();
    let pairs: Vec<(&str, &str)> = map.pairs().collect();
    assert_eq!(
        pairs,
        [
            ("spine1", "Spine"),
            ("pelvis", "Hips"),
            ("left_hip", "LeftUpLeg")
        ]
    );
}

#[test]
fn json_round_trips() {
    for naming in RigNaming::ALL {
        let map = naming.joint_map();
        let json = map.to_json();
        assert!(
            json.starts_with("{\n  \"joints\": {\n    \"pelvis\": "),
            "{json}"
        );
        assert_eq!(JointMap::from_json(&json), Ok(map));
    }
    let tricky = JointMap::new([("a \"quoted\" name", "back\\slash")]).unwrap();
    assert_eq!(JointMap::from_json(&tricky.to_json()), Ok(tricky));
}

#[test]
fn reports_invalid_json() {
    let cases = [
        "",
        "{",
        "[]",
        r#"{"joints": []}"#,
        r#"{"joints": {"a": 1}}"#,
        r#"{"joints": {"a": "b"}, "extra": true}"#,
        r#"{"names": {"a": "b"}}"#,
    ];
    for json in cases {
        let error = JointMap::from_json(json).unwrap_err();
        assert!(
            matches!(error, RetargetError::Parse(_)),
            "{json}: {error:?}"
        );
        assert!(
            error.to_string().starts_with("invalid joint map JSON: "),
            "{error}"
        );
    }
    // Duplicate keys are reported rather than silently dropped.
    let error = JointMap::from_json(r#"{"joints": {"a": "x", "a": "y"}}"#).unwrap_err();
    assert_eq!(error, RetargetError::DuplicateName { name: "a".into() });
}
