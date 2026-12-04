//! Tests for reading and writing skeletons as JSON.

use motion_bridge::glam::DVec3;
use motion_bridge::{Joint, Skeleton, SkeletonError, SkeletonJsonError};
use proptest::prelude::*;

fn sample() -> Skeleton {
    Skeleton::new(vec![
        Joint::new("hips", None, DVec3::new(0.0, 0.95, 0.0)),
        Joint::new("spine", Some(0), DVec3::new(0.0, 0.1, -0.01)),
        Joint::new("left_leg", Some(0), DVec3::new(0.09, -0.08, 0.0)),
    ])
    .unwrap()
}

#[test]
fn writes_one_joint_per_line() {
    let expected = r#"{
  "joints": [
    { "name": "hips", "parent": null, "offset": [0.0, 0.95, 0.0] },
    { "name": "spine", "parent": "hips", "offset": [0.0, 0.1, -0.01] },
    { "name": "left_leg", "parent": "hips", "offset": [0.09, -0.08, 0.0] }
  ]
}
"#;
    assert_eq!(sample().to_json(), expected);
}

#[test]
fn reads_what_it_writes() {
    let skeleton = sample();
    assert_eq!(Skeleton::from_json(&skeleton.to_json()), Ok(skeleton));
}

#[test]
fn offsets_round_trip_without_rounding() {
    // A value that a fast but inexact float parser reads one bit off.
    let skeleton = Skeleton::new(vec![Joint::new(
        "root",
        None,
        DVec3::new(0.0, -488.046_754_176_554_77, 0.0),
    )])
    .unwrap();
    assert_eq!(Skeleton::from_json(&skeleton.to_json()), Ok(skeleton));
}

#[test]
fn root_parent_may_be_null_or_missing() {
    for root in [
        r#"{"name": "root", "parent": null, "offset": [0, 0, 0]}"#,
        r#"{"name": "root", "offset": [0, 0, 0]}"#,
    ] {
        let json = format!(r#"{{"joints": [{root}]}}"#);
        let skeleton = Skeleton::from_json(&json).unwrap();
        assert_eq!(skeleton.joints()[0].parent, None);
    }
}

#[test]
fn escapes_names_when_writing() {
    let skeleton = Skeleton::new(vec![
        Joint::new("say \"hi\"\\", None, DVec3::ZERO),
        Joint::new("été", Some(0), DVec3::X),
    ])
    .unwrap();
    let json = skeleton.to_json();
    assert!(json.contains(r#""say \"hi\"\\""#), "{json}");
    assert_eq!(Skeleton::from_json(&json), Ok(skeleton));
}

#[test]
fn reports_syntax_errors_with_a_location() {
    let error = Skeleton::from_json(r#"{"joints": [}"#).unwrap_err();
    let SkeletonJsonError::Parse(message) = &error else {
        panic!("unexpected error {error:?}");
    };
    assert!(message.contains("line 1"), "{message}");
    assert!(error.to_string().starts_with("invalid skeleton JSON: "));
}

#[test]
fn rejects_unknown_and_missing_fields() {
    let cases = [
        (
            r#"{"joints": [{"name": "a", "ofset": [0, 0, 0]}]}"#,
            "ofset",
        ),
        (r#"{"joints": [{"name": "a"}]}"#, "offset"),
        (
            r#"{"joints": [{"name": "a", "offset": [0, 0]}]}"#,
            "length 2",
        ),
        (r#"{"bones": []}"#, "bones"),
    ];
    for (json, needle) in cases {
        match Skeleton::from_json(json) {
            Err(SkeletonJsonError::Parse(message)) => {
                assert!(message.contains(needle), "{json}: {message}");
            }
            other => panic!("{json}: unexpected result {other:?}"),
        }
    }
}

#[test]
fn rejects_unknown_parents() {
    let json = r#"{"joints": [
        {"name": "root", "offset": [0, 0, 0]},
        {"name": "child", "parent": "nobody", "offset": [0, 1, 0]}
    ]}"#;
    let error = Skeleton::from_json(json).unwrap_err();
    assert_eq!(
        error,
        SkeletonJsonError::UnknownParent {
            index: 1,
            name: "child".into(),
            parent: "nobody".into()
        }
    );
    assert_eq!(
        error.to_string(),
        "joint 1 (`child`) has unknown parent `nobody`"
    );
}

#[test]
fn rejects_invalid_trees() {
    let json = r#"{"joints": [
        {"name": "root", "offset": [0, 0, 0]},
        {"name": "a", "parent": "b", "offset": [0, 1, 0]},
        {"name": "b", "parent": "root", "offset": [0, 1, 0]}
    ]}"#;
    assert_eq!(
        Skeleton::from_json(json),
        Err(SkeletonJsonError::Invalid(SkeletonError::ParentNotBefore {
            index: 1,
            name: "a".into(),
            parent: 2
        }))
    );
    assert_eq!(
        Skeleton::from_json(r#"{"joints": []}"#),
        Err(SkeletonJsonError::Invalid(SkeletonError::Empty))
    );
}

proptest! {
    #[test]
    fn json_round_trips_exactly(
        offsets in prop::collection::vec(prop::array::uniform3(-1e3..1e3f64), 1..12),
        parent_seeds in prop::collection::vec(any::<prop::sample::Index>(), 12),
    ) {
        let joints = offsets
            .iter()
            .enumerate()
            .map(|(index, offset)| {
                let parent = (index > 0).then(|| parent_seeds[index].index(index));
                Joint::new(format!("joint_{index}"), parent, DVec3::from_array(*offset))
            })
            .collect();
        let skeleton = Skeleton::new(joints).unwrap();
        prop_assert_eq!(Skeleton::from_json(&skeleton.to_json()), Ok(skeleton));
    }
}
