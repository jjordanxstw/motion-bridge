//! Tests for the BVH writer: golden files, options and round trips through
//! a small BVH parser.
//!
//! Set `MOTION_BRIDGE_BLESS=1` to rewrite golden files that are generated
//! from the writer's output (`smpl24.bvh`). `simple.bvh` is written by hand
//! and never rewritten.

use std::f64::consts::PI;
use std::fs;
use std::io::{self, Write};
use std::path::PathBuf;

use motion_bridge::bvh::{self, BvhError, BvhOptions, LengthUnit};
use motion_bridge::glam::{DQuat, DVec3};
use motion_bridge::rotation::{Axis, EulerOrder, quat_from_euler};
use motion_bridge::smpl::{SmplOptions, SmplParams};
use motion_bridge::{Joint, MotionClip, Skeleton};
use proptest::prelude::*;

fn golden_path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/golden")
        .join(name)
}

/// Joints listed so that depth-first order (hips, spine, head, arm)
/// differs from index order (hips, spine, arm, head).
fn simple_skeleton() -> Skeleton {
    Skeleton::new(vec![
        Joint::new("hips", None, DVec3::new(0.0, 1.0, 0.0)),
        Joint::new("spine", Some(0), DVec3::new(0.0, 0.5, 0.0)),
        Joint::new("arm", Some(0), DVec3::new(0.3, 0.0, 0.0)),
        Joint::new("head", Some(1), DVec3::new(0.0, 0.25, 0.1)),
    ])
    .unwrap()
}

/// The clip behind `golden/simple.bvh`. The hips turn 170° and then 190°
/// about Y, which must come out as 190, not -170.
fn simple_clip() -> MotionClip {
    let deg = f64::to_radians;
    let id = DQuat::IDENTITY;
    let rotations = vec![
        // Frame 0: rest pose. Order: hips, spine, arm, head.
        id,
        id,
        id,
        id,
        // Frame 1.
        DQuat::from_rotation_y(deg(170.0)),
        DQuat::from_rotation_x(deg(30.0)),
        id,
        id,
        // Frame 2.
        DQuat::from_rotation_y(deg(190.0)),
        DQuat::from_rotation_z(deg(45.0)) * DQuat::from_rotation_x(deg(30.0)),
        DQuat::from_rotation_z(deg(-90.0)),
        id,
    ];
    let translations = vec![
        DVec3::ZERO,
        DVec3::new(0.1, 0.0, -0.2),
        DVec3::new(0.2, 0.05, -0.4),
    ];
    MotionClip::new(simple_skeleton(), 30.0, translations, rotations).unwrap()
}

/// A short SMPL clip read through the SMPL reader.
fn smpl_clip() -> MotionClip {
    let mut poses = vec![0.0; 2 * 72];
    poses[72 + 4 * 3] = PI / 4.0; // left knee bends 45° about X
    poses[72 + 17 * 3 + 2] = -PI / 3.0; // right shoulder turns -60° about Z
    poses[72 + 1] = PI / 2.0; // pelvis turns 90° about Y
    let translations = vec![0.0, 0.9, 0.0, 0.05, 0.9, 0.1];
    SmplParams::new(poses, 24, Some(translations), Some(20.0))
        .unwrap()
        .to_clip(&SmplOptions::default())
        .unwrap()
}

#[test]
fn matches_the_hand_written_golden_file() {
    let expected = fs::read_to_string(golden_path("simple.bvh")).unwrap();
    let actual = bvh::to_string(&simple_clip(), &BvhOptions::default()).unwrap();
    assert_eq!(actual, expected);
}

#[test]
fn matches_the_smpl_golden_file() {
    let actual = bvh::to_string(&smpl_clip(), &BvhOptions::default()).unwrap();
    let path = golden_path("smpl24.bvh");
    if std::env::var_os("MOTION_BRIDGE_BLESS").is_some() {
        fs::write(&path, &actual).unwrap();
    }
    let expected = fs::read_to_string(&path).unwrap();
    assert_eq!(actual, expected);
}

#[test]
fn smpl_hierarchy_is_depth_first_with_scaled_offsets() {
    let text = bvh::to_string(&smpl_clip(), &BvhOptions::default()).unwrap();
    let parsed = parse(&text);
    let names: Vec<&str> = parsed.joints.iter().map(|j| j.name.as_str()).collect();
    assert_eq!(
        &names[..5],
        ["pelvis", "left_hip", "left_knee", "left_ankle", "left_foot"]
    );
    let skeleton = smpl_clip().skeleton().clone();
    for joint in &parsed.joints {
        let index = skeleton.index_of(&joint.name).unwrap();
        let expected_parent = skeleton.joints()[index]
            .parent
            .map(|p| skeleton.joints()[p].name.as_str());
        let parent = joint.parent.map(|p| parsed.joints[p].name.as_str());
        assert_eq!(parent, expected_parent, "{}", joint.name);
        if parent.is_some() {
            let expected = skeleton.joints()[index].offset * 100.0;
            assert!(joint.offset.abs_diff_eq(expected, 1e-6), "{}", joint.name);
        }
    }
}

#[test]
fn writes_the_chosen_units_order_and_precision() {
    let mut options = BvhOptions::default();
    options.unit = LengthUnit::Meters;
    options.rotation_order = EulerOrder::Xyz;
    options.precision = 2;
    let text = bvh::to_string(&simple_clip(), &options).unwrap();
    assert!(text.contains("\n    OFFSET 0.00 0.50 0.00\n"), "{text}");
    assert!(
        text.contains("CHANNELS 6 Xposition Yposition Zposition Xrotation Yrotation Zrotation\n")
    );
    assert!(text.contains("CHANNELS 3 Xrotation Yrotation Zrotation\n"));
    assert!(text.contains("\n0.10 1.00 -0.20 "), "{text}");

    options.unit = LengthUnit::Millimeters;
    let text = bvh::to_string(&simple_clip(), &options).unwrap();
    assert!(text.contains("\n    OFFSET 0.00 500.00 0.00\n"), "{text}");
}

#[test]
fn length_units_convert_from_meters() {
    let units = [
        LengthUnit::Meters,
        LengthUnit::Centimeters,
        LengthUnit::Millimeters,
    ];
    let scales: Vec<f64> = units.iter().map(|unit| unit.per_meter()).collect();
    assert_eq!(scales, [1.0, 100.0, 1000.0]);
    let symbols: Vec<String> = units.iter().map(ToString::to_string).collect();
    assert_eq!(symbols, ["m", "cm", "mm"]);
    assert_eq!(LengthUnit::default(), LengthUnit::Centimeters);
}

#[test]
fn never_writes_negative_zero() {
    let skeleton = Skeleton::new(vec![Joint::new("root", None, DVec3::ZERO)]).unwrap();
    let clip = MotionClip::new(
        skeleton,
        30.0,
        vec![DVec3::new(-1e-12, -0.0, 0.0)],
        vec![DQuat::from_rotation_z(-1e-12)],
    )
    .unwrap();
    let text = bvh::to_string(&clip, &BvhOptions::default()).unwrap();
    assert!(!text.contains("-0.000000"), "{text}");
    assert!(text.ends_with("\n0.000000 0.000000 0.000000 0.000000 0.000000 0.000000\n"));
}

#[test]
fn a_single_joint_gets_an_end_site() {
    let skeleton = Skeleton::new(vec![Joint::new("root", None, DVec3::Y)]).unwrap();
    let clip = MotionClip::new(skeleton, 10.0, vec![DVec3::ZERO], vec![DQuat::IDENTITY]).unwrap();
    let text = bvh::to_string(&clip, &BvhOptions::default()).unwrap();
    assert!(text.contains("  End Site\n  {\n    OFFSET 0.000000 0.000000 0.000000\n  }\n}\n"));
    assert!(text.contains("Frame Time: 0.1\n0.000000 100.000000 0.000000"));
}

#[test]
fn rejects_names_that_bvh_cannot_hold() {
    for name in ["left hip", "tab\there", "brace{", "}", "line\nbreak"] {
        let skeleton = Skeleton::new(vec![
            Joint::new("root", None, DVec3::ZERO),
            Joint::new(name, Some(0), DVec3::Y),
        ])
        .unwrap();
        let clip =
            MotionClip::new(skeleton, 30.0, vec![DVec3::ZERO], vec![DQuat::IDENTITY; 2]).unwrap();
        let error = bvh::to_string(&clip, &BvhOptions::default()).unwrap_err();
        assert!(
            matches!(&error, BvhError::InvalidJointName { name: found } if found == name),
            "{name:?}: {error:?}"
        );
    }
}

#[test]
fn write_file_matches_to_string_and_checks_names_first() {
    let directory = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("bvh_write_file");
    fs::create_dir_all(&directory).unwrap();

    let path = directory.join("simple.bvh");
    bvh::write_file(&simple_clip(), &path, &BvhOptions::default()).unwrap();
    let expected = bvh::to_string(&simple_clip(), &BvhOptions::default()).unwrap();
    assert_eq!(fs::read_to_string(&path).unwrap(), expected);

    let skeleton = Skeleton::new(vec![Joint::new("bad name", None, DVec3::ZERO)]).unwrap();
    let clip = MotionClip::new(skeleton, 30.0, vec![DVec3::ZERO], vec![DQuat::IDENTITY]).unwrap();
    let rejected = directory.join("rejected.bvh");
    let _ = fs::remove_file(&rejected);
    assert!(bvh::write_file(&clip, &rejected, &BvhOptions::default()).is_err());
    assert!(!rejected.exists());
}

#[test]
fn reports_write_errors() {
    struct Broken;
    impl Write for Broken {
        fn write(&mut self, _: &[u8]) -> io::Result<usize> {
            Err(io::Error::other("disk full"))
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    let error = bvh::write(&simple_clip(), Broken, &BvhOptions::default()).unwrap_err();
    assert!(matches!(error, BvhError::Io(_)));
    assert_eq!(error.to_string(), "disk full");
}

#[test]
fn spinning_root_has_no_angle_jumps() {
    let frames = 120;
    let skeleton = Skeleton::new(vec![Joint::new("root", None, DVec3::ZERO)]).unwrap();
    let rotations = (0..frames)
        .map(|frame| {
            let t = f64::from(frame) / f64::from(frames);
            // Three full turns about Y while wobbling about X and Z.
            DQuat::from_rotation_y(3.0 * 2.0 * PI * t)
                * DQuat::from_rotation_x(0.3 * (5.0 * t).sin())
                * DQuat::from_rotation_z(0.2 * (7.0 * t).cos())
        })
        .collect();
    let clip = MotionClip::new(skeleton, 30.0, vec![DVec3::ZERO; 120], rotations).unwrap();
    // With Y as the middle axis, a spin about Y passes through gimbal lock,
    // where large jumps are unavoidable.
    for order in EulerOrder::ALL
        .into_iter()
        .filter(|o| o.axes()[1] != Axis::Y)
    {
        let mut options = BvhOptions::default();
        options.rotation_order = order;
        let parsed = parse(&bvh::to_string(&clip, &options).unwrap());
        for pair in parsed.frames.windows(2) {
            for channel in 3..6 {
                let step = (pair[1][channel] - pair[0][channel]).abs();
                assert!(step < 30.0, "{order}: channel {channel} jumps by {step}°");
            }
        }
    }
}

fn unit_quat() -> impl Strategy<Value = DQuat> {
    (-1.0..1.0f64, -1.0..1.0f64, -1.0..1.0f64, -1.0..1.0f64)
        .prop_filter("too close to zero to normalize", |(x, y, z, w)| {
            x * x + y * y + z * z + w * w > 0.01
        })
        .prop_map(|(x, y, z, w)| DQuat::from_xyzw(x, y, z, w).normalize())
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn round_trips_through_a_bvh_parser(
        rotations in prop::collection::vec(unit_quat(), 4 * 5),
        translations in prop::collection::vec(prop::array::uniform3(-3.0..3.0f64), 5),
        order in prop::sample::select(EulerOrder::ALL.to_vec()),
        unit in prop::sample::select(vec![
            LengthUnit::Meters,
            LengthUnit::Centimeters,
            LengthUnit::Millimeters,
        ]),
        fps in 1.0..240.0f64,
    ) {
        let translations: Vec<DVec3> = translations.into_iter().map(DVec3::from_array).collect();
        let clip = MotionClip::new(simple_skeleton(), fps, translations, rotations).unwrap();
        let mut options = BvhOptions::default();
        options.rotation_order = order;
        options.unit = unit;
        options.precision = 9;
        let parsed = parse(&bvh::to_string(&clip, &options).unwrap());

        prop_assert_eq!(parsed.frames.len(), clip.frame_count());
        prop_assert!((parsed.frame_time - 1.0 / fps).abs() < 1e-15);
        let scale = unit.per_meter();
        let skeleton = clip.skeleton();
        for (frame, values) in parsed.frames.iter().enumerate() {
            let root = skeleton.joints()[0].offset + clip.root_translations()[frame];
            let position = DVec3::new(values[0], values[1], values[2]) / scale;
            prop_assert!(position.abs_diff_eq(root, 1e-8));
            for (slot, joint) in parsed.joints.iter().enumerate() {
                let angles = [0, 1, 2].map(|i| values[3 + slot * 3 + i].to_radians());
                let q = quat_from_euler(joint.order, angles);
                let index = skeleton.index_of(&joint.name).unwrap();
                let expected = clip.frame_rotations(frame)[index];
                prop_assert!(q.dot(expected).abs() > 1.0 - 1e-12, "{}", joint.name);
            }
        }
    }
}

/// A joint as read back from BVH.
struct ParsedJoint {
    name: String,
    parent: Option<usize>,
    offset: DVec3,
    order: EulerOrder,
}

/// A BVH file as read back by [`parse`].
struct Parsed {
    joints: Vec<ParsedJoint>,
    frame_time: f64,
    frames: Vec<Vec<f64>>,
}

/// Parses the subset of BVH that the writer produces, panicking on anything
/// unexpected.
fn parse(text: &str) -> Parsed {
    let mut tokens = text.split_whitespace();
    let mut next = || tokens.next().expect("unexpected end of file");
    assert_eq!(next(), "HIERARCHY");

    let mut joints: Vec<ParsedJoint> = Vec::new();
    // Stack of open blocks: Some(joint index) or None for an End Site.
    let mut open: Vec<Option<usize>> = Vec::new();
    let mut channel_count = 0;
    loop {
        match next() {
            keyword @ ("ROOT" | "JOINT") => {
                assert_eq!(keyword == "ROOT", joints.is_empty());
                let name = next().to_owned();
                assert_eq!(next(), "{");
                assert_eq!(next(), "OFFSET");
                let offset = DVec3::new(
                    next().parse().unwrap(),
                    next().parse().unwrap(),
                    next().parse().unwrap(),
                );
                assert_eq!(next(), "CHANNELS");
                let count: usize = next().parse().unwrap();
                let channels: Vec<&str> = (0..count).map(|_| next()).collect();
                let rotation: String = channels[count - 3..]
                    .iter()
                    .map(|channel| channel.trim_end_matches("rotation"))
                    .collect();
                if keyword == "ROOT" {
                    assert_eq!(&channels[..3], ["Xposition", "Yposition", "Zposition"]);
                }
                channel_count += count;
                let parent = open.last().copied().flatten();
                joints.push(ParsedJoint {
                    name,
                    parent,
                    offset,
                    order: rotation.parse().unwrap(),
                });
                open.push(Some(joints.len() - 1));
            }
            "End" => {
                assert_eq!(next(), "Site");
                assert_eq!(next(), "{");
                assert_eq!(next(), "OFFSET");
                for _ in 0..3 {
                    next().parse::<f64>().unwrap();
                }
                open.push(None);
            }
            "}" => {
                open.pop().expect("unbalanced braces");
            }
            "MOTION" => break,
            other => panic!("unexpected token {other}"),
        }
    }
    assert!(open.is_empty(), "unclosed blocks");
    assert_eq!(next(), "Frames:");
    let frame_count: usize = next().parse().unwrap();
    assert_eq!((next(), next()), ("Frame", "Time:"));
    let frame_time: f64 = next().parse().unwrap();
    let frames = (0..frame_count)
        .map(|_| {
            (0..channel_count)
                .map(|_| next().parse().unwrap())
                .collect()
        })
        .collect();
    assert!(tokens.next().is_none(), "trailing data");
    Parsed {
        joints,
        frame_time,
        frames,
    }
}
