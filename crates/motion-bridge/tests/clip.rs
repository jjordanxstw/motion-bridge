//! Tests for `MotionClip` construction, validation and forward kinematics.

use std::f64::consts::FRAC_PI_2;

use motion_bridge::glam::{DQuat, DVec3};
use motion_bridge::{ClipError, Joint, MotionClip, Skeleton};
use proptest::prelude::*;

/// A chain `root -> upper -> lower` plus a second child `side` of the root.
fn skeleton() -> Skeleton {
    Skeleton::new(vec![
        Joint::new("root", None, DVec3::new(0.0, 1.0, 0.0)),
        Joint::new("upper", Some(0), DVec3::new(0.0, 0.5, 0.0)),
        Joint::new("lower", Some(1), DVec3::new(0.0, 0.25, 0.0)),
        Joint::new("side", Some(0), DVec3::new(0.2, 0.0, 0.0)),
    ])
    .unwrap()
}

fn rest_clip(frames: usize) -> MotionClip {
    MotionClip::new(
        skeleton(),
        30.0,
        vec![DVec3::ZERO; frames],
        vec![DQuat::IDENTITY; frames * 4],
    )
    .unwrap()
}

fn assert_vec_close(actual: DVec3, expected: DVec3) {
    assert!(
        actual.abs_diff_eq(expected, 1e-12),
        "expected {expected:?}, got {actual:?}"
    );
}

#[test]
fn exposes_frame_data() {
    let turn = DQuat::from_rotation_y(0.5);
    let rotations = vec![
        DQuat::IDENTITY,
        turn,
        DQuat::IDENTITY,
        DQuat::IDENTITY,
        turn,
        DQuat::IDENTITY,
        DQuat::IDENTITY,
        turn,
    ];
    let translations = vec![DVec3::ZERO, DVec3::new(1.0, 2.0, 3.0)];
    let clip = MotionClip::new(skeleton(), 20.0, translations.clone(), rotations.clone()).unwrap();

    assert_eq!(clip.skeleton(), &skeleton());
    assert!((clip.fps() - 20.0).abs() < f64::EPSILON);
    assert_eq!(clip.frame_count(), 2);
    assert_eq!(clip.root_translations(), translations.as_slice());
    assert_eq!(clip.rotations().len(), rotations.len());
    for (stored, original) in clip.rotations().iter().zip(&rotations) {
        assert!(stored.abs_diff_eq(*original, 1e-15));
    }
    assert_eq!(clip.frame_rotations(1).len(), 4);
    assert!(clip.frame_rotations(1)[3].abs_diff_eq(turn, 1e-15));
}

#[test]
fn frame_time_counts_from_zero() {
    let clip = rest_clip(4);
    assert!(clip.frame_time(0).abs() < f64::EPSILON);
    assert!((clip.frame_time(3) - 0.1).abs() < 1e-15);
}

#[test]
fn normalizes_nearly_unit_rotations() {
    let mut rotations = vec![DQuat::IDENTITY; 4];
    rotations[1] = DQuat::from_rotation_x(0.3) * 1.0005;
    let clip = MotionClip::new(skeleton(), 30.0, vec![DVec3::ZERO], rotations).unwrap();
    assert!((clip.rotations()[1].length() - 1.0).abs() < 1e-15);
    assert!(clip.rotations()[1].abs_diff_eq(DQuat::from_rotation_x(0.3), 1e-12));
}

#[test]
fn rejects_invalid_frame_rates() {
    for fps in [0.0, -30.0, f64::NAN, f64::INFINITY] {
        let result = MotionClip::new(skeleton(), fps, vec![DVec3::ZERO], vec![DQuat::IDENTITY; 4]);
        assert!(
            matches!(result, Err(ClipError::InvalidFps { .. })),
            "fps {fps}: {result:?}"
        );
    }
}

#[test]
fn rejects_a_clip_without_frames() {
    let result = MotionClip::new(skeleton(), 30.0, Vec::new(), Vec::new());
    assert_eq!(result, Err(ClipError::NoFrames));
}

#[test]
fn rejects_a_wrong_number_of_rotations() {
    let result = MotionClip::new(
        skeleton(),
        30.0,
        vec![DVec3::ZERO; 2],
        vec![DQuat::IDENTITY; 7],
    );
    let error = result.unwrap_err();
    assert_eq!(
        error,
        ClipError::RotationCountMismatch {
            frames: 2,
            joints: 4,
            expected: 8,
            actual: 7
        }
    );
    assert_eq!(
        error.to_string(),
        "expected 8 rotations (2 frames of 4 joints each), got 7"
    );
}

#[test]
fn rejects_non_finite_translations() {
    let translations = vec![DVec3::ZERO, DVec3::new(0.0, f64::NAN, 0.0)];
    let result = MotionClip::new(skeleton(), 30.0, translations, vec![DQuat::IDENTITY; 8]);
    assert_eq!(result, Err(ClipError::NonFiniteTranslation { frame: 1 }));
}

#[test]
fn rejects_rotations_that_are_not_unit_quaternions() {
    let bad_rotations = [
        DQuat::from_xyzw(0.0, 0.0, 0.0, 0.0),
        DQuat::from_xyzw(0.0, 0.0, 0.0, 1.01),
        DQuat::from_xyzw(f64::NAN, 0.0, 0.0, 1.0),
        DQuat::from_xyzw(0.0, f64::INFINITY, 0.0, 1.0),
    ];
    for bad in bad_rotations {
        let mut rotations = vec![DQuat::IDENTITY; 8];
        rotations[6] = bad;
        let result = MotionClip::new(skeleton(), 30.0, vec![DVec3::ZERO; 2], rotations);
        match result {
            Err(ClipError::InvalidRotation {
                frame: 1,
                joint: 2,
                ref name,
                ..
            }) if name == "lower" => {}
            other => panic!("{bad:?}: unexpected result {other:?}"),
        }
    }
}

#[test]
fn makes_quaternion_signs_continuous() {
    let q = DQuat::from_rotation_z(0.4);
    let mut rotations = vec![DQuat::IDENTITY; 12];
    // Joint 1 alternates sign over three frames, starting with w < 0.
    rotations[1] = -q;
    rotations[5] = q;
    rotations[9] = -q;
    let clip = MotionClip::new(skeleton(), 30.0, vec![DVec3::ZERO; 3], rotations).unwrap();
    for frame in 0..3 {
        let stored = clip.frame_rotations(frame)[1];
        assert!(stored.abs_diff_eq(q, 1e-15), "frame {frame}: {stored:?}");
    }
}

#[test]
fn rest_pose_positions_match_the_skeleton() {
    let clip = rest_clip(1);
    for (posed, rest) in clip
        .joint_positions(0)
        .into_iter()
        .zip(skeleton().rest_positions())
    {
        assert_vec_close(posed, rest);
    }
}

#[test]
fn root_translation_moves_every_joint() {
    let offset = DVec3::new(1.0, -0.5, 2.0);
    let clip = MotionClip::new(skeleton(), 30.0, vec![offset], vec![DQuat::IDENTITY; 4]).unwrap();
    for (posed, rest) in clip
        .joint_positions(0)
        .into_iter()
        .zip(skeleton().rest_positions())
    {
        assert_vec_close(posed, rest + offset);
    }
}

#[test]
fn rotations_propagate_down_the_chain() {
    // Root turns 90° about Z, upper turns a further 90° about Z.
    let quarter = DQuat::from_rotation_z(FRAC_PI_2);
    let rotations = vec![quarter, quarter, DQuat::IDENTITY, DQuat::IDENTITY];
    let clip = MotionClip::new(skeleton(), 30.0, vec![DVec3::ZERO], rotations).unwrap();
    let positions = clip.joint_positions(0);

    assert_vec_close(positions[0], DVec3::new(0.0, 1.0, 0.0));
    // upper: root rotation maps +Y to -X.
    assert_vec_close(positions[1], DVec3::new(-0.5, 1.0, 0.0));
    // lower: two quarter turns map +Y to -Y.
    assert_vec_close(positions[2], DVec3::new(-0.5, 0.75, 0.0));
    // side: root rotation maps +X to +Y.
    assert_vec_close(positions[3], DVec3::new(0.0, 1.2, 0.0));
}

#[test]
#[should_panic(expected = "out of range")]
fn frame_rotations_panics_past_the_last_frame() {
    let _ = rest_clip(2).frame_rotations(2);
}

fn unit_quat() -> impl Strategy<Value = DQuat> {
    (-1.0..1.0f64, -1.0..1.0f64, -1.0..1.0f64, -1.0..1.0f64)
        .prop_filter("too close to zero to normalize", |(x, y, z, w)| {
            x * x + y * y + z * z + w * w > 0.01
        })
        .prop_map(|(x, y, z, w)| DQuat::from_xyzw(x, y, z, w).normalize())
}

proptest! {
    #[test]
    fn forward_kinematics_preserves_bone_lengths(
        rotations in prop::collection::vec(unit_quat(), 4),
        x in -5.0..5.0f64,
        y in -5.0..5.0f64,
        z in -5.0..5.0f64,
    ) {
        let skeleton = skeleton();
        let clip = MotionClip::new(skeleton.clone(), 30.0, vec![DVec3::new(x, y, z)], rotations)
            .unwrap();
        let positions = clip.joint_positions(0);
        for (index, joint) in skeleton.joints().iter().enumerate() {
            if let Some(parent) = joint.parent {
                let length = (positions[index] - positions[parent]).length();
                prop_assert!((length - joint.offset.length()).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn stored_rotations_are_unit_and_continuous(
        rotations in prop::collection::vec(unit_quat(), 4 * 6),
    ) {
        let clip = MotionClip::new(skeleton(), 30.0, vec![DVec3::ZERO; 6], rotations.clone())
            .unwrap();
        for (stored, original) in clip.rotations().iter().zip(&rotations) {
            prop_assert!((stored.length() - 1.0).abs() < 1e-12);
            prop_assert!(stored.dot(*original).abs() > 1.0 - 1e-12);
        }
        for q in clip.frame_rotations(0) {
            prop_assert!(q.w >= 0.0);
        }
        for frame in 1..6 {
            for (previous, current) in clip
                .frame_rotations(frame - 1)
                .iter()
                .zip(clip.frame_rotations(frame))
            {
                prop_assert!(previous.dot(*current) >= 0.0);
            }
        }
    }
}
