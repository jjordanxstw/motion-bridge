//! Tests for recovering joint rotations from joint positions.

use std::f64::consts::TAU;

use motion_bridge::glam::{DQuat, DVec3};
use motion_bridge::ik::{self, BoneAim, Hinge, IkError, IkOptions, TwistMode};
use motion_bridge::rotation::swing_twist;
use motion_bridge::smpl::SmplLayout;
use motion_bridge::{ClipError, Joint, MotionClip, Skeleton};
use proptest::prelude::*;

const EPS: f64 = 1e-9;

const PELVIS: usize = 0;
const LEFT_HIP: usize = 1;
const RIGHT_HIP: usize = 2;
const SPINE1: usize = 3;
const LEFT_KNEE: usize = 4;
const RIGHT_KNEE: usize = 5;
const SPINE2: usize = 6;
const SPINE3: usize = 9;
const LEFT_COLLAR: usize = 13;
const RIGHT_COLLAR: usize = 14;
const LEFT_SHOULDER: usize = 16;
const RIGHT_SHOULDER: usize = 17;
const LEFT_ELBOW: usize = 18;
const RIGHT_ELBOW: usize = 19;

fn same_rotation(a: DQuat, b: DQuat) -> bool {
    (a - b).length().min((a + b).length()) < EPS
}

fn options(layout: SmplLayout, twist: TwistMode) -> IkOptions {
    let mut options = IkOptions::default();
    options.twist = twist;
    options.hinges = layout.hinges();
    options
}

/// Builds a clip from local rotations, frame by frame.
fn clip(skeleton: &Skeleton, translations: Vec<DVec3>, rotations: Vec<DQuat>) -> MotionClip {
    MotionClip::new(skeleton.clone(), 30.0, translations, rotations).unwrap()
}

/// World positions of every joint in every frame, frame by frame.
fn positions(clip: &MotionClip) -> Vec<DVec3> {
    (0..clip.frame_count())
        .flat_map(|frame| clip.joint_positions(frame))
        .collect()
}

/// World rotations of every joint at `frame`.
fn world_rotations(clip: &MotionClip, frame: usize) -> Vec<DQuat> {
    let mut world: Vec<DQuat> = Vec::new();
    for (joint, &local) in clip
        .skeleton()
        .joints()
        .iter()
        .zip(clip.frame_rotations(frame))
    {
        let rotation = joint.parent.map_or(local, |parent| world[parent] * local);
        world.push(rotation);
    }
    world
}

/// Twist angle of `q` about the unit vector `axis`, in `[-π, π]`.
fn twist_angle(q: DQuat, axis: DVec3) -> f64 {
    let (_, twist) = swing_twist(q, axis);
    2.0 * DVec3::new(twist.x, twist.y, twist.z)
        .dot(axis)
        .atan2(twist.w)
}

/// Unit direction of a joint's rest offset.
fn direction(skeleton: &Skeleton, joint: usize) -> DVec3 {
    skeleton.joints()[joint].offset.normalize()
}

/// The default skeleton with every offset other than the root's scaled and
/// turned a little, to stand in for a body with other proportions.
fn perturbed(layout: SmplLayout, changes: &[(f64, DVec3)]) -> Skeleton {
    let joints = layout
        .default_skeleton()
        .into_joints()
        .into_iter()
        .zip(changes)
        .map(|(joint, (scale, turn))| {
            let offset = match joint.parent {
                Some(_) => DQuat::from_scaled_axis(*turn) * joint.offset * *scale,
                None => joint.offset,
            };
            Joint::new(joint.name, joint.parent, offset)
        })
        .collect();
    Skeleton::new(joints).unwrap()
}

fn vector(limit: f64) -> impl Strategy<Value = DVec3> {
    (-limit..limit, -limit..limit, -limit..limit).prop_map(|(x, y, z)| DVec3::new(x, y, z))
}

fn unit_quat() -> impl Strategy<Value = DQuat> {
    (-1.0..1.0f64, -1.0..1.0f64, -1.0..1.0f64, -1.0..1.0f64)
        .prop_filter("too close to zero to normalize", |(x, y, z, w)| {
            x * x + y * y + z * z + w * w > 0.01
        })
        .prop_map(|(x, y, z, w)| DQuat::from_xyzw(x, y, z, w).normalize())
}

fn layout() -> impl Strategy<Value = SmplLayout> {
    prop::sample::select(vec![SmplLayout::Smpl24, SmplLayout::Body22])
}

fn twist_mode() -> impl Strategy<Value = TwistMode> {
    prop::sample::select(vec![TwistMode::Natural, TwistMode::Minimal])
}

fn bone_aim() -> impl Strategy<Value = BoneAim> {
    prop::sample::select(vec![BoneAim::Reach, BoneAim::Direction])
}

/// The positions of `motion` with every bone below the root stretched or
/// shrunk by up to `amount`, a fraction of its length, differently in every
/// frame, as in the output of text-to-motion models.
fn wobbled(motion: &MotionClip, amount: f64) -> Vec<DVec3> {
    let skeleton = motion.skeleton();
    (0..motion.frame_count())
        .flat_map(|frame| {
            let stretched = skeleton
                .joints()
                .iter()
                .enumerate()
                .map(|(joint, bone)| {
                    #[allow(clippy::cast_precision_loss)]
                    let scale = match bone.parent {
                        Some(_) => 1.0 + amount * (0.9 * frame as f64 + 1.7 * joint as f64).sin(),
                        None => 1.0,
                    };
                    Joint::new(bone.name.clone(), bone.parent, bone.offset * scale)
                })
                .collect();
            MotionClip::new(
                Skeleton::new(stretched).unwrap(),
                30.0,
                vec![motion.root_translations()[frame]],
                motion.frame_rotations(frame).to_vec(),
            )
            .unwrap()
            .joint_positions(0)
        })
        .collect()
}

/// A rotation about an axis perpendicular to `bone`.
fn swing_about(bone: DVec3, other: DVec3, angle: f64) -> DQuat {
    let axis = bone.cross(other);
    if axis.length() < 1e-3 {
        DQuat::IDENTITY
    } else {
        DQuat::from_axis_angle(axis.normalize(), angle)
    }
}

/// Two seconds of a walk-like motion as local rotations: legs and arms
/// swing, knees bend and straighten, the spine twists.
fn walk(skeleton: &Skeleton, frames: usize) -> MotionClip {
    let joints = skeleton.joint_count();
    let mut rotations = vec![DQuat::IDENTITY; frames * joints];
    let mut translations = Vec::new();
    for frame in 0..frames {
        #[allow(clippy::cast_precision_loss)]
        let phase = TAU * frame as f64 / 60.0;
        let swing = 0.5 * phase.sin();
        let set = |rotations: &mut Vec<DQuat>, joint: usize, q: DQuat| {
            rotations[frame * joints + joint] = q;
        };
        set(
            &mut rotations,
            PELVIS,
            DQuat::from_rotation_y(0.2 * phase.sin()),
        );
        set(
            &mut rotations,
            LEFT_HIP,
            DQuat::from_rotation_x(-swing) * DQuat::from_rotation_y(0.2),
        );
        set(
            &mut rotations,
            RIGHT_HIP,
            DQuat::from_rotation_x(swing) * DQuat::from_rotation_y(-0.2),
        );
        set(
            &mut rotations,
            LEFT_KNEE,
            DQuat::from_rotation_x(0.6 * (1.0 + phase.cos())),
        );
        set(
            &mut rotations,
            RIGHT_KNEE,
            DQuat::from_rotation_x(0.6 * (1.0 - phase.cos())),
        );
        set(
            &mut rotations,
            SPINE2,
            DQuat::from_rotation_y(-0.15 * phase.sin()),
        );
        set(
            &mut rotations,
            LEFT_SHOULDER,
            DQuat::from_rotation_z(-1.2) * DQuat::from_rotation_y(swing),
        );
        set(
            &mut rotations,
            RIGHT_SHOULDER,
            DQuat::from_rotation_z(1.2) * DQuat::from_rotation_y(swing),
        );
        set(
            &mut rotations,
            LEFT_ELBOW,
            DQuat::from_rotation_y(-0.4 - 0.3 * phase.sin()),
        );
        set(
            &mut rotations,
            RIGHT_ELBOW,
            DQuat::from_rotation_y(0.4 - 0.3 * phase.sin()),
        );
        #[allow(clippy::cast_precision_loss)]
        let forward = 1.2 * frame as f64 / 30.0;
        translations.push(DVec3::new(0.0, 0.92 + 0.02 * (2.0 * phase).cos(), forward));
    }
    clip(skeleton, translations, rotations)
}

#[test]
fn the_rest_pose_gives_identity_rotations() {
    let skeleton = SmplLayout::Body22.default_skeleton();
    let offset = DVec3::new(0.5, 0.9, -2.0);
    let targets: Vec<DVec3> = skeleton
        .rest_positions()
        .iter()
        .map(|p| *p + offset)
        .collect();
    let options = options(SmplLayout::Body22, TwistMode::Natural);
    let clip = ik::solve(&skeleton, &targets, 20.0, &options).unwrap();

    assert_eq!(clip.frame_count(), 1);
    assert!((clip.fps() - 20.0).abs() < f64::EPSILON);
    assert!(clip.root_translations()[0].abs_diff_eq(offset, EPS));
    for (joint, rotation) in clip.rotations().iter().enumerate() {
        assert!(
            same_rotation(*rotation, DQuat::IDENTITY),
            "joint {joint}: {rotation:?}"
        );
    }
    assert!(ik::position_error(&clip, &targets).unwrap().max < EPS);
}

#[test]
fn a_single_joint_only_translates() {
    let skeleton =
        Skeleton::new(vec![Joint::new("root", None, DVec3::new(0.0, 1.0, 0.0))]).unwrap();
    let targets = [DVec3::new(1.0, 2.0, 3.0), DVec3::new(4.0, 5.0, 6.0)];
    let clip = ik::solve(&skeleton, &targets, 30.0, &IkOptions::default()).unwrap();
    assert_eq!(clip.rotations(), [DQuat::IDENTITY, DQuat::IDENTITY]);
    assert!(clip.root_translations()[1].abs_diff_eq(DVec3::new(4.0, 4.0, 6.0), EPS));
}

#[test]
fn fitting_keeps_a_template_that_matches_the_data() {
    let skeleton = SmplLayout::Smpl24.default_skeleton();
    let motion = walk(&skeleton, 20);
    let fitted = ik::fit_skeleton(&skeleton, &positions(&motion)).unwrap();
    for (fit, original) in fitted.joints().iter().zip(skeleton.joints()) {
        assert_eq!(fit.name, original.name);
        assert_eq!(fit.parent, original.parent);
        assert!(
            fit.offset.abs_diff_eq(original.offset, EPS),
            "{}: {:?}",
            fit.name,
            fit.offset
        );
    }
}

#[test]
fn fitting_measures_bone_lengths_in_the_data() {
    let template = SmplLayout::Body22.default_skeleton();
    let joints = template
        .joints()
        .iter()
        .map(|joint| Joint::new(joint.name.clone(), joint.parent, joint.offset * 1.25))
        .collect();
    let bigger = Skeleton::new(joints).unwrap();
    let fitted = ik::fit_skeleton(&template, &positions(&walk(&bigger, 10))).unwrap();
    for (fit, expected) in fitted.joints().iter().zip(bigger.joints()).skip(1) {
        assert!(
            fit.offset.abs_diff_eq(expected.offset, EPS),
            "{}: {:?}",
            fit.name,
            fit.offset
        );
    }
    // The root keeps the template's offset.
    assert_eq!(fitted.joints()[0].offset, template.joints()[0].offset);
}

#[test]
fn reproduces_a_walk() {
    for layout in [SmplLayout::Smpl24, SmplLayout::Body22] {
        for twist in [TwistMode::Natural, TwistMode::Minimal] {
            let skeleton = layout.default_skeleton();
            let targets = positions(&walk(&skeleton, 60));
            let fitted = ik::fit_skeleton(&skeleton, &targets).unwrap();
            let clip = ik::solve(&fitted, &targets, 30.0, &options(layout, twist)).unwrap();
            let error = ik::position_error(&clip, &targets).unwrap();
            assert!(error.max < EPS, "{layout} {twist:?}: {error:?}");
        }
    }
}

#[test]
fn a_smooth_motion_gives_smooth_rotations() {
    // The knees straighten twice per cycle; the twist above them must not
    // jump while they are straight.
    let skeleton = SmplLayout::Body22.default_skeleton();
    let targets = positions(&walk(&skeleton, 60));
    let options = options(SmplLayout::Body22, TwistMode::Natural);
    let clip = ik::solve(&skeleton, &targets, 30.0, &options).unwrap();
    let joints = skeleton.joint_count();
    for frame in 1..clip.frame_count() {
        for joint in 0..joints {
            let before = clip.frame_rotations(frame - 1)[joint];
            let after = clip.frame_rotations(frame)[joint];
            let angle = before.angle_between(after);
            assert!(
                angle < 0.3,
                "joint {joint} turns {angle} rad at frame {frame}"
            );
        }
    }
}

#[test]
fn natural_twist_recovers_the_walk_of_hips_and_knees() {
    let skeleton = SmplLayout::Body22.default_skeleton();
    let motion = walk(&skeleton, 60);
    let targets = positions(&motion);
    let options = options(SmplLayout::Body22, TwistMode::Natural);
    let clip = ik::solve(&skeleton, &targets, 30.0, &options).unwrap();
    // The twist of a hip shows once its knee has bent, and is then held
    // while the knee is straight. The right knee starts straight, so its
    // leg is only checked from its first bend on.
    let legs = [(LEFT_HIP, LEFT_KNEE), (RIGHT_HIP, RIGHT_KNEE)];
    let mut bent = [false, false];
    for frame in 0..clip.frame_count() {
        let mut checked = vec![PELVIS];
        for (side, (hip, knee)) in legs.into_iter().enumerate() {
            let (_, angle) = motion.frame_rotations(frame)[knee].to_axis_angle();
            bent[side] |= angle > 0.25;
            if bent[side] {
                checked.extend([hip, knee]);
            }
        }
        for joint in checked {
            let recovered = clip.frame_rotations(frame)[joint];
            let original = motion.frame_rotations(frame)[joint];
            assert!(
                recovered.angle_between(original) < 0.02,
                "joint {joint} at frame {frame}: {recovered:?} != {original:?}"
            );
        }
    }
    assert_eq!(bent, [true, true]);
}

#[test]
fn keeps_the_twist_while_a_limb_is_straight() {
    let skeleton = SmplLayout::Body22.default_skeleton();
    let joints = skeleton.joint_count();
    let hip = DQuat::from_rotation_x(-0.6) * DQuat::from_rotation_y(0.5);
    let mut rotations = vec![DQuat::IDENTITY; 3 * joints];
    for frame in 0..3 {
        rotations[frame * joints + LEFT_HIP] = hip;
    }
    rotations[LEFT_KNEE] = DQuat::from_rotation_x(1.0);
    rotations[2 * joints + LEFT_KNEE] = DQuat::from_rotation_x(1.0);
    let motion = clip(&skeleton, vec![DVec3::ZERO; 3], rotations);
    let targets = positions(&motion);

    let natural = options(SmplLayout::Body22, TwistMode::Natural);
    let clip = ik::solve(&skeleton, &targets, 30.0, &natural).unwrap();
    for frame in 0..3 {
        let recovered = clip.frame_rotations(frame)[LEFT_HIP];
        assert!(
            same_rotation(recovered, hip),
            "frame {frame}: {recovered:?}"
        );
    }

    // Without hinges, the straight leg in frame 1 has no twist.
    let minimal = options(SmplLayout::Body22, TwistMode::Minimal);
    let clip = ik::solve(&skeleton, &targets, 30.0, &minimal).unwrap();
    let thigh = direction(&skeleton, LEFT_KNEE);
    let twist = twist_angle(clip.frame_rotations(1)[LEFT_HIP], thigh);
    assert!(twist.abs() < EPS, "{twist}");
}

#[test]
fn spreads_the_twist_of_the_chest_along_the_spine() {
    // A spine of parallel bones, so that the twist splits exactly.
    let joints = SmplLayout::Body22
        .default_skeleton()
        .into_joints()
        .into_iter()
        .enumerate()
        .map(|(index, joint)| {
            let offset = match index {
                SPINE1 | SPINE2 | SPINE3 => DVec3::new(0.0, joint.offset.y, 0.0),
                _ => joint.offset,
            };
            Joint::new(joint.name, joint.parent, offset)
        })
        .collect();
    let skeleton = Skeleton::new(joints).unwrap();
    let mut rotations = vec![DQuat::IDENTITY; skeleton.joint_count()];
    rotations[SPINE3] = DQuat::from_rotation_y(0.9);
    let targets = positions(&clip(&skeleton, vec![DVec3::ZERO], rotations));

    let natural = options(SmplLayout::Body22, TwistMode::Natural);
    let clip = ik::solve(&skeleton, &targets, 30.0, &natural).unwrap();
    for joint in [SPINE1, SPINE2, SPINE3] {
        let rotation = clip.rotations()[joint];
        assert!(
            same_rotation(rotation, DQuat::from_rotation_y(0.3)),
            "joint {joint}: {rotation:?}"
        );
    }
    assert!(ik::position_error(&clip, &targets).unwrap().max < EPS);

    let minimal = options(SmplLayout::Body22, TwistMode::Minimal);
    let clip = ik::solve(&skeleton, &targets, 30.0, &minimal).unwrap();
    assert!(same_rotation(clip.rotations()[SPINE1], DQuat::IDENTITY));
    assert!(same_rotation(clip.rotations()[SPINE2], DQuat::IDENTITY));
    assert!(same_rotation(
        clip.rotations()[SPINE3],
        DQuat::from_rotation_y(0.9)
    ));
}

#[test]
fn spreads_spine_twist_roughly_evenly_on_the_default_skeleton() {
    let skeleton = SmplLayout::Body22.default_skeleton();
    let mut rotations = vec![DQuat::IDENTITY; skeleton.joint_count()];
    rotations[SPINE3] = DQuat::from_rotation_y(0.9);
    let targets = positions(&clip(&skeleton, vec![DVec3::ZERO], rotations));
    let options = options(SmplLayout::Body22, TwistMode::Natural);
    let clip = ik::solve(&skeleton, &targets, 30.0, &options).unwrap();
    // The chest's twist about its bone from spine2, shared by three joints;
    // each twists about the bone below its child.
    let total = twist_angle(DQuat::from_rotation_y(0.9), direction(&skeleton, SPINE3));
    for (joint, bone) in [(SPINE1, SPINE2), (SPINE2, SPINE3), (SPINE3, SPINE3)] {
        let twist = twist_angle(clip.rotations()[joint], direction(&skeleton, bone));
        assert!((twist - total / 3.0).abs() < 0.05, "joint {joint}: {twist}");
    }
}

#[test]
fn reaching_lands_each_joint_as_close_as_its_bone_allows() {
    // An arm whose bones in the data are 10% longer than the skeleton's.
    let skeleton = Skeleton::new(vec![
        Joint::new("shoulder", None, DVec3::ZERO),
        Joint::new("elbow", Some(0), DVec3::new(0.3, 0.0, 0.0)),
        Joint::new("wrist", Some(1), DVec3::new(0.25, 0.0, 0.0)),
        Joint::new("hand", Some(2), DVec3::new(0.1, 0.0, 0.0)),
    ])
    .unwrap();
    let targets = [
        DVec3::new(0.0, 1.5, 0.0),
        DVec3::new(0.33, 1.5, 0.0),
        DVec3::new(0.33, 1.225, 0.0),
        DVec3::new(0.44, 1.225, 0.0),
    ];
    let mut options = IkOptions::default();
    assert_eq!(options.aim, BoneAim::Reach);
    let reached = ik::solve(&skeleton, &targets, 30.0, &options)
        .unwrap()
        .joint_positions(0);
    for joint in 1..4 {
        // One bone length from where the parent landed, towards the target.
        let from = reached[joint - 1];
        let length = skeleton.joints()[joint].offset.length();
        let expected = from + (targets[joint] - from).normalize() * length;
        assert!(
            reached[joint].abs_diff_eq(expected, EPS),
            "joint {joint}: {:?} != {expected:?}",
            reached[joint]
        );
    }

    // Copying the data's directions lets the errors add up towards the hand.
    options.aim = BoneAim::Direction;
    let copied = ik::solve(&skeleton, &targets, 30.0, &options)
        .unwrap()
        .joint_positions(0);
    assert!(copied[2].abs_diff_eq(DVec3::new(0.3, 1.25, 0.0), EPS));
    assert!(copied[3].abs_diff_eq(DVec3::new(0.4, 1.25, 0.0), EPS));
    assert!(reached[3].distance(targets[3]) < 0.5 * copied[3].distance(targets[3]));
}

#[test]
fn reaching_keeps_wobbling_bone_lengths_from_adding_up() {
    for layout in [SmplLayout::Smpl24, SmplLayout::Body22] {
        let skeleton = layout.default_skeleton();
        let targets = wobbled(&walk(&skeleton, 60), 0.05);
        let fitted = ik::fit_skeleton(&skeleton, &targets).unwrap();
        let error = |aim: BoneAim| {
            let mut options = options(layout, TwistMode::Natural);
            options.aim = aim;
            let clip = ik::solve(&fitted, &targets, 30.0, &options).unwrap();
            ik::position_error(&clip, &targets).unwrap()
        };
        let reached = error(BoneAim::Reach);
        let copied = error(BoneAim::Direction);
        // A joint that the skeleton's bones cannot reach stays out of reach,
        // so the largest error barely changes; the mean drops.
        assert!(
            reached.mean < 0.7 * copied.mean && reached.max <= copied.max,
            "{layout:?}: reach {reached:?}, direction {copied:?}"
        );
    }
}

#[test]
fn bones_of_zero_length_keep_the_parent_orientation() {
    let skeleton = SmplLayout::Body22.default_skeleton();
    let mut targets = skeleton.rest_positions();
    // Collapse the left lower leg onto the knee.
    targets[7] = targets[LEFT_KNEE];
    targets[10] = targets[LEFT_KNEE];
    let options = options(SmplLayout::Body22, TwistMode::Natural);
    let clip = ik::solve(&skeleton, &targets, 30.0, &options).unwrap();
    assert!(clip.rotations().iter().all(|q| q.is_finite()));
    assert!(same_rotation(clip.rotations()[LEFT_KNEE], DQuat::IDENTITY));
}

#[test]
fn reports_the_largest_position_error() {
    let skeleton = SmplLayout::Body22.default_skeleton();
    let rest = skeleton.rest_positions();
    let clip = ik::solve(&skeleton, &rest, 30.0, &IkOptions::default()).unwrap();
    let mut targets = rest.clone();
    targets[7] += DVec3::new(0.0, 0.0, 0.3);
    targets[15] += DVec3::new(0.1, 0.0, 0.0);
    let error = ik::position_error(&clip, &targets).unwrap();
    assert!((error.max - 0.3).abs() < EPS);
    assert_eq!((error.max_frame, error.max_joint), (0, 7));
    assert!((error.mean - 0.4 / 22.0).abs() < EPS);
}

#[test]
fn rejects_a_wrong_number_of_positions() {
    let skeleton = SmplLayout::Body22.default_skeleton();
    for count in [0, 21, 23] {
        let targets = vec![DVec3::ZERO; count];
        let error = ik::solve(&skeleton, &targets, 30.0, &IkOptions::default()).unwrap_err();
        assert_eq!(
            error,
            IkError::PositionCount {
                joints: 22,
                actual: count
            }
        );
        assert!(ik::fit_skeleton(&skeleton, &targets).is_err());
    }
    let error = IkError::PositionCount {
        joints: 22,
        actual: 23,
    };
    assert_eq!(
        error.to_string(),
        "expected a positive multiple of 22 positions (one per joint and frame), got 23"
    );

    let rest = skeleton.rest_positions();
    let clip = ik::solve(&skeleton, &rest, 30.0, &IkOptions::default()).unwrap();
    let error = ik::position_error(&clip, &rest[..21]).unwrap_err();
    assert_eq!(
        error,
        IkError::PositionCountMismatch {
            expected: 22,
            actual: 21
        }
    );
}

#[test]
fn rejects_positions_that_are_not_finite() {
    let skeleton = SmplLayout::Body22.default_skeleton();
    let mut targets = [skeleton.rest_positions(), skeleton.rest_positions()].concat();
    targets[22 + 15].y = f64::NAN;
    let error = ik::solve(&skeleton, &targets, 30.0, &IkOptions::default()).unwrap_err();
    assert_eq!(
        error,
        IkError::NonFinitePosition {
            frame: 1,
            joint: 15,
            name: "head".into()
        }
    );
    assert_eq!(
        error.to_string(),
        "the position of joint `head` at frame 1 is not finite"
    );
    assert!(matches!(
        ik::fit_skeleton(&skeleton, &targets),
        Err(IkError::NonFinitePosition {
            frame: 1,
            joint: 15,
            ..
        })
    ));
}

#[test]
fn fitting_rejects_template_bones_without_a_direction() {
    let template = Skeleton::new(vec![
        Joint::new("hips", None, DVec3::ZERO),
        Joint::new("spine", Some(0), DVec3::ZERO),
    ])
    .unwrap();
    let error = ik::fit_skeleton(&template, &[DVec3::ZERO, DVec3::Y]).unwrap_err();
    assert_eq!(
        error,
        IkError::ZeroOffset {
            joint: 1,
            name: "spine".into()
        }
    );
    assert_eq!(
        error.to_string(),
        "joint `spine` has a zero offset in the template, so its bone has no rest direction"
    );
}

#[test]
fn rejects_invalid_hinges() {
    let skeleton = SmplLayout::Body22.default_skeleton();
    let rest = skeleton.rest_positions();
    let mut options = IkOptions::default();
    options.hinges = vec![Hinge::new(22, DVec3::X)];
    assert_eq!(
        ik::solve(&skeleton, &rest, 30.0, &options).unwrap_err(),
        IkError::HingeOutOfRange {
            joint: 22,
            joints: 22
        }
    );
    for axis in [DVec3::ZERO, DVec3::new(f64::NAN, 0.0, 0.0)] {
        options.hinges = vec![Hinge::new(LEFT_KNEE, axis)];
        assert_eq!(
            ik::solve(&skeleton, &rest, 30.0, &options).unwrap_err(),
            IkError::InvalidHingeAxis {
                joint: LEFT_KNEE,
                name: "left_knee".into()
            }
        );
    }
    // Minimal twist does not use hinges, so it does not check them.
    options.twist = TwistMode::Minimal;
    assert!(ik::solve(&skeleton, &rest, 30.0, &options).is_ok());
}

#[test]
fn rejects_invalid_frame_rates() {
    let skeleton = SmplLayout::Body22.default_skeleton();
    let rest = skeleton.rest_positions();
    let error = ik::solve(&skeleton, &rest, 0.0, &IkOptions::default()).unwrap_err();
    assert_eq!(error, IkError::Clip(ClipError::InvalidFps { fps: 0.0 }));
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(128))]

    /// SMPL poses -> forward kinematics -> positions -> rotations ->
    /// forward kinematics gives the same positions, for random poses on a
    /// skeleton with other proportions than the template, wherever bones
    /// aim from.
    #[test]
    fn reproduces_the_positions_of_random_poses(
        layout in layout(),
        twist in twist_mode(),
        aim in bone_aim(),
        frames in 1..4usize,
        poses in prop::collection::vec(vector(1.5), 3 * 24),
        translations in prop::collection::vec(vector(2.0), 3),
        changes in prop::collection::vec((0.7..1.3f64, vector(0.2)), 24),
    ) {
        let skeleton = perturbed(layout, &changes);
        let joints = skeleton.joint_count();
        let rotations = poses[..frames * 24]
            .chunks_exact(24)
            .flat_map(|frame| frame[..joints].iter().map(|v| DQuat::from_scaled_axis(*v)))
            .collect();
        let motion = clip(&skeleton, translations[..frames].to_vec(), rotations);
        let targets = positions(&motion);

        let fitted = ik::fit_skeleton(&layout.default_skeleton(), &targets).unwrap();
        let mut options = options(layout, twist);
        options.aim = aim;
        let clip = ik::solve(&fitted, &targets, 30.0, &options).unwrap();
        let error = ik::position_error(&clip, &targets).unwrap();
        prop_assert!(error.max < EPS, "{error:?}");
    }

    /// When knees and elbows bend about their hinge axes, the solver
    /// recovers the world rotations of the pelvis, the hips, the knees, the
    /// shoulders and the elbows, and the knees and elbows stay pure hinges.
    #[test]
    fn recovers_rotations_that_hinges_determine(
        layout in layout(),
        pelvis in unit_quat(),
        others in prop::collection::vec(vector(1.0), 24),
        swings in prop::collection::vec((vector(1.0), -2.0..2.0f64), 4),
        twists in prop::collection::vec(-1.3..1.3f64, 4),
        bends in prop::collection::vec((0.35..2.5f64, any::<bool>()), 4),
    ) {
        let skeleton = layout.default_skeleton();
        let joints = skeleton.joint_count();
        let mut rotations: Vec<DQuat> =
            others[..joints].iter().map(|v| DQuat::from_scaled_axis(*v)).collect();
        rotations[PELVIS] = pelvis;
        // Hips and shoulders: a swing, then a twist of up to 75° about the
        // bone below them.
        let uppers = [(LEFT_HIP, LEFT_KNEE), (RIGHT_HIP, RIGHT_KNEE),
            (LEFT_SHOULDER, LEFT_ELBOW), (RIGHT_SHOULDER, RIGHT_ELBOW)];
        for (i, &(joint, child)) in uppers.iter().enumerate() {
            let bone = direction(&skeleton, child);
            let (other, angle) = swings[i];
            rotations[joint] =
                swing_about(bone, other, angle) * DQuat::from_axis_angle(bone, twists[i]);
        }
        // Collars only swing, so that the shoulders' parents are known.
        for (collar, shoulder) in [(LEFT_COLLAR, LEFT_SHOULDER), (RIGHT_COLLAR, RIGHT_SHOULDER)] {
            let bone = direction(&skeleton, shoulder);
            rotations[collar] = swing_about(bone, others[collar], others[shoulder].x);
        }
        // Knees bend forwards; elbows either way.
        let hinges = [(LEFT_KNEE, DVec3::X), (RIGHT_KNEE, DVec3::X),
            (LEFT_ELBOW, DVec3::Y), (RIGHT_ELBOW, DVec3::Y)];
        for (i, &(joint, axis)) in hinges.iter().enumerate() {
            let (angle, flip) = bends[i];
            let angle = if flip && axis == DVec3::Y { -angle } else { angle };
            rotations[joint] = DQuat::from_axis_angle(axis, angle);
        }
        let motion = clip(&skeleton, vec![DVec3::new(0.1, 0.9, 0.2)], rotations);
        let targets = positions(&motion);

        let clip = ik::solve(&skeleton, &targets, 30.0, &options(layout, TwistMode::Natural))
            .unwrap();
        let expected = world_rotations(&motion, 0);
        let recovered = world_rotations(&clip, 0);
        for joint in [PELVIS, LEFT_HIP, RIGHT_HIP, LEFT_KNEE, RIGHT_KNEE,
            LEFT_SHOULDER, RIGHT_SHOULDER, LEFT_ELBOW, RIGHT_ELBOW] {
            prop_assert!(
                same_rotation(recovered[joint], expected[joint]),
                "joint {joint}: {:?} != {:?}", recovered[joint], expected[joint]
            );
        }
        for (joint, _) in hinges {
            prop_assert!(same_rotation(clip.rotations()[joint], motion.rotations()[joint]));
        }
        prop_assert!(ik::position_error(&clip, &targets).unwrap().max < EPS);
    }

    /// With minimal twist, no joint with one child twists about its bone.
    #[test]
    fn minimal_twist_never_twists_one_child_joints(
        poses in prop::collection::vec(vector(1.2), 22),
    ) {
        let skeleton = SmplLayout::Body22.default_skeleton();
        let rotations = poses.iter().map(|v| DQuat::from_scaled_axis(*v)).collect();
        let targets = positions(&clip(&skeleton, vec![DVec3::ZERO], rotations));
        let options = options(SmplLayout::Body22, TwistMode::Minimal);
        let clip = ik::solve(&skeleton, &targets, 30.0, &options).unwrap();
        for joint in 0..skeleton.joint_count() {
            let children: Vec<usize> = skeleton.children(joint).collect();
            if let [child] = children[..] {
                let twist = twist_angle(clip.rotations()[joint], direction(&skeleton, child));
                prop_assert!(twist.abs() < 1e-6, "joint {joint}: {twist}");
            }
        }
    }

    /// Noise in the positions gives errors of the same order, not a
    /// breakdown.
    #[test]
    fn noisy_positions_give_small_errors(
        poses in prop::collection::vec(vector(1.0), 2 * 22),
        noise in prop::collection::vec(vector(0.002), 2 * 22),
    ) {
        let skeleton = SmplLayout::Body22.default_skeleton();
        let rotations = poses.iter().map(|v| DQuat::from_scaled_axis(*v)).collect();
        let motion = clip(&skeleton, vec![DVec3::ZERO; 2], rotations);
        let targets: Vec<DVec3> =
            positions(&motion).iter().zip(&noise).map(|(p, n)| *p + *n).collect();
        let fitted = ik::fit_skeleton(&skeleton, &targets).unwrap();
        let options = options(SmplLayout::Body22, TwistMode::Natural);
        let clip = ik::solve(&fitted, &targets, 30.0, &options).unwrap();
        let error = ik::position_error(&clip, &targets).unwrap();
        prop_assert!(error.max < 0.05 && error.mean < 0.01, "{error:?}");
    }
}
