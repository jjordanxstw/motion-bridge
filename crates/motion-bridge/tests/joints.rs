//! Tests for reading joint positions and converting them to clips.

mod common;

use std::io::Cursor;
use std::path::PathBuf;

use common::{npy, npy_raw, npz, values};
use motion_bridge::glam::{DQuat, DVec3};
use motion_bridge::ik::{self, BoneAim, IkError, IkOptions, TwistMode};
use motion_bridge::joints::{self, BoneLengths, JointPositions, JointsError, JointsOptions};
use motion_bridge::smpl::{DEFAULT_FPS, JOINT_NAMES, SmplLayout};
use motion_bridge::{Joint, MotionClip, Skeleton, UpAxis};

const EPS: f64 = 1e-9;

fn read(bytes: Vec<u8>) -> Result<JointPositions, JointsError> {
    JointPositions::read(Cursor::new(bytes))
}

fn options() -> JointsOptions {
    JointsOptions::default()
}

/// Flattens positions into the numbers stored in a NumPy array.
fn flatten(positions: &[DVec3]) -> Vec<f64> {
    positions.iter().flat_map(DVec3::to_array).collect()
}

/// A clip of `frames` deterministic pseudo-random poses on `skeleton`, with
/// the left knee bent so that the hip's twist shows.
fn motion(skeleton: &Skeleton, frames: usize, seed: u64) -> MotionClip {
    let joints = skeleton.joint_count();
    let mut rotations: Vec<DQuat> = values(frames * joints * 3, 0.8, seed)
        .chunks_exact(3)
        .map(|v| DQuat::from_scaled_axis(DVec3::from_slice(v)))
        .collect();
    // In SMPL skeletons, joint 1 is the left hip and joint 4 its knee.
    for frame in (0..frames).filter(|_| joints > 4) {
        rotations[frame * joints + 1] = DQuat::from_rotation_x(-0.5) * DQuat::from_rotation_y(0.4);
        rotations[frame * joints + 4] = DQuat::from_rotation_x(1.2);
    }
    let translations = values(frames * 3, 1.0, seed + 1)
        .chunks_exact(3)
        .map(DVec3::from_slice)
        .collect();
    MotionClip::new(skeleton.clone(), 30.0, translations, rotations).unwrap()
}

/// World positions of every joint in every frame.
fn positions(clip: &MotionClip) -> Vec<DVec3> {
    (0..clip.frame_count())
        .flat_map(|frame| clip.joint_positions(frame))
        .collect()
}

fn body22_positions(frames: usize) -> Vec<DVec3> {
    positions(&motion(&SmplLayout::Body22.default_skeleton(), frames, 7))
}

#[test]
fn reads_npy_arrays_of_positions() {
    let expected = body22_positions(3);
    let data = read(npy(&[3, 22, 3], &flatten(&expected))).unwrap();
    assert_eq!(data.frame_count(), 3);
    assert_eq!(data.joint_count(), 22);
    assert_eq!(data.fps(), None);
    assert_eq!(data.positions(), expected.as_slice());
    assert_eq!(data.natural_layout(), Some(SmplLayout::Body22));
}

#[test]
fn accepts_flat_and_batched_arrays() {
    let flat = flatten(&body22_positions(3));
    let nested = read(npy(&[3, 22, 3], &flat)).unwrap();
    assert_eq!(read(npy(&[3, 66], &flat)).unwrap(), nested);
    assert_eq!(read(npy(&[1, 3, 22, 3], &flat)).unwrap(), nested);
}

#[test]
fn reads_archives_with_a_frame_rate() {
    let flat = flatten(&body22_positions(2));
    for (name, fps_name) in [
        ("joints", "fps"),
        ("joint_positions", "mocap_framerate"),
        ("positions", "frame_rate"),
    ] {
        let bytes = npz(&[
            ("text", npy(&[1], &[0.0])),
            (name, npy(&[2, 22, 3], &flat)),
            (fps_name, npy(&[], &[30.0])),
        ]);
        let data = read(bytes).unwrap();
        assert_eq!(data.frame_count(), 2, "{name}");
        assert_eq!(data.fps(), Some(30.0), "{fps_name}");
    }
}

#[test]
fn explains_arrays_with_several_motions() {
    let error = read(npy(&[2, 3, 22, 3], &vec![0.0; 2 * 3 * 66])).unwrap_err();
    assert!(
        matches!(&error, JointsError::SeveralMotions { count: 2, .. }),
        "{error:?}"
    );
    assert_eq!(
        error.to_string(),
        "`array` holds 2 motions (shape [2, frames, joints, 3]); save one of them, for example array[0]"
    );
}

#[test]
fn explains_arrays_with_time_last() {
    let error = read(npy(&[22, 3, 40], &vec![0.0; 22 * 3 * 40])).unwrap_err();
    assert!(matches!(&error, JointsError::TimeLast { .. }), "{error:?}");
    let message = error.to_string();
    assert!(message.contains("[22, 3, 40]"), "{message}");
    assert!(
        message.contains("numpy.transpose(array, (2, 0, 1))"),
        "{message}"
    );
}

#[test]
fn rejects_other_shapes() {
    for shape in [
        vec![],
        vec![6],
        vec![3, 22, 2],
        vec![0, 22, 3],
        vec![3, 0, 3],
        vec![3, 65],
        vec![3, 0],
        vec![1, 1, 1, 1, 3],
    ] {
        let count: usize = shape.iter().product();
        let error = read(npy(&shape, &vec![0.0; count])).unwrap_err();
        assert!(
            matches!(&error, JointsError::BadShape { .. }),
            "{shape:?}: {error:?}"
        );
    }
    let error = read(npy(&[3, 22, 2], &[0.0; 132])).unwrap_err();
    assert_eq!(
        error.to_string(),
        "`array` has shape [3, 22, 2], but expected [frames, joints, 3] or [frames, joints * 3]"
    );
}

#[test]
fn lists_the_arrays_when_no_positions_are_found() {
    let bytes = npz(&[
        ("poses", npy(&[1, 72], &[0.0; 72])),
        ("trans", npy(&[1, 3], &[0.0; 3])),
    ]);
    let error = read(bytes).unwrap_err();
    assert!(matches!(&error, JointsError::MissingPositions { found } if found.len() == 2));
    assert_eq!(
        error.to_string(),
        "no joint positions found: expected an array named `joints`, `joint_positions` or \
         `positions`; the archive contains `poses`, `trans`"
    );
}

#[test]
fn checks_the_frame_rate_in_archives() {
    let flat = flatten(&body22_positions(1));
    let bytes = npz(&[
        ("joints", npy(&[1, 22, 3], &flat)),
        ("fps", npy(&[2], &[30.0, 60.0])),
    ]);
    assert!(matches!(read(bytes), Err(JointsError::BadShape { name, .. }) if name == "fps"));
    let bytes = npz(&[
        ("joints", npy(&[1, 22, 3], &flat)),
        ("fps", npy(&[], &[-5.0])),
    ]);
    let error = read(bytes).unwrap_err();
    assert!(matches!(error, JointsError::InvalidFps { fps } if (fps + 5.0).abs() < EPS));
}

#[test]
fn rejects_positions_that_are_not_finite() {
    let mut flat = flatten(&body22_positions(2));
    flat[(22 + 5) * 3 + 1] = f64::INFINITY;
    let error = read(npy(&[2, 22, 3], &flat)).unwrap_err();
    assert!(
        matches!(error, JointsError::NonFinite { frame: 1, joint: 5 }),
        "{error:?}"
    );
    assert_eq!(
        error.to_string(),
        "the position of joint 5 at frame 1 is not finite"
    );
}

#[test]
fn rejects_files_that_are_not_numeric_numpy_data() {
    assert!(matches!(
        read(b"not numpy".to_vec()),
        Err(JointsError::UnknownFormat)
    ));
    assert!(matches!(read(Vec::new()), Err(JointsError::UnknownFormat)));
    let pickled = npy_raw("|O", &[1], &[0; 8]);
    let error = read(pickled).unwrap_err();
    assert!(matches!(error, JointsError::Pickled), "{error:?}");
    assert!(error.to_string().contains("numpy.save"));
    let missing = JointPositions::read_file("no-such-file.npy").unwrap_err();
    assert!(matches!(&missing, JointsError::Io(io) if io.kind() == std::io::ErrorKind::NotFound));
}

#[test]
fn checks_raw_positions() {
    assert!(matches!(
        JointPositions::new(vec![DVec3::ZERO; 22], 0, None),
        Err(JointsError::PositionCount {
            count: 22,
            joints: 0
        })
    ));
    let error = JointPositions::new(vec![DVec3::ZERO; 23], 22, None).unwrap_err();
    assert_eq!(
        error.to_string(),
        "23 positions are not a whole number of frames of 22 joints"
    );
    assert!(JointPositions::new(Vec::new(), 22, None).is_err());
    assert!(matches!(
        JointPositions::new(vec![DVec3::ZERO; 22], 22, Some(0.0)),
        Err(JointsError::InvalidFps { .. })
    ));
}

#[test]
fn converts_positions_into_a_clip_that_reproduces_them() {
    for layout in [SmplLayout::Body22, SmplLayout::Smpl24] {
        let expected = positions(&motion(&layout.default_skeleton(), 4, 3));
        let data = JointPositions::new(expected.clone(), layout.joint_count(), None).unwrap();
        let (clip, error) = data.to_clip_with_error(&options()).unwrap();
        assert!(error.max < EPS, "{layout}: {error:?}");
        assert_eq!(clip.frame_count(), 4);
        assert!((clip.fps() - DEFAULT_FPS).abs() < f64::EPSILON);
        let names: Vec<&str> = clip
            .skeleton()
            .joints()
            .iter()
            .map(|j| j.name.as_str())
            .collect();
        assert_eq!(names, layout.joint_names());
        for (actual, expected) in positions(&clip).iter().zip(&expected) {
            assert!(
                actual.abs_diff_eq(*expected, EPS),
                "{actual:?} != {expected:?}"
            );
        }
    }
}

#[test]
fn takes_the_frame_rate_from_the_options_then_the_file() {
    let expected = body22_positions(2);
    let from_file = JointPositions::new(expected.clone(), 22, Some(60.0)).unwrap();
    assert!((from_file.to_clip(&options()).unwrap().fps() - 60.0).abs() < f64::EPSILON);
    let mut options = options();
    options.fps = Some(12.5);
    assert!((from_file.to_clip(&options).unwrap().fps() - 12.5).abs() < f64::EPSILON);
}

#[test]
fn a_layout_keeps_the_first_joints() {
    // 22 body joints followed by 30 hand joints, as in SMPL-H output.
    let body = body22_positions(2);
    let mut with_hands = Vec::new();
    for frame in body.chunks_exact(22) {
        with_hands.extend_from_slice(frame);
        with_hands.extend(std::iter::repeat_n(DVec3::new(9.0, 9.0, 9.0), 30));
    }
    let data = JointPositions::new(with_hands, 52, None).unwrap();

    let error = data.to_clip(&options()).unwrap_err();
    assert!(
        matches!(error, JointsError::UnknownLayout { joints: 52 }),
        "{error:?}"
    );
    assert!(
        error
            .to_string()
            .starts_with("52 joints per frame is not a known layout")
    );

    let mut options = options();
    options.layout = Some(SmplLayout::Body22);
    let (clip, error) = data.to_clip_with_error(&options).unwrap();
    assert_eq!(clip.skeleton().joint_count(), 22);
    assert!(error.max < EPS, "{error:?}");
}

#[test]
fn a_layout_needs_enough_joints() {
    let data = JointPositions::new(body22_positions(1), 22, None).unwrap();
    let mut options = options();
    options.layout = Some(SmplLayout::Smpl24);
    let error = data.to_clip(&options).unwrap_err();
    assert!(matches!(
        error,
        JointsError::TooFewJoints {
            layout: SmplLayout::Smpl24,
            joints: 22
        }
    ));
    assert_eq!(
        error.to_string(),
        "the smpl24 layout needs 24 joints, but the data has 22"
    );
}

#[test]
fn a_skeleton_can_have_any_tree() {
    let skeleton = Skeleton::new(vec![
        Joint::new("root", None, DVec3::ZERO),
        Joint::new("mid", Some(0), DVec3::new(0.0, 0.3, 0.0)),
        Joint::new("tip", Some(1), DVec3::new(0.0, 0.2, 0.0)),
        Joint::new("side", Some(0), DVec3::new(0.2, 0.0, 0.0)),
    ])
    .unwrap();
    let expected = positions(&motion(&skeleton, 3, 11));
    let data = JointPositions::new(expected, 4, None).unwrap();
    let mut options = options();
    options.skeleton = Some(skeleton.clone());
    let (clip, error) = data.to_clip_with_error(&options).unwrap();
    assert_eq!(clip.skeleton().joints()[2].name, "tip");
    assert!(error.max < EPS, "{error:?}");

    let other = JointPositions::new(body22_positions(1), 22, None).unwrap();
    let error = other.to_clip(&options).unwrap_err();
    assert_eq!(
        error.to_string(),
        "the skeleton does not match: it has 4 joints, but the data has 22"
    );
}

#[test]
fn a_skeleton_must_match_the_layout() {
    let data = JointPositions::new(body22_positions(1), 22, None).unwrap();
    let mut options = options();
    options.layout = Some(SmplLayout::Body22);
    options.skeleton = Some(SmplLayout::Smpl24.default_skeleton());
    let error = data.to_clip(&options).unwrap_err();
    assert!(
        matches!(&error, JointsError::SkeletonMismatch { reason } if reason.contains("24 joints instead of 22"))
    );
}

#[test]
fn converts_z_up_data() {
    let y_up = body22_positions(2);
    let to_z_up = UpAxis::Z.to_y_up().conjugate();
    let z_up: Vec<DVec3> = y_up.iter().map(|p| to_z_up * *p).collect();
    let data = JointPositions::new(z_up, 22, None).unwrap();
    let mut options = options();
    options.up_axis = UpAxis::Z;
    let clip = data.to_clip(&options).unwrap();
    for (actual, expected) in positions(&clip).iter().zip(&y_up) {
        assert!(
            actual.abs_diff_eq(*expected, EPS),
            "{actual:?} != {expected:?}"
        );
    }
}

#[test]
fn bone_lengths_can_come_from_the_skeleton() {
    let template = SmplLayout::Body22.default_skeleton();
    let joints = template
        .joints()
        .iter()
        .map(|joint| Joint::new(joint.name.clone(), joint.parent, joint.offset * 1.2))
        .collect();
    let taller = Skeleton::new(joints).unwrap();
    let data = JointPositions::new(positions(&motion(&taller, 2, 5)), 22, None).unwrap();

    let (fitted, error) = data.to_clip_with_error(&options()).unwrap();
    assert!(error.max < EPS, "{error:?}");
    assert!(
        fitted.skeleton().joints()[4]
            .offset
            .abs_diff_eq(taller.joints()[4].offset, EPS)
    );

    let mut options = options();
    options.bone_lengths = BoneLengths::FromSkeleton;
    let (kept, error) = data.to_clip_with_error(&options).unwrap();
    assert_eq!(kept.skeleton(), &template);
    assert!(error.max > 0.05, "{error:?}");
    // Bones still point the right way.
    let clip_positions = positions(&kept);
    let data_positions = data.positions();
    let bone = |p: &[DVec3]| (p[4] - p[1]).normalize();
    assert!(bone(&clip_positions[..22]).abs_diff_eq(bone(&data_positions[..22]), EPS));
}

#[test]
fn bones_measured_in_the_data_reach_for_the_positions() {
    // The same poses in two frames, with bones 10% longer in the second.
    let template = SmplLayout::Body22.default_skeleton();
    let joints = template
        .joints()
        .iter()
        .map(|joint| Joint::new(joint.name.clone(), joint.parent, joint.offset * 1.1))
        .collect();
    let longer = Skeleton::new(joints).unwrap();
    let mut targets = positions(&motion(&template, 1, 3));
    targets.extend(positions(&motion(&longer, 1, 3)));
    let data = JointPositions::new(targets.clone(), 22, None).unwrap();

    let (clip, error) = data.to_clip_with_error(&options()).unwrap();
    let solve = |aim: BoneAim| {
        let mut ik_options = IkOptions::default();
        ik_options.hinges = SmplLayout::Body22.hinges();
        ik_options.aim = aim;
        let solved = ik::solve(clip.skeleton(), &targets, DEFAULT_FPS, &ik_options).unwrap();
        ik::position_error(&solved, &targets).unwrap()
    };
    let reached = solve(BoneAim::Reach);
    let copied = solve(BoneAim::Direction);
    assert!(
        (error.mean - reached.mean).abs() < EPS,
        "{error:?} vs {reached:?}"
    );
    assert!(error.mean < copied.mean, "{error:?} vs {copied:?}");
}

#[test]
fn the_twist_mode_is_passed_on() {
    let data = JointPositions::new(body22_positions(1), 22, None).unwrap();
    let natural = data.to_clip(&options()).unwrap();
    let mut options = options();
    options.twist = TwistMode::Minimal;
    let minimal = data.to_clip(&options).unwrap();
    let hip = |clip: &MotionClip| clip.rotations()[1];
    let expected = DQuat::from_rotation_x(-0.5) * DQuat::from_rotation_y(0.4);
    assert!(hip(&natural).angle_between(expected) < 1e-6);
    assert!(hip(&minimal).angle_between(expected) > 0.1);
}

#[test]
fn hinges_follow_the_tree_not_the_names() {
    let joints = SmplLayout::Body22
        .default_skeleton()
        .into_joints()
        .into_iter()
        .enumerate()
        .map(|(index, joint)| Joint::new(format!("j{index}"), joint.parent, joint.offset))
        .collect();
    let renamed = Skeleton::new(joints).unwrap();
    let data = JointPositions::new(body22_positions(1), 22, None).unwrap();
    let mut options = options();
    options.skeleton = Some(renamed);
    let clip = data.to_clip(&options).unwrap();
    assert_eq!(clip.skeleton().joints()[1].name, "j1");
    let expected = DQuat::from_rotation_x(-0.5) * DQuat::from_rotation_y(0.4);
    assert!(clip.rotations()[1].angle_between(expected) < 1e-6);
    assert_eq!(JOINT_NAMES[1], "left_hip");
}

#[test]
fn reports_errors_from_inverse_kinematics() {
    let data = JointPositions::new(body22_positions(1), 22, None).unwrap();
    let mut options = options();
    options.fps = Some(-1.0);
    let error = data.to_clip(&options).unwrap_err();
    assert!(
        matches!(error, JointsError::Ik(IkError::Clip(_))),
        "{error:?}"
    );
}

#[test]
fn reads_and_converts_a_file() {
    let directory = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("joints");
    std::fs::create_dir_all(&directory).unwrap();
    let path = directory.join("walk.npy");
    let expected = body22_positions(3);
    std::fs::write(&path, npy(&[3, 22, 3], &flatten(&expected))).unwrap();
    let clip = joints::read_file(&path, &options()).unwrap();
    assert_eq!(clip.frame_count(), 3);
    for (actual, expected) in positions(&clip).iter().zip(&expected) {
        assert!(actual.abs_diff_eq(*expected, EPS));
    }
}
