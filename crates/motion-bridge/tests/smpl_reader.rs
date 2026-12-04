//! Tests for reading SMPL-family parameters and converting them to clips.

mod common;

use std::f64::consts::FRAC_PI_2;
use std::io::Cursor;

use common::{npy, npy_raw, npz, values};
use motion_bridge::glam::{DQuat, DVec3};
use motion_bridge::smpl::{DEFAULT_FPS, SmplError, SmplLayout, SmplOptions, SmplParams};
use motion_bridge::{ClipError, Joint, MotionClip, Skeleton, UpAxis, rotation};
use proptest::prelude::*;

fn read(bytes: Vec<u8>) -> Result<SmplParams, SmplError> {
    SmplParams::read(Cursor::new(bytes))
}

fn options() -> SmplOptions {
    SmplOptions::default()
}

fn assert_same_rotation(actual: DQuat, expected: DQuat) {
    assert!(
        actual.dot(expected).abs() > 1.0 - 1e-12,
        "expected {expected:?}, got {actual:?}"
    );
}

/// A three-frame, 24-joint SMPL archive with translation and frame rate.
fn smpl24_archive() -> Vec<u8> {
    npz(&[
        ("betas", npy(&[10], &[0.0; 10])),
        ("poses", npy(&[3, 72], &values(3 * 72, 1.0, 1))),
        ("trans", npy(&[3, 3], &values(9, 2.0, 2))),
        ("mocap_framerate", npy(&[], &[120.0])),
    ])
}

#[test]
fn reads_smpl_archives() {
    let params = read(smpl24_archive()).unwrap();
    assert_eq!(params.frame_count(), 3);
    assert_eq!(params.joint_count(), 24);
    assert_eq!(params.fps(), Some(120.0));
    assert_eq!(params.poses(), values(3 * 72, 1.0, 1));
    assert_eq!(params.translations(), Some(&values(9, 2.0, 2)[..]));
    assert_eq!(params.natural_layout(), SmplLayout::Smpl24);
}

#[test]
fn accepts_rotations_as_three_dimensional_arrays() {
    let poses = values(2 * 66, 1.0, 3);
    let flat = read(npz(&[("poses", npy(&[2, 66], &poses))])).unwrap();
    let nested = read(npz(&[("pose", npy(&[2, 22, 3], &poses))])).unwrap();
    assert_eq!(flat, nested);
    assert_eq!(nested.joint_count(), 22);
}

#[test]
fn joins_separate_root_and_body_rotations() {
    let root = values(2 * 3, 1.0, 4);
    let body = values(2 * 63, 1.0, 5);
    let split = read(npz(&[
        ("global_orient", npy(&[2, 3], &root)),
        ("body_pose", npy(&[2, 63], &body)),
        ("transl", npy(&[2, 3], &[0.0; 6])),
    ]))
    .unwrap();

    let mut joined = Vec::new();
    for frame in 0..2 {
        joined.extend_from_slice(&root[frame * 3..frame * 3 + 3]);
        joined.extend_from_slice(&body[frame * 63..frame * 63 + 63]);
    }
    assert_eq!(split.poses(), joined);
    assert_eq!(split.joint_count(), 22);
    assert!(split.translations().is_some());

    // AMASS SMPL-X files use other names and may nest the root.
    let amass = read(npz(&[
        ("root_orient", npy(&[2, 1, 3], &root)),
        ("pose_body", npy(&[2, 21, 3], &body)),
    ]))
    .unwrap();
    assert_eq!(amass.poses(), joined);

    // SMPL's own body_pose has 23 joints.
    let smpl = read(npz(&[
        ("global_orient", npy(&[1, 3], &root[..3])),
        ("body_pose", npy(&[1, 69], &values(69, 1.0, 6))),
    ]))
    .unwrap();
    assert_eq!(smpl.joint_count(), 24);
}

#[test]
fn keeps_the_body_joints_of_smpl_h_and_smpl_x() {
    for (joints, seed) in [(52, 7), (55, 8)] {
        let poses = values(2 * joints * 3, 1.0, seed);
        let params = read(npz(&[("poses", npy(&[2, joints * 3], &poses))])).unwrap();
        assert_eq!(params.joint_count(), joints);
        assert_eq!(params.natural_layout(), SmplLayout::Body22);

        let clip = params.to_clip(&options()).unwrap();
        assert_eq!(clip.skeleton().joint_count(), 22);
        let expected =
            rotation::quat_from_axis_angle(DVec3::from_slice(&poses[joints * 3 + 21 * 3..]));
        assert_same_rotation(clip.frame_rotations(1)[21], expected);
    }
}

#[test]
fn reads_single_arrays_from_npy_files() {
    let poses = values(4 * 66, 1.0, 9);
    let params = read(npy(&[4, 66], &poses)).unwrap();
    assert_eq!(params.frame_count(), 4);
    assert_eq!(params.fps(), None);
    assert_eq!(params.translations(), None);

    let clip = params.to_clip(&options()).unwrap();
    assert!((clip.fps() - DEFAULT_FPS).abs() < f64::EPSILON);
    assert!(clip.root_translations().iter().all(|t| *t == DVec3::ZERO));
}

#[test]
fn reads_a_single_frame_as_a_flat_array() {
    let params = read(npy(&[72], &values(72, 1.0, 10))).unwrap();
    assert_eq!((params.frame_count(), params.joint_count()), (1, 24));
}

#[test]
fn reports_missing_rotations_with_the_arrays_found() {
    let error = read(npz(&[
        ("betas", npy(&[10], &[0.0; 10])),
        ("trans", npy(&[1, 3], &[0.0; 3])),
    ]))
    .unwrap_err();
    assert!(matches!(error, SmplError::MissingPoses { .. }));
    let message = error.to_string();
    assert!(message.contains("`poses`"), "{message}");
    assert!(
        message.ends_with("the archive contains `betas`, `trans`"),
        "{message}"
    );

    // A root without a body is not enough.
    let error = read(npz(&[("global_orient", npy(&[1, 3], &[0.0; 3]))])).unwrap_err();
    assert!(matches!(error, SmplError::MissingPoses { .. }), "{error}");
}

#[test]
fn rejects_badly_shaped_arrays() {
    let cases = [
        npz(&[("poses", npy(&[2, 70], &[0.0; 140]))]),
        npz(&[("poses", npy(&[1, 1, 24, 3], &[0.0; 72]))]),
        npz(&[("poses", npy(&[0, 72], &[]))]),
        npz(&[("poses", npy(&[], &[0.0]))]),
        npz(&[
            ("poses", npy(&[1, 72], &[0.0; 72])),
            ("trans", npy(&[1, 2], &[0.0; 2])),
        ]),
        npz(&[
            ("poses", npy(&[1, 72], &[0.0; 72])),
            ("fps", npy(&[2], &[30.0, 30.0])),
        ]),
        npz(&[
            ("global_orient", npy(&[1, 2], &[0.0; 2])),
            ("body_pose", npy(&[1, 63], &[0.0; 63])),
        ]),
        npz(&[
            ("global_orient", npy(&[1, 3], &[0.0; 3])),
            ("body_pose", npy(&[1, 62], &[0.0; 62])),
        ]),
    ];
    for (index, bytes) in cases.into_iter().enumerate() {
        let error = read(bytes).unwrap_err();
        assert!(
            matches!(error, SmplError::BadShape { .. }),
            "case {index}: {error}"
        );
    }
}

#[test]
fn shape_errors_name_the_array() {
    let error = read(npz(&[("poses", npy(&[2, 70], &[0.0; 140]))])).unwrap_err();
    assert_eq!(
        error.to_string(),
        "`poses` has shape [2, 70], but expected [frames, joints * 3] or [frames, joints, 3]"
    );
}

#[test]
fn rejects_frame_count_mismatches() {
    let error = read(npz(&[
        ("poses", npy(&[2, 72], &[0.0; 144])),
        ("trans", npy(&[3, 3], &[0.0; 9])),
    ]))
    .unwrap_err();
    assert_eq!(
        error.to_string(),
        "`trans` has 3 frames, but the rotations have 2"
    );

    let error = read(npz(&[
        ("global_orient", npy(&[2, 3], &[0.0; 6])),
        ("body_pose", npy(&[1, 63], &[0.0; 63])),
    ]))
    .unwrap_err();
    assert!(
        matches!(error, SmplError::FrameCountMismatch { ref name, expected: 2, actual: 1 } if name == "body_pose"),
        "{error}"
    );
}

#[test]
fn rejects_unsupported_joint_counts() {
    let error = read(npy(&[1, 69], &[0.0; 69])).unwrap_err();
    assert!(matches!(
        error,
        SmplError::UnsupportedJointCount { count: 23 }
    ));
    assert_eq!(
        error.to_string(),
        "23 joints per frame is not a supported layout; \
         expected 22 (body), 24 (SMPL), 52 (SMPL-H) or 55 (SMPL-X)"
    );
}

#[test]
fn rejects_non_finite_values() {
    let mut poses = vec![0.0; 3 * 66];
    poses[66 + 5] = f64::NAN;
    let error = SmplParams::new(poses, 22, None, None).unwrap_err();
    assert!(matches!(
        error,
        SmplError::NonFinite {
            name: "poses",
            frame: 1
        }
    ));

    let mut translations = vec![0.0; 9];
    translations[8] = f64::INFINITY;
    let error = SmplParams::new(vec![0.0; 3 * 66], 22, Some(translations), None).unwrap_err();
    assert_eq!(
        error.to_string(),
        "`translations` contains a value that is not finite at frame 2"
    );
}

#[test]
fn validates_raw_arrays() {
    assert!(matches!(
        SmplParams::new(Vec::new(), 22, None, None),
        Err(SmplError::BadLength { length: 0, .. })
    ));
    assert!(matches!(
        SmplParams::new(vec![0.0; 67], 22, None, None),
        Err(SmplError::BadLength {
            length: 67,
            multiple: 66,
            ..
        })
    ));
    assert!(matches!(
        SmplParams::new(vec![0.0; 66], 22, Some(vec![0.0; 6]), None),
        Err(SmplError::FrameCountMismatch { .. })
    ));
    for fps in [0.0, -1.0, f64::NAN] {
        assert!(matches!(
            SmplParams::new(vec![0.0; 66], 22, None, Some(fps)),
            Err(SmplError::InvalidFps { .. })
        ));
    }
}

#[test]
fn explains_pickled_npy_files() {
    let error = read(npy_raw("|O", &[], &[0x80, 0x04])).unwrap_err();
    assert!(matches!(error, SmplError::Pickled));
    assert!(error.to_string().contains("numpy.savez"), "{error}");
}

#[test]
fn rejects_files_that_are_not_numpy() {
    for bytes in [b"".to_vec(), b"hello world".to_vec(), b"\x93NUM".to_vec()] {
        assert!(matches!(read(bytes), Err(SmplError::UnknownFormat)));
    }
}

#[test]
fn reports_missing_files() {
    let error = SmplParams::read_file("does/not/exist.npz").unwrap_err();
    assert!(
        matches!(&error, SmplError::Io(io) if io.kind() == std::io::ErrorKind::NotFound),
        "{error:?}"
    );
}

#[test]
fn converts_axis_angle_rotations() {
    let mut poses = vec![0.0; 2 * 72];
    // Frame 1: left knee bent a quarter turn about X.
    poses[72 + 4 * 3] = FRAC_PI_2;
    let params = SmplParams::new(poses, 24, None, None).unwrap();
    let clip = params.to_clip(&options()).unwrap();

    assert_eq!(clip.skeleton(), &SmplLayout::Smpl24.default_skeleton());
    assert_same_rotation(clip.frame_rotations(0)[4], DQuat::IDENTITY);
    assert_same_rotation(
        clip.frame_rotations(1)[4],
        DQuat::from_rotation_x(FRAC_PI_2),
    );
}

#[test]
fn layout_option_selects_the_joints() {
    let params = read(smpl24_archive()).unwrap();
    let mut body = options();
    body.layout = Some(SmplLayout::Body22);
    assert_eq!(params.to_clip(&body).unwrap().skeleton().joint_count(), 22);

    let body_only = SmplParams::new(vec![0.0; 66], 22, None, None).unwrap();
    let mut full = options();
    full.layout = Some(SmplLayout::Smpl24);
    let error = body_only.to_clip(&full).unwrap_err();
    assert_eq!(
        error.to_string(),
        "the smpl24 layout needs data with 24 joints, but the data has 22"
    );
}

#[test]
fn frame_rate_comes_from_options_then_file_then_default() {
    let from_file = SmplParams::new(vec![0.0; 66], 22, None, Some(30.0)).unwrap();
    let without = SmplParams::new(vec![0.0; 66], 22, None, None).unwrap();
    let mut override_fps = options();
    override_fps.fps = Some(60.0);

    let fps = |params: &SmplParams, options: &SmplOptions| params.to_clip(options).unwrap().fps();
    assert!((fps(&from_file, &override_fps) - 60.0).abs() < f64::EPSILON);
    assert!((fps(&from_file, &options()) - 30.0).abs() < f64::EPSILON);
    assert!((fps(&without, &options()) - DEFAULT_FPS).abs() < f64::EPSILON);

    let mut invalid = options();
    invalid.fps = Some(0.0);
    assert!(matches!(
        without.to_clip(&invalid),
        Err(SmplError::Clip(ClipError::InvalidFps { .. }))
    ));
}

#[test]
fn z_up_data_is_turned_upright() {
    let mut poses = vec![0.0; 66];
    poses[..3].copy_from_slice(&[0.3, -0.2, 0.1]);
    let params = SmplParams::new(poses.clone(), 22, Some(vec![1.0, 2.0, 3.0]), None).unwrap();
    let mut z_up = options();
    z_up.up_axis = UpAxis::Z;
    let clip = params.to_clip(&z_up).unwrap();

    // (x, y, z) in Z-up becomes (x, z, -y) in Y-up.
    assert!(clip.root_translations()[0].abs_diff_eq(DVec3::new(1.0, 3.0, -2.0), 1e-12));
    let root = rotation::quat_from_axis_angle(DVec3::new(0.3, -0.2, 0.1));
    assert_same_rotation(
        clip.frame_rotations(0)[0],
        DQuat::from_rotation_x(-FRAC_PI_2) * root,
    );
    // Other joints are unaffected.
    assert_same_rotation(clip.frame_rotations(0)[5], DQuat::IDENTITY);
}

/// A copy of the default body skeleton with different names and a raised
/// root.
fn renamed_skeleton() -> Skeleton {
    let joints = SmplLayout::Body22
        .default_skeleton()
        .into_joints()
        .into_iter()
        .enumerate()
        .map(|(index, joint)| {
            let offset = if index == 0 {
                DVec3::new(0.0, 0.9, 0.0)
            } else {
                joint.offset * 1.1
            };
            Joint::new(format!("Bone{index}"), joint.parent, offset)
        })
        .collect();
    Skeleton::new(joints).unwrap()
}

#[test]
fn uses_a_supplied_skeleton() {
    let params = SmplParams::new(vec![0.0; 66], 22, None, None).unwrap();
    let mut custom = options();
    custom.skeleton = Some(renamed_skeleton());
    let clip = params.to_clip(&custom).unwrap();
    assert_eq!(clip.skeleton(), &renamed_skeleton());
    assert_eq!(clip.joint_positions(0), renamed_skeleton().rest_positions());
}

#[test]
fn layout_follows_a_supplied_skeleton_unless_chosen() {
    let full_data = read(smpl24_archive()).unwrap();
    let mut body_skeleton = options();
    body_skeleton.skeleton = Some(renamed_skeleton());
    let clip = full_data.to_clip(&body_skeleton).unwrap();
    assert_eq!(clip.skeleton().joint_count(), 22);

    // An explicit layout wins, and then the skeleton must match it.
    let mut both = body_skeleton.clone();
    both.layout = Some(SmplLayout::Smpl24);
    assert!(matches!(
        full_data.to_clip(&both),
        Err(SmplError::SkeletonMismatch {
            layout: SmplLayout::Smpl24,
            ..
        })
    ));

    // A 24-joint skeleton needs 24-joint data.
    let body_data = SmplParams::new(vec![0.0; 66], 22, None, None).unwrap();
    let mut full_skeleton = options();
    full_skeleton.skeleton = Some(SmplLayout::Smpl24.default_skeleton());
    assert!(matches!(
        body_data.to_clip(&full_skeleton),
        Err(SmplError::LayoutMismatch { joints: 22, .. })
    ));
}

#[test]
fn rejects_a_skeleton_that_does_not_match_the_layout() {
    let params = SmplParams::new(vec![0.0; 66], 22, None, None).unwrap();

    let mut wrong_count = options();
    wrong_count.layout = Some(SmplLayout::Body22);
    wrong_count.skeleton = Some(SmplLayout::Smpl24.default_skeleton());
    assert_eq!(
        params.to_clip(&wrong_count).unwrap_err().to_string(),
        "the skeleton does not match the body22 layout: it has 24 joints instead of 22"
    );

    let mut joints = renamed_skeleton().into_joints();
    joints[4].parent = Some(2);
    let mut wrong_tree = options();
    wrong_tree.skeleton = Some(Skeleton::new(joints).unwrap());
    assert_eq!(
        params.to_clip(&wrong_tree).unwrap_err().to_string(),
        "the skeleton does not match the body22 layout: joint `Bone4` (SMPL `left_knee`) \
         should have parent left_hip, but has right_hip"
    );
}

fn positions(clip: &MotionClip) -> Vec<Vec<DVec3>> {
    (0..clip.frame_count())
        .map(|frame| clip.joint_positions(frame))
        .collect()
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn z_up_conversion_rotates_the_whole_body(
        poses in prop::collection::vec(-3.0..3.0f64, 2 * 66),
        translations in prop::collection::vec(-2.0..2.0f64, 2 * 3),
        raised_root in any::<bool>(),
    ) {
        let params = SmplParams::new(poses, 22, Some(translations), None).unwrap();
        let mut y_up = options();
        if raised_root {
            y_up.skeleton = Some(renamed_skeleton());
        }
        let mut z_up = y_up.clone();
        z_up.up_axis = UpAxis::Z;

        let turn = UpAxis::Z.to_y_up();
        let upright = positions(&params.to_clip(&y_up).unwrap());
        let converted = positions(&params.to_clip(&z_up).unwrap());
        for (frame_y, frame_z) in upright.iter().zip(&converted) {
            for (y, z) in frame_y.iter().zip(frame_z) {
                prop_assert!((turn * *y).abs_diff_eq(*z, 1e-9), "{y:?} vs {z:?}");
            }
        }
    }
}
