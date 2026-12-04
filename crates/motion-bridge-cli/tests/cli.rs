//! End-to-end checks for the `motion-bridge` binary.

use std::fs;
use std::io::{Cursor, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use motion_bridge::Skeleton;
use motion_bridge::smpl::SmplLayout;
use zip::ZipWriter;
use zip::write::SimpleFileOptions;

fn motion_bridge() -> Command {
    Command::new(env!("CARGO_BIN_EXE_motion-bridge"))
}

/// Returns an empty directory for one test.
fn scratch(test: &str) -> PathBuf {
    let directory = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join("cli")
        .join(test);
    let _ = fs::remove_dir_all(&directory);
    fs::create_dir_all(&directory).unwrap();
    directory
}

fn run(args: &[&str], directory: &Path) -> Output {
    motion_bridge()
        .args(args)
        .current_dir(directory)
        .output()
        .expect("failed to run binary")
}

fn stdout(output: &Output) -> String {
    String::from_utf8(output.stdout.clone()).expect("stdout is not UTF-8")
}

fn stderr(output: &Output) -> String {
    String::from_utf8(output.stderr.clone()).expect("stderr is not UTF-8")
}

/// Builds a little-endian `float64` `.npy` file.
fn npy(shape: &[usize], data: &[f64]) -> Vec<u8> {
    let dims: Vec<String> = shape.iter().map(ToString::to_string).collect();
    let shape = match dims.len() {
        1 => format!("({},)", dims[0]),
        _ => format!("({})", dims.join(", ")),
    };
    let mut header = format!("{{'descr': '<f8', 'fortran_order': False, 'shape': {shape}, }}");
    while (10 + header.len() + 1) % 64 != 0 {
        header.push(' ');
    }
    header.push('\n');
    let mut bytes = b"\x93NUMPY\x01\x00".to_vec();
    bytes.extend(u16::try_from(header.len()).unwrap().to_le_bytes());
    bytes.extend(header.bytes());
    bytes.extend(data.iter().flat_map(|v| v.to_le_bytes()));
    bytes
}

fn npz(entries: &[(&str, Vec<u8>)]) -> Vec<u8> {
    let mut writer = ZipWriter::new(Cursor::new(Vec::new()));
    for (name, bytes) in entries {
        writer
            .start_file(format!("{name}.npy"), SimpleFileOptions::default())
            .unwrap();
        writer.write_all(bytes).unwrap();
    }
    writer.finish().unwrap().into_inner()
}

/// Writes `walk.npz`: three frames of 24-joint SMPL data at 30 fps that
/// move the root along +Z (or +Y when read as Z-up data).
fn write_walk(directory: &Path) {
    let mut poses = vec![0.0; 3 * 72];
    poses[72 + 4 * 3] = 0.5;
    let trans = [0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 1.0];
    let bytes = npz(&[
        ("poses", npy(&[3, 72], &poses)),
        ("trans", npy(&[3, 3], &trans)),
        ("mocap_framerate", npy(&[], &[30.0])),
    ]);
    fs::write(directory.join("walk.npz"), bytes).unwrap();
}

fn count_joints(bvh: &str) -> usize {
    bvh.lines()
        .filter(|line| {
            let line = line.trim_start();
            line.starts_with("ROOT ") || line.starts_with("JOINT ")
        })
        .count()
}

fn first_frame(bvh: &str) -> Vec<f64> {
    let line = bvh
        .lines()
        .skip_while(|line| !line.starts_with("Frame Time:"))
        .nth(1)
        .expect("no frames");
    line.split(' ').map(|v| v.parse().unwrap()).collect()
}

#[test]
fn prints_version() {
    let output = motion_bridge()
        .arg("--version")
        .output()
        .expect("failed to run binary");

    assert!(output.status.success());
    assert_eq!(
        stdout(&output).trim(),
        format!("motion-bridge {}", motion_bridge::VERSION)
    );
}

#[test]
fn rejects_unknown_arguments() {
    let output = motion_bridge()
        .arg("--not-a-flag")
        .output()
        .expect("failed to run binary");

    assert!(!output.status.success());
}

#[test]
fn help_lists_the_subcommands() {
    let output = motion_bridge().arg("--help").output().unwrap();
    let text = stdout(&output);
    assert!(
        text.contains("convert") && text.contains("skeleton"),
        "{text}"
    );
}

#[test]
fn converts_smpl_to_bvh() {
    let directory = scratch("converts_smpl_to_bvh");
    write_walk(&directory);
    let output = run(&["convert", "walk.npz", "-o", "walk.bvh"], &directory);
    assert!(output.status.success(), "{}", stderr(&output));

    let bvh = fs::read_to_string(directory.join("walk.bvh")).unwrap();
    assert!(bvh.starts_with("HIERARCHY\nROOT pelvis\n"));
    assert!(bvh.contains("\nFrames: 3\nFrame Time: 0.03333333333333333\n"));
    assert_eq!(count_joints(&bvh), 24);
    assert_eq!(
        stderr(&output),
        "wrote `walk.bvh`: 3 frames at 30 fps, 24 joints\n"
    );
}

#[test]
fn derives_the_output_path_from_the_input() {
    let directory = scratch("derives_the_output_path_from_the_input");
    write_walk(&directory);
    let output = run(
        &["convert", "walk.npz", "--to", "bvh", "--quiet"],
        &directory,
    );
    assert!(output.status.success(), "{}", stderr(&output));
    assert!(directory.join("walk.bvh").exists());
    assert_eq!(stderr(&output), "");
}

#[test]
fn needs_an_output_format() {
    let directory = scratch("needs_an_output_format");
    write_walk(&directory);

    let output = run(&["convert", "walk.npz", "-o", "walk.txt"], &directory);
    assert_eq!(output.status.code(), Some(1));
    assert_eq!(
        stderr(&output),
        "error: cannot tell the output format from `walk.txt`; \
         pass --to or use a .bvh or .glb file name\n"
    );

    let output = run(&["convert", "walk.npz"], &directory);
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("no output format given"));
}

#[test]
fn reports_unreadable_input_with_its_cause() {
    let directory = scratch("reports_unreadable_input_with_its_cause");
    let output = run(&["convert", "missing.npz", "-o", "out.bvh"], &directory);
    assert_eq!(output.status.code(), Some(1));
    let message = stderr(&output);
    assert!(
        message
            .starts_with("error: failed to read SMPL parameters from `missing.npz`\n  caused by: "),
        "{message}"
    );

    fs::write(
        directory.join("bad.npz"),
        npz(&[("poses", npy(&[2, 70], &[0.0; 140]))]),
    )
    .unwrap();
    let output = run(&["convert", "bad.npz", "-o", "out.bvh"], &directory);
    assert_eq!(output.status.code(), Some(1));
    assert_eq!(
        stderr(&output),
        "error: failed to read SMPL parameters from `bad.npz`\n  caused by: \
         `poses` has shape [2, 70], but expected [frames, joints * 3] or [frames, joints, 3]\n"
    );
    assert!(!directory.join("out.bvh").exists());
}

#[test]
fn notes_an_assumed_frame_rate() {
    let directory = scratch("notes_an_assumed_frame_rate");
    fs::write(directory.join("poses.npy"), npy(&[2, 66], &[0.0; 132])).unwrap();

    let output = run(&["convert", "poses.npy", "-o", "a.bvh"], &directory);
    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(
        stderr(&output),
        "note: `poses.npy` has no frame rate; assumed 20 fps (set it with --fps)\n\
         wrote `a.bvh`: 2 frames at 20 fps, 22 joints\n"
    );

    let output = run(
        &["convert", "poses.npy", "-o", "b.bvh", "--fps", "12.5"],
        &directory,
    );
    assert_eq!(
        stderr(&output),
        "wrote `b.bvh`: 2 frames at 12.5 fps, 22 joints\n"
    );
    let bvh = fs::read_to_string(directory.join("b.bvh")).unwrap();
    assert!(bvh.contains("Frame Time: 0.08\n"));
}

#[test]
fn applies_layout_up_axis_and_bvh_options() {
    let directory = scratch("applies_layout_up_axis_and_bvh_options");
    write_walk(&directory);
    let args = [
        "convert",
        "walk.npz",
        "-o",
        "walk.bvh",
        "--layout",
        "body22",
        "--up",
        "z",
        "--units",
        "m",
        "--rotation-order",
        "xyz",
        "--precision",
        "3",
    ];
    let output = run(&args, &directory);
    assert!(output.status.success(), "{}", stderr(&output));

    let bvh = fs::read_to_string(directory.join("walk.bvh")).unwrap();
    assert_eq!(count_joints(&bvh), 22);
    assert!(bvh.contains("CHANNELS 3 Xrotation Yrotation Zrotation\n"));
    assert!(bvh.contains("\n    OFFSET 0.090 -0.080 0.000\n"), "{bvh}");
    // The last frame's translation (0, 0, 1) in Z-up is (0, 1, 0) in Y-up.
    let last = bvh.lines().last().unwrap();
    assert!(last.starts_with("0.000 1.000 0.000 "), "{last}");
    // Z-up input turns the root a quarter turn about X.
    assert_eq!(&first_frame(&bvh)[3..6], [-90.0, 0.0, 0.0]);
}

#[test]
fn uses_a_skeleton_file() {
    let directory = scratch("uses_a_skeleton_file");
    write_walk(&directory);

    let output = run(
        &["skeleton", "--layout", "body22", "-o", "skeleton.json"],
        &directory,
    );
    assert!(output.status.success(), "{}", stderr(&output));
    let json = fs::read_to_string(directory.join("skeleton.json")).unwrap();
    let edited = json.replace("[0.09, -0.08, 0.0]", "[0.12, -0.1, 0.0]");
    assert_ne!(json, edited);
    fs::write(directory.join("skeleton.json"), edited).unwrap();

    let args = [
        "convert",
        "walk.npz",
        "-o",
        "walk.bvh",
        "--skeleton",
        "skeleton.json",
    ];
    let output = run(&args, &directory);
    assert!(output.status.success(), "{}", stderr(&output));
    let bvh = fs::read_to_string(directory.join("walk.bvh")).unwrap();
    assert!(bvh.contains("JOINT left_hip\n  {\n    OFFSET 12.000000 -10.000000 0.000000\n"));
    assert_eq!(count_joints(&bvh), 22);
}

#[test]
fn reports_invalid_skeleton_files() {
    let directory = scratch("reports_invalid_skeleton_files");
    write_walk(&directory);
    fs::write(directory.join("broken.json"), "{\"joints\": [").unwrap();
    let output = run(
        &[
            "convert",
            "walk.npz",
            "-o",
            "w.bvh",
            "--skeleton",
            "broken.json",
        ],
        &directory,
    );
    assert_eq!(output.status.code(), Some(1));
    let message = stderr(&output);
    assert!(
        message.starts_with(
            "error: failed to read the skeleton from `broken.json`\n  caused by: invalid skeleton JSON: "
        ),
        "{message}"
    );

    let small = SmplLayout::Body22.default_skeleton().to_json();
    fs::write(directory.join("small.json"), small).unwrap();
    let output = run(
        &[
            "convert",
            "walk.npz",
            "-o",
            "w.bvh",
            "--skeleton",
            "small.json",
            "--layout",
            "smpl24",
        ],
        &directory,
    );
    assert_eq!(output.status.code(), Some(1));
    assert!(
        stderr(&output).contains("caused by: the skeleton does not match the smpl24 layout"),
        "{}",
        stderr(&output)
    );
}

#[test]
fn refuses_to_overwrite_the_input() {
    let directory = scratch("refuses_to_overwrite_the_input");
    write_walk(&directory);
    let before = fs::read(directory.join("walk.npz")).unwrap();
    let output = run(
        &["convert", "walk.npz", "-o", "walk.npz", "--to", "bvh"],
        &directory,
    );
    assert_eq!(output.status.code(), Some(1));
    assert!(stderr(&output).contains("is the input file"));
    assert_eq!(fs::read(directory.join("walk.npz")).unwrap(), before);
}

#[test]
fn prints_the_default_skeleton() {
    let output = motion_bridge().arg("skeleton").output().unwrap();
    assert!(output.status.success());
    let skeleton = Skeleton::from_json(&stdout(&output)).unwrap();
    assert_eq!(skeleton, SmplLayout::Smpl24.default_skeleton());
}

#[test]
fn rejects_out_of_range_options() {
    let directory = scratch("rejects_out_of_range_options");
    write_walk(&directory);
    let usage_errors: [&[&str]; 3] = [
        &["convert", "walk.npz", "--to", "bvh", "--precision", "16"],
        &["convert", "walk.npz", "--to", "bvh", "--units", "inch"],
        &["convert", "walk.npz", "--to", "obj"],
    ];
    for args in usage_errors {
        let output = run(args, &directory);
        // clap reports usage errors with status 2.
        assert_eq!(output.status.code(), Some(2), "{args:?}");
    }

    let output = run(
        &["convert", "walk.npz", "--to", "bvh", "--fps", "0"],
        &directory,
    );
    assert_eq!(output.status.code(), Some(1));
    assert!(
        stderr(&output).contains("frame rate must be a positive"),
        "{}",
        stderr(&output)
    );
}

#[test]
fn converts_smpl_to_glb() {
    let directory = scratch("converts_smpl_to_glb");
    write_walk(&directory);
    let output = run(&["convert", "walk.npz", "-o", "walk.glb"], &directory);
    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(
        stderr(&output),
        "wrote `walk.glb`: 3 frames at 30 fps, 24 joints\n"
    );

    let glb = fs::read(directory.join("walk.glb")).unwrap();
    assert_eq!(&glb[..4], b"glTF");
    let json_length = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    let json = String::from_utf8(glb[20..20 + json_length].to_vec()).unwrap();
    // The animation is named after the input file.
    assert!(json.contains(r#""name":"walk""#), "{json}");
    // One node per joint, a rotation channel per joint and one root
    // translation channel.
    assert_eq!(json.matches(r#""translation":"#).count(), 24);
    assert_eq!(json.matches(r#""path":"rotation""#).count(), 24);
    assert_eq!(json.matches(r#""path":"translation""#).count(), 1);
}

#[test]
fn derives_a_glb_path_from_the_input() {
    let directory = scratch("derives_a_glb_path_from_the_input");
    write_walk(&directory);
    let output = run(&["convert", "walk.npz", "--to", "glb", "-q"], &directory);
    assert!(output.status.success(), "{}", stderr(&output));
    assert!(directory.join("walk.glb").exists());
}

#[test]
fn rejects_bvh_options_for_glb_output() {
    let directory = scratch("rejects_bvh_options_for_glb_output");
    write_walk(&directory);
    let cases = [
        ("--units", "m"),
        ("--rotation-order", "xyz"),
        ("--precision", "3"),
    ];
    for (flag, value) in cases {
        let output = run(
            &["convert", "walk.npz", "-o", "walk.glb", flag, value],
            &directory,
        );
        assert_eq!(output.status.code(), Some(1), "{flag}");
        assert_eq!(
            stderr(&output),
            format!("error: {flag} only applies to BVH output\n")
        );
        assert!(!directory.join("walk.glb").exists());
    }
}

/// World positions of every joint in every frame of a short motion on
/// `skeleton`: the left leg swings forward with the knee bent, and the
/// body moves along +Z.
fn joint_positions(skeleton: &Skeleton, frames: usize) -> Vec<f64> {
    use motion_bridge::MotionClip;
    use motion_bridge::glam::{DQuat, DVec3};

    let joints = skeleton.joint_count();
    let mut rotations = vec![DQuat::IDENTITY; frames * joints];
    let mut translations = Vec::new();
    for frame in 0..frames {
        #[allow(clippy::cast_precision_loss)]
        let t = frame as f64 / frames as f64;
        if joints > 4 {
            rotations[frame * joints + 1] = DQuat::from_rotation_x(-0.8 * t);
            rotations[frame * joints + 4] = DQuat::from_rotation_x(1.0 * t);
        }
        translations.push(DVec3::new(0.0, 0.9, 0.5 * t));
    }
    let clip = MotionClip::new(skeleton.clone(), 30.0, translations, rotations).unwrap();
    (0..frames)
        .flat_map(|frame| clip.joint_positions(frame))
        .flat_map(|p| p.to_array())
        .collect()
}

/// Writes `name`: `frames` frames of 22-joint positions on `skeleton`.
fn write_joints(directory: &Path, name: &str, skeleton: &Skeleton, frames: usize) {
    let joints = skeleton.joint_count();
    let data = joint_positions(skeleton, frames);
    fs::write(directory.join(name), npy(&[frames, joints, 3], &data)).unwrap();
}

#[test]
fn converts_joint_positions_to_bvh() {
    let directory = scratch("converts_joint_positions_to_bvh");
    write_joints(
        &directory,
        "dance.npy",
        &SmplLayout::Body22.default_skeleton(),
        4,
    );
    let args = [
        "convert",
        "dance.npy",
        "--from",
        "joints",
        "-o",
        "dance.bvh",
    ];
    let output = run(&args, &directory);
    assert!(output.status.success(), "{}", stderr(&output));

    let bvh = fs::read_to_string(directory.join("dance.bvh")).unwrap();
    assert!(bvh.starts_with("HIERARCHY\nROOT pelvis\n"));
    assert_eq!(count_joints(&bvh), 22);
    assert!(bvh.contains("\nFrames: 4\nFrame Time: 0.05\n"));
    // The pelvis starts 0.9 m up, written in centimeters, unrotated.
    assert_eq!(&first_frame(&bvh)[..6], [0.0, 90.0, 0.0, 0.0, 0.0, 0.0]);

    let message = stderr(&output);
    let lines: Vec<&str> = message.lines().collect();
    assert_eq!(lines.len(), 3, "{message}");
    assert_eq!(
        lines[0],
        "note: `dance.npy` has no frame rate; assumed 20 fps (set it with --fps)"
    );
    assert_eq!(lines[1], "wrote `dance.bvh`: 4 frames at 20 fps, 22 joints");
    assert!(
        lines[2].starts_with("position error: mean 0.0 mm, max 0.0 mm (joint `"),
        "{message}"
    );
}

#[test]
fn converts_joint_positions_to_glb() {
    let directory = scratch("converts_joint_positions_to_glb");
    write_joints(
        &directory,
        "dance.npy",
        &SmplLayout::Smpl24.default_skeleton(),
        3,
    );
    let args = [
        "convert",
        "dance.npy",
        "--from",
        "joints",
        "--to",
        "glb",
        "-q",
    ];
    let output = run(&args, &directory);
    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(stderr(&output), "");
    let glb = fs::read(directory.join("dance.glb")).unwrap();
    assert_eq!(&glb[..4], b"glTF");
    let json_length = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    let json = String::from_utf8(glb[20..20 + json_length].to_vec()).unwrap();
    assert_eq!(json.matches(r#""path":"rotation""#).count(), 24);
}

#[test]
fn joint_positions_need_a_known_layout() {
    let directory = scratch("joint_positions_need_a_known_layout");
    // 22 body joints followed by 30 more, as in SMPL-H output.
    let body = joint_positions(&SmplLayout::Body22.default_skeleton(), 2);
    let mut data = Vec::new();
    for frame in body.chunks_exact(66) {
        data.extend_from_slice(frame);
        data.extend(std::iter::repeat_n(0.0, 90));
    }
    fs::write(directory.join("hands.npy"), npy(&[2, 52, 3], &data)).unwrap();

    let args = ["convert", "hands.npy", "--from", "joints", "-o", "a.bvh"];
    let output = run(&args, &directory);
    assert_eq!(output.status.code(), Some(1));
    let message = stderr(&output);
    assert!(
        message.starts_with(
            "error: failed to convert `hands.npy`\n  caused by: 52 joints per frame is not a known layout"
        ),
        "{message}"
    );

    let output = run(&[&args[..], &["--layout", "body22"]].concat(), &directory);
    assert!(output.status.success(), "{}", stderr(&output));
    let bvh = fs::read_to_string(directory.join("a.bvh")).unwrap();
    assert_eq!(count_joints(&bvh), 22);
}

#[test]
fn reports_unreadable_joint_positions() {
    let directory = scratch("reports_unreadable_joint_positions");
    fs::write(directory.join("motion.npy"), npy(&[22, 3, 5], &[0.0; 330])).unwrap();
    let output = run(
        &["convert", "motion.npy", "--from", "joints", "-o", "a.bvh"],
        &directory,
    );
    assert_eq!(output.status.code(), Some(1));
    let message = stderr(&output);
    assert!(
        message.starts_with(
            "error: failed to read joint positions from `motion.npy`\n  caused by: \
             `array` has shape [22, 3, 5], which looks like [joints, 3, frames]"
        ),
        "{message}"
    );
}

#[test]
fn rejects_joint_options_for_smpl_input() {
    let directory = scratch("rejects_joint_options_for_smpl_input");
    write_walk(&directory);
    for (flag, value) in [("--bone-lengths", "skeleton"), ("--twist", "minimal")] {
        let output = run(
            &["convert", "walk.npz", "-o", "walk.bvh", flag, value],
            &directory,
        );
        assert_eq!(output.status.code(), Some(1), "{flag}");
        assert_eq!(
            stderr(&output),
            format!("error: {flag} only applies to joint positions (--from joints)\n")
        );
    }
}

#[test]
fn applies_bone_length_and_twist_options() {
    let directory = scratch("applies_bone_length_and_twist_options");
    // Positions of a body 20% taller than the default skeleton.
    let joints = SmplLayout::Body22
        .default_skeleton()
        .into_joints()
        .into_iter()
        .map(|mut joint| {
            joint.offset *= 1.2;
            joint
        })
        .collect();
    let taller = Skeleton::new(joints).unwrap();
    write_joints(&directory, "tall.npy", &taller, 3);
    let base = ["convert", "tall.npy", "--from", "joints", "-o", "tall.bvh"];

    let output = run(
        &[&base[..], &["--twist", "minimal", "--fps", "30"]].concat(),
        &directory,
    );
    assert!(output.status.success(), "{}", stderr(&output));
    assert!(stderr(&output).contains("position error: mean 0.0 mm, max 0.0 mm"));
    let bvh = fs::read_to_string(directory.join("tall.bvh")).unwrap();
    // The measured thigh is 20% longer than the default 40 cm.
    assert!(
        bvh.contains("JOINT left_knee\n    {\n      OFFSET 0.000000 -48.000000 0.000000\n"),
        "{bvh}"
    );

    let output = run(
        &[&base[..], &["--bone-lengths", "skeleton", "--fps", "30"]].concat(),
        &directory,
    );
    assert!(output.status.success(), "{}", stderr(&output));
    let message = stderr(&output);
    assert!(
        message.contains("note: the input's bone lengths vary"),
        "{message}"
    );
    let bvh = fs::read_to_string(directory.join("tall.bvh")).unwrap();
    assert!(
        bvh.contains("JOINT left_knee\n    {\n      OFFSET 0.000000 -40.000000 0.000000\n"),
        "{bvh}"
    );
}

#[test]
fn reads_joint_positions_with_any_skeleton() {
    let directory = scratch("reads_joint_positions_with_any_skeleton");
    let skeleton = Skeleton::from_json(
        r#"{"joints": [
            {"name": "Hips", "offset": [0, 0, 0]},
            {"name": "Spine", "parent": "Hips", "offset": [0, 0.3, 0]},
            {"name": "Head", "parent": "Spine", "offset": [0, 0.3, 0]}
        ]}"#,
    )
    .unwrap();
    fs::write(directory.join("rig.json"), skeleton.to_json()).unwrap();
    write_joints(&directory, "rig.npy", &skeleton, 2);
    let output = run(
        &[
            "convert",
            "rig.npy",
            "--from",
            "joints",
            "--skeleton",
            "rig.json",
            "-o",
            "rig.bvh",
        ],
        &directory,
    );
    assert!(output.status.success(), "{}", stderr(&output));
    let bvh = fs::read_to_string(directory.join("rig.bvh")).unwrap();
    assert!(bvh.starts_with("HIERARCHY\nROOT Hips\n"));
    assert_eq!(count_joints(&bvh), 3);
}

#[test]
fn convert_help_mentions_joint_positions() {
    let output = motion_bridge()
        .args(["convert", "--help"])
        .output()
        .unwrap();
    let text = stdout(&output);
    for expected in ["joints", "--bone-lengths", "--twist"] {
        assert!(text.contains(expected), "{expected}: {text}");
    }
}

#[test]
fn renames_joints_for_mixamo() {
    let directory = scratch("renames_joints_for_mixamo");
    write_walk(&directory);
    let output = run(
        &[
            "convert",
            "walk.npz",
            "-o",
            "walk.bvh",
            "--joint-names",
            "mixamo",
        ],
        &directory,
    );
    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(
        stderr(&output),
        "wrote `walk.bvh`: 3 frames at 30 fps, 24 joints\n"
    );
    let bvh = fs::read_to_string(directory.join("walk.bvh")).unwrap();
    assert!(bvh.starts_with("HIERARCHY\nROOT Hips\n"));
    assert!(bvh.contains("JOINT LeftUpLeg\n"));
    assert!(bvh.contains("JOINT RightHandMiddle1\n"));
    assert!(!bvh.contains("pelvis"));
    assert_eq!(count_joints(&bvh), 24);
}

#[test]
fn renames_joint_positions_for_unreal() {
    let directory = scratch("renames_joint_positions_for_unreal");
    write_joints(
        &directory,
        "dance.npy",
        &SmplLayout::Body22.default_skeleton(),
        2,
    );
    let args = [
        "convert",
        "dance.npy",
        "--from",
        "joints",
        "-o",
        "dance.glb",
        "--joint-names",
        "unreal",
    ];
    let output = run(&args, &directory);
    assert!(output.status.success(), "{}", stderr(&output));
    let glb = fs::read(directory.join("dance.glb")).unwrap();
    let json_length = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    let json = String::from_utf8(glb[20..20 + json_length].to_vec()).unwrap();
    for name in ["pelvis", "thigh_l", "calf_r", "spine_03", "lowerarm_l"] {
        assert!(
            json.contains(&format!(r#""name":"{name}""#)),
            "{name}: {json}"
        );
    }
    assert!(!json.contains(r#""name":"left_hip""#));
}

#[test]
fn renames_joints_with_a_map_file() {
    let directory = scratch("renames_joints_with_a_map_file");
    write_walk(&directory);
    fs::write(
        directory.join("map.json"),
        r#"{"joints": {"pelvis": "Root", "head": "Skull", "tail": "Tail"}}"#,
    )
    .unwrap();
    let output = run(
        &[
            "convert",
            "walk.npz",
            "-o",
            "walk.bvh",
            "--joint-map",
            "map.json",
        ],
        &directory,
    );
    assert!(output.status.success(), "{}", stderr(&output));
    assert_eq!(
        stderr(&output),
        "wrote `walk.bvh`: 3 frames at 30 fps, 24 joints\n\
         note: the joint map renames joints that the skeleton does not have: `tail`\n"
    );
    let bvh = fs::read_to_string(directory.join("walk.bvh")).unwrap();
    assert!(bvh.starts_with("HIERARCHY\nROOT Root\n"));
    assert!(bvh.contains("JOINT Skull\n"));
    assert!(bvh.contains("JOINT left_hip\n"));
}

#[test]
fn reports_unusable_joint_maps() {
    let directory = scratch("reports_unusable_joint_maps");
    write_walk(&directory);
    fs::write(directory.join("bad.json"), r#"{"joints": ["pelvis"]}"#).unwrap();
    let output = run(
        &[
            "convert",
            "walk.npz",
            "-o",
            "a.bvh",
            "--joint-map",
            "bad.json",
        ],
        &directory,
    );
    assert_eq!(output.status.code(), Some(1));
    let message = stderr(&output);
    assert!(
        message.starts_with(
            "error: failed to read the joint map from `bad.json`\n  caused by: invalid joint map JSON: "
        ),
        "{message}"
    );

    fs::write(
        directory.join("other.json"),
        r#"{"joints": {"Hips": "Root"}}"#,
    )
    .unwrap();
    let output = run(
        &[
            "convert",
            "walk.npz",
            "-o",
            "a.bvh",
            "--joint-map",
            "other.json",
        ],
        &directory,
    );
    assert_eq!(output.status.code(), Some(1));
    assert_eq!(
        stderr(&output),
        "error: failed to rename the joints with `other.json`\n  caused by: \
         none of the skeleton's joint names are in the joint map\n"
    );
    assert!(!directory.join("a.bvh").exists());
}

#[test]
fn joint_names_and_a_joint_map_conflict() {
    let directory = scratch("joint_names_and_a_joint_map_conflict");
    write_walk(&directory);
    let output = run(
        &[
            "convert",
            "walk.npz",
            "-o",
            "a.bvh",
            "--joint-names",
            "mixamo",
            "--joint-map",
            "map.json",
        ],
        &directory,
    );
    assert_eq!(output.status.code(), Some(2));
}

#[test]
fn prints_built_in_joint_maps() {
    use motion_bridge::retarget::{JointMap, RigNaming};

    let output = motion_bridge().arg("joint-map").output().unwrap();
    assert!(output.status.success());
    let map = JointMap::from_json(&stdout(&output)).unwrap();
    assert_eq!(map, RigNaming::Mixamo.joint_map());

    let directory = scratch("prints_built_in_joint_maps");
    let output = run(
        &["joint-map", "--names", "unreal", "-o", "unreal.json"],
        &directory,
    );
    assert!(output.status.success(), "{}", stderr(&output));
    let json = fs::read_to_string(directory.join("unreal.json")).unwrap();
    assert_eq!(
        JointMap::from_json(&json),
        Ok(RigNaming::Unreal.joint_map())
    );
}

#[test]
fn help_lists_the_joint_map_command_and_options() {
    let output = motion_bridge().arg("--help").output().unwrap();
    assert!(stdout(&output).contains("joint-map"), "{}", stdout(&output));
    let output = motion_bridge()
        .args(["convert", "--help"])
        .output()
        .unwrap();
    let text = stdout(&output);
    for expected in ["--joint-names", "--joint-map", "mixamo", "unreal"] {
        assert!(text.contains(expected), "{expected}: {text}");
    }
}
