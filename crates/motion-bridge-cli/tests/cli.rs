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
