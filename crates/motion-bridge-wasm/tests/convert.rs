//! Native tests for the conversion that the WebAssembly module runs.

use motion_bridge::UpAxis;
use motion_bridge::retarget::RigNaming;
use motion_bridge::smpl::SmplLayout;
use motion_bridge_wasm::{Input, Output, Request, convert_bytes, version};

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

fn request(input: Input, output: Output) -> Request {
    Request::parse(
        match input {
            Input::Smpl => "smpl",
            Input::Joints => "joints",
        },
        match output {
            Output::Glb => "glb",
            Output::Bvh => "bvh",
        },
        "y",
        "",
        "",
        None,
    )
    .unwrap()
}

/// Three frames of 22-joint poses with a bent left knee.
fn poses() -> Vec<u8> {
    let mut poses = vec![0.0; 3 * 66];
    for frame in 0..3 {
        poses[frame * 66 + 4 * 3] = 0.4 * f64::from(u8::try_from(frame).unwrap());
    }
    npy(&[3, 66], &poses)
}

#[test]
fn parses_options() {
    let parsed = Request::parse("joints", "bvh", "z", "body22", "mixamo", Some(30.0)).unwrap();
    assert_eq!(
        parsed,
        Request {
            input: Input::Joints,
            output: Output::Bvh,
            up_axis: UpAxis::Z,
            layout: Some(SmplLayout::Body22),
            fps: Some(30.0),
            joint_names: Some(RigNaming::Mixamo),
        }
    );
    let smpl_names = Request::parse("smpl", "glb", "y", "", "smpl", None).unwrap();
    assert_eq!(smpl_names.joint_names, None);
    assert_eq!(smpl_names.layout, None);
}

#[test]
fn rejects_invalid_options() {
    let cases = [
        (["fbx", "glb", "y", "", ""], "invalid input \"fbx\""),
        (["smpl", "fbx", "y", "", ""], "invalid output \"fbx\""),
        (["smpl", "glb", "x", "", ""], "invalid up axis \"x\""),
        (
            ["smpl", "glb", "y", "smpl22", ""],
            "invalid layout \"smpl22\"",
        ),
        (
            ["smpl", "glb", "y", "", "blender"],
            "invalid joint names \"blender\"",
        ),
    ];
    for ([input, output, up, layout, names], expected) in cases {
        let error = Request::parse(input, output, up, layout, names, None).unwrap_err();
        assert!(error.starts_with(expected), "{error}");
    }
}

#[test]
fn converts_smpl_parameters_to_glb() {
    let converted = convert_bytes(&poses(), &request(Input::Smpl, Output::Glb)).unwrap();
    assert_eq!(&converted.bytes[..4], b"glTF");
    assert_eq!(converted.clip.frame_count(), 3);
    assert_eq!(converted.clip.skeleton().joint_count(), 22);
    assert!(!converted.file_has_fps);
    assert_eq!(converted.max_position_error, None);
}

#[test]
fn converts_smpl_parameters_to_bvh() {
    let mut request = request(Input::Smpl, Output::Bvh);
    request.fps = Some(30.0);
    let converted = convert_bytes(&poses(), &request).unwrap();
    let text = String::from_utf8(converted.bytes).unwrap();
    assert!(text.starts_with("HIERARCHY\nROOT pelvis\n"), "{text}");
    assert!(text.contains("Frame Time: 0.03333333333333333\n"));
}

#[test]
fn converts_joint_positions_and_renames_joints() {
    // Joint positions of the SMPL clip, via the library.
    let smpl = convert_bytes(&poses(), &request(Input::Smpl, Output::Glb)).unwrap();
    let clip = smpl.clip;
    let positions: Vec<f64> = (0..clip.frame_count())
        .flat_map(|frame| clip.joint_positions(frame))
        .flat_map(|p| p.to_array())
        .collect();
    let bytes = npy(&[3, 22, 3], &positions);

    let mut request = request(Input::Joints, Output::Glb);
    request.joint_names = Some(RigNaming::Unreal);
    let converted = convert_bytes(&bytes, &request).unwrap();
    assert_eq!(&converted.bytes[..4], b"glTF");
    assert_eq!(converted.clip.skeleton().joints()[1].name, "thigh_l");
    assert!(converted.max_position_error.unwrap() < 1e-9);
}

#[test]
fn reports_unreadable_input() {
    let error = convert_bytes(b"not numpy", &request(Input::Smpl, Output::Glb)).unwrap_err();
    assert!(error.starts_with("not a NumPy file"), "{error}");
    let error = convert_bytes(
        &npy(&[2, 70], &[0.0; 140]),
        &request(Input::Smpl, Output::Glb),
    )
    .unwrap_err();
    assert!(error.contains("[2, 70]"), "{error}");
}

#[test]
fn reports_the_library_version() {
    assert_eq!(version(), motion_bridge::VERSION);
}
