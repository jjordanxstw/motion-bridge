//! Tests for the GLB writer, reading the output back with a small parser.
//!
//! CI also checks generated files with the Khronos glTF Validator.

use std::f64::consts::FRAC_PI_2;
use std::fs;
use std::io::{self, Write};
use std::path::PathBuf;

use motion_bridge::glam::{DQuat, DVec3};
use motion_bridge::gltf::{self, GltfError, GltfOptions};
use motion_bridge::smpl::SmplLayout;
use motion_bridge::{Joint, MotionClip, Skeleton};
use proptest::prelude::*;
use serde_json::Value;

/// A parsed GLB file.
struct Glb {
    json: Value,
    bin: Vec<u8>,
}

impl Glb {
    fn parse(bytes: &[u8]) -> Self {
        let word =
            |offset: usize| u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap());
        assert_eq!(&bytes[..4], b"glTF");
        assert_eq!(word(4), 2, "version");
        assert_eq!(word(8) as usize, bytes.len(), "total length");

        let json_length = word(12) as usize;
        assert_eq!(&bytes[16..20], b"JSON");
        let json_bytes = &bytes[20..20 + json_length];
        let bin_start = 20 + json_length;
        let bin_length = word(bin_start) as usize;
        assert_eq!(&bytes[bin_start + 4..bin_start + 8], b"BIN\0");
        assert_eq!(bin_start + 8 + bin_length, bytes.len(), "trailing data");
        assert_eq!(json_length % 4, 0, "JSON chunk is not padded");
        assert_eq!(bin_length % 4, 0, "BIN chunk is not padded");

        Self {
            json: serde_json::from_slice(json_bytes).unwrap(),
            bin: bytes[bin_start + 8..].to_vec(),
        }
    }

    /// Returns the floats of an accessor and its element type.
    fn accessor(&self, index: u64) -> (Vec<f32>, String) {
        let accessor = &self.json["accessors"][usize::try_from(index).unwrap()];
        assert_eq!(accessor["componentType"], 5126);
        let view = &self.json["bufferViews"]
            [usize::try_from(accessor["bufferView"].as_u64().unwrap()).unwrap()];
        assert_eq!(view["buffer"], 0);
        let offset = usize::try_from(view["byteOffset"].as_u64().unwrap()).unwrap();
        let length = usize::try_from(view["byteLength"].as_u64().unwrap()).unwrap();
        let kind = accessor["type"].as_str().unwrap().to_owned();
        let components = match kind.as_str() {
            "SCALAR" => 1,
            "VEC3" => 3,
            "VEC4" => 4,
            "MAT4" => 16,
            other => panic!("unexpected type {other}"),
        };
        let floats: Vec<f32> = self.bin[offset..offset + length]
            .chunks_exact(4)
            .map(|b| f32::from_le_bytes(b.try_into().unwrap()))
            .collect();
        assert_eq!(
            usize::try_from(accessor["count"].as_u64().unwrap()).unwrap() * components,
            floats.len()
        );
        (floats, kind)
    }

    /// Returns the output values of the animation channel that targets
    /// `node` and `path`.
    fn channel(&self, node: usize, path: &str) -> Vec<f32> {
        let animation = &self.json["animations"][0];
        let channel = animation["channels"]
            .as_array()
            .unwrap()
            .iter()
            .find(|c| c["target"]["node"] == node && c["target"]["path"] == path)
            .unwrap_or_else(|| panic!("no {path} channel for node {node}"));
        let sampler =
            &animation["samplers"][usize::try_from(channel["sampler"].as_u64().unwrap()).unwrap()];
        assert_eq!(sampler["interpolation"], "LINEAR");
        self.accessor(sampler["output"].as_u64().unwrap()).0
    }
}

fn skeleton() -> Skeleton {
    Skeleton::new(vec![
        Joint::new("hips", None, DVec3::new(0.0, 0.9, 0.0)),
        Joint::new("spine", Some(0), DVec3::new(0.0, 0.2, 0.0)),
        Joint::new("left_leg", Some(0), DVec3::new(0.1, -0.1, 0.0)),
        Joint::new("head", Some(1), DVec3::new(0.0, 0.4, 0.05)),
    ])
    .unwrap()
}

fn clip() -> MotionClip {
    let turn = DQuat::from_rotation_y(FRAC_PI_2);
    let bend = DQuat::from_rotation_x(0.4);
    let id = DQuat::IDENTITY;
    MotionClip::new(
        skeleton(),
        20.0,
        vec![
            DVec3::ZERO,
            DVec3::new(0.0, 0.0, 0.1),
            DVec3::new(0.0, 0.05, 0.2),
        ],
        vec![id, id, id, id, turn, bend, id, id, turn, bend, bend, id],
    )
    .unwrap()
}

fn glb(clip: &MotionClip) -> Glb {
    Glb::parse(&gltf::to_glb(clip, &GltfOptions::default()).unwrap())
}

fn assert_close(actual: &[f32], expected: &[f64], tolerance: f64) {
    assert_eq!(actual.len(), expected.len());
    for (a, e) in actual.iter().zip(expected) {
        assert!(
            (f64::from(*a) - e).abs() <= tolerance,
            "{actual:?} != {expected:?}"
        );
    }
}

#[test]
fn writes_a_valid_container() {
    let bytes = gltf::to_glb(&clip(), &GltfOptions::default()).unwrap();
    let parsed = Glb::parse(&bytes);
    assert_eq!(parsed.json["asset"]["version"], "2.0");
    assert_eq!(
        parsed.json["asset"]["generator"],
        format!("motion-bridge {}", motion_bridge::VERSION)
    );
    assert_eq!(parsed.json["buffers"][0]["byteLength"], parsed.bin.len());
}

#[test]
fn nodes_mirror_the_skeleton() {
    let parsed = glb(&clip());
    let nodes = parsed.json["nodes"].as_array().unwrap();
    assert_eq!(nodes.len(), 4);
    let skeleton = skeleton();
    for (index, (node, joint)) in nodes.iter().zip(skeleton.joints()).enumerate() {
        assert_eq!(node["name"], joint.name.as_str());
        let translation = node["translation"].as_array().unwrap();
        for (value, expected) in translation.iter().zip(joint.offset.to_array()) {
            assert!(
                (value.as_f64().unwrap() - expected).abs() <= 1e-7,
                "{index}"
            );
        }
        let children: Vec<usize> = skeleton.children(index).collect();
        match node.get("children") {
            Some(list) => assert_eq!(list, &serde_json::json!(children)),
            None => assert!(children.is_empty(), "{index}"),
        }
    }
    assert_eq!(parsed.json["scenes"][0]["nodes"], serde_json::json!([0]));
    assert_eq!(parsed.json["scene"], 0);
}

#[test]
fn skin_binds_every_joint_at_its_rest_position() {
    let parsed = glb(&clip());
    let skin = &parsed.json["skins"][0];
    assert_eq!(skin["joints"], serde_json::json!([0, 1, 2, 3]));
    assert_eq!(skin["skeleton"], 0);
    let (matrices, kind) = parsed.accessor(skin["inverseBindMatrices"].as_u64().unwrap());
    assert_eq!(kind, "MAT4");
    for (matrix, rest) in matrices.chunks_exact(16).zip(skeleton().rest_positions()) {
        let identity_part = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0];
        assert_close(&matrix[..12], &identity_part, 0.0);
        assert_close(&matrix[12..], &[-rest.x, -rest.y, -rest.z, 1.0], 1e-7);
    }
}

#[test]
fn animation_samples_every_frame() {
    let clip = clip();
    let parsed = glb(&clip);
    let animation = &parsed.json["animations"][0];
    assert_eq!(animation["name"], "motion");
    assert_eq!(animation["channels"].as_array().unwrap().len(), 1 + 4);

    let input = animation["samplers"][0]["input"].as_u64().unwrap();
    let (times, kind) = parsed.accessor(input);
    assert_eq!(kind, "SCALAR");
    assert_close(&times, &[0.0, 0.05, 0.1], 1e-8);
    let accessor = &parsed.json["accessors"][usize::try_from(input).unwrap()];
    assert_eq!(accessor["min"], serde_json::json!([times[0]]));
    assert_eq!(accessor["max"], serde_json::json!([times[2]]));

    let translation = parsed.channel(0, "translation");
    assert_close(
        &translation,
        &[0.0, 0.9, 0.0, 0.0, 0.9, 0.1, 0.0, 0.95, 0.2],
        1e-7,
    );

    for joint in 0..4 {
        let rotations = parsed.channel(joint, "rotation");
        let expected: Vec<f64> = (0..3)
            .flat_map(|frame| clip.frame_rotations(frame)[joint].to_array())
            .collect();
        assert_close(&rotations, &expected, 1e-7);
    }
}

#[test]
fn uses_the_animation_name_from_the_options() {
    let mut options = GltfOptions::default();
    options.animation_name = String::from("walk \"fast\"");
    let parsed = Glb::parse(&gltf::to_glb(&clip(), &options).unwrap());
    assert_eq!(parsed.json["animations"][0]["name"], "walk \"fast\"");
}

#[test]
fn output_is_deterministic() {
    let options = GltfOptions::default();
    assert_eq!(
        gltf::to_glb(&clip(), &options).unwrap(),
        gltf::to_glb(&clip(), &options).unwrap()
    );
}

#[test]
fn writes_single_frame_clips() {
    let skeleton = Skeleton::new(vec![Joint::new("root", None, DVec3::Y)]).unwrap();
    let still = MotionClip::new(skeleton, 24.0, vec![DVec3::ZERO], vec![DQuat::IDENTITY]).unwrap();
    let parsed = glb(&still);
    assert_eq!(parsed.channel(0, "rotation"), [0.0, 0.0, 0.0, 1.0]);
    assert_eq!(parsed.channel(0, "translation"), [0.0, 1.0, 0.0]);
}

#[test]
fn writes_the_default_smpl_skeleton() {
    let skeleton = SmplLayout::Smpl24.default_skeleton();
    let clip = MotionClip::new(
        skeleton,
        30.0,
        vec![DVec3::ZERO; 2],
        vec![DQuat::IDENTITY; 48],
    )
    .unwrap();
    let parsed = glb(&clip);
    assert_eq!(parsed.json["nodes"].as_array().unwrap().len(), 24);
    assert_eq!(parsed.json["nodes"][15]["name"], "head");
}

#[test]
fn file_and_writer_output_match_to_glb() {
    let expected = gltf::to_glb(&clip(), &GltfOptions::default()).unwrap();

    let mut written = Vec::new();
    gltf::write_glb(&clip(), &mut written, &GltfOptions::default()).unwrap();
    assert_eq!(written, expected);

    let directory = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("gltf_write_file");
    fs::create_dir_all(&directory).unwrap();
    let path = directory.join("clip.glb");
    gltf::write_glb_file(&clip(), &path, &GltfOptions::default()).unwrap();
    assert_eq!(fs::read(&path).unwrap(), expected);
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
    let error = gltf::write_glb(&clip(), Broken, &GltfOptions::default()).unwrap_err();
    assert!(matches!(error, GltfError::Io(_)));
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
    fn round_trips_random_clips(
        rotations in prop::collection::vec(unit_quat(), 4 * 6),
        translations in prop::collection::vec(prop::array::uniform3(-5.0..5.0f64), 6),
        fps in 1.0..240.0f64,
    ) {
        let translations: Vec<DVec3> = translations.into_iter().map(DVec3::from_array).collect();
        let clip = MotionClip::new(skeleton(), fps, translations, rotations).unwrap();
        let parsed = glb(&clip);

        let (times, _) = parsed.accessor(parsed.json["animations"][0]["samplers"][0]["input"].as_u64().unwrap());
        for pair in times.windows(2) {
            prop_assert!(pair[0] < pair[1], "times must increase");
        }
        let root_offset = skeleton().joints()[0].offset;
        let translation = parsed.channel(0, "translation");
        for (frame, value) in translation.chunks_exact(3).enumerate() {
            let expected = root_offset + clip.root_translations()[frame];
            for (a, e) in value.iter().zip(expected.to_array()) {
                prop_assert!((f64::from(*a) - e).abs() < 1e-5);
            }
        }
        for joint in 0..4 {
            let rotations = parsed.channel(joint, "rotation");
            for (frame, value) in rotations.chunks_exact(4).enumerate() {
                let length: f32 = value.iter().map(|c| c * c).sum::<f32>().sqrt();
                prop_assert!((length - 1.0).abs() < 1e-6);
                let expected = clip.frame_rotations(frame)[joint].to_array();
                for (a, e) in value.iter().zip(expected) {
                    prop_assert!((f64::from(*a) - e).abs() < 1e-6);
                }
            }
        }
    }
}
