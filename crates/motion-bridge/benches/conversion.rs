//! Conversion throughput, in frames per second of processing.
//!
//! Every benchmark works on the same synthetic 30-second clip: 600 frames
//! at 20 fps, the rate of HumanML3D, of a walk cycle on the 22-joint body
//! layout. Run with `cargo bench -p motion-bridge`; see
//! `docs/benchmarks.md` for example numbers.

// `criterion_group!` defines a public function without documentation.
#![allow(missing_docs)]

use std::f64::consts::TAU;
use std::hint::black_box;
use std::io::{Cursor, Write};

use criterion::{BenchmarkGroup, Criterion, Throughput, criterion_group, criterion_main};
use motion_bridge::bvh::{self, BvhOptions};
use motion_bridge::glam::DVec3;
use motion_bridge::gltf::{self, GltfOptions};
use motion_bridge::joints::{JointPositions, JointsOptions};
use motion_bridge::smpl::{SmplOptions, SmplParams};
use zip::ZipWriter;
use zip::write::SimpleFileOptions;

const FRAMES: usize = 600;
const JOINTS: usize = 22;
const FPS: f64 = 20.0;

/// SMPL axis-angle poses and translations of a walk cycle.
fn walk() -> SmplParams {
    let mut poses = vec![0.0; FRAMES * JOINTS * 3];
    let mut translations = Vec::with_capacity(FRAMES * 3);
    for frame in 0..FRAMES {
        #[allow(clippy::cast_precision_loss)]
        let time = frame as f64 / FPS;
        let phase = TAU * time;
        let swing = 0.5 * phase.sin();
        let mut set = |joint: usize, axis_angle: [f64; 3]| {
            let start = (frame * JOINTS + joint) * 3;
            poses[start..start + 3].copy_from_slice(&axis_angle);
        };
        set(0, [0.0, 0.1 * phase.sin(), 0.0]);
        set(1, [-swing, 0.0, 0.0]);
        set(2, [swing, 0.0, 0.0]);
        set(4, [0.6 * (1.0 + phase.cos()), 0.0, 0.0]);
        set(5, [0.6 * (1.0 - phase.cos()), 0.0, 0.0]);
        set(16, [swing, 0.0, -1.2]);
        set(17, [-swing, 0.0, 1.2]);
        set(18, [0.0, -0.4, 0.0]);
        set(19, [0.0, 0.4, 0.0]);
        translations.extend([0.0, 0.92 + 0.02 * (2.0 * phase).cos(), 1.2 * time]);
    }
    SmplParams::new(poses, JOINTS, Some(translations), Some(FPS)).expect("valid parameters")
}

/// The bytes of a `.npy` file of little-endian `float64` values.
fn npy(shape: &[usize], data: &[f64]) -> Vec<u8> {
    let dims: Vec<String> = shape.iter().map(ToString::to_string).collect();
    let mut header = format!(
        "{{'descr': '<f8', 'fortran_order': False, 'shape': ({}), }}",
        dims.join(", ")
    );
    while (10 + header.len() + 1) % 64 != 0 {
        header.push(' ');
    }
    header.push('\n');
    let mut bytes = b"\x93NUMPY\x01\x00".to_vec();
    bytes.extend(
        u16::try_from(header.len())
            .expect("short header")
            .to_le_bytes(),
    );
    bytes.extend(header.bytes());
    bytes.extend(data.iter().flat_map(|v| v.to_le_bytes()));
    bytes
}

/// The walk as a compressed `.npz` archive, as SMPL tools save it.
fn walk_npz(params: &SmplParams) -> Vec<u8> {
    let mut writer = ZipWriter::new(Cursor::new(Vec::new()));
    let translations = params.translations().expect("translations");
    let entries = [
        ("poses", npy(&[FRAMES, JOINTS * 3], params.poses())),
        ("trans", npy(&[FRAMES, 3], translations)),
        ("mocap_framerate", npy(&[], &[FPS])),
    ];
    for (name, bytes) in entries {
        writer
            .start_file(format!("{name}.npy"), SimpleFileOptions::default())
            .expect("zip entry");
        writer.write_all(&bytes).expect("zip data");
    }
    writer.finish().expect("zip archive").into_inner()
}

fn frames_group<'a>(
    criterion: &'a mut Criterion,
    name: &str,
) -> BenchmarkGroup<'a, criterion::measurement::WallTime> {
    let mut group = criterion.benchmark_group(name);
    group.throughput(Throughput::Elements(FRAMES as u64));
    group
}

fn conversion(criterion: &mut Criterion) {
    let params = walk();
    let npz = walk_npz(&params);
    let clip = params.to_clip(&SmplOptions::default()).expect("valid clip");
    let positions: Vec<DVec3> = (0..clip.frame_count())
        .flat_map(|frame| clip.joint_positions(frame))
        .collect();
    let joints = JointPositions::new(positions, JOINTS, Some(FPS)).expect("valid positions");

    let mut group = frames_group(criterion, "read");
    group.bench_function("smpl_npz", |b| {
        b.iter(|| SmplParams::read(Cursor::new(black_box(&npz))).expect("readable"));
    });
    group.finish();

    let mut group = frames_group(criterion, "convert");
    group.bench_function("smpl_to_clip", |b| {
        b.iter(|| {
            black_box(&params)
                .to_clip(&SmplOptions::default())
                .expect("valid")
        });
    });
    group.bench_function("joints_to_clip", |b| {
        b.iter(|| {
            black_box(&joints)
                .to_clip(&JointsOptions::default())
                .expect("valid")
        });
    });
    group.bench_function("forward_kinematics", |b| {
        b.iter(|| {
            for frame in 0..clip.frame_count() {
                black_box(clip.joint_positions(frame));
            }
        });
    });
    group.finish();

    let mut group = frames_group(criterion, "write");
    group.bench_function("bvh", |b| {
        b.iter(|| bvh::to_string(black_box(&clip), &BvhOptions::default()).expect("writable"));
    });
    group.bench_function("glb", |b| {
        b.iter(|| gltf::to_glb(black_box(&clip), &GltfOptions::default()).expect("writable"));
    });
    group.finish();
}

criterion_group!(benches, conversion);
criterion_main!(benches);
