//! Writes sample BVH and GLB files from a procedural walk cycle: from SMPL
//! parameters, and from the joint positions of the same walk, recovered
//! with inverse kinematics, also with Mixamo joint names.
//!
//! ```text
//! cargo run -p motion-bridge --example sample_files -- <output directory>
//! ```
//!
//! CI runs this and checks every GLB file with the Khronos glTF Validator.

use std::error::Error;
use std::f64::consts::TAU;
use std::fs;
use std::path::PathBuf;

use motion_bridge::bvh::{self, BvhOptions};
use motion_bridge::glam::DVec3;
use motion_bridge::gltf::{self, GltfOptions};
use motion_bridge::joints::{JointPositions, JointsOptions};
use motion_bridge::retarget::RigNaming;
use motion_bridge::smpl::{SmplLayout, SmplOptions, SmplParams};
use motion_bridge::{Joint, MotionClip, Skeleton};

/// Builds two seconds of a simple walk cycle as SMPL axis-angle parameters:
/// the legs and arms swing and the body moves forward along +Z.
fn walk(frames: usize, fps: f64) -> SmplParams {
    let joints = 24;
    let mut poses = vec![0.0; frames * joints * 3];
    let mut translations = Vec::with_capacity(frames * 3);
    let set = |poses: &mut Vec<f64>, frame: usize, joint: usize, axis_angle: [f64; 3]| {
        let start = (frame * joints + joint) * 3;
        poses[start..start + 3].copy_from_slice(&axis_angle);
    };
    for frame in 0..frames {
        #[allow(clippy::cast_precision_loss)]
        let time = frame as f64 / fps;
        let phase = TAU * time;
        let swing = 0.5 * phase.sin();
        set(&mut poses, frame, 1, [-swing, 0.0, 0.0]); // left hip
        set(&mut poses, frame, 2, [swing, 0.0, 0.0]); // right hip
        set(&mut poses, frame, 4, [0.6 * (1.0 + phase.cos()), 0.0, 0.0]); // left knee
        set(&mut poses, frame, 5, [0.6 * (1.0 - phase.cos()), 0.0, 0.0]); // right knee
        set(&mut poses, frame, 16, [swing, 0.0, -1.2]); // left shoulder
        set(&mut poses, frame, 17, [-swing, 0.0, 1.2]); // right shoulder
        set(&mut poses, frame, 0, [0.0, 0.1 * phase.sin(), 0.0]); // pelvis twist
        translations.extend([0.0, 0.92 + 0.02 * (2.0 * phase).cos(), 1.2 * time]);
    }
    SmplParams::new(poses, joints, Some(translations), Some(fps)).expect("valid parameters")
}

fn main() -> Result<(), Box<dyn Error>> {
    let directory: PathBuf = std::env::args_os()
        .nth(1)
        .ok_or("usage: sample_files <output directory>")?
        .into();
    fs::create_dir_all(&directory)?;

    let params = walk(60, 30.0);
    let full = params.to_clip(&SmplOptions::default())?;
    let mut body_options = SmplOptions::default();
    body_options.layout = Some(SmplLayout::Body22);
    let body = params.to_clip(&body_options)?;

    // The same walk as joint positions, as a HumanML3D-style model would
    // write them, turned back into rotations.
    let positions = (0..body.frame_count())
        .flat_map(|frame| body.joint_positions(frame))
        .collect();
    let joints =
        JointPositions::new(positions, 22, Some(body.fps()))?.to_clip(&JointsOptions::default())?;
    let mixamo = RigNaming::Mixamo.joint_map().rename_clip(&joints)?;

    let single_joint = Skeleton::new(vec![Joint::new("root", None, DVec3::ZERO)])?;
    let still = MotionClip::new(
        single_joint,
        24.0,
        vec![DVec3::new(0.0, 1.0, 0.0)],
        vec![motion_bridge::glam::DQuat::IDENTITY],
    )?;

    for (name, clip) in [
        ("walk_smpl24", &full),
        ("walk_body22", &body),
        ("walk_joints", &joints),
        ("walk_mixamo", &mixamo),
        ("still", &still),
    ] {
        let mut gltf_options = GltfOptions::default();
        name.clone_into(&mut gltf_options.animation_name);
        gltf::write_glb_file(clip, directory.join(format!("{name}.glb")), &gltf_options)?;
        bvh::write_file(
            clip,
            directory.join(format!("{name}.bvh")),
            &BvhOptions::default(),
        )?;
        println!("wrote {name}.glb and {name}.bvh");
    }
    Ok(())
}
