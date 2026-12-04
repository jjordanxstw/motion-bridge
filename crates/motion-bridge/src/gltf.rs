//! Writing motion clips as binary glTF 2.0 (GLB) files.
//!
//! The file contains:
//!
//! - one node per joint, named after the joint, with the rest offset as its
//!   translation, arranged in the skeleton's hierarchy;
//! - a skin that lists the joints with their inverse bind matrices, so that
//!   importers such as Blender's build an armature from the nodes (there is
//!   no mesh);
//! - one animation with a translation channel for the root and a rotation
//!   channel for every joint, sampled at the clip's frame times with linear
//!   interpolation.
//!
//! glTF uses the same conventions as the canonical form (right-handed, Y-up,
//! meters), so no conversion is needed. Values are stored as 32-bit floats,
//! as glTF requires. Output is deterministic.
//!
//! # Example
//!
//! ```
//! use motion_bridge::gltf::{self, GltfOptions};
//! use motion_bridge::glam::{DQuat, DVec3};
//! use motion_bridge::{Joint, MotionClip, Skeleton};
//!
//! let skeleton = Skeleton::new(vec![
//!     Joint::new("hips", None, DVec3::ZERO),
//!     Joint::new("spine", Some(0), DVec3::new(0.0, 0.5, 0.0)),
//! ])?;
//! let clip = MotionClip::new(skeleton, 30.0, vec![DVec3::ZERO], vec![DQuat::IDENTITY; 2])?;
//!
//! let glb = gltf::to_glb(&clip, &GltfOptions::default())?;
//! assert_eq!(&glb[..4], b"glTF");
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

use glam::{DQuat, DVec3};
use serde_json::{Value, json};
use thiserror::Error;

use crate::MotionClip;

/// `componentType` for 32-bit floats.
const FLOAT: u32 = 5126;
/// GLB chunk type of the JSON chunk: "JSON" in ASCII, little-endian.
const CHUNK_JSON: u32 = 0x4E4F_534A;
/// GLB chunk type of the binary chunk: "BIN\0" in ASCII, little-endian.
const CHUNK_BIN: u32 = 0x004E_4942;

/// Options for writing glTF.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct GltfOptions {
    /// Name of the animation, which tools show as the clip or action name.
    /// Defaults to `motion`.
    pub animation_name: String,
}

impl Default for GltfOptions {
    fn default() -> Self {
        Self {
            animation_name: "motion".to_owned(),
        }
    }
}

/// Returns `clip` as the bytes of a GLB file.
///
/// # Errors
///
/// Returns [`GltfError::TooLarge`] if the clip does not fit in a GLB file,
/// which is limited to 4 GiB.
pub fn to_glb(clip: &MotionClip, options: &GltfOptions) -> Result<Vec<u8>, GltfError> {
    let (document, mut bin) = build(clip, options)?;
    let mut json = document.to_string().into_bytes();
    pad(&mut json, b' ');
    pad(&mut bin, 0);

    let total = 12 + 8 + json.len() + 8 + bin.len();
    let mut glb = Vec::with_capacity(total);
    let total = u32::try_from(total).map_err(|_| GltfError::TooLarge)?;
    glb.extend_from_slice(b"glTF");
    glb.extend_from_slice(&2u32.to_le_bytes());
    glb.extend_from_slice(&total.to_le_bytes());
    for (kind, chunk) in [(CHUNK_JSON, &json), (CHUNK_BIN, &bin)] {
        // Both lengths are below `total`, which fits in a u32.
        let length = u32::try_from(chunk.len()).map_err(|_| GltfError::TooLarge)?;
        glb.extend_from_slice(&length.to_le_bytes());
        glb.extend_from_slice(&kind.to_le_bytes());
        glb.extend_from_slice(chunk);
    }
    Ok(glb)
}

/// Writes `clip` as GLB to `writer`.
///
/// # Errors
///
/// Returns [`GltfError::TooLarge`] if the clip does not fit in a GLB file,
/// or [`GltfError::Io`] if writing fails.
pub fn write_glb<W: Write>(
    clip: &MotionClip,
    mut writer: W,
    options: &GltfOptions,
) -> Result<(), GltfError> {
    writer.write_all(&to_glb(clip, options)?)?;
    writer.flush()?;
    Ok(())
}

/// Writes `clip` as a GLB file at `path`, replacing any existing file.
///
/// # Errors
///
/// Returns [`GltfError::TooLarge`] if the clip does not fit in a GLB file,
/// or [`GltfError::Io`] if the file cannot be written.
pub fn write_glb_file(
    clip: &MotionClip,
    path: impl AsRef<Path>,
    options: &GltfOptions,
) -> Result<(), GltfError> {
    // Build the file before creating it, so that nothing is left behind on
    // error.
    let glb = to_glb(clip, options)?;
    let mut writer = BufWriter::new(File::create(path)?);
    writer.write_all(&glb)?;
    writer.flush()?;
    Ok(())
}

/// The ways in which writing glTF can fail.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum GltfError {
    /// Writing failed.
    #[error(transparent)]
    Io(#[from] std::io::Error),
    /// The clip is too large for a GLB file, which is limited to 4 GiB.
    #[error("the clip is too large for a GLB file, which is limited to 4 GiB")]
    TooLarge,
}

/// Collects accessors and their data in the binary buffer.
#[derive(Default)]
struct Buffer {
    bin: Vec<u8>,
    views: Vec<Value>,
    accessors: Vec<Value>,
}

impl Buffer {
    /// Appends float data as a new buffer view and accessor, and returns the
    /// accessor's index.
    fn push(&mut self, kind: &str, components: usize, values: &[f32], min_max: bool) -> usize {
        let offset = self.bin.len();
        self.bin
            .extend(values.iter().flat_map(|value| value.to_le_bytes()));
        self.views.push(json!({
            "buffer": 0,
            "byteOffset": offset,
            "byteLength": values.len() * 4,
        }));
        let mut accessor = json!({
            "bufferView": self.views.len() - 1,
            "componentType": FLOAT,
            "count": values.len() / components,
            "type": kind,
        });
        if min_max {
            let (min, max) = min_max_of(values, components);
            accessor["min"] = json!(min);
            accessor["max"] = json!(max);
        }
        self.accessors.push(accessor);
        self.accessors.len() - 1
    }
}

/// Builds the glTF JSON document and the binary buffer.
fn build(clip: &MotionClip, options: &GltfOptions) -> Result<(Value, Vec<u8>), GltfError> {
    let joints = clip.skeleton().joints();
    let frames = clip.frame_count();
    let mut buffer = Buffer::default();

    let times: Vec<f32> = (0..frames)
        .map(|frame| to_f32(clip.frame_time(frame)))
        .collect();
    let times = buffer.push("SCALAR", 1, &times, true);

    let root_offset = joints[0].offset;
    let translations: Vec<f32> = clip
        .root_translations()
        .iter()
        .flat_map(|t| vec3(root_offset + *t))
        .collect();
    let translations = buffer.push("VEC3", 3, &translations, false);

    let mut samplers =
        vec![json!({ "input": times, "output": translations, "interpolation": "LINEAR" })];
    let mut channels =
        vec![json!({ "sampler": 0, "target": { "node": 0, "path": "translation" } })];
    for joint in 0..joints.len() {
        let rotations: Vec<f32> = (0..frames)
            .flat_map(|frame| quat(clip.frame_rotations(frame)[joint]))
            .collect();
        let output = buffer.push("VEC4", 4, &rotations, false);
        samplers.push(json!({ "input": times, "output": output, "interpolation": "LINEAR" }));
        channels.push(json!({
            "sampler": samplers.len() - 1,
            "target": { "node": joint, "path": "rotation" },
        }));
    }

    // In the rest pose every joint has the identity rotation, so its bind
    // matrix is a translation to its rest position.
    let inverse_bind: Vec<f32> = clip
        .skeleton()
        .rest_positions()
        .into_iter()
        .flat_map(|position| {
            let [x, y, z] = vec3(-position);
            [
                1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, x, y, z, 1.0,
            ]
        })
        .collect();
    let inverse_bind = buffer.push("MAT4", 16, &inverse_bind, false);

    let nodes: Vec<Value> = joints
        .iter()
        .enumerate()
        .map(|(index, joint)| {
            let mut node = json!({ "name": joint.name, "translation": vec3(joint.offset) });
            let children: Vec<usize> = clip.skeleton().children(index).collect();
            if !children.is_empty() {
                node["children"] = json!(children);
            }
            node
        })
        .collect();

    if u32::try_from(buffer.bin.len()).is_err() {
        return Err(GltfError::TooLarge);
    }
    let document = json!({
        "asset": {
            "version": "2.0",
            "generator": format!("motion-bridge {}", crate::VERSION),
        },
        "scene": 0,
        "scenes": [{ "nodes": [0] }],
        "nodes": nodes,
        "skins": [{
            "name": "skeleton",
            "joints": (0..joints.len()).collect::<Vec<_>>(),
            "skeleton": 0,
            "inverseBindMatrices": inverse_bind,
        }],
        "animations": [{
            "name": options.animation_name,
            "samplers": samplers,
            "channels": channels,
        }],
        "buffers": [{ "byteLength": buffer.bin.len() }],
        "bufferViews": buffer.views,
        "accessors": buffer.accessors,
    });
    Ok((document, buffer.bin))
}

#[allow(clippy::cast_possible_truncation, reason = "glTF stores 32-bit floats")]
fn to_f32(value: f64) -> f32 {
    value as f32
}

fn vec3(v: DVec3) -> [f32; 3] {
    v.to_array().map(to_f32)
}

/// Converts a unit quaternion to `[x, y, z, w]` in single precision,
/// renormalized after rounding.
fn quat(rotation: DQuat) -> [f32; 4] {
    let components = rotation.to_array().map(to_f32);
    let length = components.iter().map(|c| c * c).sum::<f32>().sqrt();
    components.map(|c| c / length)
}

/// Returns the per-component minimum and maximum of interleaved values.
fn min_max_of(values: &[f32], components: usize) -> (Vec<f32>, Vec<f32>) {
    let mut min = vec![f32::INFINITY; components];
    let mut max = vec![f32::NEG_INFINITY; components];
    for element in values.chunks_exact(components) {
        for (i, &value) in element.iter().enumerate() {
            min[i] = min[i].min(value);
            max[i] = max[i].max(value);
        }
    }
    (min, max)
}

/// Pads `bytes` with `fill` to a multiple of four bytes, as GLB chunks
/// require.
fn pad(bytes: &mut Vec<u8>, fill: u8) {
    while bytes.len() % 4 != 0 {
        bytes.push(fill);
    }
}
