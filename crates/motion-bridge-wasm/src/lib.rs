//! WebAssembly bindings for motion-bridge.
//!
//! The browser previewer in `web/` loads this module and calls [`convert`]
//! with the bytes of a `.npy` or `.npz` file. Everything happens locally in
//! the browser; no file is uploaded.
//!
//! The conversion itself is plain Rust ([`convert_bytes`]), so it can be
//! tested natively; the `#[wasm_bindgen]` functions only translate types and
//! errors for JavaScript.

use std::io::Cursor;

use motion_bridge::bvh::{self, BvhOptions};
use motion_bridge::gltf::{self, GltfOptions};
use motion_bridge::joints::{JointPositions, JointsOptions};
use motion_bridge::retarget::RigNaming;
use motion_bridge::smpl::{SmplLayout, SmplOptions, SmplParams};
use motion_bridge::{MotionClip, UpAxis};
use wasm_bindgen::prelude::*;

/// What the input file holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Input {
    /// SMPL-family pose parameters.
    Smpl,
    /// Joint positions; rotations are recovered with inverse kinematics.
    Joints,
}

/// The file format to produce.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Output {
    /// Binary glTF.
    Glb,
    /// BVH text.
    Bvh,
}

/// The options of a conversion.
#[derive(Debug, Clone, PartialEq)]
pub struct Request {
    /// What the input holds.
    pub input: Input,
    /// The format to produce.
    pub output: Output,
    /// The up axis of the input.
    pub up_axis: UpAxis,
    /// The SMPL layout, or `None` to follow the input.
    pub layout: Option<SmplLayout>,
    /// The frame rate, or `None` to use the file's or the default.
    pub fps: Option<f64>,
    /// Rig names to rename the joints to, if any.
    pub joint_names: Option<RigNaming>,
}

impl Request {
    /// Parses the string options passed from JavaScript.
    ///
    /// `layout` and `joint_names` may be empty for "automatic" and "keep
    /// the SMPL names".
    ///
    /// # Errors
    ///
    /// Returns a message that names the first invalid option.
    pub fn parse(
        input: &str,
        output: &str,
        up_axis: &str,
        layout: &str,
        joint_names: &str,
        fps: Option<f64>,
    ) -> Result<Self, String> {
        let input = match input {
            "smpl" => Input::Smpl,
            "joints" => Input::Joints,
            other => return Err(invalid("input", other, "\"smpl\" or \"joints\"")),
        };
        let output = match output {
            "glb" => Output::Glb,
            "bvh" => Output::Bvh,
            other => return Err(invalid("output", other, "\"glb\" or \"bvh\"")),
        };
        let up_axis = match up_axis {
            "y" => UpAxis::Y,
            "z" => UpAxis::Z,
            other => return Err(invalid("up axis", other, "\"y\" or \"z\"")),
        };
        let layout = match layout {
            "" => None,
            "smpl24" => Some(SmplLayout::Smpl24),
            "body22" => Some(SmplLayout::Body22),
            other => return Err(invalid("layout", other, "\"smpl24\" or \"body22\"")),
        };
        let joint_names = match joint_names {
            "" | "smpl" => None,
            other => Some(
                RigNaming::ALL
                    .into_iter()
                    .find(|naming| naming.to_string() == other)
                    .ok_or_else(|| invalid("joint names", other, "\"mixamo\" or \"unreal\""))?,
            ),
        };
        Ok(Self {
            input,
            output,
            up_axis,
            layout,
            fps,
            joint_names,
        })
    }
}

/// The result of [`convert_bytes`].
#[derive(Debug, Clone, PartialEq)]
pub struct Converted {
    /// The output file.
    pub bytes: Vec<u8>,
    /// The converted clip.
    pub clip: MotionClip,
    /// Whether the input had its own frame rate.
    pub file_has_fps: bool,
    /// For joint positions, the largest distance between the clip's joints
    /// and the input, in meters.
    pub max_position_error: Option<f64>,
}

/// Converts the bytes of a `.npy` or `.npz` file.
///
/// # Errors
///
/// Returns the error message of the reader, the converter or the writer.
pub fn convert_bytes(input: &[u8], request: &Request) -> Result<Converted, String> {
    let (clip, file_has_fps, max_position_error) = match request.input {
        Input::Smpl => {
            let params = SmplParams::read(Cursor::new(input)).map_err(|e| e.to_string())?;
            let mut options = SmplOptions::default();
            options.layout = request.layout;
            options.fps = request.fps;
            options.up_axis = request.up_axis;
            let clip = params.to_clip(&options).map_err(|e| e.to_string())?;
            (clip, params.fps().is_some(), None)
        }
        Input::Joints => {
            let positions = JointPositions::read(Cursor::new(input)).map_err(|e| e.to_string())?;
            let mut options = JointsOptions::default();
            options.layout = request.layout;
            options.fps = request.fps;
            options.up_axis = request.up_axis;
            let (clip, error) = positions
                .to_clip_with_error(&options)
                .map_err(|e| e.to_string())?;
            (clip, positions.fps().is_some(), Some(error.max))
        }
    };
    let clip = match request.joint_names {
        Some(naming) => naming
            .joint_map()
            .rename_clip(&clip)
            .map_err(|e| e.to_string())?,
        None => clip,
    };
    let bytes = match request.output {
        Output::Glb => gltf::to_glb(&clip, &GltfOptions::default()).map_err(|e| e.to_string())?,
        Output::Bvh => bvh::to_string(&clip, &BvhOptions::default())
            .map_err(|e| e.to_string())?
            .into_bytes(),
    };
    Ok(Converted {
        bytes,
        clip,
        file_has_fps,
        max_position_error,
    })
}

fn invalid(what: &str, value: &str, expected: &str) -> String {
    format!("invalid {what} {value:?}: expected {expected}")
}

/// A finished conversion, as seen from JavaScript.
#[wasm_bindgen]
pub struct Conversion {
    converted: Converted,
}

#[wasm_bindgen]
impl Conversion {
    /// The output file: GLB bytes or BVH text as UTF-8.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn bytes(&self) -> Vec<u8> {
        self.converted.bytes.clone()
    }

    /// Number of frames.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn frames(&self) -> usize {
        self.converted.clip.frame_count()
    }

    /// Frames per second.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn fps(&self) -> f64 {
        self.converted.clip.fps()
    }

    /// Whether the input file had its own frame rate.
    #[wasm_bindgen(getter, js_name = fileHasFps)]
    #[must_use]
    pub fn file_has_fps(&self) -> bool {
        self.converted.file_has_fps
    }

    /// Number of joints.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn joints(&self) -> usize {
        self.converted.clip.skeleton().joint_count()
    }

    /// The joint names, root first.
    #[wasm_bindgen(getter, js_name = jointNames)]
    #[must_use]
    pub fn joint_names(&self) -> Vec<String> {
        self.converted
            .clip
            .skeleton()
            .joints()
            .iter()
            .map(|joint| joint.name.clone())
            .collect()
    }

    /// For joint positions, the largest distance between the clip's joints
    /// and the input, in meters; otherwise `undefined`.
    #[wasm_bindgen(getter, js_name = maxPositionError)]
    #[must_use]
    pub fn max_position_error(&self) -> Option<f64> {
        self.converted.max_position_error
    }
}

/// Converts a `.npy` or `.npz` file to GLB or BVH.
///
/// - `input`: `"smpl"` or `"joints"`;
/// - `output`: `"glb"` or `"bvh"`;
/// - `up`: `"y"` or `"z"`;
/// - `layout`: `""` (follow the input), `"smpl24"` or `"body22"`;
/// - `joint_names`: `""` (keep SMPL names), `"mixamo"` or `"unreal"`;
/// - `fps`: the frame rate, or `undefined` to use the file's or 20.
///
/// # Errors
///
/// Throws an `Error` with a message if an option is invalid or the file
/// cannot be converted.
#[wasm_bindgen]
pub fn convert(
    bytes: &[u8],
    input: &str,
    output: &str,
    up: &str,
    layout: &str,
    joint_names: &str,
    fps: Option<f64>,
) -> Result<Conversion, JsError> {
    let request = Request::parse(input, output, up, layout, joint_names, fps)
        .map_err(|message| JsError::new(&message))?;
    convert_bytes(bytes, &request)
        .map(|converted| Conversion { converted })
        .map_err(|message| JsError::new(&message))
}

/// Returns the version of motion-bridge.
#[wasm_bindgen]
#[must_use]
pub fn version() -> String {
    motion_bridge::VERSION.to_owned()
}
