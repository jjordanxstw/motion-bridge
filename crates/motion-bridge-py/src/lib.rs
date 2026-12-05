//! Python bindings for motion-bridge.
//!
//! The extension module `motion_bridge._motion_bridge` is wrapped by the
//! pure-Python package `motion_bridge`, which re-exports everything defined
//! here. Type stubs live in `python/motion_bridge/_motion_bridge.pyi`.
//!
//! Conventions shared with the Rust crate: meters, Y up, quaternions stored
//! as `(x, y, z, w)`, arrays of 64-bit floats.

// PyO3 extracts function arguments by value, so taking references is not an
// option for them.
#![allow(clippy::needless_pass_by_value)]

use std::path::{Path, PathBuf};

use motion_bridge::bvh::{self, BvhError, BvhOptions, LengthUnit};
use motion_bridge::glam::{DQuat, DVec3};
use motion_bridge::gltf::{self, GltfError, GltfOptions};
use motion_bridge::ik::{self, TwistMode};
use motion_bridge::joints::{BoneLengths, JointPositions, JointsError, JointsOptions};
use motion_bridge::npy::NpyArray;
use motion_bridge::retarget::{JointMap, RetargetError, RigNaming};
use motion_bridge::rotation::EulerOrder;
use motion_bridge::smpl::{SmplError, SmplLayout, SmplOptions, SmplParams};
use motion_bridge::{MotionClip, Skeleton, UpAxis};
use numpy::ndarray::{Array2, Array3};
use numpy::{AllowTypeChange, IntoPyArray, PyArray2, PyArray3, PyArrayLikeDyn};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};

/// Joint names, parents and rest offsets.
#[pyclass(module = "motion_bridge", name = "Skeleton", frozen)]
#[derive(Clone)]
struct PySkeleton {
    inner: Skeleton,
}

#[pymethods]
impl PySkeleton {
    /// Parses a skeleton from JSON, in the format of `to_json`.
    #[staticmethod]
    fn from_json(json: &str) -> PyResult<Self> {
        Skeleton::from_json(json)
            .map(|inner| Self { inner })
            .map_err(value_error)
    }

    /// Returns the approximate default skeleton of an SMPL layout.
    #[staticmethod]
    #[pyo3(signature = (layout = "smpl24"))]
    fn default(layout: &str) -> PyResult<Self> {
        Ok(Self {
            inner: parse_layout(layout)?.default_skeleton(),
        })
    }

    /// Serializes the skeleton to JSON.
    fn to_json(&self) -> String {
        self.inner.to_json()
    }

    /// The joint names, root first.
    #[getter]
    fn joint_names(&self) -> Vec<String> {
        joint_names(&self.inner)
    }

    /// The parent index of every joint, `None` for the root.
    #[getter]
    fn parents(&self) -> Vec<Option<usize>> {
        self.inner
            .joints()
            .iter()
            .map(|joint| joint.parent)
            .collect()
    }

    /// The rest offsets, shape `(joints, 3)`, in meters.
    #[getter]
    fn offsets<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> {
        offsets(py, &self.inner)
    }

    fn __len__(&self) -> usize {
        self.inner.joint_count()
    }

    fn __repr__(&self) -> String {
        format!("Skeleton(joints={})", self.inner.joint_count())
    }
}

/// How far the joints of a clip are from the joint positions it was made
/// from.
#[pyclass(module = "motion_bridge", name = "PositionError", frozen)]
struct PyPositionError {
    /// Mean distance over all joints and frames, in meters.
    #[pyo3(get)]
    mean: f64,
    /// Largest distance, in meters.
    #[pyo3(get)]
    max: f64,
    /// Frame of the largest distance.
    #[pyo3(get)]
    frame: usize,
    /// Name of the joint with the largest distance.
    #[pyo3(get)]
    joint: String,
}

#[pymethods]
impl PyPositionError {
    fn __repr__(&self) -> String {
        format!(
            "PositionError(mean={}, max={}, frame={}, joint={:?})",
            self.mean, self.max, self.frame, self.joint
        )
    }
}

/// An animation: a skeleton, a frame rate, root translations and local
/// joint rotations.
#[pyclass(module = "motion_bridge", name = "Clip", frozen)]
struct PyClip {
    inner: MotionClip,
    position_error: Option<(ik::PositionError, String)>,
}

impl PyClip {
    fn new(inner: MotionClip) -> Self {
        Self {
            inner,
            position_error: None,
        }
    }
}

#[pymethods]
impl PyClip {
    /// Frames per second.
    #[getter]
    fn fps(&self) -> f64 {
        self.inner.fps()
    }

    /// Number of frames.
    #[getter]
    fn frame_count(&self) -> usize {
        self.inner.frame_count()
    }

    /// Number of joints.
    #[getter]
    fn joint_count(&self) -> usize {
        self.inner.skeleton().joint_count()
    }

    /// The joint names, root first.
    #[getter]
    fn joint_names(&self) -> Vec<String> {
        joint_names(self.inner.skeleton())
    }

    /// The skeleton.
    #[getter]
    fn skeleton(&self) -> PySkeleton {
        PySkeleton {
            inner: self.inner.skeleton().clone(),
        }
    }

    /// Root translation of every frame, shape `(frames, 3)`, in meters.
    #[getter]
    fn root_translations<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> {
        let data: Vec<f64> = self
            .inner
            .root_translations()
            .iter()
            .flat_map(DVec3::to_array)
            .collect();
        Array2::from_shape_vec((self.inner.frame_count(), 3), data)
            .expect("one translation per frame")
            .into_pyarray(py)
    }

    /// Local joint rotations, shape `(frames, joints, 4)`, as unit
    /// quaternions `(x, y, z, w)`.
    #[getter]
    fn rotations<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray3<f64>> {
        let data: Vec<f64> = self
            .inner
            .rotations()
            .iter()
            .flat_map(DQuat::to_array)
            .collect();
        let shape = (self.inner.frame_count(), self.joint_count(), 4);
        Array3::from_shape_vec(shape, data)
            .expect("one rotation per joint and frame")
            .into_pyarray(py)
    }

    /// For clips made from joint positions, how far the clip's joints are
    /// from them; otherwise `None`.
    #[getter]
    fn position_error(&self) -> Option<PyPositionError> {
        self.position_error
            .as_ref()
            .map(|(error, joint)| PyPositionError {
                mean: error.mean,
                max: error.max,
                frame: error.max_frame,
                joint: joint.clone(),
            })
    }

    /// World position of every joint in every frame, shape
    /// `(frames, joints, 3)`, in meters.
    fn joint_positions<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray3<f64>> {
        let clip = &self.inner;
        let data: Vec<f64> = (0..clip.frame_count())
            .flat_map(|frame| clip.joint_positions(frame))
            .flat_map(|p| p.to_array())
            .collect();
        let shape = (clip.frame_count(), self.joint_count(), 3);
        Array3::from_shape_vec(shape, data)
            .expect("one position per joint and frame")
            .into_pyarray(py)
    }

    /// Returns the clip as BVH text.
    #[pyo3(signature = (*, rotation_order = "zxy", units = "cm", precision = 6))]
    fn to_bvh(&self, rotation_order: &str, units: &str, precision: usize) -> PyResult<String> {
        let options = bvh_options(rotation_order, units, precision)?;
        bvh::to_string(&self.inner, &options).map_err(bvh_error)
    }

    /// Writes the clip as a BVH file.
    #[pyo3(signature = (path, *, rotation_order = "zxy", units = "cm", precision = 6))]
    fn save_bvh(
        &self,
        path: PathBuf,
        rotation_order: &str,
        units: &str,
        precision: usize,
    ) -> PyResult<()> {
        let options = bvh_options(rotation_order, units, precision)?;
        bvh::write_file(&self.inner, path, &options).map_err(bvh_error)
    }

    /// Returns the clip as the bytes of a binary glTF (GLB) file.
    #[pyo3(signature = (*, animation_name = "motion"))]
    fn to_glb<'py>(&self, py: Python<'py>, animation_name: &str) -> PyResult<Bound<'py, PyBytes>> {
        let glb = gltf::to_glb(&self.inner, &gltf_options(animation_name)).map_err(gltf_error)?;
        Ok(PyBytes::new(py, &glb))
    }

    /// Writes the clip as a binary glTF (GLB) file. The animation is named
    /// after the file unless `animation_name` is given.
    #[pyo3(signature = (path, *, animation_name = None))]
    fn save_glb(&self, path: PathBuf, animation_name: Option<&str>) -> PyResult<()> {
        let name = animation_name
            .map(str::to_owned)
            .or_else(|| file_stem(&path))
            .unwrap_or_else(|| "motion".to_owned());
        gltf::write_glb_file(&self.inner, &path, &gltf_options(&name)).map_err(gltf_error)
    }

    /// Writes the clip as BVH or GLB, chosen by the file extension, with
    /// default options.
    fn save(&self, path: PathBuf) -> PyResult<()> {
        let extension = path
            .extension()
            .and_then(|extension| extension.to_str())
            .map(str::to_ascii_lowercase);
        match extension.as_deref() {
            Some("bvh") => self.save_bvh(path, "zxy", "cm", 6),
            Some("glb") => self.save_glb(path, None),
            _ => Err(PyValueError::new_err(format!(
                "cannot tell the format from `{}`; use a .bvh or .glb file name",
                path.display()
            ))),
        }
    }

    /// Returns a copy with renamed joints: `"mixamo"`, `"unreal"`, or a
    /// dict from current names to new names.
    fn rename_joints(&self, names: &Bound<'_, PyAny>) -> PyResult<Self> {
        let map = if let Ok(naming) = names.extract::<String>() {
            parse_naming(&naming)?.joint_map()
        } else if let Ok(dict) = names.cast::<PyDict>() {
            let pairs: Vec<(String, String)> = dict
                .iter()
                .map(|(from, to)| Ok((from.extract()?, to.extract()?)))
                .collect::<PyResult<_>>()?;
            JointMap::new(pairs).map_err(value_error)?
        } else {
            return Err(PyValueError::new_err(
                "names must be \"mixamo\", \"unreal\" or a dict from joint names to new names",
            ));
        };
        let inner = map.rename_clip(&self.inner).map_err(retarget_error)?;
        let position_error = self.position_error.as_ref().map(|(error, _)| {
            let joint = inner.skeleton().joints()[error.max_joint].name.clone();
            (*error, joint)
        });
        Ok(Self {
            inner,
            position_error,
        })
    }

    fn __repr__(&self) -> String {
        format!(
            "Clip(frames={}, fps={}, joints={})",
            self.inner.frame_count(),
            self.inner.fps(),
            self.joint_count()
        )
    }
}

/// Reads SMPL-family pose parameters from a `.npz` or `.npy` file.
#[pyfunction]
#[pyo3(signature = (path, *, layout = None, fps = None, up = "y", skeleton = None))]
fn read_smpl(
    py: Python<'_>,
    path: PathBuf,
    layout: Option<&str>,
    fps: Option<f64>,
    up: &str,
    skeleton: Option<Bound<'_, PySkeleton>>,
) -> PyResult<PyClip> {
    let options = smpl_options(layout, fps, up, skeleton.as_ref())?;
    py.detach(|| SmplParams::read_file(&path).and_then(|params| params.to_clip(&options)))
        .map(PyClip::new)
        .map_err(smpl_error)
}

/// Converts SMPL-family pose parameters held in arrays.
#[pyfunction]
#[pyo3(signature = (poses, trans = None, *, fps = None, layout = None, up = "y", skeleton = None))]
fn from_smpl(
    py: Python<'_>,
    poses: PyArrayLikeDyn<'_, f64, AllowTypeChange>,
    trans: Option<PyArrayLikeDyn<'_, f64, AllowTypeChange>>,
    fps: Option<f64>,
    layout: Option<&str>,
    up: &str,
    skeleton: Option<Bound<'_, PySkeleton>>,
) -> PyResult<PyClip> {
    let options = smpl_options(layout, fps, up, skeleton.as_ref())?;
    let poses = npy_array(&poses)?;
    let translations = match &trans {
        Some(trans) => {
            let trans = npy_array(trans)?;
            if !matches!(trans.shape(), [_, 3]) {
                return Err(PyValueError::new_err(format!(
                    "`trans` has shape {:?}, but expected (frames, 3)",
                    trans.shape()
                )));
            }
            Some(trans.into_data())
        }
        None => None,
    };
    py.detach(|| {
        let params = SmplParams::from_npy(poses)?;
        let params = SmplParams::new(
            params.poses().to_vec(),
            params.joint_count(),
            translations,
            None,
        )?;
        params.to_clip(&options)
    })
    .map(PyClip::new)
    .map_err(smpl_error)
}

/// Reads joint positions from a `.npy` or `.npz` file and recovers joint
/// rotations.
#[pyfunction]
#[pyo3(signature = (
    path, *, layout = None, fps = None, up = "y", skeleton = None,
    bone_lengths = "data", twist = "natural"
))]
#[allow(clippy::too_many_arguments, reason = "mirrors the keyword arguments")]
fn read_joints(
    py: Python<'_>,
    path: PathBuf,
    layout: Option<&str>,
    fps: Option<f64>,
    up: &str,
    skeleton: Option<Bound<'_, PySkeleton>>,
    bone_lengths: &str,
    twist: &str,
) -> PyResult<PyClip> {
    let options = joints_options(layout, fps, up, skeleton.as_ref(), bone_lengths, twist)?;
    let (clip, error) = py
        .detach(|| {
            JointPositions::read_file(&path).and_then(|data| data.to_clip_with_error(&options))
        })
        .map_err(joints_error)?;
    Ok(joints_clip(clip, error))
}

/// Recovers joint rotations from joint positions held in an array of shape
/// `(frames, joints, 3)` or `(frames, joints * 3)`.
#[pyfunction]
#[pyo3(signature = (
    positions, *, fps = None, layout = None, up = "y", skeleton = None,
    bone_lengths = "data", twist = "natural"
))]
#[allow(clippy::too_many_arguments, reason = "mirrors the keyword arguments")]
fn from_joints(
    py: Python<'_>,
    positions: PyArrayLikeDyn<'_, f64, AllowTypeChange>,
    fps: Option<f64>,
    layout: Option<&str>,
    up: &str,
    skeleton: Option<Bound<'_, PySkeleton>>,
    bone_lengths: &str,
    twist: &str,
) -> PyResult<PyClip> {
    let options = joints_options(layout, fps, up, skeleton.as_ref(), bone_lengths, twist)?;
    let array = npy_array(&positions)?;
    let (clip, error) = py
        .detach(|| {
            JointPositions::from_npy(array).and_then(|data| data.to_clip_with_error(&options))
        })
        .map_err(joints_error)?;
    Ok(joints_clip(clip, error))
}

/// Returns a joint map as `(name, new name)` pairs: `"mixamo"` or
/// `"unreal"`.
#[pyfunction]
fn joint_map(names: &str) -> PyResult<Vec<(String, String)>> {
    Ok(parse_naming(names)?
        .joint_map()
        .pairs()
        .map(|(from, to)| (from.to_owned(), to.to_owned()))
        .collect())
}

/// The `motion_bridge._motion_bridge` extension module.
#[pymodule(name = "_motion_bridge", gil_used = false)]
fn native_module(module: &Bound<'_, PyModule>) -> PyResult<()> {
    module.add("__version__", env!("CARGO_PKG_VERSION"))?;
    module.add_class::<PyClip>()?;
    module.add_class::<PySkeleton>()?;
    module.add_class::<PyPositionError>()?;
    module.add_function(wrap_pyfunction!(read_smpl, module)?)?;
    module.add_function(wrap_pyfunction!(from_smpl, module)?)?;
    module.add_function(wrap_pyfunction!(read_joints, module)?)?;
    module.add_function(wrap_pyfunction!(from_joints, module)?)?;
    module.add_function(wrap_pyfunction!(joint_map, module)?)?;
    Ok(())
}

fn joints_clip(clip: MotionClip, error: ik::PositionError) -> PyClip {
    let joint = clip.skeleton().joints()[error.max_joint].name.clone();
    PyClip {
        inner: clip,
        position_error: Some((error, joint)),
    }
}

/// Copies a NumPy array, of any numeric type, into an [`NpyArray`].
fn npy_array(array: &PyArrayLikeDyn<'_, f64, AllowTypeChange>) -> PyResult<NpyArray> {
    let view = array.as_array();
    let shape = view.shape().to_vec();
    let data: Vec<f64> = view.iter().copied().collect();
    NpyArray::new(shape, data).map_err(value_error)
}

fn smpl_options(
    layout: Option<&str>,
    fps: Option<f64>,
    up: &str,
    skeleton: Option<&Bound<'_, PySkeleton>>,
) -> PyResult<SmplOptions> {
    let mut options = SmplOptions::default();
    options.layout = layout.map(parse_layout).transpose()?;
    options.fps = fps;
    options.up_axis = parse_up(up)?;
    options.skeleton = skeleton.map(|skeleton| skeleton.get().inner.clone());
    Ok(options)
}

fn joints_options(
    layout: Option<&str>,
    fps: Option<f64>,
    up: &str,
    skeleton: Option<&Bound<'_, PySkeleton>>,
    bone_lengths: &str,
    twist: &str,
) -> PyResult<JointsOptions> {
    let mut options = JointsOptions::default();
    options.layout = layout.map(parse_layout).transpose()?;
    options.fps = fps;
    options.up_axis = parse_up(up)?;
    options.skeleton = skeleton.map(|skeleton| skeleton.get().inner.clone());
    options.bone_lengths = match bone_lengths {
        "data" => BoneLengths::FromData,
        "skeleton" => BoneLengths::FromSkeleton,
        other => {
            return Err(choice_error(
                "bone_lengths",
                other,
                "\"data\" or \"skeleton\"",
            ));
        }
    };
    options.twist = match twist {
        "natural" => TwistMode::Natural,
        "minimal" => TwistMode::Minimal,
        other => return Err(choice_error("twist", other, "\"natural\" or \"minimal\"")),
    };
    Ok(options)
}

fn bvh_options(rotation_order: &str, units: &str, precision: usize) -> PyResult<BvhOptions> {
    let mut options = BvhOptions::default();
    options.rotation_order = rotation_order.parse::<EulerOrder>().map_err(value_error)?;
    options.unit = match units {
        "m" => LengthUnit::Meters,
        "cm" => LengthUnit::Centimeters,
        "mm" => LengthUnit::Millimeters,
        other => return Err(choice_error("units", other, "\"m\", \"cm\" or \"mm\"")),
    };
    options.precision = precision;
    Ok(options)
}

fn gltf_options(animation_name: &str) -> GltfOptions {
    let mut options = GltfOptions::default();
    animation_name.clone_into(&mut options.animation_name);
    options
}

fn parse_layout(layout: &str) -> PyResult<SmplLayout> {
    match layout {
        "smpl24" => Ok(SmplLayout::Smpl24),
        "body22" => Ok(SmplLayout::Body22),
        other => Err(choice_error("layout", other, "\"smpl24\" or \"body22\"")),
    }
}

fn parse_up(up: &str) -> PyResult<UpAxis> {
    match up {
        "y" | "Y" => Ok(UpAxis::Y),
        "z" | "Z" => Ok(UpAxis::Z),
        other => Err(choice_error("up", other, "\"y\" or \"z\"")),
    }
}

fn parse_naming(names: &str) -> PyResult<RigNaming> {
    RigNaming::ALL
        .into_iter()
        .find(|naming| naming.to_string() == names)
        .ok_or_else(|| choice_error("names", names, "\"mixamo\" or \"unreal\""))
}

fn choice_error(name: &str, value: &str, expected: &str) -> PyErr {
    PyValueError::new_err(format!("invalid {name} {value:?}: expected {expected}"))
}

fn joint_names(skeleton: &Skeleton) -> Vec<String> {
    skeleton
        .joints()
        .iter()
        .map(|joint| joint.name.clone())
        .collect()
}

fn offsets<'py>(py: Python<'py>, skeleton: &Skeleton) -> Bound<'py, PyArray2<f64>> {
    let data: Vec<f64> = skeleton
        .joints()
        .iter()
        .flat_map(|joint| joint.offset.to_array())
        .collect();
    Array2::from_shape_vec((skeleton.joint_count(), 3), data)
        .expect("one offset per joint")
        .into_pyarray(py)
}

fn file_stem(path: &Path) -> Option<String> {
    path.file_stem()
        .and_then(|stem| stem.to_str())
        .map(str::to_owned)
}

fn value_error(error: impl std::fmt::Display) -> PyErr {
    PyValueError::new_err(error.to_string())
}

// I/O errors become Python's OSError subclasses (FileNotFoundError, ...);
// everything else is a ValueError.

fn smpl_error(error: SmplError) -> PyErr {
    match error {
        SmplError::Io(error) => error.into(),
        other => value_error(other),
    }
}

fn joints_error(error: JointsError) -> PyErr {
    match error {
        JointsError::Io(error) => error.into(),
        other => value_error(other),
    }
}

fn bvh_error(error: BvhError) -> PyErr {
    match error {
        BvhError::Io(error) => error.into(),
        other => value_error(other),
    }
}

fn gltf_error(error: GltfError) -> PyErr {
    match error {
        GltfError::Io(error) => error.into(),
        other => value_error(other),
    }
}

fn retarget_error(error: RetargetError) -> PyErr {
    value_error(error)
}
