//! Command-line interface for `motion-bridge`.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use anyhow::{Context, Result, bail};
use clap::{Args, Parser, Subcommand, ValueEnum};
use motion_bridge::bvh::{self, BvhOptions, LengthUnit};
use motion_bridge::gltf::{self, GltfOptions};
use motion_bridge::ik::{PositionError, TwistMode};
use motion_bridge::joints::{BoneLengths, JointPositions, JointsOptions};
use motion_bridge::retarget::{JointMap, RigNaming};
use motion_bridge::rotation::EulerOrder;
use motion_bridge::smpl::{DEFAULT_FPS, SmplLayout, SmplOptions, SmplParams};
use motion_bridge::{MotionClip, Skeleton, UpAxis};

/// Above this largest distance between the clip's joints and joint
/// positions in the input, in meters, `convert` explains why.
const LARGE_POSITION_ERROR: f64 = 0.01;

/// Convert text-to-motion model output into standard animation formats.
#[derive(Debug, Parser)]
#[command(name = "motion-bridge", version = motion_bridge::VERSION, about)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Convert a motion file to another format.
    ///
    /// Reads SMPL-family pose parameters, or joint positions with
    /// `--from joints`, from a .npz or .npy file and writes a BVH or binary
    /// glTF (.glb) file.
    Convert(ConvertArgs),
    /// Print the approximate default skeleton for an SMPL layout as JSON.
    ///
    /// Edit the offsets and pass the file to `convert --skeleton` to use
    /// your own proportions.
    Skeleton(SkeletonArgs),
    /// Print a built-in joint map, from SMPL names to a rig's names, as
    /// JSON.
    ///
    /// Edit the names and pass the file to `convert --joint-map` to rename
    /// joints for another rig.
    JointMap(JointMapArgs),
}

#[derive(Debug, Args)]
struct ConvertArgs {
    /// Input file.
    input: PathBuf,

    /// Output file [default: the input path with the output format's
    /// extension].
    #[arg(short, long)]
    output: Option<PathBuf>,

    /// Input format.
    #[arg(long, value_enum, default_value_t = InputFormat::Smpl)]
    from: InputFormat,

    /// Output format [default: taken from the output file's extension].
    #[arg(long, value_enum)]
    to: Option<OutputFormat>,

    /// Frame rate in frames per second [default: from the input file, or
    /// 20].
    #[arg(long)]
    fps: Option<f64>,

    /// Joints to keep [default: the joints of --skeleton if given, else
    /// smpl24 if the input has 24 joints and body22 otherwise]. For joint
    /// positions, the first joints of the input are read as this layout.
    #[arg(long, value_enum)]
    layout: Option<Layout>,

    /// The up axis of the input data; use z for AMASS.
    #[arg(long, value_enum, default_value_t = Up::Y)]
    up: Up,

    /// JSON skeleton definition with the rest offsets to use [default: an
    /// approximate built-in skeleton]. For joint positions it may have any
    /// joint tree, with one joint per joint in the input.
    #[arg(long, value_name = "FILE")]
    skeleton: Option<PathBuf>,

    /// Where bone lengths come from, for joint positions [default: data].
    #[arg(long, value_enum)]
    bone_lengths: Option<BoneLengthSource>,

    /// How to twist bones, which joint positions do not show, for joint
    /// positions [default: natural].
    #[arg(long, value_enum)]
    twist: Option<Twist>,

    /// Rename the joints to the names of a common rig, so that retargeting
    /// tools match them.
    #[arg(long, value_enum, conflicts_with = "joint_map")]
    joint_names: Option<Naming>,

    /// Rename the joints with a JSON joint map; `motion-bridge joint-map`
    /// prints one to start from.
    #[arg(long, value_name = "FILE")]
    joint_map: Option<PathBuf>,

    /// Rotation channel order, for BVH output [default: zxy].
    #[arg(long, value_enum)]
    rotation_order: Option<RotationOrder>,

    /// Length unit, for BVH output [default: cm].
    #[arg(long, value_enum)]
    units: Option<Unit>,

    /// Digits after the decimal point, for BVH output [default: 6].
    #[arg(long, value_parser = clap::value_parser!(u8).range(0..=15))]
    precision: Option<u8>,

    /// Do not print a summary.
    #[arg(short, long)]
    quiet: bool,
}

#[derive(Debug, Args)]
struct SkeletonArgs {
    /// The SMPL layout.
    #[arg(long, value_enum, default_value_t = Layout::Smpl24)]
    layout: Layout,

    /// Write to this file instead of standard output.
    #[arg(short, long)]
    output: Option<PathBuf>,
}

#[derive(Debug, Args)]
struct JointMapArgs {
    /// The rig whose names the map uses.
    #[arg(long, value_enum, default_value_t = Naming::Mixamo)]
    names: Naming,

    /// Write to this file instead of standard output.
    #[arg(short, long)]
    output: Option<PathBuf>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum InputFormat {
    /// SMPL-family pose parameters (.npz or .npy).
    Smpl,
    /// Joint positions (.npy or .npz) of shape [frames, joints, 3], such as
    /// HumanML3D-style output; rotations are recovered with inverse
    /// kinematics.
    Joints,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum BoneLengthSource {
    /// Measure the bones in the input; joints follow the input closely.
    Data,
    /// Keep the skeleton's bone lengths; only bone directions follow the
    /// input.
    Skeleton,
}

impl From<BoneLengthSource> for BoneLengths {
    fn from(source: BoneLengthSource) -> Self {
        match source {
            BoneLengthSource::Data => Self::FromData,
            BoneLengthSource::Skeleton => Self::FromSkeleton,
        }
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum Naming {
    /// Adobe Mixamo names, such as `Hips` and `LeftUpLeg`.
    Mixamo,
    /// Unreal Engine mannequin names, such as `pelvis` and `thigh_l`.
    Unreal,
}

impl From<Naming> for RigNaming {
    fn from(naming: Naming) -> Self {
        match naming {
            Naming::Mixamo => Self::Mixamo,
            Naming::Unreal => Self::Unreal,
        }
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum Twist {
    /// Bend knees and elbows about their hinge axes and spread spine twist.
    Natural,
    /// Never twist a bone relative to its parent.
    Minimal,
}

impl From<Twist> for TwistMode {
    fn from(twist: Twist) -> Self {
        match twist {
            Twist::Natural => Self::Natural,
            Twist::Minimal => Self::Minimal,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum OutputFormat {
    /// Biovision Hierarchy (.bvh).
    Bvh,
    /// Binary glTF 2.0 (.glb).
    Glb,
}

impl OutputFormat {
    fn extension(self) -> &'static str {
        match self {
            Self::Bvh => "bvh",
            Self::Glb => "glb",
        }
    }

    fn from_path(path: &Path) -> Option<Self> {
        let extension = path.extension()?.to_str()?;
        Self::value_variants()
            .iter()
            .copied()
            .find(|format| format.extension().eq_ignore_ascii_case(extension))
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum Layout {
    /// All 24 SMPL joints.
    Smpl24,
    /// The 22 body joints shared by SMPL, SMPL-H, SMPL-X and HumanML3D.
    Body22,
}

impl From<Layout> for SmplLayout {
    fn from(layout: Layout) -> Self {
        match layout {
            Layout::Smpl24 => Self::Smpl24,
            Layout::Body22 => Self::Body22,
        }
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum Up {
    /// Y up, as in SMPL and HumanML3D.
    Y,
    /// Z up, as in AMASS.
    Z,
}

impl From<Up> for UpAxis {
    fn from(up: Up) -> Self {
        match up {
            Up::Y => Self::Y,
            Up::Z => Self::Z,
        }
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum RotationOrder {
    Xyz,
    Xzy,
    Yxz,
    Yzx,
    Zxy,
    Zyx,
}

impl From<RotationOrder> for EulerOrder {
    fn from(order: RotationOrder) -> Self {
        match order {
            RotationOrder::Xyz => Self::Xyz,
            RotationOrder::Xzy => Self::Xzy,
            RotationOrder::Yxz => Self::Yxz,
            RotationOrder::Yzx => Self::Yzx,
            RotationOrder::Zxy => Self::Zxy,
            RotationOrder::Zyx => Self::Zyx,
        }
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum Unit {
    /// Meters.
    M,
    /// Centimeters.
    Cm,
    /// Millimeters.
    Mm,
}

impl From<Unit> for LengthUnit {
    fn from(unit: Unit) -> Self {
        match unit {
            Unit::M => Self::Meters,
            Unit::Cm => Self::Centimeters,
            Unit::Mm => Self::Millimeters,
        }
    }
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    let result = match cli.command {
        Command::Convert(args) => convert(&args),
        Command::Skeleton(args) => print_skeleton(&args),
        Command::JointMap(args) => print_joint_map(&args),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("error: {error}");
            for cause in error.chain().skip(1) {
                eprintln!("  caused by: {cause}");
            }
            ExitCode::FAILURE
        }
    }
}

/// A clip read from an input file, with what the summary reports about it.
struct Converted {
    clip: MotionClip,
    /// Whether the input file gave a frame rate.
    file_has_fps: bool,
    /// How far the clip's joints are from the input's joint positions.
    position_error: Option<PositionError>,
}

fn convert(args: &ConvertArgs) -> Result<()> {
    let format = match (args.to, &args.output) {
        (Some(format), _) => format,
        (None, Some(output)) => OutputFormat::from_path(output).with_context(|| {
            format!(
                "cannot tell the output format from `{}`; pass --to or use a .bvh or .glb file name",
                output.display()
            )
        })?,
        (None, None) => bail!("no output format given; pass --to or --output"),
    };
    if format != OutputFormat::Bvh {
        let bvh_only = [
            ("--rotation-order", args.rotation_order.is_some()),
            ("--units", args.units.is_some()),
            ("--precision", args.precision.is_some()),
        ];
        if let Some((flag, _)) = bvh_only.iter().find(|(_, given)| *given) {
            bail!("{flag} only applies to BVH output");
        }
    }
    if args.from != InputFormat::Joints {
        let joints_only = [
            ("--bone-lengths", args.bone_lengths.is_some()),
            ("--twist", args.twist.is_some()),
        ];
        if let Some((flag, _)) = joints_only.iter().find(|(_, given)| *given) {
            bail!("{flag} only applies to joint positions (--from joints)");
        }
    }
    let output = args
        .output
        .clone()
        .unwrap_or_else(|| args.input.with_extension(format.extension()));
    if same_file(&args.input, &output) {
        bail!(
            "the output file `{}` is the input file; choose another --output",
            output.display()
        );
    }

    let mut converted = match args.from {
        InputFormat::Smpl => read_smpl(args)?,
        InputFormat::Joints => read_joints(args)?,
    };
    let unmatched = rename_joints(args, &mut converted.clip)?;
    let clip = &converted.clip;

    match format {
        OutputFormat::Bvh => {
            let mut bvh_options = BvhOptions::default();
            if let Some(order) = args.rotation_order {
                bvh_options.rotation_order = order.into();
            }
            if let Some(unit) = args.units {
                bvh_options.unit = unit.into();
            }
            if let Some(precision) = args.precision {
                bvh_options.precision = usize::from(precision);
            }
            bvh::write_file(clip, &output, &bvh_options)
                .with_context(|| format!("failed to write `{}`", output.display()))?;
        }
        OutputFormat::Glb => {
            let mut gltf_options = GltfOptions::default();
            if let Some(stem) = args.input.file_stem().and_then(|stem| stem.to_str()) {
                stem.clone_into(&mut gltf_options.animation_name);
            }
            gltf::write_glb_file(clip, &output, &gltf_options)
                .with_context(|| format!("failed to write `{}`", output.display()))?;
        }
    }

    if !args.quiet {
        if args.fps.is_none() && !converted.file_has_fps {
            eprintln!(
                "note: `{}` has no frame rate; assumed {DEFAULT_FPS} fps (set it with --fps)",
                args.input.display()
            );
        }
        eprintln!(
            "wrote `{}`: {} frames at {} fps, {} joints",
            output.display(),
            clip.frame_count(),
            clip.fps(),
            clip.skeleton().joint_count()
        );
        if let Some(error) = &converted.position_error {
            print_position_error(error, &clip.skeleton().joints()[error.max_joint].name);
        }
        if !unmatched.is_empty() {
            let names: Vec<String> = unmatched.iter().map(|name| format!("`{name}`")).collect();
            eprintln!(
                "note: the joint map renames joints that the skeleton does not have: {}",
                names.join(", ")
            );
        }
    }
    Ok(())
}

/// Renames the clip's joints as `--joint-names` or `--joint-map` ask, and
/// returns the names in a `--joint-map` file that the skeleton lacks.
fn rename_joints(args: &ConvertArgs, clip: &mut MotionClip) -> Result<Vec<String>> {
    let (map, description, unmatched) = if let Some(naming) = args.joint_names {
        let naming = RigNaming::from(naming);
        (naming.joint_map(), format!("{naming} names"), Vec::new())
    } else if let Some(path) = &args.joint_map {
        let context = || format!("failed to read the joint map from `{}`", path.display());
        let json = fs::read_to_string(path).with_context(context)?;
        let map = JointMap::from_json(&json).with_context(context)?;
        let unmatched = map
            .unmatched(clip.skeleton())
            .into_iter()
            .map(str::to_owned)
            .collect();
        (map, format!("`{}`", path.display()), unmatched)
    } else {
        return Ok(Vec::new());
    };
    *clip = map
        .rename_clip(clip)
        .with_context(|| format!("failed to rename the joints with {description}"))?;
    Ok(unmatched)
}

fn read_smpl(args: &ConvertArgs) -> Result<Converted> {
    let params = SmplParams::read_file(&args.input).with_context(|| {
        format!(
            "failed to read SMPL parameters from `{}`",
            args.input.display()
        )
    })?;
    let mut options = SmplOptions::default();
    options.layout = args.layout.map(SmplLayout::from);
    options.fps = args.fps;
    options.up_axis = args.up.into();
    if let Some(path) = &args.skeleton {
        options.skeleton = Some(read_skeleton(path)?);
    }
    let clip = params
        .to_clip(&options)
        .with_context(|| format!("failed to convert `{}`", args.input.display()))?;
    Ok(Converted {
        clip,
        file_has_fps: params.fps().is_some(),
        position_error: None,
    })
}

fn read_joints(args: &ConvertArgs) -> Result<Converted> {
    let positions = JointPositions::read_file(&args.input).with_context(|| {
        format!(
            "failed to read joint positions from `{}`",
            args.input.display()
        )
    })?;
    let mut options = JointsOptions::default();
    options.layout = args.layout.map(SmplLayout::from);
    options.fps = args.fps;
    options.up_axis = args.up.into();
    if let Some(path) = &args.skeleton {
        options.skeleton = Some(read_skeleton(path)?);
    }
    if let Some(source) = args.bone_lengths {
        options.bone_lengths = source.into();
    }
    if let Some(twist) = args.twist {
        options.twist = twist.into();
    }
    let (clip, error) = positions
        .to_clip_with_error(&options)
        .with_context(|| format!("failed to convert `{}`", args.input.display()))?;
    Ok(Converted {
        clip,
        file_has_fps: positions.fps().is_some(),
        position_error: Some(error),
    })
}

/// Prints how far the clip's joints are from the input, in millimeters.
fn print_position_error(error: &PositionError, joint: &str) {
    let millimeters = |meters: f64| meters * 1000.0;
    eprintln!(
        "position error: mean {:.1} mm, max {:.1} mm (joint `{joint}`, frame {})",
        millimeters(error.mean),
        millimeters(error.max),
        error.max_frame
    );
    if error.max > LARGE_POSITION_ERROR {
        eprintln!(
            "note: the input's bone lengths vary from frame to frame, which a rigid \
             skeleton cannot follow exactly"
        );
    }
}

fn read_skeleton(path: &Path) -> Result<Skeleton> {
    let context = || format!("failed to read the skeleton from `{}`", path.display());
    let json = fs::read_to_string(path).with_context(context)?;
    Skeleton::from_json(&json).with_context(context)
}

fn print_skeleton(args: &SkeletonArgs) -> Result<()> {
    let json = SmplLayout::from(args.layout).default_skeleton().to_json();
    if let Some(path) = &args.output {
        fs::write(path, json).with_context(|| format!("failed to write `{}`", path.display()))
    } else {
        print!("{json}");
        Ok(())
    }
}

fn print_joint_map(args: &JointMapArgs) -> Result<()> {
    let json = RigNaming::from(args.names).joint_map().to_json();
    if let Some(path) = &args.output {
        fs::write(path, json).with_context(|| format!("failed to write `{}`", path.display()))
    } else {
        print!("{json}");
        Ok(())
    }
}

/// Returns `true` if both paths name the same existing file.
fn same_file(a: &Path, b: &Path) -> bool {
    match (fs::canonicalize(a), fs::canonicalize(b)) {
        (Ok(a), Ok(b)) => a == b,
        _ => false,
    }
}
