//! Command-line interface for `motion-bridge`.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use anyhow::{Context, Result, bail};
use clap::{Args, Parser, Subcommand, ValueEnum};
use motion_bridge::bvh::{self, BvhOptions, LengthUnit};
use motion_bridge::gltf::{self, GltfOptions};
use motion_bridge::rotation::EulerOrder;
use motion_bridge::smpl::{DEFAULT_FPS, SmplLayout, SmplOptions, SmplParams};
use motion_bridge::{Skeleton, UpAxis};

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
    /// Reads SMPL-family pose parameters from a .npz or .npy file and writes
    /// a BVH or binary glTF (.glb) file.
    Convert(ConvertArgs),
    /// Print the approximate default skeleton for an SMPL layout as JSON.
    ///
    /// Edit the offsets and pass the file to `convert --skeleton` to use
    /// your own proportions.
    Skeleton(SkeletonArgs),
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
    /// smpl24 if the input has 24 joints and body22 otherwise].
    #[arg(long, value_enum)]
    layout: Option<Layout>,

    /// The up axis of the input data; use z for AMASS.
    #[arg(long, value_enum, default_value_t = Up::Y)]
    up: Up,

    /// JSON skeleton definition with the rest offsets to use [default: an
    /// approximate built-in skeleton].
    #[arg(long, value_name = "FILE")]
    skeleton: Option<PathBuf>,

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

#[derive(Debug, Clone, Copy, ValueEnum)]
enum InputFormat {
    /// SMPL-family pose parameters (.npz or .npy).
    Smpl,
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

fn convert(args: &ConvertArgs) -> Result<()> {
    let InputFormat::Smpl = args.from;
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
            bvh::write_file(&clip, &output, &bvh_options)
                .with_context(|| format!("failed to write `{}`", output.display()))?;
        }
        OutputFormat::Glb => {
            let mut gltf_options = GltfOptions::default();
            if let Some(stem) = args.input.file_stem().and_then(|stem| stem.to_str()) {
                stem.clone_into(&mut gltf_options.animation_name);
            }
            gltf::write_glb_file(&clip, &output, &gltf_options)
                .with_context(|| format!("failed to write `{}`", output.display()))?;
        }
    }

    if !args.quiet {
        if args.fps.is_none() && params.fps().is_none() {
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
    }
    Ok(())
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

/// Returns `true` if both paths name the same existing file.
fn same_file(a: &Path, b: &Path) -> bool {
    match (fs::canonicalize(a), fs::canonicalize(b)) {
        (Ok(a), Ok(b)) => a == b,
        _ => false,
    }
}
