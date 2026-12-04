//! Command-line interface for `motion-bridge`.

use clap::Parser;

/// Convert text-to-motion model output into standard animation formats.
#[derive(Debug, Parser)]
#[command(name = "motion-bridge", version = motion_bridge::VERSION, about)]
struct Cli {}

fn main() {
    let _cli = Cli::parse();
    println!(
        "motion-bridge {}: no commands yet, run with --help",
        motion_bridge::VERSION
    );
}
