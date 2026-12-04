//! End-to-end checks for the `motion-bridge` binary.

use std::process::Command;

fn motion_bridge() -> Command {
    Command::new(env!("CARGO_BIN_EXE_motion-bridge"))
}

#[test]
fn prints_version() {
    let output = motion_bridge()
        .arg("--version")
        .output()
        .expect("failed to run binary");

    assert!(output.status.success());
    let stdout = String::from_utf8(output.stdout).expect("stdout is not UTF-8");
    assert_eq!(
        stdout.trim(),
        format!("motion-bridge {}", motion_bridge::VERSION)
    );
}

#[test]
fn rejects_unknown_arguments() {
    let output = motion_bridge()
        .arg("--not-a-flag")
        .output()
        .expect("failed to run binary");

    assert!(!output.status.success());
}
