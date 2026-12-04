//! Checks for the crate's public version constant.

#[test]
fn version_is_semver() {
    let parts: Vec<&str> = motion_bridge::VERSION.split('.').collect();

    assert_eq!(
        parts.len(),
        3,
        "expected MAJOR.MINOR.PATCH, got {}",
        motion_bridge::VERSION
    );
    for part in parts {
        assert!(part.parse::<u64>().is_ok(), "`{part}` is not a number");
    }
}
