//! Tests for `rotation::align_vectors` and `rotation::swing_twist`.

use std::f64::consts::PI;

use motion_bridge::glam::{DQuat, DVec3};
use motion_bridge::rotation::{align_vectors, swing_twist};
use proptest::prelude::*;

const EPS: f64 = 1e-9;

fn same_rotation(a: DQuat, b: DQuat) -> bool {
    (a - b).length().min((a + b).length()) < EPS
}

fn unit_quat() -> impl Strategy<Value = DQuat> {
    (-1.0..1.0f64, -1.0..1.0f64, -1.0..1.0f64, -1.0..1.0f64)
        .prop_filter("too close to zero to normalize", |(x, y, z, w)| {
            x * x + y * y + z * z + w * w > 0.01
        })
        .prop_map(|(x, y, z, w)| DQuat::from_xyzw(x, y, z, w).normalize())
}

fn vector(limit: f64) -> impl Strategy<Value = DVec3> {
    (-limit..limit, -limit..limit, -limit..limit).prop_map(|(x, y, z)| DVec3::new(x, y, z))
}

fn unit_vector() -> impl Strategy<Value = DVec3> {
    vector(1.0)
        .prop_filter("too short to normalize", |v| v.length() > 0.1)
        .prop_map(DVec3::normalize)
}

/// Sum of squared distances between the rotated `a` and `b` vectors.
fn cost(rotation: DQuat, pairs: &[(DVec3, DVec3)]) -> f64 {
    pairs
        .iter()
        .map(|(a, b)| (rotation * *a - *b).length_squared())
        .sum()
}

/// Returns `true` if the vector parts of `q` and `axis` are parallel.
fn is_about(q: DQuat, axis: DVec3) -> bool {
    DVec3::new(q.x, q.y, q.z).cross(axis).length() < EPS
}

#[test]
fn aligning_nothing_gives_the_identity() {
    assert_eq!(align_vectors(&[]), DQuat::IDENTITY);
    assert_eq!(
        align_vectors(&[(DVec3::ZERO, DVec3::ZERO)]),
        DQuat::IDENTITY
    );
    assert_eq!(align_vectors(&[(DVec3::X, DVec3::ZERO)]), DQuat::IDENTITY);
}

#[test]
fn aligning_equal_vectors_gives_the_identity() {
    let pairs = [(DVec3::X, DVec3::X), (DVec3::Y, DVec3::Y)];
    assert!(same_rotation(align_vectors(&pairs), DQuat::IDENTITY));
}

#[test]
fn aligns_a_half_turn() {
    let turn = DQuat::from_rotation_y(PI);
    let pairs = [(DVec3::X, turn * DVec3::X), (DVec3::Y, turn * DVec3::Y)];
    assert!(same_rotation(align_vectors(&pairs), turn));
}

#[test]
fn a_single_pair_is_matched_in_direction() {
    let a = DVec3::new(1.0, 2.0, -0.5);
    let b = DVec3::new(-3.0, 0.5, 1.0);
    let fit = align_vectors(&[(a, b)]);
    assert!((fit.length() - 1.0).abs() < EPS);
    let direction = (fit * a).normalize();
    assert!(direction.abs_diff_eq(b.normalize(), EPS), "{direction:?}");
}

#[test]
fn the_result_has_a_non_negative_w() {
    let turn = DQuat::from_rotation_z(3.0);
    let pairs = [(DVec3::X, turn * DVec3::X), (DVec3::Z, turn * DVec3::Z)];
    let fit = align_vectors(&pairs);
    assert!(fit.w >= 0.0);
    assert!(same_rotation(fit, turn));
}

#[test]
fn swing_twist_of_the_identity_is_the_identity() {
    let (swing, twist) = swing_twist(DQuat::IDENTITY, DVec3::Y);
    assert_eq!(swing, DQuat::IDENTITY);
    assert_eq!(twist, DQuat::IDENTITY);
}

#[test]
fn a_rotation_about_the_axis_is_all_twist() {
    let q = DQuat::from_rotation_x(1.2);
    let (swing, twist) = swing_twist(q, DVec3::X);
    assert!(same_rotation(swing, DQuat::IDENTITY));
    assert!(same_rotation(twist, q));
}

#[test]
fn a_rotation_perpendicular_to_the_axis_is_all_swing() {
    let q = DQuat::from_rotation_z(0.8);
    let (swing, twist) = swing_twist(q, DVec3::X);
    assert!(same_rotation(swing, q));
    assert!(same_rotation(twist, DQuat::IDENTITY));
}

#[test]
fn a_half_turn_away_from_the_axis_has_no_twist() {
    let q = DQuat::from_rotation_z(PI);
    let (swing, twist) = swing_twist(q, DVec3::X);
    assert_eq!(twist, DQuat::IDENTITY);
    assert!(same_rotation(swing, q));
}

#[test]
fn the_twist_angle_is_within_half_a_turn_either_way() {
    let q = DQuat::from_rotation_y(-2.5);
    let (_, twist) = swing_twist(q, DVec3::Y);
    assert!(twist.w >= 0.0);
    let (axis, angle) = twist.to_axis_angle();
    assert!(angle <= PI + EPS);
    assert!(same_rotation(DQuat::from_axis_angle(axis, angle), q));
}

proptest! {
    #[test]
    fn recovers_a_rotation_from_exact_vectors(
        rotation in unit_quat(),
        vectors in prop::collection::vec(vector(2.0), 2..6),
    ) {
        // Two vectors that are not parallel fix the rotation.
        prop_assume!(vectors[0].cross(vectors[1]).length() > 0.05);
        let pairs: Vec<_> = vectors.iter().map(|v| (*v, rotation * *v)).collect();
        let fit = align_vectors(&pairs);
        prop_assert!(same_rotation(fit, rotation), "{fit:?} != {rotation:?}");
        prop_assert!(fit.w >= 0.0);
    }

    #[test]
    fn ignores_the_scale_of_the_target(
        rotation in unit_quat(),
        a in vector(1.0),
        b in vector(1.0),
        scale in 0.1..10.0f64,
    ) {
        prop_assume!(a.cross(b).length() > 0.05);
        let pairs = [(a, rotation * a * scale), (b, rotation * b * scale)];
        prop_assert!(same_rotation(align_vectors(&pairs), rotation));
    }

    #[test]
    fn noisy_fits_are_least_squares_optimal(
        rotation in unit_quat(),
        vectors in prop::collection::vec(vector(1.0), 3..8),
        noise in prop::collection::vec(vector(0.1), 8),
        nudge in unit_vector(),
        angle in 1e-3..0.1f64,
    ) {
        let pairs: Vec<_> = vectors
            .iter()
            .zip(&noise)
            .map(|(v, n)| (*v, rotation * *v + *n))
            .collect();
        let fit = align_vectors(&pairs);
        let best = cost(fit, &pairs);
        // Any small change away from the fit makes the fit worse.
        let nudged = DQuat::from_axis_angle(nudge, angle) * fit;
        prop_assert!(best <= cost(nudged, &pairs) + 1e-12, "{best} > {}", cost(nudged, &pairs));
    }

    #[test]
    fn swing_and_twist_recompose_the_rotation(q in unit_quat(), axis in unit_vector()) {
        let (swing, twist) = swing_twist(q, axis);
        prop_assert!(same_rotation(swing * twist, q));
        prop_assert!((swing.length() - 1.0).abs() < EPS);
        prop_assert!((twist.length() - 1.0).abs() < EPS);
        prop_assert!(twist.w >= 0.0);
        // The twist turns about the axis; the swing about a perpendicular
        // axis, and it takes the axis where q takes it.
        prop_assert!(is_about(twist, axis), "{twist:?} is not about {axis:?}");
        prop_assert!(DVec3::new(swing.x, swing.y, swing.z).dot(axis).abs() < EPS);
        prop_assert!((swing * axis).abs_diff_eq(q * axis, EPS));
    }

    #[test]
    fn splits_a_known_swing_and_twist(
        axis in unit_vector(),
        other in unit_vector(),
        swing_angle in -3.0..3.0f64,
        twist_angle in -3.0..3.0f64,
    ) {
        let perpendicular = axis.cross(other);
        prop_assume!(perpendicular.length() > 0.1);
        let swing = DQuat::from_axis_angle(perpendicular.normalize(), swing_angle);
        let twist = DQuat::from_axis_angle(axis, twist_angle);
        let (s, t) = swing_twist(swing * twist, axis);
        prop_assert!(same_rotation(s, swing), "{s:?} != {swing:?}");
        prop_assert!(same_rotation(t, twist), "{t:?} != {twist:?}");
    }
}
