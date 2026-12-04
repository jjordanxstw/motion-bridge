//! Tests for the rotation conversions in `motion_bridge::rotation`.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use motion_bridge::glam::{DQuat, DVec3};
use motion_bridge::rotation::{
    self, Axis, EulerOrder, make_continuous, quat_from_axis_angle, quat_from_euler,
    quat_from_matrix, quat_to_axis_angle, quat_to_euler, quat_to_euler_near, quat_to_matrix,
};
use proptest::prelude::*;

const EPS: f64 = 1e-9;

/// Returns `true` when `a` and `b` describe the same rotation (`q` and `-q`
/// are equivalent).
fn same_rotation(a: DQuat, b: DQuat) -> bool {
    (a - b).length().min((a + b).length()) < EPS
}

fn assert_same_rotation(a: DQuat, b: DQuat) {
    assert!(
        same_rotation(a, b),
        "{a:?} and {b:?} are different rotations"
    );
}

fn assert_vec_close(actual: DVec3, expected: DVec3) {
    assert!(
        actual.abs_diff_eq(expected, EPS),
        "expected {expected:?}, got {actual:?}"
    );
}

fn unit_quat() -> impl Strategy<Value = DQuat> {
    (-1.0..1.0f64, -1.0..1.0f64, -1.0..1.0f64, -1.0..1.0f64)
        .prop_filter("too close to zero to normalize", |(x, y, z, w)| {
            x * x + y * y + z * z + w * w > 0.01
        })
        .prop_map(|(x, y, z, w)| DQuat::from_xyzw(x, y, z, w).normalize())
}

fn euler_order() -> impl Strategy<Value = EulerOrder> {
    prop::sample::select(EulerOrder::ALL.to_vec())
}

#[test]
fn axis_reports_unit_vector_index_and_letter() {
    let axes = [Axis::X, Axis::Y, Axis::Z];
    let units = [DVec3::X, DVec3::Y, DVec3::Z];
    for (index, (axis, unit)) in axes.into_iter().zip(units).enumerate() {
        assert_eq!(axis.unit(), unit);
        assert_eq!(axis.index(), index);
    }
    assert_eq!(axes.map(Axis::letter), ['X', 'Y', 'Z']);
}

#[test]
fn zero_axis_angle_is_identity() {
    assert_eq!(quat_from_axis_angle(DVec3::ZERO), DQuat::IDENTITY);
    assert_eq!(quat_to_axis_angle(DQuat::IDENTITY), DVec3::ZERO);
}

#[test]
fn quarter_turn_about_y_maps_x_to_negative_z() {
    let q = quat_from_axis_angle(DVec3::new(0.0, FRAC_PI_2, 0.0));
    assert_vec_close(q * DVec3::X, -DVec3::Z);
    assert_vec_close(q * DVec3::Z, DVec3::X);
}

#[test]
fn axis_angle_ignores_quaternion_sign() {
    let q = quat_from_axis_angle(DVec3::new(0.3, -0.2, 0.9));
    assert_vec_close(quat_to_axis_angle(-q), quat_to_axis_angle(q));
}

#[test]
fn axis_angle_returns_shortest_rotation() {
    // Three quarters of a turn about +X is a quarter turn about -X.
    let q = quat_from_axis_angle(DVec3::new(1.5 * PI, 0.0, 0.0));
    assert_vec_close(quat_to_axis_angle(q), DVec3::new(-FRAC_PI_2, 0.0, 0.0));
}

#[test]
fn half_turn_keeps_its_angle() {
    let axis_angle = quat_to_axis_angle(quat_from_axis_angle(DVec3::new(0.0, 0.0, PI)));
    assert!((axis_angle.length() - PI).abs() < EPS);
    assert!(axis_angle.normalize().cross(DVec3::Z).length() < EPS);
}

#[test]
fn tiny_axis_angle_round_trips_precisely() {
    let v = DVec3::new(1e-10, -2e-10, 3e-12);
    let back = quat_to_axis_angle(quat_from_axis_angle(v));
    assert!((back - v).length() < 1e-22, "{back:?} differs from {v:?}");
}

#[test]
fn matrix_of_quarter_turn_about_z_maps_x_to_y() {
    let matrix = quat_to_matrix(DQuat::from_rotation_z(FRAC_PI_2));
    assert_vec_close(matrix * DVec3::X, DVec3::Y);
}

#[test]
fn euler_order_display_and_parse() {
    let names = ["XYZ", "XZY", "YXZ", "YZX", "ZXY", "ZYX"];
    for (order, name) in EulerOrder::ALL.into_iter().zip(names) {
        assert_eq!(order.to_string(), name);
        assert_eq!(name.parse::<EulerOrder>(), Ok(order));
        assert_eq!(name.to_lowercase().parse::<EulerOrder>(), Ok(order));
    }
}

#[test]
fn euler_order_rejects_invalid_names() {
    for input in ["", "xy", "xyzx", "xxy", "abc", " zxy"] {
        let error = input.parse::<EulerOrder>().unwrap_err();
        assert!(
            error.to_string().contains(&format!("`{input}`")),
            "message does not name the input: {error}"
        );
    }
}

#[test]
fn default_euler_order_is_zxy() {
    assert_eq!(EulerOrder::default(), EulerOrder::Zxy);
    assert_eq!(EulerOrder::Zxy.axes(), [Axis::Z, Axis::X, Axis::Y]);
}

#[test]
fn single_euler_angle_rotates_about_its_axis() {
    for order in EulerOrder::ALL {
        for (position, axis) in order.axes().into_iter().enumerate() {
            let mut angles = [0.0; 3];
            angles[position] = 0.7;
            let expected = DQuat::from_axis_angle(axis.unit(), 0.7);
            assert_same_rotation(quat_from_euler(order, angles), expected);

            let decomposed = quat_to_euler(expected, order);
            for (i, angle) in decomposed.into_iter().enumerate() {
                let want = if i == position { 0.7 } else { 0.0 };
                assert!(
                    (angle - want).abs() < EPS,
                    "{order}: got {decomposed:?} for a rotation about {axis:?}"
                );
            }
        }
    }
}

#[test]
fn euler_decomposition_at_gimbal_lock_reconstructs_rotation() {
    for order in EulerOrder::ALL {
        for middle in [FRAC_PI_2, -FRAC_PI_2] {
            let q = quat_from_euler(order, [0.3, middle, 0.2]);
            let angles = quat_to_euler(q, order);
            assert!((angles[1] - middle).abs() < 1e-6, "{order}: {angles:?}");
            assert!(angles[2].abs() < EPS, "{order}: {angles:?}");
            assert_same_rotation(quat_from_euler(order, angles), q);
        }
    }
}

#[test]
fn near_decomposition_unwraps_a_spinning_rotation() {
    let steps = 200;
    let mut previous = [0.0; 3];
    for step in 0..=steps {
        let angle = 2.0 * TAU * f64::from(step) / f64::from(steps);
        let q = DQuat::from_rotation_y(angle);
        let angles = quat_to_euler_near(q, EulerOrder::Zxy, previous);
        assert!(
            (angles[2] - angle).abs() < 1e-6,
            "step {step}: expected {angle}, got {angles:?}"
        );
        previous = angles;
    }
}

#[test]
fn near_decomposition_avoids_flipping_through_the_middle_angle() {
    // Past 90° about X, the canonical ZXY decomposition flips Z and Y by
    // 180°. Starting near the unflipped solution must keep it.
    let previous = [0.0, 1.5, 0.0];
    let q = DQuat::from_rotation_x(1.7);
    let angles = quat_to_euler_near(q, EulerOrder::Zxy, previous);
    assert!((angles[0]).abs() < 1e-6, "{angles:?}");
    assert!((angles[1] - 1.7).abs() < 1e-6, "{angles:?}");
    assert!((angles[2]).abs() < 1e-6, "{angles:?}");
}

#[test]
fn make_continuous_flips_opposite_neighbours() {
    let q = DQuat::from_rotation_z(0.1);
    let mut quats = [q, -q, q, -q];
    make_continuous(&mut quats);
    assert_eq!(quats, [q, q, q, q]);
}

#[test]
fn make_continuous_handles_short_slices() {
    let mut empty: [DQuat; 0] = [];
    make_continuous(&mut empty);

    let mut single = [-DQuat::IDENTITY];
    make_continuous(&mut single);
    assert_eq!(single, [-DQuat::IDENTITY]);
}

proptest! {
    #[test]
    fn axis_angle_round_trips(
        x in -1.0..1.0f64,
        y in -1.0..1.0f64,
        z in -1.0..1.0f64,
        angle in 0.0..(PI - 1e-6),
    ) {
        let direction = DVec3::new(x, y, z);
        prop_assume!(direction.length() > 0.1);
        let v = direction.normalize() * angle;
        let back = quat_to_axis_angle(quat_from_axis_angle(v));
        prop_assert!(back.abs_diff_eq(v, EPS), "{back:?} != {v:?}");
    }

    #[test]
    fn axis_angle_preserves_rotation(q in unit_quat()) {
        let axis_angle = quat_to_axis_angle(q);
        prop_assert!(axis_angle.length() <= PI + EPS);
        prop_assert!(same_rotation(quat_from_axis_angle(axis_angle), q));
    }

    #[test]
    fn matrix_round_trips(q in unit_quat()) {
        let back = quat_from_matrix(quat_to_matrix(q));
        prop_assert!(same_rotation(back, q), "{back:?} != {q:?}");
        prop_assert!((back.length() - 1.0).abs() < EPS);
    }

    #[test]
    fn euler_matches_product_of_axis_rotations(
        order in euler_order(),
        a in -PI..PI,
        b in -PI..PI,
        c in -PI..PI,
    ) {
        let [first, middle, last] = order.axes();
        let expected = DQuat::from_axis_angle(first.unit(), a)
            * DQuat::from_axis_angle(middle.unit(), b)
            * DQuat::from_axis_angle(last.unit(), c);
        prop_assert!(same_rotation(quat_from_euler(order, [a, b, c]), expected));
    }

    #[test]
    fn euler_round_trips_rotation(q in unit_quat(), order in euler_order()) {
        let angles = quat_to_euler(q, order);
        prop_assert!(angles[0].abs() <= PI && angles[2].abs() <= PI, "{angles:?}");
        prop_assert!(angles[1].abs() <= FRAC_PI_2, "{angles:?}");
        let back = quat_from_euler(order, angles);
        prop_assert!(same_rotation(back, q), "{order}: {back:?} != {q:?}");
    }

    #[test]
    fn euler_round_trips_canonical_angles(
        order in euler_order(),
        a in -3.1..3.1f64,
        b in -1.5..1.5f64,
        c in -3.1..3.1f64,
    ) {
        let angles = quat_to_euler(quat_from_euler(order, [a, b, c]), order);
        for (got, want) in angles.into_iter().zip([a, b, c]) {
            prop_assert!((got - want).abs() < 1e-7, "{order}: {angles:?} != {:?}", [a, b, c]);
        }
    }

    #[test]
    fn near_euler_is_equivalent_and_no_farther_than_canonical(
        q in unit_quat(),
        order in euler_order(),
        r0 in -10.0..10.0f64,
        r1 in -10.0..10.0f64,
        r2 in -10.0..10.0f64,
    ) {
        let reference = [r0, r1, r2];
        let near = quat_to_euler_near(q, order, reference);
        prop_assert!(same_rotation(quat_from_euler(order, near), q));

        let distance = |angles: [f64; 3]| -> f64 {
            angles.iter().zip(reference).map(|(x, y)| (x - y) * (x - y)).sum()
        };
        let canonical = quat_to_euler(q, order);
        prop_assert!(distance(near) <= distance(canonical) + EPS);
        for (angle, target) in near.into_iter().zip(reference) {
            // Each angle is wrapped to within half a turn of the reference
            // after choosing between the two decompositions.
            prop_assert!((angle - target).abs() <= PI + EPS, "{near:?} vs {reference:?}");
        }
    }

    #[test]
    fn make_continuous_keeps_rotations_and_aligns_neighbours(
        quats in prop::collection::vec(unit_quat(), 0..20),
    ) {
        let mut continuous = quats.clone();
        rotation::make_continuous(&mut continuous);
        for (before, after) in quats.iter().zip(&continuous) {
            prop_assert!(same_rotation(*before, *after));
        }
        if let Some(first) = quats.first() {
            prop_assert_eq!(continuous[0], *first);
        }
        for pair in continuous.windows(2) {
            prop_assert!(pair[0].dot(pair[1]) >= 0.0);
        }
    }
}
