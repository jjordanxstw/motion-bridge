//! Conversions between the rotation encodings used by motion formats.
//!
//! The canonical form is a unit quaternion ([`DQuat`]). This module converts
//! it to and from:
//!
//! - **axis-angle vectors** (also called rotation vectors), as used by SMPL:
//!   the direction is the rotation axis and the length is the angle in
//!   radians;
//! - **rotation matrices** ([`DMat3`]);
//! - **Euler angles** in any of the six Tait-Bryan orders ([`EulerOrder`]),
//!   as used by BVH.
//!
//! It also splits rotations into swing and twist ([`swing_twist`]) and finds
//! the rotation that best maps one set of vectors onto another
//! ([`align_vectors`]), which inverse kinematics needs.
//!
//! All angles are in radians. Rotations act on column vectors, so
//! `q1 * q2` applies `q2` first and then `q1`.
//!
//! # Example
//!
//! ```
//! use motion_bridge::glam::DVec3;
//! use motion_bridge::rotation::{self, EulerOrder};
//! use std::f64::consts::FRAC_PI_2;
//!
//! // A quarter turn about the Y axis, given as an axis-angle vector.
//! let q = rotation::quat_from_axis_angle(DVec3::new(0.0, FRAC_PI_2, 0.0));
//!
//! // The same rotation as BVH-style Euler angles in Z, X, Y order.
//! let [z, x, y] = rotation::quat_to_euler(q, EulerOrder::Zxy);
//! assert!(z.abs() < 1e-12 && x.abs() < 1e-12);
//! assert!((y - FRAC_PI_2).abs() < 1e-12);
//! ```

use std::f64::consts::{PI, TAU};
use std::fmt;
use std::str::FromStr;

use glam::{DMat3, DQuat, DVec3};

/// Below this value of `cos` of the middle Euler angle, the first and last
/// axes line up (gimbal lock) and only their combined angle is defined.
const GIMBAL_LOCK_EPSILON: f64 = 1e-9;

/// Below this length of the quaternion's vector part, the rotation angle is
/// treated as zero.
const SMALL_ANGLE_EPSILON: f64 = 1e-15;

/// One of the three coordinate axes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Axis {
    /// The X axis.
    X,
    /// The Y axis.
    Y,
    /// The Z axis.
    Z,
}

impl Axis {
    /// Returns the unit vector along this axis.
    #[must_use]
    pub const fn unit(self) -> DVec3 {
        match self {
            Self::X => DVec3::X,
            Self::Y => DVec3::Y,
            Self::Z => DVec3::Z,
        }
    }

    /// Returns the index of this axis in a vector: 0 for X, 1 for Y and 2
    /// for Z.
    #[must_use]
    pub const fn index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
        }
    }

    /// Returns the upper-case letter of this axis, as used in BVH channel
    /// names such as `Xrotation`.
    #[must_use]
    pub const fn letter(self) -> char {
        match self {
            Self::X => 'X',
            Self::Y => 'Y',
            Self::Z => 'Z',
        }
    }
}

/// The order in which three Euler angles are applied.
///
/// The name lists the axes in the order the angles are stored. For an order
/// with axes `(A, B, C)` and angles `[a, b, c]`, the rotation is
///
/// ```text
/// R = R_A(a) * R_B(b) * R_C(c)
/// ```
///
/// This reads as *intrinsic* rotations: first about `A`, then about the
/// rotated `B`, then about the twice-rotated `C`. It is the same as
/// *extrinsic* rotations about the fixed axes in the reverse order. This is
/// the convention BVH uses: a joint with channels
/// `Zrotation Xrotation Yrotation` has the rotation [`EulerOrder::Zxy`].
///
/// The default is [`EulerOrder::Zxy`], the most common order in BVH files.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum EulerOrder {
    /// `R = R_X * R_Y * R_Z`.
    Xyz,
    /// `R = R_X * R_Z * R_Y`.
    Xzy,
    /// `R = R_Y * R_X * R_Z`.
    Yxz,
    /// `R = R_Y * R_Z * R_X`.
    Yzx,
    /// `R = R_Z * R_X * R_Y`.
    #[default]
    Zxy,
    /// `R = R_Z * R_Y * R_X`.
    Zyx,
}

impl EulerOrder {
    /// All six orders.
    pub const ALL: [Self; 6] = [
        Self::Xyz,
        Self::Xzy,
        Self::Yxz,
        Self::Yzx,
        Self::Zxy,
        Self::Zyx,
    ];

    /// Returns the three axes in the order the angles are stored and applied.
    #[must_use]
    pub const fn axes(self) -> [Axis; 3] {
        match self {
            Self::Xyz => [Axis::X, Axis::Y, Axis::Z],
            Self::Xzy => [Axis::X, Axis::Z, Axis::Y],
            Self::Yxz => [Axis::Y, Axis::X, Axis::Z],
            Self::Yzx => [Axis::Y, Axis::Z, Axis::X],
            Self::Zxy => [Axis::Z, Axis::X, Axis::Y],
            Self::Zyx => [Axis::Z, Axis::Y, Axis::X],
        }
    }

    /// Returns `true` for the orders that are a cyclic shift of `XYZ`.
    const fn is_cyclic(self) -> bool {
        matches!(self, Self::Xyz | Self::Yzx | Self::Zxy)
    }
}

impl fmt::Display for EulerOrder {
    /// Formats the order as three upper-case letters, such as `ZXY`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let [a, b, c] = self.axes().map(Axis::letter);
        write!(f, "{a}{b}{c}")
    }
}

impl FromStr for EulerOrder {
    type Err = ParseEulerOrderError;

    /// Parses three axis letters, such as `zxy` or `ZXY`. Case is ignored.
    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::ALL
            .into_iter()
            .find(|order| order.to_string().eq_ignore_ascii_case(s))
            .ok_or_else(|| ParseEulerOrderError {
                input: s.to_owned(),
            })
    }
}

/// The error returned when a string is not a valid [`EulerOrder`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParseEulerOrderError {
    input: String,
}

impl fmt::Display for ParseEulerOrderError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "invalid Euler order `{}`: expected one of xyz, xzy, yxz, yzx, zxy or zyx",
            self.input
        )
    }
}

impl std::error::Error for ParseEulerOrderError {}

/// Converts an axis-angle vector to a unit quaternion.
///
/// The direction of `axis_angle` is the rotation axis and its length is the
/// angle in radians, following the right-hand rule. A zero vector gives the
/// identity.
#[must_use]
pub fn quat_from_axis_angle(axis_angle: DVec3) -> DQuat {
    DQuat::from_scaled_axis(axis_angle)
}

/// Converts a unit quaternion to an axis-angle vector.
///
/// The result describes the shortest equivalent rotation: its length (the
/// angle) is in `[0, π]`. The identity gives a zero vector.
#[must_use]
pub fn quat_to_axis_angle(q: DQuat) -> DVec3 {
    // q and -q are the same rotation; w >= 0 selects the angle in [0, π].
    let q = if q.w < 0.0 { -q } else { q };
    let vector = DVec3::new(q.x, q.y, q.z);
    let sin_half = vector.length();
    if sin_half < SMALL_ANGLE_EPSILON {
        // First-order expansion of the formula below; exact at zero.
        return vector * 2.0;
    }
    let angle = 2.0 * sin_half.atan2(q.w);
    vector * (angle / sin_half)
}

/// Converts a rotation matrix to a unit quaternion.
///
/// The matrix must be a rotation: orthonormal with determinant `+1`. The
/// result is normalized to remove small numerical drift.
#[must_use]
pub fn quat_from_matrix(matrix: DMat3) -> DQuat {
    DQuat::from_mat3(&matrix).normalize()
}

/// Converts a unit quaternion to a rotation matrix.
#[must_use]
pub fn quat_to_matrix(q: DQuat) -> DMat3 {
    DMat3::from_quat(q)
}

/// Builds a unit quaternion from Euler angles in radians.
///
/// `angles[i]` is the angle about `order.axes()[i]`. See [`EulerOrder`] for
/// the convention.
///
/// # Example
///
/// ```
/// use motion_bridge::glam::DQuat;
/// use motion_bridge::rotation::{self, EulerOrder};
///
/// let q = rotation::quat_from_euler(EulerOrder::Zxy, [0.1, 0.2, 0.3]);
/// let expected = DQuat::from_rotation_z(0.1)
///     * DQuat::from_rotation_x(0.2)
///     * DQuat::from_rotation_y(0.3);
/// assert!(q.abs_diff_eq(expected, 1e-12));
/// ```
#[must_use]
pub fn quat_from_euler(order: EulerOrder, angles: [f64; 3]) -> DQuat {
    let [a, b, c] = order.axes();
    let rotate = |axis: Axis, angle: f64| DQuat::from_axis_angle(axis.unit(), angle);
    rotate(a, angles[0]) * rotate(b, angles[1]) * rotate(c, angles[2])
}

/// Decomposes a unit quaternion into Euler angles in radians.
///
/// `angles[i]` is the angle about `order.axes()[i]`. The middle angle is in
/// `[-π/2, π/2]` and the other two are in `[-π, π]`. At gimbal lock, where
/// the middle angle is `±π/2`, the last angle is set to zero and the first
/// angle carries the whole remaining rotation.
///
/// Use [`quat_to_euler_near`] to keep angles continuous across the frames of
/// an animation.
#[must_use]
pub fn quat_to_euler(q: DQuat, order: EulerOrder) -> [f64; 3] {
    let matrix = DMat3::from_quat(q);
    let at = |row: usize, col: usize| matrix.col(col)[row];
    let [i, j, k] = order.axes().map(Axis::index);
    let sign = if order.is_cyclic() { 1.0 } else { -1.0 };

    let cos_middle = at(i, i).hypot(at(i, j));
    let middle = (sign * at(i, k)).atan2(cos_middle);
    if cos_middle > GIMBAL_LOCK_EPSILON {
        let first = (-sign * at(j, k)).atan2(at(k, k));
        let last = (-sign * at(i, j)).atan2(at(i, i));
        [first, middle, last]
    } else {
        let first = (sign * at(k, j)).atan2(at(j, j));
        [first, middle, 0.0]
    }
}

/// Decomposes a unit quaternion into the Euler angles closest to
/// `reference`.
///
/// Every rotation has two Euler decompositions per order, and each angle can
/// be shifted by any multiple of 2π. This picks the combination nearest to
/// `reference`, usually the angles of the previous frame, so that an
/// animation has no sudden 360° jumps. The result may lie outside `[-π, π]`.
#[must_use]
pub fn quat_to_euler_near(q: DQuat, order: EulerOrder, reference: [f64; 3]) -> [f64; 3] {
    let [a, b, c] = quat_to_euler(q, order);
    let first = wrap_all_near([a, b, c], reference);
    let second = wrap_all_near([a + PI, PI - b, c + PI], reference);
    if distance_squared(second, reference) < distance_squared(first, reference) {
        second
    } else {
        first
    }
}

/// Flips quaternion signs so that each one lies in the same hemisphere as
/// the one before it.
///
/// `q` and `-q` describe the same rotation, but interpolating between
/// neighbours of opposite sign takes the long way around. After this call,
/// the dot product of every adjacent pair is non-negative. The first
/// quaternion is left as it is.
pub fn make_continuous(quats: &mut [DQuat]) {
    let mut iter = quats.iter_mut();
    let Some(first) = iter.next() else {
        return;
    };
    let mut previous = *first;
    for q in iter {
        if previous.dot(*q) < 0.0 {
            *q = -*q;
        }
        previous = *q;
    }
}

/// Splits a rotation into a swing and a twist about `axis`.
///
/// Returns `(swing, twist)` with `q = swing * twist`, where `twist` is a
/// rotation about `axis` and `swing` is a rotation about an axis
/// perpendicular to it. Applied to a vector, the twist acts first: it spins
/// the vector about `axis`, and the swing then tilts `axis` to its final
/// direction `q * axis` along the shortest arc. The twist is returned with
/// `w >= 0`, so its angle is in `[-π, π]`.
///
/// `axis` must be a unit vector. When `q` turns `axis` half a turn, to
/// `-axis`, the twist is not defined; the twist is then the identity and
/// the swing is `q`.
///
/// # Example
///
/// ```
/// use motion_bridge::glam::{DQuat, DVec3};
/// use motion_bridge::rotation;
///
/// let twist = DQuat::from_rotation_y(0.4);
/// let swing = DQuat::from_rotation_x(0.7);
/// let (s, t) = rotation::swing_twist(swing * twist, DVec3::Y);
/// assert!(s.abs_diff_eq(swing, 1e-12));
/// assert!(t.abs_diff_eq(twist, 1e-12));
/// ```
#[must_use]
pub fn swing_twist(q: DQuat, axis: DVec3) -> (DQuat, DQuat) {
    // The twist is the projection of q onto the rotations about `axis`:
    // keep w and the part of the vector along the axis.
    let along = DVec3::new(q.x, q.y, q.z).dot(axis) * axis;
    let twist = DQuat::from_xyzw(along.x, along.y, along.z, q.w);
    let length = twist.length();
    if length < SMALL_ANGLE_EPSILON {
        return (q, DQuat::IDENTITY);
    }
    let twist = twist / length;
    let twist = if twist.w < 0.0 { -twist } else { twist };
    (q * twist.conjugate(), twist)
}

/// Finds the rotation that best maps one set of vectors onto another.
///
/// For pairs `(a, b)`, returns the rotation `R` that minimizes the sum of
/// `|R * a - b|²`, which is the same as maximizing the sum of
/// `b · (R * a)`. Longer vectors carry more weight. This is Wahba's problem,
/// or the orthogonal Procrustes problem without translation; it is solved in
/// closed form with Horn's unit-quaternion method (B. K. P. Horn,
/// "Closed-form solution of absolute orientation using unit quaternions",
/// *Journal of the Optical Society of America A* 4(4), 1987).
///
/// The best rotation is unique when the vectors `a` span at least a plane,
/// and so do the vectors `b`. When either set is parallel to a single
/// direction, any rotation about it fits equally well and one of them is
/// returned. With no pairs, or only zero vectors, the result is the
/// identity.
///
/// # Example
///
/// ```
/// use motion_bridge::glam::{DQuat, DVec3};
/// use motion_bridge::rotation;
///
/// let r = DQuat::from_rotation_z(0.3) * DQuat::from_rotation_x(-1.1);
/// let a = [DVec3::X, DVec3::new(0.0, 2.0, 1.0)];
/// let fit = rotation::align_vectors(&[(a[0], r * a[0]), (a[1], r * a[1])]);
/// assert!(fit.abs_diff_eq(r, 1e-12) || fit.abs_diff_eq(-r, 1e-12));
/// ```
#[must_use]
pub fn align_vectors(pairs: &[(DVec3, DVec3)]) -> DQuat {
    // Horn's method: the best rotation is the eigenvector of the largest
    // eigenvalue of a symmetric 4x4 matrix built from the cross-covariance
    // matrix, whose entry (i, j) is the sum of a_i * b_j.
    let mut cov = [[0.0; 3]; 3];
    for (from, to) in pairs {
        for (i, row) in cov.iter_mut().enumerate() {
            for (j, value) in row.iter_mut().enumerate() {
                *value += from[i] * to[j];
            }
        }
    }
    let [[sxx, sxy, sxz], [syx, syy, syz], [szx, szy, szz]] = cov;
    let horn = [
        [sxx + syy + szz, syz - szy, szx - sxz, sxy - syx],
        [syz - szy, sxx - syy - szz, sxy + syx, szx + sxz],
        [szx - sxz, sxy + syx, -sxx + syy - szz, syz + szy],
        [sxy - syx, szx + sxz, syz + szy, -sxx - syy + szz],
    ];
    // The eigenvector holds the quaternion as (w, x, y, z).
    let [w, x, y, z] = largest_eigenvector(horn);
    let fit = DQuat::from_xyzw(x, y, z, w).normalize();
    if fit.w < 0.0 { -fit } else { fit }
}

/// Returns a unit eigenvector for the largest eigenvalue of a symmetric 4x4
/// matrix, using cyclic Jacobi rotations (G. H. Golub and C. F. Van Loan,
/// *Matrix Computations*, 4th edition, section 8.5).
///
/// Only additions, multiplications, divisions and square roots are used, so
/// the result is the same on every platform.
fn largest_eigenvector(mut matrix: [[f64; 4]; 4]) -> [f64; 4] {
    const MAX_SWEEPS: usize = 50;
    // Columns are the eigenvectors once the matrix is diagonal.
    let mut vectors = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    // Turns columns `p` and `q` of `rows` by the angle with this cosine and
    // sine.
    let rotate_columns = |rows: &mut [[f64; 4]; 4], p: usize, q: usize, cos: f64, sin: f64| {
        for row in rows {
            let (at_p, at_q) = (row[p], row[q]);
            row[p] = cos * at_p - sin * at_q;
            row[q] = sin * at_p + cos * at_q;
        }
    };
    let total: f64 = matrix.iter().flatten().map(|value| value * value).sum();
    for _ in 0..MAX_SWEEPS {
        let off_diagonal: f64 = (0..4)
            .flat_map(|p| (p + 1..4).map(move |q| (p, q)))
            .map(|(p, q)| matrix[p][q] * matrix[p][q])
            .sum();
        if off_diagonal <= total * 1e-30 {
            break;
        }
        for p in 0..3 {
            for q in p + 1..4 {
                let off = matrix[p][q];
                if off.abs() <= f64::MIN_POSITIVE {
                    continue;
                }
                // The rotation in the (p, q) plane that zeroes this entry.
                let theta = (matrix[q][q] - matrix[p][p]) / (2.0 * off);
                let tan = if theta.abs() > 1e100 {
                    0.5 / theta
                } else {
                    theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt())
                };
                let cos = 1.0 / (tan * tan + 1.0).sqrt();
                let sin = tan * cos;
                // matrix = J^T * matrix * J, then vectors = vectors * J.
                rotate_columns(&mut matrix, p, q, cos, sin);
                let (row_p, row_q) = (matrix[p], matrix[q]);
                for (col, (at_p, at_q)) in row_p.into_iter().zip(row_q).enumerate() {
                    matrix[p][col] = cos * at_p - sin * at_q;
                    matrix[q][col] = sin * at_p + cos * at_q;
                }
                rotate_columns(&mut vectors, p, q, cos, sin);
            }
        }
    }
    let mut best = 0;
    for index in 1..4 {
        if matrix[index][index] > matrix[best][best] {
            best = index;
        }
    }
    vectors.map(|row| row[best])
}

/// Shifts `angle` by a multiple of 2π so that it is as close as possible to
/// `target`.
fn wrap_near(angle: f64, target: f64) -> f64 {
    angle + TAU * ((target - angle) / TAU).round()
}

/// Applies [`wrap_near`] to each angle with the matching target.
fn wrap_all_near(angles: [f64; 3], targets: [f64; 3]) -> [f64; 3] {
    [
        wrap_near(angles[0], targets[0]),
        wrap_near(angles[1], targets[1]),
        wrap_near(angles[2], targets[2]),
    ]
}

fn distance_squared(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.iter().zip(b).map(|(x, y)| (x - y) * (x - y)).sum()
}
