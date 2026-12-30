use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    #[inline]
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    #[inline]
    pub const fn zero() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        }
    }

    #[inline]
    pub fn from_f32(p: [f32; 3]) -> Self {
        Self {
            x: p[0] as f64,
            y: p[1] as f64,
            z: p[2] as f64,
        }
    }

    #[inline]
    pub fn to_f32(self) -> [f32; 3] {
        [self.x as f32, self.y as f32, self.z as f32]
    }

    #[inline]
    pub fn to_array(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }

    #[inline]
    pub fn from_array(a: [f64; 3]) -> Self {
        Self {
            x: a[0],
            y: a[1],
            z: a[2],
        }
    }

    #[inline]
    pub fn add(self, other: Self) -> Self {
        Self {
            x: self.x + other.x,
            y: self.y + other.y,
            z: self.z + other.z,
        }
    }

    #[inline]
    pub fn sub(self, other: Self) -> Self {
        Self {
            x: self.x - other.x,
            y: self.y - other.y,
            z: self.z - other.z,
        }
    }

    #[inline]
    pub fn scale(self, s: f64) -> Self {
        Self {
            x: self.x * s,
            y: self.y * s,
            z: self.z * s,
        }
    }

    #[inline]
    pub fn dot(self, other: Self) -> f64 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    #[inline]
    pub fn cross(self, other: Self) -> Self {
        Self {
            x: self.y * other.z - self.z * other.y,
            y: self.z * other.x - self.x * other.z,
            z: self.x * other.y - self.y * other.x,
        }
    }

    #[inline]
    pub fn norm_sq(self) -> f64 {
        self.dot(self)
    }

    #[inline]
    pub fn norm(self) -> f64 {
        self.norm_sq().sqrt()
    }

    #[inline]
    pub fn normalize(self) -> Self {
        let n = self.norm();
        if n > 1e-12 {
            self.scale(1.0 / n)
        } else {
            Self::zero()
        }
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Mat3(pub [[f64; 3]; 3]);

impl Default for Mat3 {
    fn default() -> Self {
        Self::identity()
    }
}

impl Mat3 {
    #[inline]
    pub const fn identity() -> Self {
        Self([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    #[inline]
    pub const fn zero() -> Self {
        Self([[0.0; 3]; 3])
    }

    #[inline]
    pub fn from_flat_row_major(v: [f64; 9]) -> Self {
        Self([[v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]]])
    }

    #[inline]
    pub fn outer(a: Vec3, b: Vec3) -> Self {
        Self([
            [a.x * b.x, a.x * b.y, a.x * b.z],
            [a.y * b.x, a.y * b.y, a.y * b.z],
            [a.z * b.x, a.z * b.y, a.z * b.z],
        ])
    }

    #[inline]
    pub fn transpose(&self) -> Self {
        let m = &self.0;
        Self([
            [m[0][0], m[1][0], m[2][0]],
            [m[0][1], m[1][1], m[2][1]],
            [m[0][2], m[1][2], m[2][2]],
        ])
    }

    #[inline]
    pub fn symmetrize(&self) -> Self {
        let m = &self.0;
        let a01 = 0.5 * (m[0][1] + m[1][0]);
        let a02 = 0.5 * (m[0][2] + m[2][0]);
        let a12 = 0.5 * (m[1][2] + m[2][1]);
        Self([
            [m[0][0], a01, a02],
            [a01, m[1][1], a12],
            [a02, a12, m[2][2]],
        ])
    }

    #[inline]
    pub fn add(&self, other: &Self) -> Self {
        let mut out = [[0.0; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                out[r][c] = self.0[r][c] + other.0[r][c];
            }
        }
        Self(out)
    }

    #[inline]
    pub fn sub(&self, other: &Self) -> Self {
        let mut out = [[0.0; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                out[r][c] = self.0[r][c] - other.0[r][c];
            }
        }
        Self(out)
    }

    #[inline]
    pub fn scale(&self, s: f64) -> Self {
        let mut out = [[0.0; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                out[r][c] = self.0[r][c] * s;
            }
        }
        Self(out)
    }

    #[inline]
    pub fn mul_vec(&self, v: Vec3) -> Vec3 {
        let m = &self.0;
        Vec3 {
            x: m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            y: m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            z: m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
        }
    }

    #[inline]
    pub fn mul_mat(&self, other: &Self) -> Self {
        let a = &self.0;
        let b = &other.0;
        let mut out = [[0.0; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
            }
        }
        Self(out)
    }

    #[inline]
    pub fn trace(&self) -> f64 {
        self.0[0][0] + self.0[1][1] + self.0[2][2]
    }

    #[inline]
    pub fn det(&self) -> f64 {
        let m = &self.0;
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    }

    pub fn inverse(&self) -> Option<Self> {
        let det = self.det();
        if !det.is_finite() || det.abs() < 1e-15 {
            return None;
        }
        let inv_det = 1.0 / det;
        let m = &self.0;
        Some(Self([
            [
                (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv_det,
                (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_det,
                (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_det,
            ],
            [
                (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv_det,
                (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_det,
                (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_det,
            ],
            [
                (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv_det,
                (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_det,
                (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_det,
            ],
        ]))
    }

    pub fn is_finite(&self) -> bool {
        self.0
            .iter()
            .all(|row| row.iter().all(|v| v.is_finite()))
    }

    /// Jacobi eigendecomposition of a symmetric 3x3 matrix.
    /// Returns `(eigenvalues, eigenvectors)` where columns of `eigenvectors` correspond to `eigenvalues`.
    pub fn symmetric_eigen(&self) -> ([f64; 3], Self) {
        let mut a = self.symmetrize().0;
        let mut v = Self::identity().0;

        for _ in 0..32 {
            // Find largest off-diagonal element.
            let (mut p, mut q, mut max_off) = (0usize, 1usize, a[0][1].abs());
            if a[0][2].abs() > max_off {
                p = 0;
                q = 2;
                max_off = a[0][2].abs();
            }
            if a[1][2].abs() > max_off {
                p = 1;
                q = 2;
                max_off = a[1][2].abs();
            }
            if max_off < 1e-12 {
                break;
            }

            let apq = a[p][q];
            let app = a[p][p];
            let aqq = a[q][q];
            let tau = (aqq - app) / (2.0 * apq);
            let t = if tau >= 0.0 {
                1.0 / (tau + (1.0 + tau * tau).sqrt())
            } else {
                -1.0 / (-tau + (1.0 + tau * tau).sqrt())
            };
            let c = 1.0 / (1.0 + t * t).sqrt();
            let s = t * c;

            // Update diagonal and off-diagonal entries of A.
            a[p][p] = app - t * apq;
            a[q][q] = aqq + t * apq;
            a[p][q] = 0.0;
            a[q][p] = 0.0;
            for r in 0..3 {
                if r != p && r != q {
                    let arp = a[r][p];
                    let arq = a[r][q];
                    a[r][p] = c * arp - s * arq;
                    a[p][r] = a[r][p];
                    a[r][q] = s * arp + c * arq;
                    a[q][r] = a[r][q];
                }
            }

            // Accumulate eigenvectors V = V * G.
            for r in 0..3 {
                let vrp = v[r][p];
                let vrq = v[r][q];
                v[r][p] = c * vrp - s * vrq;
                v[r][q] = s * vrp + c * vrq;
            }
        }

        ([a[0][0], a[1][1], a[2][2]], Self(v))
    }

    /// Regularize a symmetric 3x3 covariance matrix by clamping eigenvalues below `min_eig`.
    /// Returns `(regularized_cov, inverse_cov)`.
    pub fn regularize_covariance(&self, min_eig: f64) -> (Self, Self) {
        let floor = if min_eig.is_finite() && min_eig > 1e-6 {
            min_eig
        } else {
            0.01
        };
        let (evals, evecs) = self.symmetric_eigen();
        let mut reg_evals = [0.0; 3];
        let mut inv_evals = [0.0; 3];
        for i in 0..3 {
            let e = if evals[i].is_finite() {
                evals[i].max(floor)
            } else {
                floor
            };
            reg_evals[i] = e;
            inv_evals[i] = 1.0 / e;
        }

        let v = &evecs.0;
        let mut reg = [[0.0; 3]; 3];
        let mut inv = [[0.0; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                let mut rv = 0.0;
                let mut iv = 0.0;
                for k in 0..3 {
                    let prod = v[r][k] * v[c][k];
                    rv += prod * reg_evals[k];
                    iv += prod * inv_evals[k];
                }
                reg[r][c] = rv;
                inv[r][c] = iv;
            }
        }
        (Self(reg).symmetrize(), Self(inv).symmetrize())
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Pose2D {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

impl Pose2D {
    #[inline]
    pub const fn new(x: f64, y: f64, yaw: f64) -> Self {
        Self { x, y, yaw }
    }
}

/// Rigid SE(3) pose parameterized by translation and ZYX Euler angles (radians).
/// Rotation convention: `R = Rz(yaw) * Ry(pitch) * Rx(roll)`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Pose3D {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
}

impl Pose3D {
    #[inline]
    pub const fn identity() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        }
    }

    #[inline]
    pub fn from_xyz_rpy(x: f64, y: f64, z: f64, roll: f64, pitch: f64, yaw: f64) -> Self {
        Self {
            x,
            y,
            z,
            roll: normalize_angle(roll),
            pitch: normalize_angle(pitch),
            yaw: normalize_angle(yaw),
        }
    }

    #[inline]
    pub fn from_pose2d(p: Pose2D, z: f64) -> Self {
        Self {
            x: p.x,
            y: p.y,
            z,
            roll: 0.0,
            pitch: 0.0,
            yaw: normalize_angle(p.yaw),
        }
    }

    #[inline]
    pub fn to_pose2d(&self) -> Pose2D {
        Pose2D {
            x: self.x,
            y: self.y,
            yaw: self.yaw,
        }
    }

    #[inline]
    pub fn translation(&self) -> Vec3 {
        Vec3::new(self.x, self.y, self.z)
    }

    #[inline]
    pub fn rotation_matrix(&self) -> Mat3 {
        euler_to_mat3(self.roll, self.pitch, self.yaw)
    }

    pub fn from_rotation_and_translation(rot: Mat3, t: Vec3) -> Self {
        let (roll, pitch, yaw) = mat3_to_euler(rot);
        Self {
            x: t.x,
            y: t.y,
            z: t.z,
            roll,
            pitch,
            yaw,
        }
    }

    #[inline]
    pub fn transform_point(&self, p: Vec3) -> Vec3 {
        let r = self.rotation_matrix();
        r.mul_vec(p).add(self.translation())
    }

    #[inline]
    pub fn inverse(&self) -> Self {
        let rt = self.rotation_matrix().transpose();
        let inv_t = rt.mul_vec(self.translation()).scale(-1.0);
        Self::from_rotation_and_translation(rt, inv_t)
    }

    /// Compose `self * other`.
    #[inline]
    pub fn compose(&self, other: &Self) -> Self {
        let r1 = self.rotation_matrix();
        let r2 = other.rotation_matrix();
        let r = r1.mul_mat(&r2);
        let t = r1.mul_vec(other.translation()).add(self.translation());
        Self::from_rotation_and_translation(r, t)
    }

    #[inline]
    pub fn is_finite(&self) -> bool {
        self.x.is_finite()
            && self.y.is_finite()
            && self.z.is_finite()
            && self.roll.is_finite()
            && self.pitch.is_finite()
            && self.yaw.is_finite()
    }
}

/// Normalize an angle in radians to `[-pi, pi]`.
#[inline]
pub fn normalize_angle(angle: f64) -> f64 {
    if !angle.is_finite() {
        return 0.0;
    }
    let mut a = (angle + PI).rem_euclid(2.0 * PI) - PI;
    if a <= -PI {
        a += 2.0 * PI;
    }
    a
}

#[inline]
pub fn skew(v: Vec3) -> Mat3 {
    Mat3([
        [0.0, -v.z, v.y],
        [v.z, 0.0, -v.x],
        [-v.y, v.x, 0.0],
    ])
}

#[inline]
pub fn rot_x(a: f64) -> Mat3 {
    let (s, c) = a.sin_cos();
    Mat3([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
}

#[inline]
pub fn rot_y(a: f64) -> Mat3 {
    let (s, c) = a.sin_cos();
    Mat3([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
}

#[inline]
pub fn rot_z(a: f64) -> Mat3 {
    let (s, c) = a.sin_cos();
    Mat3([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
}

#[inline]
pub fn euler_to_mat3(roll: f64, pitch: f64, yaw: f64) -> Mat3 {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    Mat3([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])
}

#[inline]
pub fn mat3_to_euler(r: Mat3) -> (f64, f64, f64) {
    let m = &r.0;
    let sp = (-m[2][0]).clamp(-1.0, 1.0);
    let pitch = sp.asin();
    if m[2][0].abs() < 0.999_999 {
        let roll = m[2][1].atan2(m[2][2]);
        let yaw = m[1][0].atan2(m[0][0]);
        (roll, pitch, yaw)
    } else {
        let roll = 0.0;
        let yaw = (-m[0][1]).atan2(m[1][1]);
        (roll, pitch, yaw)
    }
}

/// SO(3) exponential map (Rodrigues formula).
pub fn so3_exp(w: Vec3) -> Mat3 {
    let theta = w.norm();
    let eye = Mat3::identity();
    if theta < 1e-8 {
        let k = skew(w);
        return eye.add(&k).add(&k.mul_mat(&k).scale(0.5));
    }
    let k = skew(w.scale(1.0 / theta));
    let k2 = k.mul_mat(&k);
    let (s, c) = theta.sin_cos();
    eye.add(&k.scale(s)).add(&k2.scale(1.0 - c))
}

/// SO(3) logarithmic map returning rotation vector.
pub fn so3_log(r: Mat3) -> Vec3 {
    let m = &r.0;
    let cos_t = ((r.trace() - 1.0) * 0.5).clamp(-1.0, 1.0);
    let theta = cos_t.acos();
    let v = Vec3::new(m[2][1] - m[1][2], m[0][2] - m[2][0], m[1][0] - m[0][1]);
    if theta < 1e-7 {
        return v.scale(0.5);
    }
    if (PI - theta) < 1e-4 {
        let diag = [m[0][0], m[1][1], m[2][2]];
        let idx = if diag[0] >= diag[1] && diag[0] >= diag[2] {
            0
        } else if diag[1] >= diag[2] {
            1
        } else {
            2
        };
        let axis = Vec3::new(
            0.5 * (m[0][idx] + m[idx][0]) + if idx == 0 { 1.0 } else { 0.0 },
            0.5 * (m[1][idx] + m[idx][1]) + if idx == 1 { 1.0 } else { 0.0 },
            0.5 * (m[2][idx] + m[idx][2]) + if idx == 2 { 1.0 } else { 0.0 },
        )
        .normalize();
        return axis.scale(theta);
    }
    v.scale(theta / (2.0 * theta.sin()))
}

pub fn rotation_geodesic_angle(r1: Mat3, r2: Mat3) -> f64 {
    so3_log(r1.transpose().mul_mat(&r2)).norm()
}

/// Solve `A x = b` for small dense `N x N` systems using Gaussian elimination with partial pivoting.
pub fn solve_linear<const N: usize>(a: &[[f64; N]; N], b: &[f64; N]) -> Option<[f64; N]> {
    let mut m = *a;
    let mut rhs = *b;

    for col in 0..N {
        let mut pivot_row = col;
        let mut max_abs = m[col][col].abs();
        for row in (col + 1)..N {
            let val = m[row][col].abs();
            if val > max_abs {
                max_abs = val;
                pivot_row = row;
            }
        }
        if !max_abs.is_finite() || max_abs < 1e-12 {
            return None;
        }
        if pivot_row != col {
            m.swap(col, pivot_row);
            rhs.swap(col, pivot_row);
        }

        let pivot = m[col][col];
        for row in (col + 1)..N {
            let factor = m[row][col] / pivot;
            m[row][col] = 0.0;
            for k in (col + 1)..N {
                m[row][k] -= factor * m[col][k];
            }
            rhs[row] -= factor * rhs[col];
        }
    }

    let mut x = [0.0; N];
    for row in (0..N).rev() {
        let mut sum = rhs[row];
        for k in (row + 1)..N {
            sum -= m[row][k] * x[k];
        }
        let val = sum / m[row][row];
        if !val.is_finite() {
            return None;
        }
        x[row] = val;
    }
    Some(x)
}

/// Invert a small dense `N x N` matrix using Gauss-Jordan elimination with partial pivoting.
pub fn invert_matrix<const N: usize>(a: &[[f64; N]; N]) -> Option<[[f64; N]; N]> {
    let mut m = *a;
    let mut inv = [[0.0; N]; N];
    for i in 0..N {
        inv[i][i] = 1.0;
    }

    for col in 0..N {
        let mut pivot_row = col;
        let mut max_abs = m[col][col].abs();
        for row in (col + 1)..N {
            let val = m[row][col].abs();
            if val > max_abs {
                max_abs = val;
                pivot_row = row;
            }
        }
        if !max_abs.is_finite() || max_abs < 1e-12 {
            return None;
        }
        if pivot_row != col {
            m.swap(col, pivot_row);
            inv.swap(col, pivot_row);
        }

        let inv_pivot = 1.0 / m[col][col];
        for k in 0..N {
            m[col][k] *= inv_pivot;
            inv[col][k] *= inv_pivot;
        }
        for row in 0..N {
            if row == col {
                continue;
            }
            let factor = m[row][col];
            if factor == 0.0 {
                continue;
            }
            for k in 0..N {
                m[row][k] -= factor * m[col][k];
                inv[row][k] -= factor * inv[col][k];
            }
        }
    }

    Some(inv)
}

/// Solve a 6x6 linear system `A x = b` with partial pivoting.
#[inline]
pub fn solve_6x6(a: &[[f64; 6]; 6], b: &[f64; 6]) -> Option<[f64; 6]> {
    solve_linear::<6>(a, b)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn se3_compose_inverse_roundtrip() {
        let a = Pose3D::from_xyz_rpy(1.5, -2.3, 0.4, 0.12, -0.08, 1.1);
        let b = Pose3D::from_xyz_rpy(-0.7, 3.1, -0.2, -0.05, 0.15, -2.4);
        let p = Vec3::new(4.2, -1.7, 2.9);

        let via_compose = a.compose(&b).transform_point(p);
        let via_seq = a.transform_point(b.transform_point(p));
        assert!(via_compose.sub(via_seq).norm() < 1e-10);

        let back = a.inverse().transform_point(a.transform_point(p));
        assert!(back.sub(p).norm() < 1e-10);
    }

    #[test]
    fn so3_exp_log_roundtrip() {
        let w = Vec3::new(0.25, -0.18, 0.72);
        let r = so3_exp(w);
        let w2 = so3_log(r);
        assert!(w.sub(w2).norm() < 1e-10);
        assert!((r.det() - 1.0).abs() < 1e-10);
    }

    #[test]
    fn regularize_planar_covariance() {
        let cov = Mat3([[0.8, 0.1, 0.0], [0.1, 0.5, 0.0], [0.0, 0.0, 1e-6]]);
        let (reg, inv) = cov.regularize_covariance(0.01);
        let (evals, _) = reg.symmetric_eigen();
        for e in evals {
            assert!(e >= 0.01 - 1e-9);
        }
        let prod = reg.mul_mat(&inv);
        for r in 0..3 {
            for c in 0..3 {
                let expected = if r == c { 1.0 } else { 0.0 };
                assert!((prod.0[r][c] - expected).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn solve_6x6_and_invert() {
        let mut a = [[0.0; 6]; 6];
        for i in 0..6 {
            a[i][i] = 4.0 + i as f64;
            if i + 1 < 6 {
                a[i][i + 1] = 0.5;
                a[i + 1][i] = 0.5;
            }
        }
        let b = [1.0, -2.0, 3.0, -4.0, 5.0, -6.0];
        let x = solve_6x6(&a, &b).expect("spd system solvable");
        for r in 0..6 {
            let lhs: f64 = (0..6).map(|c| a[r][c] * x[c]).sum();
            assert!((lhs - b[r]).abs() < 1e-10);
        }
        let inv = invert_matrix(&a).expect("invertible");
        for r in 0..6 {
            for c in 0..6 {
                let v: f64 = (0..6).map(|k| a[r][k] * inv[k][c]).sum();
                let exp = if r == c { 1.0 } else { 0.0 };
                assert!((v - exp).abs() < 1e-10);
            }
        }
    }
}
