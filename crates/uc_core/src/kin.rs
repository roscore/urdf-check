//! f64 rigid transforms, rotations (URDF rpy, quaternions, axis-angle), FK over the link tree.
use crate::model::{JKind, Model};

pub type V3 = [f64; 3];
/// Row-major 3×3.
pub type M3 = [[f64; 3]; 3];

pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub fn len(a: V3) -> f64 {
    dot(a, a).sqrt()
}
pub fn mat_mul(a: &M3, b: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}
pub fn mat_vec(a: &M3, v: V3) -> V3 {
    std::array::from_fn(|i| dot(a[i], v))
}
pub fn col(a: &M3, j: usize) -> V3 {
    [a[0][j], a[1][j], a[2][j]]
}
pub const I3: M3 = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];

fn rx(a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    [[1., 0., 0.], [0., c, -s], [0., s, c]]
}
fn ry(a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    [[c, 0., s], [0., 1., 0.], [-s, 0., c]]
}
fn rz(a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    [[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]
}
/// URDF rpy: fixed-axis roll about X, then pitch about Y, then yaw about Z, so Rz·Ry·Rx.
pub fn rpy(r: V3) -> M3 {
    mat_mul(&rz(r[2]), &mat_mul(&ry(r[1]), &rx(r[0])))
}
/// MJCF default euler "xyz" (intrinsic, rotating axes), so Rx·Ry·Rz.
pub fn euler_xyz(e: V3) -> M3 {
    mat_mul(&rx(e[0]), &mat_mul(&ry(e[1]), &rz(e[2])))
}
/// Quaternion (w, x, y, z), normalised; zero quaternion gives identity.
pub fn quat(q: [f64; 4]) -> M3 {
    let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    if n < 1e-12 {
        return I3;
    }
    let [w, x, y, z] = q.map(|v| v / n);
    [
        [1. - 2. * (y * y + z * z), 2. * (x * y - w * z), 2. * (x * z + w * y)],
        [2. * (x * y + w * z), 1. - 2. * (x * x + z * z), 2. * (y * z - w * x)],
        [2. * (x * z - w * y), 2. * (y * z + w * x), 1. - 2. * (x * x + y * y)],
    ]
}
/// Rotation by angle a about unit axis k (Rodrigues).
pub fn axis_angle(k: V3, a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    let t = 1. - c;
    let [x, y, z] = k;
    [
        [c + x * x * t, x * y * t - z * s, x * z * t + y * s],
        [y * x * t + z * s, c + y * y * t, y * z * t - x * s],
        [z * x * t - y * s, z * y * t + x * s, c + z * z * t],
    ]
}
/// Rotation whose z axis points along d (any twist).
pub fn z_to(d: V3) -> M3 {
    let l = len(d);
    if l < 1e-12 {
        return I3;
    }
    let z = scale(d, 1. / l);
    let h = if z[0].abs() < 0.9 { [1., 0., 0.] } else { [0., 1., 0.] };
    let y = cross(z, h);
    let y = scale(y, 1. / len(y));
    let x = cross(y, z);
    [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
}

/// Rigid transform: p_world = r · p + t.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tf {
    pub r: M3,
    pub t: V3,
}

impl Default for Tf {
    fn default() -> Self {
        Tf { r: I3, t: [0.; 3] }
    }
}

impl Tf {
    pub fn new(r: M3, t: V3) -> Self {
        Tf { r, t }
    }
    pub fn mul(&self, o: &Tf) -> Tf {
        Tf { r: mat_mul(&self.r, &o.r), t: add(mat_vec(&self.r, o.t), self.t) }
    }
    pub fn apply(&self, p: V3) -> V3 {
        add(mat_vec(&self.r, p), self.t)
    }
}

/// Eigenvalues of a symmetric 3×3 (ascending), closed form.
pub fn eig_sym(m: &M3) -> V3 {
    let p1 = m[0][1].powi(2) + m[0][2].powi(2) + m[1][2].powi(2);
    let q = (m[0][0] + m[1][1] + m[2][2]) / 3.;
    if p1 < 1e-300 {
        let mut d = [m[0][0], m[1][1], m[2][2]];
        d.sort_by(|a, b| a.total_cmp(b));
        return d;
    }
    let p2 = (m[0][0] - q).powi(2) + (m[1][1] - q).powi(2) + (m[2][2] - q).powi(2) + 2. * p1;
    let p = (p2 / 6.).sqrt();
    let b: M3 = std::array::from_fn(|i| std::array::from_fn(|j| (m[i][j] - if i == j { q } else { 0. }) / p));
    let det = b[0][0] * (b[1][1] * b[2][2] - b[1][2] * b[2][1]) - b[0][1] * (b[1][0] * b[2][2] - b[1][2] * b[2][0])
        + b[0][2] * (b[1][0] * b[2][1] - b[1][1] * b[2][0]);
    let phi = (det / 2.).clamp(-1., 1.).acos() / 3.;
    let e1 = q + 2. * p * phi.cos();
    let e3 = q + 2. * p * (phi + 2. * std::f64::consts::PI / 3.).cos();
    [e3, 3. * q - e1 - e3, e1]
}

/// Effective joint values after mimic (q indexed by joint).
pub fn effective(m: &Model, q: &[f64]) -> Vec<f64> {
    m.joints
        .iter()
        .enumerate()
        .map(|(i, j)| {
            let own = q.get(i).copied().unwrap_or(0.);
            match &j.mimic {
                Some((name, mul, off)) => match m.joints.iter().position(|o| &o.name == name) {
                    Some(k) if k != i => q.get(k).copied().unwrap_or(0.) * mul + off,
                    _ => own,
                },
                None => own,
            }
        })
        .collect()
}

/// World transform of every link frame (unreachable links stay at identity).
pub fn fk(m: &Model, q: &[f64]) -> Vec<Tf> {
    let q = effective(m, q);
    let mut out = vec![Tf::default(); m.links.len()];
    for &j in &m.tree.order {
        let jt = &m.joints[j];
        let (Some(p), Some(c)) = (m.link_index(&jt.parent), m.link_index(&jt.child)) else { continue };
        let k = jt.axis;
        let n = len(k);
        let motion = if n < 1e-12 {
            Tf::default()
        } else {
            let k = scale(k, 1. / n);
            match jt.kind {
                // Rotate about the pivot point: T(p) · R · T(-p).
                JKind::Revolute | JKind::Continuous => {
                    let r = axis_angle(k, q[j]);
                    Tf::new(r, sub(jt.pivot, mat_vec(&r, jt.pivot)))
                }
                JKind::Prismatic => Tf::new(I3, scale(k, q[j])),
                _ => Tf::default(),
            }
        };
        out[c] = out[p].mul(&jt.origin).mul(&motion);
    }
    out
}
