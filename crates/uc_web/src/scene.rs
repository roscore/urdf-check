//! Robot scene on top of gl.rs: z-up model → y-up GL conversion, primitive parts, layers,
//! highlight colours, picking. Pure helpers are host-tested.
use crate::gl::{self, Geo, Mesh, Paint, Renderer};
use crate::math::{self, M4, V};
use uc_core::check::{self, Sev};
use uc_core::kin::{self, len, scale, Tf, V3, I3};
use uc_core::model::{Geom, Model, Shape};

/// Model (z up) → GL (y up): (x, y, z) → (x, z, −y), a proper rotation.
pub fn gl_v(v: V3) -> V {
    [v[0] as f32, v[2] as f32, -v[1] as f32]
}
/// GL → model, inverse of gl_v.
pub fn model_v(v: V) -> V3 {
    [v[0] as f64, -(v[2] as f64), v[1] as f64]
}
/// GL model matrix for a z-up local mesh placed at tf with per-axis scale s.
pub fn mz(tf: &Tf, s: V3) -> M4 {
    let c = |k| gl_v(kin::col(&tf.r, k));
    math::basis(c(0), c(1), c(2), s.map(|v| v as f32), gl_v(tf.t))
}

#[derive(Clone, Copy, PartialEq)]
pub enum Prim {
    Cube,
    Cyl,
    Sph,
}

pub struct Part {
    pub prim: Prim,
    pub tf: Tf,
    pub s: V3,
    pub proxy: bool,
}

/// Unit primitives that draw a geometry (capsule = cylinder + two spheres).
pub fn parts(link: &Tf, g: &Geom) -> Vec<Part> {
    let tf = link.mul(&g.origin);
    let p = |prim, tf, s, proxy| Part { prim, tf, s, proxy };
    match g.shape {
        Shape::Box(s) => vec![p(Prim::Cube, tf, s, false)],
        Shape::Cylinder { r, len } => vec![p(Prim::Cyl, tf, [2. * r, 2. * r, len], false)],
        Shape::Sphere(r) => vec![p(Prim::Sph, tf, [r; 3], false)],
        Shape::Capsule { r, len } => {
            let cap = |z: f64| p(Prim::Sph, tf.mul(&Tf::new(I3, [0., 0., z])), [r; 3], false);
            vec![p(Prim::Cyl, tf, [2. * r, 2. * r, len], false), cap(len / 2.), cap(-len / 2.)]
        }
        Shape::Mesh(_) => vec![p(Prim::Cube, tf, [0.05; 3], true)],
    }
}

pub struct Meshes {
    cube: Mesh,
    cyl: Mesh,
    sph: Mesh,
    axes: Mesh,
    seg: Mesh,
    ring: Mesh,
}

impl Meshes {
    pub fn new(r: &Renderer) -> Option<Self> {
        let mut cyl = gl::cylinder(28);
        // gl.rs cylinders run along y; ours run along local z: (x, y, z) → (z, x, y).
        for b in [&mut cyl.pos, &mut cyl.nrm] {
            for v in b.chunks_mut(3) {
                let (x, y, z) = (v[0], v[1], v[2]);
                v.copy_from_slice(&[z, x, y]);
            }
        }
        let mut axes = gl::lines(&[[0.; 3], [1., 0., 0.], [0.; 3], [0., 1., 0.], [0.; 3], [0., 0., 1.]]);
        axes.col = [[1., 0.3, 0.3], [0.3, 1., 0.3], [0.35, 0.55, 1.]].iter().flat_map(|c| [*c, *c]).flatten().collect();
        let seg: Geo = gl::lines(&[[0.; 3], [0., 0., 1.]]);
        Some(Meshes {
            cube: r.mesh(&gl::cube())?,
            cyl: r.mesh(&cyl)?,
            sph: r.mesh(&gl::sphere(20))?,
            axes: r.mesh(&axes)?,
            seg: r.mesh(&seg)?,
            ring: r.mesh(&gl::ring(0.8, 1.0, 40))?,
        })
    }
    fn get(&self, p: Prim) -> &Mesh {
        match p {
            Prim::Cube => &self.cube,
            Prim::Cyl => &self.cyl,
            Prim::Sph => &self.sph,
        }
    }
}

/// Link colour tinted by severity.
pub fn tint(c: [f64; 4], s: Sev) -> [f32; 4] {
    let (k, to) = match s {
        Sev::Bad => (0.6, [1.0, 0.18, 0.15]),
        Sev::Warn => (0.55, [1.0, 0.66, 0.1]),
        _ => (0.0, [0.; 3]),
    };
    let m = |i: usize| (c[i] * (1. - k) + to[i] * k) as f32;
    [m(0), m(1), m(2), c[3].clamp(0., 1.) as f32]
}

pub struct Scene<'a> {
    pub m: &'a Model,
    /// Link frames in world (already lifted so the model stands on the ground).
    pub tf: &'a [Tf],
    pub sev: &'a [Sev],
    /// World COM (lifted) and total mass.
    pub com: V3,
    pub total: f64,
    pub layers: [bool; 7],
    pub hover: Option<usize>,
    pub sel: Option<usize>,
    pub t: f64,
    pub size: f64,
}

pub fn draw(r: &Renderer, me: &Meshes, s: &Scene, view: &M4, proj: &M4, eye: V, vp: [i32; 4]) {
    r.begin(view, proj, eye, vp);
    let mut solid: Vec<(Prim, M4, Paint)> = vec![];
    let mut glass: Vec<(Prim, M4, Paint)> = vec![];
    let pulse = (0.5 + 0.5 * (s.t * 4.).sin()) as f32;
    let max_mass = s.m.links.iter().filter_map(|l| l.inertial.as_ref().map(|i| i.mass)).fold(0f64, f64::max).max(1e-12);
    for (i, link) in s.m.links.iter().enumerate() {
        let sv = s.sev[i];
        let dim = s.layers[6] && sv < Sev::Warn;
        let glow = if sv >= Sev::Warn { 0.1 + 0.16 * pulse } else { 0. } + if s.hover == Some(i) { 0.22 } else { 0. } + if s.sel == Some(i) { 0.18 } else { 0. };
        let vis = if link.visuals.is_empty() { &link.collisions } else { &link.visuals };
        if s.layers[0] {
            for g in vis {
                for p in parts(&s.tf[i], g) {
                    let mut c = tint(g.rgba, sv);
                    if p.proxy || dim || c[3] < 1. {
                        c[3] = if dim { 0.16 } else if p.proxy { 0.45 } else { c[3] };
                        glass.push((p.prim, mz(&p.tf, p.s), Paint { glow, ..Paint::lit(c) }));
                    } else {
                        solid.push((p.prim, mz(&p.tf, p.s), Paint { glow, ..Paint::lit(c) }));
                    }
                }
            }
        }
        if s.layers[1] {
            let c = if sv >= Sev::Warn { tint([1., 0.5, 0.2, 0.32], sv) } else { [0.3, 0.85, 0.55, 0.26] };
            for g in &link.collisions {
                for p in parts(&s.tf[i], g) {
                    glass.push((p.prim, mz(&p.tf, p.s), Paint { glow, ..Paint::lit(c) }));
                }
            }
        }
        if s.layers[2] {
            r.draw(&me.axes, &mz(&s.tf[i], [s.size * 0.06; 3]), Paint::flat([1.; 4]));
        }
        if let Some(inr) = &link.inertial {
            let at = s.tf[i].mul(&inr.origin);
            if s.layers[4] && inr.mass > 0. {
                let (e, ax) = check::principal(&inr.inertia);
                let b = check::equiv_box(e, inr.mass).map(|v| v.max(s.size * 0.004));
                glass.push((Prim::Cube, mz(&at.mul(&Tf::new(ax, [0.; 3])), b), Paint::lit([0.35, 0.65, 1., 0.28])));
            }
            if s.layers[5] && inr.mass > 0. {
                let rad = s.size * 0.012 * (inr.mass / max_mass).cbrt().max(0.3);
                solid.push((Prim::Sph, mz(&Tf::new(I3, at.t), [rad; 3]), Paint::lit([0.95, 0.95, 0.98, 1.])));
            }
        }
    }
    if s.layers[3] {
        for &j in &s.m.tree.order {
            let jt = &s.m.joints[j];
            let Some(c) = s.m.link_index(&jt.child) else { continue };
            if !jt.kind.is_1dof() || len(jt.axis) < 1e-12 {
                continue;
            }
            let f = &s.tf[c];
            let dir = kin::mat_vec(&f.r, scale(jt.axis, 1. / len(jt.axis)));
            let at = Tf::new(kin::z_to(dir), f.apply(jt.pivot));
            let col = if jt.kind == uc_core::model::JKind::Prismatic { [0.2, 0.9, 1., 1.] } else { [1., 0.85, 0.2, 1.] };
            let l = s.size * 0.1;
            r.draw(&me.seg, &mz(&at.mul(&Tf::new(I3, [0., 0., -l * 0.4])), [1., 1., l * 1.4]), Paint::flat(col));
            solid.push((Prim::Sph, mz(&at.mul(&Tf::new(I3, [0., 0., l])), [s.size * 0.007; 3]), Paint::flat(col)));
        }
    }
    if s.layers[5] && s.total > 0. {
        let c = s.com;
        let rad = s.size * 0.025;
        solid.push((Prim::Sph, mz(&Tf::new(I3, c), [rad; 3]), Paint::lit([1., 0.78, 0.1, 1.])));
        r.draw(&me.seg, &mz(&Tf::new(I3, [c[0], c[1], 0.]), [1., 1., c[2].max(1e-6)]), Paint::flat([1., 0.78, 0.1, 0.8]));
        let g = gl_v([c[0], c[1], 0.]);
        let m = math::basis([1., 0., 0.], [0., 1., 0.], [0., 0., 1.], [(rad * 1.6) as f32; 3], [g[0], 0.003, g[2]]);
        r.draw(&me.ring, &m, Paint::flat([1., 0.78, 0.1, 0.9]));
    }
    for (p, m, _) in solid.iter().filter(|x| x.2.color[3] >= 1. && x.2.lit) {
        r.shadow(me.get(*p), m);
    }
    for (p, m, paint) in solid.iter().chain(&glass) {
        r.draw(me.get(*p), m, *paint);
    }
}

/// OBBs used for picking and framing (visual, else collision geometry).
fn link_obbs(m: &Model, tf: &[Tf], l: usize) -> Vec<check::Obb> {
    let link = &m.links[l];
    let gs = if link.visuals.is_empty() { &link.collisions } else { &link.visuals };
    gs.iter().map(|g| check::geom_obb(&tf[l], g)).collect()
}

/// Nearest link hit by a GL-space ray.
pub fn pick(m: &Model, tf: &[Tf], o: V, d: V) -> Option<usize> {
    let (o, d) = (model_v(o), model_v(d));
    (0..m.links.len())
        .filter_map(|l| link_obbs(m, tf, l).iter().filter_map(|b| check::ray_obb(o, d, b)).reduce(f64::min).map(|t| (l, t)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|x| x.0)
}

/// World centre of a link's geometry (frame origin if it has none).
pub fn link_center(m: &Model, tf: &[Tf], l: usize) -> V3 {
    let b = link_obbs(m, tf, l);
    if b.is_empty() {
        return tf[l].t;
    }
    scale(b.iter().fold([0.; 3], |a, o| kin::add(a, o.c)), 1. / b.len() as f64)
}

/// World bounding box of all geometry and frames.
pub fn bounds(m: &Model, tf: &[Tf]) -> (V3, V3) {
    let mut pts: Vec<V3> = tf.to_vec().iter().map(|t| t.t).collect();
    for l in 0..m.links.len() {
        for b in link_obbs(m, tf, l) {
            pts.extend(b.corners());
        }
    }
    let lo = std::array::from_fn(|k| pts.iter().map(|p| p[k]).fold(f64::MAX, f64::min));
    let hi = std::array::from_fn(|k| pts.iter().map(|p| p[k]).fold(f64::MIN, f64::max));
    if pts.is_empty() { ([0.; 3], [0.; 3]) } else { (lo, hi) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn z_up_to_y_up_is_a_rotation() {
        assert_eq!(gl_v([0., 0., 1.]), [0., 1., 0.]);
        assert_eq!(model_v(gl_v([1., 2., 3.])), [1., 2., 3.]);
        let c = [gl_v([1., 0., 0.]), gl_v([0., 1., 0.]), gl_v([0., 0., 1.])];
        assert_eq!(math::dot(math::cross(c[0], c[1]), c[2]), 1.0, "det +1");
        let tf = Tf::new(kin::rpy([0.3, 0.2, -0.5]), [1., -2., 0.5]);
        let p = [0.1, 0.2, 0.3];
        let a = math::transform(&mz(&tf, [1.; 3]), p.map(|v| v as f32));
        let b = gl_v(tf.apply(p));
        assert!((0..3).all(|k| (a[k] - b[k]).abs() < 1e-5));
    }

    #[test]
    fn pick_hits_nearest_link() {
        let m = uc_core::load(&uc_core::sample::arm(false)).unwrap();
        let tf = kin::fk(&m, &[]);
        // Straight down onto the torso top from above (GL y up).
        let c = gl_v([0., 0., 3.]);
        assert_eq!(pick(&m, &tf, c, [0., -1., 0.]), m.link_index("torso"));
        let (lo, hi) = bounds(&m, &tf);
        assert!(lo[2] >= -1e-9 && hi[2] > 1.1);
    }
}
