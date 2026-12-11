//! Internal robot model shared by the URDF and MJCF loaders, plus both loaders.
use crate::kin::{self, len, scale, sub, Tf, M3, V3, I3};
use crate::xml::{self, ErrKind, Error, Node};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JKind {
    Revolute,
    Continuous,
    Prismatic,
    Fixed,
    Floating,
    Planar,
    Ball,
}

impl JKind {
    /// Joints the user can pose with one slider.
    pub fn is_1dof(self) -> bool {
        matches!(self, JKind::Revolute | JKind::Continuous | JKind::Prismatic)
    }
    pub fn name(self) -> &'static str {
        ["revolute", "continuous", "prismatic", "fixed", "floating", "planar", "ball"][self as usize]
    }
}

/// Primitive shapes in their own frame. Cylinders and capsules run along z.
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    /// Full edge lengths.
    Box(V3),
    Cylinder { r: f64, len: f64 },
    Sphere(f64),
    /// Straight part length (without the end caps).
    Capsule { r: f64, len: f64 },
    Mesh(String),
}

impl Shape {
    /// Half extents of the shape's own bounding box (mesh: small proxy cube).
    pub fn half(&self) -> V3 {
        match *self {
            Shape::Box(s) => scale(s, 0.5),
            Shape::Cylinder { r, len } => [r, r, len / 2.],
            Shape::Sphere(r) => [r; 3],
            Shape::Capsule { r, len } => [r, r, len / 2. + r],
            Shape::Mesh(_) => [0.025; 3],
        }
    }
    pub fn volume(&self) -> f64 {
        use std::f64::consts::PI;
        match *self {
            Shape::Box(s) => s[0] * s[1] * s[2],
            Shape::Cylinder { r, len } => PI * r * r * len,
            Shape::Sphere(r) => 4. / 3. * PI * r * r * r,
            Shape::Capsule { r, len } => PI * r * r * (len + 4. / 3. * r),
            Shape::Mesh(_) => 0.,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Geom {
    pub origin: Tf,
    pub shape: Shape,
    pub rgba: [f64; 4],
}

#[derive(Clone, Debug, PartialEq)]
pub struct Inertial {
    pub origin: Tf,
    pub mass: f64,
    /// Inertia tensor about the COM, in the inertial frame.
    pub inertia: M3,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Link {
    pub name: String,
    pub inertial: Option<Inertial>,
    pub visuals: Vec<Geom>,
    pub collisions: Vec<Geom>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limit {
    pub lower: f64,
    pub upper: f64,
    pub effort: f64,
    pub velocity: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Joint {
    pub name: String,
    pub kind: JKind,
    pub parent: String,
    pub child: String,
    pub origin: Tf,
    pub axis: V3,
    /// Point (child frame) the rotation is about; MJCF joint pos, zero for URDF.
    pub pivot: V3,
    pub limit: Option<Limit>,
    /// (leader joint, multiplier, offset)
    pub mimic: Option<(String, f64, f64)>,
}

/// Link tree derived from the joints. Garbage-tolerant: duplicates, cycles and dangling
/// references are recorded, never followed.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Tree {
    /// Joints in parent-before-child order (only those reachable from a root).
    pub order: Vec<usize>,
    /// First joint whose child is this link.
    pub parent_joint: Vec<Option<usize>>,
    /// Links without a parent joint, biggest subtree first.
    pub roots: Vec<usize>,
    /// Links reachable from some root.
    pub reached: Vec<bool>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    Urdf,
    Mjcf,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Model {
    pub name: String,
    pub format: Format,
    pub links: Vec<Link>,
    pub joints: Vec<Joint>,
    pub tree: Tree,
}

impl Model {
    pub fn link_index(&self, n: &str) -> Option<usize> {
        self.links.iter().position(|l| l.name == n)
    }
    /// Joint driving this link (only when the link is reached from a root).
    pub fn parent_joint(&self, l: usize) -> Option<&Joint> {
        self.tree.parent_joint.get(l).copied().flatten().map(|j| &self.joints[j])
    }
    /// True when the link moves relative to its parent (non-fixed parent joint).
    pub fn moving(&self, l: usize) -> bool {
        self.parent_joint(l).is_some_and(|j| j.kind != JKind::Fixed)
    }
    /// Parent link index of a link.
    pub fn parent_link(&self, l: usize) -> Option<usize> {
        self.parent_joint(l).and_then(|j| self.link_index(&j.parent))
    }
    pub fn dof(&self) -> usize {
        self.joints
            .iter()
            .map(|j| match j.kind {
                JKind::Fixed => 0,
                JKind::Floating => 6,
                JKind::Planar | JKind::Ball => 3,
                _ if j.mimic.is_some() => 0,
                _ => 1,
            })
            .sum()
    }

    pub fn build_tree(&mut self) {
        let n = self.links.len();
        let mut parent_joint = vec![None; n];
        let mut children: Vec<Vec<usize>> = vec![vec![]; n];
        for (j, jt) in self.joints.iter().enumerate() {
            let (Some(p), Some(c)) = (self.link_index(&jt.parent), self.link_index(&jt.child)) else { continue };
            if parent_joint[c].is_none() {
                parent_joint[c] = Some(j);
                children[p].push(j);
            }
        }
        let mut reached = vec![false; n];
        let mut roots_sized = vec![];
        let mut order = vec![];
        for r in (0..n).filter(|&l| parent_joint[l].is_none()) {
            let start = order.len();
            let mut queue = vec![r];
            reached[r] = true;
            let mut k = 0;
            while k < queue.len() {
                let l = queue[k];
                k += 1;
                for &j in &children[l] {
                    let c = self.link_index(&self.joints[j].child).unwrap_or(0);
                    if !reached[c] && parent_joint[c] == Some(j) {
                        reached[c] = true;
                        order.push(j);
                        queue.push(c);
                    }
                }
            }
            roots_sized.push((r, order.len() - start));
        }
        // Stable: equal sizes keep document order, so the first root stays first.
        roots_sized.sort_by(|a, b| b.1.cmp(&a.1));
        for l in 0..n {
            if !reached[l] {
                parent_joint[l] = None;
            }
        }
        self.tree = Tree { order, parent_joint, roots: roots_sized.into_iter().map(|r| r.0).collect(), reached };
    }
}

// ---------- attribute helpers ----------

fn err(n: &Node, kind: ErrKind) -> Error {
    Error::new(n.line, n.col, kind)
}

fn nums(n: &Node, k: &str) -> Result<Option<Vec<f64>>, Error> {
    let Some(v) = n.attr(k) else { return Ok(None) };
    let bad = || err(n, ErrKind::Number { attr: k.into(), value: v.chars().take(40).collect() });
    v.split_whitespace().map(|t| t.parse::<f64>().ok().filter(|x| x.is_finite()).ok_or_else(bad)).collect::<Result<Vec<_>, _>>().map(Some)
}

fn vec_n<const N: usize>(n: &Node, k: &str, def: [f64; N]) -> Result<[f64; N], Error> {
    match nums(n, k)? {
        None => Ok(def),
        Some(v) if v.len() == N => Ok(std::array::from_fn(|i| v[i])),
        Some(_) => Err(err(n, ErrKind::Number { attr: k.into(), value: n.attr(k).unwrap_or("").chars().take(40).collect() })),
    }
}

fn num(n: &Node, k: &str, def: f64) -> Result<f64, Error> {
    Ok(vec_n::<1>(n, k, [def])?[0])
}

fn req<'a>(n: &'a Node, k: &str) -> Result<&'a str, Error> {
    n.attr(k).ok_or_else(|| err(n, ErrKind::Missing { tag: n.name.clone(), attr: k.into() }))
}

fn has_xacro(n: &Node) -> bool {
    n.name.starts_with("xacro:")
        || n.attrs.iter().any(|(_, v)| v.contains("\x24{"))
        || n.children.iter().any(has_xacro)
}

/// Parse URDF or MJCF text into a model (tree built).
pub fn load(src: &str) -> Result<Model, Error> {
    let root = xml::parse(src)?;
    if has_xacro(&root) {
        return Err(Error::new(root.line, root.col, ErrKind::Xacro));
    }
    let mut m = match root.name.as_str() {
        "robot" => urdf(&root)?,
        "mujoco" => mjcf(&root)?,
        other => return Err(err(&root, ErrKind::UnknownRoot(other.into()))),
    };
    m.build_tree();
    Ok(m)
}

// ---------- URDF ----------

fn urdf_origin(parent: &Node) -> Result<Tf, Error> {
    match parent.child("origin") {
        None => Ok(Tf::default()),
        Some(o) => Ok(Tf::new(kin::rpy(vec_n(o, "rpy", [0.; 3])?), vec_n(o, "xyz", [0.; 3])?)),
    }
}

fn rgba_of(mat: Option<&Node>, named: &[(String, [f64; 4])]) -> Result<[f64; 4], Error> {
    let def = [0.7, 0.72, 0.76, 1.];
    let Some(mat) = mat else { return Ok(def) };
    if let Some(c) = mat.child("color") {
        return vec_n(c, "rgba", def);
    }
    Ok(mat.attr("name").and_then(|nm| named.iter().find(|(k, _)| k == nm)).map_or(def, |(_, c)| *c))
}

fn urdf_geoms(link: &Node, tag: &str, named: &[(String, [f64; 4])]) -> Result<Vec<Geom>, Error> {
    let mut out = vec![];
    for v in link.all(tag) {
        let Some(g) = v.child("geometry") else { continue };
        let Some(s) = g.children.first() else { continue };
        let shape = match s.name.as_str() {
            "box" => Shape::Box(vec_n(s, "size", [0.; 3])?),
            "cylinder" => Shape::Cylinder { r: num(s, "radius", 0.)?, len: num(s, "length", 0.)? },
            "sphere" => Shape::Sphere(num(s, "radius", 0.)?),
            "capsule" => Shape::Capsule { r: num(s, "radius", 0.)?, len: num(s, "length", 0.)? },
            "mesh" => Shape::Mesh(s.attr("filename").unwrap_or("?").into()),
            _ => continue,
        };
        out.push(Geom { origin: urdf_origin(v)?, shape, rgba: rgba_of(v.child("material"), named)? });
    }
    Ok(out)
}

fn urdf(root: &Node) -> Result<Model, Error> {
    let mut named = vec![];
    for mat in root.all("material") {
        if let (Some(nm), Some(c)) = (mat.attr("name"), mat.child("color")) {
            named.push((nm.to_string(), vec_n(c, "rgba", [0.7, 0.7, 0.7, 1.])?));
        }
    }
    let mut links = vec![];
    for l in root.all("link") {
        let inertial = match l.child("inertial") {
            None => None,
            Some(i) => {
                let mass = i.child("mass").map_or(Ok(0.), |m| num(m, "value", 0.))?;
                let t = match i.child("inertia") {
                    None => [[0.; 3]; 3],
                    Some(t) => {
                        let g = |k| num(t, k, 0.);
                        let (xx, xy, xz, yy, yz, zz) = (g("ixx")?, g("ixy")?, g("ixz")?, g("iyy")?, g("iyz")?, g("izz")?);
                        [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]
                    }
                };
                Some(Inertial { origin: urdf_origin(i)?, mass, inertia: t })
            }
        };
        links.push(Link {
            name: req(l, "name")?.into(),
            inertial,
            visuals: urdf_geoms(l, "visual", &named)?,
            collisions: urdf_geoms(l, "collision", &named)?,
        });
    }
    let mut joints = vec![];
    for j in root.all("joint") {
        let kind = match req(j, "type")? {
            "revolute" => JKind::Revolute,
            "continuous" => JKind::Continuous,
            "prismatic" => JKind::Prismatic,
            "fixed" => JKind::Fixed,
            "floating" => JKind::Floating,
            "planar" => JKind::Planar,
            other => return Err(err(j, ErrKind::Number { attr: "type".into(), value: other.chars().take(40).collect() })),
        };
        let link_of = |t: &str| -> Result<String, Error> {
            let n = j.child(t).ok_or_else(|| err(j, ErrKind::Missing { tag: "joint".into(), attr: t.into() }))?;
            Ok(req(n, "link")?.into())
        };
        let limit = match j.child("limit") {
            None => None,
            Some(l) => Some(Limit { lower: num(l, "lower", 0.)?, upper: num(l, "upper", 0.)?, effort: num(l, "effort", 0.)?, velocity: num(l, "velocity", 0.)? }),
        };
        let mimic = match j.child("mimic") {
            None => None,
            Some(mm) => Some((req(mm, "joint")?.to_string(), num(mm, "multiplier", 1.)?, num(mm, "offset", 0.)?)),
        };
        joints.push(Joint {
            name: req(j, "name")?.into(),
            kind,
            parent: link_of("parent")?,
            child: link_of("child")?,
            origin: urdf_origin(j)?,
            axis: j.child("axis").map_or(Ok([1., 0., 0.]), |a| vec_n(a, "xyz", [1., 0., 0.]))?,
            pivot: [0.; 3],
            limit,
            mimic,
        });
    }
    Ok(Model { name: root.attr("name").unwrap_or("robot").into(), format: Format::Urdf, links, joints, tree: Tree::default() })
}

// ---------- MJCF subset ----------

struct Mj {
    deg: bool,
    m: Model,
}

impl Mj {
    fn ang(&self, a: f64) -> f64 {
        if self.deg { a.to_radians() } else { a }
    }
    fn frame(&self, n: &Node) -> Result<Tf, Error> {
        let t = vec_n(n, "pos", [0.; 3])?;
        let r = if n.attr("quat").is_some() {
            kin::quat(vec_n(n, "quat", [1., 0., 0., 0.])?)
        } else if n.attr("euler").is_some() {
            kin::euler_xyz(vec_n(n, "euler", [0.; 3])?.map(|a| self.ang(a)))
        } else {
            I3
        };
        Ok(Tf::new(r, t))
    }
    fn geom(&self, g: &Node) -> Result<Option<(Geom, f64)>, Error> {
        let size = nums(g, "size")?.unwrap_or_default();
        let s = |i: usize| size.get(i).copied().unwrap_or(if i == 0 { 0.05 } else { size.first().copied().unwrap_or(0.05) });
        let ty = g.attr("type").unwrap_or("sphere");
        let mut origin = self.frame(g)?;
        let mut shape = match ty {
            "box" | "ellipsoid" => Shape::Box([s(0) * 2., s(1) * 2., s(2) * 2.]),
            "sphere" => Shape::Sphere(s(0)),
            "capsule" => Shape::Capsule { r: s(0), len: s(1) * 2. },
            "cylinder" => Shape::Cylinder { r: s(0), len: s(1) * 2. },
            "mesh" => Shape::Mesh(g.attr("mesh").unwrap_or("?").into()),
            _ => return Ok(None), // plane, hfield, sdf: scenery, not robot parts
        };
        if let Some(ft) = nums(g, "fromto")? {
            if ft.len() == 6 {
                let (a, b) = ([ft[0], ft[1], ft[2]], [ft[3], ft[4], ft[5]]);
                let d = sub(b, a);
                origin = Tf::new(kin::z_to(d), scale(kin::add(a, b), 0.5));
                let r = s(0);
                shape = match ty {
                    "box" | "ellipsoid" => Shape::Box([r * 2., r * 2., len(d)]),
                    "cylinder" => Shape::Cylinder { r, len: len(d) },
                    _ => Shape::Capsule { r, len: len(d) },
                };
            }
        }
        let rgba = vec_n(g, "rgba", [0.6, 0.65, 0.72, 1.])?;
        let mass = match g.attr("mass") {
            Some(_) => num(g, "mass", 0.)?,
            None => num(g, "density", 1000.)? * shape.volume(),
        };
        Ok(Some((Geom { origin, shape, rgba }, mass)))
    }
    fn body(&mut self, b: &Node, parent: &str, idx: &mut usize) -> Result<(), Error> {
        *idx += 1;
        let name = b.attr("name").map_or_else(|| format!("body{idx}"), String::from);
        let mut link = Link { name: name.clone(), ..Link::default() };
        let mut inferred: Vec<(Geom, f64)> = vec![];
        for g in b.all("geom") {
            if let Some(gm) = self.geom(g)? {
                link.visuals.push(gm.0.clone());
                link.collisions.push(gm.0.clone());
                inferred.push(gm);
            }
        }
        link.inertial = match b.child("inertial") {
            Some(i) => {
                let fr = self.frame(i)?;
                let t = if let Some(f) = nums(i, "fullinertia")? {
                    let f: [f64; 6] = std::array::from_fn(|k| f.get(k).copied().unwrap_or(0.));
                    [[f[0], f[3], f[4]], [f[3], f[1], f[5]], [f[4], f[5], f[2]]]
                } else {
                    let d = vec_n(i, "diaginertia", [0.; 3])?;
                    [[d[0], 0., 0.], [0., d[1], 0.], [0., 0., d[2]]]
                };
                Some(Inertial { origin: fr, mass: num(i, "mass", 0.)?, inertia: t })
            }
            None => infer_inertial(&inferred),
        };
        self.m.links.push(link);
        let joints: Vec<&Node> = b.all("joint").chain(b.all("freejoint")).collect();
        let origin = self.frame(b)?;
        let mut jt = Joint {
            name: format!("{name}_weld"),
            kind: JKind::Fixed,
            parent: parent.into(),
            child: name.clone(),
            origin,
            axis: [0., 0., 1.],
            pivot: [0.; 3],
            limit: None,
            mimic: None,
        };
        // ponytail: one joint per body; extra MJCF joints in the same body are ignored (README says so).
        if let Some(j) = joints.first() {
            jt.name = j.attr("name").map_or_else(|| format!("{name}_joint"), String::from);
            jt.axis = vec_n(j, "axis", [0., 0., 1.])?;
            jt.pivot = vec_n(j, "pos", [0.; 3])?;
            let ty = if j.name == "freejoint" { "free" } else { j.attr("type").unwrap_or("hinge") };
            let range = nums(j, "range")?.filter(|r| r.len() == 2);
            let limited = match j.attr("limited") {
                Some("true") => true,
                Some("false") => false,
                _ => range.is_some(),
            };
            let lim = |a: f64, b: f64| Some(Limit { lower: a, upper: b, effort: f64::INFINITY, velocity: f64::INFINITY });
            let r = range.unwrap_or(vec![0., 0.]);
            (jt.kind, jt.limit) = match ty {
                "hinge" if limited => (JKind::Revolute, lim(self.ang(r[0]), self.ang(r[1]))),
                "hinge" => (JKind::Continuous, None),
                "slide" => (JKind::Prismatic, if limited { lim(r[0], r[1]) } else { None }),
                "ball" => (JKind::Ball, None),
                _ => (JKind::Floating, None),
            };
        }
        self.m.joints.push(jt);
        for c in b.all("body") {
            self.body(c, &name, idx)?;
        }
        Ok(())
    }
}

/// MuJoCo-style inertia from geoms when a body has no inertial: each primitive as a solid
/// box of its bounding size, combined about the common COM (parallel axis theorem).
fn infer_inertial(gs: &[(Geom, f64)]) -> Option<Inertial> {
    let mass: f64 = gs.iter().map(|g| g.1).sum();
    if gs.is_empty() || mass <= 0. {
        return None;
    }
    let com = scale(gs.iter().fold([0.; 3], |a, (g, m)| kin::add(a, scale(g.origin.t, *m))), 1. / mass);
    let mut t = [[0.; 3]; 3];
    for (g, m) in gs {
        let h = g.shape.half();
        let d = |a: f64, b: f64| m * 4. * (a * a + b * b) / 12.;
        let own = [[d(h[1], h[2]), 0., 0.], [0., d(h[0], h[2]), 0.], [0., 0., d(h[0], h[1])]];
        let r = &g.origin.r;
        let rt: M3 = std::array::from_fn(|i| std::array::from_fn(|j| r[j][i]));
        let w = kin::mat_mul(r, &kin::mat_mul(&own, &rt));
        let o = sub(g.origin.t, com);
        let oo = kin::dot(o, o);
        for i in 0..3 {
            for j in 0..3 {
                t[i][j] += w[i][j] + m * (if i == j { oo } else { 0. } - o[i] * o[j]);
            }
        }
    }
    Some(Inertial { origin: Tf::new(I3, com), mass, inertia: t })
}

fn mjcf(root: &Node) -> Result<Model, Error> {
    let deg = root.child("compiler").and_then(|c| c.attr("angle")) != Some("radian");
    let mut mj = Mj { deg, m: Model { name: root.attr("model").unwrap_or("mujoco").into(), format: Format::Mjcf, links: vec![], joints: vec![], tree: Tree::default() } };
    let mut world = Link { name: "world".into(), ..Link::default() };
    let wb = root.child("worldbody");
    for g in wb.iter().flat_map(|w| w.all("geom")) {
        if let Some((gm, _)) = mj.geom(g)? {
            world.visuals.push(gm.clone());
            world.collisions.push(gm);
        }
    }
    mj.m.links.push(world);
    let mut idx = 0;
    for b in wb.iter().flat_map(|w| w.all("body")) {
        mj.body(b, "world", &mut idx)?;
    }
    Ok(mj.m)
}
