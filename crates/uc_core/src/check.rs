//! Rule-based checks with documented thresholds, OBB overlap tests, mass totals, text output.
use crate::kin::{self, add, cross, dot, len, mat_vec, scale, sub, Tf, M3, V3};
use crate::model::{Format, Geom, JKind, Model, Shape};
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Sev {
    Ok,
    Info,
    Warn,
    Bad,
}

impl Sev {
    pub fn label(self, en: bool) -> &'static str {
        match (self, en) {
            (Sev::Ok | Sev::Info, false) => "정상",
            (Sev::Warn, false) => "주의",
            (Sev::Bad, false) => "문제",
            (Sev::Ok | Sev::Info, true) => "OK",
            (Sev::Warn, true) => "Warning",
            (Sev::Bad, true) => "Problem",
        }
    }
    /// Whole-model headline.
    pub fn headline(self, en: bool) -> &'static str {
        match (self, en) {
            (Sev::Ok | Sev::Info, false) => "전부 정상",
            (Sev::Warn, false) => "주의 필요",
            (Sev::Bad, false) => "문제 있음",
            (Sev::Ok | Sev::Info, true) => "All OK",
            (Sev::Warn, true) => "Needs attention",
            (Sev::Bad, true) => "Problems found",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Code {
    Empty,
    DupLink,
    DupJoint,
    MissingLink,
    TwoParents,
    Cycle,
    Disconnected,
    Mesh,
    NoLimit,
    LimitOrder,
    WideRange,
    EffortVel,
    AxisZero,
    AxisNorm,
    MassNonPos,
    NotPd,
    Triangle,
    TinyMass,
    TinyInertia,
    NoInertial,
    Implausible,
    ComOutside,
    TotalMass,
    Overlap,
    NoCollision,
    LongJoint,
    BigModel,
}

impl Code {
    pub fn sev(self) -> Sev {
        use Code::*;
        match self {
            Mesh => Sev::Info,
            WideRange | AxisNorm | TinyMass | TinyInertia | NoInertial | Implausible | ComOutside | TotalMass | Overlap | NoCollision | LongJoint
            | BigModel => Sev::Warn,
            _ => Sev::Bad,
        }
    }
    /// (reason KO, reason EN, fix KO, fix EN)
    fn text(self) -> [&'static str; 4] {
        use Code::*;
        match self {
            Empty => ["링크가 하나도 없어요", "the robot has no links", "<link> 를 하나 이상 넣으세요", "add at least one <link>"],
            DupLink => ["같은 이름의 링크가 또 있어요", "duplicate link name", "링크 이름을 하나씩만 쓰세요", "give every link a unique name"],
            DupJoint => ["같은 이름의 관절이 또 있어요", "duplicate joint name", "관절 이름을 하나씩만 쓰세요", "give every joint a unique name"],
            MissingLink => ["없는 링크를 가리켜요", "refers to a link that does not exist", "parent/child 링크 이름 철자를 확인하세요", "fix the parent/child link name"],
            TwoParents => ["부모가 둘이에요", "has two parent joints", "관절 하나만 이 링크를 child로 두세요", "keep exactly one joint with this link as child"],
            Cycle => ["관절이 고리를 만들어요", "is part of a joint cycle", "트리 구조가 되도록 관절 하나를 끊으세요", "break the loop so the links form a tree"],
            Disconnected => ["나머지 로봇과 연결돼 있지 않아요", "is not connected to the rest of the robot", "관절로 본체에 붙이거나 지우세요", "attach it with a joint or remove it"],
            Mesh => ["메시 파일은 브라우저에서 읽지 않아요", "mesh files are not read in the browser", "작은 상자로 대신 보여줘요. 충돌 점검에서는 빠져요", "shown as a small proxy box and left out of overlap tests"],
            NoLimit => ["<limit> 가 없어요", "has no <limit>", "<limit lower upper effort velocity> 를 넣으세요", "add <limit lower upper effort velocity>"],
            LimitOrder => ["하한이 상한보다 크거나 같아요", "lower limit is not below upper limit", "lower 와 upper 값을 바꾸세요", "swap lower and upper"],
            WideRange => ["회전 범위가 한 바퀴(2π)를 넘어요", "range exceeds one full turn (2π)", "계속 도는 관절이면 continuous 로 바꾸세요", "use type continuous if it spins freely"],
            EffortVel => ["effort 또는 velocity 가 0 이하예요", "effort or velocity is not positive", "모터 사양의 양수 값을 넣으세요", "set positive values from the actuator spec"],
            AxisZero => ["회전축이 0 벡터예요", "axis is the zero vector", "예: <axis xyz=\"0 0 1\"/>", "e.g. <axis xyz=\"0 0 1\"/>"],
            AxisNorm => ["축 길이가 1이 아니에요 (자동 정규화)", "axis is not unit length (auto-normalised)", "길이 1인 축으로 쓰세요", "write a unit-length axis"],
            MassNonPos => ["질량이 0 이하예요", "mass is not positive", "실제 질량(kg)을 넣으세요", "set the real mass in kg"],
            NotPd => ["관성 행렬이 양의 정부호가 아니에요", "inertia matrix is not positive definite", "CAD에서 관성을 다시 뽑거나 상자 근사를 쓰세요", "re-export inertia from CAD or use a box approximation"],
            Triangle => ["관성 삼각부등식을 어겨요 (Ixx+Iyy<Izz 등)", "inertia violates the triangle inequality", "물리적으로 가능한 값으로 고치세요 (상자 근사 권장)", "use physically possible values (box approximation)"],
            TinyMass => ["질량이 너무 작아요 (< 0.0001 kg)", "mass is tiny (< 0.0001 kg)", "시뮬레이터가 불안정해져요. 최소 수 g 으로 올리세요", "simulators go unstable; use at least a few grams"],
            TinyInertia => ["관성이 너무 작아요 (< 1e-9)", "inertia is tiny (< 1e-9)", "형상에 맞는 관성으로 키우세요", "use inertia matching the shape"],
            NoInertial => ["움직이는 링크에 <inertial> 이 없어요", "moving link has no <inertial>", "질량과 관성을 넣으세요", "add mass and inertia"],
            Implausible => ["관성이 형상과 안 맞아요. 단위 실수 의심: g·mm 대신 kg·m?", "inertia does not fit the shape; unit mix-up (g·mm vs kg·m)?", "kg·m² 단위인지 확인하세요", "check the values are in kg·m²"],
            ComOutside => ["무게중심이 형상 밖에 있어요", "centre of mass lies outside the geometry", "<inertial><origin> 을 확인하세요", "check <inertial><origin>"],
            TotalMass => ["전체 질량이 이상해요 (0.1 kg 미만 또는 500 kg 초과)", "total mass looks wrong (< 0.1 kg or > 500 kg)", "질량 단위(kg)를 확인하세요", "check masses are in kg"],
            Overlap => ["충돌 형상이 겹쳐요", "collision shapes overlap", "충돌 형상 위치/크기를 줄이거나 옮기세요", "shrink or move the collision geometry"],
            NoCollision => ["움직이는 링크에 충돌 형상이 없어요", "moving link has no collision geometry", "<collision> 을 넣으세요", "add a <collision>"],
            LongJoint => ["링크 사이 거리가 5 m 를 넘어요", "link-to-link distance exceeds 5 m", "mm 를 m 로 잘못 쓴 건 아닌지 확인하세요", "check for millimetres written as metres"],
            BigModel => ["로봇 전체 크기가 10 m 를 넘어요", "whole model is larger than 10 m", "mm 를 m 로 잘못 쓴 건 아닌지 확인하세요", "check for millimetres written as metres"],
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Finding {
    pub code: Code,
    pub link: Option<usize>,
    pub link2: Option<usize>,
    pub joint: Option<usize>,
    /// Name shown in front of the reason.
    pub subject: String,
    /// Numbers backing the finding (language neutral).
    pub val: String,
}

impl Finding {
    pub fn sev(&self) -> Sev {
        self.code.sev()
    }
    pub fn reason(&self, en: bool) -> String {
        let t = self.code.text()[en as usize];
        if self.val.is_empty() { format!("{}: {t}", self.subject) } else { format!("{}: {t} ({})", self.subject, self.val) }
    }
    pub fn fix(&self, en: bool) -> &'static str {
        self.code.text()[2 + en as usize]
    }
}

// ---------- oriented boxes ----------

/// World-space oriented box; sphere radius set when the shape is an exact sphere.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Obb {
    pub c: V3,
    /// Columns are the box axes.
    pub r: M3,
    pub h: V3,
    pub sphere: Option<f64>,
}

pub fn geom_obb(link: &Tf, g: &Geom) -> Obb {
    let t = link.mul(&g.origin);
    Obb { c: t.t, r: t.r, h: g.shape.half(), sphere: if let Shape::Sphere(r) = g.shape { Some(r) } else { None } }
}

impl Obb {
    pub fn corners(&self) -> [V3; 8] {
        std::array::from_fn(|i| {
            let s = |k: usize| if i >> k & 1 == 1 { self.h[k] } else { -self.h[k] };
            add(self.c, mat_vec(&self.r, [s(0), s(1), s(2)]))
        })
    }
    fn closest(&self, p: V3) -> V3 {
        let d = sub(p, self.c);
        (0..3).fold(self.c, |q, k| {
            let a = kin::col(&self.r, k);
            add(q, scale(a, dot(d, a).clamp(-self.h[k], self.h[k])))
        })
    }
}

/// Overlap test: exact for sphere pairs and sphere–box, SAT (15 axes) for box–box.
/// Touching (within 1e-6 m) does not count.
pub fn overlap(a: &Obb, b: &Obb) -> bool {
    const EPS: f64 = 1e-6;
    match (a.sphere, b.sphere) {
        (Some(ra), Some(rb)) => len(sub(a.c, b.c)) < ra + rb - EPS,
        (Some(r), None) => len(sub(b.closest(a.c), a.c)) < r - EPS,
        (None, Some(r)) => len(sub(a.closest(b.c), b.c)) < r - EPS,
        (None, None) => {
            let ax: Vec<V3> = (0..3).map(|k| kin::col(&a.r, k)).chain((0..3).map(|k| kin::col(&b.r, k))).collect();
            let mut axes = ax.clone();
            for i in 0..3 {
                for j in 3..6 {
                    let c = cross(ax[i], ax[j]);
                    if len(c) > 1e-9 {
                        axes.push(scale(c, 1. / len(c)));
                    }
                }
            }
            let d = sub(b.c, a.c);
            let proj = |o: &Obb, n: V3| (0..3).map(|k| o.h[k] * dot(kin::col(&o.r, k), n).abs()).sum::<f64>();
            axes.iter().all(|&n| dot(d, n).abs() < proj(a, n) + proj(b, n) - EPS)
        }
    }
}

/// Distance along the ray (origin o, unit dir d) to the box, if hit.
pub fn ray_obb(o: V3, d: V3, b: &Obb) -> Option<f64> {
    let (mut t0, mut t1) = (0f64, f64::INFINITY);
    for k in 0..3 {
        let a = kin::col(&b.r, k);
        let (e, f) = (dot(a, sub(b.c, o)), dot(a, d));
        if f.abs() < 1e-12 {
            if e.abs() > b.h[k] {
                return None;
            }
            continue;
        }
        let (mut lo, mut hi) = ((e - b.h[k]) / f, (e + b.h[k]) / f);
        if lo > hi {
            std::mem::swap(&mut lo, &mut hi);
        }
        t0 = t0.max(lo);
        t1 = t1.min(hi);
        if t0 > t1 {
            return None;
        }
    }
    Some(t0)
}

/// Pairs of links (not parent/child) whose collision shapes overlap at pose q. Meshes skipped.
pub fn overlaps(m: &Model, q: &[f64]) -> Vec<(usize, usize)> {
    let tf = kin::fk(m, q);
    let boxes: Vec<Vec<Obb>> = m
        .links
        .iter()
        .enumerate()
        .map(|(i, l)| l.collisions.iter().filter(|g| !matches!(g.shape, Shape::Mesh(_))).map(|g| geom_obb(&tf[i], g)).collect())
        .collect();
    let mut out = vec![];
    for i in 0..m.links.len() {
        for j in i + 1..m.links.len() {
            if m.parent_link(i) == Some(j) || m.parent_link(j) == Some(i) || !m.tree.reached[i] || !m.tree.reached[j] {
                continue;
            }
            if boxes[i].iter().any(|a| boxes[j].iter().any(|b| overlap(a, b))) {
                out.push((i, j));
            }
        }
    }
    out
}

// ---------- inertia helpers ----------

/// Principal moments (ascending) and axes (columns, right-handed).
pub fn principal(t: &M3) -> (V3, M3) {
    let e = kin::eig_sym(t);
    let vec_for = |l: f64| {
        let rows: [V3; 3] = std::array::from_fn(|i| std::array::from_fn(|j| t[i][j] - if i == j { l } else { 0. }));
        let c = [cross(rows[0], rows[1]), cross(rows[0], rows[2]), cross(rows[1], rows[2])];
        let best = c.into_iter().max_by(|a, b| len(*a).total_cmp(&len(*b))).unwrap_or([0.; 3]);
        let scale_ref = t.iter().flatten().fold(0f64, |a, v| a.max(v.abs())).max(1e-300);
        (len(best) > 1e-9 * scale_ref * scale_ref).then(|| scale(best, 1. / len(best)))
    };
    let x = vec_for(e[0]).unwrap_or([1., 0., 0.]);
    let mut z = vec_for(e[2]).unwrap_or([0., 0., 1.]);
    z = sub(z, scale(x, dot(x, z)));
    if len(z) < 1e-6 {
        z = kin::z_to(x).map(|r| r[1]);
        z = sub(z, scale(x, dot(x, z)));
    }
    let z = scale(z, 1. / len(z));
    let y = cross(z, x);
    (e, [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]])
}

/// Edge lengths of the uniform box with the same mass and principal moments.
pub fn equiv_box(e: V3, mass: f64) -> V3 {
    let s = |a: f64, b: f64, c: f64| (6. * (b + c - a) / mass.max(1e-12)).max(0.).sqrt();
    [s(e[0], e[1], e[2]), s(e[1], e[0], e[2]), s(e[2], e[0], e[1])]
}

/// Bounding box (min, max) of a link's collision (else visual) primitives in the link frame.
pub fn link_aabb(m: &Model, l: usize) -> Option<(V3, V3)> {
    let link = &m.links[l];
    let gs = if link.collisions.iter().any(|g| !matches!(g.shape, Shape::Mesh(_))) { &link.collisions } else { &link.visuals };
    let mut bb: Option<(V3, V3)> = None;
    for g in gs.iter().filter(|g| !matches!(g.shape, Shape::Mesh(_))) {
        for p in geom_obb(&Tf::default(), g).corners() {
            bb = Some(match bb {
                None => (p, p),
                Some((lo, hi)) => (std::array::from_fn(|k| lo[k].min(p[k])), std::array::from_fn(|k| hi[k].max(p[k]))),
            });
        }
    }
    bb
}

// ---------- mass totals ----------

#[derive(Clone, Debug, Default, PartialEq)]
pub struct MassInfo {
    pub total: f64,
    /// World COM at the given pose.
    pub com: V3,
    pub link_mass: Vec<f64>,
    /// Mass of each link plus everything below it.
    pub subtree: Vec<f64>,
}

pub fn mass_info(m: &Model, q: &[f64]) -> MassInfo {
    let tf = kin::fk(m, q);
    let link_mass: Vec<f64> = m.links.iter().map(|l| l.inertial.as_ref().map_or(0., |i| i.mass.max(0.))).collect();
    let total: f64 = link_mass.iter().sum();
    let mut com = [0.; 3];
    for (i, l) in m.links.iter().enumerate() {
        if let Some(inr) = &l.inertial {
            com = add(com, scale(tf[i].apply(inr.origin.t), link_mass[i]));
        }
    }
    let com = if total > 0. { scale(com, 1. / total) } else { [0.; 3] };
    let mut subtree = link_mass.clone();
    for &j in m.tree.order.iter().rev() {
        let jt = &m.joints[j];
        if let (Some(p), Some(c)) = (m.link_index(&jt.parent), m.link_index(&jt.child)) {
            subtree[p] += subtree[c];
        }
    }
    MassInfo { total, com, link_mass, subtree }
}

// ---------- checks ----------

pub fn check(m: &Model) -> Vec<Finding> {
    let mut out = vec![];
    let mut add_f = |code, link: Option<usize>, joint: Option<usize>, link2: Option<usize>, val: String| {
        let subject = match (joint, link) {
            (Some(j), _) => m.joints[j].name.clone(),
            (None, Some(l)) => m.links[l].name.clone(),
            _ => m.name.clone(),
        };
        let subject = match link2 {
            Some(b) => format!("{subject} ↔ {}", m.links[b].name),
            None => subject,
        };
        out.push(Finding { code, link, link2, joint, subject, val });
    };
    if m.links.is_empty() {
        add_f(Code::Empty, None, None, None, String::new());
        return out;
    }
    // 1. structure
    for (i, l) in m.links.iter().enumerate() {
        if m.links[..i].iter().any(|o| o.name == l.name) {
            add_f(Code::DupLink, Some(i), None, None, String::new());
        }
        if l.visuals.iter().chain(&l.collisions).any(|g| matches!(g.shape, Shape::Mesh(_))) {
            add_f(Code::Mesh, Some(i), None, None, String::new());
        }
    }
    let mut child_count = vec![0; m.links.len()];
    for (j, jt) in m.joints.iter().enumerate() {
        if m.joints[..j].iter().any(|o| o.name == jt.name) {
            add_f(Code::DupJoint, None, Some(j), None, String::new());
        }
        let (p, c) = (m.link_index(&jt.parent), m.link_index(&jt.child));
        match (p, c) {
            (Some(_), Some(c)) => child_count[c] += 1,
            _ => {
                let miss = if p.is_none() { &jt.parent } else { &jt.child };
                add_f(Code::MissingLink, c.or(p), Some(j), None, miss.clone());
            }
        }
    }
    for (l, &n) in child_count.iter().enumerate() {
        if n > 1 {
            add_f(Code::TwoParents, Some(l), None, None, format!("{n}"));
        }
    }
    for l in 0..m.links.len() {
        if !m.tree.reached[l] {
            add_f(Code::Cycle, Some(l), None, None, String::new());
        }
    }
    for &r in m.tree.roots.iter().skip(1) {
        add_f(Code::Disconnected, Some(r), None, None, String::new());
    }
    // 2. joint limits and axes
    for (j, jt) in m.joints.iter().enumerate() {
        let child = m.link_index(&jt.child);
        if matches!(jt.kind, JKind::Revolute | JKind::Prismatic) {
            match jt.limit {
                None if m.format == Format::Urdf => add_f(Code::NoLimit, child, Some(j), None, String::new()),
                None => {}
                Some(l) => {
                    if l.lower >= l.upper {
                        add_f(Code::LimitOrder, child, Some(j), None, format!("{} ≥ {}", fmt(l.lower), fmt(l.upper)));
                    } else if jt.kind == JKind::Revolute && l.upper - l.lower > TAU + 1e-9 {
                        add_f(Code::WideRange, child, Some(j), None, format!("{} rad", fmt(l.upper - l.lower)));
                    }
                }
            }
        }
        if m.format == Format::Urdf && jt.kind != JKind::Fixed {
            if let Some(l) = jt.limit.filter(|l| l.effort <= 0. || l.velocity <= 0.) {
                add_f(Code::EffortVel, child, Some(j), None, format!("effort {}, velocity {}", fmt(l.effort), fmt(l.velocity)));
            }
        }
        if matches!(jt.kind, JKind::Revolute | JKind::Continuous | JKind::Prismatic | JKind::Planar) {
            let n = len(jt.axis);
            if n < 1e-12 {
                add_f(Code::AxisZero, child, Some(j), None, String::new());
            } else if (n - 1.).abs() > 1e-6 {
                add_f(Code::AxisNorm, child, Some(j), None, format!("|axis| = {}", fmt(n)));
            }
        }
        if len(jt.origin.t) > 5. {
            add_f(Code::LongJoint, child, Some(j), None, format!("{} m", fmt(len(jt.origin.t))));
        }
    }
    // 3. inertia per link
    for (l, link) in m.links.iter().enumerate() {
        let moving = m.moving(l);
        let Some(inr) = &link.inertial else {
            if moving {
                add_f(Code::NoInertial, Some(l), None, None, String::new());
            }
            continue;
        };
        if inr.mass <= 0. {
            add_f(Code::MassNonPos, Some(l), None, None, format!("{} kg", fmt(inr.mass)));
            continue;
        }
        let t = &inr.inertia;
        let e = kin::eig_sym(t);
        let tr = t[0][0] + t[1][1] + t[2][2];
        if e[0] <= 0. {
            add_f(Code::NotPd, Some(l), None, None, format!("λmin {}", fmt(e[0])));
            continue;
        }
        if e[0] + e[1] < e[2] - 1e-9 * tr {
            add_f(Code::Triangle, Some(l), None, None, format!("{} + {} < {}", fmt(e[0]), fmt(e[1]), fmt(e[2])));
            continue;
        }
        if moving && inr.mass < 1e-4 {
            add_f(Code::TinyMass, Some(l), None, None, format!("{} kg", fmt(inr.mass)));
            continue;
        }
        if moving && e[0] < 1e-9 {
            add_f(Code::TinyInertia, Some(l), None, None, format!("{}", fmt(e[0])));
            continue;
        }
        if let Some((lo, hi)) = link_aabb(m, l) {
            let s = sub(hi, lo);
            let box_tr = inr.mass * dot(s, s) / 6.;
            if box_tr > 0. {
                let ratio = tr / box_tr;
                if !(0.1..=10.).contains(&ratio) {
                    add_f(Code::Implausible, Some(l), None, None, format!("×{}", fmt(ratio)));
                }
            }
            let p = inr.origin.t;
            let ex: V3 = std::array::from_fn(|k| (lo[k] - p[k]).max(p[k] - hi[k]).max(0.));
            if len(ex) > 0.5 * len(s) {
                add_f(Code::ComOutside, Some(l), None, None, format!("{} m", fmt(len(ex))));
            }
        }
    }
    // 4. mass totals
    let mi = mass_info(m, &[]);
    if !(0.1..=500.).contains(&mi.total) {
        add_f(Code::TotalMass, None, None, None, format!("{} kg", fmt(mi.total)));
    }
    // 5. collisions at the zero pose
    for l in 0..m.links.len() {
        if m.moving(l) && m.links[l].collisions.is_empty() {
            add_f(Code::NoCollision, Some(l), None, None, String::new());
        }
    }
    for (a, b) in overlaps(m, &[]) {
        add_f(Code::Overlap, Some(a), None, Some(b), String::new());
    }
    // 6. whole-model size
    let tf = kin::fk(m, &[]);
    let mut pts: Vec<V3> = tf.iter().map(|t| t.t).collect();
    for (i, l) in m.links.iter().enumerate() {
        for g in l.visuals.iter().chain(&l.collisions).filter(|g| !matches!(g.shape, Shape::Mesh(_))) {
            pts.extend(geom_obb(&tf[i], g).corners());
        }
    }
    let ext = (0..3).map(|k| pts.iter().map(|p| p[k]).fold(f64::MIN, f64::max) - pts.iter().map(|p| p[k]).fold(f64::MAX, f64::min)).fold(0., f64::max);
    if ext > 10. {
        add_f(Code::BigModel, None, None, None, format!("{} m", fmt(ext)));
    }
    out.sort_by(|a, b| b.sev().cmp(&a.sev()));
    out
}

/// Short number formatting for messages (4 significant digits).
pub fn fmt(v: f64) -> String {
    if !v.is_finite() {
        return "∞".into();
    }
    if v != 0. && (v.abs() < 1e-3 || v.abs() >= 1e5) {
        return format!("{v:.2e}");
    }
    let s = format!("{v:.4}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".into() } else { s.into() }
}

/// Worst severity and the finding that caused it.
pub fn verdict(f: &[Finding]) -> (Sev, Option<&Finding>) {
    let w = f.iter().filter(|x| x.sev() >= Sev::Warn).min_by_key(|x| std::cmp::Reverse(x.sev()));
    (w.map_or(Sev::Ok, |x| x.sev()), w)
}

/// Severity per link (findings on a joint count for its child link; overlaps for both links).
pub fn link_sev(m: &Model, f: &[Finding]) -> Vec<Sev> {
    let mut s = vec![Sev::Ok; m.links.len()];
    for x in f {
        for l in [x.link, x.link2].into_iter().flatten() {
            s[l] = s[l].max(x.sev());
        }
    }
    s
}

pub fn joint_sev(m: &Model, f: &[Finding]) -> Vec<Sev> {
    let mut s = vec![Sev::Ok; m.joints.len()];
    for x in f {
        if let Some(j) = x.joint {
            s[j] = s[j].max(x.sev());
        }
    }
    s
}

fn csv_cell(s: &str) -> String {
    format!("\"{}\"", s.replace('"', "\"\""))
}

pub fn csv(f: &[Finding], en: bool) -> String {
    let mut s = String::from(if en { "severity,code,subject,reason,fix\n" } else { "심각도,코드,대상,이유,고치는 법\n" });
    for x in f {
        let row = [x.sev().label(en).to_string(), format!("{:?}", x.code), x.subject.clone(), x.reason(en), x.fix(en).to_string()];
        s += &row.iter().map(|c| csv_cell(c)).collect::<Vec<_>>().join(",");
        s.push('\n');
    }
    s
}

pub fn report(m: &Model, f: &[Finding], en: bool) -> String {
    let (v, w) = verdict(f);
    let mi = mass_info(m, &[]);
    let mut s = format!(
        "urdf-check: {} — {}\n{}: {} / {}: {} / DoF: {} / {}: {} kg\n",
        m.name,
        v.headline(en),
        if en { "links" } else { "링크" },
        m.links.len(),
        if en { "joints" } else { "관절" },
        m.joints.len(),
        m.dof(),
        if en { "total mass" } else { "전체 질량" },
        fmt(mi.total)
    );
    if let Some(w) = w {
        s += &format!("{}: {}\n", if en { "worst" } else { "가장 큰 문제" }, w.reason(en));
    }
    for x in f {
        s += &format!("[{}] {}\n    → {}\n", x.sev().label(en), x.reason(en), x.fix(en));
    }
    s += if en { "Rule-based helper; confirm in the real simulator.\n" } else { "규칙 기반 점검 도우미예요. 마지막 확인은 실제 시뮬레이터에서 하세요.\n" };
    s
}

