//! Synthetic sample robots generated as URDF text (no binary assets): a 7-DoF arm with a
//! 2-finger gripper on a torso stub. The faulty variant carries four injected faults.
use std::fmt::Write;

enum G {
    B(f64, f64, f64),
    C(f64, f64),
    S(f64),
}

fn geom(g: &G) -> String {
    match *g {
        G::B(x, y, z) => format!("<box size=\"{x} {y} {z}\"/>"),
        G::C(r, l) => format!("<cylinder radius=\"{r}\" length=\"{l}\"/>"),
        G::S(r) => format!("<sphere radius=\"{r}\"/>"),
    }
}

/// Diagonal inertia of the solid shape (cylinder along z).
fn inertia(g: &G, m: f64) -> [f64; 3] {
    match *g {
        G::B(x, y, z) => [m * (y * y + z * z) / 12., m * (x * x + z * z) / 12., m * (x * x + y * y) / 12.],
        G::C(r, l) => {
            let a = m * (3. * r * r + l * l) / 12.;
            [a, a, m * r * r / 2.]
        }
        G::S(r) => [0.4 * m * r * r; 3],
    }
}

struct L<'a> {
    name: &'a str,
    g: G,
    /// Geometry / COM offset along z.
    z: f64,
    mass: f64,
    mat: &'a str,
}

fn link(s: &mut String, l: &L, inertia_override: Option<[f64; 3]>, coll_shift: [f64; 3]) {
    let i = inertia_override.unwrap_or_else(|| inertia(&l.g, l.mass));
    let g = geom(&l.g);
    let z = l.z;
    let [cx, cy, cz] = coll_shift;
    let _ = write!(
        s,
        "  <link name=\"{n}\">\n    <inertial><origin xyz=\"0 0 {z}\"/><mass value=\"{m}\"/><inertia ixx=\"{a:.3e}\" ixy=\"0\" ixz=\"0\" iyy=\"{b:.3e}\" iyz=\"0\" izz=\"{c:.3e}\"/></inertial>\n    <visual><origin xyz=\"0 0 {z}\"/><geometry>{g}</geometry><material name=\"{mat}\"/></visual>\n    <collision><origin xyz=\"{cx} {cy} {cz2}\"/><geometry>{g}</geometry></collision>\n  </link>\n",
        n = l.name,
        m = l.mass,
        a = i[0],
        b = i[1],
        c = i[2],
        mat = l.mat,
        cz2 = z + cz
    );
}

fn joint(s: &mut String, name: &str, ty: &str, p: &str, c: &str, xyz: [f64; 3], axis: [f64; 3], lim: Option<(f64, f64)>, extra: &str) {
    let _ = write!(s, "  <joint name=\"{name}\" type=\"{ty}\">\n    <parent link=\"{p}\"/><child link=\"{c}\"/>\n    <origin xyz=\"{} {} {}\" rpy=\"0 0 0\"/>\n", xyz[0], xyz[1], xyz[2]);
    if ty != "fixed" {
        let _ = writeln!(s, "    <axis xyz=\"{} {} {}\"/>", axis[0], axis[1], axis[2]);
    }
    if let Some((lo, hi)) = lim {
        let _ = writeln!(s, "    <limit lower=\"{lo}\" upper=\"{hi}\" effort=\"40\" velocity=\"2\"/>");
    }
    s.push_str(extra);
    s.push_str("  </joint>\n");
}

/// URDF text of the sample arm; faulty = true injects the four documented faults.
pub fn arm(faulty: bool) -> String {
    let mut s = String::from("<?xml version=\"1.0\"?>\n<!-- urdf-check synthetic sample: 7-DoF arm + gripper on a torso stub -->\n");
    let _ = writeln!(s, "<robot name=\"{}\">", if faulty { "sample_arm_faulty" } else { "sample_arm_clean" });
    for (n, c) in [("shell", "0.85 0.87 0.9 1"), ("joint", "0.25 0.5 0.95 1"), ("dark", "0.2 0.22 0.26 1"), ("accent", "1 0.6 0.15 1")] {
        let _ = writeln!(s, "  <material name=\"{n}\"><color rgba=\"{c}\"/></material>");
    }
    // Torso: box body on a pedestal (two shapes in one link).
    let _ = write!(s, concat!(
        "  <link name=\"torso\">\n",
        "    <inertial><origin xyz=\"0 0 0.75\"/><mass value=\"9\"/><inertia ixx=\"0.9\" ixy=\"0\" ixz=\"0\" iyy=\"0.9\" iyz=\"0\" izz=\"0.12\"/></inertial>\n",
        "    <visual><origin xyz=\"0 0 0.9\"/><geometry><box size=\"0.2 0.3 0.6\"/></geometry><material name=\"shell\"/></visual>\n",
        "    <visual><origin xyz=\"0 0 0.3\"/><geometry><cylinder radius=\"0.08\" length=\"0.6\"/></geometry><material name=\"dark\"/></visual>\n",
        "    <collision><origin xyz=\"0 0 0.9\"/><geometry><box size=\"0.2 0.3 0.6\"/></geometry></collision>\n",
        "    <collision><origin xyz=\"0 0 0.3\"/><geometry><cylinder radius=\"0.08\" length=\"0.6\"/></geometry></collision>\n",
        "  </link>\n"));
    let links = [
        L { name: "shoulder_link", g: G::S(0.05), z: 0., mass: 0.8, mat: "joint" },
        L { name: "shoulder_roll_link", g: G::C(0.045, 0.08), z: -0.04, mass: 0.5, mat: "shell" },
        L { name: "upper_arm", g: G::C(0.045, 0.22), z: -0.13, mass: 1.5, mat: "shell" },
        L { name: "elbow_link", g: G::B(0.08, 0.1, 0.08), z: 0., mass: 0.6, mat: "joint" },
        L { name: "forearm", g: G::C(0.04, 0.22), z: -0.11, mass: 1.0, mat: "shell" },
        L { name: "wrist_yaw_link", g: G::C(0.035, 0.04), z: -0.02, mass: 0.3, mat: "joint" },
        L { name: "wrist_pitch_link", g: G::S(0.03), z: 0., mass: 0.25, mat: "joint" },
        L { name: "wrist_roll_link", g: G::B(0.08, 0.04, 0.06), z: -0.04, mass: 0.4, mat: "dark" },
        L { name: "gripper_finger_l", g: G::B(0.01, 0.02, 0.04), z: -0.02, mass: if faulty { 0.00001 } else { 0.05 }, mat: "accent" },
        L { name: "gripper_finger_r", g: G::B(0.01, 0.02, 0.04), z: -0.02, mass: 0.05, mat: "accent" },
    ];
    for l in &links {
        // Elbow: Izz larger than Ixx + Iyy (impossible body). Forearm: collision shifted into the torso.
        let over = (faulty && l.name == "elbow_link").then_some([8.2e-4, 6.4e-4, 3.0e-3]);
        let shift = if faulty && l.name == "forearm" { [0., -0.07, 0.] } else { [0.; 3] };
        link(&mut s, l, over, shift);
    }
    let y = [0., 1., 0.];
    let x = [1., 0., 0.];
    let z = [0., 0., 1.];
    joint(&mut s, "shoulder_pitch", "revolute", "torso", "shoulder_link", [0., 0.22, 1.15], y, Some((-2.5, 2.5)), "");
    joint(&mut s, "shoulder_roll", "revolute", "shoulder_link", "shoulder_roll_link", [0.; 3], x, Some((-0.3, 2.0)), "");
    joint(&mut s, "shoulder_yaw", "revolute", "shoulder_roll_link", "upper_arm", [0., 0., -0.08], z, Some((-2.6, 2.6)), "");
    joint(&mut s, "elbow", "revolute", "upper_arm", "elbow_link", [0., 0., -0.26], y, Some((-2.3, 0.)), "");
    joint(&mut s, "forearm_mount", "fixed", "elbow_link", "forearm", [0., 0., -0.05], z, None, "");
    joint(&mut s, "wrist_yaw", "revolute", "forearm", "wrist_yaw_link", [0., 0., -0.24], z, Some((-2.8, 2.8)), "");
    joint(&mut s, "wrist_pitch", "revolute", "wrist_yaw_link", "wrist_pitch_link", [0., 0., -0.04], y, Some((-1.5, 1.5)), "");
    let wr = if faulty { (1.2, -1.2) } else { (-2.8, 2.8) };
    joint(&mut s, "wrist_roll", "revolute", "wrist_pitch_link", "wrist_roll_link", [0., 0., -0.03], z, Some(wr), "");
    let lim = Some((0., 0.02));
    joint(&mut s, "finger_l", "prismatic", "wrist_roll_link", "gripper_finger_l", [0.02, 0., -0.07], x, lim, "");
    joint(&mut s, "finger_r", "prismatic", "wrist_roll_link", "gripper_finger_r", [-0.02, 0., -0.07], [-1., 0., 0.], lim, "    <mimic joint=\"finger_l\" multiplier=\"1\" offset=\"0\"/>\n");
    s.push_str("</robot>\n");
    s
}
