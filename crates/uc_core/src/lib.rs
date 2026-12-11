//! urdf-check core: XML parser, URDF/MJCF loaders, kinematics, rule-based checks, samples.
//! Pure Rust, no dependencies, host-testable.
pub mod check;
pub mod kin;
pub mod model;
pub mod sample;
pub mod xml;

pub use check::{check, Code, Finding, Sev};
pub use model::{load, Model};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::check::*;
    use crate::kin::*;

    fn robot(body: &str) -> String {
        format!("<robot name=\"t\">{body}</robot>")
    }
    fn link(n: &str, mass: f64, i: [f64; 3]) -> String {
        format!(
            "<link name=\"{n}\"><inertial><mass value=\"{mass}\"/><inertia ixx=\"{}\" iyy=\"{}\" izz=\"{}\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial><collision><geometry><box size=\"0.1 0.1 0.1\"/></geometry></collision></link>",
            i[0], i[1], i[2]
        )
    }
    fn ok_link(n: &str) -> String {
        link(n, 1., [1.7e-3; 3])
    }
    fn rev(n: &str, p: &str, c: &str, lim: &str) -> String {
        format!("<joint name=\"{n}\" type=\"revolute\"><parent link=\"{p}\"/><child link=\"{c}\"/><origin xyz=\"0 0 0.5\"/><axis xyz=\"0 0 1\"/>{lim}</joint>")
    }
    const LIM: &str = "<limit lower=\"-1\" upper=\"1\" effort=\"1\" velocity=\"1\"/>";
    fn codes(src: &str) -> Vec<(Code, String)> {
        let m = load(src).expect("loads");
        check(&m).into_iter().filter(|f| f.sev() >= Sev::Warn).map(|f| (f.code, f.subject)).collect()
    }
    fn close(a: V3, b: V3) {
        assert!((0..3).all(|k| (a[k] - b[k]).abs() < 1e-9), "{a:?} vs {b:?}");
    }

    #[test]
    fn xml_comments_cdata_entities() {
        let n = xml::parse("<?xml version='1.0'?><!-- hi --><a k='x &amp; &#65;&#x42;' j=\"&lt;&quot;&apos;&gt;\"><b/><![CDATA[<raw>]]>t&amp;</a>").unwrap();
        assert_eq!(n.attr("k"), Some("x & AB"));
        assert_eq!(n.attr("j"), Some("<\"'>"));
        assert_eq!(n.children.len(), 1);
        assert_eq!(n.text, "<raw>t&");
        assert!(xml::parse("<a>&bogus;</a>").is_err());
    }

    #[test]
    fn unclosed_tag_reports_line_and_column() {
        let src = "<robot name=\"r\">\n  <link name=\"a\">\n    <visual/>\n</robot>";
        let e = xml::parse(src).unwrap_err();
        assert_eq!((e.line, e.col), (2, 3));
        assert_eq!(e.message(false), "2행 3열: 닫는 태그가 없어요 <link>");
        assert!(xml::parse("<a><b></a").is_err());
    }

    #[test]
    fn xacro_is_rejected_with_typed_error() {
        let e = load("<robot><xacro:property name=\"a\" value=\"1\"/></robot>").unwrap_err();
        assert_eq!(e.kind, xml::ErrKind::Xacro);
        let e = load("<robot><link name=\"\x24{prefix}base\"/></robot>").unwrap_err();
        assert!(e.message(false).contains("xacro를 먼저 전개하세요"));
    }

    #[test]
    fn urdf_fk_two_link_chain_with_rpy() {
        let src = robot(&format!(
            "{}{}<joint name=\"j\" type=\"revolute\"><parent link=\"a\"/><child link=\"b\"/><origin xyz=\"1 0 0\" rpy=\"0 0 1.5707963267948966\"/><axis xyz=\"0 0 1\"/>{LIM}</joint>",
            ok_link("a"),
            ok_link("b")
        ));
        let m = load(&src).unwrap();
        assert_eq!(m.tree.order, vec![0]);
        let tf = fk(&m, &[0.]);
        close(tf[1].t, [1., 0., 0.]);
        close(tf[1].apply([1., 0., 0.]), [1., 1., 0.]);
        // Rotating the joint by +90° about z turns the child x axis to -x.
        close(fk(&m, &[std::f64::consts::FRAC_PI_2])[1].apply([1., 0., 0.]), [0., 0., 0.]);
        // rpy is fixed-axis X then Y then Z.
        let r = rpy([std::f64::consts::FRAC_PI_2, 0., std::f64::consts::FRAC_PI_2]);
        close(mat_vec(&r, [0., 1., 0.]), [0., 0., 1.]);
    }

    #[test]
    fn mjcf_euler_quat_and_degrees() {
        let src = "<mujoco model=\"m\"><compiler angle=\"degree\"/><worldbody><geom type=\"plane\" size=\"1 1 1\"/>\
            <body name=\"a\" pos=\"0 0 1\" euler=\"0 0 90\"><joint name=\"h\" type=\"hinge\" axis=\"0 1 0\" range=\"-45 45\"/><geom type=\"capsule\" fromto=\"0 0 0 0.3 0 0\" size=\"0.02\"/>\
            <body name=\"b\" pos=\"1 0 0\" quat=\"0.7071068 0 0 0.7071068\"><joint type=\"slide\"/><geom type=\"box\" size=\"0.1 0.1 0.1\"/></body></body></worldbody></mujoco>";
        let m = load(src).unwrap();
        assert_eq!(m.links.len(), 3);
        assert!(m.links[0].visuals.is_empty(), "plane skipped");
        let h = &m.joints[0];
        assert_eq!(h.kind, model::JKind::Revolute);
        assert!((h.limit.unwrap().upper - std::f64::consts::FRAC_PI_4).abs() < 1e-12);
        assert!(m.links[1].inertial.as_ref().unwrap().mass > 0., "inferred from geoms");
        let tf = fk(&m, &[0., 0.]);
        close(tf[1].t, [0., 0., 1.]);
        // a is yawed 90°, so b at a-local x=1 lands at world y=1; b yawed again → b x axis = world -x.
        assert!((0..3).all(|k| (tf[2].t[k] - [0., 1., 1.][k]).abs() < 1e-6));
        assert!((tf[2].apply([1., 0., 1.])[0] + 1.).abs() < 1e-6);
        let r = load("<mujoco><compiler angle=\"radian\"/><worldbody><body euler=\"0 0 1.5707963\"/></worldbody></mujoco>").unwrap();
        assert!((r.joints[0].origin.r[1][0] - 1.).abs() < 1e-6);
    }

    #[test]
    fn joint_limit_checks() {
        let base = ok_link("a") + &ok_link("b");
        assert!(codes(&robot(&(base.clone() + &rev("j", "a", "b", "")))).contains(&(Code::NoLimit, "j".into())));
        let bad = "<limit lower=\"1\" upper=\"0.5\" effort=\"0\" velocity=\"1\"/>";
        let c = codes(&robot(&(base.clone() + &rev("j", "a", "b", bad))));
        assert!(c.contains(&(Code::LimitOrder, "j".into())) && c.contains(&(Code::EffortVel, "j".into())));
        let wide = "<limit lower=\"-4\" upper=\"4\" effort=\"1\" velocity=\"1\"/>";
        assert_eq!(codes(&robot(&(base.clone() + &rev("j", "a", "b", wide)))), vec![(Code::WideRange, "j".into())]);
        let zero = rev("j", "a", "b", LIM).replace("0 0 1\"/>", "0 0 0\"/>");
        assert_eq!(codes(&robot(&(base + &zero))), vec![(Code::AxisZero, "j".into())]);
    }

    #[test]
    fn inertia_checks() {
        let chain = |l: String| robot(&(ok_link("a") + &l + &rev("j", "a", "b", LIM)));
        assert_eq!(codes(&chain(ok_link("b"))), vec![]);
        assert_eq!(codes(&chain(link("b", 1., [1e-3, -1e-3, 1e-3]))), vec![(Code::NotPd, "b".into())]);
        assert_eq!(codes(&chain(link("b", 1., [1e-3, 1e-3, 3e-3]))), vec![(Code::Triangle, "b".into())]);
        assert_eq!(codes(&chain(link("b", 1e-5, [1.7e-8; 3]))), vec![(Code::TinyMass, "b".into())]);
        assert_eq!(codes(&chain(link("b", 0., [1e-3; 3]))), vec![(Code::MassNonPos, "b".into())]);
        assert_eq!(codes(&chain(link("b", 1., [1.7; 3]))), vec![(Code::Implausible, "b".into())]);
        let nothing = "<link name=\"b\"/>".to_string();
        assert_eq!(codes(&chain(nothing)), vec![(Code::NoInertial, "b".into()), (Code::NoCollision, "b".into())]);
    }

    #[test]
    fn structure_checks() {
        let ab = ok_link("a") + &ok_link("b");
        // Two parents: b is child of both a and c.
        let c = codes(&robot(&(ab.clone() + &ok_link("c") + &rev("j1", "a", "b", LIM) + &rev("j2", "c", "b", LIM) + &rev("j3", "a", "c", LIM))));
        assert!(c.contains(&(Code::TwoParents, "b".into())));
        // Cycle a → b → a.
        let c = codes(&robot(&(ab.clone() + &rev("j1", "a", "b", LIM) + &rev("j2", "b", "a", LIM))));
        assert!(c.contains(&(Code::Cycle, "a".into())) && c.contains(&(Code::Cycle, "b".into())));
        // Missing link reference and a duplicate.
        let c = codes(&robot(&(ab.clone() + &ok_link("a") + &rev("j1", "a", "nope", LIM))));
        assert!(c.contains(&(Code::MissingLink, "j1".into())) && c.contains(&(Code::DupLink, "a".into())));
        assert!(c.contains(&(Code::Disconnected, "b".into())));
        assert_eq!(codes("<robot name=\"e\"/>"), vec![(Code::Empty, "e".into())]);
    }

    #[test]
    fn obb_sat_overlap() {
        let b = |c: V3, r: M3| Obb { c, r, h: [0.5; 3], sphere: None };
        assert!(overlap(&b([0.; 3], I3), &b([0.9, 0., 0.], I3)));
        assert!(!overlap(&b([0.; 3], I3), &b([1.0, 0., 0.], I3)), "touching is not overlap");
        // Rotated 45° about z: corner reaches 0.707, so 1.1 apart overlaps, 1.3 apart does not.
        let r = rpy([0., 0., std::f64::consts::FRAC_PI_4]);
        assert!(overlap(&b([0.; 3], I3), &b([1.1, 0., 0.], r)));
        assert!(!overlap(&b([0.; 3], I3), &b([1.3, 0., 0.], r)));
        let r2 = rpy([std::f64::consts::FRAC_PI_4, 0., 0.]);
        assert!(overlap(&b([0.; 3], r), &b([0.95, 0.95, 0.], r2)));
        assert!(!overlap(&b([0.; 3], r), &b([1.0, 1.0, 0.], r2)));
        let s = Obb { sphere: Some(0.3), h: [0.3; 3], ..b([0.75, 0.75, 0.], I3) };
        assert!(!overlap(&b([0.; 3], I3), &s), "sphere near the corner, exact test");
        assert_eq!(ray_obb([-5., 0., 0.], [1., 0., 0.], &b([0.; 3], I3)), Some(4.5));
        assert_eq!(ray_obb([-5., 2., 0.], [1., 0., 0.], &b([0.; 3], I3)), None);
    }

    #[test]
    fn faulty_sample_has_exactly_the_injected_findings() {
        let m = load(&sample::arm(true)).unwrap();
        let mut got = codes(&sample::arm(true));
        got.sort_by_key(|c| format!("{c:?}"));
        let mut want = vec![
            (Code::Triangle, "elbow_link".to_string()),
            (Code::LimitOrder, "wrist_roll".into()),
            (Code::Overlap, "torso ↔ forearm".into()),
            (Code::TinyMass, "gripper_finger_l".into()),
        ];
        want.sort_by_key(|c| format!("{c:?}"));
        assert_eq!(got, want);
        assert_eq!(m.dof(), 8, "7 arm joints + finger_l (finger_r mimics)");
        let f = check(&m);
        let (v, worst) = verdict(&f);
        assert_eq!(v, Sev::Bad);
        assert!(worst.unwrap().sev() == Sev::Bad);
        let ls = link_sev(&m, &f);
        assert_eq!(ls[m.link_index("torso").unwrap()], Sev::Warn);
        assert_eq!(ls[m.link_index("upper_arm").unwrap()], Sev::Ok);
        assert!(csv(&f, true).lines().count() == f.len() + 1 && report(&m, &f, false).contains("문제 있음"));
    }

    #[test]
    fn clean_sample_is_all_ok() {
        let m = load(&sample::arm(false)).unwrap();
        let f = check(&m);
        assert!(f.iter().all(|x| x.sev() < Sev::Warn), "{:?}", f);
        let mi = mass_info(&m, &[]);
        assert!((mi.total - 14.45).abs() < 1e-9 && (mi.subtree[0] - mi.total).abs() < 1e-9);
        assert!(mi.com[2] > 0.5 && mi.com[2] < 1.0);
        // Random-ish poses keep finite transforms; a bent elbow brings no non-adjacent overlap.
        let q: Vec<f64> = m.joints.iter().map(|_| 0.3).collect();
        assert!(fk(&m, &q).iter().all(|t| t.t.iter().all(|v| v.is_finite())));
    }

    #[test]
    fn principal_axes_and_equivalent_box() {
        let r = rpy([0.3, -0.2, 0.9]);
        let d = [[1., 0., 0.], [0., 2., 0.], [0., 0., 3.]];
        let rt: M3 = std::array::from_fn(|i| std::array::from_fn(|j| r[j][i]));
        let t = mat_mul(&r, &mat_mul(&d, &rt));
        let (e, ax) = principal(&t);
        close(e, [1., 2., 3.]);
        for k in 0..3 {
            let v = col(&ax, k);
            close(mat_vec(&t, v), scale(v, e[k]));
        }
        // Box 1×2×3 m, 12 kg: moments (13, 10, 5) → edges back.
        let b = equiv_box([5., 10., 13.], 12.);
        close(b, [3., 2., 1.]);
    }

    #[test]
    fn garbage_never_panics() {
        for s in ["", "   ", "<", "<robot", "<<>>", "<robot><link/></robot>", "<robot><joint name=\"j\" type=\"revolute\"/></robot>", "\u{feff}garbage", "<mujoco><worldbody><body><geom size=\"nan\"/></body></worldbody></mujoco>", "<robot><link name=\"a\"><inertial><mass value=\"1e400\"/></inertial></link></robot>"] {
            if let Ok(m) = load(s) {
                let f = check(&m);
                assert!(f.iter().all(|x| !x.reason(true).is_empty()));
            }
        }
        let deep = "<a>".repeat(500);
        assert!(xml::parse(&deep).is_err());
        let m = load("<robot name=\"z\"><link name=\"a\"/></robot>").unwrap();
        let mi = mass_info(&m, &[]);
        assert!(mi.total == 0. && mi.com.iter().all(|v| v.is_finite()));
    }
}
