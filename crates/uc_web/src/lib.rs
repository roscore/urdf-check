//! urdf-check web UI: DOM wiring, panels, camera input, render loop, test probe.
#[allow(dead_code)]
mod gl;
#[allow(dead_code)]
mod math;
mod scene;

use math::{Orbit, OrbitCam, M4};
use scene::{gl_v, Meshes};
use std::cell::RefCell;
use uc_core::check::{self, fmt, Finding, MassInfo, Sev};
use uc_core::kin::{self, Tf, V3};
use uc_core::model::{JKind, Model};
use uc_core::{sample, xml};
use wasm_bindgen::prelude::*;
use wasm_bindgen::JsCast;
use web_sys::{CanvasRenderingContext2d, Document, Element, Event, HtmlCanvasElement, HtmlElement, HtmlInputElement, MouseEvent, PointerEvent, WheelEvent};

// ---------- DOM helpers ----------

fn doc() -> Document {
    web_sys::window().and_then(|w| w.document()).expect("document")
}
fn el(id: &str) -> HtmlElement {
    doc().get_element_by_id(id).expect(id).unchecked_into()
}
fn set_html(id: &str, s: &str) {
    el(id).set_inner_html(s);
}
fn esc(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}
fn on(t: &web_sys::EventTarget, ev: &str, f: impl FnMut(Event) + 'static) {
    let c = Closure::<dyn FnMut(Event)>::new(f);
    let _ = t.add_event_listener_with_callback(ev, c.as_ref().unchecked_ref());
    c.forget();
}
fn on_id(id: &str, ev: &str, f: impl FnMut(Event) + 'static) {
    on(&el(id), ev, f);
}
fn target_el(e: &Event) -> Option<Element> {
    e.target().and_then(|t| t.dyn_into::<Element>().ok())
}
fn closest_attr(e: &Event, sel: &str, attr: &str) -> Option<String> {
    target_el(e)?.closest(sel).ok()??.get_attribute(attr)
}
fn tr<'a>(en: bool, ko: &'a str, e: &'a str) -> &'a str {
    if en { e } else { ko }
}
fn sev_class(s: Sev) -> &'static str {
    match s {
        Sev::Bad => "bad",
        Sev::Warn => "warn",
        Sev::Info => "info",
        Sev::Ok => "ok",
    }
}
fn toast(msg: &str) {
    let t = el("toast");
    t.set_text_content(Some(msg));
    t.set_hidden(false);
    let c = Closure::once_into_js(move || el("toast").set_hidden(true));
    let _ = web_sys::window().unwrap().set_timeout_with_callback_and_timeout_and_arguments_0(c.unchecked_ref(), 1800);
}
fn show_tab(name: &str) {
    let tabs = doc().query_selector_all("#tabs button").unwrap();
    for i in 0..tabs.length() {
        let b: Element = tabs.item(i).unwrap().unchecked_into();
        let n = b.get_attribute("data-tab").unwrap_or_default();
        let _ = b.class_list().toggle_with_force("on", n == name);
        el(&format!("tab-{n}")).set_hidden(n != name);
    }
}

// ---------- app state ----------

#[derive(Clone)]
struct Snap {
    name: String,
    bad: usize,
    warn: usize,
    mass: f64,
    dof: usize,
    links: usize,
}

struct Gfx {
    r: gl::Renderer,
    me: Meshes,
}

struct App {
    model: Option<Model>,
    findings: Vec<Finding>,
    lsev: Vec<Sev>,
    jsev: Vec<Sev>,
    mass: MassInfo,
    q: Vec<f64>,
    /// Lifted world frames at the current pose.
    tf: Vec<Tf>,
    lift: f64,
    size: f64,
    pose_hits: Vec<(usize, usize)>,
    en: bool,
    layers: [bool; 7],
    hover: Option<usize>,
    sel: Option<usize>,
    cam: OrbitCam,
    home: Orbit,
    gfx: Option<Gfx>,
    c2d: Option<CanvasRenderingContext2d>,
    /// 2D fallback mapping: (scale px/m, x0, y0) for model x/y.
    map2d: (f64, f64, f64),
    vp: M4,
    dirty: bool,
    pin: Option<Snap>,
    sort: (usize, bool),
    ptrs: Vec<(i32, f64, f64)>,
    travel: f64,
    pan_mode: bool,
    last_t: f64,
    err: Option<String>,
}

thread_local! {
    static APP: RefCell<Option<App>> = const { RefCell::new(None) };
}

fn with<R>(f: impl FnOnce(&mut App) -> R) -> Option<R> {
    APP.with(|a| a.try_borrow_mut().ok().and_then(|mut a| a.as_mut().map(f)))
}

const PRESETS: [(f32, f32); 4] = [(2.3, 0.3), (std::f32::consts::FRAC_PI_2, 0.05), (std::f32::consts::PI, 0.05), (std::f32::consts::FRAC_PI_2, 1.55)];

impl App {
    fn load_text(&mut self, name: &str, src: &str) {
        match uc_core::load(src) {
            Ok(m) => self.set_model(m),
            Err(e) => self.fail(name, &e),
        }
    }

    fn fail(&mut self, name: &str, e: &xml::Error) {
        self.model = None;
        self.findings.clear();
        self.err = Some(format!("{name}: {}", e.message(self.en)));
        self.tf.clear();
        self.sel = None;
        self.hover = None;
        self.refresh_all();
        show_tab("load");
    }

    fn set_model(&mut self, m: Model) {
        self.err = None;
        self.findings = check::check(&m);
        self.lsev = check::link_sev(&m, &self.findings);
        self.jsev = check::joint_sev(&m, &self.findings);
        self.q = vec![0.; m.joints.len()];
        let raw = kin::fk(&m, &self.q);
        let (lo, hi) = scene::bounds(&m, &raw);
        self.lift = -lo[2];
        let ext = kin::sub(hi, lo);
        self.size = ext.iter().fold(0.2f64, |a, &b| a.max(b));
        let center = [(lo[0] + hi[0]) / 2., (lo[1] + hi[1]) / 2., ext[2] / 2.];
        self.home = Orbit { target: gl_v(center), yaw: PRESETS[0].0, pitch: PRESETS[0].1, dist: (self.size * 1.9) as f32 };
        self.cam = OrbitCam::new(self.home);
        if let Some(g) = &mut self.gfx {
            let s = self.size as f32;
            g.r.cell = [0.05f32, 0.1, 0.25, 0.5, 1., 2., 5.].into_iter().find(|c| *c >= s / 10.).unwrap_or(10.);
            g.r.fog = [s * 6., s * 30.];
        }
        self.model = Some(m);
        self.sel = None;
        self.hover = None;
        self.pose_hits.clear();
        self.update_pose();
        self.refresh_all();
    }

    fn update_pose(&mut self) {
        let Some(m) = &self.model else { return };
        let lift = self.lift;
        self.tf = kin::fk(m, &self.q).into_iter().map(|t| Tf::new(t.r, kin::add(t.t, [0., 0., lift]))).collect();
        self.mass = check::mass_info(m, &self.q);
        self.pose_hits = check::overlaps(m, &self.q);
        self.dirty = true;
    }

    /// Severity per link including overlaps at the current slider pose.
    fn shown_sev(&self) -> Vec<Sev> {
        let mut s = self.lsev.clone();
        for &(a, b) in &self.pose_hits {
            s[a] = s[a].max(Sev::Warn);
            s[b] = s[b].max(Sev::Warn);
        }
        s
    }

    fn refresh_all(&mut self) {
        self.dirty = true;
        self.render_top();
        self.render_check();
        self.render_joints();
        self.render_mass();
        self.render_compare();
        let e = el("load-err");
        e.set_hidden(self.err.is_none());
        e.set_text_content(self.err.as_deref());
    }

    fn render_top(&self) {
        let en = self.en;
        let v = el("verdict");
        let r = el("reason");
        if let Some(e) = &self.err {
            v.set_class_name("chip v-bad");
            v.set_text_content(Some(tr(en, "읽기 실패", "Can't read")));
            r.set_text_content(Some(e));
            return;
        }
        let Some(m) = &self.model else {
            v.set_class_name("chip v-none");
            v.set_text_content(Some("…"));
            r.set_text_content(None);
            return;
        };
        let (sv, worst) = check::verdict(&self.findings);
        v.set_class_name(&format!("chip v-{}", sev_class(sv)));
        v.set_text_content(Some(sv.headline(en)));
        let txt = match worst {
            Some(w) => w.reason(en),
            None => format!("{} — {} {}, {} {}", m.name, m.links.len(), tr(en, "링크", "links"), m.joints.len(), tr(en, "관절", "joints")),
        };
        r.set_text_content(Some(&txt));
        r.set_title(&txt);
    }

    fn render_check(&self) {
        let en = self.en;
        let mut h = String::new();
        if self.model.is_some() {
            for sv in [Sev::Bad, Sev::Warn, Sev::Info] {
                let items: Vec<(usize, &Finding)> = self.findings.iter().enumerate().filter(|(_, f)| f.sev() == sv).collect();
                if items.is_empty() {
                    continue;
                }
                let label = if sv == Sev::Info { tr(en, "참고", "Info") } else { sv.label(en) };
                h += &format!("<div class=\"group\">{label} · {}</div>", items.len());
                for (i, f) in items {
                    let sel = f.link.is_some() && (f.link == self.sel || f.link2 == self.sel);
                    h += &format!(
                        "<button class=\"finding s-{}{}\" data-i=\"{i}\"><b>{}</b><span>→ {}</span></button>",
                        sev_class(sv),
                        if sel { " sel" } else { "" },
                        esc(&f.reason(en)),
                        esc(f.fix(en))
                    );
                }
            }
            if self.findings.iter().all(|f| f.sev() < Sev::Warn) {
                h = format!("<div class=\"allok\">✓ {}</div>", tr(en, "전부 정상 — 규칙에 걸린 항목이 없어요", "All OK — no rule fired")) + &h;
            }
        }
        set_html("findings", &h);
        let mut s = String::new();
        if let (Some(m), Some(l)) = (&self.model, self.sel) {
            let sv = self.shown_sev()[l];
            let mass = self.mass.link_mass.get(l).copied().unwrap_or(0.);
            s = format!(
                "<b>{}</b><span class=\"pill p-{}\">{}</span><br><span class=\"muted\">{} {} kg · {} {}</span>",
                esc(&m.links[l].name),
                sev_class(sv),
                sv.label(en),
                tr(en, "질량", "mass"),
                fmt(mass),
                tr(en, "관절", "joint"),
                m.parent_joint(l).map_or("—".into(), |j| format!("{} ({})", esc(&j.name), j.kind.name()))
            );
        }
        set_html("sel-box", &s);
    }

    /// Slider range for a 1-DoF joint, or None if it has no slider (mimic, multi-DoF).
    fn slider_range(m: &Model, j: usize) -> Option<(f64, f64)> {
        let jt = &m.joints[j];
        if !jt.kind.is_1dof() || jt.mimic.is_some() {
            return None;
        }
        let (lo, hi) = match (jt.kind, jt.limit) {
            (JKind::Continuous, _) => (-std::f64::consts::PI, std::f64::consts::PI),
            (_, Some(l)) if l.lower.is_finite() && l.upper.is_finite() => (l.lower.min(l.upper), l.lower.max(l.upper)),
            (JKind::Prismatic, _) => (-0.5, 0.5),
            _ => (-std::f64::consts::PI, std::f64::consts::PI),
        };
        Some(if hi - lo < 1e-9 { (lo - 0.01, hi + 0.01) } else { (lo, hi) })
    }

    fn render_joints(&self) {
        let mut h = String::new();
        if let Some(m) = &self.model {
            for j in 0..m.joints.len() {
                let Some((lo, hi)) = Self::slider_range(m, j) else { continue };
                let jt = &m.joints[j];
                let unit = if jt.kind == JKind::Prismatic { "m" } else { "rad" };
                h += &format!(
                    "<label class=\"jrow s-{}\"><span>{} <small class=\"muted\">{}</small></span><output>{} {unit}</output><input type=\"range\" data-j=\"{j}\" data-name=\"{}\" min=\"{lo}\" max=\"{hi}\" step=\"{}\" value=\"{}\"></label>",
                    sev_class(self.jsev[j]),
                    esc(&jt.name),
                    jt.kind.name(),
                    fmt(self.q[j]),
                    esc(&jt.name),
                    (hi - lo) / 400.,
                    self.q[j]
                );
            }
            if h.is_empty() {
                h = format!("<p class=\"muted\">{}</p>", tr(self.en, "움직이는 관절이 없어요", "No movable joints"));
            }
        }
        set_html("sliders", &h);
        self.render_pose_res();
    }

    fn render_pose_res(&self) {
        let en = self.en;
        let Some(m) = &self.model else { return set_html("pose-res", "") };
        let s = if self.pose_hits.is_empty() {
            tr(en, "이 자세에서 충돌 형상 겹침 없음", "No collision overlap in this pose").to_string()
        } else {
            let pairs: Vec<String> = self.pose_hits.iter().map(|&(a, b)| format!("{} ↔ {}", esc(&m.links[a].name), esc(&m.links[b].name))).collect();
            format!("<b style=\"color:var(--warn)\">{} {}</b>: {}", tr(en, "겹침", "Overlaps"), pairs.len(), pairs.join(", "))
        };
        set_html("pose-res", &s);
    }

    fn render_mass(&self) {
        let en = self.en;
        let Some(m) = &self.model else {
            set_html("mass-sum", "");
            return el("mass-tab").query_selector("tbody").ok().flatten().unwrap().set_inner_html("");
        };
        let c = self.mass.com;
        set_html(
            "mass-sum",
            &format!(
                "<dl class=\"kv\"><dt>{}</dt><dd><b>{} kg</b></dd><dt>{}</dt><dd>({}, {}, {}) m</dd><dt>DoF</dt><dd>{}</dd><dt>{}</dt><dd>{} / {}</dd></dl>",
                tr(en, "전체 질량", "Total mass"),
                fmt(self.mass.total),
                tr(en, "무게중심", "COM"),
                fmt(c[0]),
                fmt(c[1]),
                fmt(c[2]),
                m.dof(),
                tr(en, "링크 / 관절", "Links / joints"),
                m.links.len(),
                m.joints.len()
            ),
        );
        let mut rows: Vec<usize> = (0..m.links.len()).collect();
        let (k, desc) = self.sort;
        rows.sort_by(|&a, &b| {
            let o = match k {
                0 => m.links[a].name.cmp(&m.links[b].name),
                1 => self.mass.link_mass[a].total_cmp(&self.mass.link_mass[b]),
                _ => self.mass.subtree[a].total_cmp(&self.mass.subtree[b]),
            };
            if desc { o.reverse() } else { o }
        });
        let body: String = rows
            .iter()
            .map(|&l| format!("<tr data-l=\"{l}\"><td>{}</td><td>{}</td><td>{}</td></tr>", esc(&m.links[l].name), fmt(self.mass.link_mass[l]), fmt(self.mass.subtree[l])))
            .collect();
        let tab = el("mass-tab");
        tab.query_selector("tbody").ok().flatten().unwrap().set_inner_html(&body);
        let ths = tab.query_selector_all("th").unwrap();
        for i in 0..ths.length() {
            let th: Element = ths.item(i).unwrap().unchecked_into();
            let _ = th.class_list().toggle_with_force("sorted", i as usize == k);
        }
    }

    fn snap(&self) -> Option<Snap> {
        let m = self.model.as_ref()?;
        Some(Snap {
            name: m.name.clone(),
            bad: self.findings.iter().filter(|f| f.sev() == Sev::Bad).count(),
            warn: self.findings.iter().filter(|f| f.sev() == Sev::Warn).count(),
            mass: self.mass.total,
            dof: m.dof(),
            links: m.links.len(),
        })
    }

    fn render_compare(&self) {
        let en = self.en;
        let (Some(a), Some(b)) = (&self.pin, self.snap()) else {
            return set_html("compare", &self.pin.as_ref().map_or(String::new(), |a| format!("<p class=\"muted\">A: {}</p>", esc(&a.name))));
        };
        let row = |k: &str, x: String, y: String| format!("<tr><td>{k}</td><td>{x}</td><td>{y}</td></tr>");
        let h = format!(
            "<table><thead><tr><th></th><th>A</th><th>{}</th></tr></thead><tbody>{}{}{}{}{}{}</tbody></table>",
            tr(en, "지금", "Now"),
            row(tr(en, "이름", "name"), esc(&a.name), esc(&b.name)),
            row(tr(en, "문제", "problems"), a.bad.to_string(), b.bad.to_string()),
            row(tr(en, "주의", "warnings"), a.warn.to_string(), b.warn.to_string()),
            row(tr(en, "전체 질량 kg", "total mass kg"), fmt(a.mass), fmt(b.mass)),
            row("DoF", a.dof.to_string(), b.dof.to_string()),
            row(tr(en, "링크", "links"), a.links.to_string(), b.links.to_string()),
        );
        set_html("compare", &h);
    }

    fn select(&mut self, l: Option<usize>, frame: bool) {
        self.sel = l;
        if let (Some(m), Some(l), true) = (&self.model, l, frame) {
            let c = scene::link_center(m, &self.tf, l);
            self.cam.set_goal(Orbit { target: gl_v(c), dist: (self.size * 0.9) as f32, ..self.cam.goal });
        }
        self.dirty = true;
        self.render_check();
    }

    fn apply_lang(&self) {
        let en = self.en;
        let d = doc();
        let _ = d.document_element().unwrap().set_attribute("lang", if en { "en" } else { "ko" });
        let all = d.query_selector_all("[data-en]").unwrap();
        for i in 0..all.length() {
            let e: Element = all.item(i).unwrap().unchecked_into();
            if e.get_attribute("data-ko").is_none() {
                let _ = e.set_attribute("data-ko", &e.text_content().unwrap_or_default());
            }
            let t = e.get_attribute(if en { "data-en" } else { "data-ko" }).unwrap_or_default();
            e.set_text_content(Some(&t));
        }
        let p = el("paste");
        if p.get_attribute("data-ko-ph").is_none() {
            let _ = p.set_attribute("data-ko-ph", &p.get_attribute("placeholder").unwrap_or_default());
        }
        let _ = p.set_attribute("placeholder", &p.get_attribute(if en { "data-en-ph" } else { "data-ko-ph" }).unwrap_or_default());
        el("lang").set_text_content(Some(if en { "한국어" } else { "EN" }));
    }

    // ---------- drawing ----------

    fn frame(&mut self, now: f64) {
        let dt = ((now - self.last_t) / 1000.).clamp(0., 0.1) as f32;
        self.last_t = now;
        let canvas: HtmlCanvasElement = el(if self.gfx.is_some() { "gl" } else { "c2d" }).unchecked_into();
        let dpr = web_sys::window().unwrap().device_pixel_ratio().min(2.);
        let (cw, ch) = (canvas.client_width().max(1), canvas.client_height().max(1));
        let (w, h) = ((cw as f64 * dpr) as u32, (ch as f64 * dpr) as u32);
        if canvas.width() != w || canvas.height() != h {
            canvas.set_width(w);
            canvas.set_height(h);
            self.dirty = true;
        }
        if self.gfx.is_none() {
            if self.dirty {
                self.draw2d(w as f64, h as f64, dpr);
            }
            self.dirty = false;
            return;
        }
        self.cam.step(dt);
        let o = self.cam.cur;
        let eye = o.eye();
        let s = self.size as f32;
        let view = math::look_at(eye, o.target, [0., 1., 0.]);
        let proj = math::perspective(0.8, cw as f32 / ch as f32, (o.dist * 0.01).max(s * 0.002), s * 200.);
        self.vp = math::mul(&proj, &view);
        let sev = self.shown_sev();
        let g = self.gfx.as_ref().unwrap();
        match &self.model {
            Some(m) => {
                let sc = scene::Scene {
                    m,
                    tf: &self.tf,
                    sev: &sev,
                    com: kin::add(self.mass.com, [0., 0., self.lift]),
                    total: self.mass.total,
                    layers: self.layers,
                    hover: self.hover,
                    sel: self.sel,
                    t: now / 1000.,
                    size: self.size,
                };
                scene::draw(&g.r, &g.me, &sc, &view, &proj, eye, [0, 0, w as i32, h as i32]);
            }
            None => g.r.begin(&view, &proj, eye, [0, 0, w as i32, h as i32]),
        }
        self.dirty = false;
    }

    fn draw2d(&mut self, w: f64, h: f64, dpr: f64) {
        let Some(c) = &self.c2d else { return };
        c.set_fill_style_str("#151b24");
        c.fill_rect(0., 0., w, h);
        c.set_fill_style_str("#8b98a8");
        c.set_font(&format!("{}px system-ui, sans-serif", (13. * dpr) as i32));
        let _ = c.fill_text(tr(self.en, "WebGL2를 쓸 수 없어 위에서 본 2D 보기로 보여줘요", "WebGL2 unavailable: top-down 2D view"), 12. * dpr, 22. * dpr);
        let Some(m) = &self.model else { return };
        let (lo, hi) = scene::bounds(m, &self.tf);
        let span = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(1e-3);
        let k = (w.min(h) * 0.8) / span;
        let (x0, y0) = (w / 2. - (lo[0] + hi[0]) / 2. * k, h / 2. + (lo[1] + hi[1]) / 2. * k);
        self.map2d = (k, x0, y0);
        let sev = self.shown_sev();
        for (i, l) in m.links.iter().enumerate() {
            let col = match sev[i] {
                Sev::Bad => "rgba(240,82,82,.75)",
                Sev::Warn => "rgba(240,165,42,.7)",
                _ => "rgba(180,190,205,.45)",
            };
            for g in if l.visuals.is_empty() { &l.collisions } else { &l.visuals } {
                let b = check::geom_obb(&self.tf[i], g).corners();
                let (mut a0, mut a1, mut b0, mut b1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
                for p in b {
                    a0 = a0.min(p[0]);
                    a1 = a1.max(p[0]);
                    b0 = b0.min(p[1]);
                    b1 = b1.max(p[1]);
                }
                c.set_fill_style_str(col);
                c.fill_rect(x0 + a0 * k, y0 - b1 * k, (a1 - a0) * k, (b1 - b0) * k);
                if self.sel == Some(i) {
                    c.set_stroke_style_str("#4f8cff");
                    c.set_line_width(2. * dpr);
                    c.stroke_rect(x0 + a0 * k, y0 - b1 * k, (a1 - a0) * k, (b1 - b0) * k);
                }
            }
        }
    }

    /// CSS-pixel position (relative to the canvas) of a model point.
    fn project(&self, p: V3) -> Option<(f64, f64)> {
        let canvas = el(if self.gfx.is_some() { "gl" } else { "c2d" });
        let (cw, ch) = (canvas.client_width() as f64, canvas.client_height() as f64);
        if self.gfx.is_none() {
            let dpr = web_sys::window().unwrap().device_pixel_ratio().min(2.);
            let (k, x0, y0) = self.map2d;
            return Some(((x0 + p[0] * k) / dpr, (y0 - p[1] * k) / dpr));
        }
        let n = math::transform(&self.vp, gl_v(p));
        (n[2].abs() <= 1.).then(|| ((n[0] as f64 + 1.) / 2. * cw, (1. - n[1] as f64) / 2. * ch))
    }

    fn pick_at(&self, x: f64, y: f64) -> Option<usize> {
        let m = self.model.as_ref()?;
        if self.gfx.is_none() {
            let dpr = web_sys::window().unwrap().device_pixel_ratio().min(2.);
            let (k, x0, y0) = self.map2d;
            let p = [(x * dpr - x0) / k, (y0 - y * dpr) / k];
            return (0..m.links.len()).rev().find(|&l| {
                m.links[l].visuals.iter().chain(&m.links[l].collisions).any(|g| {
                    let b = check::geom_obb(&self.tf[l], g).corners();
                    let inside = |k: usize| b.iter().map(|q| q[k]).fold(f64::MAX, f64::min) <= p[k] && p[k] <= b.iter().map(|q| q[k]).fold(f64::MIN, f64::max);
                    inside(0) && inside(1)
                })
            });
        }
        let c = el("gl");
        let (w, h) = (c.client_width() as f32, c.client_height() as f32);
        let inv = math::invert(&self.vp)?;
        let (o, d) = math::ndc_ray(&inv, 2. * x as f32 / w - 1., 1. - 2. * y as f32 / h);
        scene::pick(m, &self.tf, o, d)
    }
}

// ---------- wiring ----------

fn load_file(f: web_sys::File) {
    let name = f.name();
    if f.size() > xml::MAX_BYTES as f64 {
        with(|a| a.fail(&name, &xml::Error::new(1, 1, xml::ErrKind::TooLarge)));
        return;
    }
    let Ok(rd) = web_sys::FileReader::new() else { return };
    let rd2 = rd.clone();
    let c = Closure::once_into_js(move || {
        let text = rd2.result().ok().and_then(|v| v.as_string()).unwrap_or_default();
        with(|a| a.load_text(&name, &text));
        with(|a| {
            if a.err.is_none() {
                show_tab("check");
            }
        });
    });
    rd.set_onload(Some(c.unchecked_ref()));
    let _ = rd.read_as_text(&f);
}

fn download(name: &str, text: &str, mime: &str) {
    let parts = js_sys::Array::of1(&JsValue::from_str(text));
    let bag = web_sys::BlobPropertyBag::new();
    bag.set_type(mime);
    let Ok(blob) = web_sys::Blob::new_with_str_sequence_and_options(&parts, &bag) else { return };
    let Ok(url) = web_sys::Url::create_object_url_with_blob(&blob) else { return };
    let a: web_sys::HtmlAnchorElement = doc().create_element("a").unwrap().unchecked_into();
    a.set_href(&url);
    a.set_download(name);
    a.click();
    let _ = web_sys::Url::revoke_object_url(&url);
}

fn probe(name: String) -> String {
    let rect_of = |e: &Element| {
        let r = e.get_bounding_client_rect();
        (r.left() + r.width() / 2., r.top() + r.height() / 2.)
    };
    let pt = if name == "finding0" {
        show_tab("check");
        doc().query_selector(".finding").ok().flatten().map(|e| rect_of(&e))
    } else if let Some(j) = name.strip_prefix("joint:") {
        show_tab("joints");
        let all = doc().query_selector_all("#sliders input").unwrap();
        (0..all.length()).map(|i| all.item(i).unwrap().unchecked_into::<Element>()).find(|e| e.get_attribute("data-name").as_deref() == Some(j)).map(|e| rect_of(&e))
    } else {
        let canvas = doc().query_selector("#stage canvas:not([hidden])").ok().flatten().unwrap();
        let r = canvas.get_bounding_client_rect();
        if name == "view" {
            Some((r.left() + r.width() / 2., r.top() + r.height() / 2.))
        } else if let Some(l) = name.strip_prefix("link:") {
            with(|a| {
                let m = a.model.as_ref()?;
                let i = m.link_index(l)?;
                a.project(scene::link_center(m, &a.tf, i))
            })
            .flatten()
            .map(|(x, y)| (r.left() + x, r.top() + y))
        } else {
            None
        }
    };
    match pt {
        Some((x, y)) => format!("{{\"x\":{x:.1},\"y\":{y:.1}}}"),
        None => format!("{{\"error\":\"not found: {}\"}}", name.replace(['"', '\\'], "")),
    }
}

fn wire() {
    let w = web_sys::window().unwrap();
    // Tabs, language, hint.
    on_id("tabs", "click", |e| {
        if let Some(t) = closest_attr(&e, "button", "data-tab") {
            show_tab(&t);
        }
    });
    on_id("lang", "click", |_| {
        with(|a| {
            a.en = !a.en;
            a.apply_lang();
            a.refresh_all();
        });
    });
    on_id("hint-x", "click", |_| el("hint").set_hidden(true));
    // Loading.
    on_id("file", "change", |e| {
        let inp: HtmlInputElement = e.target().unwrap().unchecked_into();
        if let Some(f) = inp.files().and_then(|l| l.get(0)) {
            load_file(f);
        }
        inp.set_value("");
    });
    on_id("paste-go", "click", |_| {
        let t: web_sys::HtmlTextAreaElement = el("paste").unchecked_into();
        let v = t.value();
        with(|a| a.load_text(tr(a.en, "붙여넣기", "pasted"), &v));
        if with(|a| a.err.is_none()) == Some(true) {
            show_tab("check");
        }
    });
    on_id("sample-bad", "click", |_| {
        with(|a| a.load_text("sample", &sample::arm(true)));
        show_tab("check");
    });
    on_id("sample-ok", "click", |_| {
        with(|a| a.load_text("sample", &sample::arm(false)));
        show_tab("check");
    });
    let body: web_sys::EventTarget = doc().body().unwrap().into();
    on(&body, "dragover", |e| {
        e.prevent_default();
        el("dropmask").set_hidden(false);
    });
    on(&body, "dragleave", |e| {
        let de: web_sys::DragEvent = e.unchecked_into();
        if de.related_target().is_none() {
            el("dropmask").set_hidden(true);
        }
    });
    on(&body, "drop", |e| {
        e.prevent_default();
        el("dropmask").set_hidden(true);
        let de: web_sys::DragEvent = e.unchecked_into();
        if let Some(f) = de.data_transfer().and_then(|d| d.files()).and_then(|l| l.get(0)) {
            load_file(f);
        }
    });
    // Findings, exports.
    on_id("findings", "click", |e| {
        let Some(i) = closest_attr(&e, ".finding", "data-i").and_then(|s| s.parse::<usize>().ok()) else { return };
        with(|a| {
            let l = a.findings.get(i).and_then(|f| f.link);
            if l.is_some() {
                a.select(l, true);
            }
        });
    });
    on_id("csv", "click", |_| {
        if let Some((name, csv)) = with(|a| (a.model.as_ref().map_or("robot".into(), |m| m.name.clone()), check::csv(&a.findings, a.en))) {
            download(&format!("{name}-findings.csv"), &format!("\u{feff}{csv}"), "text/csv;charset=utf-8");
        }
    });
    on_id("copy", "click", |_| {
        let Some(Some((txt, en))) = with(|a| a.model.as_ref().map(|m| (check::report(m, &a.findings, a.en), a.en))) else { return };
        let _ = web_sys::window().unwrap().navigator().clipboard().write_text(&txt);
        toast(tr(en, "보고서를 복사했어요", "Report copied"));
    });
    // Joints.
    on_id("sliders", "input", |e| {
        let Some(inp) = e.target().and_then(|t| t.dyn_into::<HtmlInputElement>().ok()) else { return };
        let Some(j) = inp.get_attribute("data-j").and_then(|s| s.parse::<usize>().ok()) else { return };
        let v = inp.value_as_number();
        with(|a| {
            if j < a.q.len() {
                a.q[j] = v;
                a.update_pose();
                a.render_pose_res();
            }
        });
        if let Some(o) = inp.parent_element().and_then(|p| p.query_selector("output").ok().flatten()) {
            let unit = o.text_content().unwrap_or_default().rsplit(' ').next().unwrap_or("").to_string();
            o.set_text_content(Some(&format!("{} {unit}", fmt(v))));
        }
    });
    on_id("pose-reset", "click", |_| {
        with(|a| {
            a.q.iter_mut().for_each(|v| *v = 0.);
            a.update_pose();
            a.render_joints();
        });
    });
    on_id("pose-rand", "click", |_| {
        with(|a| {
            let Some(m) = &a.model else { return };
            for j in 0..a.q.len() {
                if let Some((lo, hi)) = App::slider_range(m, j) {
                    a.q[j] = lo + (hi - lo) * js_sys::Math::random();
                }
            }
            a.update_pose();
            a.render_joints();
        });
    });
    // Mass table sort + row select; compare pin.
    on_id("mass-tab", "click", |e| {
        if let Some(k) = closest_attr(&e, "th", "data-k").and_then(|s| s.parse::<usize>().ok()) {
            with(|a| {
                a.sort = (k, if a.sort.0 == k { !a.sort.1 } else { k != 0 });
                a.render_mass();
            });
        } else if let Some(l) = closest_attr(&e, "tr", "data-l").and_then(|s| s.parse::<usize>().ok()) {
            with(|a| a.select(Some(l), true));
        }
    });
    on_id("pin", "click", |_| {
        with(|a| {
            a.pin = a.snap();
            a.render_compare();
        });
    });
    // Layers and views.
    on_id("layers", "change", |e| {
        let Some(inp) = e.target().and_then(|t| t.dyn_into::<HtmlInputElement>().ok()) else { return };
        let k = inp.get_attribute("data-layer").and_then(|s| s.parse::<usize>().ok()).unwrap_or(9);
        with(|a| {
            if k < 7 {
                a.layers[k] = inp.checked();
                a.dirty = true;
            }
        });
    });
    on_id("views", "click", |e| {
        let Some(k) = closest_attr(&e, "button", "data-view").and_then(|s| s.parse::<usize>().ok()) else { return };
        with(|a| {
            let (yaw, pitch) = PRESETS[k.min(3)];
            a.cam.set_goal(Orbit { yaw, pitch, ..a.home });
        });
    });
    wire_canvas("gl");
    wire_canvas("c2d");
    wire_sheet();
    // Probe for automated checks.
    let p = Closure::<dyn Fn(String) -> String>::new(probe);
    let _ = js_sys::Reflect::set(&w, &JsValue::from_str("__urdfcheck_probe"), p.as_ref());
    p.forget();
}

fn wire_canvas(id: &str) {
    let c = el(id);
    on(&c, "contextmenu", |e| e.prevent_default());
    on(&c, "pointerdown", |e| {
        let p: PointerEvent = e.clone().unchecked_into();
        if let Some(t) = target_el(&e) {
            let _ = t.set_pointer_capture(p.pointer_id());
        }
        with(|a| {
            a.ptrs.retain(|q| q.0 != p.pointer_id());
            a.ptrs.push((p.pointer_id(), p.offset_x() as f64, p.offset_y() as f64));
            a.travel = 0.;
            a.pan_mode = p.button() == 2 || p.shift_key();
            a.cam.held = true;
        });
    });
    on(&c, "pointermove", |e| {
        let p: PointerEvent = e.unchecked_into();
        let (x, y) = (p.offset_x() as f64, p.offset_y() as f64);
        with(|a| {
            let Some(k) = a.ptrs.iter().position(|q| q.0 == p.pointer_id()) else {
                // Hover.
                let h = a.pick_at(x, y);
                if h != a.hover {
                    a.hover = h;
                    a.dirty = true;
                }
                let hud = el("hud");
                match (h, &a.model) {
                    (Some(l), Some(m)) => {
                        let sv = a.shown_sev()[l];
                        hud.set_inner_html(&format!("<b>{}</b> · {} kg · {}", esc(&m.links[l].name), fmt(a.mass.link_mass[l]), sv.label(a.en)));
                        let _ = hud.style().set_property("left", &format!("{x}px"));
                        let _ = hud.style().set_property("top", &format!("{y}px"));
                        hud.set_hidden(false);
                    }
                    _ => hud.set_hidden(true),
                }
                return;
            };
            let (dx, dy) = (x - a.ptrs[k].1, y - a.ptrs[k].2);
            a.travel += dx.abs() + dy.abs();
            if a.ptrs.len() >= 2 {
                let o = a.ptrs[1 - k.min(1)];
                let d0 = ((a.ptrs[k].1 - o.1).powi(2) + (a.ptrs[k].2 - o.2).powi(2)).sqrt();
                let d1 = ((x - o.1).powi(2) + (y - o.2).powi(2)).sqrt();
                if d0 > 1. && d1 > 1. {
                    a.cam.zoom((d0 / d1) as f32);
                }
                pan(a, dx * 0.5, dy * 0.5);
            } else if a.pan_mode {
                pan(a, dx, dy);
            } else {
                a.cam.rotate(-dx as f32 * 0.008, dy as f32 * 0.008);
            }
            a.ptrs[k] = (p.pointer_id(), x, y);
        });
    });
    let up = |e: Event| {
        let p: PointerEvent = e.unchecked_into();
        let (x, y) = (p.offset_x() as f64, p.offset_y() as f64);
        with(|a| {
            let was = a.ptrs.len();
            a.ptrs.retain(|q| q.0 != p.pointer_id());
            a.cam.held = !a.ptrs.is_empty();
            if was == 1 && a.travel < 6. && p.type_() == "pointerup" {
                let l = a.pick_at(x, y);
                a.select(l, false);
                if l.is_some() {
                    show_tab("check");
                }
            }
        });
    };
    on(&c, "pointerup", up);
    on(&c, "pointercancel", up);
    on(&c, "pointerleave", |_| {
        with(|a| {
            if a.ptrs.is_empty() && a.hover.is_some() {
                a.hover = None;
                a.dirty = true;
            }
        });
        el("hud").set_hidden(true);
    });
    on(&c, "wheel", |e| {
        e.prevent_default();
        let w: WheelEvent = e.unchecked_into();
        with(|a| a.cam.zoom((w.delta_y() * 0.0015).exp() as f32));
    });
    on(&c, "dblclick", |_| {
        with(|a| a.cam.set_goal(a.home));
    });
}

fn pan(a: &mut App, dx: f64, dy: f64) {
    let o = a.cam.cur;
    let f = math::norm(math::sub(o.target, o.eye()));
    let r = math::norm(math::cross(f, [0., 1., 0.]));
    let u = math::cross(r, f);
    let k = o.dist * 0.0016;
    a.cam.pan(math::add(math::scale(r, -dx as f32 * k), math::scale(u, dy as f32 * k)));
}

/// Mobile bottom sheet: drag the grip to resize.
fn wire_sheet() {
    on_id("grip", "pointerdown", |e| {
        let p: PointerEvent = e.unchecked_into();
        let _ = el("grip").set_pointer_capture(p.pointer_id());
        let _ = el("panel").class_list().add_1("dragging");
    });
    on_id("grip", "pointermove", |e| {
        let p: MouseEvent = e.unchecked_into();
        if !el("panel").class_list().contains("dragging") {
            return;
        }
        let h = web_sys::window().unwrap().inner_height().ok().and_then(|v| v.as_f64()).unwrap_or(800.);
        let v = (h - p.client_y() as f64).clamp(110., h * 0.88);
        let _ = doc().document_element().unwrap().unchecked_into::<HtmlElement>().style().set_property("--sheet", &format!("{v}px"));
        with(|a| a.dirty = true);
    });
    for ev in ["pointerup", "pointercancel"] {
        on_id("grip", ev, |_| {
            let _ = el("panel").class_list().remove_1("dragging");
        });
    }
}

fn start_loop() {
    use std::rc::Rc;
    let f: Rc<RefCell<Option<Closure<dyn FnMut(f64)>>>> = Rc::new(RefCell::new(None));
    let g = f.clone();
    // ponytail: renders every frame (findings pulse); gate on dirty/camera motion if battery matters.
    *g.borrow_mut() = Some(Closure::new(move |t: f64| {
        with(|a| a.frame(t));
        if let Some(cb) = f.borrow().as_ref() {
            let _ = web_sys::window().unwrap().request_animation_frame(cb.as_ref().unchecked_ref());
        }
    }));
    let _ = web_sys::window().unwrap().request_animation_frame(g.borrow().as_ref().unwrap().as_ref().unchecked_ref());
}

#[wasm_bindgen(start)]
pub fn start() {
    let canvas: HtmlCanvasElement = el("gl").unchecked_into();
    let gfx = gl::Renderer::new(&canvas).and_then(|r| Some(Gfx { me: Meshes::new(&r)?, r }));
    let c2d = if gfx.is_none() {
        canvas.set_hidden(true);
        let c: HtmlCanvasElement = el("c2d").unchecked_into();
        c.set_hidden(false);
        c.get_context("2d").ok().flatten().and_then(|c| c.dyn_into::<CanvasRenderingContext2d>().ok())
    } else {
        None
    };
    let home = Orbit { target: [0.; 3], yaw: PRESETS[0].0, pitch: PRESETS[0].1, dist: 3. };
    let app = App {
        model: None,
        findings: vec![],
        lsev: vec![],
        jsev: vec![],
        mass: MassInfo::default(),
        q: vec![],
        tf: vec![],
        lift: 0.,
        size: 1.,
        pose_hits: vec![],
        en: false,
        layers: [true, false, false, true, false, true, false],
        hover: None,
        sel: None,
        cam: OrbitCam::new(home),
        home,
        gfx,
        c2d,
        map2d: (1., 0., 0.),
        vp: math::IDENTITY,
        dirty: true,
        pin: None,
        sort: (1, true),
        ptrs: vec![],
        travel: 0.,
        pan_mode: false,
        last_t: 0.,
        err: None,
    };
    APP.with(|a| *a.borrow_mut() = Some(app));
    wire();
    // Korean first; the EN button switches.
    with(|a| a.load_text("sample", &sample::arm(true)));
    el("hint").set_hidden(false);
    start_loop();
}
