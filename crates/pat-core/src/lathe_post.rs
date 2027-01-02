//! Lathe and mill/turn G-code.
//!
//! Turning programs are written in the ZX plane (G18): X as a diameter when
//! the machine says so, Z, feed per revolution, constant surface speed with a
//! speed clamp, arcs as G2/G3 with I (radial) and K, and threads as G32/G33
//! moves or one G76 cycle.
//!
//! Live-tool programs position the work with C. Depending on the machine and
//! the control they come out as
//!
//! - polar interpolation (G12.1/G13.1) for face work without a Y axis, on
//!   Fanuc and Mazak;
//! - X/Y/Z/C moves split finely enough to hold the tolerance, otherwise;
//! - tool centre point control (G43.4) for Mazak's B-axis head.
//!
//! M codes for live tooling and the C axis are chosen by machine builders.
//! Pat writes M154/M155 (C axis on/off) and M133/M135 (live tool on/off), the
//! Haas ones, except for Mazak (M200/M202 and M203/M205). Check them
//! against the machine's own list.
//!
//! Every program carries a `(PAT MOUNT ...)` comment that tells the simulator
//! which way the tool stands in the turret.

use crate::kinematics::{KinError, Kinematics, Pose};
use crate::machine::{MachineDef, ToolMount, TurningDef};
use crate::math::slerp;
use crate::post::{
    circle_fit, fmt, sanitize, ClMove, ClProgram, Dialect, PostError, PostOptions, PostOutput,
    ThreadSpec, TurningCl,
};
use std::collections::BTreeMap;

/// Feed for positioning moves in polar mode, where G0 is not allowed.
const POLAR_LINK_FEED: f64 = 3000.0;

struct W<'a> {
    opts: &'a PostOptions,
    def: &'a MachineDef,
    turning: &'a TurningDef,
    /// X is written as a diameter.
    diameter: bool,
    out: String,
    blocks: usize,
    warnings: Vec<String>,
    last: BTreeMap<char, String>,
}

impl W<'_> {
    fn line(&mut self, s: &str) {
        self.out.push_str(s);
        self.out.push('\n');
        self.blocks += 1;
    }

    fn num(&self, letter: char, v: f64) -> String {
        match letter {
            'X' if self.diameter => fmt(2.0 * v, self.opts.decimals_linear),
            'A' | 'B' => fmt(v, self.opts.decimals_rotary),
            _ => fmt(v, self.opts.decimals_linear),
        }
    }

    /// Words that changed since they were last written.
    fn words(&mut self, v: &[(char, f64)]) -> String {
        let mut s = String::new();
        for &(l, x) in v {
            let t = self.num(l, x);
            if self.last.get(&l) != Some(&t) {
                s.push(' ');
                s.push(l);
                s.push_str(&t);
                self.last.insert(l, t);
            }
        }
        s
    }

    fn rapid(&mut self, v: &[(char, f64)]) {
        let w = self.words(v);
        if !w.is_empty() {
            self.line(&format!("G0{w}"));
        }
    }

    fn feed(&mut self, v: &[(char, f64)], f: &str) {
        let w = self.words(v);
        if !w.is_empty() {
            self.line(&format!("G1{w} F{f}"));
        }
    }

    fn linuxcnc(&self) -> bool {
        self.opts.dialect == Dialect::LinuxcncLathe
    }

    fn per_rev(&self) -> &'static str {
        if self.linuxcnc() {
            "G95"
        } else {
            "G99"
        }
    }

    fn per_min(&self) -> &'static str {
        if self.linuxcnc() {
            "G94"
        } else {
            "G98"
        }
    }

    fn header(&mut self, cl: &ClProgram, mount: Option<ToolMount>, feed_mode: &str) {
        self.line("%");
        let title = if cl.name.is_empty() {
            "program".to_string()
        } else {
            sanitize(&cl.name)
        };
        self.line(&format!(
            "(Pat post: {title} / {} / {})",
            sanitize(&self.def.name),
            self.opts.dialect.as_str()
        ));
        self.line(&format!(
            "(T{} length {:.3}, X in {})",
            cl.tool.number,
            cl.tool.length,
            if self.diameter { "diameter" } else { "radius" }
        ));
        if let Some(m) = mount {
            self.line(match m {
                ToolMount::Radial => "(PAT MOUNT RADIAL)",
                ToolMount::Axial => "(PAT MOUNT AXIAL)",
            });
        }
        if self.linuxcnc() {
            self.line(&format!("G21 G18 G90 G40 G49 G80 {feed_mode}"));
            self.line(if self.diameter { "G7" } else { "G8" });
        } else {
            self.line(&format!("G21 G18 G40 G80 {feed_mode}"));
        }
        self.line("G54");
        let t = cl.tool.number;
        match self.opts.dialect {
            Dialect::FanucLathe | Dialect::HaasSt => self.line(&format!("T{t:02}{t:02}")),
            _ => self.line(&format!("T{t} M6")),
        }
        if self.linuxcnc() {
            self.line(&format!("G43 H{t}"));
        }
    }

    fn footer(&mut self, coolant: bool) {
        if coolant {
            self.line("M9");
        }
        if self.linuxcnc() {
            self.line("G53 G0 X0 Z0");
        } else {
            self.line("G28 U0 W0");
        }
        self.line("M30");
        self.line("%");
    }
}

fn unsupported<T>(msg: impl Into<String>) -> Result<T, PostError> {
    Err(PostError::Unsupported(msg.into()))
}

/// Post a turning or live-tool program in a lathe dialect.
pub fn post_lathe(
    def: &MachineDef,
    cl: &ClProgram,
    opts: &PostOptions,
) -> Result<PostOutput, PostError> {
    let Some(turning) = &def.turning else {
        return unsupported(format!(
            "dialect {} needs a machine with a [turning] section",
            opts.dialect.as_str()
        ));
    };
    for (i, m) in cl.moves.iter().enumerate() {
        if matches!(m, ClMove::Feed { feed, .. } if feed.is_nan() || *feed <= 0.0) {
            return Err(PostError::BadFeed(i));
        }
    }
    // A plain milling program on a lathe runs with live tools.
    let t = cl.turning.clone().unwrap_or(TurningCl {
        live: true,
        ..Default::default()
    });
    let axis = cl.moves[0].pose().axis;
    let mount = if def.has_head_rotary() {
        None
    } else if axis.z > 1.0 - 1e-9 {
        Some(ToolMount::Axial)
    } else if axis.z.abs() < 1e-9 {
        Some(ToolMount::Radial)
    } else {
        return unsupported(
            "this turret holds tools along X or Z only; a tilted tool needs a B axis",
        );
    };
    let m = mount.map_or_else(|| def.clone(), |k| def.with_tool_mount(k));
    let kin = Kinematics::new(m, cl.tool.length)?;
    let mut w = W {
        opts,
        def,
        turning,
        diameter: turning.x_diameter_mode,
        out: String::new(),
        blocks: 0,
        warnings: Vec::new(),
        last: BTreeMap::new(),
    };
    if t.live {
        if !turning.has_live_tooling {
            return unsupported(format!("{} has no live tooling", def.name));
        }
        live(&mut w, &kin, cl, mount)?;
    } else {
        turn(&mut w, &kin, cl, &t, mount)?;
    }
    Ok(PostOutput {
        gcode: w.out,
        blocks: w.blocks,
        warnings: w.warnings,
    })
}

struct Pt {
    zx: [f64; 2],
    f: String,
}

fn turn(
    w: &mut W,
    kin: &Kinematics,
    cl: &ClProgram,
    t: &TurningCl,
    mount: Option<ToolMount>,
) -> Result<(), PostError> {
    let mut t = t.clone();
    t.max_rpm = if t.max_rpm > 0.0 {
        t.max_rpm.min(w.turning.max_rpm)
    } else {
        w.turning.max_rpm
    };
    // Feeds were worked out with the program's own speeds.
    let planned = t.clone();
    let mut fixed = cl.spindle_rpm;
    if let Some(v) = t.css_m_min.filter(|_| !w.turning.has_css) {
        let r = cl
            .moves
            .iter()
            .filter(|m| matches!(m, ClMove::Feed { .. }))
            .map(|m| m.pose().tip.x.abs())
            .fold(0.0, f64::max);
        fixed = Some(t.rpm_at(None, r));
        t.css_m_min = None;
        w.warnings.push(format!(
            "the machine has no constant surface speed; holding the speed for {v} m/min at the largest radius"
        ));
    }
    let feed_rev = |r: f64, feed: f64| feed / planned.rpm_at(cl.spindle_rpm, r).max(1e-6);

    let axis = cl.moves[0].pose().axis;
    let mode = if t.feed_per_rev {
        w.per_rev()
    } else {
        w.per_min()
    };
    w.header(cl, mount, mode);
    if w.opts.dialect == Dialect::MazakMillturn && w.turning.has_live_tooling {
        w.line("M202");
    }
    let dir = if t.spindle_reverse { "M4" } else { "M3" };
    match t.css_m_min {
        Some(v) if w.linuxcnc() => {
            w.line(&format!("G96 D{} S{} {dir}", fmt(t.max_rpm, 0), fmt(v, 1)));
        }
        Some(v) => {
            w.line(&format!("G50 S{}", fmt(t.max_rpm, 0)));
            w.line(&format!("G96 S{} {dir}", fmt(v, 1)));
        }
        None => {
            let s = t.rpm_at(fixed, 0.0);
            w.line(&format!("G97 S{} {dir}", fmt(s, 0)));
        }
    }
    if cl.coolant {
        w.line("M8");
    }

    let mut prev: Option<Vec<f64>> = None;
    let mut pending: Vec<Pt> = Vec::new();
    let mut at: Option<[f64; 2]> = None;
    let cycle = t
        .thread
        .as_ref()
        .filter(|s| w.opts.thread_cycle && cycle_fits(w, s));
    for (index, mv) in cl.moves.iter().enumerate() {
        let pose = mv.pose();
        if pose.axis.angle_to(axis) > 1e-6 || pose.tip.y.abs() > 1e-6 {
            return unsupported(format!(
                "CL move {index}: turning moves stay in the ZX plane with a fixed tool"
            ));
        }
        let q = kin
            .inverse_turn(&pose, prev.as_deref())
            .map_err(|source| PostError::Move { index, source })?
            .joints;
        if prev.is_none() {
            if let Some(b) = head_axis(w.def) {
                w.rapid(&[('B', q[b])]);
            }
        }
        prev = Some(q);
        let zx = [pose.tip.z, pose.tip.x];
        match mv {
            ClMove::Rapid { .. } => {
                flush(w, &mut pending);
                if cycle.is_none() || index == 0 || index + 1 == cl.moves.len() {
                    w.rapid(&[('X', zx[1]), ('Z', zx[0])]);
                }
            }
            ClMove::Feed { .. } if at.is_none() => {
                w.warnings.push(format!(
                    "CL move {index}: first move is a feed move; output as a rapid"
                ));
                w.rapid(&[('X', zx[1]), ('Z', zx[0])]);
            }
            ClMove::Feed { feed, .. } => {
                if let Some(s) = &t.thread {
                    if cycle.is_none() {
                        let k = fmt(s.lead, 5);
                        let words = w.words(&[('X', zx[1]), ('Z', zx[0])]);
                        if w.linuxcnc() {
                            w.line(&format!("G33{words} K{k}"));
                        } else {
                            w.line(&format!("G32{words} F{k}"));
                        }
                    } else if !w.out.contains("\nG76") {
                        thread_cycle(w, s);
                    }
                } else if at == Some(zx) {
                    flush(w, &mut pending);
                    if t.dwell_s > 0.0 {
                        let s = t.dwell_s;
                        w.line(&match w.opts.dialect {
                            Dialect::FanucLathe | Dialect::MazakMillturn => format!("G4 X{s:.2}"),
                            _ => format!("G4 P{s:.2}"),
                        });
                    }
                } else {
                    let f = if t.feed_per_rev {
                        fmt(feed_rev(zx[1], *feed), 4)
                    } else {
                        fmt(*feed, 1)
                    };
                    pending.push(Pt { zx, f });
                    at = Some(zx);
                    continue;
                }
            }
        }
        at = Some(zx);
    }
    flush(w, &mut pending);
    w.line("M5");
    w.footer(cl.coolant);
    Ok(())
}

fn head_axis(def: &MachineDef) -> Option<usize> {
    def.axes
        .iter()
        .position(|a| a.is_rotary() && a.chain == crate::machine::Chain::Head)
}

/// Write waiting feed moves, as arcs where they fit.
fn flush(w: &mut W, pending: &mut Vec<Pt>) {
    let pts = std::mem::take(pending);
    if pts.is_empty() {
        return;
    }
    // Position as last written, read back so rounding does not add up.
    let back = |w: &W, l: char| -> f64 {
        let v: f64 = w.last.get(&l).and_then(|s| s.parse().ok()).unwrap_or(0.0);
        if l == 'X' && w.diameter {
            v / 2.0
        } else {
            v
        }
    };
    let mut i = 0;
    while i < pts.len() {
        let start = [back(w, 'Z'), back(w, 'X')];
        let mut best: Option<(usize, (f64, f64), bool)> = None;
        if w.opts.arcs {
            let mut line: Vec<&[f64]> = vec![&start];
            for (j, p) in pts.iter().enumerate().skip(i) {
                if p.f != pts[i].f {
                    break;
                }
                line.push(&p.zx);
                if line.len() < 4 {
                    continue;
                }
                match circle_fit(&line, 0, 1, w.opts.tolerance, w.opts.arc_sagitta) {
                    Some((c, ccw)) => best = Some((j, c, ccw)),
                    None => break,
                }
            }
        }
        match best {
            // Seen with Z to the right and X up, which is the G18 plane
            // viewed from +Y, G3 runs counter-clockwise.
            Some((j, c, ccw)) => {
                let end = pts[j].zx;
                let d = w.opts.decimals_linear;
                let s = format!(
                    "{} X{} Z{} I{} K{} F{}",
                    if ccw { "G3" } else { "G2" },
                    w.num('X', end[1]),
                    w.num('Z', end[0]),
                    fmt(c.1 - start[1], d),
                    fmt(c.0 - start[0], d),
                    pts[i].f
                );
                w.line(&s);
                let (x, z) = (w.num('X', end[1]), w.num('Z', end[0]));
                w.last.insert('X', x);
                w.last.insert('Z', z);
                i = j + 1;
            }
            None => {
                let p = &pts[i];
                w.feed(&[('X', p.zx[1]), ('Z', p.zx[0])], &p.f);
                i += 1;
            }
        }
    }
}

fn cycle_fits(w: &mut W, s: &ThreadSpec) -> bool {
    if w.linuxcnc() && s.taper != 0.0 {
        w.warnings
            .push("LinuxCNC's G76 cannot cut a taper; writing G33 passes".into());
        return false;
    }
    true
}

/// G76 from the cycle's start point (where the tool already is).
fn thread_cycle(w: &mut W, s: &ThreadSpec) {
    let z0 = s.cycle_z();
    let r_end = s.radius(s.z_end, s.height);
    let taper = s.radius(z0, s.height) - r_end;
    let finish = s.finish_passes.max(1) + s.spring_passes;
    w.rapid(&[('X', s.r_clear), ('Z', z0)]);
    let (x, z) = (w.num('X', r_end), w.num('Z', s.z_end));
    let um = |v: f64| fmt(v * 1000.0, 0);
    match w.opts.dialect {
        Dialect::LinuxcncLathe => {
            // I, J and K follow the diameter mode.
            let k = if w.diameter { 2.0 } else { 1.0 };
            let peak = s.radius(z0, 0.0) - s.r_clear;
            w.line(&format!(
                "G76 P{} Z{z} I{} J{} K{} R2 Q{} H{} L0",
                fmt(s.lead, 5),
                fmt(k * peak, 4),
                fmt(k * s.first_depth, 4),
                fmt(k * s.height, 4),
                fmt(s.infeed_deg, 2),
                finish - 1
            ));
        }
        Dialect::HaasSt => {
            let i = if taper.abs() > 1e-6 {
                format!(" I{}", fmt(taper, 4))
            } else {
                String::new()
            };
            w.line(&format!(
                "G76 X{x} Z{z} K{} D{}{i} F{} A{}",
                fmt(s.height, 4),
                fmt(s.first_depth, 4),
                fmt(s.lead, 5),
                fmt(2.0 * s.infeed_deg, 0)
            ));
        }
        _ => {
            // Fanuc accepts only these included angles.
            let want = 2.0 * s.infeed_deg;
            let a = [0.0, 29.0, 30.0, 55.0, 60.0, 80.0]
                .into_iter()
                .min_by(|a: &f64, b: &f64| (a - want).abs().total_cmp(&(b - want).abs()))
                .unwrap_or(60.0);
            w.line(&format!(
                "G76 P{:02}00{:02} Q{} R{}",
                finish.min(99),
                a as u32,
                um(s.min_depth),
                fmt(s.finish_allowance, 3)
            ));
            let r = if taper.abs() > 1e-6 {
                format!(" R{}", fmt(taper, 4))
            } else {
                String::new()
            };
            w.line(&format!(
                "G76 X{x} Z{z}{r} P{} Q{} F{}",
                um(s.height),
                um(s.first_depth),
                fmt(s.lead, 5)
            ));
        }
    }
    // The cycle returns to its start point.
}

/// (C axis on, live tool on, live tool off, C axis off).
fn live_codes(d: Dialect, rpm: f64) -> [String; 4] {
    let s = fmt(rpm, 0);
    match d {
        Dialect::MazakMillturn => [
            "M200".into(),
            format!("M203 S{s}"),
            "M205".into(),
            "M202".into(),
        ],
        _ => [
            "M154".into(),
            format!("M133 P{s}"),
            "M135".into(),
            "M155".into(),
        ],
    }
}

fn live(
    w: &mut W,
    kin: &Kinematics,
    cl: &ClProgram,
    mount: Option<ToolMount>,
) -> Result<(), PostError> {
    let c = kin.work_spindle_axis();
    let Some(c) = c else {
        return unsupported("live tooling needs a C axis on the work spindle");
    };
    let b = head_axis(w.def);
    let mazak = w.opts.dialect == Dialect::MazakMillturn;
    let y = (!w.def.y_locked()).then(|| w.def.axis_index("Y")).flatten();
    let polar = mount == Some(ToolMount::Axial)
        && y.is_none()
        && matches!(w.opts.dialect, Dialect::FanucLathe | Dialect::MazakMillturn)
        && cl.moves.iter().any(|m| m.pose().tip.y.abs() > 1e-6);
    let tcp = mazak && b.is_some();
    let inverse_time = w.linuxcnc();

    let mode = if inverse_time { "G93" } else { w.per_min() };
    w.header(cl, mount, mode);
    let [c_on, on, off, c_off] = live_codes(w.opts.dialect, cl.spindle_rpm.unwrap_or(3000.0));
    // A program that only positions (turret parking) starts nothing.
    let cutting = cl.moves.iter().any(|m| matches!(m, ClMove::Feed { .. }));
    if cutting {
        w.line(&c_on);
        w.line(&on);
    }
    if cl.coolant {
        w.line("M8");
    }

    if polar {
        polar_moves(w, kin, cl)?;
    } else {
        if tcp {
            // Radius values for the milling head, tip programmed directly.
            w.line("G10.9 X0");
            w.line(&format!("G43.4 H{}", cl.tool.number));
            w.diameter = false;
        }
        let mut prev: Option<(Vec<f64>, Pose)> = None;
        for (index, mv) in cl.moves.iter().enumerate() {
            let pose = mv.pose();
            let q = kin
                .inverse_turn(&pose, prev.as_ref().map(|p| p.0.as_slice()))
                .map_err(|source| PostError::Move { index, source })?
                .joints;
            let words = |q: &[f64], pose: &Pose| {
                let t = if tcp { pose.tip } else { kin.lathe_tip(q) };
                let mut v = vec![('X', t.x)];
                if y.is_some() {
                    v.push(('Y', t.y));
                }
                v.push(('Z', t.z));
                if let Some(b) = b {
                    v.push(('B', q[b]));
                }
                v.push(('C', q[c]));
                v
            };
            match (mv, &prev) {
                (ClMove::Feed { feed, .. }, Some((qa, pa))) => {
                    if tcp {
                        let f = fmt(*feed, 1);
                        w.feed(&words(&q, &pose), &f);
                    } else {
                        if b.is_some_and(|b| (q[b] - qa[b]).abs() > 1e-6) {
                            return unsupported(format!(
                                "CL move {index} tilts B while cutting; that needs tool centre point control (mazak-millturn)"
                            ));
                        }
                        let mut out = Vec::new();
                        split(kin, w.opts, pa, &pose, qa, &q, 0, &mut out)
                            .map_err(|source| PostError::Move { index, source })?;
                        let (mut p0, mut q0) = (*pa, qa.clone());
                        for (p, q1) in out {
                            let minutes = (p
                                .tip
                                .distance(p0.tip)
                                .max(p.axis.angle_to(p0.axis).to_degrees())
                                / feed)
                                .max(1e-7);
                            let f = if inverse_time {
                                fmt(1.0 / minutes, 3)
                            } else {
                                // Degrees count like millimetres in the
                                // control's path feed.
                                let (ta, tb) = (kin.lathe_tip(&q0), kin.lathe_tip(&q1));
                                let d = ta.distance(tb).hypot(q1[c] - q0[c]);
                                fmt((d / minutes).max(0.1), 1)
                            };
                            w.feed(&words(&q1, &p), &f);
                            (p0, q0) = (p, q1);
                        }
                    }
                }
                (mv, _) => {
                    if matches!(mv, ClMove::Feed { .. }) {
                        w.warnings.push(format!(
                            "CL move {index}: first move is a feed move; output as a rapid"
                        ));
                    }
                    w.rapid(&words(&q, &pose));
                }
            }
            prev = Some((q, pose));
        }
        if tcp {
            w.line("G49");
            w.line("G10.9 X1");
        }
    }
    if cutting {
        w.line(&off);
        w.line(&c_off);
    }
    if inverse_time {
        w.line("G94");
    }
    w.footer(cl.coolant);
    Ok(())
}

/// Face work in G12.1: X (still a diameter where that applies) and C, which
/// is now a length, span the plane at right angles to the spindle.
fn polar_moves(w: &mut W, kin: &Kinematics, cl: &ClProgram) -> Result<(), PostError> {
    let first = cl.moves[0].pose().tip;
    let mut q: Option<Vec<f64>> = None;
    let mut near = false;
    w.rapid(&[('X', first.x.hypot(first.y)), ('C', 0.0)]);
    w.rapid(&[('Z', first.z)]);
    w.line("G12.1");
    w.last.remove(&'C');
    w.last.remove(&'X');
    let mut prev = first;
    for (index, mv) in cl.moves.iter().enumerate() {
        let pose = mv.pose();
        if pose.axis.z < 1.0 - 1e-9 {
            return unsupported(format!(
                "CL move {index}: polar interpolation needs the tool along Z"
            ));
        }
        q = Some(
            kin.inverse_turn(&pose, q.as_deref())
                .map_err(|source| PostError::Move { index, source })?
                .joints,
        );
        let v = [('X', pose.tip.x), ('C', pose.tip.y), ('Z', pose.tip.z)];
        let f = match mv {
            ClMove::Feed { feed, .. } => {
                near |= near_centre(prev, pose.tip);
                *feed
            }
            ClMove::Rapid { .. } => POLAR_LINK_FEED,
        };
        w.feed(&v, &fmt(f, 1));
        prev = pose.tip;
    }
    w.line("G13.1");
    w.last.remove(&'C');
    w.last.remove(&'X');
    if near {
        w.warnings.push(
            "the path passes close to the spindle centre, where polar interpolation needs very fast C motion; the control may slow down or stop"
                .into(),
        );
    }
    Ok(())
}

fn near_centre(a: crate::math::Vec3, b: crate::math::Vec3) -> bool {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let l2 = dx * dx + dy * dy;
    if l2 < 1e-12 {
        return false;
    }
    let s = (-(a.x * dx + a.y * dy) / l2).clamp(0.0, 1.0);
    (a.x + dx * s).hypot(a.y + dy * s) < 0.5
}

/// Halve a move until moving the axes linearly keeps the tip on its line.
#[allow(clippy::too_many_arguments)]
fn split(
    kin: &Kinematics,
    opts: &PostOptions,
    pa: &Pose,
    pb: &Pose,
    qa: &[f64],
    qb: &[f64],
    depth: u32,
    out: &mut Vec<(Pose, Vec<f64>)>,
) -> Result<(), KinError> {
    let at = |t: f64| Pose {
        tip: pa.tip.lerp(pb.tip, t),
        axis: slerp(pa.axis, pb.axis, t),
    };
    let off = [0.25, 0.5, 0.75].iter().any(|&t| {
        let q: Vec<f64> = qa.iter().zip(qb).map(|(a, b)| a + (b - a) * t).collect();
        let (got, want) = (kin.forward(&q), at(t));
        got.tip.distance(want.tip) > opts.tolerance
            || got.axis.angle_to(want.axis).to_degrees() > opts.angle_tolerance_deg
    });
    if !off || depth >= opts.max_depth {
        out.push((*pb, qb.to_vec()));
        return Ok(());
    }
    let pm = at(0.5);
    let qm = kin.inverse_turn(&pm, Some(qa))?.joints;
    split(kin, opts, pa, &pm, qa, &qm, depth + 1, out)?;
    split(kin, opts, &pm, pb, &qm, qb, depth + 1, out)
}
