//! Live-tool milling and drilling on lathes and mill/turn centres.
//!
//! The work spindle holds the part at a C angle while a driven tool cuts it
//! from the front (axial), from the side (radial), around the circumference
//! (wrapped) or, with a B-axis head, at any tilt. The toolpaths come from the
//! milling strategies ([`crate::ops2d`], [`crate::slot`], [`crate::rotary`],
//! [`crate::orient`], [`crate::rough`], [`crate::fiveaxis`]), placed in a
//! frame on the turned part. Posting decides how C and X combine
//! ([`crate::lathe_post`]).
//!
//! Radial operations are laid out in a flat local plane: x along the spindle
//! (WCS Z), y sideways, z the distance from the spindle axis. Without a Y
//! axis the sideways part becomes a C rotation, which bends the plane onto
//! the cylinder of the work.

use crate::collision::{Role, ToolAssembly, World};
use crate::fiveaxis::{surface_finish, SurfaceParams};
use crate::geom::Mesh;
use crate::kinematics::{Kinematics, Pose};
use crate::machine::{MachineDef, ToolMount};
use crate::math::{Iso, Mat3, Vec3};
use crate::ops2d::{
    adaptive_2d, contour_2d, drill_holes, pocket_2d, Adaptive2dParams, ContourParams, ContourSide,
    DrillCycle, DrillParams, HoleSpec, PocketParams,
};
use crate::orient::OrientOptions;
use crate::plan::{auto_rough, stock_from_world, AutoRoughParams};
use crate::post::{ClMove, ClProgram, ClTool, TurningCl};
use crate::rotary::{wrap, RotaryFrame};
use crate::rough::{machining_frame, rough_with, RoughParams};
use crate::slot::{trochoidal_slot, SlotParams};
use crate::spun::spun_profile;
use crate::stock::{CutterShape, Voxels};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

/// Values of `mode` for [`millturn_op`].
pub const MODES: [&str; 9] = [
    "axial_pocket",
    "axial_contour",
    "axial_drill",
    "radial_drill",
    "radial_slot",
    "wrapped_contour",
    "b_axis_3plus2",
    "b_axis_surface",
    "subspindle_transfer",
];

/// A polygon across the spindle axis, e.g. a hexagon for a spanner.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Flats {
    pub sides: u32,
    pub across_flats: f64,
    #[serde(default)]
    pub angle_deg: f64,
}

/// Holes evenly spaced on a circle around the spindle axis.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BoltCircle {
    pub count: u32,
    pub diameter: f64,
    #[serde(default)]
    pub start_angle_deg: f64,
}

/// One hole. Axial: `x`, `y`. Radial: `z`, `angle_deg` (and sideways `y`).
/// B-axis: entry point `x`, `y`, `z`.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Hole {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub angle_deg: f64,
    pub depth: Option<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct MillTurnParams {
    pub spindle_rpm: f64,
    pub coolant: bool,
    /// Cutting and plunging feed (mm/min).
    pub feed: f64,
    pub plunge_feed: f64,
    pub clearance: f64,
    pub stepdown: f64,
    pub stepover: Option<f64>,
    pub leave: f64,

    /// Axial work: top (default: the stock's front) and bottom, or `depth`.
    pub z_top: Option<f64>,
    pub z_bottom: Option<f64>,
    pub depth: Option<f64>,
    /// Closed loops of [x, y] points seen from the front.
    pub boundary: Vec<[f64; 2]>,
    pub islands: Vec<Vec<[f64; 2]>>,
    pub loops: Vec<Vec<[f64; 2]>>,
    pub flats: Option<Flats>,
    pub side: ContourSide,
    /// Constant-engagement clearing instead of zig-zag.
    pub adaptive: bool,

    pub holes: Vec<Hole>,
    pub bolt_circle: Option<BoltCircle>,
    pub cycle: DrillCycle,
    pub peck: f64,

    /// Radial and wrapped work: surface radius (default: the stock's) and C
    /// angle of the feature.
    pub radius: Option<f64>,
    pub angle_deg: f64,
    /// Repeat the feature this many times around the part.
    pub count: u32,
    /// Slot centre line as [z, sideways] points, or `z_start` and `z_end`.
    pub path: Vec<[f64; 2]>,
    pub z_start: Option<f64>,
    pub z_end: Option<f64>,
    pub width: Option<f64>,
    /// Wrapped paths as [z, arc length] points on the surface, or with
    /// `degrees` as [z, angle].
    pub paths: Vec<Vec<[f64; 2]>>,
    pub degrees: bool,

    /// Tool direction for B-axis work: a vector, or B tilt and C angle.
    pub axis: Option<Vec3>,
    pub b_deg: Option<f64>,
    pub c_deg: f64,
    /// Choose 3+2 orientations automatically.
    pub auto: bool,
    /// Overrides for [`RoughParams`], [`OrientOptions`], [`SurfaceParams`].
    pub rough: Value,
    pub orient: Value,
    pub surface: Value,

    /// Transfer: length the sub-spindle grips, and clearance to park at.
    pub grip_length: f64,

    pub return_stock_mesh: bool,
    pub stock_resolution: f64,
}

impl Default for MillTurnParams {
    fn default() -> Self {
        MillTurnParams {
            spindle_rpm: 4000.0,
            coolant: true,
            feed: 600.0,
            plunge_feed: 200.0,
            clearance: 3.0,
            stepdown: 2.0,
            stepover: None,
            leave: 0.0,
            z_top: None,
            z_bottom: None,
            depth: None,
            boundary: vec![],
            islands: vec![],
            loops: vec![],
            flats: None,
            side: ContourSide::Outside,
            adaptive: false,
            holes: vec![],
            bolt_circle: None,
            cycle: DrillCycle::Peck,
            peck: 3.0,
            radius: None,
            angle_deg: 0.0,
            count: 1,
            path: vec![],
            z_start: None,
            z_end: None,
            width: None,
            paths: vec![],
            degrees: false,
            axis: None,
            b_deg: None,
            c_deg: 0.0,
            auto: false,
            rough: Value::Null,
            orient: Value::Null,
            surface: Value::Null,
            grip_length: 15.0,
            return_stock_mesh: false,
            stock_resolution: 0.5,
        }
    }
}

#[derive(Clone, Debug)]
pub struct MillTurnResult {
    pub cl: ClProgram,
    pub summary: Value,
    /// Stock after the operation, in WCS coordinates.
    pub stock_mesh: Option<Mesh>,
    /// Envelope of that stock around the spindle axis.
    pub stock_profile: Option<crate::spun::SpunProfile>,
}

impl MillTurnResult {
    /// `{cl, summary}`, and `stock_mesh` and `stock_profile` when known.
    pub fn to_json(&self) -> Value {
        let mut v = json!({"cl": self.cl, "summary": self.summary});
        if let Some(m) = &self.stock_mesh {
            v["stock_mesh"] = crate::turning::mesh_json(m);
        }
        if let Some(p) = &self.stock_profile {
            v["stock_profile"] = json!(p);
        }
        v
    }
}

struct Ctx<'a> {
    def: &'a MachineDef,
    world: &'a World,
    asm: &'a ToolAssembly,
    cutter: CutterShape,
    p: &'a MillTurnParams,
    /// Stock front face and radius.
    front: f64,
    r_stock: f64,
    warnings: Vec<String>,
    stock: Option<Voxels>,
}

fn merged<T: Default + Serialize + for<'de> Deserialize<'de>>(
    base: T,
    over: &Value,
    what: &str,
) -> Result<T, String> {
    let mut v = serde_json::to_value(base).map_err(|e| e.to_string())?;
    if let (Some(a), Some(b)) = (v.as_object_mut(), over.as_object()) {
        a.extend(b.clone());
    }
    serde_json::from_value(v).map_err(|e| format!("{what}: {e}"))
}

/// Plan a live-tool operation (see [`MODES`]).
pub fn millturn_op(
    def: &MachineDef,
    world: &World,
    tool: u32,
    mode: &str,
    params: &Value,
) -> Result<MillTurnResult, String> {
    let Some(turning) = &def.turning else {
        return Err(format!(
            "{} is not a lathe (its machine file has no [turning] section)",
            def.name
        ));
    };
    if !MODES.contains(&mode) {
        return Err(format!("unknown mode '{mode}' (use {})", MODES.join(", ")));
    }
    let p: MillTurnParams = if params.is_null() {
        MillTurnParams::default()
    } else {
        serde_json::from_value(params.clone()).map_err(|e| format!("bad parameters: {e}"))?
    };
    for (name, x) in [
        ("feed", p.feed),
        ("plunge_feed", p.plunge_feed),
        ("spindle_rpm", p.spindle_rpm),
        ("clearance", p.clearance),
        ("stepdown", p.stepdown),
        ("stock_resolution", p.stock_resolution),
    ] {
        if !x.is_finite() || x <= 0.0 {
            return Err(format!("{name} must be positive"));
        }
    }
    let warnings = crate::turning::unknown_keys::<MillTurnParams>(
        params,
        &["tool", "mode", "name", "dialect", "stock_from_program"],
    );
    if def.wcs_origin.x.abs() > 1e-6 || def.wcs_origin.y.abs() > 1e-6 {
        return Err("part zero (wcs_origin) must lie on the spindle centreline, x = y = 0".into());
    }
    let asm = world
        .tool(tool)
        .ok_or_else(|| format!("tool T{tool} is not in the setup"))?;
    let to_wcs = Iso::translation(-def.wcs_origin);
    let body = |role: Role| -> Mesh {
        let mut m = Mesh::default();
        for (_, b) in world.table_meshes(role) {
            m.append(&b.transformed(&to_wcs));
        }
        m
    };
    let (part, stock) = (body(Role::Part), body(Role::Stock));
    let solid = if stock.is_empty() { &part } else { &stock };
    let (front, r_stock) = if solid.is_empty() {
        (p.z_top.unwrap_or(0.0), p.radius.unwrap_or(0.0))
    } else {
        let r = solid
            .vertices
            .iter()
            .map(|v| v.x.hypot(v.y))
            .fold(0.0, f64::max);
        (solid.aabb().max.z, r)
    };

    if mode == "subspindle_transfer" {
        if !turning.has_sub_spindle {
            return Err(format!("{} has no sub-spindle", def.name));
        }
        return transfer(def, asm, &p, &part, &stock, warnings);
    }
    if !turning.has_live_tooling {
        return Err(format!("{} has no live tooling", def.name));
    }
    if asm.insert().is_some() {
        return Err(format!(
            "T{tool} is a turning tool; {mode} needs a live tool"
        ));
    }
    if mode.starts_with("b_axis") && !def.has_head_rotary() {
        return Err(format!(
            "{mode} needs a tilting head, and {} has none",
            def.name
        ));
    }
    let cutter = asm
        .cutter_shape()
        .ok_or_else(|| format!("tool T{tool} has no cutter section"))?;
    let mut c = Ctx {
        def,
        world,
        asm,
        cutter,
        p: &p,
        front,
        r_stock: p.radius.map_or(r_stock, |r| r.max(r_stock)),
        warnings,
        stock: stock_from_world(world, p.stock_resolution),
    };
    if let Some(m) = asm.def.fixed_mount().filter(|_| !def.has_head_rotary()) {
        let want = if mode.starts_with("axial") {
            ToolMount::Axial
        } else {
            ToolMount::Radial
        };
        if m != want {
            return Err(format!(
                "T{tool} is mounted {m:?} in the setup, but {mode} needs it {want:?}"
            ));
        }
    }
    let (moves, mut summary) = match mode {
        "axial_pocket" => c.axial_pocket()?,
        "axial_contour" => c.axial_contour()?,
        "axial_drill" => c.axial_drill()?,
        "radial_drill" => c.radial_drill()?,
        "radial_slot" => c.radial_slot()?,
        "wrapped_contour" => c.wrapped()?,
        "b_axis_3plus2" => c.tilted()?,
        _ => c.surface()?,
    };
    if !moves.iter().any(|m| matches!(m, ClMove::Feed { .. })) {
        c.warnings.insert(0, format!("{mode}: nothing to cut"));
        return Err(c.warnings.join("; "));
    }
    let moves = c.clear_rapids(moves);
    let (mut rapid, mut cut) = (0.0, 0.0);
    for w in moves.windows(2) {
        let d = w[0].pose().tip.distance(w[1].pose().tip);
        match w[1] {
            ClMove::Rapid { .. } => rapid += d,
            ClMove::Feed { .. } => cut += d,
        }
    }
    summary["mode"] = json!(mode);
    summary["tool"] = json!(tool);
    summary["cut_length_mm"] = json!((cut * 10.0f64).round() / 10.0);
    summary["rapid_length_mm"] = json!((rapid * 10.0f64).round() / 10.0);
    summary["warnings"] = json!(c.warnings);
    let (mut stock_mesh, mut stock_profile) = (None, None);
    if let (true, Some(v)) = (p.return_stock_mesh, &c.stock) {
        let m = v.to_surface_mesh().transformed(&to_wcs);
        stock_profile = spun_profile(&[&m]).ok();
        stock_mesh = Some(m);
    }
    Ok(MillTurnResult {
        cl: program(
            format!("{} T{tool}", mode.replace('_', " ")),
            asm,
            &p,
            moves,
        ),
        summary,
        stock_mesh,
        stock_profile,
    })
}

fn program(name: String, asm: &ToolAssembly, p: &MillTurnParams, moves: Vec<ClMove>) -> ClProgram {
    ClProgram {
        name,
        tool: ClTool {
            number: asm.def.number,
            length: asm.def.gauge_length,
            diameter: Some(asm.cutter_diameter()).filter(|d| *d > 0.0),
        },
        spindle_rpm: Some(p.spindle_rpm),
        coolant: p.coolant,
        turning: Some(TurningCl {
            live: true,
            ..Default::default()
        }),
        moves,
    }
}

/// Moves from a local frame (tool along local Z) into the WCS.
fn place(moves: Vec<ClMove>, f: &Iso) -> Vec<ClMove> {
    let axis = f.apply_vec(Vec3::Z);
    moves
        .into_iter()
        .map(|m| match m {
            ClMove::Rapid { tip, .. } => ClMove::Rapid {
                tip: f.apply_point(tip),
                axis,
            },
            ClMove::Feed { tip, feed, .. } => ClMove::Feed {
                tip: f.apply_point(tip),
                axis,
                feed,
            },
        })
        .collect()
}

fn radial(deg: f64) -> Vec3 {
    let a = deg.to_radians();
    Vec3::new(a.cos(), a.sin(), 0.0)
}

impl Ctx<'_> {
    fn diameter(&self) -> f64 {
        2.0 * self.cutter.radius
    }

    /// Top and bottom of axial work.
    fn axial_range(&self) -> Result<(f64, f64), String> {
        let top = self.p.z_top.unwrap_or(self.front);
        let bottom = self
            .p
            .z_bottom
            .or(self.p.depth.map(|d| top - d))
            .ok_or("give depth or z_bottom")?;
        if bottom >= top {
            return Err(format!("z_bottom ({bottom}) must lie below z_top ({top})"));
        }
        Ok((top, bottom))
    }

    /// Surface radius and depth of radial work.
    fn radial_depth(&self) -> Result<(f64, f64), String> {
        let r = self.p.radius.unwrap_or(self.r_stock);
        let d = self.p.depth.ok_or("give depth")?;
        if r <= 0.0 || d <= 0.0 {
            return Err("radius and depth must be positive".into());
        }
        Ok((r, d))
    }

    fn axial_pocket(&mut self) -> Result<(Vec<ClMove>, Value), String> {
        let (z_top, z_bottom) = self.axial_range()?;
        let p = self.p;
        let boundary = match (&p.flats, p.boundary.is_empty()) {
            (_, false) => p.boundary.clone(),
            (Some(f), _) => polygon(f)?,
            _ => return Err("axial_pocket needs a boundary (or flats)".into()),
        };
        let d = self.diameter();
        let r = if p.adaptive || !p.islands.is_empty() {
            adaptive_2d(
                &boundary,
                &p.islands,
                &Adaptive2dParams {
                    z_top,
                    z_bottom,
                    tool_diameter: d,
                    stepover: p.stepover.unwrap_or(0.2 * d),
                    stepdown: p.stepdown,
                    leave: p.leave,
                    feed: p.feed,
                    plunge_feed: p.plunge_feed,
                    clearance: p.clearance,
                    ..Default::default()
                },
            )
        } else {
            pocket_2d(
                &boundary,
                &PocketParams {
                    z_top,
                    z_bottom,
                    tool_diameter: d,
                    stepover: p.stepover.unwrap_or(0.45 * d),
                    stepdown: p.stepdown,
                    leave: p.leave,
                    feed: p.feed,
                    plunge_feed: p.plunge_feed,
                    clearance: p.clearance,
                },
            )
        };
        self.warnings.extend(r.warnings);
        Ok((
            self.in_front(r.moves),
            json!({"levels": r.levels, "z_top": z_top, "z_bottom": z_bottom}),
        ))
    }

    fn axial_contour(&mut self) -> Result<(Vec<ClMove>, Value), String> {
        let (z_top, z_bottom) = self.axial_range()?;
        let p = self.p;
        let loops = match &p.flats {
            Some(f) if p.loops.is_empty() => vec![polygon(f)?],
            _ if !p.loops.is_empty() => p.loops.clone(),
            _ if !p.boundary.is_empty() => vec![p.boundary.clone()],
            _ => return Err("axial_contour needs loops, a boundary or flats".into()),
        };
        let r = contour_2d(
            &loops,
            &ContourParams {
                z_top,
                z_bottom,
                tool_diameter: self.diameter(),
                stepdown: p.stepdown,
                leave: p.leave,
                side: p.side,
                feed: p.feed,
                plunge_feed: p.plunge_feed,
                clearance: p.clearance,
            },
        );
        self.warnings.extend(r.warnings);
        Ok((
            self.in_front(r.moves),
            json!({"levels": r.levels, "loops": loops.len(), "z_top": z_top, "z_bottom": z_bottom}),
        ))
    }

    fn drill_params(&self) -> DrillParams {
        DrillParams {
            cycle: self.p.cycle,
            peck_depth: self.p.peck,
            clearance: self.p.clearance,
            feed: self.p.plunge_feed,
            spindle_rpm: self.p.spindle_rpm,
            ..Default::default()
        }
    }

    fn axial_drill(&mut self) -> Result<(Vec<ClMove>, Value), String> {
        let (z_top, z_bottom) = self.axial_range()?;
        let mut at: Vec<(f64, f64, f64)> = self
            .p
            .holes
            .iter()
            .map(|h| (h.x, h.y, h.depth.map_or(z_bottom, |d| z_top - d)))
            .collect();
        if let Some(b) = &self.p.bolt_circle {
            for i in 0..b.count {
                let a = b.start_angle_deg + 360.0 * f64::from(i) / f64::from(b.count.max(1));
                let d = radial(a) * (b.diameter / 2.0);
                at.push((d.x, d.y, z_bottom));
            }
        }
        if at.is_empty() {
            return Err("axial_drill needs holes or a bolt_circle".into());
        }
        let holes: Vec<HoleSpec> = at
            .iter()
            .map(|&(x, y, z)| self.hole(x, y, z_top, z))
            .collect();
        let r = drill_holes(&holes, &self.drill_params());
        self.warnings.extend(r.warnings);
        Ok((
            self.in_front(r.moves),
            json!({"holes": holes.len(), "z_top": z_top, "z_bottom": z_bottom}),
        ))
    }

    fn hole(&self, x: f64, y: f64, z_top: f64, z_bottom: f64) -> HoleSpec {
        HoleSpec {
            x,
            y,
            z_top,
            z_bottom,
            diameter_mm: self.diameter(),
            pitch_mm: None,
            label: None,
        }
    }

    /// Axial work starts and ends in front of the stock.
    fn in_front(&self, mut moves: Vec<ClMove>) -> Vec<ClMove> {
        let z = self.front + self.p.clearance + 2.0;
        for first in [true, false] {
            let m = if first { moves.first() } else { moves.last() };
            if let Some(tip) = m.map(|m| m.pose().tip) {
                let r = ClMove::Rapid {
                    tip: Vec3::new(tip.x, tip.y, z.max(tip.z)),
                    axis: Vec3::Z,
                };
                if first {
                    moves.insert(0, r);
                } else {
                    moves.push(r);
                }
            }
        }
        moves
    }

    /// Put a flat radial layout (x along the spindle, y sideways, z radius)
    /// on the part at C angle `deg`.
    fn on_side(&mut self, moves: Vec<ClMove>, deg: f64, r_top: f64) -> Vec<ClMove> {
        let a = radial(deg);
        let has_y = !self.def.y_locked() || self.def.has_head_rotary();
        if has_y {
            let f = Iso {
                r: Mat3::from_cols(Vec3::Z, a.cross(Vec3::Z), a),
                t: Vec3::ZERO,
            };
            return place(moves, &f);
        }
        let bend = |tip: Vec3| -> (Vec3, Vec3) {
            let b = radial(deg - (tip.y / r_top).to_degrees());
            (Vec3::new(b.x * tip.z, b.y * tip.z, tip.x), b)
        };
        let mut out: Vec<ClMove> = Vec::with_capacity(moves.len());
        let mut prev: Option<Vec3> = None;
        let mut sideways = false;
        for m in moves {
            let to = m.pose().tip;
            // Keep turning moves short enough to follow the cylinder.
            let n = prev.map_or(1, |p| {
                (((to.y - p.y) / r_top).to_degrees().abs() / 2.0)
                    .ceil()
                    .max(1.0) as usize
            });
            sideways |= to.y.abs() > 1e-6;
            for i in 1..=n {
                let t = prev.map_or(to, |p| p.lerp(to, i as f64 / n as f64));
                let (tip, axis) = bend(t);
                out.push(match m {
                    ClMove::Rapid { .. } => ClMove::Rapid { tip, axis },
                    ClMove::Feed { feed, .. } => ClMove::Feed { tip, axis, feed },
                });
            }
            prev = Some(to);
        }
        if sideways {
            let w = "the machine has no Y axis: sideways motion is done by turning C, so walls across the spindle point at the centreline instead of being parallel".to_string();
            if !self.warnings.contains(&w) {
                self.warnings.push(w);
            }
        }
        out
    }

    /// Radius for moving around the part.
    fn r_safe(&self) -> f64 {
        self.r_stock + self.p.clearance
    }

    /// Chain placed features, turning the part at a safe radius in between.
    fn link(&self, out: &mut Vec<ClMove>, next: Vec<ClMove>) {
        let up = |m: &ClMove| {
            let q = m.pose();
            let h = self.r_safe() + 1.0 - q.tip.dot(q.axis);
            Pose {
                tip: q.tip + q.axis * h.max(0.0),
                axis: q.axis,
            }
        };
        let (Some(a), Some(b)) = (next.first().map(up), next.last().map(up)) else {
            return;
        };
        let rapid = |q: Pose| ClMove::Rapid {
            tip: q.tip,
            axis: q.axis,
        };
        if let Some(p) = out.last().map(ClMove::pose) {
            // Around the part in steps, so the chords stay outside it.
            let (from, to) = (p.axis.y.atan2(p.axis.x), a.axis.y.atan2(a.axis.x));
            let turn = crate::kinematics::normalize_deg((to - from).to_degrees());
            let n = (turn.abs() / 5.0).ceil().max(1.0) as usize;
            let along_p = p.tip - p.axis * p.tip.dot(p.axis);
            let along_a = a.tip - a.axis * a.tip.dot(a.axis);
            for i in 1..n {
                let t = i as f64 / n as f64;
                let d = radial(from.to_degrees() + turn * t);
                out.push(rapid(Pose {
                    tip: along_p.lerp(along_a, t) + d * (self.r_safe() + 1.0),
                    axis: d,
                }));
            }
        }
        out.push(rapid(a));
        out.extend(next);
        out.push(rapid(b));
    }

    fn radial_drill(&mut self) -> Result<(Vec<ClMove>, Value), String> {
        let (r, depth) = self.radial_depth()?;
        let n = self.p.count.max(1);
        let mut at: Vec<(f64, f64, f64, f64)> = Vec::new();
        for h in &self.p.holes {
            for i in 0..n {
                let a = self.p.angle_deg + h.angle_deg + 360.0 * f64::from(i) / f64::from(n);
                at.push((h.z, h.y, a, h.depth.unwrap_or(depth)));
            }
        }
        if at.is_empty() {
            return Err("radial_drill needs holes, each with z and angle_deg".into());
        }
        let mut out = Vec::new();
        for &(z, y, a, d) in &at {
            let hole = self.hole(z, y, r, r - d);
            let res = drill_holes(&[hole], &self.drill_params());
            self.warnings.extend(res.warnings);
            let placed = self.on_side(res.moves, a, r);
            self.link(&mut out, placed);
        }
        Ok((out, json!({"holes": at.len(), "radius": r, "depth": depth})))
    }

    fn radial_slot(&mut self) -> Result<(Vec<ClMove>, Value), String> {
        let (r, depth) = self.radial_depth()?;
        let p = self.p;
        let path = match (p.path.len(), p.z_start, p.z_end) {
            (2.., _, _) => p.path.clone(),
            (_, Some(a), Some(b)) => vec![[a, 0.0], [b, 0.0]],
            _ => return Err("radial_slot needs path, or z_start and z_end".into()),
        };
        let d = self.diameter();
        let width = p.width.unwrap_or(d);
        if width < d - 1e-3 {
            return Err(format!(
                "a {d:.2} mm cutter does not fit a {width:.2} mm slot"
            ));
        }
        let open = path[0][0] > self.front - self.cutter.radius;
        let (moves, style) = if width < d * 1.05 {
            (self.plain_slot(&path, r, depth, open), "plain")
        } else {
            let s = trochoidal_slot(
                &path,
                &SlotParams {
                    cutter: self.cutter,
                    width,
                    z_top: r,
                    z_bottom: r - depth,
                    stepdown: p.stepdown,
                    pitch: p.stepover.unwrap_or(0.1 * d),
                    leave: p.leave,
                    feed: p.feed,
                    return_feed: 2.0 * p.feed,
                    open_start: open,
                    clearance: p.clearance,
                    ..Default::default()
                },
            );
            self.warnings.extend(s.warnings);
            (s.moves, "trochoidal")
        };
        let n = p.count.max(1);
        let mut out = Vec::new();
        for i in 0..n {
            let a = p.angle_deg + 360.0 * f64::from(i) / f64::from(n);
            let placed = self.on_side(moves.clone(), a, r);
            self.link(&mut out, placed);
        }
        Ok((
            out,
            json!({"slots": n, "radius": r, "depth": depth, "width": width, "style": style}),
        ))
    }

    /// Full-width slot, back and forth, ramping into each level.
    fn plain_slot(&self, path: &[[f64; 2]], r: f64, depth: f64, open: bool) -> Vec<ClMove> {
        let p = self.p;
        let n = (depth / p.stepdown - 1e-6).ceil().max(1.0) as usize;
        let tip = |q: [f64; 2], z: f64| Vec3::new(q[0], q[1], z);
        let axis = Vec3::Z;
        let mut pts = path.to_vec();
        let mut from = pts[0];
        if open {
            // Start beside the end face.
            from[0] += self.cutter.radius + 1.0;
            pts.insert(0, from);
        }
        let mut out = vec![ClMove::Rapid {
            tip: tip(from, r + p.clearance),
            axis,
        }];
        out.push(ClMove::Rapid {
            tip: tip(from, r + 0.5),
            axis,
        });
        let mut z0 = r + 0.5;
        for k in 1..=n {
            let z = r - depth * k as f64 / n as f64;
            if open && k % 2 == 1 {
                out.push(ClMove::Feed {
                    tip: tip(pts[0], z),
                    axis,
                    feed: p.feed,
                });
            } else {
                // Ramp along the first segment and come back.
                let (a, b) = (pts[0], pts[1]);
                let l = (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-9);
                let s = ((z0 - z) / 5f64.to_radians().tan() / 2.0 / l).min(1.0);
                let m = [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s];
                for (q, h) in [(m, 0.5 * (z0 + z)), (a, z)] {
                    out.push(ClMove::Feed {
                        tip: tip(q, h),
                        axis,
                        feed: p.plunge_feed,
                    });
                }
            }
            for &q in &pts[1..] {
                out.push(ClMove::Feed {
                    tip: tip(q, z),
                    axis,
                    feed: p.feed,
                });
            }
            pts.reverse();
            z0 = z;
        }
        out.push(ClMove::Rapid {
            tip: tip(pts[0], r + p.clearance),
            axis,
        });
        out
    }

    fn wrapped(&mut self) -> Result<(Vec<ClMove>, Value), String> {
        let (r, depth) = self.radial_depth()?;
        let p = self.p;
        if p.paths.is_empty() {
            return Err("wrapped_contour needs paths of [z, arc length] points".into());
        }
        let n = p.count.max(1);
        let mut paths = Vec::new();
        for i in 0..n {
            let turn = p.angle_deg + 360.0 * f64::from(i) / f64::from(n);
            for q in &p.paths {
                paths.push(
                    q.iter()
                        .map(|&[z, v]| {
                            let a = if p.degrees { v } else { (v / r).to_degrees() };
                            [z, (a + turn).to_radians() * r]
                        })
                        .collect::<Vec<_>>(),
                );
            }
        }
        let f = RotaryFrame::new(self.def.wcs_origin, Vec3::Z, Vec3::X);
        let levels = (depth / p.stepdown - 1e-6).ceil().max(1.0) as usize;
        let mut out: Vec<ClMove> = Vec::new();
        let clearance = self.r_safe() - r;
        for q in &paths {
            for k in 1..=levels {
                let d = depth * k as f64 / levels as f64;
                let m = wrap(
                    std::slice::from_ref(q),
                    &f,
                    self.def.wcs_origin,
                    r,
                    d,
                    0.5,
                    p.feed,
                    clearance,
                );
                self.link(&mut out, m);
            }
        }
        Ok((
            out,
            json!({"paths": paths.len(), "levels": levels, "radius": r, "depth": depth}),
        ))
    }

    fn tool_axis(&self) -> Result<Vec3, String> {
        match (self.p.axis, self.p.b_deg) {
            (Some(a), _) => a.normalized().ok_or_else(|| "axis is zero".into()),
            (_, Some(b)) => {
                let b = b.to_radians();
                Ok(radial(self.p.c_deg) * b.sin() + Vec3::Z * b.cos())
            }
            _ => Err("give axis, or b_deg (and c_deg)".into()),
        }
    }

    fn kin(&self) -> Result<Kinematics, String> {
        Kinematics::new(self.def.clone(), self.asm.def.gauge_length).map_err(|e| e.to_string())
    }

    fn tilted(&mut self) -> Result<(Vec<ClMove>, Value), String> {
        let kin = self.kin()?;
        let p = self.p;
        let origin = self.def.wcs_origin;
        if !p.holes.is_empty() {
            let axis = self.tool_axis()?;
            let depth = p.depth;
            let mut out: Vec<ClMove> = Vec::new();
            for h in &p.holes {
                let d = h.depth.or(depth).ok_or("give depth for the holes")?;
                let r = drill_holes(&[self.hole(0.0, 0.0, 0.0, -d)], &self.drill_params());
                let f = machining_frame(Vec3::new(h.x, h.y, h.z), axis);
                let placed = place(r.moves, &f);
                // Out to where the tool clears the stock, along its axis.
                let far = self.r_stock.hypot(self.front.max(0.0)) + self.p.clearance + 10.0;
                let lift = |m: &ClMove| {
                    let t = m.pose().tip;
                    ClMove::Rapid {
                        tip: t + axis * (far - t.dot(axis)).max(0.0),
                        axis,
                    }
                };
                out.push(lift(&placed[0]));
                let last = lift(&placed[placed.len() - 1]);
                out.extend(placed);
                out.push(last);
            }
            return Ok((
                out,
                json!({"holes": p.holes.len(), "axis": [axis.x, axis.y, axis.z]}),
            ));
        }
        let parts: Vec<Mesh> = self
            .world
            .table_meshes(Role::Part)
            .iter()
            .map(|(_, m)| (*m).clone())
            .collect();
        if parts.is_empty() {
            return Err("b_axis_3plus2 roughing needs a part body (or give holes)".into());
        }
        let refs: Vec<&Mesh> = parts.iter().collect();
        let d = self.diameter();
        let base = RoughParams {
            stepdown: p.stepdown,
            stepover: p.stepover.unwrap_or(0.15 * d),
            feed: p.feed,
            plunge_feed: p.plunge_feed,
            link_feed: 2.0 * p.feed,
            clearance: p.clearance,
            ..Default::default()
        };
        let mut rp: RoughParams = merged(base, &p.rough, "rough")?;
        rp.cutter = self.cutter;
        let mut stock = stock_from_world(self.world, rp.resolution)
            .ok_or("b_axis_3plus2 roughing needs a stock body")?;
        if p.auto {
            let mut orient: OrientOptions = merged(OrientOptions::default(), &p.orient, "orient")?;
            orient.tool = Some(self.asm.def.number);
            let ap = AutoRoughParams { rough: rp, orient };
            let r = auto_rough(&refs, &mut stock, &kin, Some(self.world), origin, &ap);
            for s in &r.setups {
                self.warnings.extend(s.warnings.clone());
            }
            let axes: Vec<_> = r.setups.iter().map(|s| s.orientation.axis).collect();
            return Ok((
                r.moves,
                json!({"summary": r.summary, "axes": axes, "removed_mm3": r.removed_mm3.round()}),
            ));
        }
        let axis = self.tool_axis()?;
        let sol = kin
            .inverse(
                &Pose {
                    tip: Vec3::ZERO,
                    axis,
                },
                None,
            )
            .map_err(|e| format!("the head cannot reach axis {axis:?}: {e}"))?;
        let obstacles = self.world.setup_obstacles(&kin, &sol.joints);
        let obs: Vec<&Mesh> = obstacles.iter().collect();
        let sections = self.world.head_sections(&kin, Some(self.asm.def.number));
        let f = machining_frame(origin, axis);
        let r = rough_with(&refs, &obs, &sections, &mut stock, &f, origin, &rp);
        self.warnings.extend(r.warnings);
        Ok((
            r.moves,
            json!({
                "axis": [axis.x, axis.y, axis.z],
                "levels": r.levels.len(),
                "removed_mm3": r.removed_mm3.round(),
            }),
        ))
    }

    fn surface(&mut self) -> Result<(Vec<ClMove>, Value), String> {
        let kin = self.kin()?;
        let parts: Vec<Mesh> = self
            .world
            .table_meshes(Role::Part)
            .iter()
            .map(|(_, m)| (*m).clone())
            .collect();
        if parts.is_empty() {
            return Err("b_axis_surface needs a part body".into());
        }
        let p = self.p;
        let base = SurfaceParams {
            feed: p.feed,
            clearance: p.clearance.max(5.0),
            leave: p.leave,
            stepover: p.stepover.unwrap_or(0.5),
            projection: self.tool_axis().unwrap_or(Vec3::X),
            ..Default::default()
        };
        let mut sp: SurfaceParams = merged(base, &p.surface, "surface")?;
        sp.cutter = self.cutter;
        let refs: Vec<&Mesh> = parts.iter().collect();
        let r = surface_finish(
            &refs,
            &kin,
            Some(self.world),
            Some(self.asm.def.number),
            self.def.wcs_origin,
            &sp,
        );
        self.warnings.extend(r.warnings);
        Ok((
            r.moves,
            json!({
                "summary": r.summary, "points": r.points, "adjusted": r.adjusted,
                "skipped": r.skipped, "max_axis_step_deg": r.max_axis_step_deg,
            }),
        ))
    }

    /// Carry the cuts into the stock, and turn rapids that would touch it
    /// into feed moves (the 2D strategies assume a level starts in the open).
    fn clear_rapids(&mut self, moves: Vec<ClMove>) -> Vec<ClMove> {
        let Some(mut stock) = self.stock.take() else {
            return moves;
        };
        let o = self.def.wcs_origin;
        let mut pieces = self.asm.form_sections();
        if pieces.is_empty() {
            pieces.push((0.0, self.cutter));
        }
        let mut out = Vec::with_capacity(moves.len());
        let mut prev: Option<Pose> = None;
        let mut slowed = 0;
        for m in moves {
            let q = m.pose();
            let to = Pose {
                tip: q.tip + o,
                axis: q.axis,
            };
            let mut keep = m;
            if let Some(a) = prev {
                let at = |p: &Pose, z: f64| Pose {
                    tip: p.tip + p.axis * z,
                    axis: p.axis,
                };
                let rapid = matches!(keep, ClMove::Rapid { .. });
                let hit = rapid
                    && pieces
                        .iter()
                        .any(|(z, c)| stock.sweep_hits(&at(&a, *z), &at(&to, *z), c).is_some());
                if hit {
                    slowed += 1;
                    keep = ClMove::Feed {
                        tip: q.tip,
                        axis: q.axis,
                        feed: self.p.plunge_feed,
                    };
                }
                if hit || !rapid {
                    for (z, c) in &pieces {
                        stock.sweep(&at(&a, *z), &at(&to, *z), c);
                    }
                }
            }
            prev = Some(to);
            out.push(keep);
        }
        if slowed > 0 {
            self.warnings.push(format!(
                "{slowed} positioning moves pass through material and were made feed moves"
            ));
        }
        self.stock = Some(stock);
        out
    }
}

fn polygon(f: &Flats) -> Result<Vec<[f64; 2]>, String> {
    if f.sides < 2 || f.across_flats <= 0.0 {
        return Err("flats needs at least 2 sides and a positive across_flats".into());
    }
    let h = f.across_flats / 2.0;
    if f.sides == 2 {
        return Err("two flats are milled as two radial slots or with loops".into());
    }
    let n = f64::from(f.sides);
    let r = h / (std::f64::consts::PI / n).cos();
    Ok((0..f.sides)
        .map(|i| {
            let a = radial(f.angle_deg + 360.0 * (f64::from(i) + 0.5) / n) * r;
            [a.x, a.y]
        })
        .collect())
}

/// Hand the part over to the sub-spindle. The machine-specific transfer
/// sequence is the builder's macro; Pat parks the turret and returns the
/// setup for the second side: bodies and profile turned end for end about Y,
/// with part zero on the former back face.
fn transfer(
    def: &MachineDef,
    asm: &ToolAssembly,
    p: &MillTurnParams,
    part: &Mesh,
    stock: &Mesh,
    mut warnings: Vec<String>,
) -> Result<MillTurnResult, String> {
    if part.is_empty() && stock.is_empty() {
        return Err("subspindle_transfer needs a part or stock body".into());
    }
    let solid = if stock.is_empty() { part } else { stock };
    let b = solid.aabb();
    let back = if part.is_empty() {
        b.min.z
    } else {
        part.aabb().min.z
    };
    let length = b.max.z - back;
    if p.grip_length <= 0.0 || p.grip_length >= length {
        return Err(format!(
            "grip_length must be between 0 and the part's length, {length:.1} mm"
        ));
    }
    let flip = |m: &Mesh| Mesh {
        vertices: m
            .vertices
            .iter()
            .map(|v| Vec3::new(-v.x, v.y, back - v.z))
            .collect(),
        triangles: m.triangles.clone(),
    };
    let (part2, stock2) = (flip(part), flip(solid));
    let profile = spun_profile(&[&stock2])?;
    let part_profile = if part.is_empty() {
        None
    } else {
        Some(spun_profile(&[&part2])?)
    };
    warnings.push(
        "the handover itself is not simulated: run the machine builder's transfer macro between the two programs"
            .into(),
    );
    // Turret out of the way: beside the part, then in front of it.
    let axis = match asm.def.fixed_mount() {
        Some(ToolMount::Axial) => Vec3::Z,
        _ => Vec3::X,
    };
    let r = solid
        .vertices
        .iter()
        .map(|v| v.x.hypot(v.y))
        .fold(0.0, f64::max)
        + 50.0;
    let kin = Kinematics::new(
        def.with_tool_mount(if axis == Vec3::Z {
            ToolMount::Axial
        } else {
            ToolMount::Radial
        }),
        asm.def.gauge_length,
    )
    .map_err(|e| e.to_string())?;
    let park = Vec3::new(r, 0.0, b.max.z + 20.0);
    kin.inverse_turn(&Pose { tip: park, axis }, None)
        .map_err(|e| format!("the turret cannot park at X{r:.0}: {e}"))?;
    let moves = vec![ClMove::Rapid { tip: park, axis }];
    let body = |name: &str, role: &str, m: &Mesh| {
        json!({
            "name": name, "role": role,
            "shape": {"type": "mesh", "vertices": m.vertices, "indices": m.triangles},
        })
    };
    let mut bodies = vec![body("stock", "stock", &stock2)];
    if !part.is_empty() {
        bodies.insert(0, body("part", "part", &part2));
    }
    let grip_z = b.max.z - p.grip_length;
    let summary = json!({
        "mode": "subspindle_transfer",
        "simulated": false,
        "pickup_z": grip_z,
        "grip_length_mm": p.grip_length,
        "second_side": {
            "bodies": bodies,
            "part_profile": part_profile,
            "stock_profile": profile,
            // Where the sub-spindle's chuck face sits in the new part zero.
            "chuck_z_mm": back - grip_z,
            "transform": "x' = -x, y' = y, z' = z_back - z",
            "z_back": back,
        },
        "sequence": [
            "park the turret (this program)",
            "synchronise the spindles and bring the sub-spindle to pickup_z",
            "clamp the sub-spindle, open the main chuck (or part off)",
            "retract the sub-spindle and run the second side",
        ],
        "warnings": warnings,
    });
    let mut cl = program("sub-spindle transfer".into(), asm, p, moves);
    // Parking neither turns the work nor drives a tool.
    cl.coolant = false;
    Ok(MillTurnResult {
        cl,
        summary,
        stock_mesh: p.return_stock_mesh.then_some(stock2),
        stock_profile: Some(profile),
    })
}
