//! Lathe turning: facing, roughing, finishing, grooving and parting,
//! single-point threading, and centreline drilling and boring.
//!
//! Every operation works from the part's spun profile ([`crate::spun`]) and
//! produces a [`ClProgram`] whose tips are the tool's control point (see
//! [`crate::insert`]) in the WCS, on the +X side at Y = 0.
//!
//! **Tool compensation and clearance.** In the plane of the spindle the tool
//! is a set of convex outlines (insert, and holder with a margin) and the part
//! is a profile P(u). The lowest safe height of the control point at u is
//!
//! ```text
//! limit(u) = max over outlines, over a:  P(u + a) − lower(a)
//! ```
//!
//! where `lower` is the outline's lower edge. Both are piecewise linear, so
//! the maximum is found exactly from their corners. This one function gives
//! nose-radius compensation, keeps the trailing edge off the material behind
//! a shoulder (the insert's "shadow"), and keeps the holder clear. Roughing
//! cuts levels down to it and finishing follows it. Material the tool cannot
//! reach is left standing and reported.
//!
//! The plan is checked as it is built against [`TurnStock2D`]: rapids that
//! would touch material become feed moves, and passes through air are left
//! out.

use crate::collision::{Outline, Role, SceneDef, ToolAssembly, World};
use crate::geom::Mesh;
use crate::insert::{lower_chain, swept, Insert, InsertKind, Side};
use crate::kinematics::Kinematics;
use crate::machine::{MachineDef, ToolMount};
use crate::math::{Iso, Vec3};
use crate::plan::stock_from_world;
use crate::post::{css_rpm, ClMove, ClProgram, ClTool, ThreadSpec, TurningCl};
use crate::spun::{align_axis, eval, simplify, spun_profile, SpunProfile, TurnStock2D, SLICE};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

/// Height that stands for "blocked" in a profile.
const WALL: f64 = 1e4;
/// Room kept between holder and part while planning (mm).
const HOLDER_MARGIN: f64 = 0.3;
/// Room kept between the tool and the chuck face (mm).
const CHUCK_CLEARANCE: f64 = 1.0;

/// Names accepted by [`run_op`].
pub const OPS: [&str; 6] = [
    "turn_face",
    "turn_rough",
    "turn_finish",
    "turn_groove",
    "turn_thread",
    "turn_drill",
];

/// Parameters of all turning operations; each uses the ones that apply.
/// Lengths in mm, Z in the WCS.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct TurnParams {
    /// "od", "id" or (grooving) "face". Default: from the tool.
    pub mode: Option<String>,
    /// Depth per pass: radial in roughing, axial in facing.
    #[serde(alias = "doc", alias = "doc_mm", alias = "depth_of_cut")]
    pub stepdown: f64,
    /// Feed per revolution.
    #[serde(alias = "feed_mm_rev", alias = "feed_per_rev")]
    pub feed: Option<f64>,
    #[serde(alias = "finish_feed_mm_rev")]
    pub finish_feed: Option<f64>,
    /// Constant surface speed (m/min).
    #[serde(alias = "vc_m_min", alias = "surface_speed_m_min")]
    pub css_m_min: Option<f64>,
    /// Fixed speed instead of constant surface speed.
    #[serde(alias = "spindle_rpm")]
    pub rpm: Option<f64>,
    /// Speed limit (G50). Default: the machine's.
    pub max_rpm: Option<f64>,
    pub spindle_reverse: bool,
    pub coolant: bool,
    pub clearance: f64,
    /// Radial stock to leave.
    #[serde(alias = "u_leave")]
    pub u_leave_r: f64,
    /// Axial stock to leave on faces.
    #[serde(alias = "w_leave")]
    pub w_leave_z: f64,
    /// Front (+Z) and back (-Z) limits of the cut. For a groove, its walls.
    pub z_start: Option<f64>,
    pub z_end: Option<f64>,
    /// Follow the profile once after the roughing levels.
    pub semi_finish: bool,
    /// Radius of the finishing lead-in and lead-out arcs.
    pub lead_radius: f64,
    pub spring_passes: u32,

    /// Explicit profiles as [z, r] points, instead of the scene's part.
    pub od_profile: Vec<[f64; 2]>,
    pub id_profile: Vec<[f64; 2]>,
    /// Round stock, instead of the scene's.
    pub stock_od_mm: Option<f64>,
    pub stock_id_mm: Option<f64>,
    pub stock_z_min_mm: Option<f64>,
    pub stock_z_max_mm: Option<f64>,
    /// Chuck face in the WCS, instead of the machine's.
    pub chuck_z_mm: Option<f64>,

    /// Groove bottom diameter (od, id) or floor Z (`bottom_z`, face).
    #[serde(alias = "bottom_diameter_mm")]
    pub bottom_diameter: Option<f64>,
    pub bottom_z: Option<f64>,
    /// Face groove walls.
    pub inner_diameter: Option<f64>,
    pub outer_diameter: Option<f64>,
    #[serde(alias = "peck_mm")]
    pub peck: Option<f64>,
    pub dwell_s: f64,
    /// Cut the part off at `z_end` (default: the part's back face).
    pub part_off: bool,
    /// Chamfer on the parted edge.
    #[serde(alias = "chamfer_mm")]
    pub chamfer: f64,

    #[serde(alias = "pitch_mm", alias = "thread_pitch_mm")]
    pub pitch: Option<f64>,
    pub tpi: Option<f64>,
    pub starts: u32,
    /// Thread: diameter of the surface being threaded (major outside, minor
    /// bore inside) at the thread's front end. Boring: bore diameter.
    #[serde(alias = "diameter_mm")]
    pub diameter: Option<f64>,
    /// Radial thread depth.
    #[serde(alias = "thread_depth_mm")]
    pub thread_depth: Option<f64>,
    pub first_depth: Option<f64>,
    pub min_depth: f64,
    pub finish_allowance: f64,
    pub finish_passes: u32,
    pub infeed_deg: f64,
    /// Tapered pipe thread (1:16 on diameter).
    pub npt: bool,
    /// Any taper, as the change in diameter per length along -Z.
    pub taper: Option<f64>,

    /// Drilling: "spot", "drill", "peck", "chip_break" or "bore".
    pub cycle: Option<String>,
    #[serde(alias = "depth_mm")]
    pub depth: Option<f64>,

    pub return_stock_mesh: bool,
    pub stock_resolution: f64,
}

impl Default for TurnParams {
    fn default() -> Self {
        TurnParams {
            mode: None,
            stepdown: 1.5,
            feed: None,
            finish_feed: None,
            css_m_min: None,
            rpm: None,
            max_rpm: None,
            spindle_reverse: false,
            coolant: true,
            clearance: 2.0,
            u_leave_r: 0.25,
            w_leave_z: 0.1,
            z_start: None,
            z_end: None,
            semi_finish: true,
            lead_radius: 1.0,
            spring_passes: 0,
            od_profile: vec![],
            id_profile: vec![],
            stock_od_mm: None,
            stock_id_mm: None,
            stock_z_min_mm: None,
            stock_z_max_mm: None,
            chuck_z_mm: None,
            bottom_diameter: None,
            bottom_z: None,
            inner_diameter: None,
            outer_diameter: None,
            peck: None,
            dwell_s: 0.0,
            part_off: false,
            chamfer: 0.0,
            pitch: None,
            tpi: None,
            starts: 1,
            diameter: None,
            thread_depth: None,
            first_depth: None,
            min_depth: 0.05,
            finish_allowance: 0.05,
            finish_passes: 1,
            infeed_deg: 29.5,
            npt: false,
            taper: None,
            cycle: None,
            depth: None,
            return_stock_mesh: false,
            stock_resolution: 0.5,
        }
    }
}

/// Parameter names that `T` does not know, so typing errors show up.
pub(crate) fn unknown_keys<T: Serialize + Default>(v: &Value, aliases: &[&str]) -> Vec<String> {
    let known = serde_json::to_value(T::default()).unwrap_or_default();
    v.as_object()
        .into_iter()
        .flatten()
        .map(|(k, _)| k)
        .filter(|k| known.get(k).is_none() && !aliases.contains(&k.as_str()))
        .map(|k| format!("unknown parameter '{k}' was ignored"))
        .collect()
}

const ALIASES: [&str; 24] = [
    "doc",
    "doc_mm",
    "depth_of_cut",
    "feed_mm_rev",
    "feed_per_rev",
    "finish_feed_mm_rev",
    "vc_m_min",
    "surface_speed_m_min",
    "spindle_rpm",
    "u_leave",
    "w_leave",
    "bottom_diameter_mm",
    "peck_mm",
    "chamfer_mm",
    "pitch_mm",
    "thread_pitch_mm",
    "diameter_mm",
    "thread_depth_mm",
    "depth_mm",
    "name",
    "tool",
    "op",
    "dialect",
    "stock_from_program",
];

impl TurnParams {
    /// Parse JSON parameters, returning warnings for unknown names.
    pub fn from_value(v: &Value) -> Result<(TurnParams, Vec<String>), String> {
        if v.is_null() {
            return Ok((TurnParams::default(), vec![]));
        }
        let p: TurnParams =
            serde_json::from_value(v.clone()).map_err(|e| format!("bad parameters: {e}"))?;
        for (name, x) in [
            ("stepdown", Some(p.stepdown)),
            ("feed", p.feed),
            ("finish_feed", p.finish_feed),
            ("css_m_min", p.css_m_min),
            ("rpm", p.rpm),
            ("max_rpm", p.max_rpm),
            ("peck", p.peck),
            ("pitch", p.pitch),
            ("tpi", p.tpi),
            ("diameter", p.diameter),
            ("depth", p.depth),
            ("thread_depth", p.thread_depth),
            ("first_depth", p.first_depth),
            ("clearance", Some(p.clearance)),
            ("stock_resolution", Some(p.stock_resolution)),
        ] {
            if x.is_some_and(|x| !x.is_finite() || x <= 0.0) {
                return Err(format!("{name} must be positive"));
            }
        }
        for (name, x) in [
            ("u_leave_r", p.u_leave_r),
            ("w_leave_z", p.w_leave_z),
            ("lead_radius", p.lead_radius),
            ("dwell_s", p.dwell_s),
            ("chamfer", p.chamfer),
            ("min_depth", p.min_depth),
            ("finish_allowance", p.finish_allowance),
        ] {
            if !x.is_finite() || x < 0.0 {
                return Err(format!("{name} must not be negative"));
            }
        }
        if !(0.0..45.0).contains(&p.infeed_deg) {
            return Err("infeed_deg must be between 0 and 45".into());
        }
        Ok((p, unknown_keys::<TurnParams>(v, &ALIASES)))
    }
}

/// What an operation works on.
struct Job {
    def: MachineDef,
    part: Option<SpunProfile>,
    stock: SpunProfile,
    chuck: Option<f64>,
    asm: ToolAssembly,
    warnings: Vec<String>,
}

#[derive(Clone, Debug)]
pub struct TurnResult {
    pub cl: ClProgram,
    pub summary: Value,
    /// Stock after the operation.
    pub stock: TurnStock2D,
    pub stock_profile: SpunProfile,
    /// Stock after the operation, in WCS coordinates.
    pub stock_mesh: Option<Mesh>,
}

pub(crate) fn mesh_json(m: &Mesh) -> Value {
    json!({"vertices": m.vertices, "indices": m.triangles})
}

impl TurnResult {
    /// `{cl, summary, stock_profile}`, and `stock_mesh` when it was asked for.
    pub fn to_json(&self) -> Value {
        let mut v = json!({
            "cl": self.cl, "summary": self.summary, "stock_profile": self.stock_profile,
        });
        if let Some(m) = &self.stock_mesh {
            v["stock_mesh"] = mesh_json(m);
        }
        v
    }
}

/// Spun profile of the bodies with a role, in the WCS.
fn scene_profile(world: &World, origin: Vec3, role: Role) -> Result<Option<SpunProfile>, String> {
    let to_wcs = Iso::translation(-origin);
    let m: Vec<Mesh> = world
        .table_meshes(role)
        .iter()
        .map(|(_, m)| m.transformed(&to_wcs))
        .collect();
    if m.is_empty() {
        return Ok(None);
    }
    spun_profile(&m.iter().collect::<Vec<_>>()).map(Some)
}

/// JSON front end for [`spun_profile`]. Uses, in this order: `od_profile` /
/// `id_profile`; `mesh` ({vertices, indices} or {vertices, triangles}, with
/// an optional turning `axis`); the scene's part bodies.
pub fn profile_op(
    def: Option<&MachineDef>,
    world: Option<&World>,
    params: &Value,
) -> Result<Value, String> {
    let list = |k: &str| -> Result<Vec<[f64; 2]>, String> {
        params
            .get(k)
            .filter(|v| !v.is_null())
            .map_or(Ok(vec![]), |v| {
                serde_json::from_value(v.clone()).map_err(|e| format!("{k}: {e}"))
            })
    };
    let (od, id) = (list("od_profile")?, list("id_profile")?);
    let origin = def.map_or(Vec3::ZERO, |d| d.wcs_origin);
    let p = if !od.is_empty() {
        SpunProfile::from_profiles(&od, &id)?
    } else if let Some(m) = params.get("mesh").filter(|m| !m.is_null()) {
        let get = |a: &str, b: &str| m.get(a).or_else(|| m.get(b)).cloned().unwrap_or_default();
        let mesh = Mesh {
            vertices: serde_json::from_value(get("vertices", "positions"))
                .map_err(|e| format!("mesh.vertices: {e}"))?,
            triangles: serde_json::from_value(get("indices", "triangles"))
                .map_err(|e| format!("mesh.indices: {e}"))?,
        };
        let n = mesh.vertices.len() as u32;
        if mesh.triangles.iter().flatten().any(|&i| i >= n) {
            return Err("mesh.indices refers to vertices that do not exist".into());
        }
        let axis = params.get("axis").and_then(Value::as_str).unwrap_or("Z");
        spun_profile(&[&align_axis(&mesh, axis)?])?
    } else {
        world
            .map(|w| scene_profile(w, origin, Role::Part))
            .transpose()?
            .flatten()
            .ok_or("give od_profile, a mesh, or a scene with a part body")?
    };
    let mut v = serde_json::to_value(&p).map_err(|e| e.to_string())?;
    v["z_min_mm"] = json!(p.z_min);
    v["z_max_mm"] = json!(p.z_max);
    v["r_max_mm"] = json!(p.r_max);
    if let Some(z) = def.and_then(MachineDef::chuck_face_wcs) {
        v["chuck_z_mm"] = json!(z);
    }
    let stock = world
        .map(|w| scene_profile(w, origin, Role::Stock))
        .transpose()?
        .flatten();
    if let Some(s) = stock {
        v["stock_od_mm"] = json!(2.0 * s.r_max);
        let id = s.id_profile.iter().map(|p| p[1]).reduce(f64::min);
        v["stock_id_mm"] = json!(2.0 * id.unwrap_or(0.0));
        v["stock_z_min_mm"] = json!(s.z_min);
        v["stock_z_max_mm"] = json!(s.z_max);
    }
    Ok(v)
}

/// Build the collision world for a lathe job.
pub fn lathe_world(
    def: &MachineDef,
    scene: &SceneDef,
    scene_dir: Option<&std::path::Path>,
    machine_dir: Option<&std::path::Path>,
) -> Result<World, String> {
    let kin = Kinematics::new(def.clone(), def.default_tool_length).map_err(|e| e.to_string())?;
    World::build(&kin, scene, scene_dir, machine_dir)
}

/// Plan a turning operation by name (see [`OPS`]).
pub fn run_op(
    op: &str,
    def: &MachineDef,
    world: &World,
    tool: u32,
    params: &Value,
) -> Result<TurnResult, String> {
    let Some(turning) = &def.turning else {
        return Err(format!(
            "{} is not a lathe (its machine file has no [turning] section)",
            def.name
        ));
    };
    let (p, mut warnings) = TurnParams::from_value(params)?;
    let asm = world
        .tool(tool)
        .ok_or_else(|| format!("tool T{tool} is not in the setup"))?
        .clone();
    if def.wcs_origin.x.abs() > 1e-6 || def.wcs_origin.y.abs() > 1e-6 {
        return Err("part zero (wcs_origin) must lie on the spindle centreline, x = y = 0".into());
    }
    let part = if p.od_profile.is_empty() && p.id_profile.is_empty() {
        scene_profile(world, def.wcs_origin, Role::Part)?
    } else if p.od_profile.is_empty() {
        // A bore in a solid bar.
        let r = p
            .id_profile
            .iter()
            .map(|q| q[1])
            .chain(p.stock_od_mm.map(|d| d / 2.0))
            .fold(0.0, f64::max);
        let z = |f: fn(f64, f64) -> f64, s| p.id_profile.iter().map(|q| q[0]).fold(s, f);
        let (a, b) = (z(f64::min, f64::INFINITY), z(f64::max, f64::NEG_INFINITY));
        Some(SpunProfile::from_profiles(
            &[[a, r + 1.0], [b, r + 1.0]],
            &p.id_profile,
        )?)
    } else {
        Some(SpunProfile::from_profiles(&p.od_profile, &p.id_profile)?)
    };
    let stock = stock_profile(&p, part.as_ref(), world, def, &mut warnings)?;
    let mut chuck = p.chuck_z_mm.or_else(|| def.chuck_face_wcs());
    for (_, role, m) in world.spinning_bodies(def.wcs_origin) {
        // Jaws and soft fixtures reach past the chuck face.
        if role == Role::Fixture {
            let z = m.aabb().max.z;
            if z < stock.z_max - 1.0 {
                chuck = Some(chuck.map_or(z, |c| c.max(z)));
            }
        }
    }
    let mut job = Job {
        def: def.clone(),
        part,
        stock,
        chuck,
        asm,
        warnings,
    };
    let max_rpm = p.max_rpm.unwrap_or(f64::INFINITY).min(turning.max_rpm);
    let (path, extra) = match op {
        "turn_face" => turn_face(&mut job, &p, max_rpm)?,
        "turn_rough" => turn_rough(&mut job, &p, max_rpm)?,
        "turn_finish" => turn_finish(&mut job, &p, max_rpm)?,
        "turn_groove" => turn_groove(&mut job, &p, max_rpm)?,
        "turn_thread" => turn_thread(&mut job, &p, max_rpm)?,
        "turn_drill" => turn_drill(&mut job, &p, max_rpm)?,
        _ => {
            return Err(format!(
                "unknown turning operation '{op}' (use {})",
                OPS.join(", ")
            ))
        }
    };
    finish_op(op, job, path, extra, &p, world)
}

fn stock_profile(
    p: &TurnParams,
    part: Option<&SpunProfile>,
    world: &World,
    def: &MachineDef,
    warnings: &mut Vec<String>,
) -> Result<SpunProfile, String> {
    let scene = scene_profile(world, def.wcs_origin, Role::Stock)?;
    let explicit = p.stock_od_mm.is_some()
        || p.stock_id_mm.is_some()
        || p.stock_z_min_mm.is_some()
        || p.stock_z_max_mm.is_some();
    match (scene, part) {
        (Some(s), _) if !explicit => Ok(s),
        (s, q) => {
            let base = match (&s, q) {
                (Some(s), _) => s.clone(),
                (None, Some(q)) => {
                    if !explicit {
                        warnings.push(
                            "no stock given: planning for a bar 2 mm larger than the part with 1 mm to face"
                                .into(),
                        );
                    }
                    SpunProfile::bar(
                        q.z_min,
                        q.z_max + if p.stock_z_max_mm.is_some() { 0.0 } else { 1.0 },
                        q.r_max + 2.0,
                        0.0,
                    )
                }
                _ if p.stock_od_mm.is_some() && p.stock_z_min_mm.is_some() => {
                    SpunProfile::bar(0.0, 0.0, 0.0, 0.0)
                }
                _ => return Err("the setup has neither part nor stock; give od_profile, or stock_od_mm and stock_z_min_mm".into()),
            };
            let bore = base.id_profile.iter().map(|q| q[1]).reduce(f64::min);
            let b = SpunProfile::bar(
                p.stock_z_min_mm.unwrap_or(base.z_min),
                p.stock_z_max_mm.unwrap_or(base.z_max),
                p.stock_od_mm.map_or(base.r_max, |d| d / 2.0),
                p.stock_id_mm.map_or(bore.unwrap_or(0.0), |d| d / 2.0),
            );
            if b.z_max - b.z_min < 1e-3 || b.r_max <= 0.0 {
                return Err("the stock is empty; check the stock_* parameters".into());
            }
            Ok(b)
        }
    }
}

/// Moves under construction, checked against the stock as they are added.
struct Path {
    /// Outlines in (z, x) around the control point.
    cut: Vec<Outline>,
    rest: Vec<Outline>,
    stock: TurnStock2D,
    moves: Vec<ClMove>,
    at: Option<[f64; 2]>,
    axis: Vec3,
    turning: TurningCl,
    rpm: Option<f64>,
    /// Feed used when a rapid would touch material (mm/rev).
    slow: f64,
    removed: f64,
    cut_length: f64,
    passes: usize,
    slowed: usize,
    rub: Option<[f64; 2]>,
}

impl Path {
    fn new(job: &Job, p: &TurnParams, max_rpm: f64, speed: Speed) -> Path {
        let (cut, rest, mount) = match job.asm.insert() {
            Some(i) => (
                vec![i.outline_zx(&i.cut)],
                i.holder.iter().map(|o| i.outline_zx(o)).collect(),
                job.asm.def.fixed_mount().unwrap_or(ToolMount::Radial),
            ),
            None => {
                let (c, r) = job.asm.centre_outlines();
                (c, r, ToolMount::Axial)
            }
        };
        let (css, rpm) = match (speed, p.rpm, p.css_m_min) {
            (_, Some(n), _) => (None, Some(n.min(max_rpm))),
            (Speed::Css(v), None, c) => (Some(c.unwrap_or(v)), None),
            (Speed::Fixed(v, r), None, c) => {
                (None, Some(css_rpm(c.unwrap_or(v), r).min(max_rpm).round()))
            }
        };
        Path {
            cut,
            rest,
            stock: TurnStock2D::new(&job.stock, SLICE),
            moves: Vec::new(),
            at: None,
            axis: mount.direction(),
            turning: TurningCl {
                live: false,
                css_m_min: css,
                max_rpm,
                feed_per_rev: true,
                spindle_reverse: p.spindle_reverse,
                dwell_s: p.dwell_s,
                thread: None,
            },
            rpm,
            slow: 0.3,
            removed: 0.0,
            cut_length: 0.0,
            passes: 0,
            slowed: 0,
            rub: None,
        }
    }

    fn sweep(&self, o: &Outline, to: [f64; 2]) -> Outline {
        swept(o, self.at.unwrap_or(to), to)
    }

    fn tip(zx: [f64; 2]) -> Vec3 {
        Vec3::new(zx[1], 0.0, zx[0])
    }

    fn rapid(&mut self, to: [f64; 2]) {
        if self.at == Some(to) {
            return;
        }
        let hits = self.at.is_some()
            && self
                .cut
                .iter()
                .any(|o| self.stock.hit(&self.sweep(o, to), 0.02).is_some());
        if hits {
            self.slowed += 1;
            self.feed(to, self.slow);
            return;
        }
        self.moves.push(ClMove::Rapid {
            tip: Self::tip(to),
            axis: self.axis,
        });
        self.check_holder(to);
        self.at = Some(to);
    }

    /// Feed in mm/rev.
    fn feed(&mut self, to: [f64; 2], f: f64) {
        let Some(at) = self.at else {
            return self.rapid(to);
        };
        let d = (to[0] - at[0]).hypot(to[1] - at[1]);
        if d < 1e-7 {
            return;
        }
        for i in 0..self.cut.len() {
            let o = self.sweep(&self.cut[i], to);
            self.removed += self.stock.carve(&o);
        }
        self.check_holder(to);
        self.cut_length += d;
        self.push_feed(to, f);
    }

    fn push_feed(&mut self, to: [f64; 2], f: f64) {
        let rpm = self.turning.rpm_at(self.rpm, to[1]);
        self.moves.push(ClMove::Feed {
            tip: Self::tip(to),
            axis: self.axis,
            feed: f * rpm,
        });
        self.at = Some(to);
    }

    /// Hold the position for the dwell time.
    fn dwell(&mut self, f: f64) {
        if let (Some(at), true) = (self.at, self.turning.dwell_s > 0.0) {
            self.push_feed(at, f);
        }
    }

    fn check_holder(&mut self, to: [f64; 2]) {
        if self.rub.is_none() {
            self.rub = self
                .rest
                .iter()
                .find_map(|o| self.stock.hit(&self.sweep(o, to), 0.05))
                .map(|h| [h.z, h.x]);
        }
    }

    /// Does a feed move from `a` to `b` meet material?
    fn meets(&self, a: [f64; 2], b: [f64; 2]) -> bool {
        self.cut
            .iter()
            .any(|o| self.stock.contact_range(&swept(o, a, b)).is_some())
    }
}

#[derive(Clone, Copy)]
enum Speed {
    /// Constant surface speed, m/min.
    Css(f64),
    /// Fixed speed giving this surface speed at a radius.
    Fixed(f64, f64),
}

fn finish_op(
    op: &str,
    job: Job,
    path: Path,
    extra: Value,
    p: &TurnParams,
    world: &World,
) -> Result<TurnResult, String> {
    let mut warnings = job.warnings;
    if path.moves.is_empty() {
        return Err(format!("{op}: nothing to cut"));
    }
    if let Some(r) = path.rub {
        warnings.push(format!(
            "the holder rubs the stock near X{:.2} Z{:.2}; use a tool with more reach or remove that material first",
            r[1], r[0]
        ));
    }
    if path.slowed > 0 {
        warnings.push(format!(
            "{} positioning moves pass through material and were made feed moves",
            path.slowed
        ));
    }
    let after = path.stock.profile();
    let mut summary = json!({
        "op": op,
        "tool": job.asm.def.number,
        "passes": path.passes,
        "cut_length_mm": round(path.cut_length, 1),
        "removed_mm3": round(path.removed, 1),
        "css_m_min": path.turning.css_m_min,
        "spindle_rpm": path.rpm,
        "max_rpm": path.turning.max_rpm,
        "warnings": warnings,
    });
    if let (Some(a), Some(b)) = (summary.as_object_mut(), extra.as_object()) {
        a.extend(b.clone());
    }
    let stock_mesh = p
        .return_stock_mesh
        .then(|| turned_mesh(&job.def, &job.stock, &path.stock, world, p));
    let d = &job.asm.def;
    Ok(TurnResult {
        cl: ClProgram {
            name: format!("{} T{}", op.replace('_', " "), d.number),
            tool: ClTool {
                number: d.number,
                length: d.gauge_length,
                diameter: d
                    .turning
                    .is_none()
                    .then(|| job.asm.cutter_diameter())
                    .filter(|d| *d > 0.0),
            },
            spindle_rpm: path.rpm,
            coolant: p.coolant,
            turning: Some(path.turning),
            moves: path.moves,
        },
        summary,
        stock_profile: after,
        stock: path.stock,
        stock_mesh,
    })
}

fn round(v: f64, d: i32) -> f64 {
    let k = 10f64.powi(d);
    (v * k).round() / k
}

/// Volume of a closed mesh.
fn mesh_volume(m: &Mesh) -> f64 {
    (0..m.len())
        .map(|i| m.tri(i))
        .map(|[a, b, c]| a.dot(b.cross(c)) / 6.0)
        .sum::<f64>()
        .abs()
}

/// Profile revolved into a closed mesh. The vertices lie on the true radii,
/// so [`spun_profile`] gives the profile back.
pub fn revolve(p: &SpunProfile) -> Mesh {
    const N: u32 = 96;
    // Around the section: out along the outside, back along the bore.
    let mut ring = p.od_profile.clone();
    ring.extend(p.full_id().iter().rev());
    ring.dedup();
    let mut m = Mesh::default();
    let mut index = Vec::new();
    for q in &ring {
        index.push(m.vertices.len() as u32);
        if q[1] <= 1e-9 {
            m.vertices.push(Vec3::new(0.0, 0.0, q[0]));
            continue;
        }
        for k in 0..N {
            let a = std::f64::consts::TAU * f64::from(k) / f64::from(N);
            m.vertices
                .push(Vec3::new(q[1] * a.cos(), q[1] * a.sin(), q[0]));
        }
    }
    for i in 0..ring.len() {
        let j = (i + 1) % ring.len();
        let at = |i: usize, k: u32| index[i] + if ring[i][1] <= 1e-9 { 0 } else { k % N };
        for k in 0..N {
            let (a, b, c, d) = (at(i, k), at(i, k + 1), at(j, k + 1), at(j, k));
            if a != b {
                m.triangles.push([a, b, c]);
            }
            if c != d {
                m.triangles.push([a, c, d]);
            }
        }
    }
    m
}

/// Turned stock as a mesh in the WCS: the revolved profile, or for stock that
/// is not round (hexagon bar, milled flats) the scene's voxel stock without
/// the turned material.
fn turned_mesh(
    def: &MachineDef,
    before: &SpunProfile,
    after: &TurnStock2D,
    world: &World,
    p: &TurnParams,
) -> Mesh {
    let origin = def.wcs_origin;
    let explicit = p.stock_od_mm.is_some()
        || p.stock_id_mm.is_some()
        || p.stock_z_min_mm.is_some()
        || p.stock_z_max_mm.is_some();
    let solid: f64 = world
        .table_meshes(Role::Stock)
        .iter()
        .map(|(_, m)| mesh_volume(m))
        .sum();
    let round = solid > 0.97 * TurnStock2D::new(before, SLICE).volume();
    if !explicit && !round {
        if let Some(mut v) = stock_from_world(world, p.stock_resolution) {
            let mut cut = after.clone();
            v.revolve_remove(origin, cut.take_cut());
            return v.to_surface_mesh().transformed(&Iso::translation(-origin));
        }
    }
    revolve(&after.profile())
}

// ---------------------------------------------------------------------------
// Profile limits

/// Canonical tool plane: v away from the surface, the tool feeds toward -u.
#[derive(Clone, Copy)]
struct Map {
    side: Side,
    hand: f64,
}

impl Map {
    fn zx(self, u: f64, v: f64) -> [f64; 2] {
        match self.side {
            Side::Od => [self.hand * u, v],
            Side::Id => [self.hand * u, -v],
            Side::Face => [v, u],
        }
    }
}

/// Lower edge moved outward (left by `wl`, right by `wr`) and down by `m`.
fn widen(chain: &Outline, wl: f64, wr: f64, m: f64) -> Outline {
    let low = chain.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    let k = chain.iter().position(|p| p[1] <= low + 1e-9).unwrap_or(0);
    let left = chain[..=k].iter().map(|p| [p[0] - wl, p[1] - m]);
    let right = chain[k..].iter().map(|p| [p[0] + wr, p[1] - m]);
    left.chain(right).collect()
}

/// Value of a polyline at u, taking the higher side of a step.
fn upper(p: &[[f64; 2]], u: f64) -> f64 {
    let lo = p.partition_point(|q| q[0] < u - 1e-9);
    let hi = p.partition_point(|q| q[0] <= u + 1e-9);
    if hi > lo {
        return p[lo..hi].iter().map(|q| q[1]).fold(f64::MIN, f64::max);
    }
    if lo == 0 || lo == p.len() {
        return f64::MIN;
    }
    let (a, b) = (p[lo - 1], p[lo]);
    a[1] + (b[1] - a[1]) * (u - a[0]) / (b[0] - a[0])
}

/// Lowest control-point height over [lo, hi] (see the module notes).
fn limit(
    surface: &[[f64; 2]],
    ins: &Insert,
    leave_r: f64,
    leave_w: f64,
    lo: f64,
    hi: f64,
) -> Outline {
    let cut = lower_chain(&ins.cut);
    let ends = |c: &Outline| (c[0][0], c[c.len() - 1][0]);
    let (c0, c1) = ends(&cut);
    let mut chains = vec![widen(&cut, leave_w, leave_w, 0.0)];
    for h in &ins.holder {
        let c = lower_chain(h);
        let (h0, h1) = ends(&c);
        // A blade runs in the slot its own tip cuts, with less room beside it.
        let room = |inside: f64| {
            leave_w
                + if inside > 0.0 {
                    HOLDER_MARGIN.min(0.5 * inside)
                } else {
                    HOLDER_MARGIN
                }
        };
        chains.push(widen(&c, room(h0 - c0), room(c1 - h1), HOLDER_MARGIN));
    }
    // Touching a wall is allowed, so the ends stop just short of it.
    for c in &mut chains {
        let n = c.len() - 1;
        c[0][0] += 1e-7;
        c[n][0] -= 1e-7;
    }
    let at = |u: f64| {
        let mut best = f64::MIN;
        for c in &chains {
            let (a0, a1) = (c[0][0], c[c.len() - 1][0]);
            for q in c {
                best = best.max(upper(surface, u + q[0]) - q[1]);
            }
            let i = surface.partition_point(|q| q[0] < u + a0);
            for q in surface[i..].iter().take_while(|q| q[0] <= u + a1) {
                if let Some(l) = eval(c, q[0] - u) {
                    best = best.max(q[1] - l);
                }
            }
        }
        best
    };
    // Steps in the limit sit where a profile corner meets an outline's end
    // or lowest point; sample both sides of them.
    let n = ((hi - lo) / 0.05).ceil().max(1.0) as usize;
    let mut us: Vec<f64> = (0..=n)
        .map(|i| lo + (hi - lo) * i as f64 / n as f64)
        .collect();
    for c in &chains {
        let low = c.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
        for (j, q) in c.iter().enumerate() {
            if j == 0 || j + 1 == c.len() || q[1] <= low + 1e-9 {
                for s in surface {
                    let u = s[0] - q[0];
                    us.extend([u - 1e-6, u, u + 1e-6]);
                }
            }
        }
    }
    us.retain(|u| (lo..=hi).contains(u));
    us.sort_by(f64::total_cmp);
    us.dedup_by(|a, b| *a - *b < 1e-8);
    let pts: Outline = us.iter().map(|&u| [u, at(u).min(WALL) + leave_r]).collect();
    simplify(&pts, 0.0005)
}

/// Intervals of u where the limit is at or below `v`.
fn below(lim: &[[f64; 2]], v: f64) -> Vec<(f64, f64)> {
    const E: f64 = 1e-4;
    let mut out: Vec<(f64, f64)> = Vec::new();
    let mut open: Option<f64> = (lim[0][1] <= v + E).then_some(lim[0][0]);
    for w in lim.windows(2) {
        let (a, b) = (w[0], w[1]);
        let cross = || {
            let s = ((v - a[1]) / (b[1] - a[1])).clamp(0.0, 1.0);
            a[0] + (b[0] - a[0]) * s
        };
        match (open, b[1] <= v + E) {
            (None, true) => open = Some(cross()),
            (Some(s), false) => {
                out.push((s, cross()));
                open = None;
            }
            _ => {}
        }
    }
    if let Some(s) = open {
        out.push((s, lim[lim.len() - 1][0]));
    }
    out.retain(|(a, b)| b - a > 0.02);
    out
}

/// Points of the limit from u = `from` to `to`, in that order.
fn along(lim: &[[f64; 2]], from: f64, to: f64) -> Outline {
    let (a, b) = (from.min(to), from.max(to));
    let mut v: Outline = Vec::new();
    v.extend(eval(lim, a).map(|y| [a, y]));
    v.extend(lim.iter().filter(|p| p[0] > a && p[0] < b));
    v.extend(eval(lim, b).map(|y| [b, y]));
    if from > to {
        v.reverse();
    }
    v
}

/// Geometry shared by the operations that follow a profile.
struct Plan {
    map: Map,
    ins: Insert,
    /// Part surface in (u, v).
    surface: Outline,
    /// Range of the control point.
    lo: f64,
    hi: f64,
    /// Moves may start from the front (+Z), in the open.
    open: bool,
    /// Stock surface and the height for positioning moves.
    top: f64,
    safe: f64,
    /// Z in front of the stock for approach and departure.
    z_out: f64,
}

fn side_of(p: &TurnParams, ins: &Insert) -> Result<Side, String> {
    let want = match p.mode.as_deref().map(str::to_ascii_lowercase).as_deref() {
        None => return Ok(ins.side),
        Some("od" | "external" | "outside") => Side::Od,
        Some("id" | "internal" | "inside") => Side::Id,
        Some("face") => Side::Face,
        Some(m) => return Err(format!("mode must be od, id or face, not '{m}'")),
    };
    if want != ins.side {
        return Err(match want {
            Side::Id => "mode id needs an internal tool (turning.internal = true)".into(),
            Side::Od => "mode od needs an external tool".into(),
            Side::Face => "mode face needs a face-grooving tool (turning.face = true)".into(),
        });
    }
    Ok(want)
}

fn insert_of(job: &Job, kinds: &[InsertKind], op: &str) -> Result<Insert, String> {
    let n = job.asm.def.number;
    let i = job
        .asm
        .insert()
        .ok_or_else(|| format!("{op} needs a turning tool, but T{n} has no [turning] data"))?;
    if !kinds.contains(&i.kind) {
        return Err(format!(
            "{op} cannot use T{n}, a {} tool",
            match i.kind {
                InsertKind::General => "turning",
                InsertKind::Groove => "grooving",
                InsertKind::Thread => "threading",
            }
        ));
    }
    Ok(i.clone())
}

/// Smallest stock bore in front of `z`, and the bottom of the bore.
fn stock_bore(stock: &SpunProfile) -> Option<(f64, f64)> {
    let id = &stock.id_profile;
    let last = id.last()?;
    if last[0] < stock.z_max - 1e-3 || last[1] <= 0.0 {
        return None;
    }
    let mut r = f64::INFINITY;
    let mut bottom = last[0];
    for q in id.iter().rev() {
        if q[1] <= 0.05 {
            break;
        }
        r = r.min(q[1]);
        bottom = q[0];
    }
    Some((r, bottom))
}

/// Radius for moving an internal tool inside a bore of radius `r`.
fn bar_clearance(ins: &Insert, r: f64, want: f64) -> Result<f64, String> {
    let room = 2.0 * r - ins.bar_depth;
    let min = ins.min_bore.unwrap_or(0.0);
    if room < 0.2 || 2.0 * r < min {
        return Err(format!(
            "the tool needs a bore of at least {:.1} mm, but the stock has {:.1} mm; drill or bore it out first",
            min.max(ins.bar_depth + 0.2),
            2.0 * r
        ));
    }
    Ok(r - want.min(room / 2.0))
}

fn plan(job: &mut Job, p: &TurnParams, ins: Insert, leave: f64) -> Result<Plan, String> {
    let side = side_of(p, &ins)?;
    let map = Map {
        side,
        hand: ins.hand,
    };
    let part = job
        .part
        .clone()
        .ok_or("the setup has no part; give od_profile or id_profile")?;
    let stock = &job.stock;
    let mut pts: Outline = if side == Side::Od {
        part.od_profile.clone()
    } else {
        part.full_id().iter().map(|q| [q[0], -q[1]]).collect()
    };
    let front = stock.z_max.max(part.z_max);
    // Run past the back end so the nose finishes it.
    let want = p.z_end.unwrap_or(part.z_min - ins.nose_radius - 0.2);
    let mut floor = f64::NEG_INFINITY;
    if let Some(c) = job.chuck {
        floor = c + CHUCK_CLEARANCE;
        if want < floor - 1e-6 {
            job.warnings.push(format!(
                "the cut stops at Z{floor:.2}, {CHUCK_CLEARANCE} mm in front of the chuck; the profile goes on to Z{:.2}",
                p.z_end.unwrap_or(part.z_min)
            ));
        }
    }
    let (top, safe) = if side == Side::Od {
        (stock.r_max, stock.r_max + p.clearance)
    } else {
        let (r, bottom) = stock_bore(stock)
            .ok_or("the stock has no bore open at the front; drill it first (turn_drill)")?;
        if bottom > stock.z_min + 1e-3 && bottom > want + ins.nose_radius + 0.3 {
            job.warnings.push(format!(
                "the cut stops at the bottom of the stock's bore, Z{bottom:.2}"
            ));
        }
        if bottom > stock.z_min + 1e-3 {
            floor = floor.max(bottom + 0.05);
        }
        let r_safe = bar_clearance(&ins, r, p.clearance)?;
        (-r, -r_safe)
    };
    // The end radii carry on past the part, and the chuck is a wall.
    let (first, last) = (pts[0], pts[pts.len() - 1]);
    pts.insert(0, [first[0] - 1e3, first[1]]);
    pts.push([last[0] + 1e3, last[1]]);
    if floor.is_finite() {
        let v = eval(&pts, floor).unwrap_or(first[1]);
        pts.retain(|q| q[0] > floor);
        pts.splice(0..0, [[floor - 1e3, WALL], [floor, WALL], [floor, v]]);
    }
    let back = want.max(floor);
    let open_z = front + p.clearance;
    let z1 = p.z_start.map_or(open_z, |z| z.min(open_z));
    if z1 - back < 0.05 {
        return Err(format!(
            "nothing to cut between Z{z1:.2} and Z{back:.2}; check z_start, z_end and the chuck position"
        ));
    }
    let mut surface: Outline = pts.iter().map(|q| [ins.hand * q[0], q[1]]).collect();
    let (lo, hi) = if ins.hand > 0.0 {
        (back, z1)
    } else {
        surface.reverse();
        (-z1, -back)
    };
    Ok(Plan {
        map,
        surface,
        lo,
        hi,
        open: ins.hand > 0.0 && p.z_start.is_none_or(|z| z >= front),
        top,
        safe: safe + leave.min(0.0),
        z_out: front + p.clearance + 3.0,
        ins,
    })
}

impl Plan {
    fn limit(&self, leave_r: f64, leave_w: f64) -> Outline {
        let mut l = limit(&self.surface, &self.ins, leave_r, leave_w, self.lo, self.hi);
        // Never further past the centreline than the nose needs.
        for q in &mut l {
            if self.map.side == Side::Od {
                q[1] = q[1].max(-self.ins.nose_radius);
            }
        }
        l
    }

    fn start(&self, path: &mut Path) {
        let x = self.map.zx(0.0, self.safe)[1];
        path.rapid([self.z_out, x]);
    }

    fn end(&self, path: &mut Path) {
        if let Some(at) = path.at {
            let x = self.map.zx(0.0, self.safe)[1];
            path.rapid([at[0], x]);
            path.rapid([self.z_out, x]);
        }
    }
}

// ---------------------------------------------------------------------------
// Operations

type Planned = Result<(Path, Value), String>;

/// Largest material left on the surface an operation worked on.
fn leftover(job: &Job, path: &Path, od: bool, skin: f64) -> Value {
    let Some(part) = &job.part else {
        return Value::Null;
    };
    let (z, t) = path.stock.leftover(part, od, skin + 2.0 * SLICE);
    json!({"z": round(z, 2), "thickness_mm": round(t, 3)})
}

fn turn_face(job: &mut Job, p: &TurnParams, max_rpm: f64) -> Planned {
    let ins = insert_of(job, &[InsertKind::General], "turn_face")?;
    if ins.side != Side::Od || ins.hand < 0.0 {
        return Err("turn_face needs an external right-hand tool".into());
    }
    let face = p
        .z_end
        .or(job.part.as_ref().map(|q| q.z_max))
        .ok_or("give z_end (the finished face) or a part")?;
    if let Some(c) = job.chuck.filter(|c| face < c + CHUCK_CLEARANCE) {
        return Err(format!("the face Z{face:.2} is at the chuck (Z{c:.2})"));
    }
    let front = p.z_start.unwrap_or(job.stock.z_max).max(face);
    let mut path = Path::new(job, p, max_rpm, Speed::Css(180.0));
    let feed = p.feed.unwrap_or(0.2);
    let finish = p.finish_feed.unwrap_or(0.1);
    path.slow = feed;
    let r0 = path
        .stock
        .max_radius(face - 0.5, job.stock.z_max)
        .unwrap_or(job.stock.r_max)
        .max(
            job.stock
                .r_max
                .min(job.part.as_ref().map_or(0.0, |q| q.r_max)),
        )
        + p.clearance;
    // Past the centre by two nose radii, or just into a bore.
    let bore =
        stock_bore(&job.stock).map_or(0.0, |_| job.stock.id_profile.last().map_or(0.0, |q| q[1]));
    let x_end = bore - 2.0 * ins.nose_radius;
    let rough_to = face + p.w_leave_z;
    let mut levels = Vec::new();
    if front - rough_to > 1e-3 {
        let n = ((front - rough_to) / p.stepdown - 1e-6).ceil().max(1.0) as usize;
        levels = (1..=n)
            .map(|k| (front - (front - rough_to) * k as f64 / n as f64, feed))
            .collect();
    }
    if p.w_leave_z > 0.0 || levels.is_empty() {
        levels.push((face, finish));
    }
    for _ in 0..p.spring_passes {
        levels.push((face, finish));
    }
    let z_out = front + p.clearance;
    path.rapid([z_out + 3.0, r0]);
    for &(z, f) in &levels {
        path.rapid([z_out, r0]);
        path.rapid([z, r0]);
        path.feed([z, x_end], f);
        path.passes += 1;
        path.rapid([z_out, x_end]);
    }
    path.rapid([z_out + 3.0, r0]);
    let extra = json!({
        "face_z": face,
        "x_end": round(x_end, 3),
        "levels": levels.iter().map(|l| round(l.0, 3)).collect::<Vec<_>>(),
    });
    Ok((path, extra))
}

fn turn_rough(job: &mut Job, p: &TurnParams, max_rpm: f64) -> Planned {
    let ins = insert_of(job, &[InsertKind::General], "turn_rough")?;
    let pl = plan(job, p, ins, 0.0)?;
    let mut path = Path::new(job, p, max_rpm, Speed::Css(180.0));
    let f = p.feed.unwrap_or(0.25);
    path.slow = f;
    let lim = pl.limit(p.u_leave_r, p.w_leave_z);
    let bottom = lim.iter().map(|q| q[1]).fold(f64::INFINITY, f64::min);
    let n = ((pl.top - bottom) / p.stepdown - 1e-6).ceil().max(0.0) as usize;
    let zx = |u: f64, v: f64| pl.map.zx(u, v);
    pl.start(&mut path);
    let mut levels = Vec::new();
    let mut prev = pl.top;
    for k in 1..=n {
        let v = pl.top - (pl.top - bottom) * k as f64 / n as f64;
        let mut cut = false;
        for &(ul, ur) in below(&lim, v).iter().rev() {
            if !path.meets(zx(ur, v), zx(ul, v)) {
                continue;
            }
            cut = true;
            path.passes += 1;
            let open = pl.open && ur >= pl.hi - 1e-6;
            if open {
                // Down in front of the stock.
                let h = path.at.map_or(pl.safe, |a| a[1].abs());
                let h = if pl.map.side == Side::Id { -h } else { h };
                path.rapid(zx(pl.hi, h));
                path.rapid(zx(pl.hi, v));
            } else {
                // Ramp down the back of the previous shoulder.
                let ve = (prev + 0.2).min(pl.safe);
                let ue = lim
                    .windows(2)
                    .find(|w| w[1][0] > ur && w[1][1] >= ve)
                    .map_or(pl.hi, |w| {
                        let d = w[1][1] - w[0][1];
                        let s = if d > 1e-12 {
                            ((ve - w[0][1]) / d).clamp(0.0, 1.0)
                        } else {
                            0.0
                        };
                        (w[0][0] + (w[1][0] - w[0][0]) * s).max(ur)
                    });
                if let Some(a) = path.at {
                    path.rapid([a[0], zx(0.0, pl.safe)[1]]);
                }
                path.rapid(zx(ue, pl.safe));
                path.rapid(zx(ue, ve));
                for q in along(&lim, ue, ur) {
                    path.feed(zx(q[0], q[1].clamp(v, ve)), 0.5 * f);
                }
                path.feed(zx(ur, v), 0.5 * f);
            }
            path.feed(zx(ul, v), f);
            // 45° away, where the profile leaves room.
            let d = p.clearance.min(1.0).min((pl.safe - v).max(0.0));
            let free = [0.25, 0.5, 0.75, 1.0]
                .iter()
                .all(|s| eval(&lim, ul + d * s).is_some_and(|l| l <= v + d * s + 1e-3));
            if free {
                path.feed(zx(ul + d, v + d), 2.0 * f);
            }
            if open {
                let h = if free { v + d } else { pl.safe };
                path.rapid(zx(if free { ul + d } else { ul }, h));
                path.rapid(zx(pl.hi, h));
            } else if let Some(a) = path.at {
                path.rapid([a[0], zx(0.0, pl.safe)[1]]);
            }
        }
        if cut {
            levels.push(round(zx(0.0, v)[1], 3));
        }
        prev = v;
    }
    if p.semi_finish {
        follow(&pl, &mut path, &lim, f, p.lead_radius);
    }
    pl.end(&mut path);
    let od = pl.map.side == Side::Od;
    let left = leftover(job, &path, od, p.w_leave_z);
    // A nose leaves its own fillet in every inside corner.
    let limit = p.u_leave_r + p.w_leave_z + pl.ins.nose_radius + 0.3;
    note_shadow(job, &left, limit, pl.ins.trailing_angle_deg);
    let extra = json!({
        "mode": if od { "od" } else { "id" },
        "level_radii": levels,
        "max_leftover": left,
        "trailing_angle_deg": round(pl.ins.trailing_angle_deg, 2),
    });
    Ok((path, extra))
}

fn note_shadow(job: &mut Job, left: &Value, limit: f64, angle: f64) {
    let t = left["thickness_mm"].as_f64().unwrap_or(0.0);
    if t > limit {
        job.warnings.push(format!(
            "up to {t:.2} mm stays near Z{}: out of reach of this tool (its trailing edge follows slopes up to {angle:.0}°, and the chuck limits the length)",
            left["z"]
        ));
    }
}

/// One pass along the limit, with tangential arcs in and out.
fn follow(pl: &Plan, path: &mut Path, lim: &[[f64; 2]], f: f64, lead: f64) {
    let pts: Outline = {
        // Leave out the ends where the tool would be above the stock.
        let mut v = along(lim, pl.hi, pl.lo);
        while v.len() > 2 && v[v.len() - 1][1] > pl.safe && v[v.len() - 2][1] > pl.safe {
            v.pop();
        }
        let skip = v.iter().position(|q| q[1] <= pl.safe).unwrap_or(0);
        v.drain(..skip);
        for q in &mut v {
            q[1] = q[1].min(pl.safe);
        }
        v
    };
    let (Some(&s), Some(&e)) = (pts.first(), pts.last()) else {
        return;
    };
    path.passes += 1;
    let zx = |q: [f64; 2]| pl.map.zx(q[0], q[1]);
    let arc = |c: [f64; 2], r: f64, a0: f64, a1: f64| -> Outline {
        let n = ((a1 - a0).abs() / 7.5f64.to_radians()).ceil() as usize;
        (0..=n)
            .map(|i| a0 + (a1 - a0) * i as f64 / n as f64)
            .map(|a| [c[0] + r * a.cos(), c[1] + r * a.sin()])
            .collect()
    };
    let clear = |q: &[f64; 2]| q[0] >= pl.hi || eval(lim, q[0]).is_some_and(|l| l <= q[1] + 2e-3);
    if let Some(at) = path.at {
        path.rapid([at[0], zx([0.0, pl.safe])[1]]);
    }
    let r = lead.min((pl.safe - s[1]).max(0.0));
    let half = std::f64::consts::FRAC_PI_2;
    // Quarter circle from straight down to heading along the cut.
    let lead_in = arc([s[0], s[1] + r], r, 0.0, -half);
    if r > 0.01 && lead_in.iter().all(clear) {
        path.rapid(zx([lead_in[0][0], pl.safe]));
        path.rapid(zx(lead_in[0]));
        for q in &lead_in[1..] {
            path.feed(zx(*q), f);
        }
    } else {
        path.rapid(zx([s[0], pl.safe]));
    }
    for q in &pts {
        path.feed(zx(*q), f);
    }
    // Lead out: an eighth of a circle that turns off the surface.
    let back = pts
        .iter()
        .rev()
        .find(|q| (q[0] - e[0]).hypot(q[1] - e[1]) > 1e-3)
        .copied()
        .unwrap_or([e[0] + 1.0, e[1]]);
    let l = (e[0] - back[0]).hypot(e[1] - back[1]);
    let h = [(e[0] - back[0]) / l, (e[1] - back[1]) / l];
    let c = [e[0] + lead * h[1], e[1] - lead * h[0]];
    let a0 = (e[1] - c[1]).atan2(e[0] - c[0]);
    let out = arc(c, lead, a0, a0 - half / 2.0);
    if lead > 0.01 && out.iter().all(clear) && out.iter().all(|q| q[1] <= pl.safe) {
        for q in &out[1..] {
            path.feed(zx(*q), f);
        }
    } else {
        let d = 0.5f64.min((pl.safe - e[1]).max(0.0));
        if d > 0.01 && clear(&[e[0] + d, e[1] + d]) {
            path.feed(zx([e[0] + d, e[1] + d]), 2.0 * f);
        }
    }
    if let Some(at) = path.at {
        path.rapid([at[0], zx([0.0, pl.safe])[1]]);
    }
}

fn turn_finish(job: &mut Job, p: &TurnParams, max_rpm: f64) -> Planned {
    let ins = insert_of(job, &[InsertKind::General], "turn_finish")?;
    let pl = plan(job, p, ins, 0.0)?;
    let mut path = Path::new(job, p, max_rpm, Speed::Css(220.0));
    let f = p.finish_feed.or(p.feed).unwrap_or(0.1);
    path.slow = f;
    let lim = pl.limit(0.0, 0.0);
    pl.start(&mut path);
    for _ in 0..=p.spring_passes {
        follow(&pl, &mut path, &lim, f, p.lead_radius);
    }
    pl.end(&mut path);
    let od = pl.map.side == Side::Od;
    let left = leftover(job, &path, od, 0.0);
    note_shadow(
        job,
        &left,
        pl.ins.nose_radius + 0.3,
        pl.ins.trailing_angle_deg,
    );
    let extra = json!({
        "mode": if od { "od" } else { "id" },
        "nose_radius_mm": pl.ins.nose_radius,
        "max_leftover": left,
        "trailing_angle_deg": round(pl.ins.trailing_angle_deg, 2),
    });
    Ok((path, extra))
}

/// Recesses of a surface deeper than 0.2 mm: where water would stand.
fn recesses(s: &[[f64; 2]]) -> Vec<(f64, f64, f64)> {
    let n = s.len();
    let (mut left, mut right) = (vec![f64::MIN; n], vec![f64::MIN; n]);
    for i in 0..n {
        left[i] = s[i][1].max(if i > 0 { left[i - 1] } else { f64::MIN });
        let j = n - 1 - i;
        right[j] = s[j][1].max(if i > 0 { right[j + 1] } else { f64::MIN });
    }
    let mut out: Vec<(f64, f64, f64)> = Vec::new();
    let mut i = 0;
    while i < n {
        let level = left[i].min(right[i]);
        if level - s[i][1] <= 0.2 {
            i += 1;
            continue;
        }
        let a = i;
        while i < n && left[i].min(right[i]) - s[i][1] > 0.2 {
            i += 1;
        }
        // Back out to where the surface reaches the level.
        let edge = |j: usize, k: usize| {
            let (p, q) = (s[j], s[k]);
            let t = ((level - p[1]) / (q[1] - p[1])).clamp(0.0, 1.0);
            p[0] + (q[0] - p[0]) * t
        };
        if a > 0 && i < n {
            out.push((edge(a, a - 1), edge(i - 1, i), level));
        }
    }
    out
}

fn turn_groove(job: &mut Job, p: &TurnParams, max_rpm: f64) -> Planned {
    let ins = insert_of(job, &[InsertKind::Groove], "turn_groove")?;
    if p.part_off {
        return part_off(job, p, ins, max_rpm);
    }
    let side = side_of(p, &ins)?;
    let map = Map {
        side,
        hand: ins.hand,
    };
    let w = ins.width;
    let stock = job.stock.clone();
    let front = stock.z_max;
    // Top of the surface, the height to move at, and how to leave.
    let (top, safe) = match side {
        Side::Od => (stock.r_max, stock.r_max + p.clearance),
        Side::Id => {
            let (r, _) = stock_bore(&stock)
                .ok_or("the stock has no bore open at the front; drill it first (turn_drill)")?;
            (-r, -bar_clearance(&ins, r, p.clearance)?)
        }
        Side::Face => (front, front + p.clearance),
    };
    let explicit = match side {
        Side::Face => match (p.inner_diameter, p.outer_diameter, p.bottom_z) {
            (Some(a), Some(b), Some(z)) => Some((a / 2.0, b / 2.0, z)),
            _ => {
                return Err(
                    "a face groove needs inner_diameter, outer_diameter and bottom_z".into(),
                )
            }
        },
        _ => match (p.z_start, p.z_end, p.bottom_diameter) {
            (Some(a), Some(b), Some(d)) => {
                let (a, b) = (a.min(b) * ins.hand, a.max(b) * ins.hand);
                let v = if side == Side::Id { -d / 2.0 } else { d / 2.0 };
                Some((a.min(b), a.max(b), v))
            }
            (_, _, Some(_)) => {
                return Err(
                    "bottom_diameter also needs z_start and z_end (the groove walls)".into(),
                )
            }
            _ => None,
        },
    };
    // (left, right, mouth) of each groove in (u, v), and the surface.
    let (grooves, surface) = match explicit {
        Some((a, b, v)) => {
            if v >= top {
                return Err("the groove bottom lies outside the stock".into());
            }
            let s = vec![
                [a - 1e3, top],
                [a, top],
                [a, v],
                [b, v],
                [b, top],
                [b + 1e3, top],
            ];
            (vec![(a, b, top)], s)
        }
        None => {
            let part = job
                .part
                .as_ref()
                .ok_or("give z_start, z_end and bottom_diameter, or a part with a groove")?;
            let mut s: Outline = if side == Side::Od {
                part.od_profile.clone()
            } else {
                part.full_id().iter().map(|q| [q[0], -q[1]]).collect()
            };
            if ins.hand < 0.0 {
                s = s.iter().rev().map(|q| [-q[0], q[1]]).collect();
            }
            let (z0, z1) = (
                p.z_end.unwrap_or(f64::NEG_INFINITY),
                p.z_start.unwrap_or(f64::INFINITY),
            );
            let g: Vec<_> = recesses(&s)
                .into_iter()
                .filter(|g| {
                    let z = ins.hand * 0.5 * (g.0 + g.1);
                    (z0.min(z1)..=z0.max(z1)).contains(&z)
                })
                .collect();
            if g.is_empty() {
                return Err(
                    "the part has no groove here; give z_start, z_end and bottom_diameter".into(),
                );
            }
            let (a, b) = (s[0], s[s.len() - 1]);
            s.insert(0, [a[0] - 1e3, a[1]]);
            s.push([b[0] + 1e3, b[1]]);
            (g, s)
        }
    };

    let mut path = Path::new(job, p, max_rpm, Speed::Css(120.0));
    let f = p.feed.unwrap_or(0.08);
    path.slow = f;
    let zx = |u: f64, v: f64| map.zx(u, v);
    let z_out = front + p.clearance + 3.0;
    let mut out = Vec::new();
    // Position in front, then move at the safe height.
    let hop = |path: &mut Path, u: f64| {
        if side == Side::Face {
            path.rapid(zx(path.at.map_or(u, |a| a[1]), safe));
        } else if let Some(a) = path.at {
            path.rapid([a[0], zx(0.0, safe)[1]]);
        }
        path.rapid(zx(u, safe));
    };
    match side {
        Side::Face => path.rapid([z_out, grooves[0].0]),
        _ => path.rapid([z_out, zx(0.0, safe)[1]]),
    }
    for &(a, b, mouth) in &grooves {
        if b - a < w - 1e-4 {
            job.warnings.push(format!(
                "a groove {:.2} mm wide is narrower than the {w:.2} mm blade and was left out",
                b - a
            ));
            continue;
        }
        if side != Side::Face {
            let z = zx(a, 0.0)[0].min(zx(b, 0.0)[0]);
            if let Some(c) = job.chuck.filter(|c| z < c + CHUCK_CLEARANCE) {
                return Err(format!(
                    "the groove at Z{z:.2} is too close to the chuck (Z{c:.2})"
                ));
            }
        }
        // The walls of an exact-width groove leave no room for allowances.
        let wide = b - a > w + 2.0 * p.w_leave_z + 0.05;
        let (lo, hi) = (a, b - w);
        let lim = limit(&surface, &ins, 0.0, 0.0, lo, hi.max(lo + 1e-4));
        let floor = lim.iter().map(|q| q[1]).fold(f64::INFINITY, f64::min);
        if mouth.max(top) - floor > ins.reach + 1e-6 {
            job.warnings.push(format!(
                "the groove is {:.1} mm deep from the stock surface, but the blade reaches {:.1} mm",
                mouth.max(top) - floor,
                ins.reach
            ));
        }
        let (lw, lr) = if wide {
            (p.w_leave_z, p.u_leave_r.min(0.5 * (mouth - floor)))
        } else {
            (0.0, 0.0)
        };
        let (pl, ph) = (lo + lw, hi - lw);
        let n = if wide {
            ((ph - pl) / (0.8 * w) - 1e-6).ceil().max(1.0) as usize
        } else {
            0
        };
        let peck = p.peck.unwrap_or(w);
        for i in 0..=n {
            let u = if n == 0 {
                lo
            } else {
                ph - (ph - pl) * i as f64 / n as f64
            };
            let end = upper(&lim, u.clamp(lim[0][0], lim[lim.len() - 1][0])) + lr;
            hop(&mut path, u);
            // From just above whatever material is left at this place.
            let mut v = (top + 0.5).min(safe);
            path.rapid(zx(u, v));
            path.passes += 1;
            while v > end + 1e-6 {
                let next = (v - peck).max(end);
                path.feed(zx(u, next), f);
                v = next;
                if v > end + 1e-6 {
                    path.rapid(zx(u, v + 0.3));
                }
            }
            path.dwell(f);
            path.rapid(zx(u, safe));
        }
        if wide {
            // Right wall and floor, then the left wall down to the floor.
            let ff = p.finish_feed.unwrap_or(f);
            let low = lim
                .iter()
                .filter(|q| q[1] <= floor + 2e-3)
                .map(|q| q[0])
                .fold(f64::INFINITY, f64::min);
            for (from, to) in [(hi, low), (lo, low)] {
                hop(&mut path, from);
                path.passes += 1;
                path.rapid(zx(from, (top + 0.5).min(safe)));
                for q in along(&lim, from, to) {
                    path.feed(zx(q[0], q[1]), ff);
                }
                path.feed(zx(to, floor), ff);
                // Off the wall before leaving.
                let d = 0.3 * (from - to).signum();
                if (from - to).abs() > 0.5 {
                    path.feed(zx(to + d, floor + 0.3), 2.0 * ff);
                }
                path.rapid(zx(path_u(&path, map), safe));
            }
        }
        out.push(json!({
            "z_or_r": [round(a, 3), round(b, 3)],
            "bottom": round(floor, 3),
            "plunges": n + 1,
        }));
    }
    if out.is_empty() {
        return Err(format!("every groove is narrower than the {w:.2} mm blade"));
    }
    match (side, path.at) {
        (Side::Face, Some(a)) => path.rapid([z_out, a[1]]),
        (_, Some(a)) => {
            let x = zx(0.0, safe)[1];
            path.rapid([a[0], x]);
            path.rapid([z_out, x]);
        }
        _ => {}
    }
    let extra = json!({
        "mode": side,
        "blade_width_mm": w,
        "grooves": out,
    });
    Ok((path, extra))
}

fn path_u(path: &Path, map: Map) -> f64 {
    let a = path.at.unwrap_or([0.0, 0.0]);
    match map.side {
        Side::Face => a[1],
        _ => map.hand * a[0],
    }
}

fn part_off(job: &mut Job, p: &TurnParams, ins: Insert, max_rpm: f64) -> Planned {
    if ins.side != Side::Od {
        return Err("parting off needs an external blade".into());
    }
    let (w, e) = (ins.width, ins.nose_radius);
    let z_cut = p
        .z_end
        .or(job.part.as_ref().map(|q| q.z_min))
        .ok_or("give z_end, the back face of the part")?;
    // Control point: the blade's corner on the chuck side.
    let z = if ins.hand > 0.0 { z_cut - w } else { z_cut };
    if let Some(c) = job.chuck.filter(|c| z_cut - w < c + CHUCK_CLEARANCE) {
        return Err(format!(
            "parting at Z{z_cut:.2} puts the blade at Z{:.2}, too close to the chuck (Z{c:.2})",
            z_cut - w
        ));
    }
    let bore = eval(&job.stock.id_profile, z_cut - w / 2.0).unwrap_or(0.0);
    let x_end = if bore > 0.0 {
        bore - e - 0.2
    } else {
        -e - 0.05
    };
    let mut path = Path::new(job, p, max_rpm, Speed::Css(100.0));
    let r0 = path
        .stock
        .max_radius(z_cut - w - 1.0, z_cut + p.chamfer + 1.0)
        .ok_or("there is no stock where the part is cut off")?;
    if r0 - bore > ins.reach {
        return Err(format!(
            "the blade reaches {:.1} mm, but parting needs {:.1} mm",
            ins.reach,
            r0 - bore
        ));
    }
    let f = p.feed.unwrap_or(0.08);
    path.slow = f;
    let safe = job.stock.r_max + p.clearance;
    let z_out = job.stock.z_max + p.clearance + 3.0;
    path.rapid([z_out, safe]);
    path.rapid([z, safe]);
    path.rapid([z, r0 + 0.5]);
    path.passes += 1;
    if p.chamfer > 0.0 {
        let r_part = job
            .part
            .as_ref()
            .and_then(|q| eval(&q.od_profile, z_cut + p.chamfer + 0.01))
            .unwrap_or(r0);
        let c = p.chamfer;
        let modelled = job
            .part
            .as_ref()
            .and_then(|q| eval(&q.od_profile, z_cut + 0.05 * c))
            .is_none_or(|r| r < r_part - 0.5 * c);
        if !modelled {
            job.warnings.push(
                "the part model has no chamfer at the parted edge, so verification will report the chamfer as a gouge"
                    .into(),
            );
        }
        // Room for the chamfer move, then cut it with the blade's front
        // corner. Its nose centre runs parallel to the chamfer.
        path.feed([z, r_part - c - 1.0], f);
        path.rapid([z, r0 + 0.5]);
        let k = e * std::f64::consts::FRAC_1_SQRT_2;
        let corner = |s: f64| [z + s - k + e, r_part - c + s + k - e];
        if ins.hand < 0.0 {
            return Err("the parting chamfer needs a right-hand or neutral blade".into());
        }
        let s = r0 + 0.5 - (r_part - c);
        path.rapid(corner(s));
        path.feed(corner(0.0), f);
        path.feed([z, corner(0.0)[1]], f);
        path.passes += 1;
    }
    // Slow down for the last part of the cut, where the piece comes free.
    let slow = (bore + 2.5).min(r0 * 0.6);
    let mut v = path.at.map_or(r0, |a| a[1]);
    for (to, k) in [(slow, 1.0), (x_end, 0.5)] {
        while v > to + 1e-6 {
            let next = p.peck.map_or(to, |d| (v - d).max(to));
            path.feed([z, next], k * f);
            v = next;
            if p.peck.is_some() && v > to + 1e-6 {
                path.rapid([z, v + 0.3]);
            }
        }
    }
    path.rapid([z, safe]);
    path.rapid([z_out, safe]);
    let extra = json!({
        "part_off": true,
        "z_cut": z_cut,
        "x_end": round(x_end, 3),
        "blade_width_mm": w,
        "chamfer_mm": p.chamfer,
    });
    Ok((path, extra))
}

fn turn_thread(job: &mut Job, p: &TurnParams, max_rpm: f64) -> Planned {
    let ins = insert_of(job, &[InsertKind::Thread], "turn_thread")?;
    let internal = side_of(p, &ins)? == Side::Id;
    let pitch = p
        .pitch
        .or(p.tpi.map(|n| 25.4 / n))
        .or(ins.thread_pitch)
        .ok_or("give pitch or tpi")?;
    if let Some(t) = ins.thread_pitch.filter(|t| (t - pitch).abs() > 0.01) {
        job.warnings.push(format!(
            "the insert is for {t:.3} mm pitch, the thread has {pitch:.3} mm"
        ));
    }
    let lead = pitch * f64::from(p.starts.max(1));
    if p.starts > 1 {
        return Err("multi-start threads are not planned; cut each start as its own thread with the lead as pitch and z_start shifted by the pitch".into());
    }
    let front = job
        .stock
        .z_max
        .max(job.part.as_ref().map_or(f64::MIN, |q| q.z_max));
    let z0 = p
        .z_start
        .or(job.part.as_ref().map(|q| q.z_max))
        .unwrap_or(front);
    let z1 = p
        .z_end
        .or(p.depth.map(|d| z0 - d))
        .ok_or("give z_end, where the thread stops")?;
    if z1 >= z0 {
        return Err(format!("z_end ({z1}) must lie behind z_start ({z0})"));
    }
    let half = ins.cut.iter().map(|q| q[0]).fold(0.0, f64::max);
    if let Some(c) = job.chuck.filter(|c| z1 - half - 1.0 < c + CHUCK_CLEARANCE) {
        return Err(format!("the thread ends too close to the chuck (Z{c:.2})"));
    }
    let taper = p.taper.unwrap_or(if p.npt { 1.0 / 16.0 } else { 0.0 }) / 2.0;
    // A bore narrows as a shaft widens.
    let taper = if internal { -taper } else { taper };
    let surface = match (p.diameter, &job.part) {
        (Some(d), _) => d / 2.0,
        (None, Some(q)) => {
            let prof = if internal {
                &q.id_profile
            } else {
                &q.od_profile
            };
            eval(prof, 0.5 * (z0 + z1))
                .filter(|r| *r > 0.0)
                .map(|r| r - taper * 0.5 * (z0 - z1))
                .ok_or("give diameter: the part has no surface to thread there")?
        }
        _ => return Err("give diameter, the surface being threaded".into()),
    };
    let height = p.thread_depth.unwrap_or(
        pitch
            * if p.npt {
                0.8
            } else if internal {
                0.5413
            } else {
                0.6134
            },
    );
    // Room to get up to speed.
    let run_in = (3.0 * lead).max(3.0);
    let z_start = z0 + run_in;
    let end_r = surface + taper * (z0 - z1);
    let (r_clear, r_safe) = if internal {
        let (r, _) = stock_bore(&job.stock)
            .ok_or("the stock has no bore open at the front; drill it first (turn_drill)")?;
        let c = bar_clearance(&ins, r.min(surface).min(end_r), p.clearance)?;
        (c, c)
    } else {
        let hi = surface.max(end_r);
        (
            hi + 1.0f64.max(0.5 * height),
            job.stock.r_max.max(hi) + p.clearance,
        )
    };
    let mut spec = ThreadSpec {
        lead,
        internal,
        r_surface: surface - taper * run_in,
        taper,
        z_start,
        z_end: z1,
        height,
        first_depth: p.first_depth.unwrap_or((0.3 * height).clamp(0.08, 0.45)),
        min_depth: p.min_depth,
        finish_allowance: p.finish_allowance.min(0.3 * height),
        finish_passes: p.finish_passes,
        spring_passes: p.spring_passes.max(1),
        infeed_deg: p.infeed_deg,
        profile_deg: ins.thread_profile_deg,
        r_clear,
    };
    spec.first_depth = spec.first_depth.min(height);
    let mut path = Path::new(job, p, max_rpm, Speed::Fixed(100.0, surface));
    // The Z axis has to keep up with the spindle.
    let z_rate = job
        .def
        .axis_index("Z")
        .and_then(|i| job.def.axes[i].max_rate);
    if let (Some(rate), Some(n)) = (z_rate, path.rpm) {
        let top = (0.7 * rate / lead).floor();
        if n > top {
            job.warnings.push(format!(
                "spindle speed lowered from {n:.0} to {top:.0} rpm so the Z axis can follow the lead"
            ));
            path.rpm = Some(top);
        }
    }
    path.turning.thread = Some(spec.clone());
    path.slow = 0.1;
    let passes = spec.passes();
    let z_out = front.max(spec.cycle_z()) + p.clearance;
    path.rapid([z_out, r_safe]);
    path.rapid([z_out, r_clear]);
    for q in &passes {
        path.rapid([q.from[0], r_clear]);
        path.rapid(q.from);
        path.feed(q.to, lead);
        path.passes += 1;
        path.rapid([q.to[0], r_clear]);
        path.rapid([q.from[0], r_clear]);
    }
    path.rapid([z_out, r_clear]);
    if path.slowed > 0 {
        return Err("the tool would hit the stock on the way to the thread; turn the thread diameter first, and give z_start and the clearance behind shoulders".into());
    }
    let extra = json!({
        "mode": if internal { "id" } else { "od" },
        "lead_mm": lead,
        "thread_depth_mm": round(height, 4),
        "taper_on_diameter": 2.0 * taper.abs(),
        "depths_mm": spec.depths().iter().map(|d| round(*d, 4)).collect::<Vec<_>>(),
        "infeed_deg": spec.infeed_deg,
        "z_start": round(z_start, 3),
        "z_end": z1,
    });
    Ok((path, extra))
}

fn turn_drill(job: &mut Job, p: &TurnParams, max_rpm: f64) -> Planned {
    let front = p.z_start.unwrap_or(job.stock.z_max);
    let bar = job.asm.insert().cloned();
    let cycle = p
        .cycle
        .clone()
        .unwrap_or_else(|| if bar.is_some() { "bore" } else { "drill" }.into())
        .to_ascii_lowercase();
    let part = job.part.clone();
    let bottom = match (p.depth, p.z_end, cycle.as_str()) {
        (Some(d), _, _) => front - d,
        (_, Some(z), _) => z,
        (_, _, "spot") => front - 2.0,
        _ => {
            let q = part
                .as_ref()
                .filter(|q| {
                    q.id_profile
                        .last()
                        .is_some_and(|e| e[0] > q.z_max - 1e-3 && e[1] > 0.0)
                })
                .ok_or("give depth or z_end: the part has no centre bore to take it from")?;
            let b = q.id_profile[0][0];
            if b <= q.z_min + 1e-6 {
                b - 1.0
            } else {
                b
            }
        }
    };
    if bottom >= front {
        return Err("the hole has no depth; check depth, z_start and z_end".into());
    }
    if let Some(c) = job.chuck.filter(|c| bottom < c + CHUCK_CLEARANCE) {
        return Err(format!(
            "the hole goes to Z{bottom:.2}, into the chuck (Z{c:.2}); give a smaller depth"
        ));
    }
    if let Some(ins) = bar {
        if cycle != "bore" || ins.side != Side::Id || ins.kind != InsertKind::General {
            return Err(format!(
                "cycle {cycle} with T{} needs a drill, or cycle bore with a boring bar",
                job.asm.def.number
            ));
        }
        let (r0, _) = stock_bore(&job.stock)
            .ok_or("the stock has no bore open at the front; drill it first")?;
        let r = p
            .diameter
            .map(|d| d / 2.0)
            .or_else(|| {
                let q = part.as_ref()?;
                eval(&q.id_profile, 0.5 * (q.z_max + bottom.max(q.z_min)))
            })
            .ok_or("give diameter, the bore to cut")?;
        let safe = bar_clearance(&ins, r0, p.clearance)?;
        let mut path = Path::new(job, p, max_rpm, Speed::Css(150.0));
        let f = p.feed.unwrap_or(0.1);
        path.slow = f;
        let z_in = front + p.clearance;
        path.rapid([z_in + 3.0, safe]);
        let n = ((r - r0).max(0.0) / p.stepdown - 1e-6).ceil().max(1.0) as usize;
        for k in 1..=n {
            let x = r0.min(r) + (r - r0.min(r)) * k as f64 / n as f64;
            path.rapid([z_in, x]);
            path.feed([bottom, x], f);
            path.dwell(f);
            path.passes += 1;
            path.feed([bottom + 0.1, x - 0.2], f);
            path.rapid([bottom + 0.1, safe.min(x - 0.2)]);
            path.rapid([z_in, safe.min(x - 0.2)]);
        }
        path.rapid([z_in + 3.0, safe]);
        let extra = json!({"cycle": "bore", "diameter_mm": round(2.0 * r, 3), "z_bottom": bottom});
        return Ok((path, extra));
    }

    let d = job.asm.cutter_diameter();
    if d <= 0.0 {
        return Err(format!(
            "tool T{} has no cutter section",
            job.asm.def.number
        ));
    }
    let bore = part.as_ref().and_then(|q| {
        eval(
            &q.id_profile,
            0.5 * (front.min(q.z_max) + bottom.max(q.z_min)),
        )
    });
    if let Some(r) = bore.filter(|r| cycle != "spot" && *r > 0.0 && d / 2.0 > r + 1e-3) {
        return Err(format!(
            "the {d:.2} mm drill is larger than the part's {:.2} mm bore",
            2.0 * r
        ));
    }
    let mut path = Path::new(job, p, max_rpm, Speed::Fixed(60.0, d / 2.0));
    let f = p.feed.unwrap_or((0.015 * d).clamp(0.03, 0.3));
    path.slow = f;
    let z_in = front + p.clearance;
    path.rapid([z_in + 3.0, 0.0]);
    path.rapid([z_in, 0.0]);
    let peck = p.peck.unwrap_or(match cycle.as_str() {
        "peck" | "chip_break" => d,
        _ => f64::INFINITY,
    });
    let mut z = front;
    while z > bottom + 1e-6 {
        z = (z - peck).max(bottom);
        path.feed([z, 0.0], f);
        path.passes += 1;
        if z > bottom + 1e-6 {
            if cycle == "chip_break" {
                path.rapid([z + 0.5, 0.0]);
            } else {
                path.rapid([z_in, 0.0]);
                path.rapid([z + 0.5, 0.0]);
            }
        }
    }
    path.dwell(f);
    match cycle.as_str() {
        "bore" => path.feed([z_in, 0.0], f),
        "spot" | "drill" | "peck" | "chip_break" => {}
        c => {
            return Err(format!(
                "cycle must be spot, drill, peck, chip_break or bore, not '{c}'"
            ))
        }
    }
    path.rapid([z_in, 0.0]);
    path.rapid([z_in + 3.0, 0.0]);
    let extra = json!({"cycle": cycle, "diameter_mm": d, "z_bottom": bottom});
    Ok((path, extra))
}
