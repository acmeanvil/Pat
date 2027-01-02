//! G-code simulation and checking.
//!
//! Replays a program on a machine model the way the control would move the
//! axes, sampling each move, and reports:
//!
//! - axis soft-limit violations, including mid-move overtravel in TCP mode;
//! - moves that pass close to the kinematic singularity while the primary
//!   rotary swings;
//! - rotary flips (large rotary swings inside one cutting move);
//! - non-TCP moves whose tool tip strays from a straight line, i.e. the post
//!   did not linearise enough;
//! - feed problems (no feed set, missing F in inverse-time mode);
//! - G68.2 moves made without aligning the tool (missing G53.1);
//! - undefined work offsets and subroutines;
//! - unsupported or unknown codes.
//!
//! Subroutines are expanded first ([`crate::subs`]); canned cycles, work
//! offsets and tilted planes are executed as the control would.
//!
//! On lathes (machines with a `[turning]` section) work turned by the main
//! spindle is checked as a body of revolution: insert, holder, part, chuck
//! and stock are compared in the ZX plane, where the work sweeps its full
//! revolution. What turning removes is carried over to the voxel stock, so
//! live-tool moves later in the program meet the turned shape.
//!
//! It also estimates cycle time (acceleration-aware when the machine file has
//! `max_accel` for every axis, see [`crate::planner`]) and records axis travel
//! ranges. The output is plain serialisable data so a UI or an AI agent can
//! consume it directly.

use crate::collision::{MoveClass, Role, World};
use crate::gcode::parse_program;
use crate::geom::{Aabb, Bvh};
use crate::interp::{
    interpret, ArcCenter, Coords, Cycle, Event, Feed, InterpOptions, Motion, MotionKind, Plane,
    Severity, Spindle, SpindleMode, ThreadCycle, TiltedPlane,
};
use crate::kinematics::Link;
use crate::kinematics::{KinError, Kinematics, Pose};
use crate::machine::{MachineDef, ToolMount};
use crate::math::{Mat3, Vec3};
use crate::planner::{plan_time, PlanSeg};
use crate::post::{css_rpm, ThreadSpec};
use crate::spun::{spun_profile, TurnStock2D, SLICE};
use crate::stock::{CutterShape, Voxels};
use crate::subs::expand;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashSet};
use std::sync::Arc;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct SimOptions {
    /// Tool lengths by tool number (mm).
    pub tool_lengths: BTreeMap<u32, f64>,
    /// Tool length before the first tool change, and for unknown tools.
    /// Defaults to the machine's `default_tool_length`.
    pub tool_length: Option<f64>,
    /// Allowed tool-tip deviation from a straight line on non-TCP moves (mm).
    pub tip_tolerance: f64,
    /// Rotary sampling step (degrees).
    pub sample_deg: f64,
    /// Cutting moves with a rotary swing larger than this are flagged (degrees).
    pub flip_threshold_deg: f64,
    /// Chord tolerance used to break arcs into lines (mm).
    pub arc_tolerance: f64,
    /// Record the machine state at the end of every move.
    pub record_trace: bool,
    /// Stop recording issues after this many.
    pub max_issues: usize,
    /// Work offsets (part zero in the base frame, like `wcs_origin`) that
    /// override or extend the machine file's, e.g. {"G55": [100, 0, 0]}.
    pub work_offsets: BTreeMap<String, Vec3>,
    /// Read `P` dwell words as milliseconds (Fanuc / Haas).
    pub dwell_p_milliseconds: bool,
    /// Tool, part, fixture and machine geometry. When present, every move
    /// is checked for collisions.
    #[serde(skip)]
    pub world: Option<Arc<World>>,
    /// Tool number in the spindle at program start (for collision checks
    /// before the first M6).
    pub initial_tool: Option<u32>,
    /// Collision sampling step along linear motion (mm).
    pub collision_step_mm: f64,
    /// Simulate material removal on the scene's stock bodies (needs a world
    /// with stock and tool cutter geometry): reports rapids into stock,
    /// holders rubbing stock, gouges into the part, and removed volume.
    pub simulate_stock: bool,
    /// Voxel size for stock simulation (mm).
    pub stock_resolution: f64,
    /// Cuts into the part shallower than this are not gouges (mm).
    pub gouge_tolerance: f64,
    /// Include the remaining voxel stock boundary mesh (`vertices`, `indices`) in the report.
    #[serde(default)]
    pub return_stock_mesh: bool,
}

impl Default for SimOptions {
    fn default() -> Self {
        SimOptions {
            tool_lengths: BTreeMap::new(),
            tool_length: None,
            tip_tolerance: 0.01,
            sample_deg: 0.5,
            flip_threshold_deg: 90.0,
            arc_tolerance: 0.002,
            record_trace: false,
            max_issues: 500,
            work_offsets: BTreeMap::new(),
            dwell_p_milliseconds: false,
            world: None,
            initial_tool: None,
            collision_step_mm: 1.0,
            simulate_stock: false,
            stock_resolution: 0.5,
            gouge_tolerance: 0.05,
            return_stock_mesh: false,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Issue {
    pub line: usize,
    pub severity: Severity,
    pub code: String,
    pub message: String,
    /// WCS tool-tip position [x, y, z] where the issue occurred, if known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub position: Option<[f64; 3]>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AxisRange {
    pub axis: String,
    pub min: f64,
    pub max: f64,
    pub limit_min: Option<f64>,
    pub limit_max: Option<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TracePoint {
    pub line: usize,
    pub rapid: bool,
    /// Machine joint values.
    pub joints: Vec<f64>,
    pub tip: Vec3,
    pub axis: Vec3,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool: Option<u32>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StockMesh {
    pub vertices: Vec<[f64; 3]>,
    pub indices: Vec<[u32; 3]>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Report {
    pub machine: String,
    /// No errors were found.
    pub ok: bool,
    pub errors: usize,
    pub warnings: usize,
    pub issues: Vec<Issue>,
    pub moves: usize,
    pub cutting_time_s: f64,
    pub rapid_time_s: f64,
    pub dwell_time_s: f64,
    pub cutting_length_mm: f64,
    /// Material-removal results when stock simulation ran.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stock: Option<StockReport>,
    /// Remaining machined voxel stock boundary mesh when `return_stock_mesh` is set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_mesh: Option<StockMesh>,
    /// Best available total time estimate (seconds).
    pub cycle_time_s: f64,
    /// "acceleration" (look-ahead planner) or "feed-rate" (no acceleration
    /// limits in the machine file).
    pub cycle_time_model: String,
    pub axis_ranges: Vec<AxisRange>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub trace: Option<Vec<TracePoint>>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MachineTraceFrame {
    pub line: usize,
    pub rapid: bool,
    pub tool: Option<u32>,
    pub joints: Vec<f64>,
    pub tip: [f64; 3],
    pub axis: [f64; 3],
    pub table_t: [f64; 3],
    pub table_z: [f64; 3],
    pub head_t: [f64; 3],
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MachineTraceReport {
    pub machine: String,
    pub axes: Vec<String>,
    pub rotary_axes: Vec<String>,
    pub frame_count: usize,
    pub cycle_time_s: f64,
    pub frames: Vec<MachineTraceFrame>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock: Option<StockReport>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_mesh: Option<StockMesh>,
}

/// Simulate G-code and return downsampled animated machine kinematics frames (plus optional machined stock mesh).
pub fn machine_trace(
    def: &MachineDef,
    program: &str,
    opts: &SimOptions,
    max_frames: usize,
) -> MachineTraceReport {
    let mut o = opts.clone();
    o.record_trace = true;
    let rep = simulate(def, program, &o);
    let raw = rep.trace.unwrap_or_default();
    let cap = max_frames.max(2);
    let stride = (raw.len() / cap).max(1);
    let kin = Kinematics::new(
        def.clone(),
        opts.tool_length.unwrap_or(def.default_tool_length),
    )
    .ok();
    let table_link = kin
        .as_ref()
        .and_then(|k| k.link("table"))
        .unwrap_or(Link::Base);

    let mut frames = Vec::with_capacity(raw.len().min(cap + 2));
    for (idx, tp) in raw.iter().enumerate() {
        if idx != 0 && idx + 1 != raw.len() && idx % stride != 0 {
            continue;
        }
        let (table_t, table_z, head_t) = if let Some(k) = &kin {
            let t_iso = k.link_iso(table_link, &tp.joints);
            let h_iso = k.link_iso(Link::Tool, &tp.joints);
            let tz = t_iso.apply_vec(Vec3::Z);
            (
                [t_iso.t.x, t_iso.t.y, t_iso.t.z],
                [tz.x, tz.y, tz.z],
                [h_iso.t.x, h_iso.t.y, h_iso.t.z],
            )
        } else {
            (
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [tp.tip.x, tp.tip.y, tp.tip.z],
            )
        };
        frames.push(MachineTraceFrame {
            line: tp.line,
            rapid: tp.rapid,
            tool: tp.tool,
            joints: tp.joints.clone(),
            tip: [tp.tip.x, tp.tip.y, tp.tip.z],
            axis: [tp.axis.x, tp.axis.y, tp.axis.z],
            table_t,
            table_z,
            head_t,
        });
    }

    MachineTraceReport {
        machine: def.name.clone(),
        axes: def.axes.iter().map(|a| a.name.clone()).collect(),
        rotary_axes: def
            .axes
            .iter()
            .filter(|a| a.is_rotary())
            .map(|a| a.name.clone())
            .collect(),
        frame_count: frames.len(),
        cycle_time_s: rep.cycle_time_s,
        frames,
        stock: rep.stock,
        stock_mesh: rep.stock_mesh,
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StockReport {
    pub resolution_mm: f64,
    pub initial_mm3: f64,
    pub removed_mm3: f64,
    pub remaining_mm3: f64,
}

/// Fallback rapid rates when the machine file gives none.
const DEFAULT_RAPID_MM: f64 = 10_000.0;
const DEFAULT_RAPID_DEG: f64 = 3_600.0;

pub fn simulate(def: &MachineDef, program: &str, opts: &SimOptions) -> Report {
    let mut sim = Sim::new(def, opts);
    match parse_program(program) {
        Err(e) => sim.issue(e.line, Severity::Error, "parse", e.msg),
        Ok(blocks) => {
            let (blocks, errors) = expand(&blocks);
            for e in errors {
                sim.issue(e.line, Severity::Error, "subroutine", e.msg);
            }
            let names: Vec<String> = def.axes.iter().map(|a| a.name.clone()).collect();
            let iopts = InterpOptions {
                dwell_p_milliseconds: opts.dwell_p_milliseconds,
                lathe: def.turning.as_ref().map(|t| t.x_diameter_mode),
            };
            for ev in interpret(&blocks, &names, &iopts) {
                sim.event(ev);
            }
        }
    }
    sim.finish()
}

struct Sim<'a> {
    def: &'a MachineDef,
    opts: &'a SimOptions,
    kin: Option<Kinematics>,
    q: Vec<f64>,
    issues: Vec<Issue>,
    seen: HashSet<(usize, String)>,
    dropped: usize,
    moves: usize,
    cut_s: f64,
    rapid_s: f64,
    dwell_s: f64,
    cut_len: f64,
    lo: Vec<f64>,
    hi: Vec<f64>,
    trace: Option<Vec<TracePoint>>,
    tool_length: f64,
    wcs: String,
    plan: Vec<PlanSeg>,
    stop_next: bool,
    cycle_initial: Option<f64>,
    tool: Option<u32>,
    stock: Option<Voxels>,
    part_core: Option<Voxels>,
    stock_initial: f64,
    /// Tool-tip travel since the last holder-vs-stock check.
    since_rub_check: f64,
    last_tip: Option<Vec3>,
    /// Cutter pose (table frame) at the previous stock sample.
    last_pose: Option<Pose>,
    lathe: Option<Lathe>,
}

/// State for work turned by the main spindle.
#[derive(Default)]
struct Lathe {
    spindle: Spindle,
    /// Mount announced by the program for its tool.
    mount: Option<ToolMount>,
    /// Revolved bodies other than stock: name, role, material.
    bodies: Vec<(String, Role, TurnStock2D)>,
    stock: Option<TurnStock2D>,
    /// Lead of the thread the previous move cut: the tool leaves through it.
    thread: Option<f64>,
    /// The voxel stock changed since `stock` last matched it.
    milled: bool,
}

/// Rotation of a G68.2 frame: intrinsic Z-X-Z Euler angles.
fn tilt_rotation(p: &TiltedPlane) -> Mat3 {
    let e = p.euler_deg;
    Mat3::rotation(Vec3::Z, e.x.to_radians())
        .mul_mat(&Mat3::rotation(Vec3::X, e.y.to_radians()))
        .mul_mat(&Mat3::rotation(Vec3::Z, e.z.to_radians()))
}

impl<'a> Sim<'a> {
    fn new(def: &'a MachineDef, opts: &'a SimOptions) -> Self {
        let n = def.axes.len();
        let mut s = Sim {
            def,
            opts,
            kin: None,
            q: vec![0.0; n],
            issues: Vec::new(),
            seen: HashSet::new(),
            dropped: 0,
            moves: 0,
            cut_s: 0.0,
            rapid_s: 0.0,
            dwell_s: 0.0,
            cut_len: 0.0,
            lo: vec![f64::INFINITY; n],
            hi: vec![f64::NEG_INFINITY; n],
            trace: opts.record_trace.then(Vec::new),
            tool_length: opts
                .initial_tool
                .and_then(|t| opts.tool_lengths.get(&t).copied())
                .or(opts.tool_length)
                .or_else(|| {
                    let t = opts.initial_tool?;
                    Some(opts.world.as_ref()?.tool(t)?.def.gauge_length)
                })
                .unwrap_or(def.default_tool_length),
            wcs: "G54".into(),
            plan: Vec::new(),
            stop_next: true,
            cycle_initial: None,
            tool: opts.initial_tool,
            stock: None,
            part_core: None,
            stock_initial: 0.0,
            since_rub_check: f64::INFINITY,
            last_tip: None,
            last_pose: None,
            lathe: def.turning.as_ref().map(|_| Lathe::default()),
        };
        s.init_stock();
        s.init_lathe();
        s.rebuild_kinematics(0);
        s
    }

    fn work_offset(&self, name: &str) -> Option<Vec3> {
        let key = name.to_ascii_uppercase();
        self.opts
            .work_offsets
            .iter()
            .find(|(k, _)| k.to_ascii_uppercase() == key)
            .map(|(_, v)| *v)
            .or_else(|| self.def.work_offset(name))
    }

    /// Rebuild kinematics for the current tool length and work offset.
    fn rebuild_kinematics(&mut self, line: usize) {
        let origin = match self.work_offset(&self.wcs) {
            Some(o) => o,
            None => {
                let name = self.wcs.clone();
                self.issue(
                    line,
                    Severity::Error,
                    "work_offset",
                    format!("work offset {name} is not defined in the machine file or options; using G54"),
                );
                self.def.wcs_origin
            }
        };
        let mut def = self.def.with_wcs(origin);
        if let Some(l) = &self.lathe {
            let fixed = self
                .opts
                .world
                .as_ref()
                .zip(self.tool)
                .and_then(|(w, t)| w.tool(t)?.def.fixed_mount());
            if let (Some(a), Some(b), false) = (fixed, l.mount, def.has_head_rotary()) {
                if a != b && self.tool.is_some() {
                    self.issue(
                        line,
                        Severity::Error,
                        "tool_mount",
                        format!("the program expects its tool mounted {b:?}, but the setup has it {a:?}"),
                    );
                }
            }
            let l = self.lathe.as_ref().and_then(|l| l.mount);
            def = def.with_tool_mount(fixed.or(l).unwrap_or(ToolMount::Axial));
        }
        match Kinematics::new(def, self.tool_length) {
            Ok(k) => self.kin = Some(k),
            Err(e) => self.issue(line, Severity::Error, "kinematics", e.to_string()),
        }
    }

    fn set_tool_length(&mut self, line: usize, len: f64) {
        self.tool_length = len;
        self.rebuild_kinematics(line);
    }

    fn select_wcs(&mut self, line: usize, wcs: &str) {
        if wcs != self.wcs {
            self.wcs = wcs.to_string();
            self.rebuild_kinematics(line);
        }
    }

    fn issue(&mut self, line: usize, severity: Severity, code: &str, message: String) {
        self.issue_keyed(line, severity, code, code, message);
    }

    /// Like [`Self::issue`], deduplicated on (line, `key`) instead of
    /// (line, code), so distinct collisions on one line are all reported.
    fn issue_keyed(
        &mut self,
        line: usize,
        severity: Severity,
        code: &str,
        key: &str,
        message: String,
    ) {
        let position = self
            .last_pose
            .map(|p| [p.tip.x, p.tip.y, p.tip.z])
            .or_else(|| self.last_tip.map(|p| [p.x, p.y, p.z]));
        self.issue_keyed_at(line, severity, code, key, message, position);
    }

    fn issue_keyed_at(
        &mut self,
        line: usize,
        severity: Severity,
        code: &str,
        key: &str,
        message: String,
        position: Option<[f64; 3]>,
    ) {
        // One issue per (line, key) keeps reports readable.
        if !self.seen.insert((line, key.to_string())) {
            return;
        }
        if self.issues.len() >= self.opts.max_issues {
            self.dropped += 1;
            return;
        }
        self.issues.push(Issue {
            line,
            severity,
            code: code.to_string(),
            message,
            position,
        });
    }

    fn event(&mut self, ev: Event) {
        match ev {
            Event::Note {
                line,
                severity,
                code,
                message,
            } => self.issue(line, severity, code, message),
            Event::ToolChange { line, tool } => {
                self.tool = Some(tool);
                self.last_pose = None;
                let from_world = self
                    .opts
                    .world
                    .as_ref()
                    .and_then(|w| w.tool(tool))
                    .map(|t| t.def.gauge_length);
                if self.opts.world.is_some() && from_world.is_none() {
                    self.issue(
                        line,
                        Severity::Warning,
                        "tool_geometry",
                        format!(
                            "T{tool} has no geometry in the scene; it is not collision checked"
                        ),
                    );
                }
                let len = match self.opts.tool_lengths.get(&tool).copied().or(from_world) {
                    Some(l) => l,
                    None => {
                        let l = self
                            .opts
                            .tool_length
                            .unwrap_or(self.def.default_tool_length);
                        self.issue(
                            line,
                            Severity::Warning,
                            "tool_length",
                            format!("no length given for T{tool}; using {l} mm"),
                        );
                        l
                    }
                };
                self.set_tool_length(line, len);
            }
            Event::Dwell { seconds, .. } => {
                self.dwell_s += seconds;
                self.stop_next = true;
            }
            Event::Stop { .. } | Event::End { .. } => self.stop_next = true,
            Event::Motion(m) => {
                self.select_wcs(m.line, &m.wcs.clone());
                self.motion(m);
            }
            Event::Mount { mount, .. } => {
                if let Some(l) = self.lathe.as_mut() {
                    l.mount = Some(mount);
                }
            }
            Event::Spindle { line, spindle } => self.spindle(line, spindle),
            Event::Thread(c) => self.thread_cycle(c),
            Event::Cycle(c) => {
                self.select_wcs(c.line, &c.wcs.clone());
                self.cycle(c);
            }
            Event::AlignToolAxis { line, plane } => self.align_tool(line, &plane),
        }
    }

    /// G53.1: turn the rotaries so the tool axis matches the plane normal.
    fn align_tool(&mut self, line: usize, plane: &TiltedPlane) {
        let Some(kin) = self.kin.clone() else { return };
        let want = tilt_rotation(plane).mul_vec(Vec3::Z);
        let tip = kin.forward(&self.q).tip;
        match kin.inverse(&Pose { tip, axis: want }, Some(&self.q)) {
            Ok(sol) => {
                let mut axes = vec![None; self.q.len()];
                for &i in kin.rotary_axes() {
                    axes[i] = Some(sol.joints[i]);
                }
                let m = Motion {
                    line,
                    kind: MotionKind::Rapid,
                    axes,
                    incremental: false,
                    coords: Coords::Machine,
                    wcs: self.wcs.clone(),
                    feed: Feed::Missing,
                    exact_stop: true,
                };
                self.motion(m);
            }
            Err(e) => self.issue(
                line,
                Severity::Error,
                "tilted_plane",
                format!("G53.1 cannot align the tool with the plane: {e}"),
            ),
        }
    }

    /// Current position expressed in the coordinates of `mode`.
    fn mode_coords(&self, kin: &Kinematics, mode: Coords, q: &[f64]) -> Vec<f64> {
        match mode {
            Coords::Machine => q.to_vec(),
            Coords::Program => kin.to_program(q),
            Coords::Lathe | Coords::Polar => {
                let polar = mode == Coords::Polar;
                let tip = if polar {
                    kin.forward(q).tip
                } else {
                    kin.lathe_tip(q)
                };
                let mut m = q.to_vec();
                for (k, &i) in kin.linear_axes().iter().enumerate() {
                    m[i] = tcp_component(&self.def.axes[i].name, tip, k);
                }
                if let (true, Some(c)) = (polar, kin.work_spindle_axis()) {
                    m[c] = tip.y;
                    if let Some(y) = self.def.axis_index("Y") {
                        m[y] = 0.0;
                    }
                }
                m
            }
            Coords::Tcp | Coords::Tilted(_) => {
                let mut tip = kin.forward(q).tip;
                if let Coords::Tilted(p) = mode {
                    tip = tilt_rotation(&p).transpose().mul_vec(tip - p.origin);
                }
                let mut m = q.to_vec();
                for (k, &i) in kin.linear_axes().iter().enumerate() {
                    m[i] = tcp_component(&self.def.axes[i].name, tip, k);
                }
                m
            }
        }
    }

    /// Machine joints for a point given in `mode` coordinates.
    fn mode_to_joints(
        &self,
        kin: &Kinematics,
        mode: Coords,
        m: &[f64],
    ) -> Result<Vec<f64>, KinError> {
        match mode {
            Coords::Machine => Ok(m.to_vec()),
            Coords::Program => Ok(kin.to_machine(m)),
            Coords::Lathe => {
                let c = kin.work_spindle_axis();
                let mut at0 = m.to_vec();
                if let Some(c) = c {
                    at0[c] = 0.0;
                }
                let mut q = kin
                    .solve_linear(&at0, self.tip_words(kin, m))
                    .ok_or(KinError::LinearSingular)?;
                if let Some(c) = c {
                    q[c] = m[c];
                }
                Ok(q)
            }
            Coords::Polar => {
                let mut tip = self.tip_words(kin, m);
                if let Some(c) = kin.work_spindle_axis() {
                    tip.y = m[c];
                }
                let axis = kin.forward(&self.q).axis;
                Ok(kin.inverse_turn(&Pose { tip, axis }, Some(&self.q))?.joints)
            }
            Coords::Tcp | Coords::Tilted(_) => {
                let mut tip = self.tip_words(kin, m);
                if let Coords::Tilted(p) = mode {
                    tip = tilt_rotation(&p).mul_vec(tip) + p.origin;
                }
                kin.solve_linear(m, tip).ok_or(KinError::LinearSingular)
            }
        }
    }

    fn tip_words(&self, kin: &Kinematics, m: &[f64]) -> Vec3 {
        let mut tip = Vec3::ZERO;
        for &i in &kin.linear_axes() {
            match self.def.axes[i].name.as_str() {
                "X" => tip.x = m[i],
                "Y" => tip.y = m[i],
                _ => tip.z = m[i],
            }
        }
        tip
    }

    fn motion(&mut self, m: Motion) {
        let Some(kin) = self.kin.clone() else { return };
        if let Coords::Tilted(p) = m.coords {
            let normal = tilt_rotation(&p).mul_vec(Vec3::Z);
            let off = kin.forward(&self.q).axis.angle_to(normal).to_degrees();
            if off > 0.01 {
                self.issue(
                    m.line,
                    Severity::Warning,
                    "tilted_plane",
                    format!("tool axis is {off:.2}° off the G68.2 plane normal; missing G53.1?"),
                );
            }
        }
        let start = self.mode_coords(&kin, m.coords, &self.q);

        let mut end = start.clone();
        if m.kind == MotionKind::Home {
            // G28: listed axes return to machine zero.
            for (i, v) in m.axes.iter().enumerate() {
                if v.is_some() {
                    end[i] = 0.0;
                }
            }
        } else {
            for (i, v) in m.axes.iter().enumerate() {
                if let Some(v) = v {
                    end[i] = if m.incremental { start[i] + v } else { *v };
                }
            }
        }

        let points: Vec<Vec<f64>> = match &m.kind {
            MotionKind::Arc {
                clockwise,
                plane,
                center,
            } => {
                match arc_points(
                    &kin,
                    self.def,
                    &start,
                    &end,
                    *clockwise,
                    *plane,
                    *center,
                    self.opts.arc_tolerance,
                ) {
                    Ok(p) => p,
                    Err(msg) => {
                        self.issue(m.line, Severity::Error, "arc", msg);
                        vec![end]
                    }
                }
            }
            _ => vec![end],
        };

        let rapid = matches!(m.kind, MotionKind::Rapid | MotionKind::Home);
        // Inverse-time feed covers the whole block; share it across arc segments.
        let segs = points.len() as f64;
        let mut prev_m = start;
        for p in points {
            self.segment(&kin, &m, rapid, &prev_m, &p, segs);
            prev_m = p;
        }
        self.moves += 1;
        if m.exact_stop {
            self.stop_next = true;
        }
    }

    /// Execute a drilling cycle as the control would, in the block's
    /// coordinate mode (so it also drills along a G68.2 plane's Z).
    fn cycle(&mut self, c: Cycle) {
        let Some(kin) = self.kin.clone() else { return };
        let Some(zi) = self.def.axis_index("Z") else {
            return;
        };
        let here = self.mode_coords(&kin, c.coords, &self.q);
        if c.first || self.cycle_initial.is_none() {
            self.cycle_initial = Some(here[zi]);
        }
        let initial = self.cycle_initial.unwrap_or(here[zi]);
        let r_level = if c.incremental { initial + c.r } else { c.r };
        let bottom = if c.incremental { r_level + c.z } else { c.z };
        if bottom > r_level {
            self.issue(
                c.line,
                Severity::Warning,
                "canned_cycle",
                "hole bottom is above the R plane".into(),
            );
        }
        let clear = if c.retract_to_r {
            r_level
        } else {
            initial.max(r_level)
        };
        let n_axes = self.q.len();

        let mv = |sim: &mut Self, kind: MotionKind, target: Vec<Option<f64>>| {
            let m = Motion {
                line: c.line,
                feed: if kind == MotionKind::Rapid {
                    Feed::Missing
                } else {
                    c.feed
                },
                kind,
                axes: target,
                incremental: false,
                coords: c.coords,
                wcs: c.wcs.clone(),
                exact_stop: true,
            };
            sim.motion(m);
        };
        let z_to = |z: f64| {
            let mut a = vec![None; n_axes];
            a[zi] = Some(z);
            a
        };
        let dwell = |sim: &mut Self, s: f64| {
            sim.dwell_s += s;
            sim.stop_next = true;
        };

        for _ in 0..c.repeats.max(1) {
            let cur = self.mode_coords(&kin, c.coords, &self.q);
            if cur[zi] < r_level {
                mv(self, MotionKind::Rapid, z_to(r_level));
            }
            let cur = self.mode_coords(&kin, c.coords, &self.q);
            let mut pos = vec![None; n_axes];
            for (i, v) in c.axes.iter().enumerate() {
                if let Some(v) = v {
                    pos[i] = Some(if c.incremental { cur[i] + v } else { *v });
                }
            }
            if pos.iter().any(|p| p.is_some()) {
                mv(self, MotionKind::Rapid, pos);
            }
            mv(self, MotionKind::Rapid, z_to(r_level));
            match c.kind {
                73 | 83 => {
                    let q = c.q.unwrap_or(r_level - bottom).max(1e-3);
                    let clearance = 0.254_f64.min(q * 0.5);
                    let mut depth = r_level;
                    while depth > bottom + 1e-9 {
                        let next = (depth - q).max(bottom);
                        if c.kind == 83 && depth < r_level {
                            mv(self, MotionKind::Rapid, z_to(depth + clearance));
                        }
                        mv(self, MotionKind::Linear, z_to(next));
                        if next > bottom + 1e-9 {
                            if c.kind == 83 {
                                mv(self, MotionKind::Rapid, z_to(r_level));
                            } else {
                                mv(self, MotionKind::Rapid, z_to(next + clearance));
                            }
                        }
                        depth = next;
                    }
                }
                _ => mv(self, MotionKind::Linear, z_to(bottom)),
            }
            match c.kind {
                82 | 88 | 89 => dwell(self, c.dwell_s),
                84 => dwell(self, c.dwell_s),
                _ => {}
            }
            match c.kind {
                84 | 85 | 89 => mv(self, MotionKind::Linear, z_to(r_level)),
                86 | 88 => self.stop_next = true,
                _ => {}
            }
            if c.kind == 88 {
                self.issue(
                    c.line,
                    Severity::Info,
                    "canned_cycle",
                    "G88 manual retract simulated as a rapid".into(),
                );
            }
            let cur = self.mode_coords(&kin, c.coords, &self.q);
            if (cur[zi] - clear).abs() > 1e-9 {
                mv(self, MotionKind::Rapid, z_to(clear));
            }
        }
    }

    fn segment(
        &mut self,
        kin: &Kinematics,
        m: &Motion,
        rapid: bool,
        a: &[f64],
        b: &[f64],
        segs: f64,
    ) {
        let line = m.line;
        let qa = self.q.clone();
        let qb = match self.mode_to_joints(kin, m.coords, b) {
            Ok(q) => q,
            Err(e) => {
                self.issue(line, Severity::Error, "kinematics", e.to_string());
                return;
            }
        };

        let rot = kin.rotary_axes();
        let max_rot = rot
            .iter()
            .map(|&i| (qb[i] - qa[i]).abs())
            .fold(0.0, f64::max);
        let mut n = if max_rot > 1e-9 {
            (max_rot / self.opts.sample_deg).ceil().max(2.0) as usize
        } else {
            1
        };
        if self.opts.world.is_some() {
            let max_lin = kin
                .linear_axes()
                .iter()
                .map(|&i| (qb[i] - qa[i]).abs())
                .fold(0.0, f64::max);
            // Stock removal sweeps exactly between samples, so the
            // collision step is fine-grained enough for it too.
            let step = self.opts.collision_step_mm.max(0.01);
            n = n.max((max_lin / step).ceil() as usize).clamp(1, 100_000);
        }

        let tip_a = kin.forward(&qa).tip;
        let tip_b = kin.forward(&qb).tip;
        let turning = self.is_turning();
        if turning {
            self.turn_step(kin, m, rapid, &qa, &qb);
        } else if self.lathe.is_some() && !rapid {
            self.check_live(line);
        }
        let mut max_dev: f64 = 0.0;
        let mut min_sing = f64::INFINITY;
        let mut tip_len = 0.0;
        let mut prev_tip = tip_a;
        let mut samples: Vec<Vec<f64>> = Vec::with_capacity(n);

        for k in 1..=n {
            let t = k as f64 / n as f64;
            let q = if k == n {
                qb.clone()
            } else {
                match m.coords {
                    Coords::Tcp | Coords::Polar => {
                        let mt: Vec<f64> = a.iter().zip(b).map(|(x, y)| x + (y - x) * t).collect();
                        match self.mode_to_joints(kin, m.coords, &mt) {
                            Ok(q) => q,
                            Err(e) => {
                                self.issue(line, Severity::Error, "kinematics", e.to_string());
                                return;
                            }
                        }
                    }
                    _ => qa.iter().zip(&qb).map(|(x, y)| x + (y - x) * t).collect(),
                }
            };
            self.check_limits(line, &q);
            if turning {
                self.check_standing(kin, line, &q);
            } else {
                self.check_collisions(kin, line, rapid, &q);
                self.stock_step(kin, line, rapid, &q);
            }
            samples.push(q.clone());
            let pose = kin.forward(&q);
            if let Some(s) = kin.singularity_angle_deg(pose.axis) {
                min_sing = min_sing.min(s);
            }
            if !matches!(m.coords, Coords::Tcp | Coords::Polar) {
                max_dev = max_dev.max(point_segment_distance(pose.tip, tip_a, tip_b));
            }
            tip_len += pose.tip.distance(prev_tip);
            prev_tip = pose.tip;
        }
        if n == 1 {
            self.check_limits(line, &qa);
        }

        if !rapid {
            if max_dev > self.opts.tip_tolerance {
                self.issue(
                    line,
                    Severity::Warning,
                    "tip_deviation",
                    format!(
                        "tool tip strays {max_dev:.3} mm from a straight line during this rotary move; \
                         linearise more finely or use TCP"
                    ),
                );
            }
            if let Some(p) = kin.primary_rotary() {
                let swing = (qb[p] - qa[p]).abs();
                if min_sing < self.def.singularity_tolerance_deg && swing > 1.0 {
                    self.issue(
                        line,
                        Severity::Warning,
                        "near_singularity",
                        format!(
                            "tool axis passes within {min_sing:.2}° of the singular direction while {} swings {swing:.1}°",
                            self.def.axes[p].name
                        ),
                    );
                }
            }
            for &i in rot {
                let d = (qb[i] - qa[i]).abs();
                if d > self.opts.flip_threshold_deg {
                    self.issue(
                        line,
                        Severity::Warning,
                        "rotary_flip",
                        format!(
                            "{} swings {d:.1}° during a cutting move",
                            self.def.axes[i].name
                        ),
                    );
                }
            }
        }

        // Time.
        let seg_s = if rapid {
            let t = (0..qa.len())
                .map(|i| {
                    let ax = &self.def.axes[i];
                    let rate = ax.max_rate.unwrap_or(if ax.is_rotary() {
                        DEFAULT_RAPID_DEG
                    } else {
                        DEFAULT_RAPID_MM
                    });
                    (qb[i] - qa[i]).abs() / rate
                })
                .fold(0.0, f64::max);
            self.rapid_s += t * 60.0;
            t * 60.0
        } else {
            let minutes = match m.feed {
                Feed::InverseTime(f) if f > 0.0 => 1.0 / f / segs,
                Feed::PerMinute(f) => {
                    let lin: f64 = kin
                        .linear_axes()
                        .iter()
                        .map(|&i| (b[i] - a[i]).powi(2))
                        .sum::<f64>()
                        .sqrt();
                    let turn: f64 = rot.iter().map(|&i| (qb[i] - qa[i]).powi(2)).sum();
                    let dist = if m.coords == Coords::Lathe {
                        // Lathe controls count degrees like millimetres.
                        (lin * lin + turn).sqrt()
                    } else if m.coords == Coords::Polar {
                        tip_len
                    } else if lin > 1e-9 {
                        lin
                    } else {
                        rot.iter()
                            .map(|&i| (b[i] - a[i]).powi(2))
                            .sum::<f64>()
                            .sqrt()
                    };
                    dist / f
                }
                Feed::PerRev(f) | Feed::Sync(f) if f > 0.0 => {
                    // The speed follows the radius under constant surface
                    // speed, so add the move up in pieces.
                    const N: usize = 16;
                    let (a, b) = (kin.lathe_tip(&qa), kin.lathe_tip(&qb));
                    let piece = a.distance(b) / N as f64;
                    (0..N)
                        .map(|i| {
                            let p = a.lerp(b, (i as f64 + 0.5) / N as f64);
                            piece / (f * self.rpm_at(p.x).max(1.0))
                        })
                        .sum()
                }
                _ => 0.0,
            };
            self.cut_s += minutes * 60.0;
            self.cut_len += tip_len;
            minutes * 60.0
        };

        // Joint-space pieces for the cycle-time planner.
        let mut prev_q = qa.clone();
        for q in &samples {
            let dq: Vec<f64> = q.iter().zip(&prev_q).map(|(b, a)| b - a).collect();
            let stop_before = std::mem::take(&mut self.stop_next);
            self.plan.push(PlanSeg {
                dq,
                nominal_s: seg_s / samples.len() as f64,
                stop_before,
            });
            prev_q = q.clone();
        }

        if let Some(tr) = self.trace.as_mut() {
            let pose = kin.forward(&qb);
            tr.push(TracePoint {
                line,
                rapid,
                joints: qb.clone(),
                tip: pose.tip,
                axis: pose.axis,
                tool: self.tool,
            });
        }
        self.q = qb;
    }

    fn init_stock(&mut self) {
        if !self.opts.simulate_stock {
            return;
        }
        let Some(world) = self.opts.world.clone() else {
            self.issue(
                0,
                Severity::Warning,
                "stock",
                "stock simulation needs a scene".into(),
            );
            return;
        };
        let stocks = world.table_meshes(Role::Stock);
        if stocks.is_empty() {
            self.issue(
                0,
                Severity::Warning,
                "stock",
                "stock simulation needs a body with role = \"stock\"".into(),
            );
            return;
        }
        let res = self.opts.stock_resolution.max(0.05);
        let bounds = stocks
            .iter()
            .fold(Aabb::EMPTY, |b, (_, m)| b.union(m.aabb()))
            .expand(res);
        let mut v = Voxels::empty(bounds.min, bounds.max, res);
        for (_, m) in &stocks {
            v.fill_mesh(m, &Bvh::build(m));
        }
        self.stock_initial = v.volume();
        self.stock = Some(v);
        let parts = world.table_meshes(Role::Part);
        if !parts.is_empty() {
            let pb = parts
                .iter()
                .fold(Aabb::EMPTY, |b, (_, m)| b.union(m.aabb()))
                .expand(res);
            let mut p = Voxels::empty(pb.min, pb.max, res);
            for (_, m) in &parts {
                p.fill_mesh(m, &Bvh::build(m));
            }
            let k = ((self.opts.gouge_tolerance / res).ceil() as usize).max(1);
            self.part_core = Some(p.eroded(k));
        }
    }

    /// Material removal, gouge and rubbing checks at one sampled position.
    fn stock_step(&mut self, kin: &Kinematics, line: usize, rapid: bool, q: &[f64]) {
        if self.stock.is_none() {
            return;
        }
        let Some(world) = self.opts.world.clone() else {
            return;
        };
        let Some(asm) = self.tool.and_then(|t| world.tool(t)) else {
            return;
        };
        let Some(shape) = asm.cutter_shape() else {
            return;
        };
        let table = kin.link("table").unwrap_or(Link::Base);
        let frame = kin
            .link_iso(table, q)
            .inverse()
            .then(&kin.link_iso(Link::Tool, q));
        let tag = format!("T{}", asm.def.number);

        let cur = Pose {
            tip: frame.t,
            axis: frame.apply_vec(Vec3::Z),
        };
        let from = self.last_pose.unwrap_or(cur);
        self.last_pose = Some(cur);
        // Form tools are swept section by section.
        let mut pieces = asm.form_sections();
        if pieces.is_empty() {
            pieces.push((0.0, shape));
        }
        let pieces: Vec<(Pose, Pose, CutterShape)> = pieces
            .into_iter()
            .map(|(z, s)| {
                let up = |p: &Pose| Pose {
                    tip: p.tip + p.axis * z,
                    axis: p.axis,
                };
                (up(&from), up(&cur), s)
            })
            .collect();
        if let Some(core) = &self.part_core {
            if let Some(at) = pieces.iter().find_map(|(a, b, s)| core.sweep_hits(a, b, s)) {
                let at = at - kin.machine().wcs_origin;
                let msg = format!(
                    "{tag} cutter cuts into the part near X{:.2} Y{:.2} Z{:.2}",
                    at.x, at.y, at.z
                );
                self.issue(line, Severity::Error, "gouge", msg);
            }
        }
        let Some(mut stock) = self.stock.take() else {
            return;
        };
        if let Some(l) = self.lathe.as_mut() {
            l.milled = true;
        }
        let bounds = stock.bounds();
        // Rubbing is checked at the collision step, not every removal sample.
        let tip = frame.t;
        self.since_rub_check += self.last_tip.map_or(f64::INFINITY, |t| t.distance(tip));
        self.last_tip = Some(tip);
        let check_rub = self.since_rub_check >= self.opts.collision_step_mm;
        if check_rub {
            self.since_rub_check = 0.0;
        }
        for (z0, h, r) in asm
            .non_cutting_cylinders()
            .into_iter()
            .filter(|_| check_rub)
        {
            let local = Aabb {
                min: Vec3::new(-r, -r, z0),
                max: Vec3::new(r, r, z0 + h),
            };
            if local.transformed(&frame).overlaps(&bounds) && stock.cylinder_hits(&frame, z0, h, r)
            {
                let msg = format!("{tag} shank or holder rubs the remaining stock");
                self.issue(line, Severity::Error, "holder_rubs_stock", msg);
                break;
            }
        }
        if rapid {
            if pieces
                .iter()
                .any(|(a, b, s)| stock.sweep_hits(a, b, s).is_some())
            {
                for (a, b, s) in &pieces {
                    stock.sweep(a, b, s);
                }
                self.issue(
                    line,
                    Severity::Error,
                    "rapid_into_stock",
                    format!("rapid move: {tag} cutter enters the stock"),
                );
            }
        } else {
            for (a, b, s) in &pieces {
                stock.sweep(a, b, s);
            }
        }
        self.stock = Some(stock);
    }

    fn check_collisions(&mut self, kin: &Kinematics, line: usize, rapid: bool, q: &[f64]) {
        let Some(world) = self.opts.world.clone() else {
            return;
        };
        let class = if rapid {
            MoveClass::Rapid
        } else {
            MoveClass::Feed
        };
        for c in world.check(kin, q, self.tool, class, 0.0) {
            let pose = kin.forward(q);
            let pos = Some([pose.tip.x, pose.tip.y, pose.tip.z]);
            let at = format!(
                "tip at X{:.3} Y{:.3} Z{:.3}",
                pose.tip.x, pose.tip.y, pose.tip.z
            );
            let key = format!("collision:{}:{}", c.a, c.b);
            if c.a.ends_with("cutter") && c.role == crate::collision::Role::Part {
                let msg = format!("rapid move with the {} inside {} ({at})", c.a, c.b);
                self.issue_keyed_at(line, Severity::Error, "rapid_into_part", &key, msg, pos);
            } else {
                let msg = format!("{} hits {} ({at})", c.a, c.b);
                self.issue_keyed_at(line, Severity::Error, "collision", &key, msg, pos);
            }
        }
    }

    fn init_lathe(&mut self) {
        let (Some(world), true) = (self.opts.world.clone(), self.lathe.is_some()) else {
            return;
        };
        let origin = self.work_offset("G54").unwrap_or(self.def.wcs_origin);
        let mut bodies = Vec::new();
        let mut stock_meshes = Vec::new();
        for (name, role, mesh) in world.spinning_bodies(origin) {
            if role == Role::Stock {
                stock_meshes.push(mesh);
                continue;
            }
            match spun_profile(&[&mesh]) {
                Ok(p) => bodies.push((name.to_string(), role, TurnStock2D::new(&p, SLICE))),
                Err(e) => self.issue_keyed(
                    0,
                    Severity::Warning,
                    "tool_geometry",
                    name,
                    format!("body '{name}' is not checked while turning: {e}"),
                ),
            }
        }
        let mut stock = None;
        if self.opts.simulate_stock && !stock_meshes.is_empty() {
            let refs: Vec<_> = stock_meshes.iter().collect();
            stock = spun_profile(&refs)
                .ok()
                .map(|p| TurnStock2D::new(&p, SLICE));
        }
        if let Some(l) = self.lathe.as_mut() {
            l.bodies = bodies;
            l.stock = stock;
        }
    }

    /// The work turns against the current tool.
    fn is_turning(&self) -> bool {
        let Some(l) = &self.lathe else { return false };
        let insert = self
            .opts
            .world
            .as_ref()
            .zip(self.tool)
            .and_then(|(w, t)| w.tool(t))
            .is_some_and(|a| a.insert().is_some());
        insert || l.spindle.mode == SpindleMode::Turning
    }

    fn rpm_at(&self, x: f64) -> f64 {
        let Some(l) = &self.lathe else { return 0.0 };
        let max = l.spindle.max_rpm.unwrap_or(f64::INFINITY).min(
            self.def
                .turning
                .as_ref()
                .map_or(f64::INFINITY, |t| t.max_rpm),
        );
        match (l.spindle.css, l.spindle.rpm) {
            (Some(v), _) => css_rpm(v, x).min(max),
            (None, Some(s)) => s,
            _ => 0.0,
        }
    }

    fn spindle(&mut self, line: usize, s: Spindle) {
        let max = self
            .def
            .turning
            .as_ref()
            .map_or(f64::INFINITY, |t| t.max_rpm);
        if s.mode == SpindleMode::Turning {
            if s.css.is_some() && s.max_rpm.is_none() {
                self.issue_keyed(
                    line,
                    Severity::Warning,
                    "spindle",
                    "css_clamp",
                    format!("constant surface speed without a G50 limit runs up to the machine's {max:.0} rpm near the centre"),
                );
            }
            if let Some(n) = s.rpm.or(s.max_rpm).filter(|&n| n > max + 0.5) {
                self.issue(
                    line,
                    Severity::Error,
                    "spindle",
                    format!("{n:.0} rpm is above the work spindle's limit of {max:.0} rpm"),
                );
            }
        }
        let was = self.lathe.as_ref().map(|l| l.spindle.mode);
        if was != Some(s.mode) {
            self.last_pose = None;
            self.last_tip = None;
            if s.mode == SpindleMode::Live {
                self.sync_stock();
            }
        }
        if let Some(l) = self.lathe.as_mut() {
            l.spindle = s;
        }
    }

    /// Carry turned material over to the voxel stock.
    fn sync_stock(&mut self) {
        let axis = self.work_offset("G54").unwrap_or(self.def.wcs_origin);
        if let (Some(v), Some(s)) = (
            self.stock.as_mut(),
            self.lathe.as_mut().and_then(|l| l.stock.as_mut()),
        ) {
            if s.has_cut() {
                v.revolve_remove(axis, s.take_cut());
            }
        }
    }

    /// A live tool cannot cut with its spindle stopped.
    fn check_live(&mut self, line: usize) {
        let off = self
            .lathe
            .as_ref()
            .is_some_and(|l| l.spindle.mode == SpindleMode::Off);
        if off {
            self.issue_keyed(
                0,
                Severity::Error,
                "spindle",
                "spindle_off",
                format!("line {line} cuts with neither the work spindle nor a live tool running"),
            );
        }
    }

    /// Bodies that stand still while the work turns (tailstock, covers), and
    /// the turret against everything.
    fn check_standing(&mut self, kin: &Kinematics, line: usize, q: &[f64]) {
        let Some(world) = self.opts.world.clone() else {
            return;
        };
        for c in world.check_spinning(kin, q, self.tool) {
            let tip = kin.forward(q).tip;
            let msg = format!(
                "{} hits {} (tip at X{:.3} Y{:.3} Z{:.3})",
                c.a, c.b, tip.x, tip.y, tip.z
            );
            let key = format!("collision:{}:{}", c.a, c.b);
            let pos = Some([tip.x, tip.y, tip.z]);
            self.issue_keyed_at(line, Severity::Error, "collision", &key, msg, pos);
        }
    }

    /// One straight move with the work turning: cut, and check insert and
    /// holder against the revolved part, chuck and stock. The swept outlines
    /// are exact, so the move needs no sampling.
    fn turn_step(&mut self, kin: &Kinematics, m: &Motion, rapid: bool, qa: &[f64], qb: &[f64]) {
        let line = m.line;
        let (a, b) = (kin.lathe_tip(qa), kin.lathe_tip(qb));
        let Some(mut l) = self.lathe.take() else {
            return;
        };
        if !rapid && l.spindle.mode != SpindleMode::Turning {
            self.issue_keyed(
                0,
                Severity::Error,
                "spindle",
                "spindle_off",
                format!("line {line} feeds a turning tool while the work spindle is not turning"),
            );
        }
        let world = self.opts.world.clone();
        let asm = world.as_ref().zip(self.tool).and_then(|(w, t)| w.tool(t));
        let Some(asm) = asm else {
            self.lathe = Some(l);
            return;
        };
        let tag = format!("T{}", asm.def.number);
        if !rapid && (a.y.abs() > 0.01 || b.y.abs() > 0.01) {
            self.issue(
                line,
                Severity::Warning,
                "tool_mount",
                "turning off the spindle's centre height (Y is not 0)".into(),
            );
        }
        // Does the tool point the way its outline assumes?
        let want = asm
            .def
            .fixed_mount()
            .unwrap_or(ToolMount::Axial)
            .direction();
        let mut at0 = qb.to_vec();
        if let Some(c) = kin.work_spindle_axis() {
            at0[c] = 0.0;
        }
        if !rapid && kin.forward(&at0).axis.angle_to(want).to_degrees() > 0.5 {
            self.issue(
                line,
                Severity::Error,
                "tool_mount",
                format!(
                    "{tag} is not pointing along {} for turning",
                    if want == Vec3::X { "X" } else { "Z" }
                ),
            );
        }
        let (cut, rest) = match asm.insert() {
            Some(i) => (
                vec![i.outline_zx(&i.cut)],
                i.holder.iter().map(|o| i.outline_zx(o)).collect(),
            ),
            None => asm.centre_outlines(),
        };
        let (pa, pb) = ([a.z, a.x], [b.z, b.x]);
        let sweep = |o: &Vec<[f64; 2]>| crate::insert::swept(o, pa, pb);
        let cut: Vec<_> = cut.iter().map(sweep).collect();
        let rest: Vec<_> = rest.iter().map(sweep).collect();
        let first =
            |s: &TurnStock2D, os: &[Vec<[f64; 2]>], tol: f64| os.iter().find_map(|o| s.hit(o, tol));

        // The model has no thread, so a thread may cut into it.
        let thread = match m.feed {
            Feed::Sync(lead) if !rapid => Some(lead),
            _ => None,
        };
        let leaving = l.thread.take();
        l.thread = thread;
        for (name, role, body) in &l.bodies {
            let part = *role == Role::Part;
            let tol = match thread.or(leaving) {
                Some(lead) if part => 0.9 * lead,
                _ if part => self.opts.gouge_tolerance,
                _ => 0.05,
            };
            if let Some(h) = first(body, &cut, tol) {
                let pos = Some([h.x, 0.0, h.z]);
                let at = format!("near X{:.3} Z{:.3}", h.x, h.z);
                let (code, msg) = match (part, rapid) {
                    (true, true) => (
                        "rapid_into_part",
                        format!("rapid move with the {tag} cutter inside {name} ({at})"),
                    ),
                    (true, false) => (
                        "gouge",
                        format!("{tag} cutter cuts {:.2} mm into {name} {at}", h.depth),
                    ),
                    _ => ("collision", format!("{tag} cutter hits {name} ({at})")),
                };
                let key = format!("{code}:{name}");
                self.issue_keyed_at(line, Severity::Error, code, &key, msg, pos);
            }
            if let Some(h) = first(body, &rest, 0.05) {
                let pos = Some([h.x, 0.0, h.z]);
                let msg = format!("{tag} holder hits {name} (near X{:.3} Z{:.3})", h.x, h.z);
                let key = format!("collision:{tag} holder:{name}");
                self.issue_keyed_at(line, Severity::Error, "collision", &key, msg, pos);
            }
        }

        if let Some(s) = l.stock.as_mut() {
            if std::mem::take(&mut l.milled) {
                if let Some(v) = &self.stock {
                    s.shrink_to(v, kin.machine().wcs_origin);
                }
            }
            if rapid {
                if let Some(h) = first(s, &cut, 0.03) {
                    self.issue_keyed_at(
                        line,
                        Severity::Error,
                        "rapid_into_stock",
                        "rapid_into_stock",
                        format!(
                            "rapid move: {tag} cutter enters the stock near X{:.3} Z{:.3}",
                            h.x, h.z
                        ),
                        Some([h.x, 0.0, h.z]),
                    );
                }
            }
            for o in &cut {
                s.carve(o);
            }
            if let Some(h) = first(s, &rest, 0.05) {
                self.issue_keyed_at(
                    line,
                    Severity::Error,
                    "holder_rubs_stock",
                    "holder_rubs_stock",
                    format!(
                        "{tag} holder rubs the remaining stock near X{:.3} Z{:.3}",
                        h.x, h.z
                    ),
                    Some([h.x, 0.0, h.z]),
                );
            }
        }
        self.lathe = Some(l);
    }

    /// Run a G76 cycle as the control would, pass by pass.
    fn thread_cycle(&mut self, c: ThreadCycle) {
        let Some(kin) = self.kin.clone() else { return };
        let start = kin.lathe_tip(&self.q);
        let taper = c.taper / (c.z_end - start.z).min(-1e-6);
        // Where the full-depth thread is at the start Z.
        let (internal, r_deep) = match (c.peak, c.r_end) {
            (Some(i), _) => (
                i > 0.0,
                start.x + i + if i > 0.0 { c.height } else { -c.height },
            ),
            (None, Some(r)) => (r > start.x, r + c.taper),
            _ => return,
        };
        let sign = if internal { -1.0 } else { 1.0 };
        let mut spec = ThreadSpec {
            lead: c.lead,
            internal,
            r_surface: r_deep + sign * c.height,
            taper,
            z_start: start.z,
            z_end: c.z_end,
            height: c.height,
            first_depth: c.first_depth,
            min_depth: c.min_depth,
            finish_allowance: c.finish_allowance,
            finish_passes: c.finish_passes,
            spring_passes: 0,
            infeed_deg: c.infeed_deg,
            profile_deg: 60.0,
            r_clear: start.x,
        };
        // The cycle is called from the first pass, ahead of the last.
        let back = spec.cycle_z() - spec.z_start;
        spec.z_start -= back;
        spec.r_surface += taper * back;
        if start.z <= c.z_end {
            self.issue(
                c.line,
                Severity::Error,
                "canned_cycle",
                "G76 must start in front of the thread's end".into(),
            );
            return;
        }
        let (xi, zi) = match (self.def.axis_index("X"), self.def.axis_index("Z")) {
            (Some(x), Some(z)) => (x, z),
            _ => return,
        };
        let n = self.q.len();
        for p in spec.passes() {
            for (z, x, feed) in [
                (p.from[0], spec.r_clear, None),
                (p.from[0], p.from[1], None),
                (p.to[0], p.to[1], Some(c.lead)),
                (p.to[0], spec.r_clear, None),
            ] {
                let mut axes = vec![None; n];
                (axes[xi], axes[zi]) = (Some(x), Some(z));
                self.motion(Motion {
                    line: c.line,
                    kind: if feed.is_some() {
                        MotionKind::Linear
                    } else {
                        MotionKind::Rapid
                    },
                    axes,
                    incremental: false,
                    coords: Coords::Lathe,
                    wcs: self.wcs.clone(),
                    feed: feed.map_or(Feed::Missing, Feed::Sync),
                    exact_stop: true,
                });
            }
        }
        let mut axes = vec![None; n];
        (axes[xi], axes[zi]) = (Some(start.x), Some(start.z));
        self.motion(Motion {
            line: c.line,
            kind: MotionKind::Rapid,
            axes,
            incremental: false,
            coords: Coords::Lathe,
            wcs: self.wcs.clone(),
            feed: Feed::Missing,
            exact_stop: true,
        });
    }

    fn check_limits(&mut self, line: usize, q: &[f64]) {
        for (i, &v) in q.iter().enumerate() {
            self.lo[i] = self.lo[i].min(v);
            self.hi[i] = self.hi[i].max(v);
        }
        let Some(kin) = &self.kin else { return };
        for (i, v) in kin.limit_violations(q) {
            let ax = &self.def.axes[i];
            let (bound, word) = if ax.min.is_some_and(|m| v < m) {
                (ax.min, "min")
            } else {
                (ax.max, "max")
            };
            self.issue(
                line,
                Severity::Error,
                "axis_limit",
                format!(
                    "{} = {v:.3} is beyond its {word} limit {:.3}",
                    ax.name,
                    bound.unwrap_or(f64::NAN)
                ),
            );
        }
    }

    fn finish(mut self) -> Report {
        self.sync_stock();
        if self.dropped > 0 {
            self.issues.push(Issue {
                line: 0,
                severity: Severity::Info,
                code: "truncated".into(),
                message: format!("{} more issues not shown", self.dropped),
                position: None,
            });
        }
        let errors = self
            .issues
            .iter()
            .filter(|i| i.severity == Severity::Error)
            .count();
        let warnings = self
            .issues
            .iter()
            .filter(|i| i.severity == Severity::Warning)
            .count();
        let axis_ranges = self
            .def
            .axes
            .iter()
            .enumerate()
            .filter(|(i, _)| self.lo[*i].is_finite())
            .map(|(i, a)| AxisRange {
                axis: a.name.clone(),
                min: self.lo[i],
                max: self.hi[i],
                limit_min: a.min,
                limit_max: a.max,
            })
            .collect();
        let feed_total = self.cut_s + self.rapid_s + self.dwell_s;
        let (cycle_time_s, cycle_time_model) = match plan_time(self.def, &self.plan) {
            Some(t) => (t + self.dwell_s, "acceleration".to_string()),
            None => (feed_total, "feed-rate".to_string()),
        };
        let stock = self.stock.as_ref().map(|v| StockReport {
            resolution_mm: v.res,
            initial_mm3: self.stock_initial,
            removed_mm3: self.stock_initial - v.volume(),
            remaining_mm3: v.volume(),
        });
        let stock_mesh = if self.opts.return_stock_mesh {
            self.stock.as_ref().map(|v| {
                let sm = v.to_surface_mesh();
                StockMesh {
                    vertices: sm.vertices.iter().map(|p| [p.x, p.y, p.z]).collect(),
                    indices: sm.triangles,
                }
            })
        } else {
            None
        };
        Report {
            stock,
            stock_mesh,
            machine: self.def.name.clone(),
            cycle_time_s,
            cycle_time_model,
            ok: errors == 0,
            errors,
            warnings,
            issues: self.issues,
            moves: self.moves,
            cutting_time_s: self.cut_s,
            rapid_time_s: self.rapid_s,
            dwell_time_s: self.dwell_s,
            cutting_length_mm: self.cut_len,
            axis_ranges,
            trace: self.trace,
        }
    }
}

fn tcp_component(name: &str, tip: Vec3, fallback: usize) -> f64 {
    match name {
        "X" => tip.x,
        "Y" => tip.y,
        "Z" => tip.z,
        _ => tip.get(fallback),
    }
}

fn point_segment_distance(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = b - a;
    let l2 = ab.dot(ab);
    if l2 < 1e-18 {
        return p.distance(a);
    }
    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
    p.distance(a + ab * t)
}

/// Break an arc into straight segments (in the block's coordinate mode).
#[allow(clippy::too_many_arguments)]
fn arc_points(
    kin: &Kinematics,
    def: &MachineDef,
    start: &[f64],
    end: &[f64],
    clockwise: bool,
    plane: Plane,
    center: ArcCenter,
    tol: f64,
) -> Result<Vec<Vec<f64>>, String> {
    let idx = |n: &str| {
        def.axis_index(n)
            .ok_or_else(|| format!("arc needs a {n} axis"))
    };
    let (u, v, w) = match plane {
        Plane::XY => (idx("X")?, idx("Y")?, idx("Z")?),
        Plane::XZ => (idx("Z")?, idx("X")?, idx("Y")?),
        Plane::YZ => (idx("Y")?, idx("Z")?, idx("X")?),
    };
    for &i in kin.rotary_axes() {
        if (end[i] - start[i]).abs() > 1e-9 {
            return Err("arcs with rotary motion are not supported".into());
        }
    }
    let (su, sv, eu, ev) = (start[u], start[v], end[u], end[v]);
    // (Z, X) is right-handed about +Y, so G2 and G3 in G18 keep their sense
    // (seen with Z to the right and X up, as on a lathe).
    let cw = clockwise;
    let (cu, cv) = match center {
        ArcCenter::Offsets(o) => {
            let off = |i: usize| match def.axes[i].name.as_str() {
                "X" => o.x,
                "Y" => o.y,
                _ => o.z,
            };
            (su + off(u), sv + off(v))
        }
        ArcCenter::Radius(r) => {
            let (dx, dy) = (eu - su, ev - sv);
            let d = (dx * dx + dy * dy).sqrt();
            if d < 1e-9 || d > 2.0 * r.abs() + 1e-6 {
                return Err(format!("R{r} cannot connect these end points"));
            }
            let h = (r * r - d * d / 4.0).max(0.0).sqrt();
            let (mx, my) = (su + dx / 2.0, sv + dy / 2.0);
            // Positive R takes the short arc; the centre side depends on direction.
            let side = if (r > 0.0) == cw { 1.0 } else { -1.0 };
            (mx + side * h * dy / d, my - side * h * dx / d)
        }
    };
    let r0 = ((su - cu).powi(2) + (sv - cv).powi(2)).sqrt();
    let r1 = ((eu - cu).powi(2) + (ev - cv).powi(2)).sqrt();
    if (r0 - r1).abs() > 0.01_f64.max(r0 * 1e-3) {
        return Err(format!("arc radius mismatch: start {r0:.4}, end {r1:.4}"));
    }
    let a0 = (sv - cv).atan2(su - cu);
    let a1 = (ev - cv).atan2(eu - cu);
    let tau = std::f64::consts::TAU;
    let mut sweep = if cw {
        (a0 - a1).rem_euclid(tau)
    } else {
        (a1 - a0).rem_euclid(tau)
    };
    if sweep < 1e-9 {
        sweep = tau; // full circle
    }
    let step = if r0 > tol {
        2.0 * (1.0 - tol / r0).acos()
    } else {
        sweep
    };
    let n = ((sweep / step).ceil() as usize).clamp(1, 10_000);
    let mut pts = Vec::with_capacity(n);
    for k in 1..=n {
        let t = k as f64 / n as f64;
        if k == n {
            pts.push(end.to_vec());
            break;
        }
        let ang = if cw { a0 - sweep * t } else { a0 + sweep * t };
        let mut p = start.to_vec();
        p[u] = cu + r0 * ang.cos();
        p[v] = cv + r0 * ang.sin();
        p[w] = start[w] + (end[w] - start[w]) * t;
        pts.push(p);
    }
    Ok(pts)
}
