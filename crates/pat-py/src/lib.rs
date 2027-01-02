//! Python module `pat`.
//!
//! The interface is deliberately JSON-in / JSON-out: the same payloads work
//! from the Fusion add-in, plain Python scripts and AI agent tools, and the
//! binding layer stays thin.
//!
//! ```python
//! import json, pat
//! machine = open("machines/trunnion-ac.toml").read()
//! report = json.loads(pat.check(machine, open("part.ngc").read(), json.dumps({"tool_lengths": {"1": 100}})))
//! gcode = json.loads(pat.post(machine, cl_json, json.dumps({"dialect": "linuxcnc-joint"})))["gcode"]
//!
//! # Collision checks: pass a setup (tools, part, fixtures) as TOML.
//! scene = open("examples/vise-setup.toml").read()
//! report = json.loads(pat.check(machine, program, None, scene, "examples", "machines"))
//! tilt = json.loads(pat.tilt(machine, scene, 1, [0, 15, 0], [0, 0, 1], scene_dir="examples"))
//! print(tilt["explanation"])
//! ```

use pat_core::access::{cap_directions, reachable_directions, tilt_to_avoid, TiltOptions};
use pat_core::collision::{Role, SceneDef, World};
use pat_core::finish3d::{
    deburr_3d, finish_3d as run_finish_3d, multi_axis_contour as run_multi_axis_contour,
    DeburrParams, Finish3dMode, Finish3dParams, MultiAxisContourParams, MultiAxisStation,
};
use pat_core::fiveaxis::{surface_finish, swarf, SurfaceParams, SwarfParams};
use pat_core::geom::Mesh;
use pat_core::math::Vec3;
use pat_core::modify::{apply_modify, inspect_passes, ModifyOp};
use pat_core::ops2d::{
    adaptive_2d as run_adaptive_2d, bore_helical, chamfer_2d as run_chamfer_2d, circular_pocket,
    contour_2d as run_contour_2d, drill_holes, engrave_vbit, face_mill as run_face_mill,
    pocket_2d as run_pocket_2d, thread_mill as run_thread_mill, trace_3d, Adaptive2dParams,
    BoreParams, Chamfer2dParams, CircularParams, ContourParams, DrillParams, EngraveParams,
    FaceParams, HoleSpec, PocketParams, ThreadMillParams, TraceParams,
};
use pat_core::orient::{select_orientations, OrientOptions};
use pat_core::plan::{auto_rough, stock_from_world, AutoRoughParams};
use pat_core::post::ClTool;
use pat_core::post::{post as post_cl, ClProgram, PostOptions};
use pat_core::rotary::{
    rotary_contour, rotary_finish, rotary_rough, wrap, RotaryFrame, RotaryParams,
};
use pat_core::rough::{machining_frame, rough_with, RoughParams};
use pat_core::sim::{machine_trace, simulate, SimOptions};
use pat_core::slot::{trochoidal_slot, SlotParams};
use pat_core::{Kinematics, MachineDef, Pose};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use std::path::Path;
use std::sync::Arc;

fn err<E: std::fmt::Display>(e: E) -> PyErr {
    PyValueError::new_err(e.to_string())
}

fn machine(src: &str) -> PyResult<MachineDef> {
    let t = src.trim_start();
    if t.starts_with('{') {
        MachineDef::from_json(src)
    } else {
        MachineDef::from_toml(src)
    }
    .map_err(err)
}

fn opts<T: serde::de::DeserializeOwned + Default>(json: Option<&str>) -> PyResult<T> {
    match json {
        Some(s) if !s.trim().is_empty() => serde_json::from_str(s).map_err(err),
        _ => Ok(T::default()),
    }
}

/// Validate a machine definition (TOML or JSON); returns it as JSON.
#[pyfunction]
fn load_machine(machine_src: &str) -> PyResult<String> {
    serde_json::to_string(&machine(machine_src)?).map_err(err)
}

fn world(
    m: &MachineDef,
    scene_src: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<World> {
    let scene = match scene_src {
        Some(s) => SceneDef::parse(s).map_err(err)?,
        None => SceneDef::default(),
    };
    let k = Kinematics::new(m.clone(), m.default_tool_length).map_err(err)?;
    World::build(
        &k,
        &scene,
        scene_dir.map(Path::new),
        machine_dir.map(Path::new),
    )
    .map_err(err)
}

/// Simulate G-code; returns the report as JSON. With a scene (TOML) or a
/// machine that has components, moves are also checked for collisions.
/// STL paths resolve against `scene_dir` / `machine_dir`.
#[pyfunction]
#[pyo3(signature = (machine_src, program, options_json=None, scene_toml=None, scene_dir=None, machine_dir=None))]
fn check(
    machine_src: &str,
    program: &str,
    options_json: Option<&str>,
    scene_toml: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let mut o: SimOptions = opts(options_json)?;
    if scene_toml.is_some() || !m.components.is_empty() {
        o.world = Some(Arc::new(world(&m, scene_toml, scene_dir, machine_dir)?));
    }
    serde_json::to_string(&simulate(&m, program, &o)).map_err(err)
}

fn kin_for_tool(m: &MachineDef, w: &World, tool: u32) -> PyResult<Kinematics> {
    let len = w
        .tool(tool)
        .map_or(m.default_tool_length, |t| t.def.gauge_length);
    Kinematics::new(m.clone(), len).map_err(err)
}

/// Simulate G-code and return animated machine kinematics trace frames + optional machined stock mesh.
#[pyfunction]
#[pyo3(signature = (machine_src, program, options_json=None, scene_toml=None, max_frames=180, scene_dir=None, machine_dir=None))]
#[allow(clippy::too_many_arguments)]
fn trace_machine(
    machine_src: &str,
    program: &str,
    options_json: Option<&str>,
    scene_toml: Option<&str>,
    max_frames: usize,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let mut o: SimOptions = opts(options_json)?;
    if scene_toml.is_some() || !m.components.is_empty() {
        o.world = Some(Arc::new(world(&m, scene_toml, scene_dir, machine_dir)?));
    }
    serde_json::to_string(&machine_trace(&m, program, &o, max_frames)).map_err(err)
}

/// Smallest tilt from `axis` that reaches `tip` without collision; JSON
/// result with the chosen axis, joints, clearance and an explanation.
#[pyfunction]
#[pyo3(signature = (machine_src, scene_toml, tool, tip, axis, options_json=None, prev=None, scene_dir=None, machine_dir=None))]
#[allow(clippy::too_many_arguments)]
fn tilt(
    machine_src: &str,
    scene_toml: &str,
    tool: u32,
    tip: [f64; 3],
    axis: [f64; 3],
    options_json: Option<&str>,
    prev: Option<Vec<f64>>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let w = world(&m, Some(scene_toml), scene_dir, machine_dir)?;
    let k = kin_for_tool(&m, &w, tool)?;
    let o: TiltOptions = opts(options_json)?;
    let r = tilt_to_avoid(&k, &w, tool, tip.into(), axis.into(), prev.as_deref(), &o);
    serde_json::to_string(&r).map_err(err)
}

/// Choose 3+2 orientations for the scene's part; JSON with each
/// orientation's axis, joints, G68.2 angles and explanation.
#[pyfunction]
#[pyo3(signature = (machine_src, scene_toml, options_json=None, scene_dir=None, machine_dir=None))]
fn orient(
    machine_src: &str,
    scene_toml: &str,
    options_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let w = world(&m, Some(scene_toml), scene_dir, machine_dir)?;
    let o: OrientOptions = opts(options_json)?;
    let k = match o.tool {
        Some(t) => kin_for_tool(&m, &w, t)?,
        None => Kinematics::new(m.clone(), m.default_tool_length).map_err(err)?,
    };
    let parts: Vec<&Mesh> = w
        .table_meshes(Role::Part)
        .into_iter()
        .map(|(_, p)| p)
        .collect();
    serde_json::to_string(&select_orientations(&parts, &k, Some(&w), m.wcs_origin, &o)).map_err(err)
}

/// Adaptive roughing of the scene's stock to its part with tool `tool`.
/// `params_json` overrides RoughParams fields (the cutter comes from the
/// tool). With `auto`, 3+2 orientations are chosen automatically; otherwise
/// the tool stays along `axis`. With `return_stock_mesh=True`, also returns
/// `stock_mesh` (`{vertices, indices}`) for in-process stock visualization.
/// Returns {"cl": CL program, "summary": ..., "stock_mesh": ...}.
#[pyfunction]
#[pyo3(signature = (machine_src, scene_toml, tool, params_json=None, axis=None, auto=false, scene_dir=None, machine_dir=None, return_stock_mesh=false))]
#[allow(clippy::too_many_arguments)]
fn rough(
    machine_src: &str,
    scene_toml: &str,
    tool: u32,
    params_json: Option<&str>,
    axis: Option<[f64; 3]>,
    auto: bool,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
    return_stock_mesh: bool,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let w = world(&m, Some(scene_toml), scene_dir, machine_dir)?;
    let asm = w
        .tool(tool)
        .ok_or_else(|| err(format!("tool T{tool} is not in the scene")))?;
    let cutter = asm
        .cutter_shape()
        .ok_or_else(|| err(format!("tool T{tool} has no cutter section")))?;
    let k = kin_for_tool(&m, &w, tool)?;
    let mut rp: RoughParams = opts(params_json)?;
    rp.cutter = cutter;
    let parts: Vec<&Mesh> = w
        .table_meshes(Role::Part)
        .into_iter()
        .map(|(_, p)| p)
        .collect();
    let mut stock =
        stock_from_world(&w, rp.resolution).ok_or_else(|| err("the scene has no stock body"))?;
    let (moves, summary) = if auto {
        let mut ap = AutoRoughParams {
            rough: rp,
            ..Default::default()
        };
        ap.orient.tool = Some(tool);
        let r = auto_rough(&parts, &mut stock, &k, Some(&w), m.wcs_origin, &ap);
        let summary = serde_json::json!({ "summary": r.summary, "setups": r.setups, "removed_mm3": r.removed_mm3, "remaining_mm3": r.remaining_mm3 });
        (r.moves, summary)
    } else {
        let axis: Vec3 = axis.unwrap_or([0.0, 0.0, 1.0]).into();
        let sol = k
            .inverse(
                &Pose {
                    tip: Vec3::ZERO,
                    axis,
                },
                None,
            )
            .map_err(err)?;
        let obstacles = w.setup_obstacles(&k, &sol.joints);
        let obs: Vec<&Mesh> = obstacles.iter().collect();
        let sections = w.head_sections(&k, Some(tool));
        let f = machining_frame(m.wcs_origin, axis);
        let r = rough_with(&parts, &obs, &sections, &mut stock, &f, m.wcs_origin, &rp);
        let summary = serde_json::json!({ "levels": r.levels, "removed_mm3": r.removed_mm3, "remaining_mm3": r.remaining_mm3, "warnings": r.warnings });
        (r.moves, summary)
    };
    let cl = ClProgram {
        turning: None,
        name: format!("rough T{tool}"),
        tool: ClTool {
            number: tool,
            length: asm.def.gauge_length,
            diameter: Some(cutter.radius * 2.0),
        },
        spindle_rpm: None,
        coolant: true,
        moves,
    };
    let mut payload = serde_json::json!({ "cl": cl, "summary": summary });
    if return_stock_mesh {
        let sm = stock.to_surface_mesh();
        let verts: Vec<[f64; 3]> = sm.vertices.iter().map(|v| [v.x, v.y, v.z]).collect();
        payload["stock_mesh"] = serde_json::json!({
            "vertices": verts,
            "indices": sm.triangles,
        });
    }
    serde_json::to_string(&payload).map_err(err)
}

/// 2D face milling across a rectangular XY region in WCS.
/// Returns {"cl", "summary"}.
#[pyfunction]
#[pyo3(signature = (params_json, tool_number=1, tool_length=80.0, spindle_rpm=8000.0))]
fn face_mill(
    params_json: &str,
    tool_number: u32,
    tool_length: f64,
    spindle_rpm: f64,
) -> PyResult<String> {
    let fp: FaceParams = opts(Some(params_json))?;
    let r = run_face_mill(&fp);
    let cl = ClProgram {
        turning: None,
        name: format!("2D Face T{tool_number}"),
        tool: ClTool {
            number: tool_number,
            length: tool_length,
            diameter: Some(fp.tool_diameter),
        },
        spindle_rpm: Some(spindle_rpm),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "levels": r.levels,
        "cut_length_mm": r.cut_length_mm,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// 2D contour/profile milling along one or more closed XY polygon loops (JSON `[[[x,y], ...], ...]`).
/// Returns {"cl", "summary"}.
#[pyfunction]
#[pyo3(signature = (loops_json, params_json=None, tool_number=1, tool_length=80.0, spindle_rpm=10000.0))]
fn contour_2d(
    loops_json: &str,
    params_json: Option<&str>,
    tool_number: u32,
    tool_length: f64,
    spindle_rpm: f64,
) -> PyResult<String> {
    let loops: Vec<Vec<[f64; 2]>> = serde_json::from_str(loops_json).map_err(err)?;
    let cp: ContourParams = opts(params_json)?;
    let r = run_contour_2d(&loops, &cp);
    let cl = ClProgram {
        turning: None,
        name: format!("2D Contour T{tool_number}"),
        tool: ClTool {
            number: tool_number,
            length: tool_length,
            diameter: Some(cp.tool_diameter),
        },
        spindle_rpm: Some(spindle_rpm),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "levels": r.levels,
        "cut_length_mm": r.cut_length_mm,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// 2D pocket clearing inside a closed XY boundary polygon (JSON `[[x,y], ...]`).
/// Returns {"cl", "summary"}.
#[pyfunction]
#[pyo3(signature = (boundary_json, params_json=None, tool_number=1, tool_length=80.0, spindle_rpm=10000.0))]
fn pocket_2d(
    boundary_json: &str,
    params_json: Option<&str>,
    tool_number: u32,
    tool_length: f64,
    spindle_rpm: f64,
) -> PyResult<String> {
    let boundary: Vec<[f64; 2]> = serde_json::from_str(boundary_json).map_err(err)?;
    let pp: PocketParams = opts(params_json)?;
    let r = run_pocket_2d(&boundary, &pp);
    let cl = ClProgram {
        turning: None,
        name: format!("2D Pocket T{tool_number}"),
        tool: ClTool {
            number: tool_number,
            length: tool_length,
            diameter: Some(pp.tool_diameter),
        },
        spindle_rpm: Some(spindle_rpm),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "levels": r.levels,
        "cut_length_mm": r.cut_length_mm,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// Drilling / spot / peck (G83) / rigid tapping (G84) cycle over a JSON list of HoleSpec objects.
/// Returns {"cl", "summary"}.
#[pyfunction]
#[pyo3(signature = (holes_json, params_json=None, tool_number=2, tool_length=90.0, tool_diameter=6.0))]
fn drill(
    holes_json: &str,
    params_json: Option<&str>,
    tool_number: u32,
    tool_length: f64,
    tool_diameter: f64,
) -> PyResult<String> {
    let holes: Vec<HoleSpec> = serde_json::from_str(holes_json).map_err(err)?;
    let dp: DrillParams = opts(params_json)?;
    let r = drill_holes(&holes, &dp);
    let cl = ClProgram {
        turning: None,
        name: format!("Drill ({:?}) T{tool_number}", dp.cycle),
        tool: ClTool {
            number: tool_number,
            length: tool_length,
            diameter: Some(tool_diameter),
        },
        spindle_rpm: Some(dp.spindle_rpm),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "hole_count": r.hole_count,
        "cycle": r.cycle,
        "canned_gcode_hint": r.canned_gcode_hint,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// High-speed trochoidal slotting along a 2D centreline (`[[x,y], ...]`).
/// Returns {"cl", "summary"}.
#[pyfunction]
#[pyo3(signature = (centerline_json, params_json=None, tool_number=1, tool_length=80.0, spindle_rpm=10000.0))]
fn slot(
    centerline_json: &str,
    params_json: Option<&str>,
    tool_number: u32,
    tool_length: f64,
    spindle_rpm: f64,
) -> PyResult<String> {
    let centerline: Vec<[f64; 2]> = serde_json::from_str(centerline_json).map_err(err)?;
    let sp: SlotParams = opts(params_json)?;
    let r = trochoidal_slot(&centerline, &sp);
    let cl = ClProgram {
        turning: None,
        name: format!("Trochoidal Slot T{tool_number}"),
        tool: ClTool {
            number: tool_number,
            length: tool_length,
            diameter: Some(sp.cutter.radius * 2.0),
        },
        spindle_rpm: Some(spindle_rpm),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "levels": r.levels,
        "loops": r.loops,
        "loop_radius": r.loop_radius,
        "max_engagement_mm": r.max_engagement_mm,
        "max_engagement_ratio": r.max_engagement_ratio,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// 2D constant-engagement adaptive roughing inside a closed boundary with optional islands.
#[pyfunction]
#[pyo3(signature = (boundary_json, islands_json=None, params_json=None, tool_number=1, tool_length=80.0, spindle_rpm=10000.0))]
fn adaptive_2d(
    boundary_json: &str,
    islands_json: Option<&str>,
    params_json: Option<&str>,
    tool_number: u32,
    tool_length: f64,
    spindle_rpm: f64,
) -> PyResult<String> {
    let boundary: Vec<[f64; 2]> = serde_json::from_str(boundary_json).map_err(err)?;
    let islands: Vec<Vec<[f64; 2]>> = match islands_json {
        Some(s) if !s.trim().is_empty() => serde_json::from_str(s).map_err(err)?,
        _ => Vec::new(),
    };
    let ap: Adaptive2dParams = opts(params_json)?;
    let r = run_adaptive_2d(&boundary, &islands, &ap);
    let cl = ClProgram {
        turning: None,
        name: format!("2D Adaptive T{tool_number}"),
        tool: ClTool {
            number: tool_number,
            length: tool_length,
            diameter: Some(ap.tool_diameter),
        },
        spindle_rpm: Some(spindle_rpm),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "levels": r.levels,
        "cut_length_mm": r.cut_length_mm,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// Helical interpolation milling of circular bores (Fusion 2D Bore).
#[pyfunction]
#[pyo3(signature = (holes_json, params_json=None, tool_number=3, tool_length=85.0, spindle_rpm=10000.0))]
fn bore(
    holes_json: &str,
    params_json: Option<&str>,
    tool_number: u32,
    tool_length: f64,
    spindle_rpm: f64,
) -> PyResult<String> {
    let holes: Vec<HoleSpec> = serde_json::from_str(holes_json).map_err(err)?;
    let bp: BoreParams = opts(params_json)?;
    let r = bore_helical(&holes, &bp);
    let cl = ClProgram {
        turning: None,
        name: format!("2D Bore T{tool_number}"),
        tool: ClTool {
            number: tool_number,
            length: tool_length,
            diameter: Some(bp.tool_diameter),
        },
        spindle_rpm: Some(spindle_rpm),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "levels": r.levels,
        "cut_length_mm": r.cut_length_mm,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// 2D Circular pocket clearing with outward spiral passes (Fusion 2D Circular).
#[pyfunction]
#[pyo3(signature = (holes_json, params_json=None, tool_number=3, tool_length=85.0, spindle_rpm=10000.0))]
fn circular(
    holes_json: &str,
    params_json: Option<&str>,
    tool_number: u32,
    tool_length: f64,
    spindle_rpm: f64,
) -> PyResult<String> {
    let holes: Vec<HoleSpec> = serde_json::from_str(holes_json).map_err(err)?;
    let cp: CircularParams = opts(params_json)?;
    let r = circular_pocket(&holes, &cp);
    let cl = ClProgram {
        turning: None,
        name: format!("2D Circular T{tool_number}"),
        tool: ClTool {
            number: tool_number,
            length: tool_length,
            diameter: Some(cp.tool_diameter),
        },
        spindle_rpm: Some(spindle_rpm),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "levels": r.levels,
        "cut_length_mm": r.cut_length_mm,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// Helical interpolation internal thread milling (Fusion 2D Thread).
#[pyfunction]
#[pyo3(signature = (holes_json, params_json=None, tool_number=9, tool_length=85.0, spindle_rpm=4500.0))]
fn thread_mill(
    holes_json: &str,
    params_json: Option<&str>,
    tool_number: u32,
    tool_length: f64,
    spindle_rpm: f64,
) -> PyResult<String> {
    let holes: Vec<HoleSpec> = serde_json::from_str(holes_json).map_err(err)?;
    let tp: ThreadMillParams = opts(params_json)?;
    let r = run_thread_mill(&holes, &tp);
    let cl = ClProgram {
        turning: None,
        name: format!("2D Thread Mill T{tool_number}"),
        tool: ClTool {
            number: tool_number,
            length: tool_length,
            diameter: Some(tp.tool_diameter),
        },
        spindle_rpm: Some(spindle_rpm),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "levels": r.levels,
        "cut_length_mm": r.cut_length_mm,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// 2D Chamfer milling along closed loops with chamfer-mill tip offset (Fusion 2D Chamfer).
#[pyfunction]
#[pyo3(signature = (loops_json, params_json=None, tool_number=8, tool_length=80.0, spindle_rpm=10000.0))]
fn chamfer_2d(
    loops_json: &str,
    params_json: Option<&str>,
    tool_number: u32,
    tool_length: f64,
    spindle_rpm: f64,
) -> PyResult<String> {
    let loops: Vec<Vec<[f64; 2]>> = serde_json::from_str(loops_json).map_err(err)?;
    let cp: Chamfer2dParams = opts(params_json)?;
    let r = run_chamfer_2d(&loops, &cp);
    let cl = ClProgram {
        turning: None,
        name: format!("2D Chamfer T{tool_number}"),
        tool: ClTool {
            number: tool_number,
            length: tool_length,
            diameter: Some(cp.tool_diameter),
        },
        spindle_rpm: Some(spindle_rpm),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "levels": r.levels,
        "cut_length_mm": r.cut_length_mm,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// Centerline Trace along arbitrary 3D polylines (`[[[x,y,z], ...], ...]`).
#[pyfunction]
#[pyo3(signature = (paths_json, params_json=None, tool_number=5, tool_length=80.0, tool_diameter=3.0, spindle_rpm=12000.0))]
fn trace(
    paths_json: &str,
    params_json: Option<&str>,
    tool_number: u32,
    tool_length: f64,
    tool_diameter: f64,
    spindle_rpm: f64,
) -> PyResult<String> {
    let paths: Vec<Vec<[f64; 3]>> = serde_json::from_str(paths_json).map_err(err)?;
    let tp: TraceParams = opts(params_json)?;
    let r = trace_3d(&paths, &tp);
    let cl = ClProgram {
        turning: None,
        name: format!("Trace T{tool_number}"),
        tool: ClTool {
            number: tool_number,
            length: tool_length,
            diameter: Some(tool_diameter),
        },
        spindle_rpm: Some(spindle_rpm),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "levels": r.levels,
        "cut_length_mm": r.cut_length_mm,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// V-bit centerline Engraving along 2D paths (`[[[x,y], ...], ...]`).
#[pyfunction]
#[pyo3(signature = (paths_json, params_json=None, tool_number=10, tool_length=75.0, tool_diameter=6.0, spindle_rpm=14000.0))]
fn engrave(
    paths_json: &str,
    params_json: Option<&str>,
    tool_number: u32,
    tool_length: f64,
    tool_diameter: f64,
    spindle_rpm: f64,
) -> PyResult<String> {
    let paths: Vec<Vec<[f64; 2]>> = serde_json::from_str(paths_json).map_err(err)?;
    let ep: EngraveParams = opts(params_json)?;
    let r = engrave_vbit(&paths, &ep);
    let cl = ClProgram {
        turning: None,
        name: format!("2D Engrave T{tool_number}"),
        tool: ClTool {
            number: tool_number,
            length: tool_length,
            diameter: Some(tool_diameter),
        },
        spindle_rpm: Some(spindle_rpm),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "levels": r.levels,
        "cut_length_mm": r.cut_length_mm,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// Inspect passes inside a CL program (returns JSON array of ClPass summaries).
#[pyfunction]
fn cl_passes(cl_json: &str) -> PyResult<String> {
    let cl: ClProgram = serde_json::from_str(cl_json).map_err(err)?;
    serde_json::to_string(&inspect_passes(&cl)).map_err(err)
}

/// Apply a post-generation MODIFY filter (Trim / DeletePasses / LeadsAndLinks / ReplaceTool / MoveEntryPosition).
#[pyfunction]
fn modify_cl(cl_json: &str, op_json: &str) -> PyResult<String> {
    let cl: ClProgram = serde_json::from_str(cl_json).map_err(err)?;
    let op: ModifyOp = serde_json::from_str(op_json).map_err(err)?;
    serde_json::to_string(&apply_modify(&cl, &op)).map_err(err)
}

/// Core 3D finishing strategies (parallel, radial, spiral, flat, project, contour_3d, ramp,
/// steep_shallow, offset_rough, pencil, corner). Returns {"cl", "summary"}.
#[pyfunction]
#[pyo3(signature = (machine_src, scene_src, tool, mode="parallel", params_json=None, paths_json=None, scene_dir=None, machine_dir=None))]
#[allow(clippy::too_many_arguments)]
fn finish_3d(
    machine_src: &str,
    scene_src: &str,
    tool: u32,
    mode: &str,
    params_json: Option<&str>,
    paths_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let w = world(&m, Some(scene_src), scene_dir, machine_dir)?;
    let asm = w
        .tool(tool)
        .ok_or_else(|| err(format!("tool T{tool} is not in the scene")))?;
    let cutter = asm
        .cutter_shape()
        .ok_or_else(|| err(format!("tool T{tool} has no cutter section")))?;
    let mode_enum: Finish3dMode = serde_json::from_str(&format!("\"{mode}\"")).map_err(err)?;
    let mut fp: Finish3dParams = opts(params_json)?;
    fp.cutter = cutter;
    let project_paths: Option<Vec<Vec<[f64; 2]>>> = match paths_json {
        Some(s) if !s.trim().is_empty() => Some(serde_json::from_str(s).map_err(err)?),
        _ => None,
    };
    let parts: Vec<&Mesh> = w
        .table_meshes(Role::Part)
        .into_iter()
        .map(|(_, p)| p)
        .collect();
    let r = run_finish_3d(
        &parts,
        m.wcs_origin,
        mode_enum,
        &fp,
        project_paths.as_deref(),
    );
    let cl = ClProgram {
        turning: None,
        name: format!("3D {mode} T{tool}"),
        tool: ClTool {
            number: tool,
            length: asm.def.gauge_length,
            diameter: Some(cutter.radius * 2.0),
        },
        spindle_rpm: Some(12000.0),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "mode": r.mode,
        "levels": r.levels,
        "cut_length_mm": r.cut_length_mm,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// 3D / 5-Axis edge Deburr along sharp convex 3D edge polylines (`[[[x,y,z], ...], ...]`).
#[pyfunction]
#[pyo3(signature = (machine_src, scene_src, tool, edges_json, params_json=None, scene_dir=None, machine_dir=None))]
#[allow(clippy::too_many_arguments)]
fn deburr(
    machine_src: &str,
    scene_src: &str,
    tool: u32,
    edges_json: &str,
    params_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let w = world(&m, Some(scene_src), scene_dir, machine_dir)?;
    let asm = w
        .tool(tool)
        .ok_or_else(|| err(format!("tool T{tool} is not in the scene")))?;
    let cutter = asm
        .cutter_shape()
        .ok_or_else(|| err(format!("tool T{tool} has no cutter section")))?;
    let k = kin_for_tool(&m, &w, tool)?;
    let edges: Vec<Vec<[f64; 3]>> = serde_json::from_str(edges_json).map_err(err)?;
    let mut dp: DeburrParams = opts(params_json)?;
    dp.cutter = cutter;
    let r = deburr_3d(&edges, Some(&k), Some(&w), Some(tool), &dp);
    let cl = ClProgram {
        turning: None,
        name: format!("3D Deburr T{tool}"),
        tool: ClTool {
            number: tool,
            length: asm.def.gauge_length,
            diameter: Some(cutter.radius * 2.0),
        },
        spindle_rpm: Some(12000.0),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "levels": r.levels,
        "cut_length_mm": r.cut_length_mm,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// Simultaneous 5-Axis Contour along 3D curves (`[[{"tip":[x,y,z],"axis":[i,j,k]}, ...], ...]`).
#[pyfunction]
#[pyo3(signature = (machine_src, scene_src, tool, curves_json, params_json=None, scene_dir=None, machine_dir=None))]
#[allow(clippy::too_many_arguments)]
fn multi_axis_contour(
    machine_src: &str,
    scene_src: &str,
    tool: u32,
    curves_json: &str,
    params_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let w = world(&m, Some(scene_src), scene_dir, machine_dir)?;
    let asm = w
        .tool(tool)
        .ok_or_else(|| err(format!("tool T{tool} is not in the scene")))?;
    let cutter = asm
        .cutter_shape()
        .ok_or_else(|| err(format!("tool T{tool} has no cutter section")))?;
    let k = kin_for_tool(&m, &w, tool)?;
    let curves: Vec<Vec<MultiAxisStation>> = serde_json::from_str(curves_json).map_err(err)?;
    let mp: MultiAxisContourParams = opts(params_json)?;
    let r = run_multi_axis_contour(&curves, &k, Some(&w), Some(tool), &mp);
    let cl = ClProgram {
        turning: None,
        name: format!("Multi-Axis Contour T{tool}"),
        tool: ClTool {
            number: tool,
            length: asm.def.gauge_length,
            diameter: Some(cutter.radius * 2.0),
        },
        spindle_rpm: Some(12000.0),
        coolant: true,
        moves: r.moves,
    };
    let summary = serde_json::json!({
        "cut_length_mm": r.cut_length_mm,
        "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// Continuous 4-axis roughing (`mode` = "rough") or finishing ("finish")
/// around the machine's rotary table axis. Returns {"cl", "summary"}.
#[pyfunction]
#[pyo3(signature = (machine_src, scene_toml, tool, mode="rough", params_json=None, scene_dir=None, machine_dir=None))]
#[allow(clippy::too_many_arguments)]
fn rotary(
    machine_src: &str,
    scene_toml: &str,
    tool: u32,
    mode: &str,
    params_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let f = RotaryFrame::from_machine(&m)
        .ok_or_else(|| err("the machine needs exactly one rotary axis on the table"))?;
    let w = world(&m, Some(scene_toml), scene_dir, machine_dir)?;
    let asm = w
        .tool(tool)
        .ok_or_else(|| err(format!("tool T{tool} is not in the scene")))?;
    let cutter = asm
        .cutter_shape()
        .ok_or_else(|| err(format!("tool T{tool} has no cutter section")))?;
    let k = kin_for_tool(&m, &w, tool)?;
    let sections = w.head_sections(&k, Some(tool));
    let mut rp: RotaryParams = opts(params_json)?;
    rp.cutter = cutter;
    let parts: Vec<&Mesh> = w
        .table_meshes(Role::Part)
        .into_iter()
        .map(|(_, p)| p)
        .collect();
    let r = match mode {
        "rough" => {
            let mut stock =
                stock_from_world(&w, rp.dx).ok_or_else(|| err("the scene has no stock body"))?;
            rotary_rough(&parts, &sections, &mut stock, &f, m.wcs_origin, &rp)
        }
        "finish" => rotary_finish(&parts, &sections, &f, m.wcs_origin, &rp),
        "contour" => rotary_contour(&parts, &sections, &f, m.wcs_origin, &rp),
        other => {
            return Err(err(format!(
                "mode must be \"rough\", \"finish\", or \"contour\", not {other:?}"
            )))
        }
    };
    let cl = ClProgram {
        turning: None,
        name: format!("rotary {mode} T{tool}"),
        tool: ClTool {
            number: tool,
            length: asm.def.gauge_length,
            diameter: Some(cutter.radius * 2.0),
        },
        spindle_rpm: None,
        coolant: true,
        moves: r.moves.clone(),
    };
    let summary = serde_json::json!({
        "levels": r.levels, "cut_length_mm": r.cut_length_mm, "removed_mm3": r.removed_mm3,
        "remaining_mm3": r.remaining_mm3, "warnings": r.warnings,
    });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// Wrap 2D paths ([[u, v], ...] lists; u axial, v arc length) onto a
/// cylinder of `radius`, cutting `depth` deep. Returns CL moves as JSON.
#[pyfunction]
#[pyo3(signature = (machine_src, paths_json, radius, depth, feed=600.0))]
fn wrap_paths(
    machine_src: &str,
    paths_json: &str,
    radius: f64,
    depth: f64,
    feed: f64,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let f = RotaryFrame::from_machine(&m)
        .ok_or_else(|| err("the machine needs exactly one rotary axis on the table"))?;
    let paths: Vec<Vec<[f64; 2]>> = serde_json::from_str(paths_json).map_err(err)?;
    serde_json::to_string(&wrap(
        &paths,
        &f,
        m.wcs_origin,
        radius,
        depth,
        0.5,
        feed,
        3.0,
    ))
    .map_err(err)
}

/// 5-axis surface finishing with a ball end mill. `params_json` overrides
/// SurfaceParams fields (including "axis": {"control": {...}}); the cutter
/// comes from the tool. Returns {"cl", "summary"}.
#[pyfunction]
#[pyo3(signature = (machine_src, scene_toml, tool, params_json=None, scene_dir=None, machine_dir=None))]
fn surface(
    machine_src: &str,
    scene_toml: &str,
    tool: u32,
    params_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let w = world(&m, Some(scene_toml), scene_dir, machine_dir)?;
    let asm = w
        .tool(tool)
        .ok_or_else(|| err(format!("tool T{tool} is not in the scene")))?;
    let cutter = asm
        .cutter_shape()
        .ok_or_else(|| err(format!("tool T{tool} has no cutter section")))?;
    let k = kin_for_tool(&m, &w, tool)?;
    let mut sp: SurfaceParams = opts(params_json)?;
    sp.cutter = cutter;
    let parts: Vec<&Mesh> = w
        .table_meshes(Role::Part)
        .into_iter()
        .map(|(_, p)| p)
        .collect();
    let r = surface_finish(&parts, &k, Some(&w), Some(tool), m.wcs_origin, &sp);
    let cl = ClProgram {
        turning: None,
        name: format!("5-axis surface T{tool}"),
        tool: ClTool {
            number: tool,
            length: asm.def.gauge_length,
            diameter: Some(cutter.radius * 2.0),
        },
        spindle_rpm: None,
        coolant: true,
        moves: r.moves.clone(),
    };
    let summary = serde_json::json!({ "summary": r.summary, "points": r.points, "adjusted": r.adjusted, "skipped": r.skipped, "max_axis_step_deg": r.max_axis_step_deg, "warnings": r.warnings });
    serde_json::to_string(&serde_json::json!({ "cl": cl, "summary": summary })).map_err(err)
}

/// Swarf milling of the ruled wall between `bottom` and `top` rails (lists
/// of [x, y, z] in WCS). `params_json` overrides SwarfParams fields. With a
/// scene, the tool comes from it and stations are collision checked.
#[pyfunction]
#[pyo3(signature = (machine_src, bottom, top, params_json=None, scene_toml=None, tool=None, scene_dir=None, machine_dir=None))]
#[allow(clippy::too_many_arguments)]
fn swarf_wall(
    machine_src: &str,
    bottom: Vec<[f64; 3]>,
    top: Vec<[f64; 3]>,
    params_json: Option<&str>,
    scene_toml: Option<&str>,
    tool: Option<u32>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let mut sp: SwarfParams = opts(params_json)?;
    let w = match scene_toml {
        Some(s) => Some(world(&m, Some(s), scene_dir, machine_dir)?),
        None => None,
    };
    let mut len = m.default_tool_length;
    if let (Some(w), Some(t)) = (&w, tool) {
        if let Some(a) = w.tool(t) {
            if let Some(c) = a.cutter_shape() {
                sp.cutter = c;
            }
            len = a.def.gauge_length;
        }
    }
    let k = Kinematics::new(m.clone(), len).map_err(err)?;
    let b: Vec<Vec3> = bottom.into_iter().map(Vec3::from).collect();
    let t: Vec<Vec3> = top.into_iter().map(Vec3::from).collect();
    serde_json::to_string(&swarf(&b, &t, &k, w.as_ref(), tool, m.wcs_origin, &sp)).map_err(err)
}

/// Reachability map: directions within `cone_deg` of `axis` and whether
/// each reaches `tip` without collision.
#[pyfunction]
#[pyo3(signature = (machine_src, scene_toml, tool, tip, axis, cone_deg=60.0, samples=200, margin=1.0, scene_dir=None, machine_dir=None))]
#[allow(clippy::too_many_arguments)]
fn reach(
    machine_src: &str,
    scene_toml: &str,
    tool: u32,
    tip: [f64; 3],
    axis: [f64; 3],
    cone_deg: f64,
    samples: usize,
    margin: f64,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let w = world(&m, Some(scene_toml), scene_dir, machine_dir)?;
    let k = kin_for_tool(&m, &w, tool)?;
    let dirs = cap_directions(axis.into(), cone_deg, samples);
    serde_json::to_string(&reachable_directions(
        &k,
        &w,
        tool,
        tip.into(),
        &dirs,
        margin,
        25.0,
    ))
    .map_err(err)
}

/// Post a CL program (JSON); returns {"gcode", "blocks", "warnings"} as JSON.
#[pyfunction]
#[pyo3(signature = (machine_src, cl_json, options_json=None))]
fn post(machine_src: &str, cl_json: &str, options_json: Option<&str>) -> PyResult<String> {
    let m = machine(machine_src)?;
    let cl: ClProgram = serde_json::from_str(cl_json).map_err(err)?;
    let o: PostOptions = opts(options_json)?;
    serde_json::to_string(&post_cl(&m, &cl, &o).map_err(err)?).map_err(err)
}

/// Forward kinematics for machine joint values; returns {"tip", "axis"}.
#[pyfunction]
fn forward(machine_src: &str, tool_length: f64, joints: Vec<f64>) -> PyResult<String> {
    let k = Kinematics::new(machine(machine_src)?, tool_length).map_err(err)?;
    if joints.len() != k.axis_count() {
        return Err(err(format!("expected {} joint values", k.axis_count())));
    }
    serde_json::to_string(&k.forward(&joints)).map_err(err)
}

/// All inverse-kinematics solutions, best first, as JSON.
#[pyfunction]
#[pyo3(signature = (machine_src, tool_length, tip, axis, prev=None))]
fn inverse(
    machine_src: &str,
    tool_length: f64,
    tip: [f64; 3],
    axis: [f64; 3],
    prev: Option<Vec<f64>>,
) -> PyResult<String> {
    let k = Kinematics::new(machine(machine_src)?, tool_length).map_err(err)?;
    let pose = Pose {
        tip: tip.into(),
        axis: axis.into(),
    };
    serde_json::to_string(&k.inverse_all(&pose, prev.as_deref()).map_err(err)?).map_err(err)
}

fn turning(
    op: &str,
    machine_src: &str,
    scene_src: &str,
    tool: u32,
    params_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let w = world(&m, Some(scene_src), scene_dir, machine_dir)?;
    let p: serde_json::Value = opts(params_json)?;
    let r = pat_core::turning::run_op(op, &m, &w, tool, &p).map_err(err)?;
    serde_json::to_string(&r.to_json()).map_err(err)
}

/// Outer and bore profile of the part as [z, r] points around the turning
/// axis. `params_json` may give `od_profile` / `id_profile`, or a `mesh`
/// {vertices, indices} with its `axis`; otherwise the scene's part is used.
#[pyfunction]
#[pyo3(signature = (machine_src=None, scene_src=None, params_json=None, scene_dir=None, machine_dir=None))]
fn spun_profile(
    machine_src: Option<&str>,
    scene_src: Option<&str>,
    params_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine_src.map(machine).transpose()?;
    let w = match (&m, scene_src) {
        (Some(m), Some(s)) => Some(world(m, Some(s), scene_dir, machine_dir)?),
        (None, Some(_)) => return Err(err("a scene also needs machine_src")),
        _ => None,
    };
    let p: serde_json::Value = opts(params_json)?;
    let r = pat_core::turning::profile_op(m.as_ref(), w.as_ref(), &p).map_err(err)?;
    serde_json::to_string(&r).map_err(err)
}

/// Face the front of the work (lathe). `params_json` holds TurnParams;
/// returns JSON {cl, summary, stock_profile, stock_mesh?} with the stock left
/// behind (the mesh, in WCS, when `return_stock_mesh` is set).
#[pyfunction]
#[pyo3(signature = (machine_src, scene_src, tool, params_json=None, scene_dir=None, machine_dir=None))]
fn turn_face(
    machine_src: &str,
    scene_src: &str,
    tool: u32,
    params_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    turning(
        "turn_face",
        machine_src,
        scene_src,
        tool,
        params_json,
        scene_dir,
        machine_dir,
    )
}

/// Rough the outside ("od") or bore ("id") in level passes. `params_json` holds TurnParams;
/// returns JSON {cl, summary, stock_profile, stock_mesh?} with the stock left
/// behind (the mesh, in WCS, when `return_stock_mesh` is set).
#[pyfunction]
#[pyo3(signature = (machine_src, scene_src, tool, params_json=None, scene_dir=None, machine_dir=None))]
fn turn_rough(
    machine_src: &str,
    scene_src: &str,
    tool: u32,
    params_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    turning(
        "turn_rough",
        machine_src,
        scene_src,
        tool,
        params_json,
        scene_dir,
        machine_dir,
    )
}

/// Finish the outside or bore along the profile, nose radius compensated. `params_json` holds TurnParams;
/// returns JSON {cl, summary, stock_profile, stock_mesh?} with the stock left
/// behind (the mesh, in WCS, when `return_stock_mesh` is set).
#[pyfunction]
#[pyo3(signature = (machine_src, scene_src, tool, params_json=None, scene_dir=None, machine_dir=None))]
fn turn_finish(
    machine_src: &str,
    scene_src: &str,
    tool: u32,
    params_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    turning(
        "turn_finish",
        machine_src,
        scene_src,
        tool,
        params_json,
        scene_dir,
        machine_dir,
    )
}

/// Groove the outside, bore or face, or part off (`part_off`). `params_json` holds TurnParams;
/// returns JSON {cl, summary, stock_profile, stock_mesh?} with the stock left
/// behind (the mesh, in WCS, when `return_stock_mesh` is set).
#[pyfunction]
#[pyo3(signature = (machine_src, scene_src, tool, params_json=None, scene_dir=None, machine_dir=None))]
fn turn_groove(
    machine_src: &str,
    scene_src: &str,
    tool: u32,
    params_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    turning(
        "turn_groove",
        machine_src,
        scene_src,
        tool,
        params_json,
        scene_dir,
        machine_dir,
    )
}

/// Single-point threading, straight or tapered (`npt`). `params_json` holds TurnParams;
/// returns JSON {cl, summary, stock_profile, stock_mesh?} with the stock left
/// behind (the mesh, in WCS, when `return_stock_mesh` is set).
#[pyfunction]
#[pyo3(signature = (machine_src, scene_src, tool, params_json=None, scene_dir=None, machine_dir=None))]
fn turn_thread(
    machine_src: &str,
    scene_src: &str,
    tool: u32,
    params_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    turning(
        "turn_thread",
        machine_src,
        scene_src,
        tool,
        params_json,
        scene_dir,
        machine_dir,
    )
}

/// Spot, drill, peck or bore on the centreline. `params_json` holds TurnParams;
/// returns JSON {cl, summary, stock_profile, stock_mesh?} with the stock left
/// behind (the mesh, in WCS, when `return_stock_mesh` is set).
#[pyfunction]
#[pyo3(signature = (machine_src, scene_src, tool, params_json=None, scene_dir=None, machine_dir=None))]
fn turn_drill(
    machine_src: &str,
    scene_src: &str,
    tool: u32,
    params_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    turning(
        "turn_drill",
        machine_src,
        scene_src,
        tool,
        params_json,
        scene_dir,
        machine_dir,
    )
}

/// Live-tool operation on a lathe or mill/turn centre: axial_pocket,
/// axial_contour, axial_drill, radial_drill, radial_slot, wrapped_contour,
/// b_axis_3plus2, b_axis_surface or subspindle_transfer. Returns JSON
/// {cl, summary, stock_profile?, stock_mesh?}.
#[pyfunction]
#[pyo3(signature = (machine_src, scene_src, tool, mode, params_json=None, scene_dir=None, machine_dir=None))]
fn millturn_op(
    machine_src: &str,
    scene_src: &str,
    tool: u32,
    mode: &str,
    params_json: Option<&str>,
    scene_dir: Option<&str>,
    machine_dir: Option<&str>,
) -> PyResult<String> {
    let m = machine(machine_src)?;
    let w = world(&m, Some(scene_src), scene_dir, machine_dir)?;
    let p: serde_json::Value = opts(params_json)?;
    let r = pat_core::millturn::millturn_op(&m, &w, tool, mode, &p).map_err(err)?;
    serde_json::to_string(&r.to_json()).map_err(err)
}

/// A stateful Pat workspace: the same tools the MCP server offers to AI
/// agents (load_machine, load_scene, rough, surface_finish, ...), with the
/// same safety rules. Every generated program is verified by simulation and
/// unverified programs are not saved without force. Arguments and results
/// are JSON strings.
#[pyclass(name = "Session", unsendable)]
struct PySession {
    server: pat_mcp::Server,
}

#[pymethods]
impl PySession {
    #[new]
    fn new(root: &str) -> Self {
        PySession {
            server: pat_mcp::Server::new(pat_core::session::Session::new(root)),
        }
    }

    /// Run a tool by name with JSON arguments; returns the JSON result or
    /// raises ValueError with the tool's error message.
    #[pyo3(signature = (name, args_json=None))]
    fn call(&mut self, name: &str, args_json: Option<&str>) -> PyResult<String> {
        let args: serde_json::Value = match args_json {
            Some(s) if !s.trim().is_empty() => serde_json::from_str(s).map_err(err)?,
            _ => serde_json::json!({}),
        };
        let v = self.server.call(name, &args).map_err(err)?;
        serde_json::to_string(&v).map_err(err)
    }

    /// Tool definitions (name, description, input schema) as JSON.
    fn tools(&self) -> String {
        pat_mcp::tool_list().to_string()
    }
}

#[pymodule(name = "pat")]
fn pat_module(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(load_machine, m)?)?;
    m.add_function(wrap_pyfunction!(check, m)?)?;
    m.add_function(wrap_pyfunction!(trace_machine, m)?)?;
    m.add_function(wrap_pyfunction!(post, m)?)?;
    m.add_function(wrap_pyfunction!(tilt, m)?)?;
    m.add_function(wrap_pyfunction!(reach, m)?)?;
    m.add_function(wrap_pyfunction!(orient, m)?)?;
    m.add_function(wrap_pyfunction!(rough, m)?)?;
    m.add_function(wrap_pyfunction!(face_mill, m)?)?;
    m.add_function(wrap_pyfunction!(contour_2d, m)?)?;
    m.add_function(wrap_pyfunction!(pocket_2d, m)?)?;
    m.add_function(wrap_pyfunction!(drill, m)?)?;
    m.add_function(wrap_pyfunction!(slot, m)?)?;
    m.add_function(wrap_pyfunction!(adaptive_2d, m)?)?;
    m.add_function(wrap_pyfunction!(bore, m)?)?;
    m.add_function(wrap_pyfunction!(circular, m)?)?;
    m.add_function(wrap_pyfunction!(thread_mill, m)?)?;
    m.add_function(wrap_pyfunction!(chamfer_2d, m)?)?;
    m.add_function(wrap_pyfunction!(trace, m)?)?;
    m.add_function(wrap_pyfunction!(engrave, m)?)?;
    m.add_function(wrap_pyfunction!(cl_passes, m)?)?;
    m.add_function(wrap_pyfunction!(modify_cl, m)?)?;
    m.add_function(wrap_pyfunction!(finish_3d, m)?)?;
    m.add_function(wrap_pyfunction!(deburr, m)?)?;
    m.add_function(wrap_pyfunction!(multi_axis_contour, m)?)?;
    m.add_function(wrap_pyfunction!(rotary, m)?)?;
    m.add_function(wrap_pyfunction!(wrap_paths, m)?)?;
    m.add_function(wrap_pyfunction!(surface, m)?)?;
    m.add_function(wrap_pyfunction!(swarf_wall, m)?)?;
    m.add_function(wrap_pyfunction!(forward, m)?)?;
    m.add_function(wrap_pyfunction!(inverse, m)?)?;
    m.add_function(wrap_pyfunction!(spun_profile, m)?)?;
    m.add_function(wrap_pyfunction!(turn_face, m)?)?;
    m.add_function(wrap_pyfunction!(turn_rough, m)?)?;
    m.add_function(wrap_pyfunction!(turn_finish, m)?)?;
    m.add_function(wrap_pyfunction!(turn_groove, m)?)?;
    m.add_function(wrap_pyfunction!(turn_thread, m)?)?;
    m.add_function(wrap_pyfunction!(turn_drill, m)?)?;
    m.add_function(wrap_pyfunction!(millturn_op, m)?)?;
    m.add_class::<PySession>()?;
    m.add("__version__", env!("CARGO_PKG_VERSION"))?;
    Ok(())
}
