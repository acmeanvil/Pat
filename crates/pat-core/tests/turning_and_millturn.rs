//! Turning and mill/turn, end to end: plan on the real profile, post in every
//! lathe dialect, replay the G-code with collision and stock checks.

mod common;

use common::*;
use pat_core::collision::{BodyDef, Role, SceneDef, Shape, ToolDef, World};
use pat_core::geom::Mesh;
use pat_core::machine::ToolMount;
use pat_core::math::Vec3;
use pat_core::millturn::{millturn_op, MillTurnResult, MODES};
use pat_core::post::{post, ClMove, ClProgram, Dialect, PostOptions};
use pat_core::sim::{simulate, Report, SimOptions};
use pat_core::spun::{eval, spun_profile, SpunProfile};
use pat_core::turning::{lathe_world, profile_op, revolve, run_op, TurnResult, OPS};
use pat_core::MachineDef;
use serde_json::{json, Value};
use std::sync::Arc;

const TURNING: [Dialect; 4] = [
    Dialect::FanucLathe,
    Dialect::HaasSt,
    Dialect::LinuxcncLathe,
    Dialect::MazakMillturn,
];

/// Shoulders, a taper, a front chamfer and a blind bore.
fn shaft() -> SpunProfile {
    SpunProfile::from_profiles(
        &[
            [-60.0, 19.5],
            [-59.5, 20.0],
            [-35.0, 20.0],
            [-35.0, 15.0],
            [-25.0, 15.0],
            [-20.0, 12.0],
            [-1.0, 12.0],
            [0.0, 11.0],
        ],
        &[[-25.0, 7.5], [0.0, 7.5]],
    )
    .unwrap()
}

fn tools() -> Vec<ToolDef> {
    let mill = |n: u32, d: f64, corner: f64| {
        json!({"number": n, "name": "mill", "gauge_length": 60.0, "segments": [
            {"kind": "cutter", "length": 25.0, "diameter": d, "corner_radius": corner},
            {"kind": "shank", "length": 10.0, "diameter": d},
            {"kind": "holder", "length": 25.0, "diameter": 25.0}]})
    };
    serde_json::from_value(json!([
        {"number": 1, "name": "CNMG rougher", "gauge_length": 40.0, "turning": {"iso_code": "CNMG 120408"}},
        {"number": 2, "name": "VBMT finisher", "gauge_length": 40.0, "turning": {"iso_code": "VBMT 160404"}},
        {"number": 3, "name": "boring bar", "gauge_length": 60.0,
         "turning": {"iso_code": "CCMT 060204", "internal": true, "shank_width_mm": 8.0, "thickness_mm": 0.0}},
        {"number": 4, "name": "groover", "gauge_length": 40.0,
         "turning": {"shape": "groove", "groove_width_mm": 3.0, "nose_radius": 0.2, "max_groove_depth_mm": 25.0}},
        {"number": 5, "name": "threader", "gauge_length": 40.0, "turning": {"shape": "thread", "thread_pitch_mm": 1.5}},
        {"number": 6, "name": "drill", "gauge_length": 70.0, "segments": [
            {"kind": "cutter", "length": 45.0, "diameter": 13.0}, {"kind": "holder", "length": 25.0, "diameter": 30.0}]},
        {"number": 7, "name": "internal groover", "gauge_length": 60.0,
         "turning": {"shape": "groove", "groove_width_mm": 2.0, "internal": true, "shank_width_mm": 8.0}},
        {"number": 8, "name": "internal threader", "gauge_length": 60.0,
         "turning": {"shape": "thread", "thread_pitch_mm": 1.5, "internal": true, "shank_width_mm": 8.0}},
        {"number": 9, "name": "face groover", "gauge_length": 60.0,
         "turning": {"shape": "groove", "groove_width_mm": 2.0, "face": true, "shank_width_mm": 8.0}},
        mill(11, 6.0, 0.0),
        mill(12, 5.0, 0.0),
        mill(13, 6.0, 3.0),
    ]))
    .unwrap()
}

fn mesh_body(name: &str, role: Role, m: &Mesh) -> BodyDef {
    BodyDef {
        name: name.into(),
        role,
        attach: None,
        wcs: None,
        shape: Shape::Mesh {
            vertices: m.vertices.clone(),
            indices: m.triangles.clone(),
        },
        collide: true,
    }
}

fn scene(part: &Mesh, stock: &Mesh) -> SceneDef {
    SceneDef {
        tools: tools(),
        bodies: vec![
            mesh_body("part", Role::Part, part),
            mesh_body("stock", Role::Stock, stock),
        ],
    }
}

fn bar(z0: f64, z1: f64, r: f64) -> Mesh {
    revolve(&SpunProfile::bar(z0, z1, r, 0.0))
}

fn shaft_scene() -> SceneDef {
    scene(&revolve(&shaft()), &bar(-100.0, 1.5, 22.0))
}

fn world(m: &MachineDef, s: &SceneDef) -> World {
    lathe_world(m, s, None, None).unwrap()
}

fn sim(m: &MachineDef, w: &World, gcode: &str) -> Report {
    simulate(
        m,
        gcode,
        &SimOptions {
            world: Some(Arc::new(w.clone())),
            tool_lengths: tools().iter().map(|t| (t.number, t.gauge_length)).collect(),
            simulate_stock: true,
            stock_resolution: 0.5,
            gouge_tolerance: 0.05,
            ..Default::default()
        },
    )
}

fn gcode(m: &MachineDef, cl: &ClProgram, dialect: Dialect) -> String {
    let o = PostOptions {
        dialect,
        ..Default::default()
    };
    post(m, cl, &o)
        .unwrap_or_else(|e| panic!("{dialect:?} {}: {e}", cl.name))
        .gcode
}

fn assert_clean(r: &Report, what: &str, code: &str) {
    assert!(
        r.ok && r.errors == 0,
        "{what}: {:#?}\n{}",
        r.issues.iter().take(6).collect::<Vec<_>>(),
        code.lines().take(60).collect::<Vec<_>>().join("\n")
    );
}

/// Plan, post in every dialect, replay. Removed volume has to agree.
fn run(m: &MachineDef, s: &SceneDef, op: &str, tool: u32, mut p: Value) -> TurnResult {
    p["return_stock_mesh"] = json!(true);
    let w = world(m, s);
    let r = run_op(op, m, &w, tool, &p).unwrap_or_else(|e| panic!("{op} T{tool}: {e}"));
    for d in TURNING {
        let code = gcode(m, &r.cl, d);
        let rep = sim(m, &w, &code);
        assert_clean(&rep, &format!("{op} T{tool} {d:?}"), &code);
        let got = rep.stock.as_ref().expect("stock report").removed_mm3;
        let want = r.summary["removed_mm3"].as_f64().unwrap();
        assert!(
            (got - want).abs() < 0.08 * want + 200.0,
            "{op} {d:?}: simulated {got:.0} mm³, planned {want:.0}"
        );
    }
    r
}

fn next_stock(s: &SceneDef, mesh: &Mesh) -> SceneDef {
    let mut s = s.clone();
    s.bodies.retain(|b| b.role != Role::Stock);
    s.bodies.push(mesh_body("stock", Role::Stock, mesh));
    s
}

fn feeds(cl: &ClProgram) -> Vec<Vec3> {
    cl.moves
        .iter()
        .filter(|m| matches!(m, ClMove::Feed { .. }))
        .map(|m| m.pose().tip)
        .collect()
}

// --- machines and tools ----------------------------------------------------

#[test]
fn lathes_load_and_mills_are_unchanged() {
    for m in all_machines() {
        assert!(m.turning.is_none(), "{}", m.name);
        let v: toml::Value = toml::from_str(&m.to_toml()).unwrap();
        assert!(v.get("turning").is_none());
        assert_eq!(m.with_tool_mount(ToolMount::Radial), m);
    }
    let l = machine(LATHE_ZX);
    let t = l.turning.as_ref().unwrap();
    assert!(t.x_diameter_mode && t.has_css && !t.has_live_tooling);
    assert_eq!(l.chuck_face_wcs(), Some(-100.0));
    assert!(l.y_locked(), "a two-axis lathe gets a locked Y");
    assert!(machine(LATHE_CXZ).turning.unwrap().has_live_tooling);
    let mt = machine(MILLTURN);
    assert!(mt.has_head_rotary() && mt.turning.as_ref().unwrap().has_sub_spindle);
    // Round trip, and x_diameter_mode defaults to true.
    assert_eq!(MachineDef::from_toml(&l.to_toml()).unwrap(), l);
    let bare = LATHE_ZX.replace("x_diameter_mode = true", "");
    assert!(machine(&bare).turning.unwrap().x_diameter_mode);
}

#[test]
fn bad_turning_sections_are_refused() {
    for (a, b) in [
        ("spindle_axis = \"Z\"", "spindle_axis = \"X\""),
        ("max_rpm = 4500.0", "max_rpm = 0.0"),
    ] {
        assert!(MachineDef::from_toml(&LATHE_ZX.replace(a, b)).is_err());
    }
}

// --- spun profiles -----------------------------------------------------------

#[test]
fn spun_profile_is_exact_on_turned_parts() {
    let want = shaft();
    let mesh = revolve(&want);
    let got = spun_profile(&[&mesh]).unwrap();
    for z in [-59.0, -40.0, -30.0, -22.5, -10.0, -0.5] {
        let d = |a: &[[f64; 2]], b: &[[f64; 2]]| {
            (eval(a, z).unwrap_or(0.0) - eval(b, z).unwrap_or(0.0)).abs()
        };
        assert!(d(&got.od_profile, &want.od_profile) < 1e-3, "od at {z}");
        assert!(d(&got.id_profile, &want.id_profile) < 1e-3, "id at {z}");
    }
    assert!((got.z_min + 60.0).abs() < 1e-6 && got.z_max.abs() < 1e-6);
    assert!((got.r_max - 20.0).abs() < 1e-6);
}

#[test]
fn profile_json_takes_points_meshes_and_scenes() {
    let m = machine(LATHE_ZX);
    let w = world(&m, &shaft_scene());
    let v = profile_op(Some(&m), Some(&w), &Value::Null).unwrap();
    assert_eq!(v["chuck_z_mm"], json!(-100.0));
    assert!((v["stock_od_mm"].as_f64().unwrap() - 44.0).abs() < 1e-3);
    assert_eq!(v["r_max_mm"], v["r_max"]);
    let pts = profile_op(None, None, &json!({"od_profile": [[0, 5], [-10, 5]]})).unwrap();
    assert_eq!(pts["od_profile"][0], json!([-10.0, 5.0]));
    // A cylinder along X.
    let c = Mesh::cylinder(Vec3::ZERO, Vec3::X, 7.0, 30.0, 64);
    let p = json!({"mesh": {"vertices": c.vertices, "indices": c.triangles}, "axis": "X"});
    let v = profile_op(None, None, &p).unwrap();
    assert!((v["r_max"].as_f64().unwrap() - 7.0).abs() < 1e-6);
    assert!((v["z_max"].as_f64().unwrap() - 30.0).abs() < 1e-6);
    assert!(profile_op(None, None, &json!({})).is_err());
}

// --- a whole turned part -------------------------------------------------------

#[test]
fn shaft_is_turned_from_bar_in_every_dialect() {
    let m = machine(LATHE_ZX);
    let s = shaft_scene();
    let p = shaft();

    let face = run(&m, &s, "turn_face", 1, json!({"stepdown": 1.0}));
    let past = feeds(&face.cl).iter().map(|t| t.x).fold(0.0, f64::min);
    assert!(
        (past + 1.6).abs() < 1e-6,
        "two nose radii past centre: {past}"
    );
    assert!((face.stock_profile.z_max).abs() < 0.06);

    let s = next_stock(&s, face.stock_mesh.as_ref().unwrap());
    let rough = run(
        &m,
        &s,
        "turn_rough",
        1,
        json!({"stepdown": 2.0, "u_leave_r": 0.3}),
    );
    assert!(rough.summary["level_radii"].as_array().unwrap().len() >= 4);
    // Only the allowance and the 0.8 mm nose's fillet stay at the shoulders.
    assert!(
        rough.summary["max_leftover"]["thickness_mm"]
            .as_f64()
            .unwrap()
            < 1.1,
        "{:#}",
        rough.summary
    );
    for z in [-50.0, -30.0, -10.0] {
        let d = eval(&rough.stock_profile.od_profile, z).unwrap() - eval(&p.od_profile, z).unwrap();
        assert!((0.28..0.35).contains(&d), "leaves u_leave_r at {z}: {d}");
    }

    let s = next_stock(&s, rough.stock_mesh.as_ref().unwrap());
    let fin = run(&m, &s, "turn_finish", 2, json!({}));
    // Nose compensation: cylinders, the taper and the chamfer are on size.
    for z in [-50.0, -30.0, -22.5, -10.0, -0.5] {
        let d = eval(&fin.stock_profile.od_profile, z).unwrap() - eval(&p.od_profile, z).unwrap();
        assert!(d.abs() < 0.03, "finished at {z}: {d}");
    }

    let s = next_stock(&s, fin.stock_mesh.as_ref().unwrap());
    let drill = run(
        &m,
        &s,
        "turn_drill",
        6,
        json!({"cycle": "peck", "peck": 6.0, "depth": 24.8}),
    );
    assert!(drill.summary["passes"].as_u64().unwrap() >= 4);

    let s = next_stock(&s, drill.stock_mesh.as_ref().unwrap());
    let bore = run(
        &m,
        &s,
        "turn_rough",
        3,
        json!({"mode": "id", "stepdown": 0.5, "u_leave_r": 0.1}),
    );
    let s = next_stock(&s, bore.stock_mesh.as_ref().unwrap());
    let bore = run(&m, &s, "turn_finish", 3, json!({"mode": "id"}));
    let r = eval(&bore.stock_profile.id_profile, -12.0).unwrap();
    assert!((r - 7.5).abs() < 0.02, "bore radius {r}");

    let s = next_stock(&s, bore.stock_mesh.as_ref().unwrap());
    let thread = run(
        &m,
        &s,
        "turn_thread",
        5,
        json!({"pitch": 1.5, "z_end": -14.0}),
    );
    let depths: Vec<f64> = serde_json::from_value(thread.summary["depths_mm"].clone()).unwrap();
    assert!((depths.last().unwrap() - 0.6134 * 1.5).abs() < 1e-3);

    let s = next_stock(&s, thread.stock_mesh.as_ref().unwrap());
    let off = run(
        &m,
        &s,
        "turn_groove",
        4,
        json!({"part_off": true, "chamfer": 0.5}),
    );
    let gap = off.stock.max_radius(-62.5, -60.5);
    assert!(gap.is_none(), "cut through: {gap:?}");
}

#[test]
fn threads_share_the_chip_area() {
    let m = machine(LATHE_ZX);
    let w = world(&m, &scene(&bar(-60.0, 0.0, 10.0), &bar(-90.0, 0.0, 10.0)));
    let p = json!({"pitch": 1.5, "z_end": -20.0, "first_depth": 0.25, "min_depth": 0.01});
    let r = run_op("turn_thread", &m, &w, 5, &p).unwrap();
    let t = r.cl.turning.as_ref().unwrap().thread.as_ref().unwrap();
    let d = t.depths();
    for (i, x) in d.iter().enumerate().take(4) {
        assert!((x - 0.25 * ((i + 1) as f64).sqrt()).abs() < 1e-9, "{d:?}");
    }
    // Flank infeed: deeper passes start nearer the chuck by depth * tan 29.5.
    let q = t.passes();
    let dz = q[0].from[0] - q[1].from[0];
    let want = (q[1].depth - q[0].depth) * 29.5f64.to_radians().tan();
    assert!((dz - want).abs() < 1e-9);
    // Finish and spring pass at full depth.
    assert_eq!(
        d.iter().filter(|x| (**x - t.height).abs() < 1e-12).count(),
        2
    );
    assert!(
        r.cl.turning.as_ref().unwrap().css_m_min.is_none(),
        "G97 for threads"
    );
}

#[test]
fn g76_and_single_passes_cut_the_same_thread() {
    let m = machine(LATHE_ZX);
    let s = scene(&bar(-60.0, 0.0, 10.0), &bar(-90.0, 0.0, 10.0));
    let w = world(&m, &s);
    for npt in [false, true] {
        let p = json!({"pitch": 1.5, "z_end": -20.0, "npt": npt, "infeed_deg": 29.5, "finish_allowance": 0.0, "spring_passes": 1});
        let r = run_op("turn_thread", &m, &w, 5, &p).unwrap();
        for d in TURNING {
            let mut vol = Vec::new();
            for cycle in [false, true] {
                let o = PostOptions {
                    dialect: d,
                    thread_cycle: cycle,
                    ..Default::default()
                };
                let code = post(&m, &r.cl, &o).unwrap().gcode;
                let linux_taper = npt && d == Dialect::LinuxcncLathe;
                assert_eq!(
                    code.contains("\nG76"),
                    cycle && !linux_taper,
                    "{d:?}\n{code}"
                );
                let rep = sim(&m, &w, &code);
                if !npt {
                    assert_clean(&rep, &format!("{d:?} cycle={cycle}"), &code);
                }
                vol.push(rep.stock.unwrap().removed_mm3);
            }
            assert!(
                (vol[0] - vol[1]).abs() < 0.03 * vol[0] + 25.0,
                "{d:?} npt={npt}: {vol:?}"
            );
        }
    }
}

#[test]
fn internal_and_tapered_threads() {
    let m = machine(LATHE_ZX);
    let tube = revolve(&SpunProfile::bar(-60.0, 0.0, 22.0, 9.0));
    let s = scene(&tube, &tube);
    let r = run(
        &m,
        &s,
        "turn_thread",
        8,
        json!({"pitch": 1.5, "z_end": -18.0}),
    );
    assert_eq!(r.summary["mode"], "id");
    assert!(feeds(&r.cl)
        .iter()
        .any(|t| (t.x - (9.0 + 0.5413 * 1.5)).abs() < 1e-3));
    // NPT: the thread root grows by 1/32 in radius per mm.
    let cone = SpunProfile::from_profiles(&[[-40.0, 11.25], [0.0, 10.0]], &[]).unwrap();
    let s = scene(&revolve(&cone), &revolve(&cone));
    let r = run(
        &m,
        &s,
        "turn_thread",
        5,
        json!({"tpi": 16.93333, "npt": true, "z_end": -20.0, "diameter": 20.0}),
    );
    let t = r.cl.turning.as_ref().unwrap().thread.clone().unwrap();
    let slope = (t.radius(-20.0, 0.0) - t.radius(0.0, 0.0)) / 20.0;
    assert!((slope - 1.0 / 32.0).abs() < 1e-9);
    assert!((t.radius(0.0, 0.0) - 10.0).abs() < 1e-9);
}

#[test]
fn grooves_use_the_full_blade_width() {
    let m = machine(LATHE_ZX);
    let part = SpunProfile::from_profiles(
        &[
            [-60.0, 15.0],
            [-30.0, 15.0],
            [-30.0, 11.0],
            [-20.0, 11.0],
            [-20.0, 15.0],
            [0.0, 15.0],
        ],
        &[],
    )
    .unwrap();
    let s = scene(&revolve(&part), &bar(-90.0, 0.0, 15.0));
    // Found on the part...
    let r = run(&m, &s, "turn_groove", 4, json!({}));
    let z: Vec<f64> = feeds(&r.cl).iter().map(|t| t.z).collect();
    let (lo, hi) = z
        .iter()
        .fold((f64::MAX, f64::MIN), |a, z| (a.0.min(*z), a.1.max(*z)));
    assert!(
        (lo + 30.0).abs() < 1e-3 && (hi + 23.0).abs() < 1e-3,
        "{lo} {hi}"
    );
    assert!((eval(&r.stock_profile.od_profile, -25.0).unwrap() - 11.0).abs() < 1e-3);
    // ...or given, here exactly one blade wide, with pecks and a dwell.
    let p = json!({"z_start": -20.0, "z_end": -23.0, "bottom_diameter": 22.0, "peck": 1.0, "dwell_s": 0.2});
    let r = run(&m, &s, "turn_groove", 4, p);
    assert_eq!(r.summary["grooves"][0]["plunges"], 1);
    assert!(gcode(&m, &r.cl, Dialect::FanucLathe).contains("G4 X0.20"));
    // A groove narrower than the blade is refused.
    let w = world(&m, &s);
    let p = json!({"z_start": -20.0, "z_end": -22.0, "bottom_diameter": 22.0});
    assert!(run_op("turn_groove", &m, &w, 4, &p)
        .unwrap_err()
        .contains("narrower"));
}

#[test]
fn bore_and_face_grooves() {
    let m = machine(LATHE_ZX);
    let part = SpunProfile::from_profiles(
        &[[-60.0, 22.0], [0.0, 22.0]],
        &[
            [-60.0, 9.0],
            [-15.0, 9.0],
            [-15.0, 11.0],
            [-10.0, 11.0],
            [-10.0, 9.0],
            [0.0, 9.0],
        ],
    )
    .unwrap();
    let s = scene(
        &revolve(&part),
        &revolve(&SpunProfile::bar(-60.0, 0.0, 22.0, 9.0)),
    );
    let r = run(&m, &s, "turn_groove", 7, json!({}));
    assert!((eval(&r.stock_profile.id_profile, -12.5).unwrap() - 11.0).abs() < 1e-3);

    let stock = bar(-60.0, 0.0, 22.0);
    let mut s = scene(&stock, &stock);
    s.bodies.remove(0);
    let p = json!({"inner_diameter": 26.0, "outer_diameter": 34.0, "bottom_z": -3.0});
    let r = run(&m, &s, "turn_groove", 9, p);
    // A ring 8 mm wide on diameter 30, 3 mm deep, less the corner radii.
    let want = std::f64::consts::PI * (17.0f64.powi(2) - 13.0f64.powi(2)) * 3.0;
    let got = r.summary["removed_mm3"].as_f64().unwrap();
    assert!((got - want).abs() < 0.03 * want, "{got} {want}");
}

#[test]
fn the_back_of_the_insert_stays_off_shoulders() {
    let m = machine(LATHE_ZX);
    // A valley behind a front shoulder, too steep for a CNMG's 5° trailing edge.
    let part = SpunProfile::from_profiles(
        &[
            [-60.0, 15.0],
            [-34.0, 15.0],
            [-32.0, 11.0],
            [-22.0, 11.0],
            [-20.0, 15.0],
            [0.0, 15.0],
        ],
        &[],
    )
    .unwrap();
    let s = scene(&revolve(&part), &bar(-90.0, 0.0, 16.0));
    let r = run(
        &m,
        &s,
        "turn_rough",
        1,
        json!({"stepdown": 1.0, "u_leave_r": 0.1}),
    );
    let left = r.summary["max_leftover"]["thickness_mm"].as_f64().unwrap();
    assert!(left > 2.0, "material in the shadow stays: {left}");
    assert!(r.summary["warnings"].to_string().contains("trailing edge"));
    // A 35° insert gets further down.
    let v = run(
        &m,
        &s,
        "turn_rough",
        2,
        json!({"stepdown": 1.0, "u_leave_r": 0.1}),
    );
    assert!(v.summary["max_leftover"]["thickness_mm"].as_f64().unwrap() < left);
}

#[test]
fn left_hand_tools_cut_away_from_the_chuck() {
    let m = machine(LATHE_ZX);
    let part = SpunProfile::from_profiles(
        &[[-60.0, 12.0], [-20.0, 12.0], [-15.0, 15.0], [0.0, 15.0]],
        &[],
    )
    .unwrap();
    let mut s = scene(&revolve(&part), &bar(-90.0, 0.0, 15.0));
    s.tools[1].turning.as_mut().unwrap().hand = Some("L".into());
    let w = world(&m, &s);
    let r = run_op("turn_rough", &m, &w, 2, &json!({"u_leave_r": 0.1})).unwrap();
    let code = gcode(&m, &r.cl, Dialect::FanucLathe);
    assert_clean(&sim(&m, &w, &code), "left hand", &code);
    assert!((eval(&r.stock_profile.od_profile, -30.0).unwrap() - 12.1).abs() < 0.03);
}

#[test]
fn plans_stop_at_the_chuck_and_explain_impossible_jobs() {
    let m = machine(LATHE_ZX);
    let s = scene(&bar(-120.0, 0.0, 15.0), &bar(-120.0, 0.0, 17.0));
    let r = run(&m, &s, "turn_rough", 1, json!({}));
    let z = feeds(&r.cl).iter().map(|t| t.z).fold(0.0, f64::min);
    assert!(z >= -99.0 - 1e-6, "{z}");
    assert!(r.summary["warnings"].to_string().contains("chuck"));

    let w = world(&m, &s);
    let err = |op: &str, t: u32, p: Value| run_op(op, &m, &w, t, &p).unwrap_err();
    assert!(err("turn_rough", 3, json!({"mode": "id"})).contains("drill"));
    assert!(err("turn_rough", 1, json!({"mode": "id"})).contains("internal"));
    assert!(err("turn_rough", 4, json!({})).contains("grooving"));
    assert!(err("turn_thread", 5, json!({})).contains("z_end"));
    assert!(err("turn_groove", 4, json!({"part_off": true, "z_end": -98.0})).contains("chuck"));
    assert!(err("turn_drill", 6, json!({"depth": 150.0})).contains("chuck"));
    assert!(err("turn_rough", 1, json!({"stepdown": -1.0})).contains("stepdown"));
    assert!(err("turn_bevel", 1, json!({})).contains(OPS[0]));
    let mill = machine(TRUNNION_AC);
    assert!(run_op("turn_rough", &mill, &w, 1, &json!({}))
        .unwrap_err()
        .contains("not a lathe"));
    let r = run_op("turn_rough", &m, &w, 1, &json!({"stepdwn": 1.0})).unwrap();
    assert!(r.summary["warnings"].to_string().contains("stepdwn"));
}

#[test]
fn explicit_profiles_need_no_scene_bodies() {
    let m = machine(LATHE_ZX);
    let s = SceneDef {
        tools: tools(),
        bodies: vec![],
    };
    let w = world(&m, &s);
    let p = json!({"od_profile": [[0, 10], [-20, 10], [-20, 14], [-40, 14]], "stock_od_mm": 30, "stock_z_max_mm": 0});
    let r = run_op("turn_rough", &m, &w, 1, &p).unwrap();
    assert!((eval(&r.stock_profile.od_profile, -10.0).unwrap() - 10.25).abs() < 0.02);
}

// --- posts -----------------------------------------------------------------------

#[test]
fn posts_write_the_codes_of_each_control() {
    let m = machine(LATHE_ZX);
    let w = world(&m, &shaft_scene());
    let r = run_op(
        "turn_finish",
        &m,
        &w,
        2,
        &json!({"css_m_min": 200, "max_rpm": 3000, "feed": 0.12}),
    )
    .unwrap();
    let has = |d: Dialect, words: &[&str]| {
        let g = gcode(&m, &r.cl, d);
        for x in words {
            assert!(g.contains(x), "{d:?} lacks {x}\n{g}");
        }
    };
    has(
        Dialect::FanucLathe,
        &["G18", "G50 S3000", "G96 S200", "G99", "T0202", "F0.12"],
    );
    has(Dialect::HaasSt, &["G18", "G50 S3000", "G96 S200", "G99"]);
    has(
        Dialect::LinuxcncLathe,
        &["G18", "G7", "G95", "G96 D3000 S200"],
    );
    has(
        Dialect::MazakMillturn,
        &["G18", "G50 S3000", "G96 S200", "T2 M6"],
    );

    // Diameter and radius machines give X twice and once the radius.
    let g = gcode(&m, &r.cl, Dialect::FanucLathe);
    assert!(g.contains("X40"), "{g}");
    let mut radius = m.clone();
    radius.turning.as_mut().unwrap().x_diameter_mode = false;
    let g = gcode(&radius, &r.cl, Dialect::FanucLathe);
    assert!(!g.contains("X40") && g.contains("X20"), "{g}");
    assert_clean(
        &sim(&radius, &world(&radius, &shaft_scene()), &g),
        "radius mode",
        &g,
    );

    // A fixed speed gives G97, and mills refuse lathe programs.
    let r = run_op("turn_finish", &m, &w, 2, &json!({"rpm": 900})).unwrap();
    assert!(gcode(&m, &r.cl, Dialect::FanucLathe).contains("G97 S900"));
    let o = PostOptions::default();
    assert!(post(&m, &r.cl, &o).is_err());
}

#[test]
fn arcs_in_g18_turn_the_right_way() {
    // A ball end: seen with Z right and X up, cutting from the front over the
    // top toward the chuck runs counter-clockwise (G3).
    let m = machine(LATHE_ZX);
    let od: Vec<[f64; 2]> = (0..=90)
        .map(|i| {
            let a = f64::from(90 - i).to_radians();
            [-10.0 + 10.0 * a.cos(), 10.0 * a.sin()]
        })
        .collect();
    let mut od = od;
    od.insert(0, [-40.0, 10.0]);
    let ball = SpunProfile::from_profiles(&od, &[]).unwrap();
    let s = scene(&revolve(&ball), &bar(-90.0, 0.0, 11.0));
    let r = run(&m, &s, "turn_rough", 1, json!({"stepdown": 1.5}));
    let s = next_stock(&s, r.stock_mesh.as_ref().unwrap());
    let r = run(&m, &s, "turn_finish", 2, json!({}));
    let g = gcode(&m, &r.cl, Dialect::FanucLathe);
    assert!(
        g.lines().any(|l| l.starts_with("G3 ") && l.contains('I')),
        "{g}"
    );
    let z = -3.0;
    let want = (100.0f64 - (z + 10.0f64).powi(2)).sqrt();
    let got = eval(&r.stock_profile.od_profile, z).unwrap();
    assert!((got - want).abs() < 0.03, "{got} {want}");
}

// --- the simulator finds mistakes ---------------------------------------------------

const HEAD: &str = "G21 G18 G40 G99\nG54\nT0101\nG50 S3000\nG96 S200 M3\n";

fn issue<'a>(r: &'a Report, code: &str) -> &'a pat_core::sim::Issue {
    r.issues
        .iter()
        .find(|i| i.code == code)
        .unwrap_or_else(|| panic!("no {code} in {:#?}", r.issues))
}

#[test]
fn simulator_reports_turning_crashes_in_3d() {
    let m = machine(LATHE_ZX);
    let w = world(&m, &shaft_scene());
    let go = |body: &str| sim(&m, &w, &format!("{HEAD}{body}\nM5\nG28 U0 W0\nM30\n"));

    // X30 is a diameter: 15 mm radius, 5 mm into the big diameter.
    let r = go("G0 X50 Z5\nG0 X30\nG1 Z-50 F0.2\nG0 X50");
    let g = issue(&r, "gouge");
    let [x, y, z] = g.position.unwrap();
    assert!(
        (15.0..=20.0).contains(&x) && y == 0.0 && (-51.0..-34.0).contains(&z),
        "{g:?}"
    );

    let r = go("G0 X60 Z5\nG0 Z-103");
    let c = issue(&r, "collision");
    assert!(c.message.contains("chuck") && c.position.is_some(), "{c:?}");

    let r = go("G0 X50 Z5\nG0 X42 Z-20");
    let p = issue(&r, "rapid_into_stock").position.unwrap();
    assert!((p[0] - 21.5).abs() < 1.0, "{p:?}");

    // Same move in radius terms misses: U and W are incremental, U on diameter.
    let r = go("G0 X50 Z5\nG0 W-25\nG0 U-4\nG0 U4\nG0 W25");
    assert!(r.ok, "{:#?}", r.issues);

    let r = sim(
        &m,
        &w,
        "G21 G18 G99\nG54\nT0101\nG0 X43 Z5\nG1 Z-10 F0.2\nM30\n",
    );
    issue(&r, "spindle");
    let r = sim(
        &m,
        &w,
        "G21 G18 G99\nG54\nT0101\nG97 S9000 M3\nG0 X50 Z5\nM30\n",
    );
    issue(&r, "spindle");
    let r = sim(
        &m,
        &w,
        "G21 G18 G99\nG54\nT0101\nG96 S200 M3\nG0 X50 Z5\nM30\n",
    );
    assert_eq!(
        issue(&r, "spindle").severity,
        pat_core::interp::Severity::Warning
    );
    let r = go("G71 U1 R1");
    issue(&r, "unsupported");
}

#[test]
fn feed_modes_set_the_cycle_time() {
    let m = machine(LATHE_ZX);
    let t = |code: &str| simulate(&m, code, &SimOptions::default()).cutting_time_s;
    // 100 mm at 0.2 mm/rev and 1000 rpm is 30 s; per minute the same.
    let rev = t("G21 G18 G99\nG54\nG97 S1000 M3\nG0 X50 Z0\nG1 Z-100 F0.2\nM30\n");
    let min = t("G21 G18 G98\nG54\nG97 S1000 M3\nG0 X50 Z0\nG1 Z-100 F200\nM30\n");
    assert!(
        (rev - 30.0).abs() < 0.5 && (min - 30.0).abs() < 0.5,
        "{rev} {min}"
    );
    // 314.16 m/min on diameter 100 is 1000 rpm; the clamp halves it.
    let css = t("G21 G18 G99\nG54\nG50 S4000\nG96 S314.159 M3\nG0 X100 Z0\nG1 Z-100 F0.2\nM30\n");
    let held = t("G21 G18 G99\nG54\nG50 S500\nG96 S314.159 M3\nG0 X100 Z0\nG1 Z-100 F0.2\nM30\n");
    assert!(
        (css - 30.0).abs() < 0.5 && (held - 60.0).abs() < 0.8,
        "{css} {held}"
    );
    let g32 = t("G21 G18 G99\nG54\nG97 S500 M3\nG0 X50 Z0\nG32 Z-50 F2\nM30\n");
    assert!((g32 - 3.0).abs() < 0.3, "{g32}");
}

// --- mill/turn ---------------------------------------------------------------------

fn plain(r: f64, len: f64) -> SceneDef {
    let b = bar(-len, 0.0, r);
    let mut s = scene(&b, &b);
    // No finished part to gouge: these features are cut into the blank.
    s.bodies.remove(0);
    s
}

fn mill(
    m: &MachineDef,
    s: &SceneDef,
    mode: &str,
    tool: u32,
    mut p: Value,
    ds: &[Dialect],
) -> MillTurnResult {
    p["return_stock_mesh"] = json!(true);
    let w = world(m, s);
    let r = millturn_op(m, &w, tool, mode, &p).unwrap_or_else(|e| panic!("{mode}: {e}"));
    for d in ds {
        let code = gcode(m, &r.cl, *d);
        let rep = sim(m, &w, &code);
        assert_clean(&rep, &format!("{mode} {d:?} on {}", m.name), &code);
        assert!(
            rep.stock.unwrap().removed_mm3 > 10.0,
            "{mode} {d:?} cuts nothing"
        );
    }
    r
}

fn material(r: &MillTurnResult, p: Vec3) -> bool {
    let m = r.stock_mesh.as_ref().unwrap();
    pat_core::geom::Bvh::build(m).contains(m, p)
}

#[test]
fn live_tools_work_on_the_face() {
    for src in [LATHE_CXZ, MILLTURN] {
        let m = machine(src);
        let s = plain(20.0, 60.0);
        let sq = json!([[-9, -9], [9, -9], [9, 9], [-9, 9]]);
        let r = mill(
            &m,
            &s,
            "axial_pocket",
            11,
            json!({"boundary": sq, "depth": 4}),
            &TURNING,
        );
        assert!(
            !material(&r, Vec3::new(7.0, 7.0, -2.0)) && material(&r, Vec3::new(11.0, 0.3, -2.0))
        );
        let p = json!({"boundary": sq, "depth": 4, "adaptive": true, "stepover": 1.5});
        mill(
            &m,
            &s,
            "axial_pocket",
            11,
            p,
            &[Dialect::FanucLathe, Dialect::MazakMillturn],
        );

        let hex = json!({"flats": {"sides": 6, "across_flats": 32}, "depth": 5});
        let r = mill(&m, &s, "axial_contour", 11, hex, &TURNING);
        assert!(
            !material(&r, Vec3::new(16.7, 0.2, -2.0)) && material(&r, Vec3::new(15.3, 0.2, -2.0))
        );

        let p = json!({"bolt_circle": {"count": 4, "diameter": 26, "start_angle_deg": 45}, "depth": 10});
        let r = mill(&m, &s, "axial_drill", 12, p, &TURNING);
        let c = 13.0 * std::f64::consts::FRAC_1_SQRT_2;
        assert!(!material(&r, Vec3::new(-c, c, -5.0)) && material(&r, Vec3::new(13.0, 0.0, -5.0)));
    }
}

#[test]
fn face_work_without_y_uses_polar_interpolation() {
    let m = machine(LATHE_CXZ);
    let w = world(&m, &plain(20.0, 60.0));
    let p = json!({"flats": {"sides": 6, "across_flats": 32}, "depth": 3});
    let r = millturn_op(&m, &w, 11, "axial_contour", &p).unwrap();
    let g = gcode(&m, &r.cl, Dialect::FanucLathe);
    for x in ["G12.1", "G13.1", "M154", "M133", "M135", "M155"] {
        assert!(g.contains(x), "{x}\n{g}");
    }
    let g = gcode(&m, &r.cl, Dialect::HaasSt);
    assert!(g.contains("M154") && !g.contains("G12.1"), "{g}");
}

#[test]
fn live_tools_work_on_the_side() {
    for src in [LATHE_CXZ, MILLTURN] {
        let m = machine(src);
        let s = plain(20.0, 70.0);
        let p = json!({"holes": [{"z": -15}, {"z": -30, "angle_deg": 30}], "count": 3, "depth": 8});
        let r = mill(&m, &s, "radial_drill", 12, p, &TURNING);
        let a = 120f64.to_radians();
        assert!(!material(
            &r,
            Vec3::new(16.0 * a.cos(), 16.0 * a.sin(), -15.0)
        ));
        assert!(material(&r, Vec3::new(-16.0, 0.0, -15.0)));

        // Keyway: blind, one cutter wide; then a wider, open one.
        let p = json!({"z_start": -10, "z_end": -30, "depth": 4, "angle_deg": 90});
        let r = mill(&m, &s, "radial_slot", 11, p, &TURNING);
        assert!(
            !material(&r, Vec3::new(0.0, 18.0, -20.0)) && material(&r, Vec3::new(18.0, 0.0, -20.0))
        );
        let p = json!({"z_start": 0, "z_end": -15, "depth": 3, "width": 9, "stepover": 1.5});
        mill(
            &m,
            &s,
            "radial_slot",
            11,
            p,
            &[Dialect::FanucLathe, Dialect::MazakMillturn],
        );

        // A spiral groove, half a turn over 20 mm.
        let p =
            json!({"paths": [[[-10, 0], [-30, 180]]], "degrees": true, "depth": 2, "stepdown": 1});
        let r = mill(&m, &s, "wrapped_contour", 11, p, &TURNING);
        assert!(
            !material(&r, Vec3::new(0.0, 19.0, -20.0))
                && material(&r, Vec3::new(0.0, -19.0, -20.0))
        );
    }
}

#[test]
fn b_axis_work() {
    let m = machine(MILLTURN);
    let d = [Dialect::MazakMillturn];
    let s = plain(20.0, 70.0);
    // A hole at 45° into the front edge.
    let p = json!({"holes": [{"x": 18, "y": 0, "z": -1}], "b_deg": 45, "depth": 8});
    let r = mill(&m, &s, "b_axis_3plus2", 12, p, &d);
    let g = gcode(&m, &r.cl, Dialect::MazakMillturn);
    assert!(g.contains("G43.4") && g.contains("B45"), "{g}");

    // A flat at 45°, roughed 3+2, then its surface finished.
    let cone =
        SpunProfile::from_profiles(&[[-70.0, 20.0], [-10.0, 20.0], [0.0, 10.0]], &[]).unwrap();
    let s = scene(&revolve(&cone), &bar(-70.0, 0.0, 20.0));
    let p = json!({"b_deg": 45, "stepdown": 2, "rough": {"resolution": 0.5}});
    let r = mill(&m, &s, "b_axis_3plus2", 11, p, &d);
    assert!(
        r.summary["removed_mm3"].as_f64().unwrap() > 300.0,
        "{:#}",
        r.summary
    );
    let s2 = next_stock(&s, r.stock_mesh.as_ref().unwrap());
    let p =
        json!({"b_deg": 60, "stepover": 2.0, "surface": {"step": 1.5, "region": [-8, -8, 8, 8]}});
    mill(&m, &s2, "b_axis_surface", 13, p, &d);
}

#[test]
fn turned_stock_carries_over_to_live_tools() {
    let m = machine(LATHE_CXZ);
    let s = shaft_scene();
    let rough = run(&m, &s, "turn_rough", 1, json!({"stepdown": 2.0}));
    // A cross hole in the 24 mm diameter: after turning the approach is free
    // and only what is left is removed.
    let blank = world(&m, &s);
    let s2 = next_stock(&s, rough.stock_mesh.as_ref().unwrap());
    let turned = world(&m, &s2);
    let p = json!({"holes": [{"z": -10}], "radius": 12.25, "depth": 3.0, "cycle": "drill"});
    let mut s3 = s2.clone();
    s3.bodies.retain(|b| b.role != Role::Part);
    let r = millturn_op(&m, &world(&m, &s3), 12, "radial_drill", &p).unwrap();
    let g = gcode(&m, &r.cl, Dialect::FanucLathe);
    assert!(
        !sim(&m, &blank, &g).ok,
        "in the blank the drill rapids into material"
    );
    let rep = sim(&m, &world(&m, &s3), &g);
    assert_clean(&rep, "cross hole", &g);
    drop(turned);

    // The same inside one program: turning first, then the live tool.
    let turn = gcode(&m, &rough.cl, Dialect::FanucLathe);
    let both = format!("{}\n{}", turn.replace("M30", ""), g).replace('%', "");
    let mut blank = s.clone();
    blank.bodies.retain(|b| b.role != Role::Part);
    let rep = sim(&m, &world(&m, &blank), &both);
    assert_clean(&rep, "turning then milling", &both);
}

#[test]
fn live_tools_need_their_spindle_and_machine() {
    let m = machine(LATHE_CXZ);
    let w = world(&m, &plain(20.0, 60.0));
    let p = json!({"holes": [{"z": -15}], "depth": 5});
    let r = millturn_op(&m, &w, 12, "radial_drill", &p).unwrap();
    let g = gcode(&m, &r.cl, Dialect::FanucLathe);
    let off: String = g
        .lines()
        .filter(|l| !l.starts_with("M133"))
        .map(|l| format!("{l}\n"))
        .collect();
    issue(&sim(&m, &w, &off), "spindle");

    let e = |m: &MachineDef, mode: &str, t: u32, p: Value| {
        millturn_op(m, &world(m, &plain(20.0, 60.0)), t, mode, &p).unwrap_err()
    };
    assert!(e(&machine(LATHE_ZX), "axial_drill", 12, json!({})).contains("live tooling"));
    assert!(e(&m, "b_axis_3plus2", 12, json!({})).contains("tilting head"));
    assert!(e(&m, "subspindle_transfer", 12, json!({})).contains("sub-spindle"));
    assert!(e(&m, "axial_drill", 1, json!({})).contains("turning tool"));
    assert!(e(&m, "nonsense", 12, json!({})).contains(MODES[0]));
}

#[test]
fn transfer_sets_up_the_second_side() {
    let m = machine(MILLTURN);
    let s = scene(&revolve(&shaft()), &revolve(&shaft()));
    let w = world(&m, &s);
    let r = millturn_op(
        &m,
        &w,
        1,
        "subspindle_transfer",
        &json!({"grip_length": 18}),
    )
    .unwrap();
    assert_eq!(r.summary["simulated"], false);
    assert_eq!(r.summary["pickup_z"], -18.0);
    let side = &r.summary["second_side"];
    assert_eq!(side["chuck_z_mm"], -42.0);
    let p: SpunProfile = serde_json::from_value(side["part_profile"].clone()).unwrap();
    // The big diameter is at the front now.
    assert!((eval(&p.od_profile, -10.0).unwrap() - 20.0).abs() < 1e-3);
    assert!((eval(&p.od_profile, -50.0).unwrap() - 12.0).abs() < 1e-3);
    let g = gcode(&m, &r.cl, Dialect::MazakMillturn);
    assert_clean(&sim(&m, &w, &g), "park", &g);
    assert!(!g.contains("M203"), "{g}");
    // The returned bodies are a working scene.
    let mut two = json!({"tools": tools(), "bodies": side["bodies"]});
    two["tools"][0]["number"] = json!(1);
    SceneDef::from_json(&two.to_string()).unwrap();
}

// --- form tools -----------------------------------------------------------------------

#[test]
fn form_tools_cut_with_every_section() {
    let m = machine(LATHE_CXZ);
    let mut s = plain(20.0, 60.0);
    s.tools.push(
        serde_json::from_value(
            json!({"number": 20, "name": "step drill", "gauge_length": 60.0, "segments": [
            {"kind": "cutter", "length": 6.0, "diameter": 4.0},
            {"kind": "cutter", "length": 2.0, "diameter_bottom": 4.0, "diameter_top": 10.0},
            {"kind": "cutter", "length": 8.0, "diameter": 10.0},
            {"kind": "holder", "length": 44.0, "diameter": 20.0}]}),
        )
        .unwrap(),
    );
    let w = world(&m, &s);
    let p = json!({"holes": [{"x": 8, "y": 0}], "depth": 12, "cycle": "drill", "return_stock_mesh": true});
    let r = millturn_op(&m, &w, 20, "axial_drill", &p).unwrap();
    // Wide at the top, narrow at the bottom.
    assert!(!material(&r, Vec3::new(12.0, 0.2, -2.0)) && material(&r, Vec3::new(12.0, 0.2, -9.0)));
    assert!(!material(&r, Vec3::new(8.2, 0.2, -11.0)));
    let g = gcode(&m, &r.cl, Dialect::FanucLathe);
    let mut o = tools();
    o.extend(s.tools.last().cloned());
    let rep = sim(&m, &w, &g);
    let removed = rep.stock.as_ref().unwrap().removed_mm3;
    let pi = std::f64::consts::PI;
    let want = pi * 4.0 * 6.0 + pi * 2.0 / 3.0 * (4.0 + 10.0 + 25.0) + pi * 25.0 * 4.0;
    assert!((removed - want).abs() < 0.12 * want, "{removed} {want}");
}

// --- random parts ------------------------------------------------------------------------

/// Random steps, tapers and recesses, turned with random inserts: whatever
/// the tool cannot reach may stay, but nothing may be gouged or hit.
#[test]
fn random_parts_are_never_gouged() {
    let m = machine(LATHE_ZX);
    let mut rng = Lcg(7);
    for case in 0..80 {
        let bore = case % 2 == 1;
        let (lo, hi) = if bore { (9.0, 16.0) } else { (4.0, 20.0) };
        let (mut z, mut pts) = (-60.0, vec![[-60.0, rng.range(lo, hi)]]);
        while z < 0.0 {
            let r = pts[pts.len() - 1][1];
            z = (z + rng.range(1.0, 14.0)).min(0.0);
            let next = match (rng.next_f64() * 3.0) as u32 {
                0 => r,
                1 => rng.range(lo, hi),
                _ => {
                    pts.push([z, r]);
                    rng.range(lo, hi)
                }
            };
            pts.push([z, next]);
        }
        let (part, stock) = if bore {
            let od = [[-60.0, 22.0], [0.0, 22.0]];
            (
                SpunProfile::from_profiles(&od, &pts).unwrap(),
                revolve(&SpunProfile::bar(-60.0, 0.5, 22.0, 8.5)),
            )
        } else {
            (
                SpunProfile::from_profiles(&pts, &[]).unwrap(),
                bar(-90.0, 0.5, 21.0),
            )
        };
        let mut s = scene(&revolve(&part), &stock);
        let tool = if bore {
            3
        } else {
            1 + (rng.next_f64() * 2.0) as u32
        };
        let d = TURNING[case % 4];
        if !bore && case % 8 == 2 {
            for t in &mut s.tools[..2] {
                t.turning.as_mut().unwrap().hand = Some("L".into());
            }
        }
        for op in ["turn_rough", "turn_finish"] {
            let p = json!({
                "stepdown": rng.range(0.5, 3.0), "u_leave_r": rng.range(0.0, 0.4),
                "w_leave_z": rng.range(0.0, 0.2), "return_stock_mesh": true,
            });
            let w = world(&m, &s);
            let r = match run_op(op, &m, &w, tool, &p) {
                Ok(r) => r,
                Err(e) => panic!("case {case} {op}: {e}\n{pts:?}"),
            };
            let code = gcode(&m, &r.cl, d);
            let rep = sim(&m, &w, &code);
            let bad: Vec<_> = rep
                .issues
                .iter()
                // The planner reports holders rubbing on stock it cannot reach.
                .filter(|i| {
                    !(i.code == "holder_rubs_stock"
                        && r.summary["warnings"].to_string().contains("rubs"))
                })
                .collect();
            assert!(
                bad.is_empty(),
                "case {case} {op} T{tool} {d:?}: {:#?}\n{pts:?}\n{p}\n{code}",
                bad[0]
            );
            s = next_stock(&s, r.stock_mesh.as_ref().unwrap());
        }
    }
}
