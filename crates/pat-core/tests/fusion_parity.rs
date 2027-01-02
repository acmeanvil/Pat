use pat_core::collision::{Role, SceneDef, World};
use pat_core::math::Vec3;
use pat_core::ops2d::{
    contour_2d, drill_holes, face_mill, pocket_2d, ContourParams, ContourSide, DrillCycle,
    DrillParams, FaceParams, HoleSpec, PocketParams,
};
use pat_core::post::{post, ClMove, ClProgram, ClTool, Dialect, PostOptions};
use pat_core::sim::{simulate, SimOptions};
use pat_core::stock::Voxels;
use pat_core::{Kinematics, MachineDef};
use std::sync::Arc;

fn load_machine(name: &str) -> MachineDef {
    let path = format!("{}/../../machines/{name}", env!("CARGO_MANIFEST_DIR"));
    let src = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("read {path}: {e}"));
    MachineDef::from_toml(&src).expect("valid machine")
}

#[test]
fn in_memory_json_mesh_scene_builds_world_without_disk_stl() {
    let m = load_machine("vmc-3axis.toml");
    let scene_json = serde_json::json!({
        "tools": [{
            "number": 1,
            "name": "8mm Flat",
            "gauge_length": 75.0,
            "segments": [
                { "kind": "cutter", "diameter": 8.0, "length": 25.0 },
                { "kind": "shank", "diameter": 8.0, "length": 25.0 },
                { "kind": "holder", "diameter": 36.0, "length": 25.0 }
            ]
        }],
        "bodies": [
            {
                "name": "part",
                "role": "part",
                "shape": {
                    "type": "mesh",
                    "vertices": [
                        [0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [20.0, 20.0, 0.0], [0.0, 20.0, 0.0],
                        [0.0, 0.0, 10.0], [20.0, 0.0, 10.0], [20.0, 20.0, 10.0], [0.0, 20.0, 10.0]
                    ],
                    "indices": [
                        [0, 2, 1], [0, 3, 2],
                        [4, 5, 6], [4, 6, 7],
                        [0, 1, 5], [0, 5, 4],
                        [2, 3, 7], [2, 7, 6],
                        [0, 4, 7], [0, 7, 3],
                        [1, 2, 6], [1, 6, 5]
                    ]
                }
            },
            {
                "name": "stock",
                "role": "stock",
                "shape": { "type": "box", "min": [-2.0, -2.0, 0.0], "max": [22.0, 22.0, 12.0] }
            }
        ]
    })
    .to_string();

    let scene = SceneDef::parse(&scene_json).expect("parse JSON scene");
    let kin = Kinematics::new(m.clone(), m.default_tool_length).unwrap();
    let world = World::build(&kin, &scene, None, None).expect("build world from JSON mesh");
    let parts = world.table_meshes(Role::Part);
    assert_eq!(parts.len(), 1);
    assert_eq!(parts[0].1.triangles.len(), 12);
}

#[test]
fn ops2d_face_contour_pocket_and_drill_cycles() {
    let face = face_mill(&FaceParams {
        x_min: -20.0,
        x_max: 20.0,
        y_min: -15.0,
        y_max: 15.0,
        z_top: 2.0,
        z_bottom: 0.0,
        tool_diameter: 16.0,
        stepover: 10.0,
        stepdown: 1.0,
        ..Default::default()
    });
    assert_eq!(face.levels.len(), 2);
    assert!(face.moves.len() > 10);
    assert!(face.cut_length_mm > 100.0);

    let square = vec![[0.0, 0.0], [30.0, 0.0], [30.0, 20.0], [0.0, 20.0]];
    let contour = contour_2d(
        std::slice::from_ref(&square),
        &ContourParams {
            z_top: 0.0,
            z_bottom: -6.0,
            tool_diameter: 8.0,
            stepdown: 3.0,
            side: ContourSide::Outside,
            ..Default::default()
        },
    );
    assert_eq!(contour.levels.len(), 2);
    assert!(contour.warnings.is_empty());

    let pocket = pocket_2d(
        &square,
        &PocketParams {
            z_top: 0.0,
            z_bottom: -4.0,
            tool_diameter: 6.0,
            stepover: 3.0,
            stepdown: 2.0,
            ..Default::default()
        },
    );
    assert_eq!(pocket.levels.len(), 2);
    assert!(pocket.moves.len() > 15);
    assert!(pocket.warnings.is_empty());

    let holes = vec![
        HoleSpec {
            x: 10.0,
            y: 10.0,
            z_top: 0.0,
            z_bottom: -12.0,
            diameter_mm: 5.0,
            pitch_mm: Some(1.0),
            label: Some("M6x1.0".into()),
        },
        HoleSpec {
            x: 20.0,
            y: 10.0,
            z_top: 0.0,
            z_bottom: -12.0,
            diameter_mm: 5.0,
            pitch_mm: Some(1.0),
            label: Some("M6x1.0".into()),
        },
    ];
    let peck = drill_holes(
        &holes,
        &DrillParams {
            cycle: DrillCycle::Peck,
            peck_depth: 4.0,
            ..Default::default()
        },
    );
    assert_eq!(peck.hole_count, 2);
    assert!(peck.canned_gcode_hint.contains("G83"));
    assert!(peck.canned_gcode_hint.contains("G80"));

    let tap = drill_holes(
        &holes,
        &DrillParams {
            cycle: DrillCycle::Tap,
            spindle_rpm: 600.0,
            ..Default::default()
        },
    );
    assert!(tap.canned_gcode_hint.contains("G84"));
    assert!(tap.canned_gcode_hint.contains("F600.0"));
}

#[test]
fn all_five_post_dialects_simulate_cleanly() {
    let m5 = load_machine("trunnion-ac.toml");
    let m3 = load_machine("vmc-3axis.toml");
    let cl_5axis = ClProgram {
        turning: None,
        name: "dialect_test".into(),
        tool: ClTool {
            number: 1,
            length: 100.0,
            diameter: Some(10.0),
        },
        spindle_rpm: Some(10000.0),
        coolant: true,
        moves: vec![
            ClMove::Rapid {
                tip: Vec3::new(0.0, 0.0, 30.0),
                axis: Vec3::Z,
            },
            ClMove::Feed {
                tip: Vec3::new(0.0, 0.0, 10.0),
                axis: Vec3::Z,
                feed: 800.0,
            },
            ClMove::Feed {
                tip: Vec3::new(20.0, 0.0, 10.0),
                axis: Vec3::new(0.0, 0.2588, 0.9659).normalized().unwrap(),
                feed: 1200.0,
            },
            ClMove::Rapid {
                tip: Vec3::new(20.0, 0.0, 30.0),
                axis: Vec3::Z,
            },
        ],
    };

    for (dialect, marker) in [
        (Dialect::LinuxcncJoint, "G93"),
        (Dialect::FanucTcp, "G43.4"),
        (Dialect::HaasNgc, "G234"),
        (Dialect::Siemens840d, "TRAORI"),
    ] {
        let out = post(
            &m5,
            &cl_5axis,
            &PostOptions {
                dialect,
                ..Default::default()
            },
        )
        .unwrap_or_else(|e| panic!("post {dialect:?}: {e}"));
        assert!(
            out.gcode.contains(marker),
            "{dialect:?} missing {marker}:\n{}",
            out.gcode
        );
        let sim = simulate(
            &m5,
            &out.gcode,
            &SimOptions {
                tool_lengths: [(1, 100.0)].into_iter().collect(),
                ..Default::default()
            },
        );
        assert!(
            sim.ok,
            "{dialect:?} failed sim: {:?}\n{}",
            sim.issues, out.gcode
        );
    }

    // GRBL 3-axis test
    let cl_3axis = ClProgram {
        turning: None,
        name: "grbl_test".into(),
        tool: ClTool {
            number: 1,
            length: 80.0,
            diameter: Some(6.0),
        },
        spindle_rpm: Some(12000.0),
        coolant: false,
        moves: vec![
            ClMove::Rapid {
                tip: Vec3::new(0.0, 0.0, 20.0),
                axis: Vec3::Z,
            },
            ClMove::Feed {
                tip: Vec3::new(0.0, 0.0, 5.0),
                axis: Vec3::Z,
                feed: 500.0,
            },
            ClMove::Feed {
                tip: Vec3::new(25.0, 10.0, 5.0),
                axis: Vec3::Z,
                feed: 1200.0,
            },
            ClMove::Rapid {
                tip: Vec3::new(25.0, 10.0, 20.0),
                axis: Vec3::Z,
            },
        ],
    };
    let grbl_out = post(
        &m3,
        &cl_3axis,
        &PostOptions {
            dialect: Dialect::Grbl,
            ..Default::default()
        },
    )
    .expect("grbl post");
    assert!(!grbl_out.gcode.contains("M6"));
    assert!(!grbl_out.gcode.contains("G43"));
    let grbl_sim = simulate(
        &m3,
        &grbl_out.gcode,
        &SimOptions {
            tool_length: Some(80.0),
            ..Default::default()
        },
    );
    assert!(grbl_sim.ok, "grbl sim failed: {:?}", grbl_sim.issues);
}

#[test]
fn voxel_surface_mesh_and_collision_issue_position() {
    let v = Voxels::from_box(Vec3::ZERO, Vec3::new(4.0, 4.0, 2.0), 1.0);
    let m = v.to_surface_mesh();
    // 4x4x2 box has exposed surface area: 2*(4*4 + 4*2 + 4*2) = 64 faces = 128 triangles
    assert_eq!(m.triangles.len(), 128);
    assert_eq!(m.vertices.len(), 64 * 4);

    // Trigger a deliberate collision with a fixture box and verify Issue.position is populated.
    let mach = load_machine("vmc-3axis.toml");
    let scene_json = serde_json::json!({
        "tools": [{
            "number": 1,
            "name": "10mm End Mill",
            "gauge_length": 80.0,
            "segments": [
                { "kind": "cutter", "diameter": 10.0, "length": 30.0 },
                { "kind": "holder", "diameter": 40.0, "length": 50.0 }
            ]
        }],
        "bodies": [{
            "name": "clamp",
            "role": "fixture",
            "shape": { "type": "box", "min": [-10.0, -10.0, 0.0], "max": [10.0, 10.0, 20.0] }
        }]
    })
    .to_string();
    let scene = SceneDef::parse(&scene_json).unwrap();
    let kin = Kinematics::new(mach.clone(), 80.0).unwrap();
    let world = Arc::new(World::build(&kin, &scene, None, None).unwrap());
    let gcode = "G21 G90 G54\nT1 M6\nG0 X0 Y0 Z40\nG1 Z5 F500\nM30\n";
    let rep = simulate(
        &mach,
        gcode,
        &SimOptions {
            world: Some(world),
            ..Default::default()
        },
    );
    assert!(!rep.ok);
    let coll = rep
        .issues
        .iter()
        .find(|i| i.code == "collision")
        .expect("collision issue");
    assert!(
        coll.position.is_some(),
        "collision issue should carry 3D WCS position"
    );
}
