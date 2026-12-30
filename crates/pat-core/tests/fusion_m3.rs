use pat_core::collision::{SceneDef, World};
use pat_core::sim::{machine_trace, simulate, SimOptions};
use pat_core::{Kinematics, MachineDef};
use std::sync::Arc;

fn load_machine(name: &str) -> MachineDef {
    let path = format!("{}/../../machines/{name}", env!("CARGO_MANIFEST_DIR"));
    let src = std::fs::read_to_string(&path).unwrap();
    MachineDef::from_toml(&src).unwrap()
}

#[test]
fn m3_stock_removal_mesh_and_animated_machine_trace() {
    let m = load_machine("trunnion-ac.toml");
    let scene_json = serde_json::json!({
        "tools": [{
            "number": 1,
            "name": "10mm Flat",
            "gauge_length": 100.0,
            "segments": [
                { "kind": "cutter", "diameter": 10.0, "length": 25.0 },
                { "kind": "shank", "diameter": 10.0, "length": 25.0 },
                { "kind": "holder", "diameter": 32.0, "length": 40.0 }
            ]
        }],
        "bodies": [
            {
                "name": "stock",
                "role": "stock",
                "shape": { "type": "box", "min": [-20.0, -15.0, -10.0], "max": [20.0, 15.0, 0.0] }
            }
        ]
    })
    .to_string();
    let scene = SceneDef::parse(&scene_json).unwrap();
    let kin = Kinematics::new(m.clone(), 100.0).unwrap();
    let world = Arc::new(World::build(&kin, &scene, None, None).unwrap());

    let gcode = "G21 G90 G17 G54\nT1 M6\nG43.4 H1\nG0 X-25 Y0 Z15 A0 C0\nG0 Z2\nG1 Z-3 F600\nG1 X25 Y0 Z-3 F1500\nG1 X25 Y5 Z-3 A15 C30 F1200\nG0 Z15\nG49\nM30\n";

    let opts = SimOptions {
        world: Some(world),
        simulate_stock: true,
        stock_resolution: 2.0,
        return_stock_mesh: true,
        ..Default::default()
    };

    // 1. simulate() returns machined stock mesh with removed volume > 0
    let rep = simulate(&m, gcode, &opts);
    assert!(rep.ok, "sim errors: {:?}", rep.issues);
    let st = rep.stock.expect("stock report");
    assert!(st.removed_mm3 > 500.0, "removed {}", st.removed_mm3);
    let sm = rep.stock_mesh.expect("machined stock mesh");
    assert!(!sm.vertices.is_empty() && !sm.indices.is_empty());

    // 2. machine_trace() returns downsampled kinematic frames + rotary axes + stock mesh
    let tr = machine_trace(&m, gcode, &opts, 60);
    assert_eq!(tr.rotary_axes, vec!["A", "C"]);
    assert!(tr.frame_count >= 3);
    assert!(tr.frames.iter().any(|f| f.tool == Some(1)));
    assert!(tr.stock_mesh.is_some());
}
