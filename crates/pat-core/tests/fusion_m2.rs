use pat_core::collision::{Role, SceneDef, World};
use pat_core::finish3d::{
    deburr_3d, finish_3d, multi_axis_contour, DeburrParams, Finish3dMode, Finish3dParams,
    MultiAxisContourParams, MultiAxisStation,
};
use pat_core::geom::Mesh;
use pat_core::math::Vec3;
use pat_core::rotary::{rotary_contour, RotaryFrame, RotaryParams};
use pat_core::stock::CutterShape;
use pat_core::{Kinematics, MachineDef};

fn load_machine(name: &str) -> MachineDef {
    let path = format!("{}/../../machines/{name}", env!("CARGO_MANIFEST_DIR"));
    let src = std::fs::read_to_string(&path).unwrap();
    MachineDef::from_toml(&src).unwrap()
}

/// Build a stepped L-shaped test mesh (flat top plateau + vertical wall + lower terrace)
/// so every 3D strategy (steep walls, flat terraces, concave corner valley) has real geometry!
fn stepped_part_mesh() -> Mesh {
    let mut m = Mesh::cuboid(Vec3::new(-25.0, -20.0, -20.0), Vec3::new(25.0, 20.0, -8.0));
    m.append(&Mesh::cuboid(
        Vec3::new(-25.0, 2.0, -8.0),
        Vec3::new(25.0, 20.0, 0.0),
    ));
    m
}

#[test]
fn m2_all_eleven_3d_finishing_modes() {
    let part = stepped_part_mesh();
    let p = Finish3dParams {
        cutter: CutterShape::ball(6.0, 20.0),
        stepover: 3.0,
        stepdown: 3.0,
        step: 2.0,
        resolution: 1.5,
        reference_diameter: 14.0,
        rest_threshold: 0.2,
        ..Default::default()
    };

    for mode in [
        Finish3dMode::Parallel,
        Finish3dMode::Radial,
        Finish3dMode::Spiral,
        Finish3dMode::Flat,
        Finish3dMode::Project,
        Finish3dMode::Contour3d,
        Finish3dMode::Ramp,
        Finish3dMode::SteepShallow,
        Finish3dMode::OffsetRough,
        Finish3dMode::Pencil,
        Finish3dMode::Corner,
    ] {
        let r = finish_3d(&[&part], Vec3::ZERO, mode, &p, None);
        assert!(
            !r.moves.is_empty(),
            "{mode:?} produced 0 moves (warnings: {:?})",
            r.warnings
        );
        assert!(
            r.cut_length_mm > 5.0,
            "{mode:?} cut length too small: {}",
            r.cut_length_mm
        );
    }
}

#[test]
fn m2_deburr_multi_axis_contour_and_rotary_contour() {
    let m5 = load_machine("trunnion-ac.toml");
    let kin5 = Kinematics::new(m5.clone(), 90.0).unwrap();

    // 1. 3D/5-Axis Deburr along convex top edges
    let edges = vec![vec![[-20.0, 2.0, 0.0], [20.0, 2.0, 0.0], [20.0, 20.0, 0.0]]];
    let db = deburr_3d(&edges, Some(&kin5), None, None, &DeburrParams::default());
    assert!(db.moves.len() >= 5 && db.cut_length_mm > 30.0);

    // 2. Multi-Axis Contour with tilted normals
    let curves = vec![vec![
        MultiAxisStation {
            tip: [-15.0, 0.0, -4.0],
            axis: [0.0, -0.25, 0.968],
        },
        MultiAxisStation {
            tip: [0.0, 0.0, -4.0],
            axis: [0.0, -0.25, 0.968],
        },
        MultiAxisStation {
            tip: [15.0, 0.0, -4.0],
            axis: [0.0, -0.25, 0.968],
        },
    ]];
    let mac = multi_axis_contour(
        &curves,
        &kin5,
        None,
        None,
        &MultiAxisContourParams::default(),
    );
    assert!(mac.moves.len() >= 5 && mac.cut_length_mm > 25.0);

    // 3. 4-Axis Rotary Contour around vmc-4th-a
    let m4 = load_machine("vmc-4th-a.toml");
    let rf = RotaryFrame::from_machine(&m4).expect("4-axis rotary frame");
    let scene_json = serde_json::json!({
        "tools": [{
            "number": 2,
            "name": "6mm Ball",
            "gauge_length": 90.0,
            "segments": [
                { "kind": "cutter", "diameter": 6.0, "corner_radius": 3.0, "length": 20.0 },
                { "kind": "shank", "diameter": 6.0, "length": 30.0 },
                { "kind": "holder", "diameter": 26.0, "length": 40.0 }
            ]
        }],
        "bodies": [{
            "name": "bar",
            "role": "part",
            "shape": { "type": "box", "min": [-20.0, -10.0, -10.0], "max": [20.0, 10.0, 10.0] }
        }]
    })
    .to_string();
    let scene = SceneDef::parse(&scene_json).unwrap();
    let kin4 = Kinematics::new(m4.clone(), 90.0).unwrap();
    let world = World::build(&kin4, &scene, None, None).unwrap();
    let parts: Vec<&Mesh> = world
        .table_meshes(Role::Part)
        .into_iter()
        .map(|(_, p)| p)
        .collect();
    let sections = world.head_sections(&kin4, Some(2));
    let rc = rotary_contour(
        &parts,
        &sections,
        &rf,
        m4.wcs_origin,
        &RotaryParams {
            cutter: CutterShape::ball(6.0, 20.0),
            dx: 2.0,
            stepover: 6.0,
            dtheta_deg: 5.0,
            ..Default::default()
        },
    );
    assert!(rc.moves.len() > 20 && rc.cut_length_mm > 50.0);
}
