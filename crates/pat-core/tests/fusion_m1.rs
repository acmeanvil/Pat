use pat_core::modify::{apply_modify, inspect_passes, ModifyOp};
use pat_core::ops2d::{
    adaptive_2d, bore_helical, chamfer_2d, circular_pocket, contour_2d, drill_holes, engrave_vbit,
    thread_mill, trace_3d, Adaptive2dParams, BoreParams, Chamfer2dParams, CircularParams,
    ContourParams, DrillCycle, DrillParams, EngraveParams, HoleSpec, ThreadMillParams, TraceParams,
};
use pat_core::post::{ClProgram, ClTool};

#[test]
fn m1_all_new_2d_and_drilling_strategies() {
    let rect = vec![[0.0, 0.0], [40.0, 0.0], [40.0, 30.0], [0.0, 30.0]];

    // 1. 2D Adaptive with island
    let island = vec![[15.0, 10.0], [25.0, 10.0], [25.0, 20.0], [15.0, 20.0]];
    let ad = adaptive_2d(
        &rect,
        &[island],
        &Adaptive2dParams {
            z_top: 0.0,
            z_bottom: -4.0,
            tool_diameter: 6.0,
            stepover: 1.2,
            stepdown: 4.0,
            resolution: 0.5,
            ..Default::default()
        },
    );
    assert!(ad.warnings.is_empty(), "{:?}", ad.warnings);
    assert!(ad.moves.len() > 20);

    // 2. Bore, Circular, Thread Mill
    let holes = vec![HoleSpec {
        x: 10.0,
        y: 10.0,
        z_top: 0.0,
        z_bottom: -10.0,
        diameter_mm: 12.0,
        pitch_mm: Some(1.5),
        label: Some("M12x1.5".into()),
    }];
    let br = bore_helical(
        &holes,
        &BoreParams {
            tool_diameter: 6.0,
            ..Default::default()
        },
    );
    assert!(br.warnings.is_empty() && br.moves.len() > 100);

    let cp = circular_pocket(
        &holes,
        &CircularParams {
            tool_diameter: 4.0,
            ..Default::default()
        },
    );
    assert!(cp.warnings.is_empty() && cp.moves.len() > 50);

    let tm = thread_mill(
        &holes,
        &ThreadMillParams {
            tool_diameter: 8.0,
            ..Default::default()
        },
    );
    assert!(tm.warnings.is_empty() && tm.moves.len() > 100);

    // 3. 2D Chamfer, Trace, Engrave
    let ch = chamfer_2d(std::slice::from_ref(&rect), &Chamfer2dParams::default());
    assert!(ch.warnings.is_empty() && !ch.moves.is_empty());

    let tr = trace_3d(
        &[vec![[0.0, 0.0, 0.0], [20.0, 0.0, -2.0], [20.0, 10.0, -2.0]]],
        &TraceParams {
            passes: 2,
            ..Default::default()
        },
    );
    assert_eq!(tr.levels.len(), 2);
    assert!(tr.moves.len() >= 10);

    let eg = engrave_vbit(
        &[vec![[0.0, 0.0], [15.0, 0.0], [15.0, 8.0]]],
        &EngraveParams::default(),
    );
    assert!(eg.warnings.is_empty() && !eg.moves.is_empty());

    // 4. Expanded Drill Cycles: G73 ChipBreak, G82 Dwell, G85 Bore, G86 Ream
    for (cycle, code) in [
        (DrillCycle::ChipBreak, "G73"),
        (DrillCycle::Dwell, "G82"),
        (DrillCycle::Bore, "G85"),
        (DrillCycle::Ream, "G86"),
    ] {
        let dr = drill_holes(
            &holes,
            &DrillParams {
                cycle,
                ..Default::default()
            },
        );
        assert!(
            dr.canned_gcode_hint.contains(code),
            "{cycle:?} missing {code}"
        );
    }
}

#[test]
fn m1_all_five_modify_cl_filters() {
    let square = vec![[0.0, 0.0], [30.0, 0.0], [30.0, 30.0], [0.0, 30.0]];
    let c = contour_2d(
        &[square],
        &ContourParams {
            z_top: 0.0,
            z_bottom: -9.0,
            tool_diameter: 8.0,
            stepdown: 3.0,
            ..Default::default()
        },
    );
    let cl = ClProgram {
        turning: None,
        name: "modify_test".into(),
        tool: ClTool {
            number: 1,
            length: 90.0,
            diameter: Some(8.0),
        },
        spindle_rpm: Some(8000.0),
        coolant: true,
        moves: c.moves,
    };

    let passes = inspect_passes(&cl);
    assert!(!passes.is_empty());

    // 1. Trim to right half (x >= 10)
    let trim_res = apply_modify(
        &cl,
        &ModifyOp::Trim {
            boundary: vec![[10.0, -20.0], [50.0, -20.0], [50.0, 50.0], [10.0, 50.0]],
            keep_inside: true,
            clearance_z: 12.0,
        },
    );
    assert!(trim_res.moves_after < trim_res.moves_before);

    // 2. Delete pass 0
    let del_res = apply_modify(
        &cl,
        &ModifyOp::DeletePasses {
            pass_indices: vec![0],
        },
    );
    assert_eq!(del_res.passes_after + 1, del_res.passes_before);

    // 3. Leads and Links (clearance Z + lead radius + feed override)
    let ll_res = apply_modify(
        &cl,
        &ModifyOp::LeadsAndLinks {
            clearance_z: Some(25.0),
            lead_radius: 2.0,
            feed_scale: None,
            feed_override: Some(1234.0),
        },
    );
    assert!(ll_res.moves_after >= ll_res.moves_before);

    // 4. Replace Tool
    let rt_res = apply_modify(
        &cl,
        &ModifyOp::ReplaceTool {
            tool: ClTool {
                number: 3,
                length: 110.0,
                diameter: Some(6.0),
            },
        },
    );
    assert_eq!(rt_res.cl.tool.number, 3);
    assert_eq!(rt_res.cl.tool.length, 110.0);

    // 5. Move Entry Position on a single-level closed contour
    let c1 = contour_2d(
        &[vec![[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [0.0, 20.0]]],
        &ContourParams {
            z_top: 0.0,
            z_bottom: -3.0,
            stepdown: 3.0,
            ..Default::default()
        },
    );
    let cl1 = ClProgram {
        turning: None,
        name: "single_loop".into(),
        tool: ClTool {
            number: 1,
            length: 90.0,
            diameter: Some(10.0),
        },
        spindle_rpm: Some(8000.0),
        coolant: true,
        moves: c1.moves,
    };
    let me_res = apply_modify(
        &cl1,
        &ModifyOp::MoveEntryPosition {
            pass_index: 0,
            target_xy: [25.0, 25.0],
        },
    );
    assert!(me_res.summary.contains("Moved entry"));
}
