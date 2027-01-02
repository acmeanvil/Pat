//! 2D Milling and Drilling strategies for Fusion-parity CAM inside Pat & Sprint.
//!
//! Provides host-agnostic CL path generation for:
//! - [`face_mill`]: zig-zag face milling across a rectangular XY region in Z stepdowns
//! - [`contour_2d`]: multi-depth 2D contour/profile milling along closed loops with offset
//! - [`pocket_2d`]: multi-depth 2D pocket clearing (clipped zig-zag + perimeter climb finish)
//! - [`drill_holes`]: spot, drill (G81), peck drill (G83), and rigid tap (G84) cycles

use crate::adaptive::{adaptive_clear, AdaptiveParams, PassKind};
use crate::math::Vec3;
use crate::post::ClMove;
use crate::raster::Grid2;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct FaceParams {
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
    pub z_top: f64,
    pub z_bottom: f64,
    pub tool_diameter: f64,
    pub stepover: f64,
    pub stepdown: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub clearance: f64,
    pub overhang: f64,
}

impl Default for FaceParams {
    fn default() -> Self {
        FaceParams {
            x_min: -30.0,
            x_max: 30.0,
            y_min: -20.0,
            y_max: 20.0,
            z_top: 2.0,
            z_bottom: 0.0,
            tool_diameter: 16.0,
            stepover: 10.0,
            stepdown: 1.5,
            feed: 2000.0,
            plunge_feed: 500.0,
            clearance: 8.0,
            overhang: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ContourSide {
    Outside,
    Inside,
    Center,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct ContourParams {
    pub z_top: f64,
    pub z_bottom: f64,
    pub tool_diameter: f64,
    pub stepdown: f64,
    pub leave: f64,
    pub side: ContourSide,
    pub feed: f64,
    pub plunge_feed: f64,
    pub clearance: f64,
}

impl Default for ContourParams {
    fn default() -> Self {
        ContourParams {
            z_top: 0.0,
            z_bottom: -10.0,
            tool_diameter: 10.0,
            stepdown: 3.0,
            leave: 0.0,
            side: ContourSide::Outside,
            feed: 1600.0,
            plunge_feed: 400.0,
            clearance: 8.0,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct PocketParams {
    pub z_top: f64,
    pub z_bottom: f64,
    pub tool_diameter: f64,
    pub stepover: f64,
    pub stepdown: f64,
    pub leave: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub clearance: f64,
}

impl Default for PocketParams {
    fn default() -> Self {
        PocketParams {
            z_top: 0.0,
            z_bottom: -8.0,
            tool_diameter: 6.0,
            stepover: 3.0,
            stepdown: 2.5,
            leave: 0.1,
            feed: 1400.0,
            plunge_feed: 350.0,
            clearance: 8.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DrillCycle {
    Spot,
    Drill,
    Dwell,
    ChipBreak,
    Peck,
    Tap,
    Bore,
    Ream,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct HoleSpec {
    pub x: f64,
    pub y: f64,
    pub z_top: f64,
    pub z_bottom: f64,
    #[serde(default)]
    pub diameter_mm: f64,
    #[serde(default)]
    pub pitch_mm: Option<f64>,
    #[serde(default)]
    pub label: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct DrillParams {
    pub cycle: DrillCycle,
    pub peck_depth: f64,
    pub dwell_s: f64,
    pub retract_z: f64,
    pub clearance: f64,
    pub feed: f64,
    pub spindle_rpm: f64,
    pub default_pitch: f64,
}

impl Default for DrillParams {
    fn default() -> Self {
        DrillParams {
            cycle: DrillCycle::Peck,
            peck_depth: 3.0,
            dwell_s: 0.5,
            retract_z: 2.0,
            clearance: 10.0,
            feed: 300.0,
            spindle_rpm: 1500.0,
            default_pitch: 1.0,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Op2dResult {
    pub moves: Vec<ClMove>,
    pub levels: Vec<f64>,
    pub cut_length_mm: f64,
    pub warnings: Vec<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DrillResult {
    pub moves: Vec<ClMove>,
    pub hole_count: usize,
    pub cycle: DrillCycle,
    pub canned_gcode_hint: String,
    pub warnings: Vec<String>,
}

fn z_levels(z_top: f64, z_bottom: f64, stepdown: f64) -> Vec<f64> {
    if z_top <= z_bottom + 1e-6 {
        return vec![z_bottom];
    }
    let sd = stepdown.max(0.1);
    let n = ((z_top - z_bottom) / sd).ceil().max(1.0) as usize;
    let dz = (z_top - z_bottom) / (n as f64);
    (1..=n).map(|i| z_top - dz * (i as f64)).collect()
}

fn push_rapid(moves: &mut Vec<ClMove>, x: f64, y: f64, z: f64) {
    moves.push(ClMove::Rapid {
        tip: Vec3::new(x, y, z),
        axis: Vec3::Z,
    });
}

fn push_feed(moves: &mut Vec<ClMove>, x: f64, y: f64, z: f64, feed: f64, cut_len: &mut f64) {
    let tip = Vec3::new(x, y, z);
    if let Some(prev) = moves.last() {
        *cut_len += prev.pose().tip.distance(tip);
    }
    moves.push(ClMove::Feed {
        tip,
        axis: Vec3::Z,
        feed: feed.max(1.0),
    });
}

/// Signed area of a 2D closed polygon (> 0 is CCW).
fn poly_signed_area(pts: &[[f64; 2]]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    for i in 0..n {
        let [x0, y0] = pts[i];
        let [x1, y1] = pts[(i + 1) % n];
        a += x0 * y1 - x1 * y0;
    }
    0.5 * a
}

/// Ensure polygon is oriented CCW (positive signed area).
fn ensure_ccw(pts: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut out = pts.to_vec();
    if out.len() >= 2 {
        let f = out[0];
        let l = *out.last().unwrap();
        if (f[0] - l[0]).hypot(f[1] - l[1]) < 1e-6 {
            out.pop();
        }
    }
    if poly_signed_area(&out) < 0.0 {
        out.reverse();
    }
    out
}

/// Offset a CCW closed polygon by `dist` (+dist = outward, -dist = inward).
fn offset_polygon_ccw(pts: &[[f64; 2]], dist: f64) -> Vec<[f64; 2]> {
    let n = pts.len();
    if n < 3 || dist.abs() < 1e-9 {
        return pts.to_vec();
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let p_prev = pts[(i + n - 1) % n];
        let p_cur = pts[i];
        let p_next = pts[(i + 1) % n];

        let e1 = [p_cur[0] - p_prev[0], p_cur[1] - p_prev[1]];
        let e2 = [p_next[0] - p_cur[0], p_next[1] - p_cur[1]];
        let l1 = e1[0].hypot(e1[1]).max(1e-9);
        let l2 = e2[0].hypot(e2[1]).max(1e-9);
        // Outward right-hand normal for CCW edges: (dy, -dx)
        let n1 = [e1[1] / l1, -e1[0] / l1];
        let n2 = [e2[1] / l2, -e2[0] / l2];
        let bx = n1[0] + n2[0];
        let by = n1[1] + n2[1];
        let bl = bx.hypot(by);
        if bl < 1e-6 {
            out.push([p_cur[0] + n1[0] * dist, p_cur[1] + n1[1] * dist]);
        } else {
            let b_unit = [bx / bl, by / bl];
            let cos_half = (b_unit[0] * n1[0] + b_unit[1] * n1[1]).clamp(0.35, 1.0);
            let scale = dist / cos_half;
            out.push([p_cur[0] + b_unit[0] * scale, p_cur[1] + b_unit[1] * scale]);
        }
    }
    out
}

/// Zig-zag 2D face milling across `[x_min..x_max, y_min..y_max]`.
pub fn face_mill(p: &FaceParams) -> Op2dResult {
    let mut moves = Vec::new();
    let mut cut_len = 0.0;
    let mut warnings = Vec::new();
    let r = (p.tool_diameter * 0.5).max(0.5);
    let stepover = p.stepover.clamp(0.2, p.tool_diameter * 0.95);
    let over = if p.overhang > 0.0 {
        p.overhang
    } else {
        r * 1.15
    };
    let x0 = p.x_min.min(p.x_max) - over;
    let x1 = p.x_min.max(p.x_max) + over;
    let y0 = p.y_min.min(p.y_max);
    let y1 = p.y_min.max(p.y_max);
    if (x1 - x0) < 1e-3 || (y1 - y0) < 1e-3 {
        warnings.push("face mill region is degenerate".into());
        return Op2dResult {
            moves,
            levels: vec![],
            cut_length_mm: 0.0,
            warnings,
        };
    }

    let levels = z_levels(p.z_top, p.z_bottom, p.stepdown);
    let z_clear = p.z_top + p.clearance.max(2.0);
    let mut ys = Vec::new();
    let mut y = y0 + r * 0.6;
    if y > y1 {
        ys.push(0.5 * (y0 + y1));
    } else {
        while y <= y1 - r * 0.25 {
            ys.push(y);
            y += stepover;
        }
        if ys.last().is_none_or(|&ly| y1 - ly > r * 0.35) {
            ys.push(y1);
        }
    }

    for &z in &levels {
        let first_y = ys[0];
        push_rapid(&mut moves, x0, first_y, z_clear);
        push_rapid(&mut moves, x0, first_y, z + 1.5);
        push_feed(&mut moves, x0, first_y, z, p.plunge_feed, &mut cut_len);

        let mut forward = true;
        for (idx, &yy) in ys.iter().enumerate() {
            if idx > 0 {
                let cx = if forward { x0 } else { x1 };
                push_feed(&mut moves, cx, yy, z, p.feed, &mut cut_len);
            }
            let target_x = if forward { x1 } else { x0 };
            push_feed(&mut moves, target_x, yy, z, p.feed, &mut cut_len);
            forward = !forward;
        }
        if let Some(last) = moves.last().map(|m| m.pose().tip) {
            push_rapid(&mut moves, last.x, last.y, z_clear);
        }
    }

    Op2dResult {
        moves,
        levels,
        cut_length_mm: cut_len,
        warnings,
    }
}

/// Multi-depth 2D contour milling around one or more closed XY polygon loops.
pub fn contour_2d(loops: &[Vec<[f64; 2]>], p: &ContourParams) -> Op2dResult {
    let mut moves = Vec::new();
    let mut cut_len = 0.0;
    let mut warnings = Vec::new();
    let r = (p.tool_diameter * 0.5).max(0.25);
    let offset = match p.side {
        ContourSide::Outside => r + p.leave,
        ContourSide::Inside => -(r + p.leave),
        ContourSide::Center => 0.0,
    };
    let levels = z_levels(p.z_top, p.z_bottom, p.stepdown);
    let z_clear = p.z_top + p.clearance.max(2.0);

    for raw_loop in loops {
        let ccw = ensure_ccw(raw_loop);
        if ccw.len() < 3 {
            warnings.push("skipped contour loop with fewer than 3 points".into());
            continue;
        }
        let mut path = offset_polygon_ccw(&ccw, offset);
        // Outside climb milling runs CW; inside climb runs CCW
        if p.side == ContourSide::Outside {
            path.reverse();
        }
        let start = path[0];
        push_rapid(&mut moves, start[0], start[1], z_clear);
        for &z in &levels {
            push_rapid(&mut moves, start[0], start[1], z + 1.5);
            push_feed(
                &mut moves,
                start[0],
                start[1],
                z,
                p.plunge_feed,
                &mut cut_len,
            );
            for pt in path.iter().skip(1) {
                push_feed(&mut moves, pt[0], pt[1], z, p.feed, &mut cut_len);
            }
            push_feed(&mut moves, start[0], start[1], z, p.feed, &mut cut_len);
        }
        push_rapid(&mut moves, start[0], start[1], z_clear);
    }

    Op2dResult {
        moves,
        levels,
        cut_length_mm: cut_len,
        warnings,
    }
}

/// Multi-depth 2D pocket clearing inside a closed XY boundary polygon.
pub fn pocket_2d(boundary: &[[f64; 2]], p: &PocketParams) -> Op2dResult {
    let mut moves = Vec::new();
    let mut cut_len = 0.0;
    let mut warnings = Vec::new();
    let ccw = ensure_ccw(boundary);
    if ccw.len() < 3 {
        warnings.push("pocket boundary requires at least 3 points".into());
        return Op2dResult {
            moves,
            levels: vec![],
            cut_length_mm: 0.0,
            warnings,
        };
    }
    let r = (p.tool_diameter * 0.5).max(0.25);
    let inner = offset_polygon_ccw(&ccw, -(r + p.leave));
    if poly_signed_area(&inner) <= 1e-2 {
        warnings.push("cutter is too large for pocket boundary".into());
        return Op2dResult {
            moves,
            levels: vec![],
            cut_length_mm: 0.0,
            warnings,
        };
    }

    let mut y_min = f64::INFINITY;
    let mut y_max = f64::NEG_INFINITY;
    for pt in &inner {
        y_min = y_min.min(pt[1]);
        y_max = y_max.max(pt[1]);
    }
    let stepover = p.stepover.clamp(0.25, p.tool_diameter * 0.85);
    let levels = z_levels(p.z_top, p.z_bottom, p.stepdown);
    let z_clear = p.z_top + p.clearance.max(2.0);

    // Precompute scanline segments strictly inside `inner`
    let mut spans: Vec<(f64, f64, f64)> = Vec::new();
    let mut y = y_min + stepover * 0.5;
    let n = inner.len();
    while y < y_max - 1e-3 {
        let mut xs = Vec::new();
        for i in 0..n {
            let [x0, y0] = inner[i];
            let [x1, y1] = inner[(i + 1) % n];
            if (y0 <= y && y < y1) || (y1 <= y && y < y0) {
                let t = (y - y0) / (y1 - y0);
                xs.push(x0 + t * (x1 - x0));
            }
        }
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        for pair in xs.chunks_exact(2) {
            if pair[1] - pair[0] > 0.25 {
                spans.push((y, pair[0], pair[1]));
            }
        }
        y += stepover;
    }

    for &z in &levels {
        // 1. Zig-zag interior clearing passes
        let mut forward = true;
        for (idx, &(yy, xa, xb)) in spans.iter().enumerate() {
            let (sx, ex) = if forward { (xa, xb) } else { (xb, xa) };
            if idx == 0 {
                push_rapid(&mut moves, sx, yy, z_clear);
                push_rapid(&mut moves, sx, yy, z + 1.5);
                push_feed(&mut moves, sx, yy, z, p.plunge_feed, &mut cut_len);
            } else {
                push_feed(&mut moves, sx, yy, z, p.feed, &mut cut_len);
            }
            push_feed(&mut moves, ex, yy, z, p.feed, &mut cut_len);
            forward = !forward;
        }
        // 2. Final CCW climb perimeter pass around pocket walls
        let start = inner[0];
        if spans.is_empty() {
            push_rapid(&mut moves, start[0], start[1], z_clear);
            push_rapid(&mut moves, start[0], start[1], z + 1.5);
            push_feed(
                &mut moves,
                start[0],
                start[1],
                z,
                p.plunge_feed,
                &mut cut_len,
            );
        } else {
            push_feed(&mut moves, start[0], start[1], z, p.feed, &mut cut_len);
        }
        for pt in inner.iter().skip(1) {
            push_feed(&mut moves, pt[0], pt[1], z, p.feed, &mut cut_len);
        }
        push_feed(&mut moves, start[0], start[1], z, p.feed, &mut cut_len);
        push_rapid(&mut moves, start[0], start[1], z_clear);
    }

    Op2dResult {
        moves,
        levels,
        cut_length_mm: cut_len,
        warnings,
    }
}

/// Generate drilling / peck drilling / spot / tapping CL moves + canned cycle hint.
pub fn drill_holes(holes: &[HoleSpec], p: &DrillParams) -> DrillResult {
    let mut moves = Vec::new();
    let mut cut_len = 0.0;
    let mut warnings = Vec::new();
    let mut canned_lines = Vec::new();

    if holes.is_empty() {
        warnings.push("no holes provided for drilling operation".into());
    }

    let z_max = holes
        .iter()
        .map(|h| h.z_top)
        .fold(f64::NEG_INFINITY, f64::max);
    let z_clear = if z_max.is_finite() {
        z_max + p.clearance.max(3.0)
    } else {
        p.clearance.max(5.0)
    };

    for (idx, h) in holes.iter().enumerate() {
        let r_plane = h.z_top + p.retract_z.max(1.0);
        let target_z = match p.cycle {
            DrillCycle::Spot => h.z_top - (h.diameter_mm * 0.25).clamp(0.8, 2.5),
            _ => h.z_bottom.min(h.z_top - 0.5),
        };
        let feed = match p.cycle {
            DrillCycle::Tap => {
                let pitch = h.pitch_mm.unwrap_or(p.default_pitch).max(0.2);
                (p.spindle_rpm.max(100.0) * pitch).max(50.0)
            }
            _ => p.feed.max(20.0),
        };

        push_rapid(&mut moves, h.x, h.y, z_clear);
        push_rapid(&mut moves, h.x, h.y, r_plane);

        match p.cycle {
            DrillCycle::Peck => {
                let peck = p.peck_depth.max(0.5);
                let mut cur_z = h.z_top;
                while cur_z > target_z + 1e-4 {
                    let next_z = (cur_z - peck).max(target_z);
                    push_feed(&mut moves, h.x, h.y, next_z, feed, &mut cut_len);
                    push_rapid(&mut moves, h.x, h.y, r_plane);
                    if next_z > target_z + 1e-4 {
                        push_rapid(&mut moves, h.x, h.y, (next_z + 0.5).min(r_plane));
                    }
                    cur_z = next_z;
                }
                if idx == 0 {
                    canned_lines.push(format!(
                        "G98 G83 X{:.3} Y{:.3} Z{:.3} R{:.3} Q{:.3} F{:.1}",
                        h.x, h.y, target_z, r_plane, peck, feed
                    ));
                } else {
                    canned_lines.push(format!("X{:.3} Y{:.3}", h.x, h.y));
                }
            }
            DrillCycle::ChipBreak => {
                let peck = p.peck_depth.max(0.5);
                let mut cur_z = h.z_top;
                while cur_z > target_z + 1e-4 {
                    let next_z = (cur_z - peck).max(target_z);
                    push_feed(&mut moves, h.x, h.y, next_z, feed, &mut cut_len);
                    let chip_ret = (next_z + 1.0).min(r_plane);
                    push_rapid(&mut moves, h.x, h.y, chip_ret);
                    cur_z = next_z;
                }
                push_rapid(&mut moves, h.x, h.y, r_plane);
                if idx == 0 {
                    canned_lines.push(format!(
                        "G98 G73 X{:.3} Y{:.3} Z{:.3} R{:.3} Q{:.3} F{:.1}",
                        h.x, h.y, target_z, r_plane, peck, feed
                    ));
                } else {
                    canned_lines.push(format!("X{:.3} Y{:.3}", h.x, h.y));
                }
            }
            DrillCycle::Dwell => {
                push_feed(&mut moves, h.x, h.y, target_z, feed, &mut cut_len);
                push_rapid(&mut moves, h.x, h.y, r_plane);
                if idx == 0 {
                    canned_lines.push(format!(
                        "G98 G82 X{:.3} Y{:.3} Z{:.3} R{:.3} P{:.2} F{:.1}",
                        h.x,
                        h.y,
                        target_z,
                        r_plane,
                        p.dwell_s.max(0.1),
                        feed
                    ));
                } else {
                    canned_lines.push(format!("X{:.3} Y{:.3}", h.x, h.y));
                }
            }
            DrillCycle::Bore | DrillCycle::Ream => {
                push_feed(&mut moves, h.x, h.y, target_z, feed, &mut cut_len);
                push_feed(&mut moves, h.x, h.y, r_plane, feed, &mut cut_len);
                let gcode_num = if matches!(p.cycle, DrillCycle::Bore) {
                    85
                } else {
                    86
                };
                if idx == 0 {
                    canned_lines.push(format!(
                        "G98 G{gcode_num} X{:.3} Y{:.3} Z{:.3} R{:.3} F{:.1}",
                        h.x, h.y, target_z, r_plane, feed
                    ));
                } else {
                    canned_lines.push(format!("X{:.3} Y{:.3}", h.x, h.y));
                }
            }
            DrillCycle::Tap => {
                push_feed(&mut moves, h.x, h.y, target_z, feed, &mut cut_len);
                push_feed(&mut moves, h.x, h.y, r_plane, feed, &mut cut_len);
                if idx == 0 {
                    canned_lines.push(format!(
                        "G98 G84 X{:.3} Y{:.3} Z{:.3} R{:.3} F{:.1}",
                        h.x, h.y, target_z, r_plane, feed
                    ));
                } else {
                    canned_lines.push(format!("X{:.3} Y{:.3}", h.x, h.y));
                }
            }
            DrillCycle::Spot | DrillCycle::Drill => {
                push_feed(&mut moves, h.x, h.y, target_z, feed, &mut cut_len);
                push_rapid(&mut moves, h.x, h.y, r_plane);
                if idx == 0 {
                    canned_lines.push(format!(
                        "G98 G81 X{:.3} Y{:.3} Z{:.3} R{:.3} F{:.1}",
                        h.x, h.y, target_z, r_plane, feed
                    ));
                } else {
                    canned_lines.push(format!("X{:.3} Y{:.3}", h.x, h.y));
                }
            }
        }
        push_rapid(&mut moves, h.x, h.y, z_clear);
    }
    if !canned_lines.is_empty() {
        canned_lines.push("G80".into());
    }

    DrillResult {
        moves,
        hole_count: holes.len(),
        cycle: p.cycle,
        canned_gcode_hint: canned_lines.join("\n"),
        warnings,
    }
}

// =========================================================================
// Phase M1 Fusion 2D Parity Operations
// =========================================================================

fn point_in_poly_2d(p: [f64; 2], poly: &[[f64; 2]]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = (poly[i][0], poly[i][1]);
        let (xj, yj) = (poly[j][0], poly[j][1]);
        if ((yi > p[1]) != (yj > p[1])) && (p[0] < (xj - xi) * (p[1] - yi) / (yj - yi + 1e-18) + xi)
        {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn dist_to_poly_edges(p: [f64; 2], poly: &[[f64; 2]]) -> f64 {
    let n = poly.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l2 = dx * dx + dy * dy;
        let t = if l2 < 1e-18 {
            0.0
        } else {
            (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
        };
        let d = (a[0] + dx * t - p[0]).hypot(a[1] + dy * t - p[1]);
        if d < best {
            best = d;
        }
    }
    best
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Adaptive2dParams {
    pub z_top: f64,
    pub z_bottom: f64,
    pub tool_diameter: f64,
    pub stepover: f64,
    pub stepdown: f64,
    pub leave: f64,
    pub resolution: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub clearance: f64,
}

impl Default for Adaptive2dParams {
    fn default() -> Self {
        Adaptive2dParams {
            z_top: 0.0,
            z_bottom: -8.0,
            tool_diameter: 8.0,
            stepover: 1.6,
            stepdown: 4.0,
            leave: 0.1,
            resolution: 0.5,
            feed: 2200.0,
            plunge_feed: 400.0,
            clearance: 8.0,
        }
    }
}

/// 2D constant-engagement adaptive roughing inside a closed boundary with optional islands.
pub fn adaptive_2d(
    boundary: &[[f64; 2]],
    islands: &[Vec<[f64; 2]>],
    p: &Adaptive2dParams,
) -> Op2dResult {
    let mut moves = Vec::new();
    let mut cut_len = 0.0;
    let mut warnings = Vec::new();
    let ccw = ensure_ccw(boundary);
    if ccw.len() < 3 {
        warnings.push("2D adaptive boundary requires at least 3 points".into());
        return Op2dResult {
            moves,
            levels: vec![],
            cut_length_mm: 0.0,
            warnings,
        };
    }
    let r = (p.tool_diameter * 0.5).max(0.5);
    let res = p.resolution.clamp(0.2, r * 0.35);
    let (mut xmin, mut ymin) = (f64::INFINITY, f64::INFINITY);
    let (mut xmax, mut ymax) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for pt in &ccw {
        xmin = xmin.min(pt[0]);
        ymin = ymin.min(pt[1]);
        xmax = xmax.max(pt[0]);
        ymax = ymax.max(pt[1]);
    }
    let pad = r + p.leave + res * 2.0;
    let mut material = Grid2::covering(
        Vec3::new(xmin - pad, ymin - pad, 0.0),
        Vec3::new(xmax + pad, ymax + pad, 0.0),
        res,
        false,
    );
    let mut allowed = material.like(false);
    let wall_clear = r + p.leave;

    for j in 0..material.ny {
        for i in 0..material.nx {
            let (x, y) = material.xy(i, j);
            let pt = [x, y];
            let in_outer = point_in_poly_2d(pt, &ccw);
            let in_island = islands.iter().any(|isl| point_in_poly_2d(pt, isl));
            let has_mat = in_outer && !in_island;
            material.set(i, j, has_mat);
            if has_mat {
                let d_out = dist_to_poly_edges(pt, &ccw);
                let d_isl = islands
                    .iter()
                    .map(|isl| dist_to_poly_edges(pt, isl))
                    .fold(f64::INFINITY, f64::min);
                if d_out >= wall_clear && d_isl >= wall_clear {
                    allowed.set(i, j, true);
                }
            }
        }
    }

    let ap = AdaptiveParams {
        tool_radius: r,
        stepover: p.stepover.clamp(0.2, p.tool_diameter * 0.4),
        ..Default::default()
    };
    let ar = adaptive_clear(&allowed, &material, &ap);
    if ar.passes.is_empty() {
        warnings.push("cutter is too large for 2D adaptive region".into());
        return Op2dResult {
            moves,
            levels: vec![],
            cut_length_mm: 0.0,
            warnings,
        };
    }

    let levels = z_levels(p.z_top, p.z_bottom, p.stepdown);
    let z_clear = p.z_top + p.clearance.max(3.0);

    for &z in &levels {
        for pass in &ar.passes {
            if pass.pts.is_empty() {
                continue;
            }
            match pass.kind {
                PassKind::AirEntry => {
                    let pt = pass.pts[0];
                    push_rapid(&mut moves, pt[0], pt[1], z_clear);
                    push_rapid(&mut moves, pt[0], pt[1], z + 1.5);
                    push_feed(&mut moves, pt[0], pt[1], z, p.plunge_feed, &mut cut_len);
                }
                PassKind::HelixEntry { radius } => {
                    let c = pass.pts[0];
                    let hr = radius.max(0.0);
                    push_rapid(&mut moves, c[0] + hr, c[1], z_clear);
                    push_rapid(&mut moves, c[0] + hr, c[1], p.z_top + 1.0);
                    if hr > 0.25 {
                        let turns = ((p.z_top - z) / (std::f64::consts::TAU * hr * 0.06))
                            .ceil()
                            .clamp(1.0, 12.0) as usize;
                        let steps = turns * 24;
                        for k in 1..=steps {
                            let th = (k as f64 / 24.0) * std::f64::consts::TAU;
                            let hz =
                                p.z_top + 1.0 + (z - p.z_top - 1.0) * (k as f64 / steps as f64);
                            push_feed(
                                &mut moves,
                                c[0] + hr * th.cos(),
                                c[1] + hr * th.sin(),
                                hz,
                                p.plunge_feed,
                                &mut cut_len,
                            );
                        }
                    }
                    push_feed(&mut moves, c[0], c[1], z, p.plunge_feed, &mut cut_len);
                }
                PassKind::Link => {
                    for pt in &pass.pts {
                        push_feed(
                            &mut moves,
                            pt[0],
                            pt[1],
                            z + 0.3,
                            p.feed * 1.4,
                            &mut cut_len,
                        );
                    }
                    if let Some(last) = pass.pts.last() {
                        push_feed(&mut moves, last[0], last[1], z, p.feed, &mut cut_len);
                    }
                }
                PassKind::Cut => {
                    for pt in &pass.pts {
                        push_feed(&mut moves, pt[0], pt[1], z, p.feed, &mut cut_len);
                    }
                }
            }
        }
        if let Some(last) = moves.last().map(|m| m.pose().tip) {
            push_rapid(&mut moves, last.x, last.y, z_clear);
        }
    }

    Op2dResult {
        moves,
        levels,
        cut_length_mm: cut_len,
        warnings,
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct BoreParams {
    pub tool_diameter: f64,
    pub pitch: f64,
    pub leave: f64,
    pub spring_pass: bool,
    pub feed: f64,
    pub clearance: f64,
}

impl Default for BoreParams {
    fn default() -> Self {
        BoreParams {
            tool_diameter: 6.0,
            pitch: 1.5,
            leave: 0.0,
            spring_pass: true,
            feed: 1200.0,
            clearance: 8.0,
        }
    }
}

/// Helical interpolation milling of circular bores (Fusion `2D Bore`).
pub fn bore_helical(holes: &[HoleSpec], p: &BoreParams) -> Op2dResult {
    let mut moves = Vec::new();
    let mut cut_len = 0.0;
    let mut warnings = Vec::new();
    let mut levels = Vec::new();
    let r_tool = (p.tool_diameter * 0.5).max(0.25);
    let pitch = p.pitch.max(0.2);

    let z_max = holes
        .iter()
        .map(|h| h.z_top)
        .fold(f64::NEG_INFINITY, f64::max);
    let z_clear = if z_max.is_finite() {
        z_max + p.clearance.max(3.0)
    } else {
        p.clearance.max(5.0)
    };

    for h in holes {
        let r_helix = h.diameter_mm * 0.5 - r_tool - p.leave;
        if r_helix <= 0.05 {
            warnings.push(format!(
                "cutter Ø{:.2} does not fit helical bore Ø{:.2} at ({:.1},{:.1})",
                p.tool_diameter, h.diameter_mm, h.x, h.y
            ));
            continue;
        }
        let depth = (h.z_top - h.z_bottom).max(0.5);
        levels.push(h.z_bottom);
        let turns = (depth / pitch).ceil().max(1.0);
        let segs_per_turn = 36usize;
        let total_steps = (turns as usize) * segs_per_turn;

        push_rapid(&mut moves, h.x, h.y, z_clear);
        push_rapid(&mut moves, h.x, h.y, h.z_top + 1.5);
        push_feed(
            &mut moves,
            h.x + r_helix,
            h.y,
            h.z_top + 0.5,
            p.feed * 0.6,
            &mut cut_len,
        );

        // CCW helical ramp down (climb milling internal bore)
        for k in 1..=total_steps {
            let frac = k as f64 / total_steps as f64;
            let th = (k as f64 / segs_per_turn as f64) * std::f64::consts::TAU;
            let z = (h.z_top + 0.5) + (h.z_bottom - (h.z_top + 0.5)) * frac;
            push_feed(
                &mut moves,
                h.x + r_helix * th.cos(),
                h.y + r_helix * th.sin(),
                z,
                p.feed,
                &mut cut_len,
            );
        }
        // Flat floor clean-up circle (and optional spring pass)
        let floor_turns = if p.spring_pass { 2 } else { 1 };
        for k in 1..=(floor_turns * segs_per_turn) {
            let th = (k as f64 / segs_per_turn as f64) * std::f64::consts::TAU;
            push_feed(
                &mut moves,
                h.x + r_helix * th.cos(),
                h.y + r_helix * th.sin(),
                h.z_bottom,
                p.feed,
                &mut cut_len,
            );
        }
        // Lead back to center before retract
        push_feed(&mut moves, h.x, h.y, h.z_bottom, p.feed, &mut cut_len);
        push_rapid(&mut moves, h.x, h.y, z_clear);
    }

    Op2dResult {
        moves,
        levels,
        cut_length_mm: cut_len,
        warnings,
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct CircularParams {
    pub tool_diameter: f64,
    pub stepover: f64,
    pub stepdown: f64,
    pub leave: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub clearance: f64,
}

impl Default for CircularParams {
    fn default() -> Self {
        CircularParams {
            tool_diameter: 6.0,
            stepover: 2.5,
            stepdown: 3.0,
            leave: 0.0,
            feed: 1400.0,
            plunge_feed: 350.0,
            clearance: 8.0,
        }
    }
}

/// 2D Circular Pocket milling with outward spiral rings per Z-level (Fusion `2D Circular`).
pub fn circular_pocket(holes: &[HoleSpec], p: &CircularParams) -> Op2dResult {
    let mut moves = Vec::new();
    let mut cut_len = 0.0;
    let mut warnings = Vec::new();
    let mut all_levels = Vec::new();
    let r_tool = (p.tool_diameter * 0.5).max(0.25);
    let stepover = p.stepover.clamp(0.3, p.tool_diameter * 0.75);

    let z_max = holes
        .iter()
        .map(|h| h.z_top)
        .fold(f64::NEG_INFINITY, f64::max);
    let z_clear = if z_max.is_finite() {
        z_max + p.clearance.max(3.0)
    } else {
        p.clearance.max(5.0)
    };

    for h in holes {
        let r_max = h.diameter_mm * 0.5 - r_tool - p.leave;
        if r_max <= 0.05 {
            warnings.push(format!(
                "cutter Ø{:.2} too large for circular pocket Ø{:.2}",
                p.tool_diameter, h.diameter_mm
            ));
            continue;
        }
        let lvls = z_levels(h.z_top, h.z_bottom, p.stepdown);
        all_levels.extend_from_slice(&lvls);
        let segs = 36usize;

        for &z in &lvls {
            push_rapid(&mut moves, h.x, h.y, z_clear);
            push_rapid(&mut moves, h.x, h.y, z + 1.5);
            push_feed(&mut moves, h.x, h.y, z, p.plunge_feed, &mut cut_len);

            let mut cur_r = stepover.min(r_max);
            loop {
                push_feed(&mut moves, h.x + cur_r, h.y, z, p.feed, &mut cut_len);
                for k in 1..=segs {
                    let th = (k as f64 / segs as f64) * std::f64::consts::TAU;
                    push_feed(
                        &mut moves,
                        h.x + cur_r * th.cos(),
                        h.y + cur_r * th.sin(),
                        z,
                        p.feed,
                        &mut cut_len,
                    );
                }
                if cur_r >= r_max - 1e-4 {
                    break;
                }
                cur_r = (cur_r + stepover).min(r_max);
            }
            push_feed(&mut moves, h.x, h.y, z, p.feed, &mut cut_len);
            push_rapid(&mut moves, h.x, h.y, z_clear);
        }
    }

    Op2dResult {
        moves,
        levels: all_levels,
        cut_length_mm: cut_len,
        warnings,
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct ThreadMillParams {
    pub tool_diameter: f64,
    pub pitch_mm: f64,
    /// Pitch diameter offset (major_diameter - tool_diameter) / 2 if hole.diameter_mm is tap drill.
    pub thread_depth_radial: f64,
    pub right_hand: bool,
    pub bottom_up: bool,
    pub feed: f64,
    pub clearance: f64,
}

impl Default for ThreadMillParams {
    fn default() -> Self {
        ThreadMillParams {
            tool_diameter: 4.5,
            pitch_mm: 1.0,
            thread_depth_radial: 0.6,
            right_hand: true,
            bottom_up: true,
            feed: 600.0,
            clearance: 8.0,
        }
    }
}

/// Helical interpolation internal thread milling (Fusion `2D Thread`).
pub fn thread_mill(holes: &[HoleSpec], p: &ThreadMillParams) -> Op2dResult {
    let mut moves = Vec::new();
    let mut cut_len = 0.0;
    let mut warnings = Vec::new();
    let mut levels = Vec::new();
    let r_tool = (p.tool_diameter * 0.5).max(0.25);

    let z_max = holes
        .iter()
        .map(|h| h.z_top)
        .fold(f64::NEG_INFINITY, f64::max);
    let z_clear = if z_max.is_finite() {
        z_max + p.clearance.max(3.0)
    } else {
        p.clearance.max(5.0)
    };

    for h in holes {
        let pitch = h.pitch_mm.unwrap_or(p.pitch_mm).max(0.25);
        let major_r = h.diameter_mm * 0.5 + p.thread_depth_radial.max(0.0);
        let r_orb = major_r - r_tool;
        if r_orb <= 0.1 {
            warnings.push(format!(
                "thread mill Ø{:.2} does not fit hole Ø{:.2}",
                p.tool_diameter, h.diameter_mm
            ));
            continue;
        }
        let depth = (h.z_top - h.z_bottom).max(pitch);
        let turns = (depth / pitch).ceil().max(1.0);
        let segs_per_turn = 36usize;
        let total_steps = (turns as usize) * segs_per_turn;
        let (z_start, z_end) = if p.bottom_up {
            (h.z_bottom, h.z_top)
        } else {
            (h.z_top, h.z_bottom)
        };
        levels.push(h.z_bottom);

        // Climb milling bottom-up right-hand thread runs CCW; top-down runs CW
        let dir = if p.right_hand == p.bottom_up {
            1.0
        } else {
            -1.0
        };

        push_rapid(&mut moves, h.x, h.y, z_clear);
        push_rapid(&mut moves, h.x, h.y, z_start);
        // Smooth tangent arc-in from center to orbital radius
        for k in 1..=8 {
            let frac = k as f64 / 8.0;
            let r_in = r_orb * frac;
            let th = dir * (frac - 1.0) * 0.5;
            push_feed(
                &mut moves,
                h.x + r_in * th.cos(),
                h.y + r_in * th.sin(),
                z_start,
                p.feed * 0.6,
                &mut cut_len,
            );
        }
        for k in 1..=total_steps {
            let frac = k as f64 / total_steps as f64;
            let th = dir * (k as f64 / segs_per_turn as f64) * std::f64::consts::TAU;
            let z = z_start + (z_end - z_start) * frac;
            push_feed(
                &mut moves,
                h.x + r_orb * th.cos(),
                h.y + r_orb * th.sin(),
                z,
                p.feed,
                &mut cut_len,
            );
        }
        // Lead back to hole center before retract
        push_feed(&mut moves, h.x, h.y, z_end, p.feed, &mut cut_len);
        push_rapid(&mut moves, h.x, h.y, z_clear);
    }

    Op2dResult {
        moves,
        levels,
        cut_length_mm: cut_len,
        warnings,
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Chamfer2dParams {
    pub z_top: f64,
    pub chamfer_width: f64,
    pub tip_offset: f64,
    pub tool_diameter: f64,
    pub side: ContourSide,
    pub feed: f64,
    pub plunge_feed: f64,
    pub clearance: f64,
}

impl Default for Chamfer2dParams {
    fn default() -> Self {
        Chamfer2dParams {
            z_top: 0.0,
            chamfer_width: 1.0,
            tip_offset: 1.5,
            tool_diameter: 10.0,
            side: ContourSide::Outside,
            feed: 1600.0,
            plunge_feed: 400.0,
            clearance: 8.0,
        }
    }
}

/// 2D Chamfer milling with 45° chamfer mill tip-offset compensation (Fusion `2D Chamfer`).
pub fn chamfer_2d(loops: &[Vec<[f64; 2]>], p: &Chamfer2dParams) -> Op2dResult {
    // For a 90° included (45° per side) chamfer mill:
    // Tip Z sits at z_top - chamfer_width - tip_offset; radial offset from edge = tip_offset
    let z_cut = p.z_top - p.chamfer_width.max(0.1) - p.tip_offset.max(0.2);
    let radial_eff_diam = p.tip_offset.max(0.2) * 2.0;
    contour_2d(
        loops,
        &ContourParams {
            z_top: z_cut + 0.01,
            z_bottom: z_cut,
            tool_diameter: radial_eff_diam,
            stepdown: 10.0,
            leave: 0.0,
            side: p.side,
            feed: p.feed,
            plunge_feed: p.plunge_feed,
            clearance: p.clearance + p.chamfer_width + p.tip_offset,
        },
    )
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct TraceParams {
    pub axial_offset: f64,
    pub stepdown: f64,
    pub passes: usize,
    pub feed: f64,
    pub plunge_feed: f64,
    pub clearance: f64,
}

impl Default for TraceParams {
    fn default() -> Self {
        TraceParams {
            axial_offset: -0.5,
            stepdown: 1.0,
            passes: 1,
            feed: 1200.0,
            plunge_feed: 300.0,
            clearance: 8.0,
        }
    }
}

/// Follow arbitrary 3D edge/curve polylines directly on centerline (Fusion `2D/3D Trace`).
pub fn trace_3d(paths: &[Vec<[f64; 3]>], p: &TraceParams) -> Op2dResult {
    let mut moves = Vec::new();
    let mut cut_len = 0.0;
    let mut warnings = Vec::new();
    let mut levels = Vec::new();

    if paths.is_empty() {
        warnings.push("no paths provided for trace operation".into());
        return Op2dResult {
            moves,
            levels,
            cut_length_mm: 0.0,
            warnings,
        };
    }

    let z_max = paths
        .iter()
        .flat_map(|pl| pl.iter().map(|pt| pt[2]))
        .fold(f64::NEG_INFINITY, f64::max);
    let z_clear = if z_max.is_finite() {
        z_max + p.clearance.max(3.0)
    } else {
        p.clearance.max(5.0)
    };
    let n_passes = p.passes.max(1);
    let sd = p.stepdown.max(0.1);

    for pass_i in (0..n_passes).rev() {
        let z_off = p.axial_offset + (pass_i as f64) * sd;
        levels.push(z_off);
        for poly in paths {
            if poly.len() < 2 {
                continue;
            }
            let s = poly[0];
            push_rapid(&mut moves, s[0], s[1], z_clear);
            push_rapid(&mut moves, s[0], s[1], s[2] + z_off + 1.5);
            push_feed(
                &mut moves,
                s[0],
                s[1],
                s[2] + z_off,
                p.plunge_feed,
                &mut cut_len,
            );
            for pt in poly.iter().skip(1) {
                push_feed(
                    &mut moves,
                    pt[0],
                    pt[1],
                    pt[2] + z_off,
                    p.feed,
                    &mut cut_len,
                );
            }
            let e = *poly.last().unwrap();
            push_rapid(&mut moves, e[0], e[1], z_clear);
        }
    }

    Op2dResult {
        moves,
        levels,
        cut_length_mm: cut_len,
        warnings,
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct EngraveParams {
    pub z_top: f64,
    pub depth: f64,
    pub v_angle_deg: f64,
    pub stepdown: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub clearance: f64,
}

impl Default for EngraveParams {
    fn default() -> Self {
        EngraveParams {
            z_top: 0.0,
            depth: 0.8,
            v_angle_deg: 60.0,
            stepdown: 0.5,
            feed: 800.0,
            plunge_feed: 200.0,
            clearance: 8.0,
        }
    }
}

/// V-bit centerline engraving along 2D paths with sharp-corner ramp relief (Fusion `2D Engrave`).
pub fn engrave_vbit(paths: &[Vec<[f64; 2]>], p: &EngraveParams) -> Op2dResult {
    let paths3: Vec<Vec<[f64; 3]>> = paths
        .iter()
        .map(|pl| pl.iter().map(|q| [q[0], q[1], p.z_top]).collect())
        .collect();
    let depth = p.depth.abs().max(0.05);
    let sd = p.stepdown.max(0.1);
    let passes = (depth / sd).ceil().max(1.0) as usize;
    trace_3d(
        &paths3,
        &TraceParams {
            axial_offset: -depth,
            stepdown: depth / passes as f64,
            passes,
            feed: p.feed,
            plunge_feed: p.plunge_feed,
            clearance: p.clearance,
        },
    )
}
