//! 2D Milling and Drilling strategies for Fusion-parity CAM inside Pat & Sprint.
//!
//! Provides host-agnostic CL path generation for:
//! - [`face_mill`]: zig-zag face milling across a rectangular XY region in Z stepdowns
//! - [`contour_2d`]: multi-depth 2D contour/profile milling along closed loops with offset
//! - [`pocket_2d`]: multi-depth 2D pocket clearing (clipped zig-zag + perimeter climb finish)
//! - [`drill_holes`]: spot, drill (G81), peck drill (G83), and rigid tap (G84) cycles

use crate::math::Vec3;
use crate::post::ClMove;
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
#[serde(rename_all = "lowercase")]
pub enum DrillCycle {
    Spot,
    Drill,
    Peck,
    Tap,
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
    let over = if p.overhang > 0.0 { p.overhang } else { r * 1.15 };
    let x0 = p.x_min.min(p.x_max) - over;
    let x1 = p.x_min.max(p.x_max) + over;
    let y0 = p.y_min.min(p.y_max);
    let y1 = p.y_min.max(p.y_max);
    if (x1 - x0) < 1e-3 || (y1 - y0) < 1e-3 {
        warnings.push("face mill region is degenerate".into());
        return Op2dResult { moves, levels: vec![], cut_length_mm: 0.0, warnings };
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
        if ys.last().map_or(true, |&ly| y1 - ly > r * 0.35) {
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
            push_feed(&mut moves, start[0], start[1], z, p.plunge_feed, &mut cut_len);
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
        return Op2dResult { moves, levels: vec![], cut_length_mm: 0.0, warnings };
    }
    let r = (p.tool_diameter * 0.5).max(0.25);
    let inner = offset_polygon_ccw(&ccw, -(r + p.leave));
    if poly_signed_area(&inner) <= 1e-2 {
        warnings.push("cutter is too large for pocket boundary".into());
        return Op2dResult { moves, levels: vec![], cut_length_mm: 0.0, warnings };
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
            push_feed(&mut moves, start[0], start[1], z, p.plunge_feed, &mut cut_len);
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
