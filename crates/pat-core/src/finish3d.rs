//! 3D Surface Finishing, Waterline, Rest Cleanup, Deburr & Multi-Axis Contour (Phase M2).
//!
//! Built directly on Pat's existing [`crate::raster`] drop-cutter height fields,
//! [`crate::collision::World`], and [`crate::access::tilt_to_avoid`] so every strategy stays
//! fast, deterministic, and host-agnostic:
//!
//! - **Drop-Cutter Raster Family:** `Parallel`, `Radial`, `Spiral`, `Flat` (Horizontal), `Project`
//! - **Waterline / Z-Level Family:** `Contour3d`, `Ramp`, `SteepAndShallow`, `OffsetRough3d`
//! - **Rest Cleanup:** `Pencil` & `Corner` (comparing large reference cutter vs. active cutter)
//! - **3/5-Axis Curve Ops:** `deburr_3d` (sharp convex model edges) & `multi_axis_contour`

use crate::access::{tilt_to_avoid, TiltOptions};
use crate::collision::World;
use crate::geom::{Aabb, Mesh};
use crate::kinematics::Kinematics;
use crate::math::{Iso, Vec3};
use crate::post::ClMove;
use crate::raster::{height_field, tool_limit, Grid2};
use crate::stock::CutterShape;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Finish3dMode {
    Parallel,
    Radial,
    Spiral,
    Flat,
    Project,
    Contour3d,
    Ramp,
    SteepShallow,
    OffsetRough,
    Pencil,
    Corner,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Finish3dParams {
    pub cutter: CutterShape,
    pub stepover: f64,
    pub stepdown: f64,
    pub step: f64,
    pub resolution: f64,
    pub leave: f64,
    /// Raster direction angle (degrees, CCW from +X) for Parallel / Steep & Shallow.
    pub angle_deg: f64,
    /// Steep vs. shallow slope threshold (degrees from horizontal).
    pub slope_threshold_deg: f64,
    /// Larger reference cutter diameter (mm) for Pencil / Corner rest detection.
    pub reference_diameter: f64,
    /// Minimum remaining material thickness (mm) for Pencil / Corner cleanup.
    pub rest_threshold: f64,
    /// Axial offset (mm) for Project mode.
    pub axial_offset: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub clearance: f64,
}

impl Default for Finish3dParams {
    fn default() -> Self {
        Finish3dParams {
            cutter: CutterShape::ball(6.0, 20.0),
            stepover: 1.5,
            stepdown: 2.0,
            step: 1.0,
            resolution: 1.0,
            leave: 0.0,
            angle_deg: 0.0,
            slope_threshold_deg: 35.0,
            reference_diameter: 12.0,
            rest_threshold: 0.25,
            axial_offset: 0.0,
            feed: 1800.0,
            plunge_feed: 500.0,
            clearance: 8.0,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Finish3dResult {
    pub mode: Finish3dMode,
    pub moves: Vec<ClMove>,
    pub levels: Vec<f64>,
    pub cut_length_mm: f64,
    pub warnings: Vec<String>,
}

fn push_rapid(moves: &mut Vec<ClMove>, p: Vec3, axis: Vec3) {
    moves.push(ClMove::Rapid { tip: p, axis });
}

fn push_feed(moves: &mut Vec<ClMove>, p: Vec3, axis: Vec3, feed: f64, cut_len: &mut f64) {
    if let Some(prev) = moves.last() {
        *cut_len += prev.pose().tip.distance(p);
    }
    moves.push(ClMove::Feed {
        tip: p,
        axis,
        feed: feed.max(10.0),
    });
}

fn combine_meshes(parts: &[&Mesh]) -> Mesh {
    let mut m = Mesh::default();
    for p in parts {
        m.append(p);
    }
    m
}

/// Bilinear interpolation of a `Grid2<f64>` (returns None if any surrounding cell is -∞).
fn sample_grid(g: &Grid2<f64>, x: f64, y: f64) -> Option<f64> {
    let fx = (x - g.x0) / g.res;
    let fy = (y - g.y0) / g.res;
    if fx < 0.0 || fy < 0.0 {
        return None;
    }
    let i0 = fx.floor() as usize;
    let j0 = fy.floor() as usize;
    if i0 + 1 >= g.nx || j0 + 1 >= g.ny {
        let (ci, cj) = g.cell(x, y)?;
        let v = *g.get(ci, cj);
        return v.is_finite().then_some(v);
    }
    let tx = fx - i0 as f64;
    let ty = fy - j0 as f64;
    let z00 = *g.get(i0, j0);
    let z10 = *g.get(i0 + 1, j0);
    let z01 = *g.get(i0, j0 + 1);
    let z11 = *g.get(i0 + 1, j0 + 1);
    if !(z00.is_finite() && z10.is_finite() && z01.is_finite() && z11.is_finite()) {
        let (ci, cj) = g.cell(x, y)?;
        let v = *g.get(ci, cj);
        return v.is_finite().then_some(v);
    }
    let z0 = z00 + (z10 - z00) * tx;
    let z1 = z01 + (z11 - z01) * tx;
    Some(z0 + (z1 - z0) * ty)
}

/// Local slope angle in degrees at grid cell (i, j) from finite differences.
fn cell_slope_deg(g: &Grid2<f64>, i: usize, j: usize) -> f64 {
    let zc = *g.get(i, j);
    if !zc.is_finite() {
        return 90.0;
    }
    let zl = if i > 0 && g.get(i - 1, j).is_finite() {
        *g.get(i - 1, j)
    } else {
        zc
    };
    let zr = if i + 1 < g.nx && g.get(i + 1, j).is_finite() {
        *g.get(i + 1, j)
    } else {
        zc
    };
    let zd = if j > 0 && g.get(i, j - 1).is_finite() {
        *g.get(i, j - 1)
    } else {
        zc
    };
    let zu = if j + 1 < g.ny && g.get(i, j + 1).is_finite() {
        *g.get(i, j + 1)
    } else {
        zc
    };
    let dx = if i > 0 && i + 1 < g.nx {
        2.0 * g.res
    } else {
        g.res
    };
    let dy = if j > 0 && j + 1 < g.ny {
        2.0 * g.res
    } else {
        g.res
    };
    let gx = (zr - zl) / dx;
    let gy = (zu - zd) / dy;
    gx.hypot(gy).atan().to_degrees()
}

/// Build combined part height-field & drop-cutter `tool_limit` grid in WCS coordinates.
fn build_surface_grids(
    parts: &[&Mesh],
    wcs_origin: Vec3,
    p: &Finish3dParams,
) -> Option<(Grid2<f64>, Grid2<f64>, Aabb)> {
    let merged = combine_meshes(parts);
    if merged.is_empty() {
        return None;
    }
    let wcs_iso = Iso {
        r: crate::math::Mat3::IDENTITY,
        t: wcs_origin,
    };
    let local_bb = merged.transformed(&wcs_iso.inverse()).aabb();
    let res = p.resolution.clamp(0.25, 4.0);
    let pad = p.cutter.radius + p.leave + res;
    let min = Vec3::new(local_bb.min.x - pad, local_bb.min.y - pad, local_bb.min.z);
    let max = Vec3::new(local_bb.max.x + pad, local_bb.max.y + pad, local_bb.max.z);
    let h = height_field(&merged, &wcs_iso, min, max, res);
    let lim = tool_limit(&h, &p.cutter, p.leave, res * 0.5);
    Some((h, lim, local_bb))
}

/// Emit a 3D polyline as a safe rapid approach -> plunge -> feed -> rapid retract.
fn emit_polyline_3d(
    moves: &mut Vec<ClMove>,
    pts: &[Vec3],
    z_clear: f64,
    feed: f64,
    plunge_feed: f64,
    cut_len: &mut f64,
) {
    if pts.len() < 2 {
        return;
    }
    let first = pts[0];
    push_rapid(moves, Vec3::new(first.x, first.y, z_clear), Vec3::Z);
    push_rapid(moves, Vec3::new(first.x, first.y, first.z + 1.5), Vec3::Z);
    push_feed(moves, first, Vec3::Z, plunge_feed, cut_len);
    for &q in pts.iter().skip(1) {
        push_feed(moves, q, Vec3::Z, feed, cut_len);
    }
    let last = *pts.last().unwrap();
    push_rapid(moves, Vec3::new(last.x, last.y, z_clear), Vec3::Z);
}

/// Extract marching-squares iso-contour segments at `level_z` from `lim`, chained into polylines.
fn extract_waterline_loops(lim: &Grid2<f64>, level_z: f64) -> Vec<Vec<[f64; 2]>> {
    let mut segs: Vec<([f64; 2], [f64; 2])> = Vec::new();
    let interp = |p0: [f64; 2], p1: [f64; 2], v0: f64, v1: f64| -> [f64; 2] {
        let dv = v1 - v0;
        let t = if dv.abs() < 1e-12 {
            0.5
        } else {
            ((level_z - v0) / dv).clamp(0.0, 1.0)
        };
        [p0[0] + (p1[0] - p0[0]) * t, p0[1] + (p1[1] - p0[1]) * t]
    };

    for j in 0..lim.ny.saturating_sub(1) {
        for i in 0..lim.nx.saturating_sub(1) {
            let v00 = *lim.get(i, j);
            let v10 = *lim.get(i + 1, j);
            let v11 = *lim.get(i + 1, j + 1);
            let v01 = *lim.get(i, j + 1);
            let f00 = if v00.is_finite() { v00 } else { level_z - 10.0 };
            let f10 = if v10.is_finite() { v10 } else { level_z - 10.0 };
            let f11 = if v11.is_finite() { v11 } else { level_z - 10.0 };
            let f01 = if v01.is_finite() { v01 } else { level_z - 10.0 };
            let mask = ((f00 >= level_z) as u8)
                | (((f10 >= level_z) as u8) << 1)
                | (((f11 >= level_z) as u8) << 2)
                | (((f01 >= level_z) as u8) << 3);
            if mask == 0 || mask == 15 {
                continue;
            }
            let (x0, y0) = lim.xy(i, j);
            let (x1, y1) = lim.xy(i + 1, j + 1);
            let p00 = [x0, y0];
            let p10 = [x1, y0];
            let p11 = [x1, y1];
            let p01 = [x0, y1];
            let e0 = interp(p00, p10, f00, f10);
            let e1 = interp(p10, p11, f10, f11);
            let e2 = interp(p01, p11, f01, f11);
            let e3 = interp(p00, p01, f00, f01);
            match mask {
                1 | 14 => segs.push((e3, e0)),
                2 | 13 => segs.push((e0, e1)),
                3 | 12 => segs.push((e3, e1)),
                4 | 11 => segs.push((e1, e2)),
                5 => {
                    segs.push((e3, e2));
                    segs.push((e0, e1));
                }
                6 | 9 => segs.push((e0, e2)),
                7 | 8 => segs.push((e3, e2)),
                10 => {
                    segs.push((e3, e0));
                    segs.push((e1, e2));
                }
                _ => {}
            }
        }
    }

    // Chain unordered segments into continuous polylines
    let mut used = vec![false; segs.len()];
    let mut loops: Vec<Vec<[f64; 2]>> = Vec::new();
    let tol = lim.res * 0.25 + 1e-3;

    for start_i in 0..segs.len() {
        if used[start_i] {
            continue;
        }
        used[start_i] = true;
        let mut chain = vec![segs[start_i].0, segs[start_i].1];
        loop {
            let tail = *chain.last().unwrap();
            let mut found = None;
            for k in 0..segs.len() {
                if used[k] {
                    continue;
                }
                let (a, b) = segs[k];
                if (a[0] - tail[0]).hypot(a[1] - tail[1]) <= tol {
                    found = Some((k, b));
                    break;
                } else if (b[0] - tail[0]).hypot(b[1] - tail[1]) <= tol {
                    found = Some((k, a));
                    break;
                }
            }
            if let Some((k, nxt)) = found {
                used[k] = true;
                chain.push(nxt);
            } else {
                break;
            }
        }
        if chain.len() >= 3 {
            loops.push(chain);
        }
    }
    loops
}

/// Unified 3D Finishing & Waterline generator (all 11 Phase M2 3D modes).
pub fn finish_3d(
    parts: &[&Mesh],
    wcs_origin: Vec3,
    mode: Finish3dMode,
    p: &Finish3dParams,
    project_paths: Option<&[Vec<[f64; 2]>]>,
) -> Finish3dResult {
    let mut moves = Vec::new();
    let mut levels = Vec::new();
    let mut cut_len = 0.0;
    let mut warnings = Vec::new();

    let Some((h, lim, bb)) = build_surface_grids(parts, wcs_origin, p) else {
        warnings.push("no part geometry provided for 3D finishing".into());
        return Finish3dResult {
            mode,
            moves,
            levels,
            cut_length_mm: 0.0,
            warnings,
        };
    };

    let z_clear = bb.max.z + p.clearance.max(3.0);
    let stepover = p.stepover.max(0.25);
    let step = p.step.max(0.25);
    let stepdown = p.stepdown.max(0.25);

    match mode {
        Finish3dMode::Parallel => {
            emit_parallel_passes(&lim, &bb, p, None, z_clear, &mut moves, &mut cut_len);
            levels.push(bb.min.z);
        }

        Finish3dMode::Radial => {
            let cx = 0.5 * (bb.min.x + bb.max.x);
            let cy = 0.5 * (bb.min.y + bb.max.y);
            let r_max = (bb.max.x - cx).hypot(bb.max.y - cy);
            let d_ang_deg = (stepover / r_max.max(2.0)).to_degrees().clamp(2.0, 18.0);
            let n_rays = (360.0 / d_ang_deg).ceil() as usize;
            let n_rad = (r_max / step).ceil().max(4.0) as usize;
            for k in 0..n_rays {
                let th = (k as f64 / n_rays as f64) * std::f64::consts::TAU;
                let (ct, st) = (th.cos(), th.sin());
                let mut poly = Vec::new();
                for s in 0..=n_rad {
                    let frac = if k % 2 == 0 {
                        s as f64 / n_rad as f64
                    } else {
                        1.0 - s as f64 / n_rad as f64
                    };
                    let r = frac * r_max;
                    let (x, y) = (cx + r * ct, cy + r * st);
                    if let Some(z) = sample_grid(&lim, x, y) {
                        if z >= bb.min.z - 0.5 {
                            poly.push(Vec3::new(x, y, z));
                        }
                    }
                }
                emit_polyline_3d(
                    &mut moves,
                    &poly,
                    z_clear,
                    p.feed,
                    p.plunge_feed,
                    &mut cut_len,
                );
            }
            levels.push(bb.min.z);
        }

        Finish3dMode::Spiral => {
            let cx = 0.5 * (bb.min.x + bb.max.x);
            let cy = 0.5 * (bb.min.y + bb.max.y);
            let r_max = (bb.max.x - cx).hypot(bb.max.y - cy);
            let mut poly = Vec::new();
            let mut th = 0.0f64;
            let b = stepover / std::f64::consts::TAU;
            loop {
                let r = b * th;
                if r > r_max {
                    break;
                }
                let (x, y) = (cx + r * th.cos(), cy + r * th.sin());
                if let Some(z) = sample_grid(&lim, x, y) {
                    if z >= bb.min.z - 0.5 {
                        poly.push(Vec3::new(x, y, z));
                    }
                }
                let dth = (step / r.max(stepover * 0.5)).min(0.35);
                th += dth;
            }
            emit_polyline_3d(
                &mut moves,
                &poly,
                z_clear,
                p.feed,
                p.plunge_feed,
                &mut cut_len,
            );
            levels.push(bb.min.z);
        }

        Finish3dMode::Project => {
            let default_paths = vec![vec![
                [bb.min.x + 2.0, 0.5 * (bb.min.y + bb.max.y)],
                [bb.max.x - 2.0, 0.5 * (bb.min.y + bb.max.y)],
            ]];
            let src = project_paths
                .filter(|s| !s.is_empty())
                .unwrap_or(&default_paths);
            for path2 in src {
                let mut poly = Vec::new();
                for w in path2.windows(2) {
                    let seg_len = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
                    let n = (seg_len / step).ceil().max(1.0) as usize;
                    for k in 0..=n {
                        let t = k as f64 / n as f64;
                        let x = w[0][0] + (w[1][0] - w[0][0]) * t;
                        let y = w[0][1] + (w[1][1] - w[0][1]) * t;
                        if let Some(z) = sample_grid(&lim, x, y) {
                            poly.push(Vec3::new(x, y, z + p.axial_offset));
                        }
                    }
                }
                emit_polyline_3d(
                    &mut moves,
                    &poly,
                    z_clear,
                    p.feed,
                    p.plunge_feed,
                    &mut cut_len,
                );
            }
            levels.push(bb.min.z);
        }

        Finish3dMode::Flat => {
            // Detect horizontal flat plateaus where |slope| < 3 deg and clear each Z-bin
            let mut z_bins: BTreeMap<i64, Vec<(usize, usize)>> = BTreeMap::new();
            let quant = 0.25;
            for j in 0..lim.ny {
                for i in 0..lim.nx {
                    let z = *lim.get(i, j);
                    if !z.is_finite() || z < bb.min.z - 0.1 {
                        continue;
                    }
                    if cell_slope_deg(&h, i, j) <= 3.0 {
                        let bin = (z / quant).round() as i64;
                        z_bins.entry(bin).or_default().push((i, j));
                    }
                }
            }
            let min_cells = ((stepover / lim.res).powi(2).max(4.0)) as usize;
            let row_stride = ((stepover / lim.res).round() as usize).max(1);
            for (&bin, cells) in z_bins.iter().rev() {
                if cells.len() < min_cells {
                    continue;
                }
                let z_lvl = bin as f64 * quant;
                levels.push(z_lvl);
                let mut mask = lim.like(false);
                for &(i, j) in cells {
                    mask.set(i, j, true);
                }
                let mut forward = true;
                for j in (0..lim.ny).step_by(row_stride) {
                    let mut run = Vec::new();
                    let range: Vec<usize> = if forward {
                        (0..lim.nx).collect()
                    } else {
                        (0..lim.nx).rev().collect()
                    };
                    for i in range {
                        if *mask.get(i, j) {
                            let (x, y) = lim.xy(i, j);
                            run.push(Vec3::new(x, y, z_lvl));
                        } else if run.len() >= 2 {
                            emit_polyline_3d(
                                &mut moves,
                                &run,
                                z_clear,
                                p.feed,
                                p.plunge_feed,
                                &mut cut_len,
                            );
                            run.clear();
                        } else {
                            run.clear();
                        }
                    }
                    if run.len() >= 2 {
                        emit_polyline_3d(
                            &mut moves,
                            &run,
                            z_clear,
                            p.feed,
                            p.plunge_feed,
                            &mut cut_len,
                        );
                    }
                    forward = !forward;
                }
            }
            if levels.is_empty() {
                warnings.push("no horizontal flat areas found on part".into());
            }
        }

        Finish3dMode::Contour3d | Finish3dMode::Ramp => {
            let mut z = bb.max.z - stepdown * 0.5;
            while z >= bb.min.z + 0.05 {
                levels.push(z);
                z -= stepdown;
            }
            if levels.is_empty() {
                levels.push(bb.min.z + 0.1);
            }
            for (li, &zl) in levels.iter().enumerate() {
                let loops = extract_waterline_loops(&lim, zl);
                let z_next = levels.get(li + 1).copied().unwrap_or(zl);
                for lp in loops {
                    let n = lp.len();
                    let pts: Vec<Vec3> = lp
                        .iter()
                        .enumerate()
                        .map(|(k, q)| {
                            let zz = if mode == Finish3dMode::Ramp && n > 1 {
                                zl + (z_next - zl) * (k as f64 / (n - 1) as f64)
                            } else {
                                zl
                            };
                            Vec3::new(q[0], q[1], zz)
                        })
                        .collect();
                    emit_polyline_3d(
                        &mut moves,
                        &pts,
                        z_clear,
                        p.feed,
                        p.plunge_feed,
                        &mut cut_len,
                    );
                }
            }
        }

        Finish3dMode::SteepShallow => {
            // 1. Steep regions (>= slope_threshold_deg): Waterline 3D Contours
            let mut z = bb.max.z - stepdown * 0.5;
            while z >= bb.min.z + 0.05 {
                levels.push(z);
                for lp in extract_waterline_loops(&lim, z) {
                    let pts: Vec<Vec3> = lp.iter().map(|q| Vec3::new(q[0], q[1], z)).collect();
                    emit_polyline_3d(
                        &mut moves,
                        &pts,
                        z_clear,
                        p.feed,
                        p.plunge_feed,
                        &mut cut_len,
                    );
                }
                z -= stepdown;
            }
            // 2. Shallow regions (< slope_threshold_deg): Masked Parallel Raster
            let mut shallow_mask = lim.like(false);
            for j in 0..lim.ny {
                for i in 0..lim.nx {
                    if lim.get(i, j).is_finite() && cell_slope_deg(&h, i, j) < p.slope_threshold_deg
                    {
                        shallow_mask.set(i, j, true);
                    }
                }
            }
            emit_parallel_passes(
                &lim,
                &bb,
                p,
                Some(&shallow_mask),
                z_clear,
                &mut moves,
                &mut cut_len,
            );
        }

        Finish3dMode::OffsetRough => {
            // Z-level contour-parallel offset roughing from stock envelope inward to part waterline
            let mut z = bb.max.z - stepdown;
            while z > bb.min.z - 1e-3 {
                let zl = z.max(bb.min.z);
                levels.push(zl);
                // Extract offset rings by dilating tool_limit progressively outward
                let mut extra = 0.0;
                let max_extra =
                    ((bb.max.x - bb.min.x).max(bb.max.y - bb.min.y) * 0.35).min(stepover * 6.0);
                while extra <= max_extra {
                    let grown = CutterShape {
                        radius: p.cutter.radius + extra,
                        corner_radius: p.cutter.corner_radius,
                        flute_length: p.cutter.flute_length,
                    };
                    let ring_lim = tool_limit(&h, &grown, p.leave, lim.res * 0.5);
                    for lp in extract_waterline_loops(&ring_lim, zl) {
                        let pts: Vec<Vec3> = lp.iter().map(|q| Vec3::new(q[0], q[1], zl)).collect();
                        emit_polyline_3d(
                            &mut moves,
                            &pts,
                            z_clear,
                            p.feed,
                            p.plunge_feed,
                            &mut cut_len,
                        );
                    }
                    extra += stepover;
                }
                if zl <= bb.min.z + 1e-3 {
                    break;
                }
                z -= stepdown;
            }
        }

        Finish3dMode::Pencil | Finish3dMode::Corner => {
            let ref_d = p.reference_diameter.max(p.cutter.radius * 2.0 + 2.0);
            let ref_cutter = CutterShape::ball(ref_d, p.cutter.flute_length.max(ref_d));
            let ref_lim = tool_limit(&h, &ref_cutter, p.leave, lim.res * 0.5);
            let thresh = p.rest_threshold.max(0.05);

            let mut rest_mask = lim.like(false);
            let mut rest_count = 0usize;
            for j in 0..lim.ny {
                for i in 0..lim.nx {
                    let z_cur = *lim.get(i, j);
                    let z_ref = *ref_lim.get(i, j);
                    if z_cur.is_finite() && z_ref.is_finite() && (z_ref - z_cur) > thresh {
                        rest_mask.set(i, j, true);
                        rest_count += 1;
                    }
                }
            }
            if rest_count == 0 {
                warnings.push(
                    "no rest corner material detected between reference and active cutter".into(),
                );
            } else if mode == Finish3dMode::Pencil {
                // Single-pass valley trace along rows of rest_mask centroids
                let mut valley_pts = Vec::new();
                for j in 0..lim.ny {
                    let mut best_i = None;
                    let mut best_diff = thresh;
                    for i in 0..lim.nx {
                        if *rest_mask.get(i, j) {
                            let d = *ref_lim.get(i, j) - *lim.get(i, j);
                            if d > best_diff {
                                best_diff = d;
                                best_i = Some(i);
                            }
                        }
                    }
                    if let Some(i) = best_i {
                        let (x, y) = lim.xy(i, j);
                        valley_pts.push(Vec3::new(x, y, *lim.get(i, j)));
                    }
                }
                emit_polyline_3d(
                    &mut moves,
                    &valley_pts,
                    z_clear,
                    p.feed * 0.8,
                    p.plunge_feed,
                    &mut cut_len,
                );
                levels.push(bb.min.z);
            } else {
                // Corner multi-pass cleanup across the entire rest_mask
                emit_parallel_passes(
                    &lim,
                    &bb,
                    p,
                    Some(&rest_mask),
                    z_clear,
                    &mut moves,
                    &mut cut_len,
                );
                levels.push(bb.min.z);
            }
        }
    }

    Finish3dResult {
        mode,
        moves,
        levels,
        cut_length_mm: cut_len,
        warnings,
    }
}

fn emit_parallel_passes(
    lim: &Grid2<f64>,
    bb: &Aabb,
    p: &Finish3dParams,
    mask: Option<&Grid2<bool>>,
    z_clear: f64,
    moves: &mut Vec<ClMove>,
    cut_len: &mut f64,
) {
    let ang = p.angle_deg.to_radians();
    let (ux, uy) = (ang.cos(), ang.sin());
    let (vx, vy) = (-uy, ux);
    let cx = 0.5 * (bb.min.x + bb.max.x);
    let cy = 0.5 * (bb.min.y + bb.max.y);
    let half_diag = 0.5 * (bb.max.x - bb.min.x).hypot(bb.max.y - bb.min.y) + p.cutter.radius;
    let stepover = p.stepover.max(0.25);
    let step = p.step.max(0.25);

    let mut v = -half_diag;
    let mut forward = true;
    while v <= half_diag {
        let mut run = Vec::new();
        let n = ((2.0 * half_diag) / step).ceil().max(2.0) as usize;
        for k in 0..=n {
            let frac = if forward {
                k as f64 / n as f64
            } else {
                1.0 - k as f64 / n as f64
            };
            let u = -half_diag + 2.0 * half_diag * frac;
            let x = cx + u * ux + v * vx;
            let y = cy + u * uy + v * vy;
            let keep = match mask {
                Some(m) => m.cell(x, y).is_some_and(|(i, j)| *m.get(i, j)),
                None => true,
            };
            if keep {
                if let Some(z) = sample_grid(lim, x, y) {
                    if z >= bb.min.z - 0.5 {
                        run.push(Vec3::new(x, y, z));
                        continue;
                    }
                }
            }
            if run.len() >= 2 {
                emit_polyline_3d(moves, &run, z_clear, p.feed, p.plunge_feed, cut_len);
            }
            run.clear();
        }
        if run.len() >= 2 {
            emit_polyline_3d(moves, &run, z_clear, p.feed, p.plunge_feed, cut_len);
        }
        v += stepover;
        forward = !forward;
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct DeburrParams {
    pub cutter: CutterShape,
    /// Width of edge break / chamfer (mm).
    pub edge_break_mm: f64,
    /// Enable automatic 5-axis tilt avoidance when a World + multi-axis kinematics are present.
    pub avoid_collisions: bool,
    pub max_tilt_deg: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub clearance: f64,
}

impl Default for DeburrParams {
    fn default() -> Self {
        DeburrParams {
            cutter: CutterShape::ball(6.0, 20.0),
            edge_break_mm: 0.5,
            avoid_collisions: true,
            max_tilt_deg: 45.0,
            feed: 1200.0,
            plunge_feed: 400.0,
            clearance: 8.0,
        }
    }
}

/// 3D / 5-Axis edge Deburr along sharp convex model edges (`edges`: list of `[[x,y,z], ...]`).
pub fn deburr_3d(
    edges: &[Vec<[f64; 3]>],
    kin: Option<&Kinematics>,
    world: Option<&World>,
    tool: Option<u32>,
    p: &DeburrParams,
) -> Finish3dResult {
    let mut moves = Vec::new();
    let mut cut_len = 0.0;
    let mut warnings = Vec::new();

    if edges.is_empty() {
        warnings.push("no sharp 3D edges provided for deburr".into());
        return Finish3dResult {
            mode: Finish3dMode::Project,
            moves,
            levels: vec![],
            cut_length_mm: 0.0,
            warnings,
        };
    }

    let z_max = edges
        .iter()
        .flat_map(|e| e.iter().map(|q| q[2]))
        .fold(f64::NEG_INFINITY, f64::max);
    let z_clear = z_max + p.clearance.max(3.0);
    // Offset ball-mill center so its 45° contact point breaks the edge by `edge_break_mm`
    let r = p.cutter.radius;
    let z_drop = (r * (1.0 - std::f64::consts::FRAC_1_SQRT_2) + p.edge_break_mm * 0.5).max(0.1);
    let tilt_opts = TiltOptions {
        max_tilt_deg: p.max_tilt_deg,
        ..Default::default()
    };

    let mut prev_q: Option<Vec<f64>> = None;
    for edge in edges {
        if edge.len() < 2 {
            continue;
        }
        let s = Vec3::new(edge[0][0], edge[0][1], edge[0][2] - z_drop);
        let mut ax = Vec3::Z;
        if p.avoid_collisions {
            if let (Some(k), Some(w), Some(t)) = (kin, world, tool) {
                if !k.rotary_axes().is_empty() {
                    let tr = tilt_to_avoid(k, w, t, s, Vec3::Z, prev_q.as_deref(), &tilt_opts);
                    if let Some(a) = tr.axis {
                        ax = a;
                        prev_q = tr.joints;
                    }
                }
            }
        }
        push_rapid(&mut moves, Vec3::new(s.x, s.y, z_clear), ax);
        push_rapid(&mut moves, Vec3::new(s.x, s.y, s.z + 1.5), ax);
        push_feed(&mut moves, s, ax, p.plunge_feed, &mut cut_len);

        for q in edge.iter().skip(1) {
            let tip = Vec3::new(q[0], q[1], q[2] - z_drop);
            let mut cur_ax = ax;
            if p.avoid_collisions {
                if let (Some(k), Some(w), Some(t)) = (kin, world, tool) {
                    if !k.rotary_axes().is_empty() {
                        let tr =
                            tilt_to_avoid(k, w, t, tip, Vec3::Z, prev_q.as_deref(), &tilt_opts);
                        if let Some(a) = tr.axis {
                            cur_ax = a;
                            prev_q = tr.joints;
                        }
                    }
                }
            }
            push_feed(&mut moves, tip, cur_ax, p.feed, &mut cut_len);
            ax = cur_ax;
        }
        let e = *edge.last().unwrap();
        push_rapid(&mut moves, Vec3::new(e[0], e[1], z_clear), ax);
    }

    Finish3dResult {
        mode: Finish3dMode::Project,
        moves,
        levels: vec![z_max - z_drop],
        cut_length_mm: cut_len,
        warnings,
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MultiAxisStation {
    pub tip: [f64; 3],
    #[serde(default = "default_up")]
    pub axis: [f64; 3],
}

fn default_up() -> [f64; 3] {
    [0.0, 0.0, 1.0]
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct MultiAxisContourParams {
    pub axial_offset: f64,
    pub max_tilt_deg: f64,
    pub avoid_collisions: bool,
    pub feed: f64,
    pub plunge_feed: f64,
    pub clearance: f64,
}

impl Default for MultiAxisContourParams {
    fn default() -> Self {
        MultiAxisContourParams {
            axial_offset: 0.0,
            max_tilt_deg: 60.0,
            avoid_collisions: true,
            feed: 1200.0,
            plunge_feed: 400.0,
            clearance: 10.0,
        }
    }
}

/// Simultaneous 5-Axis Contour along 3D curves with preferred surface-normal tool axis + collision tilt.
pub fn multi_axis_contour(
    curves: &[Vec<MultiAxisStation>],
    kin: &Kinematics,
    world: Option<&World>,
    tool: Option<u32>,
    p: &MultiAxisContourParams,
) -> Finish3dResult {
    let mut moves = Vec::new();
    let mut cut_len = 0.0;
    let mut warnings = Vec::new();

    if curves.is_empty() {
        warnings.push("no 3D contour curves provided".into());
        return Finish3dResult {
            mode: Finish3dMode::Contour3d,
            moves,
            levels: vec![],
            cut_length_mm: 0.0,
            warnings,
        };
    }

    let tilt_opts = TiltOptions {
        max_tilt_deg: p.max_tilt_deg,
        ..Default::default()
    };
    let mut prev_q: Option<Vec<f64>> = None;

    for curve in curves {
        if curve.len() < 2 {
            continue;
        }
        let mut resolved: Vec<(Vec3, Vec3)> = Vec::with_capacity(curve.len());
        for st in curve {
            let pref = Vec3::from(st.axis).normalized().unwrap_or(Vec3::Z);
            let tip = Vec3::from(st.tip) + pref * p.axial_offset;
            let mut ax = pref;
            if p.avoid_collisions && !kin.rotary_axes().is_empty() {
                if let (Some(w), Some(t)) = (world, tool) {
                    let tr = tilt_to_avoid(kin, w, t, tip, pref, prev_q.as_deref(), &tilt_opts);
                    if let Some(a) = tr.axis {
                        ax = a;
                        prev_q = tr.joints;
                    }
                }
            }
            resolved.push((tip, ax));
        }
        let (s_tip, s_ax) = resolved[0];
        push_rapid(&mut moves, s_tip + s_ax * p.clearance.max(3.0), s_ax);
        push_rapid(&mut moves, s_tip + s_ax * 1.5, s_ax);
        push_feed(&mut moves, s_tip, s_ax, p.plunge_feed, &mut cut_len);
        for &(tip, ax) in resolved.iter().skip(1) {
            push_feed(&mut moves, tip, ax, p.feed, &mut cut_len);
        }
        let (e_tip, e_ax) = *resolved.last().unwrap();
        push_rapid(&mut moves, e_tip + e_ax * p.clearance.max(3.0), e_ax);
    }

    Finish3dResult {
        mode: Finish3dMode::Contour3d,
        moves,
        levels: vec![],
        cut_length_mm: cut_len,
        warnings,
    }
}
