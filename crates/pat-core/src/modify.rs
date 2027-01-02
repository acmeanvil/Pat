//! Post-generation CL toolpath modification filters (Fusion `MODIFY` parity).
//!
//! Operates directly on [`ClProgram`] without regenerating the underlying CAM strategy:
//! - [`ModifyOp::Trim`]: clip moves inside or outside a 2D XY boundary polygon, inserting safe retracts
//! - [`ModifyOp::DeletePasses`]: drop selected pass indices and relink cleanly
//! - [`ModifyOp::LeadsAndLinks`]: override clearance/retract Z, add tangent lead-in/out arcs, or override feed
//! - [`ModifyOp::ReplaceTool`]: swap tool number / gauge length / diameter (for instant re-verification)
//! - [`ModifyOp::MoveEntryPosition`]: rotate closed-loop pass start vertices toward a target XY point

use crate::math::Vec3;
use crate::post::{ClMove, ClProgram, ClTool};
use serde::{Deserialize, Serialize};

/// A single continuous cutting pass split at rapid retracts.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ClPass {
    pub index: usize,
    pub start_move: usize,
    pub end_move: usize,
    pub z_min: f64,
    pub z_max: f64,
    pub feed_moves: usize,
    pub is_closed: bool,
    pub start_xy: [f64; 2],
}

/// Inspect passes inside a [`ClProgram`] (split whenever a rapid move lifts above cutting Z).
pub fn inspect_passes(cl: &ClProgram) -> Vec<ClPass> {
    let groups = group_passes(&cl.moves);
    groups
        .into_iter()
        .enumerate()
        .map(|(index, (s, e))| {
            let slice = &cl.moves[s..e];
            let mut z_min = f64::INFINITY;
            let mut z_max = f64::NEG_INFINITY;
            let mut feed_tips: Vec<Vec3> = Vec::new();
            for mv in slice {
                if let ClMove::Feed { tip, .. } = mv {
                    z_min = z_min.min(tip.z);
                    z_max = z_max.max(tip.z);
                    feed_tips.push(*tip);
                }
            }
            if !z_min.is_finite() {
                z_min = 0.0;
                z_max = 0.0;
            }
            let start_xy = feed_tips.first().map(|p| [p.x, p.y]).unwrap_or([0.0, 0.0]);
            let is_closed = feed_tips.len() >= 4
                && feed_tips
                    .first()
                    .zip(feed_tips.last())
                    .is_some_and(|(a, b)| {
                        (a.x - b.x).hypot(a.y - b.y) < 0.25 && (a.z - b.z).abs() < 0.25
                    });
            ClPass {
                index,
                start_move: s,
                end_move: e,
                z_min,
                z_max,
                feed_moves: feed_tips.len(),
                is_closed,
                start_xy,
            }
        })
        .collect()
}

fn group_passes(moves: &[ClMove]) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < moves.len() {
        let start = i;
        let mut seen_feed = false;
        while i < moves.len() {
            match moves[i] {
                ClMove::Feed { .. } => {
                    seen_feed = true;
                    i += 1;
                }
                ClMove::Rapid { .. } => {
                    i += 1;
                    if seen_feed {
                        // Include trailing retract rapid(s) at high Z until next approach/feed
                        while i < moves.len() && matches!(moves[i], ClMove::Rapid { .. }) {
                            // Stop before the rapid that starts the next pass XY approach
                            if i + 1 < moves.len() && matches!(moves[i + 1], ClMove::Feed { .. }) {
                                break;
                            }
                            if i + 2 < moves.len()
                                && matches!(moves[i + 1], ClMove::Rapid { .. })
                                && matches!(moves[i + 2], ClMove::Feed { .. })
                            {
                                break;
                            }
                            i += 1;
                        }
                        break;
                    }
                }
            }
        }
        if start < i {
            out.push((start, i));
        }
    }
    out
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "action", rename_all = "snake_case")]
pub enum ModifyOp {
    /// Clip feed moves inside or outside a 2D XY polygon boundary.
    Trim {
        boundary: Vec<[f64; 2]>,
        #[serde(default = "yes")]
        keep_inside: bool,
        #[serde(default = "default_clearance")]
        clearance_z: f64,
    },
    /// Remove selected 0-based pass indices.
    DeletePasses { pass_indices: Vec<usize> },
    /// Adjust clearance Z, lead-in/out tangent extension, and optional feed multiplier/override.
    LeadsAndLinks {
        #[serde(default)]
        clearance_z: Option<f64>,
        #[serde(default)]
        lead_radius: f64,
        #[serde(default)]
        feed_scale: Option<f64>,
        #[serde(default)]
        feed_override: Option<f64>,
    },
    /// Swap tool definition (number, gauge length, diameter) without regenerating geometry.
    ReplaceTool { tool: ClTool },
    /// Rotate a closed pass's starting point to the vertex nearest `target_xy`.
    MoveEntryPosition {
        pass_index: usize,
        target_xy: [f64; 2],
    },
}

fn yes() -> bool {
    true
}

fn default_clearance() -> f64 {
    10.0
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ModifyResult {
    pub cl: ClProgram,
    pub passes_before: usize,
    pub passes_after: usize,
    pub moves_before: usize,
    pub moves_after: usize,
    pub summary: String,
}

fn point_in_poly(p: [f64; 2], poly: &[[f64; 2]]) -> bool {
    let n = poly.len();
    if n < 3 {
        return true;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = (poly[i][0], poly[i][1]);
        let (xj, yj) = (poly[j][0], poly[j][1]);
        let intersect = ((yi > p[1]) != (yj > p[1]))
            && (p[0] < (xj - xi) * (p[1] - yi) / (yj - yi + 1e-18) + xi);
        if intersect {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Apply a post-generation [`ModifyOp`] to a [`ClProgram`].
pub fn apply_modify(cl: &ClProgram, op: &ModifyOp) -> ModifyResult {
    let passes_before = inspect_passes(cl).len();
    let moves_before = cl.moves.len();
    let mut out = cl.clone();
    let summary = match op {
        ModifyOp::Trim {
            boundary,
            keep_inside,
            clearance_z,
        } => {
            let mut new_moves: Vec<ClMove> = Vec::new();
            let mut in_cut = false;
            let mut last_kept: Option<Vec3> = None;

            for mv in &cl.moves {
                let pose = mv.pose();
                let inside = point_in_poly([pose.tip.x, pose.tip.y], boundary);
                let keep = if *keep_inside { inside } else { !inside };
                match mv {
                    ClMove::Rapid { .. } => {
                        if keep {
                            new_moves.push(mv.clone());
                            last_kept = Some(pose.tip);
                        }
                        in_cut = false;
                    }
                    ClMove::Feed { tip, axis, feed } => {
                        if keep {
                            if !in_cut {
                                if let Some(prev) = last_kept {
                                    if (prev.x - tip.x).hypot(prev.y - tip.y) > 0.5 {
                                        new_moves.push(ClMove::Rapid {
                                            tip: Vec3::new(prev.x, prev.y, *clearance_z),
                                            axis: *axis,
                                        });
                                        new_moves.push(ClMove::Rapid {
                                            tip: Vec3::new(tip.x, tip.y, *clearance_z),
                                            axis: *axis,
                                        });
                                        new_moves.push(ClMove::Rapid {
                                            tip: Vec3::new(tip.x, tip.y, tip.z + 1.5),
                                            axis: *axis,
                                        });
                                    }
                                } else {
                                    new_moves.push(ClMove::Rapid {
                                        tip: Vec3::new(tip.x, tip.y, *clearance_z),
                                        axis: *axis,
                                    });
                                }
                            }
                            new_moves.push(ClMove::Feed {
                                tip: *tip,
                                axis: *axis,
                                feed: *feed,
                            });
                            last_kept = Some(*tip);
                            in_cut = true;
                        } else if in_cut {
                            if let Some(prev) = last_kept {
                                new_moves.push(ClMove::Rapid {
                                    tip: Vec3::new(prev.x, prev.y, *clearance_z),
                                    axis: *axis,
                                });
                            }
                            in_cut = false;
                        }
                    }
                }
            }
            if let Some(last) = new_moves.last().map(|m| m.pose()) {
                if last.tip.z < *clearance_z - 0.1 {
                    new_moves.push(ClMove::Rapid {
                        tip: Vec3::new(last.tip.x, last.tip.y, *clearance_z),
                        axis: last.axis,
                    });
                }
            }
            out.moves = new_moves;
            format!(
                "Trimmed CL ({}) to {} moves",
                if *keep_inside {
                    "keep inside"
                } else {
                    "keep outside"
                },
                out.moves.len()
            )
        }

        ModifyOp::DeletePasses { pass_indices } => {
            let groups = group_passes(&cl.moves);
            let mut new_moves = Vec::new();
            let mut removed = 0usize;
            for (idx, (s, e)) in groups.into_iter().enumerate() {
                if pass_indices.contains(&idx) {
                    removed += 1;
                    continue;
                }
                new_moves.extend_from_slice(&cl.moves[s..e]);
            }
            out.moves = new_moves;
            format!("Deleted {removed} pass(es)")
        }

        ModifyOp::LeadsAndLinks {
            clearance_z,
            lead_radius,
            feed_scale,
            feed_override,
        } => {
            let max_feed_z = cl
                .moves
                .iter()
                .filter_map(|m| match m {
                    ClMove::Feed { tip, .. } => Some(tip.z),
                    _ => None,
                })
                .fold(f64::NEG_INFINITY, f64::max);

            let mut new_moves = Vec::with_capacity(cl.moves.len() + 16);
            let mut prev_was_rapid = true;

            for (idx, mv) in cl.moves.iter().enumerate() {
                match mv {
                    ClMove::Rapid { tip, axis } => {
                        let mut z = tip.z;
                        if let Some(cz) = clearance_z {
                            if !max_feed_z.is_finite() || tip.z > max_feed_z + 1.5 {
                                z = *cz;
                            }
                        }
                        new_moves.push(ClMove::Rapid {
                            tip: Vec3::new(tip.x, tip.y, z),
                            axis: *axis,
                        });
                        prev_was_rapid = true;
                    }
                    ClMove::Feed { tip, axis, feed } => {
                        let mut f = *feed;
                        if let Some(fo) = feed_override {
                            f = fo.max(10.0);
                        } else if let Some(fs) = feed_scale {
                            f = (f * fs).max(10.0);
                        }
                        // Optional tangent lead-in before first horizontal cut move
                        if prev_was_rapid && *lead_radius > 0.1 {
                            if let Some(ClMove::Feed { tip: next_tip, .. }) = cl.moves.get(idx + 1)
                            {
                                let dx = next_tip.x - tip.x;
                                let dy = next_tip.y - tip.y;
                                let len = dx.hypot(dy);
                                if len > 1e-3 && (next_tip.z - tip.z).abs() < 0.1 {
                                    let ux = dx / len;
                                    let uy = dy / len;
                                    // Offset perpendicular (right of travel) + back along tangent
                                    let lead_pt = Vec3::new(
                                        tip.x - ux * (*lead_radius) + uy * (*lead_radius * 0.5),
                                        tip.y - uy * (*lead_radius) - ux * (*lead_radius * 0.5),
                                        tip.z,
                                    );
                                    new_moves.push(ClMove::Feed {
                                        tip: lead_pt,
                                        axis: *axis,
                                        feed: f * 0.7,
                                    });
                                }
                            }
                        }
                        new_moves.push(ClMove::Feed {
                            tip: *tip,
                            axis: *axis,
                            feed: f,
                        });
                        prev_was_rapid = false;
                    }
                }
            }
            out.moves = new_moves;
            format!(
                "Updated leads & links (lead R={:.2} mm{})",
                lead_radius,
                clearance_z.map_or(String::new(), |z| format!(", clearance Z={z:.1}"))
            )
        }

        ModifyOp::ReplaceTool { tool } => {
            out.tool = tool.clone();
            format!(
                "Replaced tool with T{} (L={:.1} mm{})",
                tool.number,
                tool.length,
                tool.diameter
                    .map_or(String::new(), |d| format!(", Ø{d:.2} mm"))
            )
        }

        ModifyOp::MoveEntryPosition {
            pass_index,
            target_xy,
        } => {
            let groups = group_passes(&cl.moves);
            let mut moved = false;
            if let Some(&(s, e)) = groups.get(*pass_index) {
                let slice = &cl.moves[s..e];
                // Find the horizontal closed-loop feed slice inside this pass
                let feed_idxs: Vec<usize> = slice
                    .iter()
                    .enumerate()
                    .filter_map(|(k, m)| matches!(m, ClMove::Feed { .. }).then_some(k))
                    .collect();
                if feed_idxs.len() >= 4 {
                    let first_k = feed_idxs[0];
                    let last_k = *feed_idxs.last().unwrap();
                    let p0 = slice[first_k].pose().tip;
                    let p1 = slice[last_k].pose().tip;
                    if (p0.x - p1.x).hypot(p0.y - p1.y) < 0.25 && (p0.z - p1.z).abs() < 0.25 {
                        // Drop duplicate closing point, rotate to closest vertex, re-close
                        let loop_moves = &slice[first_k..last_k];
                        if let Some((best_i, _)) =
                            loop_moves.iter().enumerate().min_by(|(_, a), (_, b)| {
                                let pa = a.pose().tip;
                                let pb = b.pose().tip;
                                let da = (pa.x - target_xy[0]).hypot(pa.y - target_xy[1]);
                                let db = (pb.x - target_xy[0]).hypot(pb.y - target_xy[1]);
                                da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                            })
                        {
                            let new_start = loop_moves[best_i].pose().tip;
                            let mut rebuilt = Vec::with_capacity(slice.len());
                            // Rewrite leading rapid approaches to new_start XY
                            for mv in &slice[..first_k] {
                                let p = mv.pose();
                                rebuilt.push(ClMove::Rapid {
                                    tip: Vec3::new(new_start.x, new_start.y, p.tip.z),
                                    axis: p.axis,
                                });
                            }
                            for k in 0..loop_moves.len() {
                                rebuilt.push(loop_moves[(best_i + k) % loop_moves.len()].clone());
                            }
                            rebuilt.push(loop_moves[best_i].clone());
                            // Rewrite trailing rapid retracts to new_start XY
                            for mv in &slice[(last_k + 1)..] {
                                let p = mv.pose();
                                rebuilt.push(ClMove::Rapid {
                                    tip: Vec3::new(new_start.x, new_start.y, p.tip.z),
                                    axis: p.axis,
                                });
                            }
                            let mut full = Vec::with_capacity(cl.moves.len());
                            full.extend_from_slice(&cl.moves[..s]);
                            full.extend(rebuilt);
                            full.extend_from_slice(&cl.moves[e..]);
                            out.moves = full;
                            moved = true;
                        }
                    }
                }
            }
            if moved {
                format!(
                    "Moved entry of pass #{pass_index} toward ({:.1}, {:.1})",
                    target_xy[0], target_xy[1]
                )
            } else {
                format!("Pass #{pass_index} is not a closed horizontal loop; entry unchanged")
            }
        }
    };

    let passes_after = inspect_passes(&out).len();
    let moves_after = out.moves.len();
    ModifyResult {
        cl: out,
        passes_before,
        passes_after,
        moves_before,
        moves_after,
        summary,
    }
}
