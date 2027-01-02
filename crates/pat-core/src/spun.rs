//! Revolved (spun) profiles of meshes and a (z, r) model of turned stock.
//!
//! [`spun_profile`] projects meshes around the turning axis onto (z, r), where
//! r is the distance from the axis. A turning part is the same shape as its
//! spun profile; on a part with milled features the profile is the envelope
//! that turning leaves for the mill.
//!
//! [`TurnStock2D`] holds turned material as thin slices along z, each with a
//! list of radial intervals at full floating-point precision, so radii are
//! exact and only z is sampled (0.05 mm by default). The material cut from it
//! can then be revolved out of a voxel stock ([`Voxels::revolve_remove`]) so
//! that milling afterwards sees the turned shape.

use crate::geom::Mesh;
use crate::math::Vec3;
use crate::stock::Voxels;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Slice thickness of [`TurnStock2D`] (mm).
pub const SLICE: f64 = 0.05;

/// Outer and inner profile as (z, r) points by increasing z. A vertical step
/// is two points with the same z. `id_profile` is empty without a centre
/// bore, and has r = 0 between two bores that do not meet.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SpunProfile {
    pub od_profile: Vec<[f64; 2]>,
    pub id_profile: Vec<[f64; 2]>,
    pub z_min: f64,
    pub z_max: f64,
    pub r_max: f64,
}

impl SpunProfile {
    /// From explicit profiles, in either z direction.
    pub fn from_profiles(od: &[[f64; 2]], id: &[[f64; 2]]) -> Result<SpunProfile, String> {
        let clean = |p: &[[f64; 2]], what: &str| -> Result<Vec<[f64; 2]>, String> {
            if p.iter().flatten().any(|v| !v.is_finite()) || p.iter().any(|q| q[1] < 0.0) {
                return Err(format!(
                    "{what} needs finite [z, r] points with r not negative"
                ));
            }
            let mut v = p.to_vec();
            if v.len() > 1 && v[0][0] > v[v.len() - 1][0] {
                v.reverse();
            }
            if v.windows(2).any(|w| w[1][0] < w[0][0] - 1e-9) {
                return Err(format!("{what} must run in one direction along z"));
            }
            Ok(v)
        };
        let od = clean(od, "od_profile")?;
        let id = clean(id, "id_profile")?;
        if od.len() < 2 || od[od.len() - 1][0] - od[0][0] < 1e-6 {
            return Err("od_profile needs at least two points spread along z".into());
        }
        Ok(SpunProfile {
            z_min: od[0][0],
            z_max: od[od.len() - 1][0],
            r_max: od.iter().map(|p| p[1]).fold(0.0, f64::max),
            od_profile: od,
            id_profile: id,
        })
    }

    /// Plain bar or tube.
    pub fn bar(z_min: f64, z_max: f64, od_r: f64, id_r: f64) -> SpunProfile {
        SpunProfile {
            od_profile: vec![[z_min, od_r], [z_max, od_r]],
            id_profile: if id_r > 0.0 {
                vec![[z_min, id_r], [z_max, id_r]]
            } else {
                vec![]
            },
            z_min,
            z_max,
            r_max: od_r,
        }
    }

    /// The bore radius over the whole length, 0 where the part is solid.
    pub fn full_id(&self) -> Vec<[f64; 2]> {
        let mut v = self.id_profile.clone();
        let (Some(&a), Some(&b)) = (v.first(), v.last()) else {
            return vec![[self.z_min, 0.0], [self.z_max, 0.0]];
        };
        if a[0] > self.z_min + 1e-6 {
            v.splice(0..0, [[self.z_min, 0.0], [a[0], 0.0]]);
        }
        if b[0] < self.z_max - 1e-6 {
            v.extend([[b[0], 0.0], [self.z_max, 0.0]]);
        }
        v
    }
}

/// Mesh with the turning axis ("X", "Y" or "Z") moved onto Z.
pub fn align_axis(mesh: &Mesh, axis: &str) -> Result<Mesh, String> {
    let f: fn(Vec3) -> Vec3 = match axis.to_ascii_uppercase().as_str() {
        "Z" | "C" => |p| p,
        "X" => |p| Vec3::new(p.y, p.z, p.x),
        "Y" => |p| Vec3::new(p.z, p.x, p.y),
        _ => return Err(format!("axis must be X, Y or Z, not '{axis}'")),
    };
    Ok(Mesh {
        vertices: mesh.vertices.iter().map(|&p| f(p)).collect(),
        triangles: mesh.triangles.clone(),
    })
}

/// Radii that only differ by the flatness of a mesh facet count as round.
fn facet_tol(r: f64) -> f64 {
    0.02 + 0.01 * r
}

struct Cut {
    r_min: f64,
    r_max: f64,
    /// The axis runs through empty space here.
    hollow: bool,
}

/// Cross-section of the meshes at height z (which must miss every vertex).
fn section(meshes: &[&Mesh], tris: &[(u32, u32)], z: f64) -> Option<Cut> {
    let mut c = Cut {
        r_min: f64::INFINITY,
        r_max: 0.0,
        hollow: true,
    };
    // Crossings of three rays from the axis, per mesh: odd means inside.
    const RAYS: [(f64, f64); 3] = [
        (0.739_085, 0.673_612),
        (-0.987_2, 0.159_487),
        (0.201_337, -0.979_522),
    ];
    let mut odd = vec![[false; 3]; meshes.len()];
    for &(mi, ti) in tris {
        let t = meshes[mi as usize].tri(ti as usize);
        let mut ends: [(Vec3, f64); 2] = [(Vec3::ZERO, 0.0); 2];
        let mut n = 0;
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if (a.z < z) != (b.z < z) && n < 2 {
                let s = (z - a.z) / (b.z - a.z);
                let p = a.lerp(b, s);
                let true_r = p.x.hypot(p.y);
                // Interpolating the radius undoes the sag of facets on a
                // round surface, so cylinders and cones come out exact.
                let r = a.x.hypot(a.y) * (1.0 - s) + b.x.hypot(b.y) * s;
                ends[n] = (
                    p,
                    if r - true_r <= facet_tol(r) {
                        r
                    } else {
                        true_r
                    },
                );
                n += 1;
            }
        }
        if n < 2 {
            continue;
        }
        let [(p, rp), (q, rq)] = ends;
        c.r_max = c.r_max.max(rp).max(rq);
        let (dx, dy) = (q.x - p.x, q.y - p.y);
        let l2 = dx * dx + dy * dy;
        let s = if l2 > 0.0 {
            (-(p.x * dx + p.y * dy) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let near = (p.x + dx * s).hypot(p.y + dy * s);
        let ends_min = rp.min(rq);
        c.r_min = c.r_min.min(if ends_min - near <= facet_tol(ends_min) {
            ends_min
        } else {
            near
        });
        for (k, &(cx, cy)) in RAYS.iter().enumerate() {
            let (sp, sq) = (cx * p.y - cy * p.x, cx * q.y - cy * q.x);
            if (sp < 0.0) != (sq < 0.0) {
                let w = sp / (sp - sq);
                if (cx * p.x + cy * p.y) * (1.0 - w) + (cx * q.x + cy * q.y) * w > 0.0 {
                    odd[mi as usize][k] = !odd[mi as usize][k];
                }
            }
        }
    }
    c.hollow = !odd
        .iter()
        .any(|o| o.iter().filter(|&&inside| inside).count() >= 2);
    (c.r_max > 0.0).then_some(c)
}

/// Spun profile of closed meshes around the Z axis.
pub fn spun_profile(meshes: &[&Mesh]) -> Result<SpunProfile, String> {
    let mut zs: Vec<f64> = meshes
        .iter()
        .flat_map(|m| {
            m.triangles
                .iter()
                .flatten()
                .map(|&i| m.vertices[i as usize].z)
        })
        .collect();
    if zs.iter().any(|z| !z.is_finite()) {
        return Err("the mesh has vertices that are not finite".into());
    }
    zs.sort_by(f64::total_cmp);
    zs.dedup_by(|a, b| *a - *b < 1e-5);
    if zs.len() < 2 {
        return Err("the mesh has no length along the turning axis".into());
    }
    let (z_min, z_max) = (zs[0], zs[zs.len() - 1]);
    const MAX_LEVELS: usize = 6000;
    if zs.len() > MAX_LEVELS {
        // Keep an even subset; each interval is refined below anyway.
        let step = (z_max - z_min) / MAX_LEVELS as f64;
        let mut last = f64::NEG_INFINITY;
        zs.retain(|&z| {
            let keep = z - last >= step || z == z_max;
            if keep {
                last = z;
            }
            keep
        });
    }
    let mut per: Vec<Vec<(u32, u32)>> = vec![Vec::new(); zs.len() - 1];
    for (mi, m) in meshes.iter().enumerate() {
        for ti in 0..m.len() {
            let t = m.tri(ti);
            let lo = t.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
            let hi = t.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
            if hi - lo < 1e-9 {
                continue;
            }
            let a = zs.partition_point(|&z| z <= lo + 1e-5).saturating_sub(1);
            let b = zs.partition_point(|&z| z < hi - 1e-5).min(per.len());
            for slot in &mut per[a..b] {
                slot.push((mi as u32, ti as u32));
            }
        }
    }

    let (mut od, mut id): (Vec<[f64; 2]>, Vec<[f64; 2]>) = (Vec::new(), Vec::new());
    for (i, tris) in per.iter().enumerate() {
        refine(meshes, tris, zs[i], zs[i + 1], 0, &mut od, &mut id);
    }
    let od = simplify(&od, 2e-4);
    let mut id = simplify(&id, 2e-4);
    // Keep the bores only, without the solid ends.
    while id.len() >= 2 && id[0][1] == 0.0 && id[1][1] == 0.0 {
        id.remove(0);
    }
    while id.len() >= 2 && id[id.len() - 1][1] == 0.0 && id[id.len() - 2][1] == 0.0 {
        id.pop();
    }
    if id.first().is_some_and(|p| p[1] == 0.0) && id.get(1).is_some_and(|q| q[0] == id[0][0]) {
        id.remove(0);
    }
    let n = id.len();
    if n >= 2 && id[n - 1][1] == 0.0 && id[n - 2][0] == id[n - 1][0] {
        id.pop();
    }
    if id.len() < 2 {
        id.clear();
    }
    let r_max = od.iter().map(|p| p[1]).fold(0.0, f64::max);
    if r_max <= 0.0 {
        return Err("the mesh has no surface around the turning axis".into());
    }
    Ok(SpunProfile {
        od_profile: od,
        id_profile: id,
        z_min,
        z_max,
        r_max,
    })
}

fn refine(
    meshes: &[&Mesh],
    tris: &[(u32, u32)],
    a: f64,
    b: f64,
    depth: u32,
    od: &mut Vec<[f64; 2]>,
    id: &mut Vec<[f64; 2]>,
) {
    let at = |s: f64| {
        section(meshes, tris, a + (b - a) * s).map_or((0.0, 0.0), |c| {
            (c.r_max, if c.hollow { c.r_min } else { 0.0 })
        })
    };
    const E: f64 = 1e-3;
    let (p, m, q) = (at(E), at(0.5), at(1.0 - E));
    let bent = |f: fn(&(f64, f64)) -> f64| (f(&m) - 0.5 * (f(&p) + f(&q))).abs() > 1e-3;
    if depth < 6 && b - a > 0.01 && (bent(|v| v.0) || bent(|v| v.1)) {
        let c = 0.5 * (a + b);
        refine(meshes, tris, a, c, depth + 1, od, id);
        refine(meshes, tris, c, b, depth + 1, od, id);
        return;
    }
    // Extend the two samples to the ends of the interval.
    let ext = |p: f64, q: f64| {
        if p == 0.0 || q == 0.0 {
            return (p, q);
        }
        let k = (q - p) / (1.0 - 2.0 * E) * E;
        ((p - k).max(0.0), (q + k).max(0.0))
    };
    let (r0, r1) = ext(p.0, q.0);
    od.extend([[a, r0], [b, r1]]);
    let (r0, r1) = ext(p.1, q.1);
    id.extend([[a, r0], [b, r1]]);
}

/// Douglas–Peucker simplification (keeps the end points).
pub fn simplify(p: &[[f64; 2]], tol: f64) -> Vec<[f64; 2]> {
    if p.len() < 3 {
        return p.to_vec();
    }
    let mut keep = vec![false; p.len()];
    (keep[0], keep[p.len() - 1]) = (true, true);
    let mut todo = vec![(0, p.len() - 1)];
    while let Some((a, b)) = todo.pop() {
        let (mut worst, mut at) = (tol, None);
        let (dx, dy) = (p[b][0] - p[a][0], p[b][1] - p[a][1]);
        let l2 = dx * dx + dy * dy;
        for (i, q) in p.iter().enumerate().take(b).skip(a + 1) {
            let (ex, ey) = (q[0] - p[a][0], q[1] - p[a][1]);
            let s = if l2 > 0.0 {
                ((ex * dx + ey * dy) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = (ex - s * dx).hypot(ey - s * dy);
            if d > worst {
                (worst, at) = (d, Some(i));
            }
        }
        if let Some(i) = at {
            keep[i] = true;
            todo.push((a, i));
            todo.push((i, b));
        }
    }
    p.iter()
        .zip(&keep)
        .filter(|(_, k)| **k)
        .map(|(q, _)| *q)
        .collect()
}

/// Value of a (z, r) polyline at z; `None` outside it.
pub fn eval(p: &[[f64; 2]], z: f64) -> Option<f64> {
    let i = p.partition_point(|q| q[0] <= z);
    if i == 0 {
        return None;
    }
    if i == p.len() {
        return (p[i - 1][0] >= z - 1e-9).then(|| p[i - 1][1]);
    }
    let (a, b) = (p[i - 1], p[i]);
    let s = (z - a[0]) / (b[0] - a[0]).max(1e-12);
    Some(a[1] + (b[1] - a[1]) * s)
}

/// Where an outline meets material.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub z: f64,
    /// Signed X of the contact.
    pub x: f64,
    /// Radial overlap at that slice (mm).
    pub depth: f64,
}

/// Turned material: radial intervals in thin slices along z.
#[derive(Clone, Debug, PartialEq)]
pub struct TurnStock2D {
    pub z0: f64,
    pub dz: f64,
    slices: Vec<Vec<[f64; 2]>>,
    /// Material cut since the last [`Self::take_cut`].
    cut: Vec<Vec<[f64; 2]>>,
}

impl TurnStock2D {
    pub fn new(p: &SpunProfile, dz: f64) -> TurnStock2D {
        let n = (((p.z_max - p.z_min) / dz) - 1e-6).ceil().max(1.0) as usize;
        let slices: Vec<Vec<[f64; 2]>> = (0..n)
            .map(|i| {
                let z = (p.z_min + (i as f64 + 0.5) * dz).min(p.z_max - 1e-6);
                let od = eval(&p.od_profile, z).unwrap_or(0.0);
                let id = eval(&p.id_profile, z).unwrap_or(0.0);
                if od > id {
                    vec![[id, od]]
                } else {
                    vec![]
                }
            })
            .collect();
        TurnStock2D {
            z0: p.z_min,
            dz,
            cut: vec![Vec::new(); slices.len()],
            slices,
        }
    }

    fn z(&self, i: usize) -> f64 {
        self.z0 + (i as f64 + 0.5) * self.dz
    }

    /// Call `f(slice, x_low, x_high)` for each slice the convex outline spans.
    fn spans(&self, o: &[[f64; 2]], mut f: impl FnMut(usize, f64, f64)) {
        let lo = o.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
        let hi = o.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
        let first = ((lo - self.z0) / self.dz - 0.5).ceil().max(0.0);
        let last = ((hi - self.z0) / self.dz - 0.5).floor();
        if first > last || last.is_nan() {
            return;
        }
        for i in first as usize..=(last as usize).min(self.slices.len().saturating_sub(1)) {
            let z = self.z(i);
            let (mut a, mut b) = (f64::INFINITY, f64::NEG_INFINITY);
            for (k, p) in o.iter().enumerate() {
                let q = o[(k + 1) % o.len()];
                if (p[0] - z) * (q[0] - z) <= 0.0 {
                    let (x0, x1) = if (q[0] - p[0]).abs() < 1e-12 {
                        (p[1], q[1])
                    } else {
                        let x = p[1] + (q[1] - p[1]) * (z - p[0]) / (q[0] - p[0]);
                        (x, x)
                    };
                    a = a.min(x0).min(x1);
                    b = b.max(x0).max(x1);
                }
            }
            if b > a {
                f(i, a, b);
            }
        }
    }

    /// Remove what the outline (in (z, signed x)) sweeps as the work turns.
    /// Returns the volume removed (mm³).
    pub fn carve(&mut self, o: &[[f64; 2]]) -> f64 {
        let mut todo = Vec::new();
        self.spans(o, |i, a, b| todo.push((i, a, b)));
        let mut vol = 0.0;
        for (i, a, b) in todo {
            let (r0, r1) = radial(a, b);
            let mut left = Vec::with_capacity(self.slices[i].len() + 1);
            for &[p, q] in &self.slices[i] {
                let (c0, c1) = (p.max(r0), q.min(r1));
                if c1 <= c0 {
                    left.push([p, q]);
                    continue;
                }
                vol += PI * (c1 * c1 - c0 * c0) * self.dz;
                self.cut[i].push([c0, c1]);
                if c0 - p > 1e-9 {
                    left.push([p, c0]);
                }
                if q - c1 > 1e-9 {
                    left.push([c1, q]);
                }
            }
            self.slices[i] = left;
        }
        vol
    }

    /// First place where the outline overlaps material by more than `tol`
    /// both radially and along z.
    pub fn hit(&self, o: &[[f64; 2]], tol: f64) -> Option<Hit> {
        let mut best: Option<Hit> = None;
        let (mut run, mut last) = (0usize, usize::MAX);
        let mut worst: Option<Hit> = None;
        self.spans(o, |i, a, b| {
            if best.is_some() {
                return;
            }
            let mut deepest: Option<Hit> = None;
            for &[p, q] in &self.slices[i] {
                for (lo, hi) in [(p, q), (-q, -p)] {
                    let (c0, c1) = (a.max(lo), b.min(hi));
                    if c1 - c0 > tol && deepest.is_none_or(|d| c1 - c0 > d.depth) {
                        deepest = Some(Hit {
                            z: self.z(i),
                            x: 0.5 * (c0 + c1),
                            depth: c1 - c0,
                        });
                    }
                }
            }
            let Some(h) = deepest else {
                run = 0;
                worst = None;
                return;
            };
            run = if last.wrapping_add(1) == i {
                run + 1
            } else {
                1
            };
            last = i;
            if worst.is_none_or(|w| h.depth > w.depth) {
                worst = Some(h);
            }
            if run as f64 * self.dz > tol + 1e-9 {
                best = worst;
            }
        });
        best
    }

    /// z range over which the outline meets any material.
    pub fn contact_range(&self, o: &[[f64; 2]]) -> Option<(f64, f64)> {
        let mut r: Option<(f64, f64)> = None;
        self.spans(o, |i, a, b| {
            let (r0, r1) = radial(a, b);
            if self.slices[i]
                .iter()
                .any(|s| s[1].min(r1) - s[0].max(r0) > 1e-3)
            {
                let z = self.z(i);
                r = Some(r.map_or((z, z), |(lo, hi)| (lo.min(z), hi.max(z))));
            }
        });
        r.map(|(a, b)| (a - 0.5 * self.dz, b + 0.5 * self.dz))
    }

    pub fn volume(&self) -> f64 {
        self.slices
            .iter()
            .flatten()
            .map(|s| PI * (s[1] * s[1] - s[0] * s[0]) * self.dz)
            .sum()
    }

    /// Largest radius of material in a z range, if there is any.
    pub fn max_radius(&self, z0: f64, z1: f64) -> Option<f64> {
        self.slices
            .iter()
            .enumerate()
            .filter(|(i, _)| (z0..=z1).contains(&self.z(*i)))
            .flat_map(|(_, s)| s.iter().map(|p| p[1]))
            .reduce(f64::max)
    }

    /// Largest radial thickness left outside (`od`) or inside a finished
    /// profile, as (z, thickness). Skins up to `skin` thick along z, such as
    /// the allowance on a shoulder, do not count by their height.
    pub fn leftover(&self, p: &SpunProfile, od: bool, skin: f64) -> (f64, f64) {
        let prof = if od { &p.od_profile } else { &p.id_profile };
        // The part's radius that shields most within `skin` of z.
        let near = |z: f64| -> Option<f64> {
            eval(prof, z)?;
            [z - skin, z, z + skin]
                .into_iter()
                .filter_map(|q| eval(prof, q))
                .chain(
                    prof.iter()
                        .filter(|q| (q[0] - z).abs() <= skin)
                        .map(|q| q[1]),
                )
                .reduce(if od { f64::max } else { f64::min })
        };
        let mut worst = (0.0, 0.0);
        for (i, s) in self.slices.iter().enumerate() {
            let z = self.z(i);
            let (Some(r), Some(first), Some(last)) = (near(z), s.first(), s.last()) else {
                continue;
            };
            let t = if od {
                last[1] - r
            } else if r > 0.0 {
                r - first[0]
            } else {
                continue;
            };
            if t > worst.1 {
                worst = (z, t);
            }
        }
        worst
    }

    /// Outer and inner profile of what is left.
    pub fn profile(&self) -> SpunProfile {
        // Ends that were cut away entirely are not part of it any more.
        let used = |s: &Vec<[f64; 2]>| !s.is_empty();
        let first = self.slices.iter().position(used).unwrap_or(0);
        let last = self.slices.iter().rposition(used).unwrap_or(0);
        let line = |f: &dyn Fn(&Vec<[f64; 2]>) -> f64| {
            let mut out: Vec<[f64; 2]> = Vec::new();
            let mut prev: Option<f64> = None;
            for (i, s) in self.slices.iter().enumerate().take(last + 1).skip(first) {
                let r = f(s);
                let (a, c) = (self.z0 + i as f64 * self.dz, self.z(i));
                match prev {
                    None => out.push([a, r]),
                    // A step steeper than about 80° is a shoulder.
                    Some(q) if (r - q).abs() > 6.0 * self.dz => out.extend([[a, q], [a, r]]),
                    _ => {}
                }
                out.push([c, r]);
                prev = Some(r);
            }
            if let Some(r) = prev {
                out.push([self.z0 + (last + 1) as f64 * self.dz, r]);
            }
            simplify(&out, 2e-3)
        };
        let od = line(&|s| s.last().map_or(0.0, |p| p[1]));
        let id = line(&|s| s.first().map_or(0.0, |p| p[0]));
        SpunProfile {
            z_min: self.z0 + first as f64 * self.dz,
            z_max: self.z0 + (last + 1) as f64 * self.dz,
            r_max: od.iter().map(|p| p[1]).fold(0.0, f64::max),
            id_profile: if id.iter().all(|p| p[1] == 0.0) {
                vec![]
            } else {
                id
            },
            od_profile: od,
        }
    }

    pub fn has_cut(&self) -> bool {
        self.cut.iter().any(|c| !c.is_empty())
    }

    /// Forget the recorded cuts and return them as a (z, r) test.
    pub fn take_cut(&mut self) -> impl Fn(f64, f64) -> bool {
        let n = self.cut.len();
        let cut = std::mem::replace(&mut self.cut, vec![Vec::new(); n]);
        let (z0, dz) = (self.z0, self.dz);
        move |z, r| {
            let i = ((z - z0) / dz).floor();
            i >= 0.0
                && cut
                    .get(i as usize)
                    .is_some_and(|c| c.iter().any(|s| r >= s[0] && r <= s[1]))
        }
    }

    /// Drop material that a voxel stock no longer has at any angle (after
    /// milling), so turning again does not expect it. `axis` is part zero in
    /// the voxel frame.
    pub fn shrink_to(&mut self, v: &Voxels, axis: Vec3) {
        let mut top = vec![0.0f64; v.n[2]];
        v.for_each(|p, k| {
            top[k] = top[k].max((p.x - axis.x).hypot(p.y - axis.y));
        });
        for i in 0..self.slices.len() {
            let k = ((self.z(i) + axis.z - v.origin.z) / v.res).floor();
            let r = if k < 0.0 {
                0.0
            } else {
                top.get(k as usize)
                    .copied()
                    .filter(|&r| r > 0.0)
                    .map_or(0.0, |r| r + v.res)
            };
            self.slices[i].retain_mut(|s| {
                s[1] = s[1].min(r);
                s[1] > s[0]
            });
        }
    }
}

/// Radii covered by signed x in [a, b] as the work turns.
fn radial(a: f64, b: f64) -> (f64, f64) {
    if a <= 0.0 && b >= 0.0 {
        (0.0, b.max(-a))
    } else {
        (a.abs().min(b.abs()), a.abs().max(b.abs()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Mesh;

    #[test]
    fn cylinder_radius_is_exact() {
        let m = Mesh::cylinder(Vec3::new(0.0, 0.0, -30.0), Vec3::Z, 12.5, 30.0, 48);
        let p = spun_profile(&[&m]).unwrap();
        assert_eq!(p.od_profile.len(), 2, "{p:?}");
        assert!(p.od_profile.iter().all(|q| (q[1] - 12.5).abs() < 1e-9));
        assert!(p.id_profile.is_empty());
        assert_eq!((p.z_min, p.z_max), (-30.0, 0.0));
    }

    #[test]
    fn boxes_spin_to_their_corners() {
        let m = Mesh::cuboid(Vec3::new(-3.0, -4.0, 0.0), Vec3::new(3.0, 4.0, 10.0));
        let p = spun_profile(&[&m]).unwrap();
        assert!((p.r_max - 5.0).abs() < 1e-9 && p.id_profile.is_empty());
        let x = spun_profile(&[&align_axis(&m, "X").unwrap()]).unwrap();
        assert!((x.z_min + 3.0).abs() < 1e-9 && (x.z_max - 3.0).abs() < 1e-9);
    }

    #[test]
    fn carving_is_exact_in_radius() {
        let mut s = TurnStock2D::new(&SpunProfile::bar(-20.0, 0.0, 10.0, 0.0), 0.05);
        let v0 = s.volume();
        let o = [[-10.0, 8.25], [1.0, 8.25], [1.0, 20.0], [-10.0, 20.0]];
        assert!(s.hit(&o, 0.05).is_some());
        let removed = s.carve(&o);
        let want = PI * (100.0 - 8.25 * 8.25) * 10.0;
        assert!((removed - want).abs() < 1e-6 * want, "{removed} vs {want}");
        assert!((v0 - s.volume() - removed).abs() < 1e-6);
        assert!(s.hit(&o, 0.0).is_none());
        let p = s.profile();
        assert!(p.od_profile.contains(&[0.0, 8.25]), "{p:?}");
        // A cut that only grazes the surface is not a hit.
        let graze = [[-5.0, 8.22], [-1.0, 8.22], [-1.0, 9.0], [-5.0, 9.0]];
        assert!(s.hit(&graze, 0.05).is_none() && s.hit(&graze, 0.01).is_some());
    }
}
