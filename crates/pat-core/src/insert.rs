//! Turning inserts and their holders as 2D outlines.
//!
//! Planning and verification share one description of each turning tool, a set
//! of convex outlines around the **control point**: the corner where the lines
//! tangent to the nose along Z and along X meet (the "imaginary tip" that lathe
//! offsets are measured to). With that reference, turning a cylinder puts the
//! control point at the cylinder's radius and facing puts it at the face.
//! Grooving tools are referenced at the blade corner nearest the chuck, and
//! threading tools at the centre of the point.
//!
//! Outlines use tool coordinates (u, v): v points away from the surface being
//! cut, and the tool feeds toward -u. [`Insert::to_zx`] maps them to machine
//! directions for outside, inside and face tools of either hand.
//!
//! Angles follow ISO 3002: the entering angle κ lies between the feed
//! direction and the cutting edge, and the trailing edge follows after the
//! insert's included angle. The gap left under the trailing edge is what
//! limits how steeply a tool can follow a profile down behind a shoulder.

use crate::collision::Outline;
use crate::geom::Mesh;
use crate::math::Vec3;
use serde::{Deserialize, Serialize};

/// Turning insert and holder data. Anything left out is taken from
/// `iso_code` (e.g. "CNMG 120408") when given, then from typical values.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TurningInsertDef {
    pub iso_code: Option<String>,
    /// ISO shape letter (C, D, V, T, W, S, R), "groove" or "thread".
    pub shape: Option<String>,
    #[serde(alias = "nose_radius_mm")]
    pub nose_radius: Option<f64>,
    pub entering_angle_deg: Option<f64>,
    /// Clearance angle of the insert's flank (ISO letter 2: N = 0, C = 7, …).
    pub relief_angle_deg: Option<f64>,
    pub inscribed_circle_mm: Option<f64>,
    pub thickness_mm: Option<f64>,
    pub groove_width_mm: Option<f64>,
    pub thread_pitch_mm: Option<f64>,
    pub thread_profile_deg: Option<f64>,
    /// "R" cuts toward the chuck (-Z), "L" away from it, "N" is neutral.
    pub hand: Option<String>,
    /// Boring bar or internal threading / grooving tool.
    pub internal: bool,
    /// Grooving tool that plunges along Z into a face.
    pub face: bool,
    pub min_bore_diameter_mm: Option<f64>,
    /// Shank width of an external tool, bar diameter of an internal one.
    pub shank_width_mm: Option<f64>,
    pub shank_height_mm: Option<f64>,
    pub included_angle_deg: Option<f64>,
    pub cutting_edge_length_mm: Option<f64>,
    pub max_groove_depth_mm: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Side {
    Od,
    Id,
    Face,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum InsertKind {
    /// Turning, facing and boring inserts.
    General,
    Groove,
    Thread,
}

/// A turning tool with its dimensions resolved and outlines built.
#[derive(Clone, Debug)]
pub struct Insert {
    pub kind: InsertKind,
    pub side: Side,
    /// +1 for right-hand and neutral tools, -1 for left-hand.
    pub hand: f64,
    pub nose_radius: f64,
    /// Blade width (grooving).
    pub width: f64,
    /// Depth the blade or insert can reach below the holder.
    pub reach: f64,
    /// Steepest descent behind a shoulder that the trailing edge follows
    /// (degrees from the Z axis).
    pub trailing_angle_deg: f64,
    pub thread_pitch: Option<f64>,
    pub thread_profile_deg: f64,
    /// Smallest bore diameter the tool enters (internal tools).
    pub min_bore: Option<f64>,
    /// Radial room an internal tool needs from its tip to the back of the bar.
    pub bar_depth: f64,
    /// Cutting outline in (u, v).
    pub cut: Outline,
    /// Holder outlines in (u, v).
    pub holder: Vec<Outline>,
    shank_height: f64,
}

/// (shape letter, clearance angle, edge length, thickness, nose radius).
fn parse_iso(code: &str) -> Option<(char, Option<f64>, f64, f64, f64)> {
    let c: String = code
        .chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .collect::<String>()
        .to_ascii_uppercase();
    let letters: Vec<char> = c.chars().take(4).collect();
    if letters.len() < 4 || !letters.iter().all(|c| c.is_ascii_alphabetic()) {
        return None;
    }
    let relief = match letters[1] {
        'N' => Some(0.0),
        'A' => Some(3.0),
        'B' => Some(5.0),
        'C' => Some(7.0),
        'P' => Some(11.0),
        'D' => Some(15.0),
        'E' => Some(20.0),
        'F' => Some(25.0),
        'G' => Some(30.0),
        _ => None,
    };
    // Metric size: edge length (2), thickness (2, "T3" = 3.97), nose (2).
    let size: Vec<char> = c.chars().skip(4).take(6).collect();
    if size.len() < 6 {
        return None;
    }
    let num = |a: usize| {
        size[a..a + 2]
            .iter()
            .collect::<String>()
            .parse::<f64>()
            .ok()
    };
    let thickness = if size[2] == 'T' {
        size[3].to_digit(10)? as f64 + 0.97
    } else {
        num(2)? + 0.76
    };
    Some((letters[0], relief, num(0)?, thickness, num(4)? / 10.0))
}

fn positive(v: Option<f64>, name: &str) -> Result<Option<f64>, String> {
    match v {
        Some(x) if !x.is_finite() || x < 0.0 => Err(format!("turning.{name} must not be negative")),
        Some(0.0) => Ok(None),
        v => Ok(v),
    }
}

fn rect(u0: f64, v0: f64, u1: f64, v1: f64) -> Outline {
    vec![[u0, v0], [u1, v0], [u1, v1], [u0, v1]]
}

fn arc(out: &mut Outline, c: [f64; 2], r: f64, a0: f64, a1: f64) {
    use std::f64::consts::FRAC_PI_2;
    let n = ((a1 - a0).abs() / 5f64.to_radians()).ceil().max(1.0) as usize;
    let mut at: Vec<f64> = (0..=n)
        .map(|i| a0 + (a1 - a0) * i as f64 / n as f64)
        .collect();
    // The points furthest along each direction set the size that is cut.
    at.extend(
        (0..=8)
            .map(|k| f64::from(k) * FRAC_PI_2)
            .filter(|a| *a > a0 + 1e-6 && *a < a1 - 1e-6),
    );
    at.sort_by(f64::total_cmp);
    for a in at {
        out.push([c[0] + r * a.cos(), c[1] + r * a.sin()]);
    }
}

impl Insert {
    pub fn new(d: &TurningInsertDef, gauge_length: f64) -> Result<Insert, String> {
        let iso = d.iso_code.as_deref().and_then(parse_iso);
        let shape = d
            .shape
            .clone()
            .filter(|s| !s.trim().is_empty())
            .or_else(|| iso.map(|i| i.0.to_string()))
            .or_else(|| d.groove_width_mm.map(|_| "groove".into()))
            .or_else(|| d.thread_pitch_mm.map(|_| "thread".into()))
            .unwrap_or_else(|| "C".into())
            .trim()
            .to_ascii_uppercase();
        let kind = if shape.starts_with("GROOV") || shape.starts_with("PART") {
            InsertKind::Groove
        } else if shape.starts_with("THREAD") {
            InsertKind::Thread
        } else {
            InsertKind::General
        };
        let side = match (d.face, d.internal) {
            (true, _) if kind == InsertKind::Groove => Side::Face,
            (true, _) => return Err("turning.face applies to grooving tools only".into()),
            (_, true) => Side::Id,
            _ => Side::Od,
        };
        let hand = match d.hand.as_deref().map(str::trim) {
            None | Some("" | "R" | "r" | "N" | "n" | "right" | "neutral") => 1.0,
            Some("L" | "l" | "left") => -1.0,
            Some(h) => return Err(format!("turning.hand must be R, L or N, not '{h}'")),
        };
        let nose = match d.nose_radius {
            Some(r) if r.is_finite() && r >= 0.0 => r,
            Some(_) => return Err("turning.nose_radius must not be negative".into()),
            None => iso.map_or(
                match kind {
                    InsertKind::General => 0.8,
                    InsertKind::Groove => 0.2,
                    InsertKind::Thread => 0.0,
                },
                |i| i.4,
            ),
        };
        let internal = side == Side::Id;
        let min_bore = positive(d.min_bore_diameter_mm, "min_bore_diameter_mm")?;
        let shank = positive(d.shank_width_mm, "shank_width_mm")?.unwrap_or(if internal {
            min_bore.map_or(12.0, |b| b * 0.75)
        } else {
            20.0
        });
        let top = gauge_length;
        let mut ins = Insert {
            kind,
            side,
            hand,
            nose_radius: nose,
            width: 0.0,
            reach: 0.0,
            trailing_angle_deg: 0.0,
            thread_pitch: positive(d.thread_pitch_mm, "thread_pitch_mm")?,
            thread_profile_deg: positive(d.thread_profile_deg, "thread_profile_deg")?
                .unwrap_or(60.0),
            min_bore,
            bar_depth: 0.0,
            cut: Vec::new(),
            holder: Vec::new(),
            shank_height: positive(d.shank_height_mm, "shank_height_mm")?.unwrap_or(shank),
        };
        // Bars lie along +u; shanks of other tools stand along +v.
        let body = |u0: f64, v0: f64| {
            if internal {
                rect(u0, v0, top.max(u0 + 1.0), v0 + shank)
            } else {
                rect(u0, v0, u0 + shank, top.max(v0 + 1.0))
            }
        };
        match kind {
            InsertKind::General => ins.general(d, &shape, iso, shank, top)?,
            InsertKind::Groove => {
                let w = positive(d.groove_width_mm, "groove_width_mm")?.unwrap_or(3.0);
                let e = nose.min(w * 0.45);
                let deep = positive(d.max_groove_depth_mm, "max_groove_depth_mm")?
                    .unwrap_or(if internal { 1.5 * w } else { 6.0 * w });
                let tip = deep.min(w.max(2.0 * e));
                let mut o = Vec::new();
                use std::f64::consts::{FRAC_PI_2, PI};
                arc(&mut o, [e, e], e, PI, 3.0 * FRAC_PI_2);
                arc(&mut o, [w - e, e], e, 3.0 * FRAC_PI_2, 2.0 * PI);
                o.push([w, tip]);
                o.push([0.0, tip]);
                ins.nose_radius = e;
                ins.width = w;
                ins.reach = deep;
                ins.cut = o;
                // The blade is relieved behind its cutting tip.
                let rel = (0.05 * w).min(0.15);
                if deep > tip {
                    ins.holder.push(rect(rel, tip * 0.9, w - rel, deep));
                }
                ins.holder.push(body(rel, deep));
                ins.bar_depth = deep + shank;
            }
            InsertKind::Thread => {
                let p = ins.thread_pitch.unwrap_or(1.5);
                let (half, h) = ((ins.thread_profile_deg / 2.0).to_radians(), 1.5 * p);
                let flat = if nose > 0.0 { nose } else { p / 8.0 };
                let w = flat / 2.0 + h * half.tan();
                ins.cut = vec![[-flat / 2.0, 0.0], [flat / 2.0, 0.0], [w, h], [-w, h]];
                let clear = h + 1.0;
                ins.reach = clear;
                let u0 = if internal { -w } else { -(w + 1.0).max(3.0) };
                ins.holder.push(body(u0, clear));
                ins.bar_depth = clear + shank;
            }
        }
        if let Some(r) = heel_radius(d, iso.and_then(|i| i.1), iso.map(|i| i.3)) {
            if internal {
                ins.min_bore = Some(ins.min_bore.unwrap_or(0.0).max(2.0 * r));
            }
        }
        if internal {
            ins.min_bore = Some(ins.min_bore.unwrap_or(0.0).max(ins.bar_depth));
        }
        Ok(ins)
    }

    fn general(
        &mut self,
        d: &TurningInsertDef,
        shape: &str,
        iso: Option<(char, Option<f64>, f64, f64, f64)>,
        shank: f64,
        top: f64,
    ) -> Result<(), String> {
        let (kappa0, theta0): (f64, f64) = match shape.chars().next() {
            Some('C') => (95.0, 80.0),
            Some('D') => (93.0, 55.0),
            Some('V') => (93.0, 35.0),
            Some('T') => (91.0, 60.0),
            Some('W') => (95.0, 80.0),
            Some('S') => (75.0, 90.0),
            Some('R') => (90.0, 90.0),
            _ => {
                return Err(format!(
                    "unknown insert shape '{shape}' (use C, D, V, T, W, S, R, groove or thread)"
                ))
            }
        };
        let round = shape.starts_with('R');
        let theta = positive(d.included_angle_deg, "included_angle_deg")?
            .filter(|_| !round)
            .unwrap_or(theta0);
        let kappa = positive(d.entering_angle_deg, "entering_angle_deg")?
            .filter(|_| !round)
            .unwrap_or(kappa0);
        if !(10.0..=150.0).contains(&kappa) || !(10.0..=120.0).contains(&theta) {
            return Err(format!(
                "entering angle {kappa}° with included angle {theta}° is not a turning tool"
            ));
        }
        if kappa + theta > 180.0 {
            return Err(format!(
                "entering angle {kappa}° plus included angle {theta}° exceeds 180°, so the trailing edge would rub the finished surface"
            ));
        }
        let ic = positive(d.inscribed_circle_mm, "inscribed_circle_mm")?;
        let edge = positive(d.cutting_edge_length_mm, "cutting_edge_length_mm")?
            .or_else(|| ic.map(|ic| ic / theta.to_radians().sin()))
            .or_else(|| iso.map(|i| i.2))
            .unwrap_or(12.0);
        let (k, t) = (kappa.to_radians(), (kappa + theta).to_radians());
        let (h0, u0);
        if round {
            let r = ic.unwrap_or(edge) / 2.0;
            self.nose_radius = r;
            arc(&mut self.cut, [r, r], r, 0.0, 355f64.to_radians());
            self.trailing_angle_deg = 45.0;
            (h0, u0) = (1.6 * r, 0.6 * r);
        } else {
            let e = self.nose_radius;
            if edge < 2.5 * e {
                return Err(format!(
                    "nose radius {e} mm is too large for a {edge:.1} mm edge"
                ));
            }
            // Edge directions and the nose tangent points they leave from.
            let (dl, dt) = ([-k.cos(), k.sin()], [-t.cos(), t.sin()]);
            let (al, at) = ((-k.cos()).atan2(-k.sin()), t.cos().atan2(t.sin()));
            let tau = std::f64::consts::TAU;
            let (al, at) = (al.rem_euclid(tau), at.rem_euclid(tau));
            let at = if at < al { at + tau } else { at };
            let mut o = Vec::new();
            arc(&mut o, [e, e], e, al, at);
            let (a, b) = (o[0], *o.last().unwrap());
            o.push([b[0] + dt[0] * edge, b[1] + dt[1] * edge]);
            o.push([a[0] + (dl[0] + dt[0]) * edge, a[1] + (dl[1] + dt[1]) * edge]);
            o.push([a[0] + dl[0] * edge, a[1] + dl[1] * edge]);
            self.cut = o;
            self.trailing_angle_deg = 180.0 - kappa - theta;
            (h0, u0) = (0.6 * edge * k.sin(), 0.5 - 0.6 * edge * k.cos());
        }
        self.reach = h0;
        let slope = self.trailing_angle_deg.to_radians().tan();
        if self.side == Side::Id {
            // Bars for small bores carry the insert with little overhang.
            let p = h0.min(0.25 * shank).max(1.0);
            self.reach = p;
            self.bar_depth = p + shank;
            self.holder
                .push(rect(u0.max(0.5), p, top.max(u0 + 1.0), p + shank));
        } else {
            let u1 = u0 + shank;
            let back = h0.max(u1 * slope + 0.5);
            let top = top.max(back + 1.0);
            self.holder
                .push(vec![[u0, h0], [u1, back], [u1, top], [u0, top]]);
        }
        Ok(())
    }

    /// Tool coordinates to (z, x) offsets from the control point.
    pub fn to_zx(&self, p: [f64; 2]) -> [f64; 2] {
        match self.side {
            Side::Od => [self.hand * p[0], p[1]],
            Side::Id => [self.hand * p[0], -p[1]],
            Side::Face => [p[1], p[0]],
        }
    }

    pub fn outline_zx(&self, o: &[[f64; 2]]) -> Outline {
        o.iter().map(|&p| self.to_zx(p)).collect()
    }

    /// Holder solid around the tip, in base-frame directions.
    pub fn holder_mesh(&self) -> Mesh {
        let mut out = Mesh::default();
        for o in &self.holder {
            let zx = self.outline_zx(o);
            let n = zx.len() as u32;
            let mut m = Mesh::default();
            for y in [-self.shank_height, 0.0] {
                m.vertices
                    .extend(zx.iter().map(|p| Vec3::new(p[1], y, p[0])));
            }
            for i in 1..n - 1 {
                m.triangles.push([0, i, i + 1]);
                m.triangles.push([n, n + i + 1, n + i]);
            }
            for i in 0..n {
                let j = (i + 1) % n;
                m.triangles.push([i, n + i, n + j]);
                m.triangles.push([i, n + j, j]);
            }
            out.append(&m);
        }
        out
    }
}

/// Smallest bore radius in which the insert's flank clears the wall below
/// the cutting edge: the heel sits `thickness` below centre and is set back
/// by the clearance angle.
fn heel_radius(d: &TurningInsertDef, relief: Option<f64>, thickness: Option<f64>) -> Option<f64> {
    let a = d.relief_angle_deg.or(relief)?;
    let s = d.thickness_mm.or(thickness)?;
    // Inserts without clearance are seated at about 6° negative rake.
    let t = if a > 0.0 { a } else { 6.0 }.to_radians().tan();
    (s > 0.0).then(|| s * (1.0 + t * t) / (2.0 * t))
}

/// Convex hull (counter-clockwise, no repeated points).
pub fn hull(points: &[[f64; 2]]) -> Outline {
    let mut p = points.to_vec();
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    p.dedup();
    if p.len() < 3 {
        return p;
    }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut half = |rev: bool| {
        if rev {
            p.reverse();
        }
        let mut h: Outline = Vec::new();
        for &q in &p {
            while h.len() >= 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
                h.pop();
            }
            h.push(q);
        }
        h.pop();
        h
    };
    let mut lower = half(false);
    lower.extend(half(true));
    lower
}

/// Area swept by a convex outline moved from `a` to `b` (both (z, x)).
pub fn swept(o: &[[f64; 2]], a: [f64; 2], b: [f64; 2]) -> Outline {
    let mut pts = Vec::with_capacity(o.len() * 2);
    for p in o {
        pts.push([p[0] + a[0], p[1] + a[1]]);
        pts.push([p[0] + b[0], p[1] + b[1]]);
    }
    hull(&pts)
}

/// Lower boundary of a convex outline, by increasing u.
pub fn lower_chain(o: &[[f64; 2]]) -> Outline {
    let h = hull(o);
    // `hull` starts at the leftmost-lowest point and runs along the bottom.
    let last = (0..h.len())
        .max_by(|&i, &j| {
            h[i][0]
                .total_cmp(&h[j][0])
                .then(h[j][1].total_cmp(&h[i][1]))
        })
        .unwrap_or(0);
    let mut c = h[..=last].to_vec();
    // Upright sides belong to neither end, even when rounding tilts them.
    while c.len() > 1 && c[1][0] - c[0][0] < 1e-9 && c[1][1] <= c[0][1] {
        c.remove(0);
    }
    while c.len() > 1 && c[c.len() - 1][0] - c[c.len() - 2][0] < 1e-9 {
        c.pop();
    }
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cnmg() -> TurningInsertDef {
        TurningInsertDef {
            iso_code: Some("CNMG 120408".into()),
            ..Default::default()
        }
    }

    #[test]
    fn iso_code_fills_in_the_geometry() {
        let i = Insert::new(&cnmg(), 40.0).unwrap();
        assert_eq!(i.nose_radius, 0.8);
        assert!((i.trailing_angle_deg - 5.0).abs() < 1e-9);
        // The control point is the corner of the nose's tangent box.
        let min = |k: usize| i.cut.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min);
        assert!(min(0).abs() < 1e-3 && min(1).abs() < 1e-3, "{:?}", i.cut);
        // The holder stays behind the leading edge and above the work.
        assert!(i.holder[0].iter().all(|p| p[0] > 0.0 && p[1] > 1.0));
        let ccmt = TurningInsertDef {
            iso_code: Some("CCMT 09T304".into()),
            internal: true,
            shank_width_mm: Some(12.0),
            ..Default::default()
        };
        let b = Insert::new(&ccmt, 100.0).unwrap();
        assert_eq!((b.nose_radius, b.side), (0.4, Side::Id));
        assert!(b.min_bore.unwrap() > 12.0);
    }

    #[test]
    fn impossible_tools_are_refused() {
        let bad = TurningInsertDef {
            shape: Some("C".into()),
            entering_angle_deg: Some(107.5),
            ..Default::default()
        };
        assert!(Insert::new(&bad, 40.0)
            .unwrap_err()
            .contains("trailing edge"));
        let unknown = TurningInsertDef {
            shape: Some("Q".into()),
            ..Default::default()
        };
        assert!(Insert::new(&unknown, 40.0).is_err());
    }

    #[test]
    fn hulls_and_chains() {
        let sq = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [0.5, 0.5]];
        assert_eq!(hull(&sq).len(), 4);
        assert_eq!(lower_chain(&sq), vec![[0.0, 0.0], [1.0, 0.0]]);
        assert_eq!(swept(&sq, [0.0, 0.0], [2.0, 2.0]).len(), 6);
    }
}
