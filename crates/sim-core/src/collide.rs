//! A convex solid of eight corners against the terrain's prisms, by separating axes.
//!
//! Each triangle of the terrain is the top of a prism one metre deep. A prism's side is a way
//! out only where the triangle's edge is open (stands above the ground beyond it); elsewhere it
//! only separates.

use crate::math::{v3, V3};
use crate::terrain::{Terrain, Tri};

/// How far a prism reaches below the lowest corner of its triangle [m].
const DEPTH: f64 = 1.0;

/// The faces of a convex solid with eight corners, besides the four corners' positions.
///
/// `verts` are world positions: root corners then tip corners at one end of the width
/// (0..4: root -, root +, tip +, tip -), then the same at the other end (4..8).
#[derive(Clone, Copy)]
pub struct Solid {
    pub verts: [V3; 8],
    /// Outward normals of the two side walls (along the belt).
    pub side_n: [V3; 2],
    /// Outward normal of the tip face.
    pub tip_n: V3,
    /// Normal of the end faces across the width.
    pub width_n: V3,
}

/// The way out of one prism: direction to push the solid, the depth, and whether it is a side wall.
pub struct Hit {
    pub n: V3,
    pub depth: f64,
    pub wall: bool,
}

pub fn project(p: &[V3], a: V3) -> (f64, f64) {
    let (mut lo, mut hi) = (f64::MAX, f64::MIN);
    for v in p {
        let d = v.dot(a);
        lo = lo.min(d);
        hi = hi.max(d);
    }
    (lo, hi)
}

/// The six corners of a triangle's prism: its bottom, then its top.
pub fn prism_corners(t: &Tri) -> [V3; 6] {
    let z = t.zmin - DEPTH;
    let [a, b, c] = t.v;
    [v3(a.x, a.y, z), v3(b.x, b.y, z), v3(c.x, c.y, z), a, b, c]
}

/// The shallowest way to push `s` out of triangle `t`'s prism, or `None` if they do not touch.
///
/// The top and the solid's tip come first: a contact shallower than `skin` on either stays
/// there, even near an edge, so a graze cannot turn into a push against the belt.
pub fn solid_vs_prism(s: &Solid, t: &Tri, skin: f64) -> Option<Hit> {
    let prism = prism_corners(t);
    let verts = &s.verts;
    let depth = |a: V3| {
        let (lug_lo, _) = project(verts, a);
        let (_, prism_hi) = project(&prism, a);
        prism_hi - lug_lo
    };
    let mut best: Option<Hit> = None;
    // An axis the solid may leave along (`exit`), or one that only separates.
    let mut consider = |a: V3, wall: bool, margin: f64, exit: bool| -> bool {
        let d = depth(a);
        if d <= 0.0 {
            return false;
        }
        if exit && best.as_ref().map_or(true, |b| d + margin < b.depth) {
            best = Some(Hit { n: a, depth: d, wall });
        }
        true
    };
    if !consider(t.n, false, 0.0, true) || !consider(-s.tip_n, false, 0.0, true) {
        return None;
    }
    for k in 0..3 {
        if !consider(t.out[k], false, skin, t.open[k]) {
            return None;
        }
    }
    for a in s.side_n {
        if !consider(-a, true, skin, true) {
            return None;
        }
    }
    for a in [s.width_n, -s.width_n] {
        if !consider(a, false, skin, true) {
            return None;
        }
    }
    // Edge against edge: a solid edge across a prism edge, pointing away from the prism's centre.
    // A tip edge across the width counts too when the tip slopes (otherwise it is parallel to the
    // root edges across the width, whose axes the faces already cover).
    let (across_tip, across_root) = (verts[6] - verts[2], verts[4] - verts[0]);
    let sloped = across_tip.cross(across_root).len() > 1e-9 * across_tip.len() * across_root.len();
    let edges = [verts[1] - verts[0], verts[2] - verts[0], verts[3] - verts[1], across_tip];
    let centre = (prism[0] + prism[1] + prism[2] + prism[3] + prism[4] + prism[5]) * (1.0 / 6.0);
    let solid_c = (verts[0] + verts[7]) * 0.5;
    let away = |c: V3| {
        let l = c.len();
        (l >= 1e-6).then(|| {
            let a = c * (1.0 / l);
            if (solid_c - centre).dot(a) >= 0.0 { a } else { -a }
        })
    };
    for e in &edges[..if sloped { 4 } else { 3 }] {
        // Across the top's edges: a way out where the edge is open.
        for k in 0..3 {
            if let Some(a) = away(e.cross(t.v[(k + 1) % 3] - t.v[k])) {
                if !consider(a, false, skin * 2.0, t.open[k]) {
                    return None;
                }
            }
        }
        // Across the prism's upright edges: they only separate.
        if let Some(a) = away(e.cross(v3(0.0, 0.0, 1.0))) {
            if !consider(a, false, 0.0, false) {
                return None;
            }
        }
    }
    best
}

/// Axis-aligned bounds of the corners: (x min, x max, y min, y max, z min).
pub fn bounds(verts: &[V3; 8]) -> (f64, f64, f64, f64, f64) {
    let (mut x0, mut x1, mut y0, mut y1, mut z0) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN, f64::MAX);
    for v in verts {
        x0 = x0.min(v.x);
        x1 = x1.max(v.x);
        y0 = y0.min(v.y);
        y1 = y1.max(v.y);
        z0 = z0.min(v.z);
    }
    (x0, x1, y0, y1, z0)
}

/// Contact points of a solid against every prism under it: (point, push direction, depth, wall).
/// `near` is scratch space for the triangles looked at.
///
/// With `corners_in` the corners of each triangle that lie inside the solid are added too, so a
/// step's edge pressing into a lug's side wall gives a point at the edge.
pub fn solid_hits(s: &Solid, terrain: &impl Terrain, skin: f64, corners_in: bool, near: &mut Vec<u32>, out: &mut Vec<(V3, V3, f64, bool)>) {
    let (x0, x1, y0, y1, z0) = bounds(&s.verts);
    terrain.tris_in((x0, y0), (x1, y1), near);
    for &k in near.iter() {
        let t = terrain.tri(k);
        if z0 >= t.zmax {
            continue;
        }
        let Some(hit) = solid_vs_prism(s, t, skin) else { continue };
        let (_, prism_hi) = project(&prism_corners(t), hit.n);
        let mut any = false;
        for v in s.verts.iter() {
            let pen = prism_hi - v.dot(hit.n);
            if pen > 0.0 && t.contains(v.x, v.y) && v.z <= t.height(v.x, v.y) {
                out.push((*v, hit.n, pen.min(hit.depth), hit.wall));
                any = true;
            }
        }
        if corners_in {
            let (solid_lo, _) = project(&s.verts, hit.n);
            let (wa, wb) = (s.verts[0].dot(s.width_n), s.verts[4].dot(s.width_n));
            for v in t.v.iter() {
                let wv = v.dot(s.width_n);
                let within = (*v - s.verts[2]).dot(s.tip_n) <= 0.0 && (*v - s.verts[1]).dot(s.side_n[0]) <= 0.0 && (*v - s.verts[0]).dot(s.side_n[1]) <= 0.0 && wv >= wa.min(wb) && wv <= wa.max(wb);
                if within {
                    let pen = v.dot(hit.n) - solid_lo;
                    if pen > 0.0 {
                        out.push((*v, hit.n, pen.min(hit.depth), hit.wall));
                        any = true;
                    }
                }
            }
        }
        if !any {
            let (qx, qy) = ((x0.max(t.lo.0) + x1.min(t.hi.0)) / 2.0, (y0.max(t.lo.1) + y1.min(t.hi.1)) / 2.0);
            let top = t.height(qx, qy);
            let q = v3(qx, qy, if corners_in { (z0 + top) / 2.0 } else { top });
            out.push((q, hit.n, hit.depth, hit.wall));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain::tests::square;
    use crate::terrain::TerrainMesh;

    /// A lug piece whose top slopes across the width: ground under the low end only touches it
    /// once it reaches the sloping top, and pushes along the tilted tip normal, not straight up.
    #[test]
    fn sloped_top_meets_the_ground_where_it_is() {
        // Lug upside down over the ground (tip facing -z), width along y from 0 to 0.075,
        // height 0.02 at y = 0.075 falling to 0.005 at y = 0. Root at z = 0.03.
        let (b, h0, h1) = (0.02, 0.005, 0.02);
        let v = |x: f64, y: f64, h: f64| v3(x, y, 0.03 - h);
        let verts = [v(-b, 0.0, 0.0), v(b, 0.0, 0.0), v(b, 0.0, h0), v(-b, 0.0, h0), v(-b, 0.075, 0.0), v(b, 0.075, 0.0), v(b, 0.075, h1), v(-b, 0.075, h1)];
        let s = (h1 - h0) / 0.075;
        let l = (1.0 + s * s).sqrt();
        let solid = Solid { verts, side_n: [v3(1.0, 0.0, 0.0), v3(-1.0, 0.0, 0.0)], tip_n: v3(0.0, -s / l, -1.0 / l), width_n: v3(0.0, 1.0, 0.0) };
        let (mut out, mut near) = (vec![], vec![]);
        // Flat ground at z = 0.012: the high end (lowest point z = 0.01) is in by 2 mm, the low end
        // (z = 0.025) is clear. The contact must be at the high end.
        let g = TerrainMesh::new(square(-1.0, -1.0, 1.0, 1.0, 0.012));
        solid_hits(&solid, &g, 0.001, true, &mut near, &mut out);
        assert!(!out.is_empty());
        for &(p, _, d, _) in &out {
            assert!(p.y > 0.05, "contact at y {} should be near the high end", p.y);
            assert!(d <= 0.0021, "depth {d}");
        }
    }

    /// A box pressed against a step's face from the front is pushed back, not up onto the step.
    #[test]
    fn a_box_against_a_step_is_pushed_back() {
        let mut t = vec![];
        t.extend(square(-1.0, -1.0, 0.0, 1.0, 0.0));
        t.extend(square(0.0, -1.0, 1.0, 1.0, 0.2));
        let g = TerrainMesh::new(t);
        let c = |x: f64, y: f64, z: f64| v3(x, y, z);
        // A 0.1 m box, its front 5 mm into the step, its bottom at 0.05 m.
        let (x0, x1, y0, y1, z0, z1) = (-0.095, 0.005, -0.05, 0.05, 0.05, 0.15);
        let verts = [c(x0, y0, z1), c(x1, y0, z1), c(x1, y0, z0), c(x0, y0, z0), c(x0, y1, z1), c(x1, y1, z1), c(x1, y1, z0), c(x0, y1, z0)];
        let solid = Solid { verts, side_n: [v3(1.0, 0.0, 0.0), v3(-1.0, 0.0, 0.0)], tip_n: v3(0.0, 0.0, -1.0), width_n: v3(0.0, 1.0, 0.0) };
        let (mut out, mut near) = (vec![], vec![]);
        solid_hits(&solid, &g, 0.003, false, &mut near, &mut out);
        assert!(!out.is_empty());
        for &(_, n, d, _) in &out {
            assert!(n.x < -0.99 && (d - 0.005).abs() < 1e-9, "pushed {n:?} by {d}");
        }
    }
}
