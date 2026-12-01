//! The terrain: a surface of triangles, seen from above.
//!
//! Only the triangles that face up count: each is the top of a prism that reaches down below it,
//! so the ground is everything under the highest triangle at each (x, y). Walls are not stored;
//! where a triangle's edge stands above the ground beyond it, that edge is open and the prism's
//! side there is a wall. Triangles facing down or standing upright are left out, so a closed
//! mesh (an STL of a box) gives its top. There is nothing beyond the triangles: a robot that
//! leaves them falls.
//!
//! Contact generators depend on the [`Terrain`] trait, not on how the triangles are stored.

use crate::math::{v3, V3};

/// An edge is open where it stands more than this above the ground just beyond it [m].
const MEET: f64 = 1e-6;
/// How far beyond an edge the ground is looked at [m].
const BEYOND: f64 = 1e-7;
/// A point this close to a triangle's edge, or closer, is on the triangle [m].
const ON: f64 = 1e-9;
/// Spacing of the sample points along the open edges [m].
const EDGE_SAMPLE: f64 = 0.025;
/// The farthest a point under a top looks for a wall to leave by [m].
const MAX_SIDE: f64 = 0.5;

/// A triangle facing up, and what the contacts need of it.
#[derive(Clone, Debug)]
pub struct Tri {
    /// Corners, anticlockwise seen from above.
    pub v: [V3; 3],
    /// Unit normal, up (z > 0).
    pub n: V3,
    /// Edge k (from corner k to the next) stands above the ground beyond it somewhere.
    pub open: [bool; 3],
    /// Outward horizontal unit normal of edge k.
    pub out: [V3; 3],
    /// (x min, y min), (x max, y max).
    pub lo: (f64, f64),
    pub hi: (f64, f64),
    pub zmin: f64,
    pub zmax: f64,
}

impl Tri {
    /// The triangle if it faces up; `None` if it faces down, stands upright or has no area.
    fn new(v: [V3; 3]) -> Option<Tri> {
        let c = (v[1] - v[0]).cross(v[2] - v[0]);
        let l = c.len();
        if !(l > 0.0) || c.z <= 1e-3 * l {
            return None;
        }
        let out = [0, 1, 2].map(|k| {
            let e = v[(k + 1) % 3] - v[k];
            let h = e.x.hypot(e.y);
            v3(e.y / h, -e.x / h, 0.0)
        });
        let (xs, ys, zs) = (v.map(|p| p.x), v.map(|p| p.y), v.map(|p| p.z));
        let min = |a: [f64; 3]| a[0].min(a[1]).min(a[2]);
        let max = |a: [f64; 3]| a[0].max(a[1]).max(a[2]);
        Some(Tri { v, n: c * (1.0 / l), open: [false; 3], out, lo: (min(xs), min(ys)), hi: (max(xs), max(ys)), zmin: min(zs), zmax: max(zs) })
    }

    /// Height of the triangle's plane at (x, y).
    pub fn height(&self, x: f64, y: f64) -> f64 {
        let (a, n) = (self.v[0], self.n);
        a.z - (n.x * (x - a.x) + n.y * (y - a.y)) / n.z
    }

    /// Whether (x, y) is on the triangle seen from above, edges included.
    pub fn contains(&self, x: f64, y: f64) -> bool {
        (0..3).all(|k| (x - self.v[k].x) * self.out[k].x + (y - self.v[k].y) * self.out[k].y <= ON)
    }
}

/// The triangles that touch each square of a grid over the terrain, to find them quickly.
#[derive(Clone, Debug)]
struct Bins {
    x0: f64,
    y0: f64,
    size: f64,
    nx: usize,
    ny: usize,
    cells: Vec<Vec<u32>>,
}

impl Bins {
    fn new(tris: &[Tri]) -> Bins {
        let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
        for t in tris {
            lo = (lo.0.min(t.lo.0), lo.1.min(t.lo.1));
            hi = (hi.0.max(t.hi.0), hi.1.max(t.hi.1));
        }
        if tris.is_empty() {
            (lo, hi) = ((0.0, 0.0), (0.0, 0.0));
        }
        // About two triangles to a square, and squares no smaller than 0.1 m.
        let area = (hi.0 - lo.0).max(0.1) * (hi.1 - lo.1).max(0.1);
        let size = (area / (2.0 * tris.len().max(1) as f64)).sqrt().max(0.1);
        let nx = ((hi.0 - lo.0) / size).floor() as usize + 1;
        let ny = ((hi.1 - lo.1) / size).floor() as usize + 1;
        let mut b = Bins { x0: lo.0, y0: lo.1, size, nx, ny, cells: vec![vec![]; nx * ny] };
        for (k, t) in tris.iter().enumerate() {
            let (i0, i1, j0, j1) = b.range(t.lo, t.hi);
            for i in i0..=i1 {
                for j in j0..=j1 {
                    b.cells[i * ny + j].push(k as u32);
                }
            }
        }
        b
    }

    /// The squares under a box, clamped to the grid.
    fn range(&self, lo: (f64, f64), hi: (f64, f64)) -> (usize, usize, usize, usize) {
        let at = |v: f64, v0: f64, n: usize| (((v - v0) / self.size).floor().max(0.0) as usize).min(n - 1);
        (at(lo.0, self.x0, self.nx), at(hi.0, self.x0, self.nx), at(lo.1, self.y0, self.ny), at(hi.1, self.y0, self.ny))
    }

    fn at(&self, x: f64, y: f64) -> &[u32] {
        let (i, _, j, _) = self.range((x, y), (x, y));
        &self.cells[i * self.ny + j]
    }
}

/// The terrain, seen from the contact generators.
pub trait Terrain: Sync {
    /// Triangle `k`.
    fn tri(&self, k: u32) -> &Tri;
    /// The triangles whose bounds meet the box from `lo` to `hi` (x, y), each once, in order.
    fn tris_in(&self, lo: (f64, f64), hi: (f64, f64), out: &mut Vec<u32>);
    /// Height of the top at (x, y): the highest triangle there, or minus infinity where there is none.
    fn height(&self, x: f64, y: f64) -> f64;
    /// If `p` is under the top: (depth, outward normal), out through the top or the nearest wall.
    /// A point less than `skin` under a top is on the top, even near a wall.
    fn inside(&self, p: V3, skin: f64) -> Option<(f64, V3)>;
    /// Sample points along the open edges, sorted by x.
    fn edges(&self) -> &[V3];
}

/// The terrain as triangles, with the open edges found.
#[derive(Clone, Debug)]
pub struct TerrainMesh {
    tris: Vec<Tri>,
    bins: Bins,
    edges: Vec<V3>,
}

impl TerrainMesh {
    /// The terrain made of these triangles; those that do not face up are left out. The corners
    /// of a triangle facing up go anticlockwise seen from above.
    pub fn new(triangles: impl IntoIterator<Item = [V3; 3]>) -> TerrainMesh {
        let tris: Vec<Tri> = triangles.into_iter().filter_map(Tri::new).collect();
        let bins = Bins::new(&tris);
        let mut m = TerrainMesh { tris, bins, edges: vec![] };
        m.find_open();
        m
    }

    /// Level ground at height 0, 100 m square, centred on the origin.
    pub fn flat() -> TerrainMesh {
        let c = |x: f64, y: f64| v3(x, y, 0.0);
        TerrainMesh::new([[c(-50.0, -50.0), c(50.0, -50.0), c(50.0, 50.0)], [c(-50.0, -50.0), c(50.0, 50.0), c(-50.0, 50.0)]])
    }

    pub fn tris(&self) -> &[Tri] {
        &self.tris
    }

    /// The highest triangle at (x, y) and its height there.
    fn top_at(&self, x: f64, y: f64) -> Option<(&Tri, f64)> {
        let mut best: Option<(&Tri, f64)> = None;
        for &k in self.bins.at(x, y) {
            let t = &self.tris[k as usize];
            if t.contains(x, y) {
                let h = t.height(x, y);
                if best.map_or(true, |(_, b)| h > b) {
                    best = Some((t, h));
                }
            }
        }
        best
    }

    /// Points along edge k of triangle t, about `EDGE_SAMPLE` apart, ends included, each with
    /// the height of the ground just beyond it.
    fn along(&self, t: &Tri, k: usize) -> Vec<(V3, f64)> {
        let (a, b, o) = (t.v[k], t.v[(k + 1) % 3], t.out[k]);
        let n = ((b - a).x.hypot((b - a).y) / EDGE_SAMPLE).ceil().max(1.0) as usize;
        (0..=n)
            .map(|s| {
                let q = a + (b - a) * (s as f64 / n as f64);
                (q, self.height(q.x + o.x * BEYOND, q.y + o.y * BEYOND))
            })
            .collect()
    }

    fn find_open(&mut self) {
        let mut edges = vec![];
        for t in 0..self.tris.len() {
            for k in 0..3 {
                let mut open = false;
                for (q, beyond) in self.along(&self.tris[t], k) {
                    if q.z - beyond > MEET {
                        open = true;
                        edges.push(q);
                    }
                }
                self.tris[t].open[k] = open;
            }
        }
        // Sorted, so a robot only looks at the edges within its reach; a corner two edges share once.
        edges.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)).then(a.z.total_cmp(&b.z)));
        edges.dedup();
        self.edges = edges;
    }

    /// The walls under the open edges, as four-cornered faces (top, top, bottom, bottom), for
    /// drawing. Where nothing is beyond an edge, the wall goes down to `floor`. Pieces of one
    /// edge whose bottom is level at one height are one face.
    pub fn walls(&self, floor: f64) -> Vec<[V3; 4]> {
        let mut out: Vec<[V3; 4]> = vec![];
        for t in &self.tris {
            for k in (0..3).filter(|&k| t.open[k]) {
                let s = self.along(t, k);
                let mut joining = false;
                for w in s.windows(2) {
                    let ((a, ba), (b, bb)) = (w[0], w[1]);
                    if a.z - ba <= MEET && b.z - bb <= MEET {
                        joining = false;
                        continue;
                    }
                    let (ba, bb) = (ba.max(floor).min(a.z), bb.max(floor).min(b.z));
                    let last = out.last_mut().filter(|l| joining && ba == bb && l[2].z == ba && l[3].z == ba);
                    match last {
                        Some(l) => {
                            l[1] = b;
                            l[2] = v3(b.x, b.y, bb);
                        }
                        None => out.push([a, b, v3(b.x, b.y, bb), v3(a.x, a.y, ba)]),
                    }
                    joining = true;
                }
            }
        }
        out
    }
}

impl Terrain for TerrainMesh {
    fn tri(&self, k: u32) -> &Tri {
        &self.tris[k as usize]
    }

    fn tris_in(&self, lo: (f64, f64), hi: (f64, f64), out: &mut Vec<u32>) {
        out.clear();
        let (i0, i1, j0, j1) = self.bins.range(lo, hi);
        for i in i0..=i1 {
            for j in j0..=j1 {
                for &k in &self.bins.cells[i * self.bins.ny + j] {
                    let t = &self.tris[k as usize];
                    if t.lo.0 <= hi.0 && t.hi.0 >= lo.0 && t.lo.1 <= hi.1 && t.hi.1 >= lo.1 {
                        out.push(k);
                    }
                }
            }
        }
        out.sort_unstable();
        out.dedup();
    }

    fn height(&self, x: f64, y: f64) -> f64 {
        self.top_at(x, y).map_or(f64::NEG_INFINITY, |(_, h)| h)
    }

    fn inside(&self, p: V3, skin: f64) -> Option<(f64, V3)> {
        let (t, top) = self.top_at(p.x, p.y)?;
        if p.z >= top {
            return None;
        }
        let mut best = ((top - p.z) * t.n.z, t.n);
        if top - p.z < skin {
            return Some(best);
        }
        // A nearer way out: an open edge above p, with the ground beyond it below p.
        let r = best.0.min(MAX_SIDE);
        let mut near = vec![];
        self.tris_in((p.x - r, p.y - r), (p.x + r, p.y + r), &mut near);
        for &k in &near {
            let w = &self.tris[k as usize];
            for e in (0..3).filter(|&e| w.open[e]) {
                let (a, b, o) = (w.v[e], w.v[(e + 1) % 3], w.out[e]);
                let d = -((p.x - a.x) * o.x + (p.y - a.y) * o.y);
                let (ex, ey) = (b.x - a.x, b.y - a.y);
                let s = ((p.x - a.x) * ex + (p.y - a.y) * ey) / (ex * ex + ey * ey);
                if d < 0.0 || d >= best.0 || !(0.0..=1.0).contains(&s) {
                    continue;
                }
                let q = a + (b - a) * s;
                if p.z < q.z && p.z > self.height(q.x + o.x * BEYOND, q.y + o.y * BEYOND) {
                    best = (d, o);
                }
            }
        }
        Some(best)
    }

    fn edges(&self) -> &[V3] {
        &self.edges
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A level square from (x0, y0) to (x1, y1) at height z, as two triangles.
    pub fn square(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> [[V3; 3]; 2] {
        let c = |x: f64, y: f64| v3(x, y, z);
        [[c(x0, y0), c(x1, y0), c(x1, y1)], [c(x0, y0), c(x1, y1), c(x0, y1)]]
    }

    /// Ground at 0 with one 0.1 m block at x 1.2..1.3, |y| < 0.05.
    fn block() -> TerrainMesh {
        let mut t = vec![];
        t.extend(square(-2.0, -2.0, 1.2, 2.0, 0.0));
        t.extend(square(1.3, -2.0, 4.0, 2.0, 0.0));
        t.extend(square(1.2, -2.0, 1.3, -0.05, 0.0));
        t.extend(square(1.2, 0.05, 1.3, 2.0, 0.0));
        t.extend(square(1.2, -0.05, 1.3, 0.05, 0.1));
        TerrainMesh::new(t)
    }

    #[test]
    fn inside_a_single_block() {
        let g = block();
        assert!(g.inside(v3(1.25, 0.0, 0.11), 0.003).is_none());
        let (d, n) = g.inside(v3(1.25, 0.0, 0.099), 0.003).unwrap();
        assert!((d - 0.001).abs() < 1e-12 && n.z == 1.0);
        // Deep and near the front face: pushed out through the front.
        let (d, n) = g.inside(v3(1.201, 0.0, 0.05), 0.003).unwrap();
        assert!((d - 0.001).abs() < 1e-9 && n.x == -1.0, "{d} {n:?}");
    }

    #[test]
    fn edges_only_where_exposed() {
        let g = block();
        // The block's four sides are open; the ground's own seams are not. The ground's outer
        // border is open too (nothing is beyond it).
        let inner: Vec<&V3> = g.edges().iter().filter(|e| e.x.abs() < 1.9 && e.y.abs() < 1.9 && e.x < 3.9).collect();
        assert!(!inner.is_empty());
        assert!(inner.iter().all(|e| e.z == 0.1 && (1.2..=1.3).contains(&e.x) && e.y.abs() <= 0.05 + 1e-12));
        assert_eq!(g.height(0.0, 0.0), 0.0);
        assert_eq!(g.height(1.25, 0.0), 0.1);
        assert_eq!(g.height(5.0, 0.0), f64::NEG_INFINITY);
    }

    #[test]
    fn a_ramp_is_one_smooth_plane() {
        // A ramp rising 0.2 per metre from 0 at x = 1.2 to x = 2.2, between level ground.
        let r = |x: f64, y: f64| v3(x, y, (x - 1.2).clamp(0.0, 1.0) * 0.2);
        let mut t = vec![];
        for (x0, x1) in [(-1.0, 1.2), (1.2, 2.2), (2.2, 4.0)] {
            t.push([r(x0, -1.0), r(x1, -1.0), r(x1, 1.0)]);
            t.push([r(x0, -1.0), r(x1, 1.0), r(x0, 1.0)]);
        }
        let g = TerrainMesh::new(t);
        // Only the outer border is open.
        assert!(g.edges().iter().all(|e| e.x == -1.0 || e.x == 4.0 || e.y.abs() == 1.0));
        assert!((g.height(1.73, 0.01) - 0.53 * 0.2).abs() < 1e-12);
        // Just under the slope: pushed out along the slope's normal, by the perpendicular depth.
        let (d, n) = g.inside(v3(1.73, 0.0, 0.53 * 0.2 - 0.002), 0.003).unwrap();
        let l = (1.0f64 + 0.04).sqrt();
        assert!((n.x + 0.2 / l).abs() < 1e-12 && (n.z - 1.0 / l).abs() < 1e-12);
        assert!((d - 0.002 / l).abs() < 1e-12);
    }

    #[test]
    fn only_triangles_facing_up_count() {
        let c = |x: f64, y: f64, z: f64| v3(x, y, z);
        // A downward triangle and an upright one are left out.
        let g = TerrainMesh::new([[c(0.0, 0.0, 0.0), c(0.0, 1.0, 0.0), c(1.0, 0.0, 0.0)], [c(0.0, 0.0, 0.0), c(1.0, 0.0, 0.0), c(1.0, 0.0, 1.0)]]);
        assert!(g.tris().is_empty());
        assert_eq!(g.height(0.2, 0.2), f64::NEG_INFINITY);
    }
}
