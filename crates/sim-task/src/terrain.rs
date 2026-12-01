//! Terrains from a description and a seed. The same description gives the same terrain.
//!
//! The robot starts at x = 0; a terrain begins `START_X` ahead of it and is `WIDTH` wide.
//! A description in text is a name and `key=value` pairs, such as `stairs rise=0.08 steps=4`
//! (`TerrainSpec::parse`); a key left out takes its default.

use std::path::Path;
use std::sync::Arc;

use sim_core::math::{v3, V3};
use sim_core::terrain::TerrainMesh;

use crate::{meshfile, png};

/// Where the terrain starts along x [m]; the robot starts at x = 0.
pub const START_X: f64 = 1.2;
/// Width of the terrain across y [m].
pub const WIDTH: f64 = 3.5;

/// How far the triangles reach round the columns: behind the robot's start, past the far end,
/// and past each side [m]. Beyond them there is nothing.
const BEHIND: f64 = 3.0;
const PAST_END: f64 = 3.0;
const PAST_SIDE: f64 = 2.0;

/// A kind of terrain. Each named one is laid out as columns on a square grid ([`Columns`]),
/// then made into triangles; `File` is read from a mesh or a height map.
#[derive(Clone, Debug, PartialEq)]
pub enum TerrainSpec {
    /// Blocks of random height up to `hmax`, 4 m long.
    Random { cell: f64, hmax: f64, seed: u64 },
    /// `steps` steps up; `skew_deg` turns the edges so one track meets them first.
    Stairs { rise: f64, tread: f64, steps: usize, skew_deg: f64 },
    /// A single step up, across the whole width.
    Step { h: f64 },
    /// A step on the left half only.
    Curb { h: f64 },
    /// Rails of height `h`, every `every` cells of 0.1 m.
    Rails { h: f64, every: usize },
    /// A checkerboard of holes `h` deep.
    Holes { h: f64, cell: f64 },
    /// A smooth slope up, 3 m long, from level ground to level ground.
    Slope { deg: f64 },
    /// A slope across the left half (y > 0), rising to the left, 3 m long.
    SideSlope { deg: f64 },
    /// Bare ground.
    Flat,
    /// Every terrain above in one course (`course`).
    Course { seed: u64 },
    /// Triangles from a file (`mesh`, `heightmap`), read when the description is.
    File(Arc<FromFile>),
}

/// A terrain read from a file: its description, and its triangles.
#[derive(Debug, PartialEq)]
pub struct FromFile {
    pub text: String,
    pub tris: Vec<[V3; 3]>,
}

/// Where a height map starts along x [m]: a metre behind the robot's start.
const HEIGHTMAP_X: f64 = -1.0;

impl TerrainSpec {
    /// Reads a description such as `step h=0.15` or `course seed=2`. A file (`mesh`,
    /// `heightmap`) is looked for from the working folder.
    pub fn parse(text: &str) -> Result<TerrainSpec, String> {
        TerrainSpec::parse_in(text, Path::new(""))
    }

    /// Reads a description; a terrain from a file is read now, its path taken from the folder `dir`.
    pub fn parse_in(text: &str, dir: &Path) -> Result<TerrainSpec, String> {
        let mut words = text.split_whitespace();
        let name = words.next().ok_or("the terrain needs a name")?;
        if name == "mesh" || name == "heightmap" {
            return from_file(name, text, words.collect(), dir);
        }
        let mut keys: Vec<(&str, f64)> = vec![];
        for w in words {
            let (k, v) = w.split_once('=').ok_or_else(|| format!("`{w}` is not key=value"))?;
            let v: f64 = v.parse().map_err(|_| format!("`{v}` is not a number"))?;
            if !v.is_finite() || v < 0.0 {
                return Err(format!("{k} must be a number, 0 or more"));
            }
            keys.push((k, v));
        }
        let allowed: &[&str] = match name {
            "random" => &["cell", "hmax", "seed"],
            "stairs" => &["rise", "tread", "steps", "skew_deg"],
            "step" | "curb" => &["h"],
            "rails" => &["h", "every"],
            "holes" => &["h", "cell"],
            "slope" | "side_slope" => &["deg"],
            "flat" => &[],
            "course" => &["seed"],
            _ => return Err(format!("unknown terrain `{name}` (random, stairs, step, curb, rails, holes, slope, side_slope, flat, course, mesh, heightmap)")),
        };
        if let Some((k, _)) = keys.iter().find(|(k, _)| !allowed.contains(k)) {
            return Err(format!("terrain `{name}` has no `{k}` (it has: {})", allowed.join(", ")));
        }
        let get = |k: &str, default: f64| keys.iter().rev().find(|(key, _)| *key == k).map_or(default, |(_, v)| *v);
        let count = |k: &str, default: f64| -> Result<usize, String> {
            let v = get(k, default);
            if v < 1.0 || v.fract() != 0.0 {
                return Err(format!("{k} must be a whole number, 1 or more"));
            }
            Ok(v as usize)
        };
        let spec = match name {
            "random" => TerrainSpec::Random { cell: get("cell", 0.25), hmax: get("hmax", 0.2), seed: get("seed", 0.0) as u64 },
            "stairs" => TerrainSpec::Stairs { rise: get("rise", 0.08), tread: get("tread", 0.25), steps: count("steps", 8.0)?, skew_deg: get("skew_deg", 0.0) },
            "step" => TerrainSpec::Step { h: get("h", 0.1) },
            "curb" => TerrainSpec::Curb { h: get("h", 0.1) },
            "rails" => TerrainSpec::Rails { h: get("h", 0.05), every: count("every", 5.0)? },
            "holes" => TerrainSpec::Holes { h: get("h", 0.1), cell: get("cell", 0.25) },
            "slope" => TerrainSpec::Slope { deg: get("deg", 15.0) },
            "side_slope" => TerrainSpec::SideSlope { deg: get("deg", 15.0) },
            "flat" => TerrainSpec::Flat,
            _ => TerrainSpec::Course { seed: get("seed", 0.0) as u64 },
        };
        let cell = match spec {
            TerrainSpec::Random { cell, .. } | TerrainSpec::Holes { cell, .. } | TerrainSpec::Stairs { tread: cell, .. } => cell,
            _ => 1.0,
        };
        if cell <= 0.0 {
            return Err("cell and tread must be more than 0".into());
        }
        Ok(spec)
    }

    /// A label for grouping results, without the seed.
    pub fn group(&self) -> String {
        match *self {
            TerrainSpec::File(ref f) => f.text.clone(),
            TerrainSpec::Random { cell, hmax, .. } => format!("random {cell:.2} m cells, up to {hmax:.2} m"),
            TerrainSpec::Stairs { rise, tread, skew_deg, .. } => {
                let skew = if skew_deg != 0.0 { format!(", skewed {skew_deg:.0} deg") } else { String::new() };
                format!("stairs {:.0} deg{skew}", (rise / tread).atan().to_degrees())
            }
            TerrainSpec::Step { h } => format!("step {h:.2} m"),
            TerrainSpec::Curb { h } => format!("one-side step {h:.2} m"),
            TerrainSpec::Rails { h, every } => format!("rails {h:.2} m, every {:.1} m", every as f64 * 0.1),
            TerrainSpec::Holes { h, cell } => format!("checker holes {h:.2} m deep, {cell:.2} m cells"),
            TerrainSpec::Slope { deg } => format!("slope {deg:.0} deg"),
            TerrainSpec::SideSlope { deg } => format!("side slope {deg:.0} deg"),
            TerrainSpec::Flat => "flat".into(),
            TerrainSpec::Course { .. } => "course".into(),
        }
    }

    /// Where a run counts as through: 0.6 m past the end of the terrain [m]; for a file, 0.5 m
    /// before the far end of its triangles.
    pub fn goal_x(&self) -> f64 {
        if let TerrainSpec::File(f) = self {
            return f.tris.iter().flatten().map(|p| p.x).fold(f64::MIN, f64::max) - 0.5;
        }
        let length = match *self {
            TerrainSpec::Course { .. } => {
                let g = self.columns();
                g.nx as f64 * g.cell
            }
            _ => self.cell_and_length().1,
        };
        START_X + length + 0.6
    }

    fn cell_and_length(&self) -> (f64, f64) {
        match *self {
            TerrainSpec::Random { cell, .. } => (cell, 4.0),
            TerrainSpec::Stairs { tread, steps, .. } => (tread, steps as f64 * tread),
            TerrainSpec::Step { .. } | TerrainSpec::Curb { .. } => (0.25, 2.0),
            TerrainSpec::Rails { .. } | TerrainSpec::Flat => (0.1, 4.0),
            TerrainSpec::Holes { cell, .. } => (cell, 4.0),
            TerrainSpec::Slope { .. } | TerrainSpec::SideSlope { .. } => (0.25, 3.0),
            TerrainSpec::Course { .. } | TerrainSpec::File(_) => (0.05, 0.0),
        }
    }

    /// The terrain as triangles.
    pub fn build(&self) -> TerrainMesh {
        match self {
            TerrainSpec::File(f) => TerrainMesh::new(f.tris.iter().copied()),
            _ => self.columns().to_mesh(),
        }
    }

    /// A named terrain as columns on a square grid (a terrain from a file has none: it gives flat ground).
    pub fn columns(&self) -> Columns {
        if let TerrainSpec::Course { seed } = *self {
            return course(0.05, 1.0, seed);
        }
        let (cell, length) = self.cell_and_length();
        let nx = (length / cell).round() as usize;
        let ny = (WIDTH / cell).round() as usize;
        let mut rng = XorShift::new(if let TerrainSpec::Random { seed, .. } = *self { seed } else { 1 });
        let mut h = vec![0.0; nx * ny];
        let mut grades = vec![(0.0, 0.0); nx * ny];
        for i in 0..nx {
            for j in 0..ny {
                let x = (i as f64 + 0.5) * cell;
                let y = (j as f64 + 0.5) * cell - WIDTH / 2.0;
                match *self {
                    TerrainSpec::Slope { deg } => grades[i * ny + j] = (deg.to_radians().tan(), 0.0),
                    TerrainSpec::SideSlope { deg } if y > 0.0 => grades[i * ny + j] = (0.0, deg.to_radians().tan()),
                    _ => {}
                }
                let on = |b: bool, h: f64| if b { h } else { 0.0 };
                h[i * ny + j] = match *self {
                    TerrainSpec::Random { hmax, .. } => rng.next() * hmax,
                    TerrainSpec::Stairs { rise, steps, skew_deg, .. } => {
                        let skew = skew_deg.to_radians().tan() * y / cell;
                        ((i as f64 + skew).floor().max(-1.0) + 1.0).min(steps as f64 + 1.0) * rise
                    }
                    TerrainSpec::Step { h } => h,
                    TerrainSpec::Curb { h } => on(y > 0.0, h),
                    TerrainSpec::Rails { h, every } => on(i % every == 0, h),
                    TerrainSpec::Holes { h, .. } => on((i + j) % 2 == 0, h),
                    TerrainSpec::Slope { deg } => x * deg.to_radians().tan(),
                    TerrainSpec::SideSlope { deg } => on(y > 0.0, y * deg.to_radians().tan()),
                    TerrainSpec::Flat | TerrainSpec::Course { .. } | TerrainSpec::File(_) => 0.0,
                };
            }
        }
        let end = match *self {
            TerrainSpec::Stairs { rise, steps, .. } => rise * steps as f64,
            TerrainSpec::Step { h } | TerrainSpec::Holes { h, .. } => h,
            TerrainSpec::Slope { deg } => length * deg.to_radians().tan(),
            _ => 0.0,
        };
        Columns::new(START_X, cell, nx, ny, h, grades, end)
    }
}

/// Every terrain in one course: rails, a step, a curb, a side slope, holes, random blocks, stairs
/// and a slope, in that order, with `gap` m of flat ground after each. Each part starts at the
/// height the one before it ended, so the course climbs. The parts are drawn on one grid of
/// `cell`, which must divide every part's cell.
pub fn course(cell: f64, gap: f64, seed: u64) -> Columns {
    let parts = [
        TerrainSpec::Rails { h: 0.05, every: 5 },
        TerrainSpec::Step { h: 0.1 },
        TerrainSpec::Curb { h: 0.1 },
        // Before the random blocks, where the robot still runs straight: the side slope's entry
        // step grows to the left, and drifting there could make it too high to climb.
        TerrainSpec::SideSlope { deg: 15.0 },
        TerrainSpec::Holes { h: 0.1, cell: 0.25 },
        TerrainSpec::Random { cell: 0.25, hmax: 0.1, seed },
        TerrainSpec::Stairs { rise: 0.08, tread: 0.25, steps: 4, skew_deg: 0.0 },
        TerrainSpec::Slope { deg: 15.0 },
    ];
    let ny = (WIDTH / cell).round() as usize;
    let gap_rows = (gap / cell).round() as usize;
    let (mut h, mut grades, mut base) = (vec![], vec![], 0.0);
    for part in parts {
        let g = part.columns();
        let (pc, pnx, pny, end) = (g.cell, g.nx, g.ny, g.end);
        let k = (pc / cell).round() as usize;
        assert!((k as f64 * cell - pc).abs() < 1e-9 && pny * k == ny, "cell {cell} does not divide the part's cell {pc}");
        // Each small cell takes the part's plane at its own centre.
        for i in 0..pnx * k {
            for j in 0..ny {
                let (pi, pj) = ((i / k) as i32, (j / k) as i32);
                let (x, y) = (START_X + (i as f64 + 0.5) * cell, (j as f64 + 0.5) * cell - WIDTH / 2.0);
                h.push(g.height_in(pi, pj, x, y) + base);
                grades.push(g.grade(pi, pj));
            }
        }
        base += end;
        h.extend(std::iter::repeat(base).take(gap_rows * ny));
        grades.extend(std::iter::repeat((0.0, 0.0)).take(gap_rows * ny));
    }
    Columns::new(START_X, cell, h.len() / ny, ny, h, grades, base)
}

/// Columns on a square grid: how every named terrain is laid out before it becomes triangles.
///
/// Cell (i, j) is i along x from `origin_x` and j along y from the right edge; its top is the
/// plane through `heights[i * ny + j]` at the cell's centre, sloping by `grades[i * ny + j]` =
/// (dz/dx, dz/dy). Before the grid the ground is level at 0; past its far end it is level at
/// `end`. Past the sides the outermost row goes on: along x as it is, across y level at the
/// height of its outer edge, so the terrain has no cliff at its sides.
#[derive(Clone, Debug)]
pub struct Columns {
    pub origin_x: f64,
    pub cell: f64,
    pub nx: usize,
    pub ny: usize,
    pub heights: Vec<f64>,
    pub grades: Vec<(f64, f64)>,
    pub end: f64,
}

impl Columns {
    pub fn new(origin_x: f64, cell: f64, nx: usize, ny: usize, heights: Vec<f64>, grades: Vec<(f64, f64)>, end: f64) -> Columns {
        assert!(heights.len() == nx * ny && grades.len() == nx * ny, "heights and grades must be nx * ny");
        Columns { origin_x, cell, nx, ny, heights, grades, end }
    }

    /// The top of any cell, inside the grid or not: (height at its centre, grade).
    fn plane(&self, i: i32, j: i32) -> (f64, (f64, f64)) {
        if i < 0 {
            return (0.0, (0.0, 0.0));
        }
        if i >= self.nx as i32 {
            return (self.end, (0.0, 0.0));
        }
        let jc = j.clamp(0, self.ny as i32 - 1);
        let k = i as usize * self.ny + jc as usize;
        let (h, (gx, gy)) = (self.heights[k], self.grades[k]);
        if jc == j || gy == 0.0 {
            return (h, (gx, gy));
        }
        // Past a side: level across y at the height of the outermost row's outer edge.
        (h + gy * self.cell / 2.0 * if j > jc { 1.0 } else { -1.0 }, (gx, 0.0))
    }

    pub fn grade(&self, i: i32, j: i32) -> (f64, f64) {
        self.plane(i, j).1
    }

    /// The cell containing (x, y).
    pub fn cell_of(&self, x: f64, y: f64) -> (i32, i32) {
        (((x - self.origin_x) / self.cell).floor() as i32, ((y + self.ny as f64 * self.cell / 2.0) / self.cell).floor() as i32)
    }

    /// Height of the plane of cell (i, j)'s top at (x, y).
    pub fn height_in(&self, i: i32, j: i32, x: f64, y: f64) -> f64 {
        let (h, (gx, gy)) = self.plane(i, j);
        let (cx, cy) = (self.origin_x + (i as f64 + 0.5) * self.cell, (j as f64 + 0.5) * self.cell - self.ny as f64 * self.cell / 2.0);
        h + gx * (x - cx) + gy * (y - cy)
    }

    /// Whether cells (i, j) and (i, k) of one row have their tops on one plane.
    fn same_plane(&self, i: i32, j: i32, k: i32) -> bool {
        let y = (k as f64 + 0.5) * self.cell - self.ny as f64 * self.cell / 2.0;
        let x = self.origin_x + (i as f64 + 0.5) * self.cell;
        self.grade(i, j) == self.grade(i, k) && (self.height_in(i, j, x, y) - self.height_in(i, k, x, y)).abs() < 1e-12
    }

    /// The columns' tops as triangles: each row's runs of cells on one plane as one rectangle,
    /// the rows continued past the sides, and level ground before and after.
    pub fn to_mesh(&self) -> TerrainMesh {
        let (c, half) = (self.cell, self.ny as f64 * self.cell / 2.0);
        let (x_end, w) = (self.origin_x + self.nx as f64 * c, half + PAST_SIDE);
        let mut t: Vec<[V3; 3]> = vec![];
        // A rectangle on the plane of cell (i, j), anticlockwise seen from above.
        let mut rect = |i: i32, j: i32, x0: f64, x1: f64, y0: f64, y1: f64| {
            let p = |x: f64, y: f64| v3(x, y, self.height_in(i, j, x, y));
            let (a, b, cc, d) = (p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1));
            t.push([a, b, cc]);
            t.push([a, cc, d]);
        };
        rect(-1, 0, -BEHIND, self.origin_x, -w, w);
        rect(self.nx as i32, 0, x_end, x_end + PAST_END, -w, w);
        for i in 0..self.nx as i32 {
            let (x0, x1) = (self.origin_x + i as f64 * c, self.origin_x + (i + 1) as f64 * c);
            let mut j = 0;
            while j < self.ny as i32 {
                let mut k = j + 1;
                while k < self.ny as i32 && self.same_plane(i, j, k) {
                    k += 1;
                }
                rect(i, j, x0, x1, j as f64 * c - half, k as f64 * c - half);
                j = k;
            }
            rect(i, -1, x0, x1, -w, -half);
            rect(i, self.ny as i32, x0, x1, half, w);
        }
        TerrainMesh::new(t)
    }
}

/// A terrain from a file: `mesh file=... scale=1 up=z` (OBJ or STL) or `heightmap file=...
/// size=10 height=1` (PNG). `text` is the whole description, `words` the keys after the name.
fn from_file(name: &str, text: &str, words: Vec<&str>, dir: &Path) -> Result<TerrainSpec, String> {
    let mut keys: Vec<(&str, &str)> = vec![];
    for w in words {
        keys.push(w.split_once('=').ok_or_else(|| format!("`{w}` is not key=value"))?);
    }
    let allowed: &[&str] = if name == "mesh" { &["file", "scale", "up"] } else { &["file", "size", "height"] };
    if let Some((k, _)) = keys.iter().find(|(k, _)| !allowed.contains(k)) {
        return Err(format!("terrain `{name}` has no `{k}` (it has: {})", allowed.join(", ")));
    }
    let get = |k: &str| keys.iter().rev().find(|(key, _)| *key == k).map(|(_, v)| *v);
    let num = |k: &str, default: f64| match get(k) {
        None => Ok(default),
        Some(v) => v.parse::<f64>().ok().filter(|v| v.is_finite() && *v > 0.0).ok_or(format!("{k} must be a number more than 0")),
    };
    let file = get("file").ok_or(format!("terrain `{name}` needs file=<path>"))?;
    let path = dir.join(file);
    let at = |e: String| format!("{}: {e}", path.display());
    let bytes = std::fs::read(&path).map_err(|e| at(e.to_string()))?;
    let tris: Vec<[V3; 3]> = if name == "mesh" {
        let scale = num("scale", 1.0)?;
        let up_y = match get("up").unwrap_or("z") {
            "z" => false,
            "y" => true,
            u => return Err(format!("up `{u}`: z or y")),
        };
        let lower = file.to_ascii_lowercase();
        let raw = if lower.ends_with(".obj") {
            meshfile::read_obj(&String::from_utf8_lossy(&bytes))
        } else if lower.ends_with(".stl") {
            meshfile::read_stl(&bytes)
        } else {
            return Err(format!("{file}: a mesh is .obj or .stl"));
        }
        .map_err(at)?;
        // With y up in the file, its z comes towards the viewer: turned so z is up, keeping the hand.
        raw.into_iter().map(|t| t.map(|p| if up_y { v3(p.x, -p.z, p.y) } else { p } * scale)).collect()
    } else {
        let img = png::decode(&bytes).map_err(at)?;
        if img.width < 2 || img.height < 2 {
            return Err(at("a height map needs 2 x 2 pixels or more".into()));
        }
        heightmap(&img, num("size", 10.0)?, num("height", 1.0)?)
    };
    if tris.is_empty() {
        return Err(at("no triangles".into()));
    }
    Ok(TerrainSpec::File(Arc::new(FromFile { text: text.split_whitespace().collect::<Vec<_>>().join(" "), tris })))
}

/// A height map's triangles. Pixel (c, r) is at x = `HEIGHTMAP_X` + c d and y = ((h - 1) / 2 - r) d,
/// with d = `size` / (w - 1): the image's left edge is behind the robot, its top to the left
/// (+y), and its middle row on y = 0. Its level times `height` is z.
fn heightmap(img: &png::Image, size: f64, height: f64) -> Vec<[V3; 3]> {
    let d = size / (img.width - 1) as f64;
    let p = |c: usize, r: usize| v3(HEIGHTMAP_X + c as f64 * d, ((img.height - 1) as f64 / 2.0 - r as f64) * d, img.levels[r * img.width + c] * height);
    let mut t = vec![];
    for r in 0..img.height - 1 {
        for c in 0..img.width - 1 {
            // Anticlockwise seen from above: row r + 1 is the lower y.
            let (a, b, cc, dd) = (p(c, r + 1), p(c + 1, r + 1), p(c + 1, r), p(c, r));
            t.push([a, b, cc]);
            t.push([a, cc, dd]);
        }
    }
    t
}
/// A small fast generator; the same as the prototypes, so seeds give the same terrains.
struct XorShift(u64);

impl XorShift {
    fn new(seed: u64) -> XorShift {
        let mut r = XorShift(seed.wrapping_mul(0x9E3779B97F4A7C15) | 1);
        for _ in 0..8 {
            r.next();
        }
        r
    }

    /// Uniform in [0, 1).
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::terrain::Terrain;

    #[test]
    fn same_seed_same_terrain() {
        let a = TerrainSpec::Random { cell: 0.25, hmax: 0.2, seed: 3 }.columns();
        let b = TerrainSpec::Random { cell: 0.25, hmax: 0.2, seed: 3 }.columns();
        let c = TerrainSpec::Random { cell: 0.25, hmax: 0.2, seed: 4 }.columns();
        assert_eq!(a.heights, b.heights);
        assert_ne!(a.heights, c.heights);
        assert!(a.heights.iter().all(|h| (0.0..0.2).contains(h)));
    }

    #[test]
    fn matches_the_earlier_version() {
        // The first heights of random 0.25 m, up to 0.10 m, seed 1, as the earlier version made them.
        let g = TerrainSpec::Random { cell: 0.25, hmax: 0.10, seed: 1 }.columns();
        let cm: Vec<i64> = g.heights.iter().take(10).map(|h| (h * 100.0).round() as i64).collect();
        assert_eq!(cm, vec![9, 6, 0, 2, 3, 1, 7, 8, 2, 6]);
    }

    #[test]
    fn reads_descriptions() {
        assert_eq!(TerrainSpec::parse("stairs rise=0.1 steps=4").unwrap(), TerrainSpec::Stairs { rise: 0.1, tread: 0.25, steps: 4, skew_deg: 0.0 });
        assert_eq!(TerrainSpec::parse("  course  ").unwrap(), TerrainSpec::Course { seed: 0 });
        for bad in ["", "hill", "step height=0.1", "step h", "step h=x", "rails every=2.5", "holes cell=0"] {
            assert!(TerrainSpec::parse(bad).is_err(), "{bad:?} should be an error");
        }
    }

    #[test]
    fn the_course_climbs_part_after_part() {
        let g = course(0.05, 1.0, 0);
        assert_eq!(g.ny, 70);
        // Parts 4 + 2 + 2 + 3 + 4 + 4 + 1 + 3 m, each with 1 m of flat ground after it.
        assert!((g.nx as f64 * g.cell - 31.0).abs() < 1e-9, "length {}", g.nx as f64 * g.cell);
        let expected = 0.1 + 0.1 + 4.0 * 0.08 + 3.0 * 15f64.to_radians().tan();
        assert!((g.end - expected).abs() < 1e-12);
        assert!((TerrainSpec::Course { seed: 0 }.goal_x() - (START_X + 31.6)).abs() < 1e-9);
    }

    /// The open edges of a terrain, leaving out the outer border of its triangles.
    fn inner_edges(spec: &TerrainSpec) -> Vec<V3> {
        let length = spec.goal_x() - 0.6 - START_X;
        let (x0, x1, w) = (-BEHIND + 1e-6, START_X + length + PAST_END - 1e-6, WIDTH / 2.0 + PAST_SIDE - 1e-6);
        spec.build().edges().iter().filter(|e| e.x > x0 && e.x < x1 && e.y.abs() < w).copied().collect()
    }

    #[test]
    fn a_step_has_one_open_edge_across() {
        let spec = TerrainSpec::Step { h: 0.1 };
        let g = spec.build();
        assert_eq!(g.height(START_X - 0.01, 0.3), 0.0);
        assert_eq!(g.height(START_X + 0.01, 0.3), 0.1);
        // The step's face, across the whole width and past the sides.
        let e = inner_edges(&spec);
        assert!(!e.is_empty() && e.iter().all(|e| (e.x - START_X).abs() < 1e-12 && e.z == 0.1));
    }

    #[test]
    fn a_slope_is_smooth_from_level_ground_to_level_ground() {
        let spec = TerrainSpec::Slope { deg: 15.0 };
        let t = 15f64.to_radians().tan();
        let e = inner_edges(&spec);
        assert!(e.is_empty(), "{} edge points on a smooth slope", e.len());
        let g = spec.build();
        for x in [START_X + 0.01, START_X + 1.37, START_X + 2.99] {
            assert!((g.height(x, 0.3) - (x - START_X) * t).abs() < 1e-12, "height at x {x}");
        }
    }

    #[test]
    fn a_side_slope_rises_to_the_left() {
        let spec = TerrainSpec::SideSlope { deg: 15.0 };
        let (g, t) = (spec.build(), 15f64.to_radians().tan());
        assert!((g.height(START_X + 1.0, 0.6) - 0.6 * t).abs() < 1e-12);
        assert_eq!(g.height(START_X + 1.0, -0.6), 0.0);
        // Past the left side it stays level at the height of its edge.
        assert!((g.height(START_X + 1.0, WIDTH / 2.0 + 1.0) - WIDTH / 2.0 * t).abs() < 1e-12);
        // Its only edges are where the left half starts and ends above the level ground.
        let e = inner_edges(&spec);
        assert!(!e.is_empty() && e.iter().all(|e| e.y > 0.0 && ((e.x - START_X).abs() < 1e-12 || (e.x - START_X - 3.0).abs() < 1e-12)));
    }

    #[test]
    fn the_course_keeps_the_slopes_smooth() {
        // No edges inside the slope (it starts 27 m in, after the stairs' 1 m of level ground).
        let from = START_X + 4.0 + 1.0 + 2.0 + 1.0 + 2.0 + 1.0 + 3.0 + 1.0 + 4.0 + 1.0 + 4.0 + 1.0 + 1.0 + 1.0;
        let e = inner_edges(&TerrainSpec::Course { seed: 0 });
        assert!(e.iter().all(|e| e.x < from + 0.01 || e.x > from + 2.99), "edges inside the slope");
    }

    #[test]
    fn rows_on_one_plane_become_one_rectangle() {
        // A step: each row is one plane across, so two triangles a row, two more for each side,
        // and two each for the ground before and after.
        let g = TerrainSpec::Step { h: 0.1 };
        let c = g.columns();
        assert_eq!(g.build().tris().len(), c.nx * 6 + 4);
    }

    #[test]
    fn reads_terrains_from_files() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
        let hills = TerrainSpec::parse_in("heightmap file=hills.png size=8 height=0.4", &dir).unwrap();
        // Level at the start, and the goal half a metre before the far end (x = -1 + 8).
        assert_eq!(hills.build().height(0.0, 0.0), 0.0);
        assert!((hills.goal_x() - 6.5).abs() < 1e-9);
        let ramp = TerrainSpec::parse_in("mesh file=ramp.obj", &dir).unwrap().build();
        assert!((ramp.height(2.5, 0.0) - 0.15).abs() < 1e-12);
        assert_eq!(ramp.height(5.0, 1.0), 0.3);
        // The same file with y up: its y is height, so nothing in it faces up any more.
        assert!(TerrainSpec::parse_in("mesh file=ramp.obj up=y", &dir).unwrap().build().tris().is_empty());
        for bad in ["mesh", "mesh file=nothing.obj", "mesh file=ramp.obj up=x", "mesh file=ramp.obj size=2", "heightmap file=hills.png size=0", "mesh file=hills.png"] {
            assert!(TerrainSpec::parse_in(bad, &dir).is_err(), "{bad:?} should be an error");
        }
    }
}