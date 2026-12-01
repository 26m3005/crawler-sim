//! Triangle meshes from files: OBJ (text) and STL (text or binary).
//!
//! Only the triangles are read. OBJ faces with more corners are split into triangles round
//! their first corner; texture and normal indices (`f 1/2/3`) are skipped. A triangle's corners
//! keep the file's order, so its facing (anticlockwise seen from its front) is the file's.

use sim_core::math::{v3, V3};

/// The triangles of an OBJ file.
pub fn read_obj(text: &str) -> Result<Vec<[V3; 3]>, String> {
    let (mut verts, mut tris) = (vec![], vec![]);
    for (n, line) in text.lines().enumerate() {
        let at = |what: &str| format!("line {}: {what}", n + 1);
        let mut words = line.split_whitespace();
        match words.next() {
            Some("v") => {
                let p: Vec<f64> = words.take(3).map(|w| w.parse::<f64>()).collect::<Result<_, _>>().map_err(|_| at("a corner `v` needs three numbers"))?;
                let [x, y, z] = p[..] else { return Err(at("a corner `v` needs three numbers")) };
                verts.push(v3(x, y, z));
            }
            Some("f") => {
                let mut corners = vec![];
                for w in words {
                    let i: i64 = w.split('/').next().unwrap_or("").parse().map_err(|_| at(&format!("`{w}` is not a corner number")))?;
                    // 1 is the first corner; -1 the last one so far.
                    let k = if i > 0 { i - 1 } else { verts.len() as i64 + i };
                    let p = usize::try_from(k).ok().and_then(|k| verts.get(k)).ok_or_else(|| at(&format!("no corner {i}")))?;
                    corners.push(*p);
                }
                if corners.len() < 3 {
                    return Err(at("a face `f` needs three corners or more"));
                }
                for k in 1..corners.len() - 1 {
                    tris.push([corners[0], corners[k], corners[k + 1]]);
                }
            }
            _ => {}
        }
    }
    Ok(tris)
}

/// The triangles of an STL file, text or binary.
pub fn read_stl(bytes: &[u8]) -> Result<Vec<[V3; 3]>, String> {
    // A binary file is 84 bytes, then 50 a triangle; a text one starts with `solid`.
    if bytes.len() >= 84 {
        let n = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        if bytes.len() == 84 + 50 * n {
            let f = |o: usize| f32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]]) as f64;
            let p = |o: usize| v3(f(o), f(o + 4), f(o + 8));
            return Ok((0..n).map(|k| 84 + 50 * k + 12).map(|o| [p(o), p(o + 12), p(o + 24)]).collect());
        }
    }
    let text = std::str::from_utf8(bytes).map_err(|_| "neither a binary STL (its size does not match its triangle count) nor a text one".to_string())?;
    if !text.trim_start().starts_with("solid") {
        return Err("neither a binary STL (its size does not match its triangle count) nor a text one (`solid ...`)".into());
    }
    let (mut corners, mut tris) = (vec![], vec![]);
    for (n, line) in text.lines().enumerate() {
        let mut words = line.split_whitespace();
        match words.next() {
            Some("vertex") => {
                let p: Vec<f64> = words.take(3).map(|w| w.parse::<f64>()).collect::<Result<_, _>>().map_err(|_| format!("line {}: a `vertex` needs three numbers", n + 1))?;
                let [x, y, z] = p[..] else { return Err(format!("line {}: a `vertex` needs three numbers", n + 1)) };
                corners.push(v3(x, y, z));
            }
            Some("endfacet") => {
                let [a, b, c] = corners[..] else { return Err(format!("line {}: a facet needs three vertices", n + 1)) };
                tris.push([a, b, c]);
                corners.clear();
            }
            _ => {}
        }
    }
    Ok(tris)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_an_obj_with_a_square_face() {
        let tris = read_obj("# a square\nv 0 0 0\nv 1 0 0\nv 1 1 0.5\nv 0 1 0.5\nvn 0 0 1\nf 1/1/1 2/2/1 3/3/1 -1/4/1\n").unwrap();
        assert_eq!(tris, vec![[v3(0.0, 0.0, 0.0), v3(1.0, 0.0, 0.0), v3(1.0, 1.0, 0.5)], [v3(0.0, 0.0, 0.0), v3(1.0, 1.0, 0.5), v3(0.0, 1.0, 0.5)]]);
        assert!(read_obj("v 0 0\n").is_err());
        assert!(read_obj("v 0 0 0\nf 1 2 3\n").is_err());
    }

    #[test]
    fn reads_text_and_binary_stl() {
        let text = "solid t\n facet normal 0 0 1\n  outer loop\n   vertex 0 0 0\n   vertex 1 0 0\n   vertex 0 1 0\n  endloop\n endfacet\nendsolid t\n";
        let tris = read_stl(text.as_bytes()).unwrap();
        assert_eq!(tris, vec![[v3(0.0, 0.0, 0.0), v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0)]]);
        let mut bin = vec![0u8; 80];
        bin.extend(1u32.to_le_bytes());
        for x in [0.0f32, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0] {
            bin.extend(x.to_le_bytes());
        }
        bin.extend([0, 0]);
        assert_eq!(read_stl(&bin).unwrap(), tris);
        assert!(read_stl(b"not a mesh").is_err());
    }
}
