//! PNG images as grey levels, for height maps: the decoder, with its own inflate (RFC 1950/1951).
//!
//! Grey, grey with alpha, RGB and RGBA, 8 or 16 bits, not interlaced. Each pixel becomes one
//! level from 0 (black) to 1 (white): the grey, or the mean of red, green and blue.

/// An image's levels, row after row from the top, each 0 to 1.
pub struct Image {
    pub width: usize,
    pub height: usize,
    pub levels: Vec<f64>,
}

/// Decodes a PNG file.
pub fn decode(bytes: &[u8]) -> Result<Image, String> {
    if bytes.len() < 8 || bytes[..8] != [137, 80, 78, 71, 13, 10, 26, 10] {
        return Err("not a PNG file".into());
    }
    let (mut header, mut data, mut at) = (None, vec![], 8);
    while at + 12 <= bytes.len() {
        let len = u32::from_be_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]]) as usize;
        let kind = &bytes[at + 4..at + 8];
        let body = bytes.get(at + 8..at + 8 + len).ok_or("the PNG file is cut short")?;
        match kind {
            b"IHDR" if len == 13 => header = Some(body.to_vec()),
            b"IDAT" => data.extend_from_slice(body),
            b"IEND" => break,
            _ => {}
        }
        at += 12 + len;
    }
    let h = header.ok_or("the PNG file has no header")?;
    let width = u32::from_be_bytes([h[0], h[1], h[2], h[3]]) as usize;
    let height = u32::from_be_bytes([h[4], h[5], h[6], h[7]]) as usize;
    let (depth, colour, interlace) = (h[8] as usize, h[9], h[12]);
    let channels = match colour {
        0 => 1,
        2 => 3,
        4 => 2,
        6 => 4,
        _ => return Err("PNG colour type not read: use grey, grey with alpha, RGB or RGBA (not a palette)".into()),
    };
    if !(depth == 8 || depth == 16) || interlace != 0 || width == 0 || height == 0 {
        return Err("PNG not read: use 8 or 16 bits a channel, not interlaced".into());
    }
    let raw = inflate_zlib(&data)?;
    let bpp = channels * depth / 8;
    let stride = width * bpp;
    if raw.len() < height * (stride + 1) {
        return Err("the PNG image data is too short".into());
    }
    // Undo each row's filter (PNG spec 9.2), against the row before.
    let mut pixels = vec![0u8; height * stride];
    for r in 0..height {
        let filter = raw[r * (stride + 1)];
        let src = &raw[r * (stride + 1) + 1..(r + 1) * (stride + 1)];
        for i in 0..stride {
            let left = if i >= bpp { pixels[r * stride + i - bpp] } else { 0 };
            let up = if r > 0 { pixels[(r - 1) * stride + i] } else { 0 };
            let corner = if r > 0 && i >= bpp { pixels[(r - 1) * stride + i - bpp] } else { 0 };
            let guess = match filter {
                0 => 0,
                1 => left,
                2 => up,
                3 => ((left as u16 + up as u16) / 2) as u8,
                4 => paeth(left, up, corner),
                f => return Err(format!("PNG row filter {f} is not one there is")),
            };
            pixels[r * stride + i] = src[i].wrapping_add(guess);
        }
    }
    let sample = |p: usize, c: usize| -> f64 {
        let o = p * bpp + c * depth / 8;
        if depth == 8 { pixels[o] as f64 / 255.0 } else { u16::from_be_bytes([pixels[o], pixels[o + 1]]) as f64 / 65535.0 }
    };
    let levels = (0..width * height).map(|p| if channels >= 3 { (sample(p, 0) + sample(p, 1) + sample(p, 2)) / 3.0 } else { sample(p, 0) }).collect();
    Ok(Image { width, height, levels })
}

fn paeth(a: u8, b: u8, c: u8) -> u8 {
    let p = a as i16 + b as i16 - c as i16;
    let (pa, pb, pc) = ((p - a as i16).abs(), (p - b as i16).abs(), (p - c as i16).abs());
    if pa <= pb && pa <= pc { a } else if pb <= pc { b } else { c }
}

/// Bits read from the low end of each byte first, as deflate packs them.
struct Bits<'a> {
    data: &'a [u8],
    at: usize,
    buf: u64,
    n: u32,
}

impl Bits<'_> {
    fn bits(&mut self, n: u32) -> Result<u32, String> {
        while self.n < n {
            let b = *self.data.get(self.at).ok_or("the compressed data is cut short")?;
            self.at += 1;
            self.buf |= (b as u64) << self.n;
            self.n += 8;
        }
        let v = (self.buf & ((1u64 << n) - 1)) as u32;
        self.buf >>= n;
        self.n -= n;
        Ok(v)
    }
}

/// A canonical Huffman code: how many codes of each length, and the symbols in code order.
struct Huffman {
    count: [u16; 16],
    symbol: Vec<u16>,
}

impl Huffman {
    fn new(lengths: &[u8]) -> Huffman {
        let mut count = [0u16; 16];
        for &l in lengths {
            count[l as usize] += 1;
        }
        count[0] = 0;
        let mut offs = [0u16; 16];
        for l in 1..15 {
            offs[l + 1] = offs[l] + count[l];
        }
        let mut symbol = vec![0u16; lengths.len()];
        for (s, &l) in lengths.iter().enumerate() {
            if l != 0 {
                symbol[offs[l as usize] as usize] = s as u16;
                offs[l as usize] += 1;
            }
        }
        Huffman { count, symbol }
    }

    fn decode(&self, b: &mut Bits) -> Result<u16, String> {
        let (mut code, mut first, mut index) = (0i32, 0i32, 0i32);
        for l in 1..16 {
            code |= b.bits(1)? as i32;
            let count = self.count[l] as i32;
            if code - count < first {
                return Ok(self.symbol[(index + code - first) as usize]);
            }
            index += count;
            first = (first + count) << 1;
            code <<= 1;
        }
        Err("a bad code in the compressed data".into())
    }
}

const LEN_BASE: [u16; 29] = [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258];
const LEN_EXTRA: [u8; 29] = [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0];
const DIST_BASE: [u16; 30] = [1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577];
const DIST_EXTRA: [u8; 30] = [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13];

/// Inflates zlib data (a two-byte header, deflate blocks, a check sum that is not checked).
pub fn inflate_zlib(data: &[u8]) -> Result<Vec<u8>, String> {
    if data.len() < 2 || data[0] & 15 != 8 || (data[0] as u16 * 256 + data[1] as u16) % 31 != 0 || data[1] & 32 != 0 {
        return Err("not zlib data".into());
    }
    let (mut b, mut out) = (Bits { data: &data[2..], at: 0, buf: 0, n: 0 }, vec![]);
    loop {
        let last = b.bits(1)? == 1;
        match b.bits(2)? {
            0 => {
                // Stored: from the next byte, a length, its complement, then the bytes.
                b.buf = 0;
                b.n = 0;
                let len = b.bits(16)? as usize;
                if b.bits(16)? as usize != !len & 0xFFFF {
                    return Err("a stored block's length does not check".into());
                }
                for _ in 0..len {
                    out.push(b.bits(8)? as u8);
                }
            }
            1 => {
                let mut lengths = [0u8; 288];
                for (s, l) in lengths.iter_mut().enumerate() {
                    *l = match s {
                        0..=143 => 8,
                        144..=255 => 9,
                        256..=279 => 7,
                        _ => 8,
                    };
                }
                codes(&mut b, &mut out, &Huffman::new(&lengths), &Huffman::new(&[5; 30]))?;
            }
            2 => {
                let (nlen, ndist, ncode) = (b.bits(5)? as usize + 257, b.bits(5)? as usize + 1, b.bits(4)? as usize + 4);
                const ORDER: [usize; 19] = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15];
                let mut cl = [0u8; 19];
                for &o in &ORDER[..ncode] {
                    cl[o] = b.bits(3)? as u8;
                }
                let lencode = Huffman::new(&cl);
                let mut lengths = vec![];
                while lengths.len() < nlen + ndist {
                    let (value, times) = match lencode.decode(&mut b)? {
                        s @ 0..=15 => (s as u8, 1),
                        16 => (*lengths.last().ok_or("a repeat with nothing before it")?, 3 + b.bits(2)?),
                        17 => (0, 3 + b.bits(3)?),
                        _ => (0, 11 + b.bits(7)?),
                    };
                    lengths.extend(std::iter::repeat(value).take(times as usize));
                }
                if lengths.len() != nlen + ndist {
                    return Err("code lengths run past their end".into());
                }
                codes(&mut b, &mut out, &Huffman::new(&lengths[..nlen]), &Huffman::new(&lengths[nlen..]))?;
            }
            _ => return Err("a bad block type in the compressed data".into()),
        }
        if last {
            return Ok(out);
        }
    }
}

/// One block's literals and copies, until its end.
fn codes(b: &mut Bits, out: &mut Vec<u8>, lit: &Huffman, dist: &Huffman) -> Result<(), String> {
    loop {
        let s = lit.decode(b)? as usize;
        if s < 256 {
            out.push(s as u8);
        } else if s == 256 {
            return Ok(());
        } else {
            let k = s - 257;
            if k >= 29 {
                return Err("a bad length code".into());
            }
            let len = LEN_BASE[k] as usize + b.bits(LEN_EXTRA[k] as u32)? as usize;
            let d = dist.decode(b)? as usize;
            if d >= 30 {
                return Err("a bad distance code".into());
            }
            let back = DIST_BASE[d] as usize + b.bits(DIST_EXTRA[d] as u32)? as usize;
            if back > out.len() {
                return Err("a copy from before the start".into());
            }
            for _ in 0..len {
                out.push(out[out.len() - back]);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A stored block: zlib header, then the bytes as they are.
    #[test]
    fn inflates_a_stored_block() {
        let data = [0x78, 0x01, 0x01, 0x03, 0x00, 0xFC, 0xFF, b'a', b'b', b'c', 0, 0, 0, 0];
        assert_eq!(inflate_zlib(&data).unwrap(), b"abc");
    }

    /// Fixed codes with a copy: `zlib.compress(b"abcabcabcabc")` from Python.
    #[test]
    fn inflates_fixed_codes_with_a_copy() {
        let data = [0x78, 0x9C, 0x4B, 0x4C, 0x4A, 0x4E, 0x84, 0x21, 0x00, 0x1D, 0xE0, 0x04, 0x99];
        assert_eq!(inflate_zlib(&data).unwrap(), b"abcabcabcabc");
    }

    #[test]
    fn reads_the_example_height_map() {
        // examples/hills.png: 64 x 48 grey, 16 bits, dark at the near edge (left of the image).
        let img = decode(include_bytes!("../../../examples/hills.png")).unwrap();
        assert_eq!((img.width, img.height), (64, 48));
        assert!(img.levels.iter().all(|l| (0.0..=1.0).contains(l)));
        assert!(img.levels[24 * 64] < 0.05, "near edge {}", img.levels[24 * 64]);
        assert!(img.levels.iter().cloned().fold(0.0, f64::max) > 0.9);
    }

    #[test]
    fn says_what_it_cannot_read() {
        assert!(decode(b"GIF89a").is_err());
    }
}
