//! The splat's Gaussians: decoded from the relay's GSP1 file (public/js/splat-gauss.js has the
//! format), placed on the map with the splat's saved splat->map transform, and sorted back to
//! front by distance from the head on a thread of their own.
//!
//! On the GPU each Gaussian is two uvec4 (as the web VR view, vr-splat.js): position (f32 bits),
//! colour (rgba8), then the 3D covariance in map units squared x 100 as six halves.

use anyhow::{bail, Context, Result};
use std::sync::{Arc, Condvar, Mutex};

pub struct Gaussians {
    pub pos: Vec<[f32; 3]>,
    pub scale: Vec<[f32; 3]>,
    pub rot: Vec<[f32; 4]>,
    pub rgba: Vec<[u8; 4]>,
}

#[derive(serde::Deserialize)]
struct Meta {
    lo: [f32; 3],
    hi: [f32; 3],
    #[serde(rename = "sLo")]
    s_lo: f32,
    #[serde(rename = "sHi")]
    s_hi: f32,
}

pub fn decode(buf: &[u8]) -> Result<Gaussians> {
    if buf.len() < 16 || &buf[0..4] != b"GSP1" {
        bail!("not a Gaussian set (GSP1)");
    }
    let u32at = |o: usize| u32::from_le_bytes(buf[o..o + 4].try_into().unwrap()) as usize;
    let (n, jl) = (u32at(8), u32at(12));
    let meta: Meta = serde_json::from_slice(&buf[16..16 + jl]).context("GSP1 header")?;
    let pos_off = (16 + jl + 3) & !3;
    let (s_off, r_off) = (pos_off + n * 6, pos_off + n * 9);
    let c_off = r_off + n * 4;
    if buf.len() < c_off + n * 4 {
        bail!("GSP1 file is truncated");
    }
    let mut g = Gaussians { pos: Vec::with_capacity(n), scale: Vec::with_capacity(n), rot: Vec::with_capacity(n), rgba: Vec::with_capacity(n) };
    for i in 0..n {
        let mut p = [0f32; 3];
        let mut s = [0f32; 3];
        for c in 0..3 {
            let o = pos_off + (i * 3 + c) * 2;
            let q = u16::from_le_bytes([buf[o], buf[o + 1]]) as f32 / 65535.0;
            p[c] = meta.lo[c] + q * (meta.hi[c] - meta.lo[c]);
            s[c] = (meta.s_lo + buf[s_off + i * 3 + c] as f32 / 255.0 * (meta.s_hi - meta.s_lo)).exp();
        }
        let r: Vec<f32> = (0..4).map(|c| buf[r_off + i * 4 + c] as f32 / 127.5 - 1.0).collect();
        let l = (r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3]).sqrt().max(1e-9);
        g.pos.push(p);
        g.scale.push(s);
        g.rot.push([r[0] / l, r[1] / l, r[2] / l, r[3] / l]);
        g.rgba.push([buf[c_off + i * 4], buf[c_off + i * 4 + 1], buf[c_off + i * 4 + 2], buf[c_off + i * 4 + 3]]);
    }
    Ok(g)
}

/// f32 -> f16 bits (round to nearest; tiny values to subnormals), as splat-gauss.js half().
fn half(v: f32) -> u32 {
    let x = v.to_bits();
    let sign = (x >> 16) & 0x8000;
    let e = ((x >> 23) & 0xff) as i32 - 127 + 15;
    let mut m = x & 0x7fffff;
    if e >= 31 {
        return sign | 0x7bff;
    }
    if e <= 0 {
        if e < -10 {
            return sign;
        }
        m = (m | 0x800000) >> (1 - e);
        return sign | ((m + 0x1000) >> 13);
    }
    sign | (((e as u32) << 10) + ((m + 0x1000) >> 13))
}

pub struct Placed {
    pub gpu: Vec<[u32; 8]>,
    pub world: Vec<[f32; 3]>,
}

/// Map metres for the shader. t: splat -> map, row-major 3x4 (scale included). Keeps those
/// between z_min and z_max (map metres above the floor), as the web view does.
pub fn place(g: &Gaussians, t: &[f32; 12], z_min: f32, z_max: f32, min_alpha: u8) -> Placed {
    let mut out = Placed { gpu: Vec::with_capacity(g.pos.len()), world: Vec::with_capacity(g.pos.len()) };
    let m = [t[0], t[1], t[2], t[4], t[5], t[6], t[8], t[9], t[10]];
    for i in 0..g.pos.len() {
        let [px, py, pz] = g.pos[i];
        let wz = t[8] * px + t[9] * py + t[10] * pz + t[11];
        if wz < z_min || wz > z_max || g.rgba[i][3] < min_alpha {
            continue;
        }
        let wx = t[0] * px + t[1] * py + t[2] * pz + t[3];
        let wy = t[4] * px + t[5] * py + t[6] * pz + t[7];
        let [w, x, y, z] = g.rot[i];
        let r = [
            1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y),
            2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x),
            2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y),
        ];
        let s = g.scale[i];
        let mut a = [0f32; 9]; // A = M R S; covariance = A A^T
        for row in 0..3 {
            for c in 0..3 {
                a[row * 3 + c] = (m[row * 3] * r[c] + m[row * 3 + 1] * r[3 + c] + m[row * 3 + 2] * r[6 + c]) * s[c];
            }
        }
        let dot = |p: usize, q: usize| a[p * 3] * a[q * 3] + a[p * 3 + 1] * a[q * 3 + 1] + a[p * 3 + 2] * a[q * 3 + 2];
        let k = 100.0; // dm^2: room-sized splats stay inside half range
        let (cxx, cxy, cxz, cyy, cyz, czz) = (dot(0, 0) * k, dot(0, 1) * k, dot(0, 2) * k, dot(1, 1) * k, dot(1, 2) * k, dot(2, 2) * k);
        let c = g.rgba[i];
        out.gpu.push([
            wx.to_bits(), wy.to_bits(), wz.to_bits(),
            u32::from_le_bytes(c),
            half(cxx) | (half(cxy) << 16), half(cxz) | (half(cyy) << 16), half(cyz) | (half(czz) << 16), 0,
        ]);
        out.world.push([wx, wy, wz]);
    }
    out
}

/// Indices back to front by distance from cam (a 16-bit counting sort on the distance).
pub fn sort_by_distance(world: &[[f32; 3]], cam: [f32; 3], depth: &mut Vec<f32>, key: &mut Vec<u16>, order: &mut Vec<u32>) {
    let n = world.len();
    depth.clear();
    let (mut lo, mut hi) = (f32::INFINITY, f32::NEG_INFINITY);
    for p in world {
        let (dx, dy, dz) = (p[0] - cam[0], p[1] - cam[1], p[2] - cam[2]);
        let d = (dx * dx + dy * dy + dz * dz).sqrt();
        lo = lo.min(d);
        hi = hi.max(d);
        depth.push(d);
    }
    const B: usize = 65536;
    let mut counts = vec![0u32; B];
    let k = if hi > lo { (B - 1) as f32 / (hi - lo) } else { 0.0 };
    key.clear();
    for &d in depth.iter() {
        let b = (B - 1) - ((d - lo) * k) as usize; // far first
        key.push(b as u16);
        counts[b] += 1;
    }
    for b in 1..B {
        counts[b] += counts[b - 1];
    }
    order.clear();
    order.resize(n, 0);
    for i in (0..n).rev() {
        let b = key[i] as usize;
        counts[b] -= 1;
        order[counts[b] as usize] = i as u32;
    }
}

/// Sorts on its own thread: ask with the head's position (map frame), take the newest order.
pub struct Sorter {
    req: Arc<(Mutex<Option<[f32; 3]>>, Condvar)>,
    done: Arc<Mutex<Option<(u64, Arc<Vec<u32>>)>>>,
    pub busy: Arc<std::sync::atomic::AtomicBool>,
}

impl Sorter {
    pub fn new(world: Arc<Vec<[f32; 3]>>) -> Self {
        let req: Arc<(Mutex<Option<[f32; 3]>>, Condvar)> = Arc::new((Mutex::new(None), Condvar::new()));
        let done = Arc::new(Mutex::new(None));
        let busy = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let (r, d, b) = (req.clone(), done.clone(), busy.clone());
        std::thread::Builder::new()
            .name("splat-sort".into())
            .spawn(move || {
                let (mut depth, mut key, mut gen) = (Vec::new(), Vec::new(), 0u64);
                loop {
                    let cam = {
                        let mut g = r.0.lock().unwrap();
                        while g.is_none() {
                            g = r.1.wait(g).unwrap();
                        }
                        g.take().unwrap()
                    };
                    b.store(true, std::sync::atomic::Ordering::Relaxed);
                    let mut order = Vec::new();
                    sort_by_distance(&world, cam, &mut depth, &mut key, &mut order);
                    gen += 1;
                    *d.lock().unwrap() = Some((gen, Arc::new(order)));
                    b.store(false, std::sync::atomic::Ordering::Relaxed);
                }
            })
            .expect("sort thread");
        Sorter { req, done, busy }
    }
    pub fn request(&self, cam: [f32; 3]) {
        *self.req.0.lock().unwrap() = Some(cam);
        self.req.1.notify_one();
    }
    pub fn latest(&self) -> Option<(u64, Arc<Vec<u32>>)> {
        self.done.lock().unwrap().clone()
    }
}
