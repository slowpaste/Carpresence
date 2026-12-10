//! The truck as the cockpit draws it: the scanned solid model (public/models/truck-mesh.tms, made
//! by tools/truck_mesh.py: truck and trailer, coloured from the scan, in 0.1 mm), the wheels built
//! here (truck-model.js wheelMesh) so they steer and roll, and the wheel motion from the pose
//! stream (truck-shape.js WheelMotion). Sizes from vehicle-spec.js.

use anyhow::{bail, Context, Result};
use std::io::Read;

pub const TYRE_R: f32 = 0.035 / 2.0;
pub const TYRE_W: f32 = 0.013;
pub const WHEELBASE: f32 = 0.099;
pub const TRACK: f32 = 0.072 - TYRE_W;
pub const MAX_STEER: f32 = 0.56;
/// The trailer's hitch pin, body frame x (trailer.js: the lidar's x − 62 mm)
pub const HITCH_X: f32 = -0.029 - 0.062;
/// The body's footprint (for the proximity glow): length, width
pub const BODY_L: f32 = 0.162;
pub const BODY_W: f32 = 0.072;

/// A vertex: position (m), normal, colour (rgba8).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct V {
    pub p: [f32; 3],
    pub n: [f32; 3],
    pub c: u32,
}

#[derive(Default)]
pub struct Mesh {
    pub v: Vec<V>,
    pub i: Vec<u32>,
}

pub struct Truck {
    pub body: Mesh,
    pub trailer: Option<Mesh>,
    pub wheel: Mesh,
    /// The trailer's wheels: their mesh and where they are (trailer frame: x, ±y, r)
    pub trailer_wheel: Option<(Mesh, [f32; 3])>,
}

fn gunzip(b: &[u8]) -> Result<Vec<u8>> {
    if b.len() > 2 && b[0] == 0x1f && b[1] == 0x8b {
        let mut out = Vec::new();
        flate2::read::GzDecoder::new(b).read_to_end(&mut out)?;
        Ok(out)
    } else {
        Ok(b.to_vec())
    }
}

/// Reads truck-mesh.tms: 'TMS1', u32 json length, json {parts: [{name, vertices, indices}], trailerWheel},
/// then per part: n × (i16 x y z pad, 0.1 mm), n × (i8 nx ny nz pad), n × rgba8, m × u32.
pub fn parse(raw: &[u8]) -> Result<Truck> {
    let b = gunzip(raw)?;
    if b.len() < 8 || &b[0..4] != b"TMS1" {
        bail!("not a truck mesh");
    }
    let jl = u32::from_le_bytes(b[4..8].try_into().unwrap()) as usize;
    let meta: serde_json::Value = serde_json::from_slice(&b[8..8 + jl]).context("truck mesh header")?;
    let mut o = 8 + jl;
    let mut body = None;
    let mut trailer = None;
    for part in meta["parts"].as_array().context("no parts")? {
        let n = part["vertices"].as_u64().unwrap_or(0) as usize;
        let m = part["indices"].as_u64().unwrap_or(0) as usize;
        if b.len() < o + n * 16 + m * 4 {
            bail!("truck mesh truncated");
        }
        let (po, no, co, io) = (o, o + n * 8, o + n * 12, o + n * 16);
        let i16at = |k: usize| i16::from_le_bytes([b[k], b[k + 1]]) as f32 * 1e-4;
        let mut mesh = Mesh::default();
        for j in 0..n {
            let p = [i16at(po + j * 8), i16at(po + j * 8 + 2), i16at(po + j * 8 + 4)];
            let nn = [b[no + j * 4] as i8 as f32 / 127.0, b[no + j * 4 + 1] as i8 as f32 / 127.0, b[no + j * 4 + 2] as i8 as f32 / 127.0];
            let c = u32::from_le_bytes([b[co + j * 4], b[co + j * 4 + 1], b[co + j * 4 + 2], 255]);
            mesh.v.push(V { p, n: nn, c });
        }
        mesh.i = (0..m).map(|j| u32::from_le_bytes(b[io + j * 4..io + j * 4 + 4].try_into().unwrap())).collect();
        o = io + m * 4;
        match part["name"].as_str() {
            Some("truck") => body = Some(mesh),
            Some("trailer") => trailer = Some(mesh),
            _ => {}
        }
    }
    let tw = &meta["trailerWheel"];
    let trailer_wheel = match (tw["x"].as_f64(), tw["y"].as_f64(), tw["r"].as_f64(), tw["w"].as_f64()) {
        (Some(x), Some(y), Some(r), Some(w)) => Some((wheel_mesh(r as f32, w as f32), [x as f32, y as f32, r as f32])),
        _ => None,
    };
    Ok(Truck { body: body.context("no truck in the model")?, trailer, wheel: wheel_mesh(TYRE_R, TYRE_W), trailer_wheel })
}

/// A wheel (hub at the origin, axle along y): a dark tyre with tread blocks, a light five-spoke rim
/// set into each face, so turning and rolling both show (truck-model.js wheelMesh).
pub fn wheel_mesh(r: f32, w: f32) -> Mesh {
    let mut m = Mesh::default();
    const TYRE: [u8; 3] = [34, 34, 37];
    const TREAD: [u8; 3] = [56, 56, 60];
    const RIM: [u8; 3] = [190, 192, 198];
    const HOLE: [u8; 3] = [62, 64, 70];
    const HUB: [u8; 3] = [120, 122, 128];
    let n = 36;
    let rim_r = 0.62 * r;
    let inset = 0.0012f32.min(w * 0.1);
    let bev = 0.0015f32.min(w * 0.12);
    let at = |a: f32, rr: f32, y: f32| [rr * a.sin(), y, rr * a.cos()];
    let v = |m: &mut Mesh, p: [f32; 3], nn: [f32; 3], c: [u8; 3]| -> u32 {
        m.v.push(V { p, n: nn, c: u32::from_le_bytes([c[0], c[1], c[2], 255]) });
        m.v.len() as u32 - 1
    };
    let quad = |m: &mut Mesh, a: u32, b: u32, c: u32, d: u32| m.i.extend_from_slice(&[a, b, c, a, c, d]);
    let tau = std::f32::consts::TAU;
    for k in 0..n {
        let (a0, a1) = (k as f32 / n as f32 * tau, (k + 1) as f32 / n as f32 * tau);
        let am = (a0 + a1) / 2.0;
        let c = if k % 2 == 1 { TYRE } else { TREAD };
        let rad = |a: f32| [a.sin(), 0.0, a.cos()];
        let q = [v(&mut m, at(a0, r, -w / 2.0 + bev), rad(a0), c), v(&mut m, at(a0, r, w / 2.0 - bev), rad(a0), c), v(&mut m, at(a1, r, w / 2.0 - bev), rad(a1), c), v(&mut m, at(a1, r, -w / 2.0 + bev), rad(a1), c)];
        quad(&mut m, q[0], q[1], q[2], q[3]);
        for s in [-1.0f32, 1.0] {
            let nb = [0.7 * am.sin(), 0.7 * s, 0.7 * am.cos()];
            let q = [v(&mut m, at(a0, r, s * (w / 2.0 - bev)), nb, TYRE), v(&mut m, at(a0, r - bev, s * w / 2.0), nb, TYRE), v(&mut m, at(a1, r - bev, s * w / 2.0), nb, TYRE), v(&mut m, at(a1, r, s * (w / 2.0 - bev)), nb, TYRE)];
            quad(&mut m, q[0], q[1], q[2], q[3]);
            let fnrm = [0.0, s, 0.0];
            let q = [v(&mut m, at(a0, r - bev, s * w / 2.0), fnrm, TYRE), v(&mut m, at(a0, rim_r, s * w / 2.0), fnrm, TYRE), v(&mut m, at(a1, rim_r, s * w / 2.0), fnrm, TYRE), v(&mut m, at(a1, r - bev, s * w / 2.0), fnrm, TYRE)];
            quad(&mut m, q[0], q[1], q[2], q[3]);
            let ln = [-am.sin(), 0.0, -am.cos()];
            let q = [v(&mut m, at(a0, rim_r, s * w / 2.0), ln, RIM), v(&mut m, at(a0, rim_r, s * (w / 2.0 - inset)), ln, RIM), v(&mut m, at(a1, rim_r, s * (w / 2.0 - inset)), ln, RIM), v(&mut m, at(a1, rim_r, s * w / 2.0), ln, RIM)];
            quad(&mut m, q[0], q[1], q[2], q[3]);
            let spoke = (((am * 5.0) / tau) % 1.0 - 0.5).abs() > 0.28;
            let y = s * (w / 2.0 - inset);
            let q = [v(&mut m, at(a0, rim_r, y), fnrm, RIM), v(&mut m, at(a0, 0.85 * rim_r, y), fnrm, RIM), v(&mut m, at(a1, 0.85 * rim_r, y), fnrm, RIM), v(&mut m, at(a1, rim_r, y), fnrm, RIM)];
            quad(&mut m, q[0], q[1], q[2], q[3]);
            let fc = if spoke { RIM } else { HOLE };
            let q = [v(&mut m, at(a0, 0.85 * rim_r, y), fnrm, fc), v(&mut m, at(a0, 0.3 * rim_r, y), fnrm, fc), v(&mut m, at(a1, 0.3 * rim_r, y), fnrm, fc), v(&mut m, at(a1, 0.85 * rim_r, y), fnrm, fc)];
            quad(&mut m, q[0], q[1], q[2], q[3]);
            let hub = v(&mut m, [0.0, y, 0.0], fnrm, HUB);
            let h1 = v(&mut m, at(a0, 0.3 * rim_r, y), fnrm, HUB);
            let h2 = v(&mut m, at(a1, 0.3 * rim_r, y), fnrm, HUB);
            m.i.extend_from_slice(&[hub, h1, h2]);
        }
    }
    m
}

/// A plain box (for when the model can't be had): centre, half sizes, colour.
pub fn box_mesh(c: [f32; 3], h: [f32; 3], col: [u8; 3], m: &mut Mesh) {
    let faces: [([f32; 3], [[f32; 3]; 4]); 6] = [
        ([1.0, 0.0, 0.0], [[1.0, -1.0, -1.0], [1.0, 1.0, -1.0], [1.0, 1.0, 1.0], [1.0, -1.0, 1.0]]),
        ([-1.0, 0.0, 0.0], [[-1.0, 1.0, -1.0], [-1.0, -1.0, -1.0], [-1.0, -1.0, 1.0], [-1.0, 1.0, 1.0]]),
        ([0.0, 1.0, 0.0], [[1.0, 1.0, -1.0], [-1.0, 1.0, -1.0], [-1.0, 1.0, 1.0], [1.0, 1.0, 1.0]]),
        ([0.0, -1.0, 0.0], [[-1.0, -1.0, -1.0], [1.0, -1.0, -1.0], [1.0, -1.0, 1.0], [-1.0, -1.0, 1.0]]),
        ([0.0, 0.0, 1.0], [[-1.0, -1.0, 1.0], [1.0, -1.0, 1.0], [1.0, 1.0, 1.0], [-1.0, 1.0, 1.0]]),
        ([0.0, 0.0, -1.0], [[-1.0, 1.0, -1.0], [1.0, 1.0, -1.0], [1.0, -1.0, -1.0], [-1.0, -1.0, -1.0]]),
    ];
    for (n, q) in faces {
        let base = m.v.len() as u32;
        for k in q {
            m.v.push(V { p: [c[0] + h[0] * k[0], c[1] + h[1] * k[1], c[2] + h[2] * k[2]], n, c: u32::from_le_bytes([col[0], col[1], col[2], 255]) });
        }
        m.i.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }
}

/// The fallback truck: a body and a cab, the SCX30's footprint.
pub fn fallback() -> Truck {
    let mut body = Mesh::default();
    box_mesh([0.0, 0.0, 0.045], [BODY_L / 2.0, BODY_W / 2.0 - 0.001, 0.018], [30, 58, 95], &mut body);
    box_mesh([-0.01, 0.0, 0.07], [0.045, BODY_W / 2.0 - 0.004, 0.012], [30, 58, 95], &mut body);
    Truck { body, trailer: None, wheel: wheel_mesh(TYRE_R, TYRE_W), trailer_wheel: None }
}

/// Where the four wheels are (body frame) and whether they steer.
pub const WHEELS: [(f32, f32, bool); 4] = [(WHEELBASE / 2.0, TRACK / 2.0, true), (WHEELBASE / 2.0, -TRACK / 2.0, true), (-WHEELBASE / 2.0, TRACK / 2.0, false), (-WHEELBASE / 2.0, -TRACK / 2.0, false)];

/// Ackermann: the inner front wheel turns more (steer: the bicycle angle, + left) → (left, right).
pub fn front_wheel_angles(steer: f32) -> (f32, f32) {
    if steer.abs() < 1e-4 {
        return (steer, steer);
    }
    let r = WHEELBASE / steer.tan();
    ((WHEELBASE / (r - TRACK / 2.0)).atan(), (WHEELBASE / (r + TRACK / 2.0)).atan())
}

/// Steering and rolling from the pose stream (truck-shape.js WheelMotion): moving, steering from
/// the path's curvature; standing, the last steering command; rolling, distance over the tyre.
#[derive(Default)]
pub struct WheelMotion {
    prev: Option<(f32, f32, f32, f64)>,
    v: f32,
    omega: f32,
    pub steer: f32,
    pub spin: f32,
}

impl WheelMotion {
    /// x, y, theta of the pose; t seconds; cmd: the steering being commanded (−1..1, + right) or None.
    pub fn update(&mut self, x: f32, y: f32, theta: f32, t: f64, cmd: Option<f32>) {
        let p = self.prev.replace((x, y, theta, t));
        let Some((px, py, pth, pt)) = p else { return };
        let dt = (t - pt) as f32;
        if !(dt > 1e-4) || dt > 1.0 {
            return;
        }
        let ds = (x - px) * pth.cos() + (y - py) * pth.sin();
        let dth = (theta - pth).sin().atan2((theta - pth).cos());
        self.spin += ds / TYRE_R;
        let a = (dt / 0.15).min(1.0);
        self.v += (ds / dt - self.v) * a;
        self.omega += (dth / dt - self.omega) * a;
        let target = if self.v.abs() > 0.03 { Some((WHEELBASE * self.omega / self.v).atan()) } else { cmd.map(|c| -c * MAX_STEER) };
        if let Some(t) = target {
            let t = t.clamp(-MAX_STEER, MAX_STEER);
            self.steer += (t - self.steer) * (dt / 0.08).min(1.0);
        }
    }
}

/// A proximity warning's colour from the clearance (truck-shape.js proximityWarning): None below
/// the warning distance (nothing to show), else green → amber → red as it closes in.
pub fn proximity(clear: Option<f32>) -> Option<(f32, [f32; 3])> {
    const NEAR: f32 = 0.15;
    const TOUCH: f32 = 0.04;
    let d = clear?;
    let level = ((NEAR - d) / (NEAR - TOUCH)).clamp(0.0, 1.0);
    if level <= 0.0 {
        return None;
    }
    let l = |a: f32, b: f32, t: f32| (a + (b - a) * t) / 255.0;
    let c = if level < 0.5 { [l(250.0, 249.0, level * 2.0), l(204.0, 115.0, level * 2.0), l(21.0, 22.0, level * 2.0)] } else { [l(249.0, 244.0, (level - 0.5) * 2.0), l(115.0, 63.0, (level - 0.5) * 2.0), l(22.0, 94.0, (level - 0.5) * 2.0)] };
    Some((level, c))
}
