//! The relay link: the cockpit's operator socket (/ws?role=operator) with a device token, as the
//! phone app signs in (POST /api/login). What the web VR view reads (public/js/vr-data.js):
//! brain_state (pose ~10 Hz), the brain's map (binary MAP1/MAP2 ~1 Hz, brain-link.js), the phone's
//! JPEG frames (~15 Hz). What it sends (vr-drive.js): pings for the phone's clock, sim_watch, and
//! 8-byte control frames at 50 Hz stamped with the phone's clock (protocol.js).

use anyhow::{anyhow, bail, Context, Result};
use serde::{Deserialize, Serialize};
use std::io::ErrorKind;
use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use tungstenite::client::IntoClientRequest;
use tungstenite::stream::MaybeTlsStream;
use tungstenite::Message;

#[derive(Serialize, Deserialize, Clone)]
pub struct Login {
    pub url: String,
    pub user: String,
    pub token: String,
}

fn login_path() -> std::path::PathBuf {
    let home = std::env::var("HOME").unwrap_or_else(|_| ".".into());
    std::path::Path::new(&home).join(".config/carpresence/frame-vr.json")
}

pub fn load_login() -> Option<Login> {
    serde_json::from_slice(&std::fs::read(login_path()).ok()?).ok()
}

/// `frame-vr login <https://host> <user>`: the password from stdin; keeps a year-long device token.
pub fn login(url: &str, user: &str) -> Result<()> {
    eprint!("password for {user} at {url}: ");
    let mut pw = String::new();
    std::io::stdin().read_line(&mut pw)?;
    let body = serde_json::json!({ "user": user, "password": pw.trim_end_matches(['\r', '\n']) });
    let mut res = ureq::post(format!("{}/api/login", url.trim_end_matches('/'))).config().http_status_as_error(false).build().send_json(&body)?;
    let v: serde_json::Value = serde_json::from_slice(&res.body_mut().read_to_vec()?)?;
    let token = v["token"].as_str().ok_or_else(|| anyhow!("login refused: {}", v["error"].as_str().unwrap_or("?")))?;
    let l = Login { url: url.trim_end_matches('/').into(), user: user.into(), token: token.into() };
    let p = login_path();
    std::fs::create_dir_all(p.parent().unwrap())?;
    std::fs::write(&p, serde_json::to_vec_pretty(&l)?)?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&p, std::fs::Permissions::from_mode(0o600))?;
    }
    println!("signed in; token kept in {}", p.display());
    Ok(())
}

fn get(l: &Login, path: &str) -> Result<Vec<u8>> {
    let mut res = ureq::get(format!("{}{}", l.url, path)).header("Authorization", format!("Bearer {}", l.token)).call().with_context(|| path.to_string())?;
    Ok(res.body_mut().read_to_vec()?)
}

/// The splat to show, as the web VR view picks it: the only one on the relay with a saved
/// placement, or `want` (an id). Downloads its Gaussians once into ~/frame-vr-data.
pub fn fetch_splat(l: &Login, want: Option<&str>) -> Result<(String, String)> {
    let list: Vec<serde_json::Value> = serde_json::from_slice(&get(l, "/api/splats")?)?;
    let placed: Vec<&serde_json::Value> = list.iter().filter(|e| e["align"]["T"].is_array() && e["gaussians"].is_object()).collect();
    let e = match want {
        Some(id) => placed.iter().find(|e| e["id"] == id).copied().ok_or_else(|| anyhow!("no placed splat {id} on the relay"))?,
        None if placed.len() == 1 => placed[0],
        None => bail!("{} placed splats on the relay: choose one with --splat <id> ({})", placed.len(), placed.iter().map(|e| e["id"].as_str().unwrap_or("?")).collect::<Vec<_>>().join(", ")),
    };
    let id = e["id"].as_str().unwrap_or("splat").to_string();
    let dir = std::path::Path::new(&std::env::var("HOME").unwrap_or_else(|_| ".".into())).join("frame-vr-data");
    std::fs::create_dir_all(&dir)?;
    let (gsp, json) = (dir.join(format!("{id}.gsp")), dir.join(format!("{id}.json")));
    let bytes = e["gaussians"]["bytes"].as_u64().unwrap_or(0);
    if std::fs::metadata(&gsp).map(|m| m.len()).unwrap_or(0) != bytes {
        println!("downloading the splat {id} ({:.0} MB)…", bytes as f64 / 1e6);
        std::fs::write(&gsp, get(l, &format!("/api/splats/{id}/gaussians"))?)?;
    }
    std::fs::write(&json, serde_json::to_vec(e)?)?; // the newest placement
    Ok((gsp.display().to_string(), json.display().to_string()))
}

/// The truck's solid model (public/models/truck-mesh.tms), from the relay, kept in ~/frame-vr-data.
pub fn fetch_model(l: &Login) -> Result<Vec<u8>> {
    let dir = std::path::Path::new(&std::env::var("HOME").unwrap_or_else(|_| ".".into())).join("frame-vr-data");
    let path = dir.join("truck-mesh.tms");
    match get(l, "/models/truck-mesh.tms") {
        Ok(b) if b.len() > 1000 => {
            std::fs::create_dir_all(&dir)?;
            std::fs::write(&path, &b)?;
            Ok(b)
        }
        _ => std::fs::read(&path).context("truck model: not on the relay and not kept"),
    }
}

#[derive(Clone, Copy, Default)]
pub struct Pose {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub theta: f32,
    pub pitch: f32,
    pub roll: f32,
}

/// The truck camera's lens and mount (camera-model.js normalizeCameraCal), from brain_state.
#[derive(Clone, Copy)]
pub struct CamCal {
    pub w: f32,
    pub h: f32,
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
    pub mount: [f32; 3],
    pub pitch_up: f32,
    pub yaw: f32,
    pub roll: f32,
}

impl Default for CamCal {
    /// vehicle-spec.js: 54° across, ~1" behind the front axle, 2.75" up, level
    fn default() -> Self {
        let fx = 320.0 / (27f32.to_radians()).tan();
        CamCal { w: 640.0, h: 480.0, fx, fy: fx, cx: 319.5, cy: 239.5, mount: [0.029, 0.0, 0.070], pitch_up: 0.0, yaw: 0.0, roll: 0.0 }
    }
}

/// What the view reads; written by the link thread.
pub struct State {
    pub connected: bool,
    pub pose: Option<(Instant, Pose)>,
    pub prev_pose: Option<(Instant, Pose)>,
    pub sim: bool,
    pub autonomy: bool,
    pub exploring: bool,
    pub following: bool,
    pub follow_label: String,
    pub nav_result: String,
    pub map_lost: bool,
    /// The phone's rollover state (FALLEN / UPRIGHT… / OK) and whether it was acknowledged
    pub rollover: Option<(String, bool)>,
    pub phone_online: Option<bool>,
    pub events: Vec<String>,
    pub cam: Option<CamCal>,
    /// The brain's goal and the route it plans there (map metres)
    pub goal: Option<(f32, f32)>,
    pub planned: Vec<(f32, f32)>,
    /// Clearance on each side (front, left, right, rear; m; None: nothing near) when it has data
    pub prox: Option<[Option<f32>; 4]>,
    /// The trailer's angle to the truck (rad, + : trailer swung left) when hitched
    pub trailer: Option<f32>,
    /// The truck's path (from the map)
    pub trail: Vec<[f32; 3]>,
    pub collision: bool,
    /// The perimeter ToF readings (m): front, left, right, rear (None: no reading)
    pub tof: Option<[Option<f32>; 4]>,
    /// The 8x8 depth sensor: its latest frame (distances mm, status, its fov) and when it came
    pub tof8: Option<(Vec<f32>, Vec<i64>, Option<f32>, Instant)>,
    /// Its calibration (yaw, pitch, roll deg; height trim mm; fov deg)
    pub tof8_cal: [f32; 5],
    /// The simulator's 8x8 zones, already projected into its camera (u, v, w, h normalised; m; obstacle)
    pub sim_zones: Vec<(f32, f32, f32, bool)>,
    /// The brain offers assisted driving (brain_state caps 'drive'), as of when
    pub can_drive: Option<Instant>,
    /// Top speed (m/s) in crawl and fast, from the brain's learned speed curve (brain_model)
    pub v_max: (f32, f32),
    /// The brain's voxels (map metres) and whether each is ground; map_seq bumps on each map
    pub voxels: Vec<([f32; 3], bool)>,
    pub map_seq: u64,
    /// The newest camera frame, RGBA
    pub frame: Option<(u64, u32, u32, Arc<Vec<u8>>)>,
    pub frames: u64,
    pub states: u64,
    /// Phone clock: offset from ours (ms), from the least-delayed ping
    pub clock_offset: Option<(f64, Instant)>,
    pub rtt_ms: Option<f64>,
}

fn now_ms() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_secs_f64() * 1e3
}

/// The brain's map: the voxels and the trail (brain-link.js applyBrainMap).
fn decode_map(b: &[u8]) -> Option<(Vec<([f32; 3], bool)>, Vec<[f32; 3]>)> {
    let u32at = |o: usize| b.get(o..o + 4).map(|s| u32::from_le_bytes(s.try_into().unwrap()) as usize);
    let magic = u32at(0)?;
    if (magic != 0x3150414d && magic != 0x3250414d) || b.len() < 68 {
        return None;
    }
    let (cols, rows) = (u32at(24)?, u32at(28)?);
    let (n_vox, n_trail) = (u32at(48)?, u32at(52)?);
    let mut o = 68 + cols * rows * 5;
    if b.len() < o + n_vox * 8 + n_trail * 12 {
        return None;
    }
    let i16at = |o: usize| i16::from_le_bytes([b[o], b[o + 1]]) as f32 / 1000.0;
    let mut out = Vec::with_capacity(n_vox);
    for _ in 0..n_vox {
        out.push(([i16at(o), i16at(o + 2), i16at(o + 4)], b[o + 7] == 1));
        o += 8;
    }
    let f32at = |o: usize| f32::from_le_bytes(b[o..o + 4].try_into().unwrap());
    let trail = (0..n_trail).map(|i| [f32at(o + i * 12), f32at(o + i * 12 + 4), f32at(o + i * 12 + 8)]).collect();
    Some((out, trail))
}

impl Default for State {
    fn default() -> Self {
        State {
            connected: false, pose: None, prev_pose: None, sim: false, autonomy: false, exploring: false, following: false,
            follow_label: String::new(), nav_result: String::new(), map_lost: false, rollover: None, phone_online: None,
            events: Vec::new(), cam: None, goal: None, planned: Vec::new(), prox: None, trailer: None, trail: Vec::new(),
            collision: false, tof: None, tof8: None, tof8_cal: [0.0, 0.0, 0.0, 0.0, 60.0], sim_zones: Vec::new(),
            can_drive: None, v_max: V_MAX_PHYSICS,
            voxels: Vec::new(), map_seq: 0, frame: None, frames: 0, states: 0, clock_offset: None, rtt_ms: None,
        }
    }
}

/// Top speeds without a learned curve (navigation.js maxSpeed from vehicle-spec.js: 7.4 V, 5000 KV,
/// 131.58:1, 35 mm tyres → 0.515 m/s; crawl allows 225 of the 500 µs).
pub const V_MAX_PHYSICS: (f32, f32) = (0.515 * 225.0 / 500.0, 0.515);

/// What a navigation result means, in words (as the web view's labels).
pub fn nav_text(r: &str) -> &str {
    match r {
        "lidar-unavailable" => "Lidar unavailable: stopped",
        "depth-unavailable" => "Front depth unavailable: stopped",
        "localization-lost" => "Tracking lost: stopped",
        "planning-limit" => "Route search limit: stopped",
        "terrain-unsafe" => "Unsafe tilt: stopped",
        "stopped-short" => "Stopped short",
        "unreachable" => "No way there",
        "rejected" => "Goal rejected",
        "arrived" => "Arrived",
        "arrived-adjusted" => "Arrived at the nearest clear point",
        other => other,
    }
}

pub struct Link {
    pub state: Arc<Mutex<State>>,
    /// Control frames handed to the socket (and of those, sent on it)
    pub controls_queued: Arc<std::sync::atomic::AtomicU64>,
    out: mpsc::Sender<String>,
    pub drive: Arc<Mutex<DriveInput>>,
}

#[derive(Clone, Copy, Default)]
pub struct DriveInput {
    pub steering: f32,
    pub throttle: f32,
    pub held: bool,     // driving is live (switched on, nothing else using the triggers)
    pub estop: bool,
    pub enabled: bool,  // "Drive from this headset" (--drive starts with it on)
    pub fast: bool,     // off: crawl mode (the cockpit's default)
    pub assist: bool,   // send speed + turn for the brain's assist when it offers it
}

impl Link {
    pub fn start(l: Login) -> Link {
        let state = Arc::new(Mutex::new(State::default()));
        let (tx, rx) = mpsc::channel::<String>();
        let drive = Arc::new(Mutex::new(DriveInput::default()));
        let st = state.clone();
        std::thread::Builder::new().name("relay".into()).spawn(move || {
            let mut backoff = 500u64;
            loop {
                match run(&l, &st, &rx) {
                    Ok(()) => {}
                    Err(e) => eprintln!("relay: {e:#}"),
                }
                st.lock().unwrap().connected = false;
                std::thread::sleep(Duration::from_millis(backoff));
                backoff = (backoff * 2).min(8000);
            }
        }).expect("relay thread");
        let link = Link { state, out: tx.clone(), drive, controls_queued: Arc::new(std::sync::atomic::AtomicU64::new(0)) };
        link.start_driver();
        link
    }

    /// A message for the truck (or the shared simulator): {"type": … first, as the relay requires.
    pub fn send(&self, v: serde_json::Value) {
        let _ = self.out.send(v.to_string());
    }
    pub fn brain_cmd(&self, cmd: &str) {
        self.send(serde_json::json!({ "type": "brain_cmd", "cmd": cmd }));
    }
    pub fn goto(&self, x: f32, y: f32) {
        self.send(serde_json::json!({ "type": "brain_cmd", "cmd": "goto", "x": (x * 1000.0).round() / 1000.0, "y": (y * 1000.0).round() / 1000.0 }));
    }
    pub fn honk(&self) {
        let seed = SystemTime::now().duration_since(UNIX_EPOCH).unwrap().subsec_nanos() & 0x7fff_ffff;
        self.send(serde_json::json!({ "type": "honk", "seed": seed }));
    }

    /// 50 Hz control frames while driving, E-STOP is on, or 400 ms of neutral after release
    /// (vr-drive.js), stamped with the phone's clock so the truck drops stale ones.
    fn start_driver(&self) {
        let (state, drive, out, queued) = (self.state.clone(), self.drive.clone(), self.out.clone(), self.controls_queued.clone());
        std::thread::Builder::new().name("drive".into()).spawn(move || {
            let mut seq = 0u8;
            let mut last_active = Instant::now() - Duration::from_secs(10);
            let mut cancelled = false;
            let mut last_drive = Instant::now() - Duration::from_secs(1);
            loop {
                std::thread::sleep(Duration::from_millis(19));
                let d = *drive.lock().unwrap();
                let dz = |v: f32| if v.abs() < 0.06 { 0.0 } else { v.clamp(-1.0, 1.0) };
                let on = d.enabled && d.held && !d.estop;
                let (steer, thr) = if on { (dz(d.steering), dz(d.throttle)) } else { (0.0, 0.0) };
                let manual = steer != 0.0 || thr != 0.0;
                if manual {
                    last_active = Instant::now();
                }
                let (offset, autonomy) = {
                    let s = state.lock().unwrap();
                    (s.clock_offset.filter(|(_, t)| t.elapsed() < Duration::from_secs(5)).map(|(o, _)| o), s.autonomy)
                };
                if manual && autonomy && !cancelled {
                    let _ = out.send(r#"{"type":"brain_cmd","cmd":"clearGoal"}"#.into());
                    cancelled = true;
                }
                if !manual {
                    cancelled = false;
                }
                let live = manual || (d.enabled && d.estop) || last_active.elapsed() < Duration::from_millis(400);
                if !d.enabled || !live {
                    continue;
                }
                // Assisted (vr-drive.js): the brain offers it and assist is on: speed + turn at 30 Hz,
                // the brain turns them into throttle and steering (E-STOP stays a raw frame)
                let (can_drive, v_max) = {
                    let s = state.lock().unwrap();
                    (s.can_drive.is_some_and(|t| t.elapsed() < Duration::from_millis(600)), s.v_max)
                };
                if d.assist && can_drive && !d.estop {
                    if last_drive.elapsed() < Duration::from_millis(33) {
                        continue;
                    }
                    last_drive = Instant::now();
                    let v = thr * if d.fast { v_max.1 } else { v_max.0 };
                    let k = (-steer * 0.56f32).tan() / 0.099; // navigation.js curvatureForSteering: steerSign −1, 0.56 rad, 99 mm
                    let mut msg = serde_json::json!({ "type": "drive", "v": (v * 1e4).round() / 1e4, "k": (k * 1e3).round() / 1e3, "steering": (steer * 1e3).round() / 1e3, "throttle": (thr * 1e3).round() / 1e3, "hold": false, "crawl": !d.fast });
                    if let Some(o) = offset {
                        msg["t"] = serde_json::json!((now_ms() + o).round() as i64);
                        msg["ttl"] = serde_json::json!(1500);
                    }
                    queued.fetch_add(1, Ordering::Relaxed);
                    let _ = out.send(msg.to_string());
                    continue;
                }
                seq = seq.wrapping_add(1);
                let mut p = [0u8; 8];
                p[0] = 0xA5;
                p[1] = seq;
                p[2..4].copy_from_slice(&((steer * 1000.0).round() as i16).to_le_bytes());
                p[4..6].copy_from_slice(&(((if d.estop { 0.0 } else { thr }) * 1000.0).round() as i16).to_le_bytes());
                let trim_code = 16u8; // trim 0
                p[6] = (if !d.estop { 0x01 } else { 0 }) | (if d.fast { 0 } else { 0x02 }) | (if d.estop { 0x04 } else { 0 }) | (trim_code << 3);
                p[7] = p[..7].iter().fold(0u8, |c, b| c ^ b);
                let mut msg = serde_json::json!({ "type": "control", "packet": p.to_vec() });
                if let Some(o) = offset {
                    msg["t"] = serde_json::json!((now_ms() + o).round() as i64);
                    msg["ttl"] = serde_json::json!(1500);
                }
                let text = msg.to_string();
                if queued.fetch_add(1, Ordering::Relaxed) == 0 {
                    println!("drive: first control frame {text}");
                }
                let _ = out.send(text);
            }
        }).expect("drive thread");
    }
}

fn run(l: &Login, st: &Arc<Mutex<State>>, rx: &mpsc::Receiver<String>) -> Result<()> {
    let ws_url = format!("{}/ws?role=operator", l.url.replacen("https://", "wss://", 1).replacen("http://", "ws://", 1));
    let mut req = ws_url.as_str().into_client_request()?;
    req.headers_mut().insert("Authorization", format!("Bearer {}", l.token).parse()?);
    let (mut ws, _) = tungstenite::connect(req).context("connecting to the relay")?;
    let sock: &TcpStream = match ws.get_ref() {
        MaybeTlsStream::Plain(s) => s,
        MaybeTlsStream::Rustls(s) => s.get_ref(),
        _ => bail!("unexpected stream"),
    };
    sock.set_read_timeout(Some(Duration::from_millis(10)))?;
    sock.set_nodelay(true)?;
    st.lock().unwrap().connected = true;
    println!("relay: connected to {}", l.url);

    let mut sent_pings: Vec<(u64, f64)> = Vec::new();
    let mut samples: Vec<(f64, f64)> = Vec::new(); // (rtt, offset)
    let (mut ping_id, mut last_ping, mut last_watch) = (0u64, Instant::now() - Duration::from_secs(5), Instant::now() - Duration::from_secs(5));
    let decoding = Arc::new(AtomicBool::new(false));
    loop {
        // Outgoing: the drive thread's frames, pings (the phone's clock), sim_watch
        while let Ok(m) = rx.try_recv() {
            ws.send(Message::text(m))?;
        }
        if last_ping.elapsed() > Duration::from_secs(1) {
            last_ping = Instant::now();
            ping_id += 1;
            let t = now_ms();
            sent_pings.push((ping_id, t));
            if sent_pings.len() > 20 {
                sent_pings.remove(0);
            }
            ws.send(Message::text(serde_json::json!({ "type": "ping", "id": ping_id, "t": t.round() as i64 }).to_string()))?;
        }
        if last_watch.elapsed() > Duration::from_secs(2) {
            last_watch = Instant::now();
            let real = { let s = st.lock().unwrap(); !s.sim && s.pose.is_some_and(|(t, _)| t.elapsed() < Duration::from_secs(3)) };
            if !real {
                ws.send(Message::text(r#"{"type":"sim_watch"}"#))?;
            }
        }
        let msg = match ws.read() {
            Ok(m) => m,
            Err(tungstenite::Error::Io(e)) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => continue,
            Err(e) => return Err(e.into()),
        };
        match msg {
            Message::Binary(b) => {
                if let Some((v, trail)) = decode_map(&b) {
                    let mut s = st.lock().unwrap();
                    s.voxels = v;
                    s.trail = trail;
                    s.map_seq += 1;
                } else if b.len() > 2 && b[0] == 0xff && b[1] == 0xd8 && !decoding.swap(true, Ordering::AcqRel) {
                    let (st2, dec) = (st.clone(), decoding.clone());
                    std::thread::spawn(move || {
                        let opts = zune_jpeg::zune_core::options::DecoderOptions::default().jpeg_set_out_colorspace(zune_jpeg::zune_core::colorspace::ColorSpace::RGBA);
                        let mut d = zune_jpeg::JpegDecoder::new_with_options(&b[..], opts);
                        if let Ok(px) = d.decode() {
                            if let Some((w, h)) = d.dimensions() {
                                let mut s = st2.lock().unwrap();
                                s.frames += 1;
                                s.frame = Some((s.frames, w as u32, h as u32, Arc::new(px)));
                            }
                        }
                        dec.store(false, Ordering::Release);
                    });
                }
            }
            Message::Text(t) => {
                let Ok(v) = serde_json::from_str::<serde_json::Value>(&t) else { continue };
                match v["type"].as_str() {
                    Some("pong") => {
                        let t0 = v["id"].as_u64().and_then(|id| sent_pings.iter().find(|p| p.0 == id).map(|p| p.1)).or(v["t"].as_f64());
                        if let (Some(t0), Some(phone)) = (t0, v["phone"].as_f64()) {
                            let rtt = now_ms() - t0;
                            samples.push((rtt, phone - (t0 + rtt / 2.0)));
                            if samples.len() > 8 {
                                samples.remove(0);
                            }
                            let mut by_rtt = samples.clone();
                            by_rtt.sort_by(|a, b| a.0.total_cmp(&b.0));
                            let mut s = st.lock().unwrap();
                            s.rtt_ms = Some(by_rtt[by_rtt.len() / 2].0);
                            s.clock_offset = Some((by_rtt[0].1, Instant::now()));
                        }
                    }
                    Some("brain_state") => {
                        let d = &v["data"];
                        let p = &d["pose"];
                        if let (Some(x), Some(y)) = (p["x"].as_f64(), p["y"].as_f64()) {
                            let a = &d["attitude"];
                            let pose = Pose {
                                x: x as f32,
                                y: y as f32,
                                z: p["z"].as_f64().unwrap_or(0.0) as f32,
                                theta: p["theta"].as_f64().unwrap_or(0.0) as f32,
                                pitch: a["pitch"].as_f64().unwrap_or(0.0) as f32,
                                roll: a["roll"].as_f64().unwrap_or(0.0) as f32,
                            };
                            let mut s = st.lock().unwrap();
                            s.prev_pose = s.pose;
                            s.pose = Some((Instant::now(), pose));
                            s.sim = d["sim"].as_bool().unwrap_or(false);
                            s.autonomy = d["autonomyActive"].as_bool().unwrap_or(false) || d["follow"]["active"].as_bool().unwrap_or(false);
                            s.exploring = d["autoExplore"].as_bool().unwrap_or(false);
                            s.following = d["follow"]["active"].as_bool().unwrap_or(false);
                            s.follow_label = d["follow"]["message"].as_str().or(d["follow"]["state"].as_str()).unwrap_or("").to_string();
                            let nr = d["navigationResult"].as_str().unwrap_or("").to_string();
                            if !nr.is_empty() && nr != s.nav_result {
                                s.events.push(nav_text(&nr).to_string());
                            }
                            s.nav_result = nr;
                            s.map_lost = d["mapLost"].as_bool().unwrap_or(false);
                            s.goal = d["goal"]["x"].as_f64().zip(d["goal"]["y"].as_f64()).map(|(x, y)| (x as f32, y as f32));
                            s.planned = d["plannedPath"].as_array().map(|a| a.iter().filter_map(|p| Some((p["x"].as_f64()? as f32, p["y"].as_f64()? as f32))).collect()).unwrap_or_default();
                            let pr = &d["prox"];
                            s.prox = pr.is_object().then(|| ["front", "left", "right", "rear"].map(|k| pr[k].as_f64().map(|v| v as f32)));
                            let tr = &d["trailer"];
                            s.collision = d["collisionDetected"].as_bool().unwrap_or(false);
                            if d["caps"].as_array().is_some_and(|c| c.iter().any(|x| x == "drive")) {
                                s.can_drive = Some(Instant::now());
                            }
                            let tf = &d["tof"];
                            s.tof = tf.is_object().then(|| ["front", "left", "right", "rear"].map(|k| tf[k].as_f64().filter(|v| *v > 0.0).map(|v| v as f32)));
                            let tc = &d["tofCalibration"];
                            if tc.is_object() {
                                let g = |k: &str, d: f32| tc[k].as_f64().map(|v| v as f32).unwrap_or(d);
                                s.tof8_cal = [g("yawDeg", 0.0), g("pitchDeg", 0.0), g("rollDeg", 0.0), g("offsetMm", 0.0), g("fovDeg", 60.0)];
                            }
                            s.sim_zones = d["projectedTofZones"].as_array().map(|a| {
                                a.iter().filter_map(|z| Some((z["uNorm"].as_f64()? as f32, z["vNorm"].as_f64()? as f32, z["distM"].as_f64()? as f32, z["isObstacle"].as_bool().unwrap_or(false)))).collect()
                            }).unwrap_or_default();
                            s.trailer = tr.is_object().then(|| if tr["fresh"].as_bool().unwrap_or(false) { tr["phiDeg"].as_f64().unwrap_or(0.0) as f32 } else { 0.0 }.to_radians());
                            s.states += 1;
                            let c = &d["cameraCalibration"];
                            let k = if c["K"].is_object() { &c["K"] } else { c };
                            if let (Some(w), Some(h), Some(fx)) = (c["w"].as_f64(), c["h"].as_f64(), k["fx"].as_f64()) {
                                let m = &c["mount"];
                                let f = |v: &serde_json::Value, d: f32| v.as_f64().map(|x| x as f32).unwrap_or(d);
                                s.cam = Some(CamCal {
                                    w: w as f32,
                                    h: h as f32,
                                    fx: fx as f32,
                                    fy: f(&k["fy"], fx as f32),
                                    cx: f(&k["cx"], w as f32 / 2.0 - 0.5),
                                    cy: f(&k["cy"], h as f32 / 2.0 - 0.5),
                                    mount: [f(&m["x"], 0.029), f(&m["y"], 0.0), f(&m["z"], 0.070)],
                                    pitch_up: f(&m["pitchUpRad"], 0.0),
                                    yaw: f(&m["yawRad"], 0.0),
                                    roll: f(&m["rollRad"], 0.0),
                                });
                            }
                        }
                    }
                    Some("brain_model") => {
                        // The learned ESC curve (speed-curve.js): its 20 µs bins forward; the top speeds
                        // are the bins at the crawl limit (225 µs) and full (500 µs) when they have data
                        let f = &v["speedCurve"]["f"];
                        if let Some(bins) = f.as_array() {
                            let at = |i: usize| bins.get(i).and_then(|b| Some((b[0].as_f64()? as f32, b[1].as_f64()? as f32))).filter(|(v, w)| *w > 0.0 && *v > 0.0).map(|(v, _)| v);
                            let mut s = st.lock().unwrap();
                            s.v_max = (at(11).unwrap_or(V_MAX_PHYSICS.0), at(24).unwrap_or(V_MAX_PHYSICS.1));
                        }
                    }
                    Some("tof8x8") => {
                        let d = &v["data"];
                        if let (Some(dist), Some(stat)) = (d["distancesMm"].as_array(), d["status"].as_array()) {
                            if dist.len() == 64 && stat.len() == 64 {
                                let mut s = st.lock().unwrap();
                                s.tof8 = Some((dist.iter().map(|x| x.as_f64().unwrap_or(f64::NAN) as f32).collect(), stat.iter().map(|x| x.as_i64().unwrap_or(0)).collect(), d["fovDeg"].as_f64().map(|v| v as f32), Instant::now()));
                            }
                        }
                    }
                    Some("rollover") => {
                        let mut s = st.lock().unwrap();
                        if let Some(state) = v["state"].as_str() {
                            s.rollover = Some((state.to_string(), v["acked"].as_bool().unwrap_or(false)));
                        }
                    }
                    Some("phone_status") => {
                        let mut s = st.lock().unwrap();
                        let d = &v["data"];
                        if let Some(b) = d["phoneOnline"].as_bool() {
                            s.phone_online = Some(b);
                        }
                        if let Some(state) = d["ble"]["rolloverState"].as_str() {
                            s.rollover = Some((state.to_string(), d["ble"]["rolloverAcked"].as_bool().unwrap_or(false)));
                        }
                    }
                    Some("brain_event") if matches!(v["event"].as_str(), Some("mapCleared" | "stitched" | "rollover")) => {
                        let mut s = st.lock().unwrap();
                        let e = v["event"].as_str().unwrap_or("");
                        s.events.push(match e { "mapCleared" => "Map cleared", "stitched" => "Map stitched", _ => "Truck tipped over" }.to_string());
                        s.pose = None;
                        s.prev_pose = None;
                    }
                    _ => {}
                }
            }
            Message::Close(_) => bail!("the relay closed the socket"),
            _ => {}
        }
    }
}
