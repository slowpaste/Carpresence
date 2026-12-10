//! The panels: drawn on the CPU (tiny-skia shapes, fontdue text in Noto Sans) into premultiplied
//! RGBA pixmaps that the renderer shows as textures.
//!
//!   - the wrist menu (left wrist, worked with the right laser): tabs Drive / View / Status, big
//!     labelled buttons, switches and sliders that show their value
//!   - the status strip (low in the view): link, view, what the truck is doing; E-STOP takes it over
//!
//! draw_menu also returns where each control is (Hit), for the laser.

use anyhow::{bail, Result};
use std::collections::HashMap;
use tiny_skia::{Color, FillRule, Paint, Path, PathBuilder, Pixmap, Transform};

pub const MENU_W: u32 = 800;
pub const MENU_H: u32 = 760;
pub const STRIP_W: u32 = 960;
pub const STRIP_H: u32 = 150;

const BG: [u8; 4] = [16, 20, 28, 236];
const CARD: [u8; 4] = [34, 41, 54, 255];
const CARD_HOVER: [u8; 4] = [48, 58, 76, 255];
const ACCENT: [u8; 4] = [59, 130, 246, 255];
const ON: [u8; 4] = [34, 197, 94, 255];
const WARN: [u8; 4] = [245, 158, 11, 255];
const DANGER: [u8; 4] = [220, 38, 38, 255];
const TEXT: [u8; 4] = [241, 245, 249, 255];
const DIM: [u8; 4] = [148, 163, 184, 255];

pub struct Fonts {
    regular: fontdue::Font,
    bold: fontdue::Font,
    cache: HashMap<(char, u32, bool), (fontdue::Metrics, Vec<u8>)>,
}

fn load_font(names: &[&str]) -> Result<fontdue::Font> {
    for n in names {
        if let Ok(b) = std::fs::read(n) {
            if let Ok(f) = fontdue::Font::from_bytes(b, fontdue::FontSettings::default()) {
                return Ok(f);
            }
        }
    }
    bail!("no font found ({})", names.join(", "))
}

impl Fonts {
    pub fn load() -> Result<Fonts> {
        let regular = load_font(&["/usr/share/fonts/noto/NotoSans-Regular.ttf", "/usr/share/fonts/noto/NotoSans-Medium.ttf", "/usr/share/fonts/TTF/DejaVuSans.ttf"])?;
        let bold = load_font(&["/usr/share/fonts/noto/NotoSans-SemiBold.ttf", "/usr/share/fonts/noto/NotoSans-Bold.ttf", "/usr/share/fonts/noto/NotoSans-Medium.ttf"]).unwrap_or_else(|_| regular.clone());
        Ok(Fonts { regular, bold, cache: HashMap::new() })
    }

    fn glyph(&mut self, c: char, px: f32, bold: bool) -> &(fontdue::Metrics, Vec<u8>) {
        let key = (c, (px * 4.0) as u32, bold);
        if !self.cache.contains_key(&key) {
            let f = if bold { &self.bold } else { &self.regular };
            let g = f.rasterize(c, px);
            self.cache.insert(key, g);
        }
        &self.cache[&key]
    }

    pub fn width(&mut self, s: &str, px: f32, bold: bool) -> f32 {
        s.chars().map(|c| self.glyph(c, px, bold).0.advance_width).sum()
    }

    /// Text with its baseline at y; align: 0 left of x, 0.5 centred on x, 1 right of x.
    pub fn text(&mut self, pm: &mut Pixmap, x: f32, y: f32, px: f32, bold: bool, col: [u8; 4], s: &str, align: f32) {
        let mut pen = x - self.width(s, px, bold) * align;
        let (w, h) = (pm.width() as i32, pm.height() as i32);
        for c in s.chars() {
            let (m, cov) = self.glyph(c, px, bold).clone();
            let gx = (pen + m.xmin as f32).round() as i32;
            let gy = (y - m.height as f32 - m.ymin as f32).round() as i32;
            let data = pm.data_mut();
            for j in 0..m.height as i32 {
                for i in 0..m.width as i32 {
                    let (px_, py_) = (gx + i, gy + j);
                    if px_ < 0 || py_ < 0 || px_ >= w || py_ >= h {
                        continue;
                    }
                    let a = cov[(j * m.width as i32 + i) as usize] as u32 * col[3] as u32 / 255;
                    if a == 0 {
                        continue;
                    }
                    let o = ((py_ * w + px_) * 4) as usize;
                    for k in 0..3 {
                        data[o + k] = ((col[k] as u32 * a + data[o + k] as u32 * (255 - a)) / 255) as u8;
                    }
                    data[o + 3] = (a + data[o + 3] as u32 * (255 - a) / 255) as u8;
                }
            }
            pen += m.advance_width;
        }
    }
}

fn rrect(x: f32, y: f32, w: f32, h: f32, r: f32) -> Path {
    let r = r.min(w / 2.0).min(h / 2.0);
    let k = 0.5523 * r;
    let mut pb = PathBuilder::new();
    pb.move_to(x + r, y);
    pb.line_to(x + w - r, y);
    pb.cubic_to(x + w - r + k, y, x + w, y + r - k, x + w, y + r);
    pb.line_to(x + w, y + h - r);
    pb.cubic_to(x + w, y + h - r + k, x + w - r + k, y + h, x + w - r, y + h);
    pb.line_to(x + r, y + h);
    pb.cubic_to(x + r - k, y + h, x, y + h - r + k, x, y + h - r);
    pb.line_to(x, y + r);
    pb.cubic_to(x, y + r - k, x + r - k, y, x + r, y);
    pb.close();
    pb.finish().unwrap()
}

fn fill(pm: &mut Pixmap, p: &Path, c: [u8; 4]) {
    let mut paint = Paint::default();
    paint.set_color(Color::from_rgba8(c[0], c[1], c[2], c[3]));
    paint.anti_alias = true;
    pm.fill_path(p, &paint, FillRule::Winding, Transform::identity(), None);
}

fn circle(pm: &mut Pixmap, x: f32, y: f32, r: f32, c: [u8; 4]) {
    if let Some(p) = PathBuilder::from_circle(x, y, r) {
        fill(pm, &p, c);
    }
}

/// What the wrist menu shows.
#[derive(Clone, PartialEq, Default)]
pub struct MenuModel {
    pub tab: u8,
    pub relay: bool,
    pub drive_on: bool,
    pub crawl: bool,
    pub exploring: bool,
    pub following: bool,
    pub autonomy: bool,
    pub recover: Option<String>, // actionable: its label
    pub rollover: String,
    pub clear_confirm: bool,
    pub driver_view: bool,
    pub scale_idx: usize,
    pub scale_labels: Vec<String>,
    pub splat_on: bool,
    pub opacity: f32,
    pub points_on: bool,
    pub picture_on: bool,
    pub foveation: Option<u8>, // None: not available
    pub cutaway: bool,
    pub floor_on: bool,
    pub trail_on: bool,
    pub path_on: bool,
    pub point_size: u8,
    pub cam_dist: usize,
    pub cam_opacity: f32,
    pub driver_style: u8,
    pub lift: f32,
    pub colour_camera: bool,
    pub zones_on: bool,
    pub smoothing: u8,
    pub assist: bool,
    pub assist_offered: bool,
    pub status: Vec<(String, String)>,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Action {
    Tab(u8),
    DriveToggle,
    Speed(bool), // crawl
    Explore,
    Follow,
    StopAutonomy,
    Honk,
    Recover,
    ClearMap,
    View(bool), // driver
    Scale(usize),
    SplatToggle,
    Opacity, // the fraction comes from where the slider was hit
    PointsToggle,
    PictureToggle,
    ResetView,
    Foveation(u8),
    Cutaway,
    FloorToggle,
    TrailToggle,
    PathToggle,
    PointSize(u8),
    CamDist(usize),
    CamOpacity,
    DriverStyle(u8),
    Lift(i8), // -1 lower, 0 back to level, +1 higher
    Colours(bool), // camera
    ZonesToggle,
    Smoothing(u8),
    AssistToggle,
}

pub const SMOOTHING_S: [f32; 3] = [0.3, 0.8, 2.0];

pub const CAM_DISTS: [f32; 4] = [0.5, 1.0, 1.5, 3.0];

#[derive(Clone, Copy, Debug)]
pub struct Hit {
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
    pub action: Action,
    pub enabled: bool,
}

impl Hit {
    pub fn contains(&self, x: f32, y: f32) -> bool {
        x >= self.x0 && x <= self.x1 && y >= self.y0 && y <= self.y1
    }
}

struct Painter<'a> {
    pm: Pixmap,
    f: &'a mut Fonts,
    hits: Vec<Hit>,
    hover: Option<(f32, f32)>,
    pressed: bool,
}

impl Painter<'_> {
    fn card(&mut self, x: f32, y: f32, w: f32, h: f32, base: [u8; 4], action: Option<Action>, enabled: bool) -> bool {
        let hov = enabled && action.is_some() && self.hover.is_some_and(|(hx, hy)| hx >= x && hx <= x + w && hy >= y && hy <= y + h);
        let mut c = if hov && base == CARD { CARD_HOVER } else { base };
        if hov && base != CARD {
            c = [c[0].saturating_add(24), c[1].saturating_add(24), c[2].saturating_add(24), c[3]];
        }
        if hov && self.pressed {
            c = [c[0] / 4 * 3, c[1] / 4 * 3, c[2] / 4 * 3, c[3]];
        }
        if !enabled {
            c = [c[0] / 2 + 8, c[1] / 2 + 10, c[2] / 2 + 14, c[3]];
        }
        fill(&mut self.pm, &rrect(x, y, w, h, 16.0), c);
        if hov {
            // a thin bright edge: where the laser is
            let mut paint = Paint::default();
            paint.set_color(Color::from_rgba8(147, 197, 253, 255));
            paint.anti_alias = true;
            let stroke = tiny_skia::Stroke { width: 3.0, ..Default::default() };
            self.pm.stroke_path(&rrect(x + 1.5, y + 1.5, w - 3.0, h - 3.0, 15.0), &paint, &stroke, Transform::identity(), None);
        }
        if let Some(a) = action {
            self.hits.push(Hit { x0: x, y0: y, x1: x + w, y1: y + h, action: a, enabled });
        }
        hov
    }

    fn button(&mut self, x: f32, y: f32, w: f32, h: f32, label: &str, sub: Option<&str>, base: [u8; 4], action: Action, enabled: bool) {
        self.card(x, y, w, h, base, Some(action), enabled);
        let col = if enabled { TEXT } else { DIM };
        match sub {
            Some(s) => {
                self.f.text(&mut self.pm, x + w / 2.0, y + h / 2.0 - 2.0, 30.0, true, col, label, 0.5);
                let subc = if base == CARD || !enabled { DIM } else { [240, 253, 244, 235] };
                self.f.text(&mut self.pm, x + w / 2.0, y + h / 2.0 + 26.0, 20.0, false, subc, s, 0.5);
            }
            None => self.f.text(&mut self.pm, x + w / 2.0, y + h / 2.0 + 11.0, 30.0, true, col, label, 0.5),
        }
    }

    /// A row with a label on the left and a switch on the right.
    fn switch(&mut self, x: f32, y: f32, w: f32, h: f32, label: &str, sub: Option<&str>, on: bool, action: Action) {
        self.card(x, y, w, h, CARD, Some(action), true);
        let ty = if sub.is_some() { y + h / 2.0 - 2.0 } else { y + h / 2.0 + 11.0 };
        self.f.text(&mut self.pm, x + 24.0, ty, 30.0, true, TEXT, label, 0.0);
        if let Some(s) = sub {
            self.f.text(&mut self.pm, x + 24.0, y + h / 2.0 + 26.0, 20.0, false, DIM, s, 0.0);
        }
        let (sw, sh) = (76.0, 42.0);
        let (sx, sy) = (x + w - sw - 22.0, y + (h - sh) / 2.0);
        fill(&mut self.pm, &rrect(sx, sy, sw, sh, sh / 2.0), if on { ON } else { [71, 85, 105, 255] });
        circle(&mut self.pm, if on { sx + sw - sh / 2.0 } else { sx + sh / 2.0 }, sy + sh / 2.0, sh / 2.0 - 5.0, [255, 255, 255, 255]);
    }

    /// Choices side by side; the chosen one filled.
    fn segmented(&mut self, x: f32, y: f32, w: f32, h: f32, labels: &[&str], chosen: usize, actions: &[Action]) {
        fill(&mut self.pm, &rrect(x, y, w, h, 16.0), CARD);
        let n = labels.len() as f32;
        let cw = (w - 8.0) / n;
        for (i, l) in labels.iter().enumerate() {
            let cx = x + 4.0 + cw * i as f32;
            let base = if i == chosen { ACCENT } else { CARD };
            self.card(cx, y + 4.0, cw - 4.0 * (i as f32 + 1.0 < n) as i32 as f32, h - 8.0, base, Some(actions[i]), true);
            self.f.text(&mut self.pm, cx + cw / 2.0, y + h / 2.0 + 10.0, 27.0, i == chosen, TEXT, l, 0.5);
        }
    }

    fn slider(&mut self, x: f32, y: f32, w: f32, h: f32, label: &str, v: f32, action: Action, enabled: bool) {
        self.card(x, y, w, h, CARD, Some(action), enabled);
        self.f.text(&mut self.pm, x + 24.0, y + 36.0, 22.0, false, DIM, label, 0.0);
        self.f.text(&mut self.pm, x + w - 24.0, y + 36.0, 22.0, true, if enabled { TEXT } else { DIM }, &format!("{}%", (v * 100.0).round()), 1.0);
        let (tx, tw, ty) = (x + 24.0, w - 48.0, y + h - 24.0);
        fill(&mut self.pm, &rrect(tx, ty - 4.0, tw, 8.0, 4.0), [71, 85, 105, 255]);
        fill(&mut self.pm, &rrect(tx, ty - 4.0, tw * v, 8.0, 4.0), if enabled { ACCENT } else { DIM });
        circle(&mut self.pm, tx + tw * v, ty, 13.0, [255, 255, 255, 255]);
    }
}

/// The slider's track (for turning a hit into a value): x0, x1 in menu pixels.
pub fn slider_fraction(hit: &Hit, x: f32) -> f32 {
    ((x - (hit.x0 + 24.0)) / (hit.x1 - hit.x0 - 48.0)).clamp(0.0, 1.0)
}

pub fn draw_menu(f: &mut Fonts, m: &MenuModel, hover: Option<(f32, f32)>, pressed: bool) -> (Pixmap, Vec<Hit>) {
    let mut p = Painter { pm: Pixmap::new(MENU_W, MENU_H).unwrap(), f, hits: Vec::new(), hover, pressed };
    let (w, pad) = (MENU_W as f32, 24.0);
    fill(&mut p.pm, &rrect(0.0, 0.0, w, MENU_H as f32, 28.0), BG);
    // Tabs
    let tabs = ["Drive", "View", "Layers", "Status"];
    p.segmented(pad, 20.0, w - 2.0 * pad, 64.0, &tabs, m.tab as usize, &[Action::Tab(0), Action::Tab(1), Action::Tab(2), Action::Tab(3)]);
    let (x, cw, half) = (pad, w - 2.0 * pad, (w - 2.0 * pad - 14.0) / 2.0);
    let x2 = x + half + 14.0;
    let mut y = 104.0;
    match m.tab {
        0 => {
            if !m.relay {
                p.f.text(&mut p.pm, w / 2.0, 300.0, 28.0, true, DIM, "Not connected to the relay", 0.5);
                p.f.text(&mut p.pm, w / 2.0, 340.0, 22.0, false, DIM, "Sign in on the headset: frame-vr login <url> <user>", 0.5);
            } else {
                p.switch(x, y, cw, 84.0, "Drive from this headset", Some("Triggers: forward / reverse · left stick: steer"), m.drive_on, Action::DriveToggle);
                y += 98.0;
                p.segmented(x, y, cw, 64.0, &["Slow (crawl)", "Fast"], if m.crawl { 0 } else { 1 }, &[Action::Speed(true), Action::Speed(false)]);
                y += 78.0;
                p.button(x, y, half, 72.0, "Explore", m.exploring.then_some("exploring"), if m.exploring { ON } else { CARD }, Action::Explore, true);
                p.button(x2, y, half, 72.0, "Follow me", m.following.then_some("following"), if m.following { ON } else { CARD }, Action::Follow, true);
                y += 86.0;
                p.button(x, y, half, 72.0, "Stop autonomy", None, if m.autonomy { WARN } else { CARD }, Action::StopAutonomy, true);
                p.button(x2, y, half, 72.0, "Honk", None, CARD, Action::Honk, true);
                y += 86.0;
                let rec = m.recover.as_deref();
                p.button(x, y, half, 72.0, "Recover", Some(rec.unwrap_or(&m.rollover)), if rec.is_some() { WARN } else { CARD }, Action::Recover, rec.is_some());
                p.button(x2, y, half, 72.0, if m.clear_confirm { "Tap again" } else { "Clear map" }, Some(if m.clear_confirm { "to clear the map" } else { "starts a new map" }), if m.clear_confirm { DANGER } else { CARD }, Action::ClearMap, true);
                y += 86.0;
                p.switch(x, y, cw, 84.0, "Assist on the truck", Some(if !m.assist_offered { "Not offered by the truck now: raw steering and throttle" } else if m.assist { "It slows near obstacles and steers the trailer reversing" } else { "Off: raw steering and throttle" }), m.assist, Action::AssistToggle);
            }
        }
        1 => {
            p.segmented(x, y, cw, 70.0, &["Tabletop", "Driver view"], m.driver_view as usize, &[Action::View(false), Action::View(true)]);
            y += 84.0;
            p.f.text(&mut p.pm, x + 6.0, y + 26.0, 22.0, false, DIM, if m.driver_view { "Driver scale" } else { "World scale" }, 0.0);
            y += 36.0;
            let labels: Vec<&str> = m.scale_labels.iter().map(String::as_str).collect();
            let acts: Vec<Action> = (0..labels.len()).map(Action::Scale).collect();
            p.segmented(x, y, cw, 62.0, &labels, m.scale_idx, &acts);
            y += 76.0;
            if m.driver_view {
                p.f.text(&mut p.pm, x + 6.0, y + 26.0, 22.0, false, DIM, "Ride", 0.0);
                y += 36.0;
                p.segmented(x, y, cw, 58.0, &["Smoothed", "Level", "Raw (bounces)"], m.driver_style as usize, &[Action::DriverStyle(0), Action::DriverStyle(1), Action::DriverStyle(2)]);
                y += 72.0;
                if m.driver_style == 0 {
                    let labels: Vec<String> = SMOOTHING_S.iter().map(|t| format!("Smoothing {t} s")).collect();
                    let l: Vec<&str> = labels.iter().map(String::as_str).collect();
                    p.segmented(x, y, cw, 58.0, &l, m.smoothing as usize, &[Action::Smoothing(0), Action::Smoothing(1), Action::Smoothing(2)]);
                    y += 72.0;
                }
                let mid = if m.lift.abs() < 0.01 { "Height: camera".to_string() } else { format!("Height: {:+.2} m", m.lift) };
                p.segmented(x, y, cw, 58.0, &["Lower", &mid, "Higher"], usize::MAX, &[Action::Lift(-1), Action::Lift(0), Action::Lift(1)]);
                y += 72.0;
            }
            p.button(x, y, cw, 62.0, "Reset view", None, CARD, Action::ResetView, true);
            y += 76.0;
            if let Some(fl) = m.foveation {
                p.f.text(&mut p.pm, x + 6.0, y + 22.0, 22.0, false, DIM, "Foveation (sharp where you look, softer around it)", 0.0);
                y += 32.0;
                p.segmented(x, y, cw, 58.0, &["Off", "Low", "Medium", "High"], fl as usize, &[Action::Foveation(0), Action::Foveation(1), Action::Foveation(2), Action::Foveation(3)]);
            }
        }
        2 => {
            p.switch(x, y, half, 84.0, "Splat", None, m.splat_on, Action::SplatToggle);
            p.slider(x2, y, half, 84.0, "Splat opacity", m.opacity, Action::Opacity, m.splat_on);
            y += 98.0;
            p.switch(x, y, half, 72.0, "Cut walls", None, m.cutaway, Action::Cutaway);
            p.switch(x2, y, half, 72.0, "Floor", None, m.floor_on, Action::FloorToggle);
            y += 86.0;
            p.switch(x, y, half, 72.0, "Map points", None, m.points_on, Action::PointsToggle);
            p.segmented(x2, y, half, 72.0, &["Small", "Medium", "Large"], m.point_size as usize, &[Action::PointSize(0), Action::PointSize(1), Action::PointSize(2)]);
            y += 86.0;
            p.segmented(x, y, half, 72.0, &["By height", "From camera"], m.colour_camera as usize, &[Action::Colours(false), Action::Colours(true)]);
            p.switch(x2, y, half, 72.0, "Depth sensors", None, m.zones_on, Action::ZonesToggle);
            y += 86.0;
            p.switch(x, y, half, 72.0, "Trail", None, m.trail_on, Action::TrailToggle);
            p.switch(x2, y, half, 72.0, "Planned path", None, m.path_on, Action::PathToggle);
            y += 86.0;
            p.switch(x, y, half, 84.0, "Camera", None, m.picture_on, Action::PictureToggle);
            p.slider(x2, y, half, 84.0, "Camera opacity", m.cam_opacity, Action::CamOpacity, m.picture_on);
            y += 98.0;
            p.f.text(&mut p.pm, x + 6.0, y + 22.0, 22.0, false, DIM, "Camera picture distance", 0.0);
            y += 30.0;
            let labels: Vec<String> = CAM_DISTS.iter().map(|d| format!("{d} m")).collect();
            let l: Vec<&str> = labels.iter().map(String::as_str).collect();
            p.segmented(x, y, cw, 58.0, &l, m.cam_dist, &(0..CAM_DISTS.len()).map(Action::CamDist).collect::<Vec<_>>());
        }
        _ => {
            for (k, v) in &m.status {
                p.f.text(&mut p.pm, x + 10.0, y + 28.0, 23.0, false, DIM, k, 0.0);
                p.f.text(&mut p.pm, x + 230.0, y + 28.0, 23.0, true, TEXT, v, 0.0);
                y += 40.0;
            }
        }
    }
    (p.pm, p.hits)
}

/// The status strip's content.
#[derive(Clone, PartialEq, Default)]
pub struct StripModel {
    pub link: String,
    pub link_level: u8, // 0 ok, 1 warn, 2 bad
    pub view: String,
    pub activity: String,
    pub estop: bool,
    pub toast: Option<String>,
}

pub fn draw_strip(f: &mut Fonts, m: &StripModel) -> Pixmap {
    let mut pm = Pixmap::new(STRIP_W, STRIP_H).unwrap();
    let w = STRIP_W as f32;
    if let Some(t) = &m.toast {
        let tw = f.width(t, 26.0, true) + 48.0;
        fill(&mut pm, &rrect((w - tw) / 2.0, 0.0, tw, 48.0, 24.0), [30, 41, 59, 230]);
        f.text(&mut pm, w / 2.0, 33.0, 26.0, true, TEXT, t, 0.5);
    }
    let y = 62.0;
    if m.estop {
        fill(&mut pm, &rrect(0.0, y, w, 84.0, 42.0), DANGER);
        f.text(&mut pm, w / 2.0, y + 40.0, 36.0, true, TEXT, "E-STOP", 0.5);
        f.text(&mut pm, w / 2.0, y + 70.0, 22.0, false, [254, 226, 226, 255], "Press B to release", 0.5);
        return pm;
    }
    fill(&mut pm, &rrect(0.0, y, w, 84.0, 42.0), BG);
    let dot = [ON, WARN, DANGER][m.link_level.min(2) as usize];
    circle(&mut pm, 44.0, y + 42.0, 11.0, dot);
    f.text(&mut pm, 68.0, y + 51.0, 26.0, true, TEXT, &m.link, 0.0);
    f.text(&mut pm, w / 2.0 + 40.0, y + 51.0, 26.0, false, DIM, &m.view, 0.5);
    f.text(&mut pm, w - 40.0, y + 51.0, 26.0, true, TEXT, &m.activity, 1.0);
    pm
}
