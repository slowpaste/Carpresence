//! Carpresence VR for the Steam Frame: the room's splat, native (OpenXR + Vulkan), both eyes in one
//! pass, eye-tracked foveated rendering (XR_FB_foveation's density map, moved to where the eyes look
//! with XR_META_foveation_eye_tracked and VK_QCOM_fragment_density_map_offset).
//!
//!   frame-vr login <https://host> <user>     once: a device token from the relay (password on stdin)
//!   frame-vr [--splat ID] [--drive] [options]  the relay's placed splat, the truck live
//!   frame-vr <splat.gsp> <splat.json> [options] a splat from files (the relay too, if signed in)
//!   options: --no-foveation --fixed-foveation --zmax M --opacity A --hz RATE --limit N --offline
//!
//! The splat's json is the relay's record (align.T: splat -> map). The map frame is z up, metres;
//! the room starts with the map's origin at the play area's centre, on its floor. From the relay
//! (relay.rs): the truck at its pose, the brain's map as points, the camera picture from the truck.
//! Controls: grips drag the world (one hand moves it, both turn and scale it); the right stick
//! turns you smoothly and moves you up/down (with the arc pointer: throws it further / nearer); the
//! right pointer (a laser, or an arc: click the right stick) + A sends the truck there; Y opens the
//! wrist menu (Drive / View / Status), worked with the right laser and trigger; B is E-STOP.
//! Driving ("Drive from this headset" in the menu, or --drive at start), like a game pad: right
//! trigger forward, left trigger reverse, left stick steers. A status strip low in the view shows the link, the
//! view and what the truck is doing. Settings are kept in ~/.config/carpresence/frame-vr-ui.json.

mod model;
mod relay;
mod splat;
mod ui;

use anyhow::{anyhow, bail, Context, Result};
use ash::vk::{self, Handle};
use glam::{Mat4, Quat, Vec2, Vec3};
use openxr as xr;
use std::ffi::c_void;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Instant;

const VIEW_TYPE: xr::ViewConfigurationType = xr::ViewConfigurationType::PRIMARY_STEREO;
const VIEWS: u32 = 2;
const DEPTH: usize = 2; // frames in flight
const FDM_FORMAT: vk::Format = vk::Format::R8G8_UNORM;
const DEPTH_FORMAT: vk::Format = vk::Format::D32_SFLOAT;

unsafe fn device_memory(inst: &ash::Instance, pd: vk::PhysicalDevice, dev: &ash::Device, req: vk::MemoryRequirements, want: vk::MemoryPropertyFlags) -> Result<vk::DeviceMemory> {
    let props = inst.get_physical_device_memory_properties(pd);
    let ty = (0..props.memory_type_count)
        .find(|&i| req.memory_type_bits & (1 << i) != 0 && props.memory_types[i as usize].property_flags.contains(want))
        .ok_or_else(|| anyhow!("no memory type {want:?}"))?;
    Ok(dev.allocate_memory(&vk::MemoryAllocateInfo::default().allocation_size(req.size).memory_type_index(ty), None)?)
}

/// A depth image for both views (multiview: one layer each).
unsafe fn make_depth(inst: &ash::Instance, pd: vk::PhysicalDevice, dev: &ash::Device, ext: vk::Extent2D, flags: vk::ImageCreateFlags) -> Result<(vk::Image, vk::DeviceMemory, vk::ImageView)> {
    let img = dev.create_image(
        &vk::ImageCreateInfo::default()
            .flags(flags)
            .image_type(vk::ImageType::TYPE_2D)
            .format(DEPTH_FORMAT)
            .extent(vk::Extent3D { width: ext.width, height: ext.height, depth: 1 })
            .mip_levels(1)
            .array_layers(VIEWS)
            .samples(vk::SampleCountFlags::TYPE_1)
            .tiling(vk::ImageTiling::OPTIMAL)
            .usage(vk::ImageUsageFlags::DEPTH_STENCIL_ATTACHMENT | vk::ImageUsageFlags::TRANSIENT_ATTACHMENT),
        None,
    )?;
    let mem = device_memory(inst, pd, dev, dev.get_image_memory_requirements(img), vk::MemoryPropertyFlags::DEVICE_LOCAL)?;
    dev.bind_image_memory(img, mem, 0)?;
    let view = dev.create_image_view(
        &vk::ImageViewCreateInfo::default().image(img).view_type(vk::ImageViewType::TYPE_2D_ARRAY).format(DEPTH_FORMAT).subresource_range(vk::ImageSubresourceRange {
            aspect_mask: vk::ImageAspectFlags::DEPTH,
            base_mip_level: 0,
            level_count: 1,
            base_array_layer: 0,
            layer_count: VIEWS,
        }),
        None,
    )?;
    Ok((img, mem, view))
}

/// The camera picture's texture (sRGB), filled from a staging buffer.
struct Picture {
    img: vk::Image,
    mem: vk::DeviceMemory,
    view: vk::ImageView,
    w: u32,
    h: u32,
    fresh: bool, // still UNDEFINED
}

unsafe fn make_picture(inst: &ash::Instance, pd: vk::PhysicalDevice, dev: &ash::Device, w: u32, h: u32) -> Result<Picture> {
    let img = dev.create_image(
        &vk::ImageCreateInfo::default()
            .image_type(vk::ImageType::TYPE_2D)
            .format(vk::Format::R8G8B8A8_SRGB)
            .extent(vk::Extent3D { width: w, height: h, depth: 1 })
            .mip_levels(1)
            .array_layers(1)
            .samples(vk::SampleCountFlags::TYPE_1)
            .tiling(vk::ImageTiling::OPTIMAL)
            .usage(vk::ImageUsageFlags::SAMPLED | vk::ImageUsageFlags::TRANSFER_DST),
        None,
    )?;
    let mem = device_memory(inst, pd, dev, dev.get_image_memory_requirements(img), vk::MemoryPropertyFlags::DEVICE_LOCAL)?;
    dev.bind_image_memory(img, mem, 0)?;
    let view = dev.create_image_view(
        &vk::ImageViewCreateInfo::default().image(img).view_type(vk::ImageViewType::TYPE_2D).format(vk::Format::R8G8B8A8_SRGB).subresource_range(vk::ImageSubresourceRange {
            aspect_mask: vk::ImageAspectFlags::COLOR,
            base_mip_level: 0,
            level_count: 1,
            base_array_layer: 0,
            layer_count: 1,
        }),
        None,
    )?;
    Ok(Picture { img, mem, view, w, h, fresh: true })
}

struct Args {
    gsp: String,
    json: String,
    foveation: bool,
    eye_tracked: bool,
    z_max: f32,
    opacity: f32,
    hz: Option<f32>,
    limit: usize,
    drive: bool,
    splat_id: Option<String>,
    offline: bool,
    screenshot: Option<String>,
    debug_menu: bool,
}

fn args() -> Result<Args> {
    let mut a = Args { gsp: String::new(), json: String::new(), foveation: true, eye_tracked: true, z_max: 1.8, opacity: 1.0, hz: None, limit: usize::MAX, drive: false, splat_id: None, offline: false, screenshot: None, debug_menu: false };
    let mut pos = Vec::new();
    let mut it = std::env::args().skip(1);
    while let Some(s) = it.next() {
        match s.as_str() {
            "--no-foveation" => a.foveation = false,
            "--fixed-foveation" => a.eye_tracked = false,
            "--zmax" => a.z_max = it.next().context("--zmax M")?.parse()?,
            "--opacity" => a.opacity = it.next().context("--opacity A")?.parse()?,
            "--limit" => a.limit = it.next().context("--limit N")?.parse()?,
            "--drive" => a.drive = true,
            "--offline" => a.offline = true,
            "--screenshot" => a.screenshot = Some(it.next().context("--screenshot FILE.png")?),
            "--debug-menu" => a.debug_menu = true,
            "--splat" => a.splat_id = Some(it.next().context("--splat ID")?),
            "--hz" => a.hz = Some(it.next().context("--hz RATE")?.parse()?),
            _ => pos.push(s),
        }
    }
    match pos.len() {
        0 => {}
        2 => {
            a.gsp = pos[0].clone();
            a.json = pos[1].clone();
        }
        _ => bail!("usage: frame-vr [<splat.gsp> <splat.json>] [--splat ID] [--drive] [--no-foveation] [--fixed-foveation] [--zmax M] [--opacity A] (or: frame-vr login <url> <user>)"),
    }
    Ok(a)
}

/// A host-visible, coherent buffer, mapped for its whole life (the Frame's memory is unified).
struct Buf {
    buf: vk::Buffer,
    mem: vk::DeviceMemory,
    ptr: *mut u8,
    size: u64,
}

unsafe fn make_buf(inst: &ash::Instance, pd: vk::PhysicalDevice, dev: &ash::Device, size: u64, usage: vk::BufferUsageFlags) -> Result<Buf> {
    let size = size.max(16);
    let buf = dev.create_buffer(&vk::BufferCreateInfo::default().size(size).usage(usage).sharing_mode(vk::SharingMode::EXCLUSIVE), None)?;
    let req = dev.get_buffer_memory_requirements(buf);
    let props = inst.get_physical_device_memory_properties(pd);
    let want = vk::MemoryPropertyFlags::HOST_VISIBLE | vk::MemoryPropertyFlags::HOST_COHERENT;
    let ty = (0..props.memory_type_count)
        .find(|&i| req.memory_type_bits & (1 << i) != 0 && props.memory_types[i as usize].property_flags.contains(want))
        .ok_or_else(|| anyhow!("no host-visible memory"))?;
    let mem = dev.allocate_memory(&vk::MemoryAllocateInfo::default().allocation_size(req.size).memory_type_index(ty), None)?;
    dev.bind_buffer_memory(buf, mem, 0)?;
    let ptr = dev.map_memory(mem, 0, vk::WHOLE_SIZE, vk::MemoryMapFlags::empty())? as *mut u8;
    Ok(Buf { buf, mem, ptr, size })
}

impl Buf {
    unsafe fn write_at<T: Copy>(&self, offset: usize, data: &[T]) {
        let bytes = std::mem::size_of_val(data);
        assert!((offset + bytes) as u64 <= self.size);
        std::ptr::copy_nonoverlapping(data.as_ptr() as *const u8, self.ptr.add(offset), bytes);
    }
    unsafe fn write<T: Copy>(&self, data: &[T]) {
        let bytes = std::mem::size_of_val(data);
        assert!(bytes as u64 <= self.size);
        std::ptr::copy_nonoverlapping(data.as_ptr() as *const u8, self.ptr, bytes);
    }
    unsafe fn destroy(&self, dev: &ash::Device) {
        dev.unmap_memory(self.mem);
        dev.destroy_buffer(self.buf, None);
        dev.free_memory(self.mem, None);
    }
}

/// Vulkan projection (depth 0..1, y down) from an OpenXR field of view.
fn projection(fov: xr::Fovf, near: f32, far: f32) -> Mat4 {
    let (l, r) = (fov.angle_left.tan(), fov.angle_right.tan());
    let (u, d) = (fov.angle_up.tan(), fov.angle_down.tan());
    let (w, h) = (r - l, d - u);
    Mat4::from_cols_array(&[
        2.0 / w, 0.0, 0.0, 0.0,
        0.0, 2.0 / h, 0.0, 0.0,
        (r + l) / w, (u + d) / h, -far / (far - near), -1.0,
        0.0, 0.0, -(far * near) / (far - near), 0.0,
    ])
}

fn pose_mat(p: xr::Posef) -> Mat4 {
    Mat4::from_rotation_translation(
        Quat::from_xyzw(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w),
        Vec3::new(p.position.x, p.position.y, p.position.z),
    )
}

#[repr(C)]
#[derive(Clone, Copy)]
struct FrameUniform {
    view: [[f32; 16]; 2],
    proj: [[f32; 16]; 2],
    vp: [f32; 4],
    misc: [f32; 4], // x: 1 when the swapchain is sRGB (colours converted to linear); y: 1 cut walls
    cut: [f32; 4],  // cut walls: the plane (n.xy, c) and the height above which it cuts (map frame)
}

struct Target {
    fb: vk::Framebuffer,
    color: vk::ImageView,
    fdm: Option<vk::ImageView>,
}

/// The menu's settings, kept between runs.
#[derive(serde::Serialize, serde::Deserialize, Clone, PartialEq)]
#[serde(default)]
struct Prefs {
    tab: u8,
    driver_view: bool,
    table_scale: usize,
    driver_scale: usize,
    splat_on: bool,
    opacity: f32,
    points_on: bool,
    picture_on: bool,
    fast: bool,
    foveation: u8, // 0 off .. 3 high
    cutaway: bool,
    floor_on: bool,
    trail_on: bool,
    path_on: bool,
    point_size: u8,
    cam_dist: usize,
    cam_opacity: f32,
    driver_style: u8, // 0 smoothed, 1 level (unsmoothed), 2 raw (the camera's own tilt)
    driver_lift: f32,
    colour_camera: bool,
    zones_on: bool,
    smoothing: u8,
    assist: bool,    // drive through the brain's assist when it offers it
    arc: bool,       // the pointer: an arc (thrown) instead of a straight laser
    arc_speed: f32,  // m/s along the ray
}

impl Default for Prefs {
    fn default() -> Self {
        Prefs { tab: 0, driver_view: false, table_scale: 0, driver_scale: 0, splat_on: true, opacity: 1.0, points_on: true, picture_on: true, fast: false, foveation: 1,
            cutaway: true, floor_on: true, trail_on: true, path_on: true, point_size: 1, cam_dist: 2, cam_opacity: 1.0, driver_style: 0, driver_lift: 0.0,
            colour_camera: true, zones_on: true, smoothing: 1, assist: true, arc: true, arc_speed: 5.0 }
    }
}

const TABLE_SCALES: [f32; 4] = [1.0, 0.2, 0.1, 0.05];
const TABLE_LABELS: [&str; 4] = ["1:1", "1:5", "1:10", "1:20"];
const DRIVER_SCALES: [f32; 3] = [1.0, 4.0, 16.0];
const DRIVER_LABELS: [&str; 3] = ["1×", "4×", "16×"];
const MENU_HALF_W: f32 = 0.13; // the wrist menu: 26 cm wide

fn prefs_path() -> std::path::PathBuf {
    std::path::Path::new(&std::env::var("HOME").unwrap_or_else(|_| ".".into())).join(".config/carpresence/frame-vr-ui.json")
}

const POINT_SIZES: [f32; 3] = [0.015, 0.03, 0.05];

/// The truck's pose as a matrix (map frame): Rz(theta) · Ry(−pitch) · Rx(roll), at the ground contact.
fn truck_mat(p: relay::Pose) -> Mat4 {
    Mat4::from_translation(Vec3::new(p.x, p.y, p.z)) * Mat4::from_rotation_z(p.theta) * Mat4::from_rotation_y(-p.pitch) * Mat4::from_rotation_x(p.roll)
}

/// The truck's camera in the map: axes x forward, y left, z up (camera-model.js mountAxes).
fn camera_mat(p: relay::Pose, c: &relay::CamCal) -> Mat4 {
    truck_mat(p) * Mat4::from_translation(Vec3::from(c.mount)) * Mat4::from_rotation_z(c.yaw) * Mat4::from_rotation_y(-c.pitch_up) * Mat4::from_rotation_x(c.roll)
}

/// Colours the map's points a camera picture sees (the front-most in each cell of a coarse depth
/// grid, so what stands behind keeps its colour), blending into cols. Returns how many it coloured.
fn colour_from_picture(vox: &[([f32; 3], bool)], px: &[u8], w: u32, h: u32, cam_m: Mat4, c: &relay::CamCal, cols: &mut std::collections::HashMap<[i16; 3], [u8; 3]>) -> usize {
    const GW: usize = 96;
    const GH: usize = 72;
    let inv = cam_m.inverse(); // map -> camera (x forward, y left, z up)
    let (sx, sy) = (w as f32 / c.w, h as f32 / c.h);
    let mut depth = vec![f32::INFINITY; GW * GH];
    let mut hits = Vec::new();
    for (i, (p, _)) in vox.iter().enumerate() {
        let q = inv.transform_point3(Vec3::from(*p));
        if q.x < 0.05 || q.x > 4.0 {
            continue;
        }
        let u = c.cx * sx + c.fx * sx * (-q.y / q.x);
        let v = c.cy * sy + c.fy * sy * (-q.z / q.x);
        if u < 0.0 || v < 0.0 || u >= w as f32 || v >= h as f32 {
            continue;
        }
        let cell = ((v / h as f32 * GH as f32) as usize).min(GH - 1) * GW + ((u / w as f32 * GW as f32) as usize).min(GW - 1);
        depth[cell] = depth[cell].min(q.x);
        hits.push((i, u as u32, v as u32, cell, q.x));
    }
    let mut n = 0;
    for (i, u, v, cell, d) in hits {
        if d > depth[cell] + 0.06 {
            continue;
        }
        let o = ((v * w + u) * 4) as usize;
        let rgb = [px[o], px[o + 1], px[o + 2]];
        let p = vox[i].0;
        let e = cols.entry([(p[0] * 1000.0) as i16, (p[1] * 1000.0) as i16, (p[2] * 1000.0) as i16]).or_insert(rgb);
        for k in 0..3 {
            e[k] = ((e[k] as u16 + rgb[k] as u16) / 2) as u8;
        }
        n += 1;
    }
    n
}

/// An 8x8 depth zone in the body frame (vslam.js projectToFZones: the sensor on the hood, angled
/// down 6.9°, with its yaw / pitch / roll trims and height trim): forward, left, up. cal: yaw,
/// pitch, roll (deg), height trim (mm), fov (deg).
fn tof8_point(row: usize, col: usize, dist: f32, cal: [f32; 5]) -> Vec3 {
    let fov = cal[4].to_radians();
    let (yaw, pitch, roll) = (cal[0].to_radians(), cal[1].to_radians(), cal[2].to_radians());
    let (c8, s8) = (6.9f32.to_radians().cos(), 6.9f32.to_radians().sin());
    let o8 = [0.079, 0.0, 0.053 + cal[3] / 1000.0];
    let tx = (((col as f32 + 0.5) / 8.0 - 0.5) * fov).tan();
    let ty = (((row as f32 + 0.5) / 8.0 - 0.5) * fov).tan();
    let inv = 1.0 / (tx * tx + ty * ty + 1.0).sqrt();
    let (lx, ly, lz) = (dist * tx * inv, dist * ty * inv, dist * inv);
    let rx1 = lx * yaw.cos() + lz * yaw.sin();
    let rz1 = -lx * yaw.sin() + lz * yaw.cos();
    let ry2 = ly * pitch.cos() - rz1 * pitch.sin();
    let rz2 = ly * pitch.sin() + rz1 * pitch.cos();
    let fwd = o8[0] + rz2 * c8 - ry2 * s8;
    let (l0, u0) = (-rx1, -rz2 * s8 - ry2 * c8);
    let left = l0 * roll.cos() + u0 * roll.sin();
    let up = o8[2] + u0 * roll.cos() - l0 * roll.sin();
    Vec3::new(fwd, left, up)
}

/// The perimeter ToF sensors (vehicle-spec.js LAYOUT.tofs): index into State::tof, position, yaw.
const TOF_SENSORS: [(usize, [f32; 3], f32); 3] = [(1, [0.005, 0.038, 0.038], 1.0472), (2, [0.005, -0.038, 0.038], -1.0472), (3, [-0.079, 0.0, 0.038], std::f32::consts::PI)];

/// A flat ribbon along the floor through pts (map frame), w wide.
fn ribbon(pts: &[Vec3], w: f32, col: u32, out: &mut Vec<[u32; 4]>) {
    for s in pts.windows(2) {
        let (a, b) = (s[0], s[1]);
        let d = (b - a).truncate();
        if d.length() < 1e-4 {
            continue;
        }
        let n = Vec2::new(-d.y, d.x).normalize() * (w * 0.5);
        let q = [a + n.extend(0.0), a - n.extend(0.0), b - n.extend(0.0), b + n.extend(0.0)];
        for i in [0, 1, 2, 0, 2, 3] {
            out.push([q[i].x.to_bits(), q[i].y.to_bits(), q[i].z.to_bits(), col]);
        }
    }
}

fn yaw_of(fwd: Vec3) -> f32 {
    f32::atan2(-fwd.x, -fwd.z) // Ry(yaw) turns -z to fwd
}

/// Smooth turning from the right stick: up to 90°/s, gentle near the centre.
fn turn_rate(x: f32) -> f32 {
    let x = (x.abs() - 0.1).max(0.0) / 0.9 * x.signum();
    x * x.abs() * 90f32.to_radians()
}

fn wrap(a: f32) -> f32 {
    (a + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI
}

/// A box (the unit cube ±1 through m) as triangles.
fn box_m(m: Mat4, col: u32, out: &mut Vec<[u32; 4]>) {
    let corners: Vec<Vec3> = (0..8).map(|i| m.transform_point3(Vec3::new(if i & 1 == 1 { 1.0 } else { -1.0 }, if i & 2 == 2 { 1.0 } else { -1.0 }, if i & 4 == 4 { 1.0 } else { -1.0 }))).collect();
    for f in [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]] {
        for i in [0, 1, 2, 0, 2, 3] {
            let v = corners[f[i]];
            out.push([v.x.to_bits(), v.y.to_bits(), v.z.to_bits(), col]);
        }
    }
}

/// A texture shown on a quad (the camera picture, the panels): its image (remade when its size
/// changes; the old one freed once no frame in flight can use it), a staging buffer and a
/// descriptor set per frame slot.
struct TexSlot {
    pic: Option<Picture>,
    old: Vec<(Picture, u64)>,
    stage: Vec<Option<Buf>>,
    sets: Vec<vk::DescriptorSet>,
    bound: Vec<Option<vk::ImageView>>,
    pending: Vec<Option<(u32, u32)>>,
}

impl TexSlot {
    fn new(sets: Vec<vk::DescriptorSet>) -> Self {
        let n = sets.len();
        TexSlot { pic: None, old: Vec::new(), stage: (0..n).map(|_| None).collect(), sets, bound: vec![None; n], pending: vec![None; n] }
    }
    /// New pixels (RGBA8, premultiplied for panels) for this frame slot.
    unsafe fn set(&mut self, inst: &ash::Instance, pd: vk::PhysicalDevice, dev: &ash::Device, slot: usize, frame_no: u64, w: u32, h: u32, px: &[u8]) -> Result<()> {
        if self.pic.as_ref().is_none_or(|p| p.w != w || p.h != h) {
            if let Some(old) = self.pic.take() {
                self.old.push((old, frame_no));
            }
            self.pic = Some(make_picture(inst, pd, dev, w, h)?);
            self.bound.iter_mut().for_each(|b| *b = None);
            self.pending.iter_mut().for_each(|p| *p = None);
        }
        let bytes = (w * h * 4) as u64;
        if self.stage[slot].as_ref().is_none_or(|b| b.size < bytes) {
            if let Some(b) = self.stage[slot].take() {
                b.destroy(dev);
            }
            self.stage[slot] = Some(make_buf(inst, pd, dev, bytes, vk::BufferUsageFlags::TRANSFER_SRC)?);
        }
        self.stage[slot].as_ref().unwrap().write(px);
        self.pending[slot] = Some((w, h));
        Ok(())
    }
    unsafe fn bind(&mut self, dev: &ash::Device, sampler: vk::Sampler, slot: usize, frame_no: u64) {
        self.old.retain(|(p, at)| {
            if frame_no > at + DEPTH as u64 + 1 {
                dev.destroy_image_view(p.view, None);
                dev.destroy_image(p.img, None);
                dev.free_memory(p.mem, None);
                false
            } else {
                true
            }
        });
        if let Some(p) = &self.pic {
            if self.bound[slot] != Some(p.view) {
                let ii = [vk::DescriptorImageInfo { sampler, image_view: p.view, image_layout: vk::ImageLayout::SHADER_READ_ONLY_OPTIMAL }];
                dev.update_descriptor_sets(&[vk::WriteDescriptorSet::default().dst_set(self.sets[slot]).dst_binding(0).descriptor_type(vk::DescriptorType::COMBINED_IMAGE_SAMPLER).image_info(&ii)], &[]);
                self.bound[slot] = Some(p.view);
            }
        }
    }
    /// Copies this slot's pending pixels into the image (before the render pass).
    unsafe fn record(&mut self, dev: &ash::Device, cmd: vk::CommandBuffer, slot: usize) {
        let (Some((w, h)), Some(p)) = (self.pending[slot].take(), self.pic.as_mut()) else { return };
        let range = vk::ImageSubresourceRange { aspect_mask: vk::ImageAspectFlags::COLOR, base_mip_level: 0, level_count: 1, base_array_layer: 0, layer_count: 1 };
        let to_dst = vk::ImageMemoryBarrier::default()
            .image(p.img)
            .subresource_range(range)
            .old_layout(if p.fresh { vk::ImageLayout::UNDEFINED } else { vk::ImageLayout::SHADER_READ_ONLY_OPTIMAL })
            .new_layout(vk::ImageLayout::TRANSFER_DST_OPTIMAL)
            .src_access_mask(vk::AccessFlags::SHADER_READ)
            .dst_access_mask(vk::AccessFlags::TRANSFER_WRITE);
        dev.cmd_pipeline_barrier(cmd, vk::PipelineStageFlags::FRAGMENT_SHADER, vk::PipelineStageFlags::TRANSFER, vk::DependencyFlags::empty(), &[], &[], &[to_dst]);
        let region = vk::BufferImageCopy {
            image_subresource: vk::ImageSubresourceLayers { aspect_mask: vk::ImageAspectFlags::COLOR, mip_level: 0, base_array_layer: 0, layer_count: 1 },
            image_extent: vk::Extent3D { width: w, height: h, depth: 1 },
            ..Default::default()
        };
        dev.cmd_copy_buffer_to_image(cmd, self.stage[slot].as_ref().unwrap().buf, p.img, vk::ImageLayout::TRANSFER_DST_OPTIMAL, &[region]);
        let to_read = vk::ImageMemoryBarrier::default()
            .image(p.img)
            .subresource_range(range)
            .old_layout(vk::ImageLayout::TRANSFER_DST_OPTIMAL)
            .new_layout(vk::ImageLayout::SHADER_READ_ONLY_OPTIMAL)
            .src_access_mask(vk::AccessFlags::TRANSFER_WRITE)
            .dst_access_mask(vk::AccessFlags::SHADER_READ);
        dev.cmd_pipeline_barrier(cmd, vk::PipelineStageFlags::TRANSFER, vk::PipelineStageFlags::FRAGMENT_SHADER, vk::DependencyFlags::empty(), &[], &[], &[to_read]);
        p.fresh = false;
    }
    /// Ready to draw in this slot (uploaded at least once, its set bound to the current image).
    fn ready(&self, slot: usize) -> bool {
        self.pic.as_ref().is_some_and(|p| !p.fresh && self.bound[slot] == Some(p.view))
    }
    unsafe fn destroy(&mut self, dev: &ash::Device) {
        for p in self.pic.iter().chain(self.old.iter().map(|(p, _)| p)) {
            dev.destroy_image_view(p.view, None);
            dev.destroy_image(p.img, None);
            dev.free_memory(p.mem, None);
        }
        for b in self.stage.iter().flatten() {
            b.destroy(dev);
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
struct Push {
    model: [f32; 16],
    params: [f32; 4],
}

fn rgba(r: f32, g: f32, b: f32) -> u32 {
    u32::from_le_bytes([(r * 255.0) as u8, (g * 255.0) as u8, (b * 255.0) as u8, 255])
}

fn main() -> Result<()> {
    let argv: Vec<String> = std::env::args().collect();
    if argv.get(1).map(String::as_str) == Some("ui-preview") {
        // The panels as PNGs (for checking how they look without a headset)
        let dir = argv.get(2).cloned().unwrap_or_else(|| ".".into());
        let mut f = ui::Fonts::load()?;
        let mut m = ui::MenuModel {
            relay: true, drive_on: true, crawl: true, exploring: true, recover: None, rollover: "Upright".into(),
            scale_labels: vec!["1:1".into(), "1:5".into(), "1:10".into(), "1:20".into()], scale_idx: 2, splat_on: true, opacity: 0.7, points_on: true, picture_on: true, foveation: Some(1),
            status: vec![("Relay".into(), "connected · 42 ms".into()), ("Truck".into(), "simulator · 1.20, -0.40 m".into()), ("Doing".into(), "exploring".into())],
            ..Default::default()
        };
        for t in 0..5u8 {
            m.tab = t.min(3);
            m.driver_view = t == 4;
            if t == 4 {
                m.tab = 1;
                m.scale_labels = vec!["1×".into(), "4×".into(), "16×".into()];
                m.scale_idx = 1;
                m.lift = 0.25;
            }
            let (pm, hits) = ui::draw_menu(&mut f, &m, Some((300.0, 230.0)), false);
            pm.save_png(format!("{dir}/menu-{t}.png"))?;
            println!("menu tab {t}: {} controls", hits.len());
        }
        let mut s = ui::StripModel { link: "Connected · 42 ms".into(), view: "Tabletop 1:10".into(), activity: "Exploring".into(), toast: Some("Arrived".into()), ..Default::default() };
        ui::draw_strip(&mut f, &s).save_png(format!("{dir}/strip.png"))?;
        s.estop = true;
        ui::draw_strip(&mut f, &s).save_png(format!("{dir}/strip-estop.png"))?;
        return Ok(());
    }
    if argv.get(1).map(String::as_str) == Some("login") {
        if argv.len() != 4 {
            bail!("usage: frame-vr login <https://host> <user>");
        }
        return relay::login(&argv[2], &argv[3]);
    }
    let mut a = args()?;
    let login = if a.offline { None } else { relay::load_login() };
    if a.gsp.is_empty() {
        let l = login.as_ref().context("no splat files given and not signed in: run `frame-vr login <https://host> <user>` first")?;
        (a.gsp, a.json) = relay::fetch_splat(l, a.splat_id.as_deref())?;
    }
    let link = login.clone().map(relay::Link::start);
    if let Some(l) = &link {
        l.drive.lock().unwrap().enabled = a.drive;
    }
    println!("relay: {}; driving: {}", login.as_ref().map(|l| l.url.as_str()).unwrap_or("off (not signed in)"), if a.drive && link.is_some() { "on (triggers: forward / reverse, left stick: steer)" } else { "off" });
    let running = Arc::new(AtomicBool::new(true));
    {
        let r = running.clone();
        ctrlc::set_handler(move || r.store(false, Ordering::Relaxed))?;
    }

    // ---- The splat ---------------------------------------------------------------------------
    let t0 = Instant::now();
    let rec: serde_json::Value = serde_json::from_slice(&std::fs::read(&a.json).with_context(|| a.json.clone())?)?;
    let t: Vec<f32> = rec["align"]["T"].as_array().context("the splat has no saved placement (align.T)")?.iter().map(|v| v.as_f64().unwrap_or(0.0) as f32).collect();
    let t: [f32; 12] = t.try_into().map_err(|_| anyhow!("align.T is not 12 numbers"))?;
    let g = splat::decode(&std::fs::read(&a.gsp).with_context(|| a.gsp.clone())?)?;
    let placed = splat::place(&g, &t, -0.15, a.z_max, 2);
    drop(g);
    let n = placed.gpu.len();
    println!("splat: {} Gaussians placed in {:.1} s", n, t0.elapsed().as_secs_f32());
    let world = Arc::new(placed.world);
    let sorter = splat::Sorter::new(world.clone());

    // ---- OpenXR instance -------------------------------------------------------------------------
    let entry = xr::Entry::linked(&()).map_err(|e| anyhow!("OpenXR loader: {e}"))?;
    let avail = entry.enumerate_extensions()?;
    if !avail.khr_vulkan_enable2 {
        bail!("the OpenXR runtime has no Vulkan support");
    }
    let mut ext = xr::ExtensionSet::default();
    ext.khr_vulkan_enable2 = true;
    ext.fb_display_refresh_rate = avail.fb_display_refresh_rate;
    let fov_exts = a.foveation && avail.fb_foveation && avail.fb_foveation_vulkan && avail.fb_swapchain_update_state;
    if fov_exts {
        ext.fb_foveation = true;
        ext.fb_foveation_configuration = avail.fb_foveation_configuration;
        ext.fb_foveation_vulkan = true;
        ext.fb_swapchain_update_state = true;
        ext.meta_foveation_eye_tracked = a.eye_tracked && avail.meta_foveation_eye_tracked;
        ext.meta_vulkan_swapchain_create_info = avail.meta_vulkan_swapchain_create_info;
    }
    let instance = entry.create_instance(
        &xr::ApplicationInfo { application_name: "Carpresence VR", application_version: 1, engine_name: "frame-vr", engine_version: 1, api_version: xr::Version::new(1, 0, 0) },
        &ext,
        &[],
        &(),
    )?;
    let props = instance.properties()?;
    println!("OpenXR runtime: {} {}", props.runtime_name, props.runtime_version);
    let system = instance.system(xr::FormFactor::HEAD_MOUNTED_DISPLAY)?;
    let blend = instance.enumerate_environment_blend_modes(system, VIEW_TYPE)?[0];

    // Eye-tracked foveation available on this system?
    let mut eye_tracked = false;
    if ext.meta_foveation_eye_tracked {
        unsafe {
            let mut et = xr::sys::SystemFoveationEyeTrackedPropertiesMETA { ty: xr::sys::SystemFoveationEyeTrackedPropertiesMETA::TYPE, next: std::ptr::null_mut(), supports_foveation_eye_tracked: xr::sys::FALSE };
            let mut sp: xr::sys::SystemProperties = std::mem::zeroed();
            sp.ty = xr::sys::SystemProperties::TYPE;
            sp.next = &mut et as *mut _ as *mut c_void;
            let r = (instance.fp().get_system_properties)(instance.as_raw(), system, &mut sp);
            eye_tracked = r == xr::sys::Result::SUCCESS && et.supports_foveation_eye_tracked == xr::sys::TRUE;
        }
    }
    println!("foveation: extensions {}, eye-tracked {}", fov_exts, eye_tracked);

    // ---- Vulkan ------------------------------------------------------------------------------------
    let reqs = instance.graphics_requirements::<xr::Vulkan>(system)?;
    let want_vk = xr::Version::new(1, 2, 0);
    if want_vk < reqs.min_api_version_supported || want_vk.major() > reqs.max_api_version_supported.major() {
        bail!("the runtime wants Vulkan {}..{}", reqs.min_api_version_supported, reqs.max_api_version_supported);
    }
    unsafe {
        let vk_entry = ash::Entry::load()?;
        let app = vk::ApplicationInfo::default().api_version(vk::make_api_version(0, 1, 2, 0));
        #[allow(clippy::missing_transmute_annotations)]
        let vk_instance = {
            let raw = instance
                .create_vulkan_instance(system, std::mem::transmute(vk_entry.static_fn().get_instance_proc_addr), &vk::InstanceCreateInfo::default().application_info(&app) as *const _ as *const _)?
                .map_err(vk::Result::from_raw)?;
            ash::Instance::load(vk_entry.static_fn(), vk::Instance::from_raw(raw as _))
        };
        let pd = vk::PhysicalDevice::from_raw(instance.vulkan_graphics_device(system, vk_instance.handle().as_raw() as _)? as _);
        let pd_props = vk_instance.get_physical_device_properties(pd);
        println!("GPU: {:?}", pd_props.device_name_as_c_str().unwrap_or_default());
        let qfi = vk_instance
            .get_physical_device_queue_family_properties(pd)
            .iter()
            .position(|q| q.queue_flags.contains(vk::QueueFlags::GRAPHICS))
            .context("no graphics queue")? as u32;

        // Device extensions: the density map (foveation), its offset (eye tracking)
        let dev_exts: Vec<String> = vk_instance
            .enumerate_device_extension_properties(pd)?
            .iter()
            .map(|e| e.extension_name_as_c_str().unwrap_or_default().to_string_lossy().into_owned())
            .collect();
        let has = |n: &str| dev_exts.iter().any(|e| e == n);
        let use_fdm = fov_exts && has("VK_EXT_fragment_density_map");
        let use_offset = use_fdm && eye_tracked && has("VK_QCOM_fragment_density_map_offset") && ext.meta_vulkan_swapchain_create_info;
        let mut ext_names: Vec<*const std::ffi::c_char> = Vec::new();
        if use_fdm {
            ext_names.push(c"VK_EXT_fragment_density_map".as_ptr());
        }
        if use_offset {
            ext_names.push(c"VK_QCOM_fragment_density_map_offset".as_ptr());
        }
        let mut f_multiview = vk::PhysicalDeviceMultiviewFeatures::default().multiview(true);
        let large_points = vk_instance.get_physical_device_features(pd).large_points == vk::TRUE;
        let base_features = vk::PhysicalDeviceFeatures::default().large_points(large_points);
        let mut f_fdm = vk::PhysicalDeviceFragmentDensityMapFeaturesEXT::default().fragment_density_map(true);
        let mut f_off = vk::PhysicalDeviceFragmentDensityMapOffsetFeaturesQCOM::default().fragment_density_map_offset(true);
        let qinfo = [vk::DeviceQueueCreateInfo::default().queue_family_index(qfi).queue_priorities(&[1.0])];
        let mut dci = vk::DeviceCreateInfo::default().queue_create_infos(&qinfo).enabled_extension_names(&ext_names).enabled_features(&base_features).push_next(&mut f_multiview);
        if use_fdm {
            dci = dci.push_next(&mut f_fdm);
        }
        if use_offset {
            dci = dci.push_next(&mut f_off);
        }
        #[allow(clippy::missing_transmute_annotations)]
        let dev = {
            let raw = instance
                .create_vulkan_device(system, std::mem::transmute(vk_entry.static_fn().get_instance_proc_addr), pd.as_raw() as _, &dci as *const _ as *const _)?
                .map_err(vk::Result::from_raw)?;
            ash::Device::load(vk_instance.fp_v1_0(), vk::Device::from_raw(raw as _))
        };
        let queue = dev.get_device_queue(qfi, 0);
        let mut offset_granularity = vk::Extent2D { width: 1, height: 1 };
        if use_offset {
            let mut p = vk::PhysicalDeviceFragmentDensityMapOffsetPropertiesQCOM::default();
            let mut p2 = vk::PhysicalDeviceProperties2::default().push_next(&mut p);
            vk_instance.get_physical_device_properties2(pd, &mut p2);
            offset_granularity = p.fragment_density_offset_granularity;
        }
        println!("density map: {}, eye-tracked offset: {} (granularity {}x{})", use_fdm, use_offset, offset_granularity.width, offset_granularity.height);

        // ---- Session -------------------------------------------------------------------------
        let (session, mut frame_wait, mut frame_stream) = instance.create_session::<xr::Vulkan>(
            system,
            &xr::vulkan::SessionCreateInfo { instance: vk_instance.handle().as_raw() as _, physical_device: pd.as_raw() as _, device: dev.handle().as_raw() as _, queue_family_index: qfi, queue_index: 0 },
        )?;
        let space = session
            .create_reference_space(xr::ReferenceSpaceType::STAGE, xr::Posef::IDENTITY)
            .or_else(|_| session.create_reference_space(xr::ReferenceSpaceType::LOCAL, xr::Posef::IDENTITY))?;
        let view_space = session.create_reference_space(xr::ReferenceSpaceType::VIEW, xr::Posef::IDENTITY)?;

        // The display's rates: ask for the highest (--hz to choose)
        if let Some(rr) = instance.exts().fb_display_refresh_rate {
            let mut n = 0u32;
            (rr.enumerate_display_refresh_rates)(session.as_raw(), 0, &mut n, std::ptr::null_mut());
            let mut rates = vec![0f32; n as usize];
            (rr.enumerate_display_refresh_rates)(session.as_raw(), n, &mut n, rates.as_mut_ptr());
            let want = a.hz.unwrap_or_else(|| rates.iter().cloned().fold(0.0, f32::max));
            let r = (rr.request_display_refresh_rate)(session.as_raw(), want);
            println!("refresh rates {:?}: asked for {} Hz ({:?})", rates, want, r);
        }

        // Controllers: sticks (the Frame's controllers take the Touch profile's bindings by remapping)
        let actions = instance.create_action_set("move", "Move", 0)?;
        let move_stick = actions.create_action::<xr::Vector2f>("move", "Move", &[])?;
        let turn_stick = actions.create_action::<xr::Vector2f>("turn", "Turn and rise", &[])?;
        let deadman = actions.create_action::<f32>("forward", "Forward (and select)", &[])?;
        let reverse = actions.create_action::<f32>("reverse", "Reverse", &[])?;
        let estop_btn = actions.create_action::<bool>("estop", "E-STOP", &[])?;
        let menu_btn = actions.create_action::<bool>("menu", "Menu", &[])?;
        let pointer_btn = actions.create_action::<bool>("pointer", "Straight or arc pointer", &[])?;
        let go_btn = actions.create_action::<bool>("go", "Go here", &[])?;
        let lsqueeze = actions.create_action::<f32>("lgrab", "Grab (left)", &[])?;
        let rsqueeze = actions.create_action::<f32>("rgrab", "Grab (right)", &[])?;
        let lgrip_act = actions.create_action::<xr::Posef>("lgrip", "Left hand", &[])?;
        let rgrip_act = actions.create_action::<xr::Posef>("rgrip", "Right hand", &[])?;
        let raim_act = actions.create_action::<xr::Posef>("raim", "Pointer", &[])?;
        let path = |s: &str| instance.string_to_path(s).unwrap();
        let _ = instance.suggest_interaction_profile_bindings(
            path("/interaction_profiles/oculus/touch_controller"),
            &[
                xr::Binding::new(&move_stick, path("/user/hand/left/input/thumbstick")),
                xr::Binding::new(&turn_stick, path("/user/hand/right/input/thumbstick")),
                xr::Binding::new(&deadman, path("/user/hand/right/input/trigger/value")),
                xr::Binding::new(&reverse, path("/user/hand/left/input/trigger/value")),
                xr::Binding::new(&estop_btn, path("/user/hand/right/input/b/click")),
                xr::Binding::new(&menu_btn, path("/user/hand/left/input/y/click")),
                xr::Binding::new(&go_btn, path("/user/hand/right/input/a/click")),
                xr::Binding::new(&pointer_btn, path("/user/hand/right/input/thumbstick/click")),
                xr::Binding::new(&lsqueeze, path("/user/hand/left/input/squeeze/value")),
                xr::Binding::new(&rsqueeze, path("/user/hand/right/input/squeeze/value")),
                xr::Binding::new(&lgrip_act, path("/user/hand/left/input/grip/pose")),
                xr::Binding::new(&rgrip_act, path("/user/hand/right/input/grip/pose")),
                xr::Binding::new(&raim_act, path("/user/hand/right/input/aim/pose")),
            ],
        );
        let _ = instance.suggest_interaction_profile_bindings(
            path("/interaction_profiles/valve/index_controller"),
            &[
                xr::Binding::new(&move_stick, path("/user/hand/left/input/thumbstick")),
                xr::Binding::new(&turn_stick, path("/user/hand/right/input/thumbstick")),
                xr::Binding::new(&deadman, path("/user/hand/right/input/trigger/value")),
                xr::Binding::new(&reverse, path("/user/hand/left/input/trigger/value")),
                xr::Binding::new(&estop_btn, path("/user/hand/right/input/b/click")),
                xr::Binding::new(&menu_btn, path("/user/hand/left/input/b/click")),
                xr::Binding::new(&go_btn, path("/user/hand/right/input/a/click")),
                xr::Binding::new(&pointer_btn, path("/user/hand/right/input/thumbstick/click")),
                xr::Binding::new(&lsqueeze, path("/user/hand/left/input/squeeze/value")),
                xr::Binding::new(&rsqueeze, path("/user/hand/right/input/squeeze/value")),
                xr::Binding::new(&lgrip_act, path("/user/hand/left/input/grip/pose")),
                xr::Binding::new(&rgrip_act, path("/user/hand/right/input/grip/pose")),
                xr::Binding::new(&raim_act, path("/user/hand/right/input/aim/pose")),
            ],
        );
        session.attach_action_sets(&[&actions])?;
        let lgrip_space = lgrip_act.create_space(&session, xr::Path::NULL, xr::Posef::IDENTITY)?;
        let rgrip_space = rgrip_act.create_space(&session, xr::Path::NULL, xr::Posef::IDENTITY)?;
        let raim_space = raim_act.create_space(&session, xr::Path::NULL, xr::Posef::IDENTITY)?;

        // ---- Swapchain: colour (UNORM: the splat's colours blend as the web view's do), density map
        let views = instance.enumerate_view_configuration_views(system, VIEW_TYPE)?;
        let ext2d = vk::Extent2D { width: views[0].recommended_image_rect_width, height: views[0].recommended_image_rect_height };
        let formats = session.enumerate_swapchain_formats()?;
        let color_format = [vk::Format::R8G8B8A8_UNORM, vk::Format::B8G8R8A8_UNORM, vk::Format::R8G8B8A8_SRGB, vk::Format::B8G8R8A8_SRGB]
            .into_iter()
            .find(|f| formats.contains(&(f.as_raw() as u32)))
            .context("no usable swapchain format")?;
        let srgb = matches!(color_format, vk::Format::R8G8B8A8_SRGB | vk::Format::B8G8R8A8_SRGB);
        println!("views {}x{} each, format {:?}", ext2d.width, ext2d.height, color_format);

        let mut fov_info = xr::sys::SwapchainCreateInfoFoveationFB { ty: xr::sys::SwapchainCreateInfoFoveationFB::TYPE, next: std::ptr::null_mut(), flags: xr::sys::SwapchainCreateFoveationFlagsFB::FRAGMENT_DENSITY_MAP };
        let vk_meta = xr::sys::VulkanSwapchainCreateInfoMETA {
            ty: xr::sys::VulkanSwapchainCreateInfoMETA::TYPE,
            next: std::ptr::null(),
            additional_create_flags: vk::ImageCreateFlags::FRAGMENT_DENSITY_MAP_OFFSET_QCOM.as_raw() as _,
            additional_usage_flags: 0,
        };
        if use_offset {
            fov_info.next = &vk_meta as *const _ as *mut c_void;
        }
        let sci = xr::sys::SwapchainCreateInfo {
            ty: xr::sys::SwapchainCreateInfo::TYPE,
            next: if use_fdm { &fov_info as *const _ as *const c_void } else { std::ptr::null() },
            create_flags: xr::sys::SwapchainCreateFlags::EMPTY,
            usage_flags: xr::sys::SwapchainUsageFlags::COLOR_ATTACHMENT,
            format: color_format.as_raw() as i64,
            sample_count: 1,
            width: ext2d.width,
            height: ext2d.height,
            face_count: 1,
            array_size: VIEWS,
            mip_count: 1,
        };
        let mut sc_raw = <xr::sys::Swapchain as xr::sys::Handle>::from_raw(0);
        let r = (instance.fp().create_swapchain)(session.as_raw(), &sci, &mut sc_raw);
        if r != xr::sys::Result::SUCCESS {
            bail!("xrCreateSwapchain: {:?}", r);
        }
        let mut swapchain = xr::Swapchain::<xr::Vulkan>::from_raw(session.clone(), sc_raw);

        // Its images, each with its density map
        let mut count = 0u32;
        (instance.fp().enumerate_swapchain_images)(sc_raw, 0, &mut count, std::ptr::null_mut());
        let mut fdm_imgs: Vec<xr::sys::SwapchainImageFoveationVulkanFB> = (0..count)
            .map(|_| xr::sys::SwapchainImageFoveationVulkanFB { ty: xr::sys::SwapchainImageFoveationVulkanFB::TYPE, next: std::ptr::null_mut(), image: 0, width: 0, height: 0 })
            .collect();
        let mut imgs: Vec<xr::sys::SwapchainImageVulkanKHR> = (0..count as usize)
            .map(|i| xr::sys::SwapchainImageVulkanKHR {
                ty: xr::sys::SwapchainImageVulkanKHR::TYPE,
                next: if use_fdm { &mut fdm_imgs[i] as *mut _ as *mut c_void } else { std::ptr::null_mut() },
                image: 0,
            })
            .collect();
        let r = (instance.fp().enumerate_swapchain_images)(sc_raw, count, &mut count, imgs.as_mut_ptr() as *mut xr::sys::SwapchainImageBaseHeader);
        if r != xr::sys::Result::SUCCESS {
            bail!("xrEnumerateSwapchainImages: {:?}", r);
        }
        let use_fdm = use_fdm && fdm_imgs.iter().all(|f| f.image != 0);
        if use_fdm {
            println!("density map images: {}x{}", fdm_imgs[0].width, fdm_imgs[0].height);
        } else if fov_exts {
            println!("no density map images from the runtime: foveation off");
        }
        let use_offset = use_offset && use_fdm;

        // Foveation: a profile (its level from the menu; eye-tracked when offered) applied to the
        // swapchain; changed while running by applying a new one
        let mut profile = <xr::sys::FoveationProfileFB as xr::sys::Handle>::from_raw(0);
        let apply_foveation = |level: u8, profile: &mut xr::sys::FoveationProfileFB| {
            if !use_fdm {
                return;
            }
            let et = xr::sys::FoveationEyeTrackedProfileCreateInfoMETA { ty: xr::sys::FoveationEyeTrackedProfileCreateInfoMETA::TYPE, next: std::ptr::null(), flags: xr::sys::FoveationEyeTrackedProfileCreateFlagsMETA::EMPTY };
            let lv = xr::sys::FoveationLevelProfileCreateInfoFB {
                ty: xr::sys::FoveationLevelProfileCreateInfoFB::TYPE,
                next: if use_offset && level > 0 { &et as *const _ as *mut c_void } else { std::ptr::null_mut() },
                level: xr::sys::FoveationLevelFB::from_raw(level.min(3) as i32), // 0 none, 1 low, 2 medium, 3 high
                vertical_offset: 0.0,
                dynamic: xr::sys::FoveationDynamicFB::DISABLED,
            };
            let pci = xr::sys::FoveationProfileCreateInfoFB { ty: xr::sys::FoveationProfileCreateInfoFB::TYPE, next: &lv as *const _ as *mut c_void };
            let f = instance.exts().fb_foveation.unwrap();
            let mut new = <xr::sys::FoveationProfileFB as xr::sys::Handle>::from_raw(0);
            let r = (f.create_foveation_profile)(session.as_raw(), &pci, &mut new);
            if r != xr::sys::Result::SUCCESS {
                println!("xrCreateFoveationProfileFB: {:?}", r);
                return;
            }
            let st = xr::sys::SwapchainStateFoveationFB { ty: xr::sys::SwapchainStateFoveationFB::TYPE, next: std::ptr::null_mut(), flags: xr::sys::SwapchainStateFoveationFlagsFB::EMPTY, profile: new };
            let u = instance.exts().fb_swapchain_update_state.unwrap();
            let r = (u.update_swapchain)(sc_raw, &st as *const _ as *const xr::sys::SwapchainStateBaseHeaderFB);
            println!("foveation level {level} applied: {:?}", r);
            if xr::sys::Handle::into_raw(*profile) != 0 {
                (f.destroy_foveation_profile)(*profile);
            }
            *profile = new;
        };

        // ---- Render pass: multiview colour (+ density map) ---------------------------------------
        let view_mask = [(1u32 << VIEWS) - 1];
        let mut attachments = vec![vk::AttachmentDescription {
            format: color_format,
            samples: vk::SampleCountFlags::TYPE_1,
            load_op: vk::AttachmentLoadOp::CLEAR,
            store_op: vk::AttachmentStoreOp::STORE,
            initial_layout: vk::ImageLayout::UNDEFINED,
            final_layout: vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL,
            ..Default::default()
        }];
        attachments.push(vk::AttachmentDescription {
            format: DEPTH_FORMAT,
            samples: vk::SampleCountFlags::TYPE_1,
            load_op: vk::AttachmentLoadOp::CLEAR,
            store_op: vk::AttachmentStoreOp::DONT_CARE,
            stencil_load_op: vk::AttachmentLoadOp::DONT_CARE,
            stencil_store_op: vk::AttachmentStoreOp::DONT_CARE,
            initial_layout: vk::ImageLayout::UNDEFINED,
            final_layout: vk::ImageLayout::DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
            ..Default::default()
        });
        if use_fdm {
            attachments.push(vk::AttachmentDescription {
                format: FDM_FORMAT,
                samples: vk::SampleCountFlags::TYPE_1,
                load_op: vk::AttachmentLoadOp::DONT_CARE,
                store_op: vk::AttachmentStoreOp::DONT_CARE,
                initial_layout: vk::ImageLayout::FRAGMENT_DENSITY_MAP_OPTIMAL_EXT,
                final_layout: vk::ImageLayout::FRAGMENT_DENSITY_MAP_OPTIMAL_EXT,
                ..Default::default()
            });
        }
        let color_ref = [vk::AttachmentReference { attachment: 0, layout: vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL }];
        let depth_ref = vk::AttachmentReference { attachment: 1, layout: vk::ImageLayout::DEPTH_STENCIL_ATTACHMENT_OPTIMAL };
        let subpass = [vk::SubpassDescription::default().color_attachments(&color_ref).depth_stencil_attachment(&depth_ref).pipeline_bind_point(vk::PipelineBindPoint::GRAPHICS)];
        let deps = [vk::SubpassDependency {
            src_subpass: vk::SUBPASS_EXTERNAL,
            dst_subpass: 0,
            src_stage_mask: vk::PipelineStageFlags::COLOR_ATTACHMENT_OUTPUT | vk::PipelineStageFlags::EARLY_FRAGMENT_TESTS | vk::PipelineStageFlags::LATE_FRAGMENT_TESTS,
            dst_stage_mask: vk::PipelineStageFlags::COLOR_ATTACHMENT_OUTPUT | vk::PipelineStageFlags::EARLY_FRAGMENT_TESTS | vk::PipelineStageFlags::LATE_FRAGMENT_TESTS,
            dst_access_mask: vk::AccessFlags::COLOR_ATTACHMENT_WRITE | vk::AccessFlags::DEPTH_STENCIL_ATTACHMENT_WRITE,
            ..Default::default()
        }];
        let mut mv = vk::RenderPassMultiviewCreateInfo::default().view_masks(&view_mask).correlation_masks(&view_mask);
        let mut fdm_rp = vk::RenderPassFragmentDensityMapCreateInfoEXT::default()
            .fragment_density_map_attachment(vk::AttachmentReference { attachment: 2, layout: vk::ImageLayout::FRAGMENT_DENSITY_MAP_OPTIMAL_EXT });
        let mut rpci = vk::RenderPassCreateInfo::default().attachments(&attachments).subpasses(&subpass).dependencies(&deps).push_next(&mut mv);
        if use_fdm {
            rpci = rpci.push_next(&mut fdm_rp);
        }
        let render_pass = dev.create_render_pass(&rpci, None)?;

        let depth_flags = if use_offset { vk::ImageCreateFlags::FRAGMENT_DENSITY_MAP_OFFSET_QCOM } else { vk::ImageCreateFlags::empty() };
        let depths: Vec<(vk::Image, vk::DeviceMemory, vk::ImageView)> = (0..count).map(|_| make_depth(&vk_instance, pd, &dev, ext2d, depth_flags)).collect::<Result<_>>()?;
        let targets: Vec<Target> = (0..count as usize)
            .map(|i| {
                let range = vk::ImageSubresourceRange { aspect_mask: vk::ImageAspectFlags::COLOR, base_mip_level: 0, level_count: 1, base_array_layer: 0, layer_count: VIEWS };
                let color = dev
                    .create_image_view(&vk::ImageViewCreateInfo::default().image(vk::Image::from_raw(imgs[i].image)).view_type(vk::ImageViewType::TYPE_2D_ARRAY).format(color_format).subresource_range(range), None)
                    .unwrap();
                let fdm = use_fdm.then(|| {
                    dev.create_image_view(&vk::ImageViewCreateInfo::default().image(vk::Image::from_raw(fdm_imgs[i].image)).view_type(vk::ImageViewType::TYPE_2D_ARRAY).format(FDM_FORMAT).subresource_range(range), None)
                        .unwrap()
                });
                let atts: Vec<vk::ImageView> = [color, depths[i].2].into_iter().chain(fdm).collect();
                let fb = dev.create_framebuffer(&vk::FramebufferCreateInfo::default().render_pass(render_pass).attachments(&atts).width(ext2d.width).height(ext2d.height).layers(1), None).unwrap();
                Target { fb, color, fdm }
            })
            .collect();

        // ---- Buffers, descriptors, pipeline -----------------------------------------------------
        let storage = vk::BufferUsageFlags::STORAGE_BUFFER;
        let splats_buf = make_buf(&vk_instance, pd, &dev, (n * 32) as u64, storage)?;
        splats_buf.write(&placed.gpu);
        drop(placed.gpu);
        let index_buf = make_buf(&vk_instance, pd, &dev, (n * 6 * 4) as u64, vk::BufferUsageFlags::INDEX_BUFFER)?;
        {
            let mut idx = Vec::with_capacity(n * 6);
            for s in 0..n as u32 {
                let v = s * 4;
                idx.extend_from_slice(&[v, v + 1, v + 2, v + 2, v + 1, v + 3]);
            }
            index_buf.write(&idx);
        }
        let order_bufs: Vec<Buf> = (0..DEPTH).map(|_| make_buf(&vk_instance, pd, &dev, (n * 4) as u64, storage)).collect::<Result<_>>()?;
        let uni_bufs: Vec<Buf> = (0..DEPTH).map(|_| make_buf(&vk_instance, pd, &dev, std::mem::size_of::<FrameUniform>() as u64, vk::BufferUsageFlags::UNIFORM_BUFFER)).collect::<Result<_>>()?;
        let mut order_gen = [0u64; DEPTH];

        let bindings = [
            vk::DescriptorSetLayoutBinding::default().binding(0).descriptor_type(vk::DescriptorType::STORAGE_BUFFER).descriptor_count(1).stage_flags(vk::ShaderStageFlags::VERTEX),
            vk::DescriptorSetLayoutBinding::default().binding(1).descriptor_type(vk::DescriptorType::STORAGE_BUFFER).descriptor_count(1).stage_flags(vk::ShaderStageFlags::VERTEX),
            vk::DescriptorSetLayoutBinding::default().binding(2).descriptor_type(vk::DescriptorType::UNIFORM_BUFFER).descriptor_count(1).stage_flags(vk::ShaderStageFlags::VERTEX),
        ];
        let dsl = dev.create_descriptor_set_layout(&vk::DescriptorSetLayoutCreateInfo::default().bindings(&bindings), None)?;
        let pool_sizes = [
            vk::DescriptorPoolSize { ty: vk::DescriptorType::STORAGE_BUFFER, descriptor_count: 2 * DEPTH as u32 },
            vk::DescriptorPoolSize { ty: vk::DescriptorType::UNIFORM_BUFFER, descriptor_count: DEPTH as u32 },
        ];
        let dpool = dev.create_descriptor_pool(&vk::DescriptorPoolCreateInfo::default().max_sets(DEPTH as u32).pool_sizes(&pool_sizes), None)?;
        let layouts = [dsl; DEPTH];
        let sets = dev.allocate_descriptor_sets(&vk::DescriptorSetAllocateInfo::default().descriptor_pool(dpool).set_layouts(&layouts))?;
        for i in 0..DEPTH {
            let bi = |b: &Buf| [vk::DescriptorBufferInfo { buffer: b.buf, offset: 0, range: vk::WHOLE_SIZE }];
            let (b0, b1, b2) = (bi(&splats_buf), bi(&order_bufs[i]), bi(&uni_bufs[i]));
            let writes = [
                vk::WriteDescriptorSet::default().dst_set(sets[i]).dst_binding(0).descriptor_type(vk::DescriptorType::STORAGE_BUFFER).buffer_info(&b0),
                vk::WriteDescriptorSet::default().dst_set(sets[i]).dst_binding(1).descriptor_type(vk::DescriptorType::STORAGE_BUFFER).buffer_info(&b1),
                vk::WriteDescriptorSet::default().dst_set(sets[i]).dst_binding(2).descriptor_type(vk::DescriptorType::UNIFORM_BUFFER).buffer_info(&b2),
            ];
            dev.update_descriptor_sets(&writes, &[]);
        }
        let playout = dev.create_pipeline_layout(&vk::PipelineLayoutCreateInfo::default().set_layouts(&[dsl]), None)?;
        let spv = |b: &[u8]| ash::util::read_spv(&mut std::io::Cursor::new(b)).unwrap();
        let vs = dev.create_shader_module(&vk::ShaderModuleCreateInfo::default().code(&spv(include_bytes!(concat!(env!("OUT_DIR"), "/splat.vert.spv")))), None)?;
        let fs = dev.create_shader_module(&vk::ShaderModuleCreateInfo::default().code(&spv(include_bytes!(concat!(env!("OUT_DIR"), "/splat.frag.spv")))), None)?;
        let stages = [
            vk::PipelineShaderStageCreateInfo::default().stage(vk::ShaderStageFlags::VERTEX).module(vs).name(c"main"),
            vk::PipelineShaderStageCreateInfo::default().stage(vk::ShaderStageFlags::FRAGMENT).module(fs).name(c"main"),
        ];
        let blend_att = [vk::PipelineColorBlendAttachmentState {
            blend_enable: vk::TRUE,
            src_color_blend_factor: vk::BlendFactor::ONE,
            dst_color_blend_factor: vk::BlendFactor::ONE_MINUS_SRC_ALPHA,
            color_blend_op: vk::BlendOp::ADD,
            src_alpha_blend_factor: vk::BlendFactor::ONE,
            dst_alpha_blend_factor: vk::BlendFactor::ONE_MINUS_SRC_ALPHA,
            alpha_blend_op: vk::BlendOp::ADD,
            color_write_mask: vk::ColorComponentFlags::RGBA,
        }];
        let dyn_states = [vk::DynamicState::VIEWPORT, vk::DynamicState::SCISSOR];
        let pipeline = dev
            .create_graphics_pipelines(
                vk::PipelineCache::null(),
                &[vk::GraphicsPipelineCreateInfo::default()
                    .stages(&stages)
                    .vertex_input_state(&vk::PipelineVertexInputStateCreateInfo::default())
                    .input_assembly_state(&vk::PipelineInputAssemblyStateCreateInfo::default().topology(vk::PrimitiveTopology::TRIANGLE_LIST))
                    .viewport_state(&vk::PipelineViewportStateCreateInfo::default().viewport_count(1).scissor_count(1))
                    .rasterization_state(&vk::PipelineRasterizationStateCreateInfo::default().cull_mode(vk::CullModeFlags::NONE).polygon_mode(vk::PolygonMode::FILL).line_width(1.0))
                    .multisample_state(&vk::PipelineMultisampleStateCreateInfo::default().rasterization_samples(vk::SampleCountFlags::TYPE_1))
                    .depth_stencil_state(&vk::PipelineDepthStencilStateCreateInfo::default().depth_test_enable(true).depth_write_enable(false).depth_compare_op(vk::CompareOp::LESS_OR_EQUAL))
                    .color_blend_state(&vk::PipelineColorBlendStateCreateInfo::default().attachments(&blend_att))
                    .dynamic_state(&vk::PipelineDynamicStateCreateInfo::default().dynamic_states(&dyn_states))
                    .layout(playout)
                    .render_pass(render_pass)
                    .subpass(0)],
                None,
            )
            .map_err(|(_, e)| e)?[0];
        dev.destroy_shader_module(vs, None);
        dev.destroy_shader_module(fs, None);

        // The scene (voxels as points, the truck as triangles) and the picture panel
        let push_range = [vk::PushConstantRange { stage_flags: vk::ShaderStageFlags::VERTEX | vk::ShaderStageFlags::FRAGMENT, offset: 0, size: std::mem::size_of::<Push>() as u32 }];
        let tex_binding = [vk::DescriptorSetLayoutBinding::default().binding(0).descriptor_type(vk::DescriptorType::COMBINED_IMAGE_SAMPLER).descriptor_count(1).stage_flags(vk::ShaderStageFlags::FRAGMENT)];
        let tex_dsl = dev.create_descriptor_set_layout(&vk::DescriptorSetLayoutCreateInfo::default().bindings(&tex_binding), None)?;
        let tex_pool = dev.create_descriptor_pool(
            &vk::DescriptorPoolCreateInfo::default().max_sets(3 * DEPTH as u32).pool_sizes(&[vk::DescriptorPoolSize { ty: vk::DescriptorType::COMBINED_IMAGE_SAMPLER, descriptor_count: 3 * DEPTH as u32 }]),
            None,
        )?;
        let mut tex_sets = dev.allocate_descriptor_sets(&vk::DescriptorSetAllocateInfo::default().descriptor_pool(tex_pool).set_layouts(&[tex_dsl; 3 * DEPTH]))?;
        let mut pic_tex = TexSlot::new(tex_sets.drain(..DEPTH).collect());
        let mut menu_tex = TexSlot::new(tex_sets.drain(..DEPTH).collect());
        let mut strip_tex = TexSlot::new(tex_sets.drain(..DEPTH).collect());
        let sampler = dev.create_sampler(
            &vk::SamplerCreateInfo::default()
                .mag_filter(vk::Filter::LINEAR)
                .min_filter(vk::Filter::LINEAR)
                .address_mode_u(vk::SamplerAddressMode::CLAMP_TO_EDGE)
                .address_mode_v(vk::SamplerAddressMode::CLAMP_TO_EDGE),
            None,
        )?;
        let scene_layout = dev.create_pipeline_layout(&vk::PipelineLayoutCreateInfo::default().set_layouts(&[dsl]).push_constant_ranges(&push_range), None)?;
        let pic_layout = dev.create_pipeline_layout(&vk::PipelineLayoutCreateInfo::default().set_layouts(&[dsl, tex_dsl]).push_constant_ranges(&push_range), None)?;
        let module = |b: &[u8]| dev.create_shader_module(&vk::ShaderModuleCreateInfo::default().code(&spv(b)), None).unwrap();
        let (svs, sfs) = (module(include_bytes!(concat!(env!("OUT_DIR"), "/scene.vert.spv"))), module(include_bytes!(concat!(env!("OUT_DIR"), "/scene.frag.spv"))));
        let (pvs, pfs) = (module(include_bytes!(concat!(env!("OUT_DIR"), "/picture.vert.spv"))), module(include_bytes!(concat!(env!("OUT_DIR"), "/picture.frag.spv"))));
        let opaque = [vk::PipelineColorBlendAttachmentState { blend_enable: vk::FALSE, color_write_mask: vk::ColorComponentFlags::RGBA, ..Default::default() }];
        let blended = [vk::PipelineColorBlendAttachmentState {
            blend_enable: vk::TRUE,
            src_color_blend_factor: vk::BlendFactor::ONE,
            dst_color_blend_factor: vk::BlendFactor::ONE_MINUS_SRC_ALPHA,
            color_blend_op: vk::BlendOp::ADD,
            src_alpha_blend_factor: vk::BlendFactor::ONE,
            dst_alpha_blend_factor: vk::BlendFactor::ONE_MINUS_SRC_ALPHA,
            alpha_blend_op: vk::BlendOp::ADD,
            color_write_mask: vk::ColorComponentFlags::RGBA,
        }];
        let vbind = [vk::VertexInputBindingDescription { binding: 0, stride: 16, input_rate: vk::VertexInputRate::VERTEX }];
        let vattr = [
            vk::VertexInputAttributeDescription { location: 0, binding: 0, format: vk::Format::R32G32B32_SFLOAT, offset: 0 },
            vk::VertexInputAttributeDescription { location: 1, binding: 0, format: vk::Format::R8G8B8A8_UNORM, offset: 12 },
        ];
        let solid_bind = [vk::VertexInputBindingDescription { binding: 0, stride: 28, input_rate: vk::VertexInputRate::VERTEX }];
        let solid_attr = [
            vk::VertexInputAttributeDescription { location: 0, binding: 0, format: vk::Format::R32G32B32_SFLOAT, offset: 0 },
            vk::VertexInputAttributeDescription { location: 1, binding: 0, format: vk::Format::R32G32B32_SFLOAT, offset: 12 },
            vk::VertexInputAttributeDescription { location: 2, binding: 0, format: vk::Format::R8G8B8A8_UNORM, offset: 24 },
        ];
        let mesh_bind = [vk::VertexInputBindingDescription { binding: 0, stride: 20, input_rate: vk::VertexInputRate::VERTEX }];
        let mesh_attr = [
            vk::VertexInputAttributeDescription { location: 0, binding: 0, format: vk::Format::R32G32B32_SFLOAT, offset: 0 },
            vk::VertexInputAttributeDescription { location: 1, binding: 0, format: vk::Format::R32G32_SFLOAT, offset: 12 },
        ];
        // verts: 0 none, 1 the scene's (pos, rgba), 2 solid (pos, normal, rgba), 3 textured mesh (pos, uv);
        // depth: 0 off, 1 test and write, 2 test only
        let make = |vs: vk::ShaderModule, fs: vk::ShaderModule, layout: vk::PipelineLayout, topo: vk::PrimitiveTopology, verts: u8, depth: u8, blend: bool| -> vk::Pipeline {
            let st = [
                vk::PipelineShaderStageCreateInfo::default().stage(vk::ShaderStageFlags::VERTEX).module(vs).name(c"main"),
                vk::PipelineShaderStageCreateInfo::default().stage(vk::ShaderStageFlags::FRAGMENT).module(fs).name(c"main"),
            ];
            let vi = match verts {
                1 => vk::PipelineVertexInputStateCreateInfo::default().vertex_binding_descriptions(&vbind).vertex_attribute_descriptions(&vattr),
                2 => vk::PipelineVertexInputStateCreateInfo::default().vertex_binding_descriptions(&solid_bind).vertex_attribute_descriptions(&solid_attr),
                3 => vk::PipelineVertexInputStateCreateInfo::default().vertex_binding_descriptions(&mesh_bind).vertex_attribute_descriptions(&mesh_attr),
                _ => vk::PipelineVertexInputStateCreateInfo::default(),
            };
            dev.create_graphics_pipelines(
                vk::PipelineCache::null(),
                &[vk::GraphicsPipelineCreateInfo::default()
                    .stages(&st)
                    .vertex_input_state(&vi)
                    .input_assembly_state(&vk::PipelineInputAssemblyStateCreateInfo::default().topology(topo))
                    .viewport_state(&vk::PipelineViewportStateCreateInfo::default().viewport_count(1).scissor_count(1))
                    .rasterization_state(&vk::PipelineRasterizationStateCreateInfo::default().cull_mode(vk::CullModeFlags::NONE).polygon_mode(vk::PolygonMode::FILL).line_width(1.0))
                    .multisample_state(&vk::PipelineMultisampleStateCreateInfo::default().rasterization_samples(vk::SampleCountFlags::TYPE_1))
                    .depth_stencil_state(&vk::PipelineDepthStencilStateCreateInfo::default().depth_test_enable(depth > 0).depth_write_enable(depth == 1).depth_compare_op(vk::CompareOp::LESS_OR_EQUAL))
                    .color_blend_state(&vk::PipelineColorBlendStateCreateInfo::default().attachments(if blend { &blended } else { &opaque }))
                    .dynamic_state(&vk::PipelineDynamicStateCreateInfo::default().dynamic_states(&dyn_states))
                    .layout(layout)
                    .render_pass(render_pass)
                    .subpass(0)],
                None,
            )
            .map_err(|(_, e)| e)
            .unwrap()[0]
        };
        let (solid_vs, solid_fs, mesh_vs) = (
            module(include_bytes!(concat!(env!("OUT_DIR"), "/solid.vert.spv"))),
            module(include_bytes!(concat!(env!("OUT_DIR"), "/solid.frag.spv"))),
            module(include_bytes!(concat!(env!("OUT_DIR"), "/picmesh.vert.spv"))),
        );
        let points_pipe = make(svs, sfs, scene_layout, vk::PrimitiveTopology::POINT_LIST, 1, 1, false);
        let tris_pipe = make(svs, sfs, scene_layout, vk::PrimitiveTopology::TRIANGLE_LIST, 1, 1, false);
        let solid_pipe = make(solid_vs, solid_fs, scene_layout, vk::PrimitiveTopology::TRIANGLE_LIST, 2, 1, false);
        let sphere_pipe = make(mesh_vs, pfs, pic_layout, vk::PrimitiveTopology::TRIANGLE_LIST, 3, 2, true);
        let ui_pipe = make(pvs, pfs, pic_layout, vk::PrimitiveTopology::TRIANGLE_LIST, 0, 0, true);
        for m in [svs, sfs, pvs, pfs, solid_vs, solid_fs, mesh_vs] {
            dev.destroy_shader_module(m, None);
        }
        // Per frame slot: the scene's vertices (voxels then the truck), the picture's staging buffer
        const MAX_POINTS: usize = 300_000;
        const DYN_MAX: usize = 32768; // ribbons, the laser, markers: rewritten every frame after the map's points
        let scene_bufs: Vec<Buf> = (0..DEPTH).map(|_| make_buf(&vk_instance, pd, &dev, (MAX_POINTS + 256 + DYN_MAX) as u64 * 16, vk::BufferUsageFlags::VERTEX_BUFFER)).collect::<Result<_>>()?;
        let mut scene_seq = [u64::MAX; DEPTH];
        let mut scene_counts = [(0u32, 0u32); DEPTH];
        let mut pic_seq_shown = 0u64;
        let mut frame_no = 0u64;
        // The panels
        let mut fonts = ui::Fonts::load()?;
        let mut prefs: Prefs = std::fs::read(prefs_path()).ok().and_then(|b| serde_json::from_slice(&b).ok()).unwrap_or_default();
        prefs.table_scale = prefs.table_scale.min(TABLE_SCALES.len() - 1);
        prefs.driver_scale = prefs.driver_scale.min(DRIVER_SCALES.len() - 1);
        let mut saved_prefs = prefs.clone();
        apply_foveation(prefs.foveation, &mut profile);
        let mut fov_applied = prefs.foveation;
        let mut menu_open = a.debug_menu;
        let mut menu_hits: Vec<ui::Hit> = Vec::new();
        let mut menu_drawn: Option<(ui::MenuModel, Option<(i32, i32)>, bool)> = None;
        let mut strip_drawn: Option<ui::StripModel> = None;
        let mut toasts: Vec<(String, Instant)> = Vec::new();
        let mut drive_on = a.drive;
        let mut clear_confirm: Option<Instant> = None;
        let mut goal: Option<Vec3> = None;
        let (mut trig_latch, mut trig_from_menu, mut a_latch) = (false, false, false);
        let mut grab_prev: (Option<Vec3>, Option<Vec3>) = (None, None);
        let mut strip_yaw: Option<f32> = None;
        let mut anchor: Option<Mat4> = None; // driver view: where the truck's camera sits (your head when you chose it)
        let mut reset_pending = true;
        let (mut shot_buf, mut shot_done): (Option<(Buf, usize)>, bool) = (None, false);
        let (mut last_fps, mut last_gpu, mut cam_fps, mut cam_frames_seen) = (0f64, 0f64, 0f64, 0u64);
        // The truck's solid model (from the relay; boxes the SCX30's size without it): one vertex and
        // one index buffer, the parts as ranges of them
        let truck = login.as_ref().and_then(|l| relay::fetch_model(l).map_err(|e| println!("truck model: {e:#}")).ok()).and_then(|b| model::parse(&b).map_err(|e| println!("truck model: {e:#}")).ok()).unwrap_or_else(model::fallback);
        let mut parts: Vec<(u32, u32, i32)> = Vec::new(); // first index, count, vertex offset: body, wheel, trailer, trailer wheel
        let (mut all_v, mut all_i): (Vec<model::V>, Vec<u32>) = (Vec::new(), Vec::new());
        for m in [Some(&truck.body), Some(&truck.wheel), truck.trailer.as_ref(), truck.trailer_wheel.as_ref().map(|(m, _)| m)] {
            match m {
                Some(m) => {
                    parts.push((all_i.len() as u32, m.i.len() as u32, all_v.len() as i32));
                    all_v.extend_from_slice(&m.v);
                    all_i.extend_from_slice(&m.i);
                }
                None => parts.push((0, 0, 0)),
            }
        }
        println!("truck model: {} vertices{}", all_v.len(), if truck.trailer.is_some() { ", with the trailer" } else { "" });
        let solid_vb = make_buf(&vk_instance, pd, &dev, (all_v.len() * 28) as u64, vk::BufferUsageFlags::VERTEX_BUFFER)?;
        solid_vb.write(&all_v);
        let solid_ib = make_buf(&vk_instance, pd, &dev, (all_i.len() * 4) as u64, vk::BufferUsageFlags::INDEX_BUFFER)?;
        solid_ib.write(&all_i);
        let trailer_wheel_at = truck.trailer_wheel.as_ref().map(|(_, at)| *at);
        let mut wheels = model::WheelMotion::default();
        let mut states_seen = 0u64;
        let t_start = Instant::now();
        let mut raw_pose: Option<relay::Pose> = None;
        // The camera picture on a sphere round the truck's camera: a grid, its vertices per frame slot
        const GX: u32 = 24;
        const GY: u32 = 18;
        let sphere_bufs: Vec<Buf> = (0..DEPTH).map(|_| make_buf(&vk_instance, pd, &dev, ((GX + 1) * (GY + 1) * 20) as u64, vk::BufferUsageFlags::VERTEX_BUFFER)).collect::<Result<_>>()?;
        let sphere_ib = make_buf(&vk_instance, pd, &dev, (GX * GY * 6 * 4) as u64, vk::BufferUsageFlags::INDEX_BUFFER)?;
        {
            let mut idx = Vec::new();
            for j in 0..GY {
                for i in 0..GX {
                    let a = j * (GX + 1) + i;
                    idx.extend_from_slice(&[a, a + 1, a + GX + 1, a + 1, a + GX + 2, a + GX + 1]);
                }
            }
            sphere_ib.write(&idx);
        }
        let mut scene_floor = [true; DEPTH];
        let mut scene_colour_gen = [u64::MAX; DEPTH];
        let mut voxel_cols: std::collections::HashMap<[i16; 3], [u8; 3]> = std::collections::HashMap::new();
        let (mut colour_gen, mut colour_built_at) = (0u64, Instant::now());
        let mut drive_smooth: Option<relay::Pose> = None;
        let (mut collision_was, mut collision_at) = (false, None::<Instant>);
        let mut arc_pts: Vec<Vec3> = Vec::new(); // the arc pointer's path (stage)
        let mut click_latch = false;
        let (mut trig_max, mut stick_max, mut trig_inactive, mut controls_seen) = (0f32, 0f32, 0u32, 0u64);
        let mut cam = relay::CamCal::default();
        let mut y_latch = false;
        let mut b_latch = false;
        let _ = &a.opacity;
        let mut smooth_pose: Option<relay::Pose> = None;

        let cmd_pool = dev.create_command_pool(&vk::CommandPoolCreateInfo::default().queue_family_index(qfi).flags(vk::CommandPoolCreateFlags::RESET_COMMAND_BUFFER), None)?;
        let cmds = dev.allocate_command_buffers(&vk::CommandBufferAllocateInfo::default().command_pool(cmd_pool).command_buffer_count(DEPTH as u32))?;
        let fences: Vec<vk::Fence> = (0..DEPTH).map(|_| dev.create_fence(&vk::FenceCreateInfo::default().flags(vk::FenceCreateFlags::SIGNALED), None).unwrap()).collect();
        let qpool = dev.create_query_pool(&vk::QueryPoolCreateInfo::default().query_type(vk::QueryType::TIMESTAMP).query_count(2 * DEPTH as u32), None)?;
        let ts_period = pd_props.limits.timestamp_period as f64;
        let mut queried = [false; DEPTH];

        // The map in the play area: z up -> y up, the map's origin at the area's centre
        let base = Mat4::from_cols_array(&[1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
        let mut nav = base; // stage <- map
        let mut sorted_at: Option<Vec3> = None;

        // ---- Main loop ---------------------------------------------------------------------------
        let mut events = xr::EventDataBuffer::new();
        let mut session_running = false;
        let mut frame = 0usize;
        let mut last_time: Option<i64> = None;
        let (mut stat_t, mut stat_frames, mut stat_cpu, mut stat_gpu, mut stat_gpu_n, mut stat_late) = (Instant::now(), 0u32, 0f64, 0f64, 0u32, 0u32);
        let mut fov_valid = 0u32;
        'main: loop {
            if !running.load(Ordering::Relaxed) {
                match session.request_exit() {
                    Ok(()) => {}
                    Err(xr::sys::Result::ERROR_SESSION_NOT_RUNNING) => break,
                    Err(e) => bail!("request_exit: {e}"),
                }
            }
            while let Some(ev) = instance.poll_event(&mut events)? {
                match ev {
                    xr::Event::SessionStateChanged(e) => {
                        println!("session: {:?}", e.state());
                        match e.state() {
                            xr::SessionState::READY => {
                                session.begin(VIEW_TYPE)?;
                                session_running = true;
                            }
                            xr::SessionState::STOPPING => {
                                session.end()?;
                                session_running = false;
                            }
                            xr::SessionState::EXITING | xr::SessionState::LOSS_PENDING => break 'main,
                            _ => {}
                        }
                    }
                    xr::Event::InstanceLossPending(_) => break 'main,
                    _ => {}
                }
            }
            if !session_running {
                std::thread::sleep(std::time::Duration::from_millis(50));
                continue;
            }

            let fs_ = frame_wait.wait()?;
            let cpu0 = Instant::now();
            frame_stream.begin()?;
            if !fs_.should_render {
                frame_stream.end(fs_.predicted_display_time, blend, &[])?;
                continue;
            }
            if let Some(lt) = last_time {
                let dt_ns = fs_.predicted_display_time.as_nanos() - lt;
                if dt_ns > (fs_.predicted_display_period.as_nanos() * 3) / 2 {
                    stat_late += 1;
                }
            }
            let dt = last_time.map(|lt| ((fs_.predicted_display_time.as_nanos() - lt) as f32 * 1e-9).min(0.1)).unwrap_or(0.0);
            last_time = Some(fs_.predicted_display_time.as_nanos());

            // ---- Input -----------------------------------------------------------------------------
            session.sync_actions(&[(&actions).into()])?;
            let t_now = fs_.predicted_display_time;
            let head = view_space.locate(&space, t_now)?;
            let head_m = pose_mat(head.pose);
            let head_p = head_m.w_axis.truncate();
            let head_fwd = (head_m.z_axis.truncate() * Vec3::new(-1.0, 0.0, -1.0)).normalize_or(Vec3::NEG_Z);
            let locate = |sp: &xr::Space| -> Option<Mat4> {
                let l = sp.locate(&space, t_now).ok()?;
                let f = l.location_flags;
                (f.contains(xr::SpaceLocationFlags::POSITION_VALID) && f.contains(xr::SpaceLocationFlags::ORIENTATION_VALID)).then(|| pose_mat(l.pose))
            };
            let (lgrip_m, rgrip_m, raim_m) = (locate(&lgrip_space), locate(&rgrip_space), locate(&raim_space));
            let mv_in = move_stick.state(&session, xr::Path::NULL)?;
            let tn_in = turn_stick.state(&session, xr::Path::NULL)?;
            let trig = deadman.state(&session, xr::Path::NULL)?;
            let rev = reverse.state(&session, xr::Path::NULL)?;
            let rev_v = if rev.is_active { rev.current_state } else { 0.0 };
            let trig_v = if trig.is_active { trig.current_state } else { 0.0 };
            if trig.is_active {
                trig_max = trig_max.max(trig.current_state);
            } else {
                trig_inactive += 1;
            }
            if mv_in.is_active {
                stick_max = stick_max.max(mv_in.current_state.x.abs().max(mv_in.current_state.y.abs()));
            }
            let b_now = estop_btn.state(&session, xr::Path::NULL)?.current_state;
            let y_now = menu_btn.state(&session, xr::Path::NULL)?.current_state;
            let a_now = go_btn.state(&session, xr::Path::NULL)?.current_state;
            let click_now = pointer_btn.state(&session, xr::Path::NULL)?.current_state;
            if click_now && !click_latch {
                prefs.arc = !prefs.arc;
                toasts.push((if prefs.arc { "Arc pointer (right stick: further / nearer)" } else { "Straight pointer" }.to_string(), Instant::now()));
            }
            click_latch = click_now;
            let squeeze = |act: &xr::Action<f32>| act.state(&session, xr::Path::NULL).map(|s| s.is_active && s.current_state > 0.6).unwrap_or(false);
            let (lgrab, rgrab) = (squeeze(&lsqueeze) && lgrip_m.is_some(), squeeze(&rsqueeze) && rgrip_m.is_some());
            let now = Instant::now();
            let mut toast = |t: &str| toasts.push((t.to_string(), Instant::now()));

            if y_now && !y_latch {
                menu_open = !menu_open;
            }
            y_latch = y_now;
            // The wrist menu (stage): above the left controller, tipped toward you
            let menu_scale = Mat4::from_scale(Vec3::new(MENU_HALF_W, MENU_HALF_W * ui::MENU_H as f32 / ui::MENU_W as f32, 1.0));
            let menu_stage = if !menu_open {
                None
            } else if let Some(g) = lgrip_m {
                // 12 cm above the left controller, turned to face your eyes (whatever the grip axes)
                let c = g.w_axis.truncate() + Vec3::new(0.0, 0.12, 0.0);
                let z = (head_p - c).normalize_or(Vec3::Z);
                let x = Vec3::Y.cross(z).normalize_or(Vec3::X);
                let y = z.cross(x);
                Some(Mat4::from_cols(x.extend(0.0), y.extend(0.0), z.extend(0.0), c.extend(1.0)) * menu_scale)
            } else if a.debug_menu {
                // no left controller: in front of the head (to look at it in a screenshot)
                Some(Mat4::from_translation(head_p + head_fwd * 0.45 + Vec3::new(0.0, -0.08, 0.0)) * Mat4::from_rotation_y(yaw_of(head_fwd)) * menu_scale)
            } else {
                None
            };
            // The laser: the right controller's aim, against the menu, else the floor (map frame)
            let (mut menu_hover, mut floor_hit, mut beam_len) = (None::<(f32, f32)>, None::<Vec3>, 0f32);
            if let Some(am) = raim_m {
                let (o, d) = (am.w_axis.truncate(), -am.z_axis.truncate().normalize());
                if let Some(pm) = menu_stage {
                    let inv = pm.inverse();
                    let (lo, ld) = (inv.transform_point3(o), inv.transform_vector3(d));
                    if ld.z.abs() > 1e-6 {
                        let t = -lo.z / ld.z;
                        let h = lo + ld * t;
                        if t > 0.0 && h.x.abs() <= 1.0 && h.y.abs() <= 1.0 {
                            menu_hover = Some(((h.x + 1.0) * 0.5 * ui::MENU_W as f32, (1.0 - h.y) * 0.5 * ui::MENU_H as f32));
                            beam_len = (pm.transform_point3(h) - o).length();
                        }
                    }
                }
                arc_pts.clear();
                if menu_hover.is_none() && prefs.arc {
                    // Thrown from the controller (stage metres, gravity down): it lands where it first
                    // comes down through the floor (vr.js arcHit)
                    let inv = nav.inverse();
                    let gz = smooth_pose.map(|p| p.z).unwrap_or(0.0);
                    let (mut prev, mut prev_z) = (o, inv.transform_point3(o).z);
                    arc_pts.push(o);
                    for i in 1..=90 {
                        let t = i as f32 * 0.03;
                        let q = o + d * prefs.arc_speed * t - Vec3::Y * (0.5 * 9.8 * t * t);
                        let mz = inv.transform_point3(q).z;
                        if prev_z > gz && mz <= gz {
                            let f = (prev_z - gz) / (prev_z - mz).max(1e-9);
                            let hit = prev.lerp(q, f);
                            arc_pts.push(hit);
                            floor_hit = Some(inv.transform_point3(hit));
                            break;
                        }
                        arc_pts.push(q);
                        prev = q;
                        prev_z = mz;
                    }
                    beam_len = 1.0;
                } else if menu_hover.is_none() {
                    let inv = nav.inverse();
                    let (mo, md) = (inv.transform_point3(o), inv.transform_vector3(d));
                    let gz = smooth_pose.map(|p| p.z).unwrap_or(0.0);
                    if md.z < -1e-6 {
                        let h = mo + md * ((gz - mo.z) / md.z);
                        let len = (nav.transform_point3(h) - o).length();
                        if len < 20.0 {
                            floor_hit = Some(h);
                            beam_len = len;
                        }
                    }
                }
                if beam_len == 0.0 {
                    beam_len = 2.0;
                }
            }

            // Menu: the trigger clicks what the laser is on (there it is not the dead man)
            let trig_down = trig_v > 0.5;
            if trig_down && !trig_latch {
                trig_from_menu = menu_hover.is_some();
            }
            if !trig_down {
                trig_from_menu = false;
            }
            let mut clicked: Option<(ui::Hit, f32)> = None;
            if let Some((hx, hy)) = menu_hover {
                if let Some(h) = menu_hits.iter().find(|h| h.enabled && h.contains(hx, hy)) {
                    if (trig_down && !trig_latch) || (trig_down && trig_from_menu && matches!(h.action, ui::Action::Opacity | ui::Action::CamOpacity)) {
                        clicked = Some((*h, hx));
                    }
                }
            }
            trig_latch = trig_down;
            let (exploring, following) = link.as_ref().map(|l| {
                let s = l.state.lock().unwrap();
                (s.exploring, s.following)
            }).unwrap_or((false, false));
            if let Some((h, hx)) = clicked {
                use ui::Action::*;
                match h.action {
                    Tab(t) => prefs.tab = t,
                    DriveToggle => {
                        drive_on = !drive_on;
                        toast(if drive_on { "Driving on: triggers forward / reverse, left stick steers" } else { "Driving off" });
                    }
                    Speed(crawl) => prefs.fast = !crawl,
                    Explore => {
                        if let Some(l) = &link {
                            l.brain_cmd(if exploring { "clearGoal" } else { "explore" });
                            toast(if exploring { "Stopping" } else { "Exploring" });
                        }
                    }
                    Follow => {
                        if let Some(l) = &link {
                            l.brain_cmd(if following { "clearGoal" } else { "follow" });
                            toast(if following { "Stopping" } else { "Following you" });
                        }
                    }
                    StopAutonomy => {
                        if let Some(l) = &link {
                            l.brain_cmd("clearGoal");
                        }
                        goal = None;
                        toast("Stopped");
                    }
                    Honk => {
                        if let Some(l) = &link {
                            l.honk();
                        }
                    }
                    Recover => {
                        if let Some(l) = &link {
                            l.send(serde_json::json!({ "type": "rollover_ack" }));
                            toast("Continuing after the fall");
                        }
                    }
                    ClearMap => {
                        if clear_confirm.is_some_and(|t| t.elapsed().as_secs_f32() < 3.0) {
                            if let Some(l) = &link {
                                l.brain_cmd("reset");
                            }
                            clear_confirm = None;
                            goal = None;
                            toast("Clearing the map");
                        } else {
                            clear_confirm = Some(now);
                        }
                    }
                    View(dv) => {
                        if dv != prefs.driver_view {
                            prefs.driver_view = dv;
                            reset_pending = true;
                        }
                    }
                    Scale(i) => {
                        if prefs.driver_view {
                            prefs.driver_scale = i.min(DRIVER_SCALES.len() - 1);
                        } else {
                            prefs.table_scale = i.min(TABLE_SCALES.len() - 1);
                        }
                        reset_pending = true;
                    }
                    SplatToggle => prefs.splat_on = !prefs.splat_on,
                    Opacity => prefs.opacity = ui::slider_fraction(&h, hx).max(0.05),
                    PointsToggle => prefs.points_on = !prefs.points_on,
                    PictureToggle => prefs.picture_on = !prefs.picture_on,
                    ResetView => reset_pending = true,
                    Foveation(l) => prefs.foveation = l.min(3),
                    Cutaway => prefs.cutaway = !prefs.cutaway,
                    FloorToggle => prefs.floor_on = !prefs.floor_on,
                    TrailToggle => prefs.trail_on = !prefs.trail_on,
                    PathToggle => prefs.path_on = !prefs.path_on,
                    PointSize(k) => prefs.point_size = k.min(2),
                    CamDist(k) => prefs.cam_dist = k.min(ui::CAM_DISTS.len() - 1),
                    CamOpacity => prefs.cam_opacity = ui::slider_fraction(&h, hx).max(0.1),
                    DriverStyle(k) => prefs.driver_style = k.min(2),
                    Colours(cam_) => prefs.colour_camera = cam_,
                    ZonesToggle => prefs.zones_on = !prefs.zones_on,
                    Smoothing(k) => prefs.smoothing = k.min(2),
                    AssistToggle => prefs.assist = !prefs.assist,
                    Lift(k) => prefs.driver_lift = if k == 0 { 0.0 } else { (prefs.driver_lift + 0.25 * k as f32).clamp(-0.5, 2.0) },
                }
            }
            if clear_confirm.is_some_and(|t| t.elapsed().as_secs_f32() >= 3.0) {
                clear_confirm = None;
            }

            // Driving, like a game pad: right trigger forward, left trigger reverse, left stick steers.
            // The right trigger drives only when it wasn't pressed on the menu (there it clicks).
            let fwd_v = if trig_from_menu || menu_hover.is_some() { 0.0 } else { trig_v };
            let held = drive_on && link.is_some();
            if let Some(l) = &link {
                let mut d = l.drive.lock().unwrap();
                if b_now && !b_latch {
                    d.estop = !d.estop;
                    println!("E-STOP {}", if d.estop { "on" } else { "off" });
                }
                d.enabled = drive_on;
                d.fast = prefs.fast;
                d.assist = prefs.assist;
                d.held = held;
                d.steering = if held && mv_in.is_active { mv_in.current_state.x } else { 0.0 };
                d.throttle = if held { (fwd_v - rev_v).clamp(-1.0, 1.0) } else { 0.0 };
            }
            b_latch = b_now;
            // A: the truck goes where the laser meets the floor
            if a_now && !a_latch {
                if let (Some(h), Some(l)) = (floor_hit, &link) {
                    l.goto(h.x, h.y);
                    goal = Some(h);
                    toast("Going there");
                }
            }
            a_latch = a_now;

            // ---- The view: tabletop (you move the world) or driver (you ride the truck's camera)
            let view_scale = nav.x_axis.truncate().length();
            if reset_pending {
                reset_pending = false;
                if prefs.driver_view {
                    anchor = Some(Mat4::from_translation(head_p) * Mat4::from_rotation_y(yaw_of(head_fwd)));
                } else {
                    let s_ = TABLE_SCALES[prefs.table_scale];
                    if s_ >= 0.999 {
                        nav = base; // walk around in the room, the map's origin at the play area's centre
                    } else {
                        // A table in front of you, the truck (or the map's middle) at its centre
                        let c = smooth_pose.map(|p| Vec3::new(p.x, p.y, p.z)).unwrap_or(Vec3::ZERO);
                        let pivot = head_p + head_fwd * 0.75 + Vec3::new(0.0, -0.45, 0.0);
                        nav = Mat4::from_translation(pivot) * Mat4::from_rotation_y(yaw_of(head_fwd)) * Mat4::from_scale(Vec3::splat(s_)) * base * Mat4::from_translation(-c);
                    }
                }
            }
            if prefs.driver_view {
                // Smoothed: the web view's comfort filter (vr.js updateSmooth, its time constant from the menu)
                if let Some(p) = raw_pose {
                    let tau = ui::SMOOTHING_S[prefs.smoothing.min(2) as usize];
                    let a = 1.0 - (-dt / tau).exp();
                    let s_ = drive_smooth.get_or_insert(p);
                    if (p.x - s_.x).hypot(p.y - s_.y) > 1.5 || wrap(p.theta - s_.theta).abs() > 2.0 {
                        *s_ = p;
                    }
                    s_.x += (p.x - s_.x) * a;
                    s_.y += (p.y - s_.y) * a;
                    s_.z += (p.z - s_.z) * a;
                    s_.theta += wrap(p.theta - s_.theta) * a;
                }
                let rp = if prefs.driver_style == 0 { drive_smooth.or(smooth_pose) } else { raw_pose.or(smooth_pose) };
                if let (Some(sp), Some(an)) = (rp, anchor) {
                    let dh = if prefs.driver_style == 2 {
                        // Raw: the camera's own axes, the truck's pitch and roll included (it bounces)
                        let r = camera_mat(sp, &cam);
                        Mat4::from_cols(-r.y_axis, r.z_axis, -r.x_axis, r.w_axis)
                    } else {
                        // Level, facing where the camera looks, at the camera (camera-model.js driver view)
                        let th = sp.theta + cam.yaw;
                        let fwd = Vec3::new(th.cos(), th.sin(), 0.0);
                        let back = -fwd;
                        let right = Vec3::Z.cross(back);
                        let (ct, st) = (sp.theta.cos(), sp.theta.sin());
                        let m = cam.mount;
                        let c = Vec3::new(sp.x + m[0] * ct - m[1] * st, sp.y + m[0] * st + m[1] * ct, sp.z + m[2]);
                        Mat4::from_cols(right.extend(0.0), Vec3::Z.extend(0.0), back.extend(0.0), c.extend(1.0))
                    };
                    // Raised view: the world sits lower round you, the camera still straight below
                    nav = Mat4::from_translation(Vec3::new(0.0, -prefs.driver_lift, 0.0)) * an * Mat4::from_scale(Vec3::splat(DRIVER_SCALES[prefs.driver_scale])) * dh.inverse();
                }
                if let (true, Some(an)) = (tn_in.is_active, anchor.as_mut()) {
                    // the right stick turns you in the cab
                    let x = tn_in.current_state.x;
                    if x.abs() > 0.1 {
                        *an = *an * Mat4::from_rotation_y(turn_rate(x) * dt); // right: you turn right
                    }
                }
            } else {
                // Grips: one hand moves the world, both turn and scale it
                let lp = lgrip_m.map(|m| m.w_axis.truncate()).filter(|_| lgrab);
                let rp = rgrip_m.map(|m| m.w_axis.truncate()).filter(|_| rgrab);
                match ((grab_prev.0, lp), (grab_prev.1, rp)) {
                    ((Some(a0), Some(a1)), (Some(b0), Some(b1))) => {
                        let (m0, m1) = ((a0 + b0) * 0.5, (a1 + b1) * 0.5);
                        let (v0, v1) = (b0 - a0, b1 - a1);
                        let yaw = f32::atan2(-v1.z, v1.x) - f32::atan2(-v0.z, v0.x);
                        let k = (v1.length() / v0.length().max(1e-3)).clamp(0.8, 1.25);
                        let k = if (view_scale * k) < 0.005 || (view_scale * k) > 3.0 { 1.0 } else { k };
                        nav = Mat4::from_translation(m1) * Mat4::from_rotation_y(wrap(yaw)) * Mat4::from_scale(Vec3::splat(k)) * Mat4::from_translation(-m0) * nav;
                    }
                    ((Some(p0), Some(p1)), _) | (_, (Some(p0), Some(p1))) => nav = Mat4::from_translation(p1 - p0) * nav,
                    _ => {}
                }
                grab_prev = (lp, rp);
                // Right stick: turn smoothly about the head, rise and sink (the left stick only steers)
                if tn_in.is_active {
                    let x = tn_in.current_state.x;
                    if x.abs() > 0.1 {
                        // right: you turn right (the world turns about your head)
                        let pivot = Vec3::new(head_p.x, 0.0, head_p.z);
                        nav = Mat4::from_translation(pivot) * Mat4::from_rotation_y(turn_rate(x) * dt) * Mat4::from_translation(-pivot) * nav;
                    }
                    let y = tn_in.current_state.y;
                    if y.abs() > 0.2 && !prefs.arc {
                        nav = Mat4::from_translation(Vec3::new(0.0, -y * 1.0 * dt, 0.0)) * nav;
                    }
                }
            }
            if prefs.arc && tn_in.is_active && tn_in.current_state.y.abs() > 0.2 {
                prefs.arc_speed = (prefs.arc_speed * (tn_in.current_state.y * dt * 1.2).exp()).clamp(1.5, 12.0);
            }
            if prefs.foveation != fov_applied {
                apply_foveation(prefs.foveation, &mut profile);
                fov_applied = prefs.foveation;
            }
            if prefs != saved_prefs {
                if let Some(dir) = prefs_path().parent() {
                    let _ = std::fs::create_dir_all(dir);
                }
                let _ = std::fs::write(prefs_path(), serde_json::to_vec_pretty(&prefs).unwrap_or_default());
                saved_prefs = prefs.clone();
            }

            // Sort for the head (map frame) once it has moved 3 cm
            let map_from_stage = nav.inverse();
            let head_map = map_from_stage.transform_point3(head_p);
            if sorted_at.is_none_or(|p| p.distance(head_map) > 0.03) && !sorter.busy.load(Ordering::Relaxed) {
                sorter.request(head_map.to_array());
                sorted_at = Some(head_map);
            }

            let (_, xr_views) = session.locate_views(VIEW_TYPE, fs_.predicted_display_time, &space)?;
            let image = swapchain.acquire_image()? as usize;
            dev.wait_for_fences(&[fences[frame]], true, u64::MAX)?;
            dev.reset_fences(&[fences[frame]])?;

            // GPU time of the frame that last used this slot
            if queried[frame] {
                let mut ts = [0u64; 2];
                if dev.get_query_pool_results(qpool, (frame * 2) as u32, &mut ts, vk::QueryResultFlags::TYPE_64).is_ok() {
                    stat_gpu += (ts[1].wrapping_sub(ts[0])) as f64 * ts_period * 1e-6;
                    stat_gpu_n += 1;
                }
            }

            // This slot's order: the newest sort
            let (mut drawn, mut skip) = (0usize, 0usize);
            if let Some((gen, order)) = sorter.latest() {
                if order_gen[frame] != gen {
                    order_bufs[frame].write(&order);
                    order_gen[frame] = gen;
                }
                drawn = order.len().min(a.limit);
                skip = order.len() - drawn; // far first: the nearest are last
            }

            // Cut walls (tabletop): what stands between you and the truck, above its knees, fades
            let mut cut = [0.0f32; 4];
            let cut_on = prefs.cutaway && !prefs.driver_view;
            if cut_on {
                let c = smooth_pose.map(|p| Vec2::new(p.x, p.y)).unwrap_or(Vec2::ZERO);
                let n = (head_map.truncate() - c).normalize_or(Vec2::X);
                let at = c + n * 0.3;
                cut = [n.x, n.y, -n.dot(at), smooth_pose.map(|p| p.z).unwrap_or(0.0) + 0.15];
            }
            let mut u = FrameUniform { view: [[0.0; 16]; 2], proj: [[0.0; 16]; 2], vp: [ext2d.width as f32, ext2d.height as f32, prefs.opacity, 0.05], misc: [if srgb { 1.0 } else { 0.0 }, if cut_on { 1.0 } else { 0.0 }, 0.0, 0.0], cut };
            for e in 0..2 {
                u.view[e] = (pose_mat(xr_views[e].pose).inverse() * nav).to_cols_array();
                u.proj[e] = projection(xr_views[e].fov, 0.05, 100.0).to_cols_array();
            }
            uni_bufs[frame].write(std::slice::from_ref(&u));

            // Where the eyes look: the density map's offset, per eye, in its granularity
            let mut offsets = [vk::Offset2D::default(); 2];
            if use_offset {
                let mut st = xr::sys::FoveationEyeTrackedStateMETA { ty: xr::sys::FoveationEyeTrackedStateMETA::TYPE, next: std::ptr::null_mut(), foveation_center: [xr::sys::Vector2f { x: 0.0, y: 0.0 }; 2], flags: xr::sys::FoveationEyeTrackedStateFlagsMETA::EMPTY };
                let f = instance.exts().meta_foveation_eye_tracked.unwrap();
                if (f.get_foveation_eye_tracked_state)(session.as_raw(), &mut st) == xr::sys::Result::SUCCESS && st.flags.contains(xr::sys::FoveationEyeTrackedStateFlagsMETA::VALID) {
                    fov_valid += 1;
                    let (gw, gh) = (offset_granularity.width.max(1) as f32, offset_granularity.height.max(1) as f32);
                    for e in 0..2 {
                        let c = st.foveation_center[e];
                        let ox = c.x * ext2d.width as f32 * 0.5;
                        let oy = c.y * ext2d.height as f32 * 0.5;
                        offsets[e] = vk::Offset2D { x: ((ox / gw).round() * gw) as i32, y: ((oy / gh).round() * gh) as i32 };
                    }
                }
            }

            // The scene: the brain's voxels (when the map changed), then the truck at its pose
            let (mut truck_model, mut pic_new, mut link_line) = (None, None, String::new());
            if let Some(l) = &link {
                let s = l.state.lock().unwrap();
                raw_pose = s.pose.filter(|(t, _)| t.elapsed().as_secs_f32() < 3.0).map(|(_, p)| p);
                // Camera colours: each new picture colours the points it sees (at most ~2 rebuilds a second)
                if prefs.colour_camera {
                    if let (Some((seq, w, h, px)), Some(p)) = (&s.frame, raw_pose) {
                        if *seq != pic_seq_shown && colour_from_picture(&s.voxels, px, *w, *h, camera_mat(p, &cam), &cam, &mut voxel_cols) > 0 && colour_built_at.elapsed().as_secs_f32() > 0.5 {
                            colour_gen += 1;
                            colour_built_at = Instant::now();
                        }
                    }
                    if voxel_cols.len() > 600_000 {
                        voxel_cols.clear();
                    }
                }
                let want_gen = if prefs.colour_camera { colour_gen } else { u64::MAX - 1 };
                if scene_seq[frame] != s.map_seq || scene_floor[frame] != prefs.floor_on || scene_colour_gen[frame] != want_gen {
                    let mut v: Vec<[u32; 4]> = Vec::with_capacity(s.voxels.len().min(MAX_POINTS));
                    let step = s.voxels.len().div_ceil(MAX_POINTS).max(1);
                    for (p, ground) in s.voxels.iter().step_by(step).filter(|(_, g)| prefs.floor_on || !*g) {
                        let h = (p[2] / 1.5).clamp(0.0, 1.0);
                        let seen = if prefs.colour_camera { voxel_cols.get(&[(p[0] * 1000.0) as i16, (p[1] * 1000.0) as i16, (p[2] * 1000.0) as i16]) } else { None };
                        let c = match seen {
                            Some(c) => u32::from_le_bytes([c[0], c[1], c[2], 255]),
                            None if *ground => rgba(0.25, 0.3, 0.35),
                            None => rgba(0.3 + 0.6 * h, 0.75 - 0.3 * h, 1.0 - 0.7 * h),
                        };
                        v.push([p[0].to_bits(), p[1].to_bits(), p[2].to_bits(), c]);
                    }
                    let nv = v.len() as u32;
                    scene_bufs[frame].write(&v);
                    scene_counts[frame] = (nv, 0);
                    scene_seq[frame] = s.map_seq;
                    scene_floor[frame] = prefs.floor_on;
                    scene_colour_gen[frame] = want_gen;
                }
                if s.collision && !collision_was {
                    collision_at = Some(Instant::now());
                    toasts.push(("Bump!".to_string(), Instant::now()));
                }
                collision_was = s.collision;
                if s.states != states_seen {
                    states_seen = s.states;
                    if let Some((t, p)) = s.pose {
                        let d = *l.drive.lock().unwrap();
                        let cmd = (d.enabled && d.held && d.steering != 0.0).then_some(d.steering);
                        wheels.update(p.x, p.y, p.theta, t.duration_since(t_start).as_secs_f64(), cmd);
                    }
                }
                if let Some((t, p)) = s.pose.filter(|(t, _)| t.elapsed().as_secs_f32() < 3.0) {
                    // Smoothed toward the newest pose (it arrives ~10 Hz)
                    let _ = t;
                    let k = (dt * 12.0).min(1.0);
                    let sp = smooth_pose.get_or_insert(p);
                    let wrap = |a: f32| (a + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI;
                    if (sp.x - p.x).abs() + (sp.y - p.y).abs() > 1.0 {
                        *sp = p;
                    }
                    sp.x += (p.x - sp.x) * k;
                    sp.y += (p.y - sp.y) * k;
                    sp.z += (p.z - sp.z) * k;
                    sp.theta += wrap(p.theta - sp.theta) * k;
                    sp.pitch += (p.pitch - sp.pitch) * k;
                    sp.roll += (p.roll - sp.roll) * k;
                    truck_model = Some(truck_mat(*sp));
                }
                if let Some(c) = s.cam {
                    cam = c;
                }
                if let Some((seq, w, h, px)) = &s.frame {
                    if *seq != pic_seq_shown {
                        pic_new = Some((*seq, *w, *h, px.clone()));
                    }
                }
                let d = *l.drive.lock().unwrap();
                link_line = format!(
                    " | relay {} rtt {} pose {} map {} pts frames {}{}",
                    if s.connected { "up" } else { "down" },
                    s.rtt_ms.map(|r| format!("{r:.0} ms")).unwrap_or("-".into()),
                    match s.pose.filter(|(t, _)| t.elapsed().as_secs_f32() < 3.0) {
                        Some((_, p)) => format!("{} ({:.2}, {:.2}) {:.0}°", if s.sim { "sim" } else { "live" }, p.x, p.y, p.theta.to_degrees()),
                        None => "none".into(),
                    },
                    s.voxels.len(),
                    s.frames,
                    if d.enabled {
                        let q = l.controls_queued.load(Ordering::Relaxed);
                        format!(" | drive {}{} trigger max {:.2}{} stick max {:.2} frames sent {}", if d.held { "held" } else { "off" }, if d.estop { " E-STOP" } else { "" }, trig_max, if trig_inactive > 0 { " (inactive)" } else { "" }, stick_max, q - controls_seen)
                    } else { String::new() }
                );
            }
            // A new camera picture
            if let Some((seq, w, h, px)) = pic_new {
                pic_tex.set(&vk_instance, pd, &dev, frame, frame_no, w, h, &px)?;
                pic_seq_shown = seq;
            }

            // ---- What the panels show -------------------------------------------------------------
            let d = link.as_ref().map(|l| *l.drive.lock().unwrap()).unwrap_or_default();
            let (mut strip, mut menu) = (ui::StripModel::default(), ui::MenuModel::default());
            menu.tab = prefs.tab;
            menu.drive_on = drive_on;
            menu.crawl = !prefs.fast;
            menu.clear_confirm = clear_confirm.is_some();
            menu.driver_view = prefs.driver_view;
            menu.scale_idx = if prefs.driver_view { prefs.driver_scale } else { prefs.table_scale };
            menu.scale_labels = if prefs.driver_view { DRIVER_LABELS.iter().map(|s| s.to_string()).collect() } else { TABLE_LABELS.iter().map(|s| s.to_string()).collect() };
            menu.splat_on = prefs.splat_on;
            menu.opacity = prefs.opacity;
            menu.points_on = prefs.points_on;
            menu.picture_on = prefs.picture_on;
            menu.foveation = if use_fdm { Some(prefs.foveation) } else { None };
            menu.cutaway = prefs.cutaway;
            menu.floor_on = prefs.floor_on;
            menu.trail_on = prefs.trail_on;
            menu.path_on = prefs.path_on;
            menu.point_size = prefs.point_size;
            menu.cam_dist = prefs.cam_dist;
            menu.cam_opacity = prefs.cam_opacity;
            menu.driver_style = prefs.driver_style;
            menu.lift = prefs.driver_lift;
            menu.colour_camera = prefs.colour_camera;
            menu.zones_on = prefs.zones_on;
            menu.smoothing = prefs.smoothing;
            menu.assist = prefs.assist;
            menu.assist_offered = link.as_ref().is_some_and(|l| l.state.lock().unwrap().can_drive.is_some_and(|t| t.elapsed().as_secs_f32() < 0.6));
            strip.view = if prefs.driver_view { format!("Driver view {}", DRIVER_LABELS[prefs.driver_scale]) } else { format!("Tabletop {}", TABLE_LABELS[prefs.table_scale]) };
            strip.estop = d.estop;
            let mut status = Vec::new();
            match &link {
                None => {
                    strip.link = "Offline · not signed in".into();
                    strip.link_level = 2;
                    strip.activity = String::new();
                }
                Some(l) => {
                    let mut s = l.state.lock().unwrap();
                    for e in s.events.drain(..) {
                        toasts.push((e, now));
                    }
                    menu.relay = true;
                    menu.exploring = s.exploring;
                    menu.following = s.following;
                    menu.autonomy = s.autonomy;
                    let (ro_state, ro_acked) = s.rollover.clone().unwrap_or(("OK".into(), false));
                    menu.rollover = match ro_state.as_str() { "OK" => "Upright".to_string(), "FALLEN" => "Fallen: set it upright".to_string(), other => other.to_lowercase() };
                    menu.recover = (!matches!(ro_state.as_str(), "OK" | "FALLEN") && !ro_acked).then(|| "Continue after the fall".to_string());
                    let live = s.pose.is_some_and(|(t, _)| t.elapsed().as_secs_f32() < 3.0);
                    let who = if s.sim { "Simulator" } else { "Truck" };
                    (strip.link, strip.link_level) = if !s.connected {
                        ("Relay down · retrying".into(), 2)
                    } else if !live {
                        ("Connected · no truck".into(), 1)
                    } else {
                        (match s.rtt_ms { Some(r) => format!("{who} · {r:.0} ms"), None => who.to_string() }, if s.map_lost { 1 } else { 0 })
                    };
                    strip.activity = if d.estop {
                        String::new()
                    } else if d.held && (d.steering != 0.0 || d.throttle != 0.0) {
                        if prefs.assist && s.can_drive.is_some_and(|t| t.elapsed().as_secs_f32() < 0.6) { "Driving · assisted".into() } else { "Driving".into() }
                    } else if s.following {
                        if s.follow_label.is_empty() { "Following".into() } else { format!("Following: {}", s.follow_label) }
                    } else if s.exploring {
                        "Exploring".into()
                    } else if s.autonomy {
                        "Driving to the goal".into()
                    } else if s.map_lost {
                        "Tracking lost".into()
                    } else if drive_on {
                        "Ready to drive".into()
                    } else {
                        "Idle".into()
                    };
                    status.push(("Relay".to_string(), if s.connected { match s.rtt_ms { Some(r) => format!("connected · {r:.0} ms to the phone"), None => "connected".into() } } else { "down, retrying".into() }));
                    status.push(("Truck".to_string(), match s.pose.filter(|(t, _)| t.elapsed().as_secs_f32() < 3.0) {
                        Some((_, p)) => format!("{} · {:.2}, {:.2} m · {:.0}°", who.to_lowercase(), p.x, p.y, p.theta.to_degrees()),
                        None => "no pose".into(),
                    }));
                    status.push(("Doing".to_string(), if strip.activity.is_empty() { "E-STOP".into() } else { strip.activity.clone() }));
                    status.push(("Last result".to_string(), if s.nav_result.is_empty() { "—".into() } else { relay::nav_text(&s.nav_result).to_string() }));
                    status.push(("Upright".to_string(), menu.rollover.clone()));
                    status.push(("Map".to_string(), format!("{} points", s.voxels.len())));
                    status.push(("Camera".to_string(), format!("{cam_fps:.0} pictures/s")));
                }
            }
            status.push(("Rendering".to_string(), format!("{last_fps:.0} fps · GPU {last_gpu:.1} ms")));
            status.push(("Foveation".to_string(), if !use_fdm || prefs.foveation == 0 { "off".to_string() } else { format!("{} · {}", ["off", "low", "medium", "high"][prefs.foveation.min(3) as usize], if use_offset { "eye-tracked" } else { "fixed" }) }));
            menu.status = status;
            toasts.retain(|(_, t)| t.elapsed().as_secs_f32() < 3.0);
            strip.toast = toasts.last().map(|(m, _)| m.clone());
            if strip_drawn.as_ref() != Some(&strip) {
                let pm = ui::draw_strip(&mut fonts, &strip);
                strip_tex.set(&vk_instance, pd, &dev, frame, frame_no, pm.width(), pm.height(), pm.data())?;
                strip_drawn = Some(strip);
            }
            if menu_open {
                let hov = menu_hover.map(|(x, y)| (x as i32, y as i32));
                let key = (menu.clone(), hov, trig_down);
                if menu_drawn.as_ref() != Some(&key) {
                    let (pm, hits) = ui::draw_menu(&mut fonts, &menu, menu_hover, trig_down);
                    menu_tex.set(&vk_instance, pd, &dev, frame, frame_no, pm.width(), pm.height(), pm.data())?;
                    menu_hits = hits;
                    menu_drawn = Some(key);
                }
            }
            for t in [&mut pic_tex, &mut menu_tex, &mut strip_tex] {
                t.bind(&dev, sampler, frame, frame_no);
            }
            // A texture set again in another slot before this one drew: keep the newest everywhere
            // (each slot uploads its own copy when it changes)

            // The laser, its cursor and the goal (map frame), after the map and the truck
            let mut dyn_v: Vec<[u32; 4]> = Vec::new();
            let nav_inv = nav.inverse();
            if let Some(am) = raim_m {
                let col = if menu_hover.is_some() { rgba(0.58, 0.77, 0.99) } else if floor_hit.is_some() { rgba(0.98, 0.8, 0.08) } else { rgba(0.6, 0.65, 0.7) };
                if arc_pts.len() > 1 {
                    for seg in arc_pts.windows(2) {
                        let (a0, a1) = (seg[0], seg[1]);
                        let len = (a1 - a0).length();
                        if len < 1e-5 {
                            continue;
                        }
                        let rot = Quat::from_rotation_arc(Vec3::NEG_Z, (a1 - a0) / len);
                        box_m(nav_inv * Mat4::from_rotation_translation(rot, (a0 + a1) * 0.5) * Mat4::from_scale(Vec3::new(0.0022, 0.0022, len * 0.5)), col, &mut dyn_v);
                    }
                } else {
                    let beam = am * Mat4::from_translation(Vec3::new(0.0, 0.0, -beam_len * 0.5)) * Mat4::from_scale(Vec3::new(0.0018, 0.0018, beam_len * 0.5));
                    box_m(nav_inv * beam, col, &mut dyn_v);
                }
                if let Some(h) = floor_hit {
                    let hs = nav.transform_point3(h);
                    box_m(nav_inv * Mat4::from_translation(hs) * Mat4::from_scale(Vec3::new(0.025, 0.004, 0.025)), rgba(0.98, 0.8, 0.08), &mut dyn_v);
                }
            }
            let k = 1.0 / view_scale.max(1e-3); // map metres per metre you see
            let gz = smooth_pose.map(|p| p.z).unwrap_or(0.0);
            let mut brain_goal = None;
            if let Some(l) = &link {
                let s = l.state.lock().unwrap();
                if prefs.trail_on && s.trail.len() > 1 {
                    let step = s.trail.len().div_ceil(400).max(1);
                    let mut pts: Vec<Vec3> = s.trail.iter().step_by(step).map(|p| Vec3::new(p[0], p[1], p[2] + 0.002)).collect();
                    if let Some(p) = smooth_pose {
                        pts.push(Vec3::new(p.x, p.y, p.z + 0.002));
                    }
                    ribbon(&pts, (0.004 * k).max(0.008), rgba(0.65, 0.55, 0.98), &mut dyn_v);
                }
                if prefs.path_on && s.autonomy && s.planned.len() > 1 {
                    let pts: Vec<Vec3> = s.planned.iter().map(|(x, y)| Vec3::new(*x, *y, gz + 0.004)).collect();
                    ribbon(&pts, (0.006 * k).max(0.012), rgba(0.98, 0.8, 0.08), &mut dyn_v);
                }
                brain_goal = s.goal.filter(|_| s.autonomy).map(|(x, y)| Vec3::new(x, y, gz));
                if let (true, Some(tm), Some(rp)) = (prefs.zones_on, truck_model, raw_pose) {
                    // Perimeter ToF: a beam out to each reading, coloured as the clearance warns
                    if let Some(tof) = s.tof {
                        for (i, pos, yaw) in TOF_SENSORS {
                            if let Some(dm) = tof[i] {
                                let len = dm.min(1.2);
                                let col = model::proximity(Some(dm)).map(|(_, c)| rgba(c[0], c[1], c[2])).unwrap_or(rgba(0.18, 0.83, 0.75));
                                let th = (0.0012 * k).max(0.0012);
                                box_m(tm * Mat4::from_translation(Vec3::from(pos)) * Mat4::from_rotation_z(yaw) * Mat4::from_translation(Vec3::new(len * 0.5, 0.0, 0.0)) * Mat4::from_scale(Vec3::new(len * 0.5, th, th)), col, &mut dyn_v);
                            }
                        }
                    }
                    // The 8x8 depth zones where they hit: orange for an obstacle, faint teal for the rest
                    let zone = |q: Vec3, size: f32, obst: bool, out: &mut Vec<[u32; 4]>| {
                        let col = if obst { rgba(0.98, 0.57, 0.24) } else { rgba(0.18, 0.6, 0.56) };
                        box_m(Mat4::from_translation(q) * Mat4::from_scale(Vec3::splat(size)), col, out);
                    };
                    if let Some((dist, stat, fov, at)) = s.tof8.as_ref().filter(|t| t.3.elapsed().as_secs_f32() < 0.6) {
                        let _ = at;
                        let mut cal = s.tof8_cal;
                        if let Some(f) = fov {
                            cal[4] = *f;
                        }
                        let tmr = truck_mat(rp);
                        for i in 0..64 {
                            let dm = dist[i] / 1000.0;
                            if stat[i] != 5 || !(0.06..=2.5).contains(&dm) {
                                continue;
                            }
                            let b = tof8_point(i / 8, i % 8, dm, cal);
                            let obst = b.z + b.x * rp.pitch.sin() > 0.042 && dm < 1.65 && b.x > 0.14;
                            zone(tmr.transform_point3(b), (dm * (cal[4].to_radians() / 16.0).tan() * 0.35).max(0.003), obst, &mut dyn_v);
                        }
                    } else if !s.sim_zones.is_empty() {
                        // the simulator's zones are already in its picture: back out along the camera's rays
                        let r = camera_mat(rp, &cam);
                        let (fwd, left, up, c) = (r.x_axis.truncate(), r.y_axis.truncate(), r.z_axis.truncate(), r.w_axis.truncate());
                        for (u_, v_, dm, obst) in &s.sim_zones {
                            let xn = (u_ * cam.w - cam.cx) / cam.fx;
                            let yn = (v_ * cam.h - cam.cy) / cam.fy;
                            let q = c + (fwd - left * xn - up * yn).normalize() * *dm;
                            zone(q, (dm * 0.0327 * 0.35).max(0.003), *obst, &mut dyn_v);
                        }
                    }
                }
                // Proximity: a glow on each side that is close to something (truck-shape.js proximityWarning)
                if let (Some(pr), Some(tm)) = (s.prox, truck_model) {
                    let (hl, hw) = (model::BODY_L / 2.0, model::BODY_W / 2.0);
                    let slabs = [
                        (Vec3::new(hl + 0.006, 0.0, 0.03), Vec3::new(0.002, hw, 0.025)),
                        (Vec3::new(0.0, hw + 0.006, 0.03), Vec3::new(hl, 0.002, 0.025)),
                        (Vec3::new(0.0, -hw - 0.006, 0.03), Vec3::new(hl, 0.002, 0.025)),
                        (Vec3::new(-hl - 0.006, 0.0, 0.03), Vec3::new(0.002, hw, 0.025)),
                    ];
                    for (i, (c, h)) in slabs.iter().enumerate() {
                        if let Some((_, col)) = model::proximity(pr[i]) {
                            box_m(tm * Mat4::from_translation(*c) * Mat4::from_scale(*h), rgba(col[0], col[1], col[2]), &mut dyn_v);
                        }
                    }
                }
            }
            if let Some(g) = brain_goal.or(goal) {
                box_m(Mat4::from_translation(g + Vec3::new(0.0, 0.0, 0.045 * k)) * Mat4::from_scale(Vec3::new(0.015 * k, 0.015 * k, 0.045 * k)), rgba(0.98, 0.8, 0.08), &mut dyn_v);
            }
            // A beacon over the truck, to find it on the table
            if let (Some(p), false) = (smooth_pose, prefs.driver_view || view_scale > 0.5) {
                box_m(Mat4::from_translation(Vec3::new(p.x, p.y, p.z + 0.1 + 0.08 * k)) * Mat4::from_scale(Vec3::new(0.002 * k, 0.002 * k, 0.08 * k)), rgba(0.22, 0.74, 0.97), &mut dyn_v);
            }
            // The camera picture's sphere for this frame
            let mut sphere_ok = false;
            if let (Some(p), true) = (smooth_pose, prefs.picture_on && pic_tex.ready(frame)) {
                let r = camera_mat(p, &cam);
                let (fwd, left, up, c) = (r.x_axis.truncate(), r.y_axis.truncate(), r.z_axis.truncate(), r.w_axis.truncate());
                let dist = ui::CAM_DISTS[prefs.cam_dist.min(ui::CAM_DISTS.len() - 1)];
                let (iw, ih) = pic_tex.pic.as_ref().map(|p| (p.w as f32, p.h as f32)).unwrap_or((cam.w, cam.h));
                let (sx, sy) = (iw / cam.w, ih / cam.h); // the calibration's size → the picture's
                let mut vv: Vec<[f32; 5]> = Vec::with_capacity(((GX + 1) * (GY + 1)) as usize);
                for j in 0..=GY {
                    for i in 0..=GX {
                        let (u_, v_) = (i as f32 / GX as f32, j as f32 / GY as f32);
                        let xn = (u_ * iw - cam.cx * sx) / (cam.fx * sx);
                        let yn = (v_ * ih - cam.cy * sy) / (cam.fy * sy);
                        let d = (fwd - left * xn - up * yn).normalize();
                        let q = c + d * dist;
                        vv.push([q.x, q.y, q.z, u_, v_]);
                    }
                }
                sphere_bufs[frame].write(&vv);
                sphere_ok = true;
            }
            let (nv0, nt0) = scene_counts[frame];
            dyn_v.truncate(DYN_MAX);
            scene_bufs[frame].write_at((nv0 + nt0) as usize * 16, &dyn_v);

            let cmd = cmds[frame];
            dev.begin_command_buffer(cmd, &vk::CommandBufferBeginInfo::default().flags(vk::CommandBufferUsageFlags::ONE_TIME_SUBMIT))?;
            dev.cmd_reset_query_pool(cmd, qpool, (frame * 2) as u32, 2);
            dev.cmd_write_timestamp(cmd, vk::PipelineStageFlags::TOP_OF_PIPE, qpool, (frame * 2) as u32);
            for t in [&mut pic_tex, &mut menu_tex, &mut strip_tex] {
                t.record(&dev, cmd, frame);
            }
            let clear = [
                vk::ClearValue { color: vk::ClearColorValue { float32: [0.02, 0.03, 0.06, 1.0] } },
                vk::ClearValue { depth_stencil: vk::ClearDepthStencilValue { depth: 1.0, stencil: 0 } },
                vk::ClearValue::default(),
            ];
            let area = vk::Rect2D { offset: vk::Offset2D::default(), extent: ext2d };
            dev.cmd_begin_render_pass(cmd, &vk::RenderPassBeginInfo::default().render_pass(render_pass).framebuffer(targets[image].fb).render_area(area).clear_values(&clear[..if use_fdm { 3 } else { 2 }]), vk::SubpassContents::INLINE);
            dev.cmd_set_viewport(cmd, 0, &[vk::Viewport { x: 0.0, y: 0.0, width: ext2d.width as f32, height: ext2d.height as f32, min_depth: 0.0, max_depth: 1.0 }]);
            dev.cmd_set_scissor(cmd, 0, &[area]);
            let push = |m: Mat4, params: [f32; 4]| Push { model: m.to_cols_array(), params };
            let push_bytes = |p: &Push| std::slice::from_raw_parts(p as *const Push as *const u8, std::mem::size_of::<Push>());
            let stages = vk::ShaderStageFlags::VERTEX | vk::ShaderStageFlags::FRAGMENT;
            let (nv, nt) = scene_counts[frame];
            dev.cmd_bind_descriptor_sets(cmd, vk::PipelineBindPoint::GRAPHICS, scene_layout, 0, &[sets[frame]], &[]);
            dev.cmd_bind_vertex_buffers(cmd, 0, &[scene_bufs[frame].buf], &[0]);
            if !dyn_v.is_empty() {
                dev.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::GRAPHICS, tris_pipe);
                dev.cmd_push_constants(cmd, scene_layout, stages, 0, push_bytes(&push(Mat4::IDENTITY, [0.0; 4])));
                dev.cmd_draw(cmd, dyn_v.len() as u32, 1, nv + nt, 0);
            }
            if link.is_some() && (nv > 0 || truck_model.is_some()) {
                if nv > 0 && prefs.points_on {
                    dev.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::GRAPHICS, points_pipe);
                    dev.cmd_push_constants(cmd, scene_layout, stages, 0, push_bytes(&push(Mat4::IDENTITY, [if large_points { POINT_SIZES[prefs.point_size.min(2) as usize] } else { 0.0 }, 1.0, 0.0, 0.0])));
                    dev.cmd_draw(cmd, nv, 1, 0, 0);
                }
                let _ = nt;
            }
            if let Some(tm) = truck_model {
                // The solid truck (not in driver view: you sit in it), its wheels steering and rolling, the trailer
                dev.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::GRAPHICS, solid_pipe);
                dev.cmd_bind_vertex_buffers(cmd, 0, &[solid_vb.buf], &[0]);
                dev.cmd_bind_index_buffer(cmd, solid_ib.buf, 0, vk::IndexType::UINT32);
                let eye = head_map.to_array();
                let bump = collision_at.map(|t| (1.0 - t.elapsed().as_secs_f32() / 0.8).max(0.0)).unwrap_or(0.0);
                let draw = |m: Mat4, part: (u32, u32, i32)| {
                    if part.1 > 0 {
                        dev.cmd_push_constants(cmd, scene_layout, stages, 0, push_bytes(&push(m, [eye[0], eye[1], eye[2], bump])));
                        dev.cmd_draw_indexed(cmd, part.1, 1, part.0, part.2, 0);
                    }
                };
                if !prefs.driver_view {
                    draw(tm, parts[0]);
                    let (fl, fr) = model::front_wheel_angles(wheels.steer);
                    for (x, y, front) in model::WHEELS {
                        let steer = if front { if y > 0.0 { fl } else { fr } } else { 0.0 };
                        draw(tm * Mat4::from_translation(Vec3::new(x, y, model::TYRE_R)) * Mat4::from_rotation_z(steer) * Mat4::from_rotation_y(wheels.spin), parts[1]);
                    }
                }
                let phi = link.as_ref().and_then(|l| l.state.lock().unwrap().trailer);
                if let (Some(phi), Some(sp), true) = (phi, smooth_pose, parts[2].1 > 0) {
                    let (ct, st) = (sp.theta.cos(), sp.theta.sin());
                    let trm = Mat4::from_translation(Vec3::new(sp.x + model::HITCH_X * ct, sp.y + model::HITCH_X * st, sp.z)) * Mat4::from_rotation_z(sp.theta - phi);
                    draw(trm, parts[2]);
                    if let Some([wx, wy, wr]) = trailer_wheel_at {
                        for sd in [-1.0, 1.0] {
                            draw(trm * Mat4::from_translation(Vec3::new(wx, sd * wy, wr)) * Mat4::from_rotation_y(wheels.spin * model::TYRE_R / wr), parts[3]);
                        }
                    }
                }
            }
            if drawn > 0 && prefs.splat_on {
                dev.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::GRAPHICS, pipeline);
                dev.cmd_bind_descriptor_sets(cmd, vk::PipelineBindPoint::GRAPHICS, playout, 0, &[sets[frame]], &[]);
                dev.cmd_bind_index_buffer(cmd, index_buf.buf, 0, vk::IndexType::UINT32);
                dev.cmd_draw_indexed(cmd, (drawn * 6) as u32, 1, (skip * 6) as u32, 0, 0);
            }
            if sphere_ok {
                // The camera picture on its sphere: over the splat, behind what the truck and the map put before it
                dev.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::GRAPHICS, sphere_pipe);
                dev.cmd_bind_descriptor_sets(cmd, vk::PipelineBindPoint::GRAPHICS, pic_layout, 0, &[sets[frame], pic_tex.sets[frame]], &[]);
                dev.cmd_bind_vertex_buffers(cmd, 0, &[sphere_bufs[frame].buf], &[0]);
                dev.cmd_bind_index_buffer(cmd, sphere_ib.buf, 0, vk::IndexType::UINT32);
                dev.cmd_push_constants(cmd, pic_layout, stages, 0, push_bytes(&push(Mat4::IDENTITY, [0.0, prefs.cam_opacity, 0.0, 0.0])));
                dev.cmd_draw_indexed(cmd, GX * GY * 6, 1, 0, 0, 0);
            }
            // The panels, over everything: the status strip low in the view (it follows your gaze
            // lazily), the wrist menu
            let hy = yaw_of(head_fwd);
            let sy = strip_yaw.get_or_insert(hy);
            let off = wrap(hy - *sy);
            if off.abs() > 0.3 {
                *sy += off.signum() * (off.abs() - 0.3).min(dt * 3.0);
            }
            let strip_stage = Mat4::from_translation(head_p) * Mat4::from_rotation_y(*sy) * Mat4::from_translation(Vec3::new(0.0, -0.42, -1.1)) * Mat4::from_rotation_x(-0.36)
                * Mat4::from_scale(Vec3::new(0.34, 0.34 * ui::STRIP_H as f32 / ui::STRIP_W as f32, 1.0));
            let mut panels = vec![(strip_stage, &strip_tex)];
            if let Some(pm) = menu_stage {
                panels.push((pm, &menu_tex));
            }
            for (pm, t) in panels {
                if t.ready(frame) {
                    dev.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::GRAPHICS, ui_pipe);
                    dev.cmd_bind_descriptor_sets(cmd, vk::PipelineBindPoint::GRAPHICS, pic_layout, 0, &[sets[frame], t.sets[frame]], &[]);
                    dev.cmd_push_constants(cmd, pic_layout, stages, 0, push_bytes(&push(nav_inv * pm, [0.0, 1.0, 0.0, 0.0])));
                    dev.cmd_draw(cmd, 6, 1, 0, 0);
                }
            }
            if use_offset {
                let mut off = vk::SubpassFragmentDensityMapOffsetEndInfoQCOM::default().fragment_density_offsets(&offsets);
                dev.cmd_end_render_pass2(cmd, &vk::SubpassEndInfo::default().push_next(&mut off));
            } else {
                dev.cmd_end_render_pass(cmd);
            }
            let shoot = a.screenshot.is_some() && frame_no == 300 && shot_buf.is_none();
            if shoot {
                let img = vk::Image::from_raw(imgs[image].image);
                let range = vk::ImageSubresourceRange { aspect_mask: vk::ImageAspectFlags::COLOR, base_mip_level: 0, level_count: 1, base_array_layer: 0, layer_count: 1 };
                let b = make_buf(&vk_instance, pd, &dev, (ext2d.width * ext2d.height * 4) as u64, vk::BufferUsageFlags::TRANSFER_DST)?;
                let bar = |o, n, sa, da| vk::ImageMemoryBarrier::default().image(img).subresource_range(range).old_layout(o).new_layout(n).src_access_mask(sa).dst_access_mask(da);
                dev.cmd_pipeline_barrier(cmd, vk::PipelineStageFlags::COLOR_ATTACHMENT_OUTPUT, vk::PipelineStageFlags::TRANSFER, vk::DependencyFlags::empty(), &[], &[],
                    &[bar(vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL, vk::ImageLayout::TRANSFER_SRC_OPTIMAL, vk::AccessFlags::COLOR_ATTACHMENT_WRITE, vk::AccessFlags::TRANSFER_READ)]);
                let region = vk::BufferImageCopy {
                    image_subresource: vk::ImageSubresourceLayers { aspect_mask: vk::ImageAspectFlags::COLOR, mip_level: 0, base_array_layer: 0, layer_count: 1 },
                    image_extent: vk::Extent3D { width: ext2d.width, height: ext2d.height, depth: 1 },
                    ..Default::default()
                };
                dev.cmd_copy_image_to_buffer(cmd, img, vk::ImageLayout::TRANSFER_SRC_OPTIMAL, b.buf, &[region]);
                dev.cmd_pipeline_barrier(cmd, vk::PipelineStageFlags::TRANSFER, vk::PipelineStageFlags::COLOR_ATTACHMENT_OUTPUT, vk::DependencyFlags::empty(), &[], &[],
                    &[bar(vk::ImageLayout::TRANSFER_SRC_OPTIMAL, vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL, vk::AccessFlags::TRANSFER_READ, vk::AccessFlags::COLOR_ATTACHMENT_WRITE)]);
                shot_buf = Some((b, frame));
            }
            dev.cmd_write_timestamp(cmd, vk::PipelineStageFlags::BOTTOM_OF_PIPE, qpool, (frame * 2 + 1) as u32);
            dev.end_command_buffer(cmd)?;

            swapchain.wait_image(xr::Duration::INFINITE)?;
            dev.queue_submit(queue, &[vk::SubmitInfo::default().command_buffers(&[cmd])], fences[frame])?;
            queried[frame] = true;
            swapchain.release_image()?;

            let rect = xr::Rect2Di { offset: xr::Offset2Di { x: 0, y: 0 }, extent: xr::Extent2Di { width: ext2d.width as i32, height: ext2d.height as i32 } };
            let pv = |e: usize| {
                xr::CompositionLayerProjectionView::new()
                    .pose(xr_views[e].pose)
                    .fov(xr_views[e].fov)
                    .sub_image(xr::SwapchainSubImage::new().swapchain(&swapchain).image_array_index(e as u32).image_rect(rect))
            };
            let pviews = [pv(0), pv(1)];
            frame_stream.end(fs_.predicted_display_time, blend, &[&xr::CompositionLayerProjection::new().space(&space).views(&pviews)])?;

            stat_frames += 1;
            stat_cpu += cpu0.elapsed().as_secs_f64() * 1e3;
            if stat_t.elapsed().as_secs_f32() >= 2.0 {
                let s = stat_t.elapsed().as_secs_f64();
                println!(
                    "fps {:.1} (display {:.0} Hz) late {} | cpu {:.2} ms | gpu {:.2} ms | {} drawn | gaze {}/{}{}",
                    stat_frames as f64 / s,
                    1e9 / fs_.predicted_display_period.as_nanos() as f64,
                    stat_late,
                    stat_cpu / stat_frames as f64,
                    if stat_gpu_n > 0 { stat_gpu / stat_gpu_n as f64 } else { 0.0 },
                    drawn,
                    fov_valid,
                    stat_frames,
                    link_line
                );
                last_fps = stat_frames as f64 / s;
                last_gpu = if stat_gpu_n > 0 { stat_gpu / stat_gpu_n as f64 } else { 0.0 };
                if let Some(l) = &link {
                    let f = l.state.lock().unwrap().frames;
                    cam_fps = (f - cam_frames_seen.min(f)) as f64 / s;
                    cam_frames_seen = f;
                }
                (stat_t, stat_frames, stat_cpu, stat_gpu, stat_gpu_n, stat_late, fov_valid) = (Instant::now(), 0, 0.0, 0.0, 0, 0, 0);
                (trig_max, stick_max, trig_inactive) = (0.0, 0.0, 0);
                if let Some(l) = &link {
                    controls_seen = l.controls_queued.load(Ordering::Relaxed);
                }
            }
            if let Some((b, slot)) = &shot_buf {
                if !shot_done && frame_no > 300 + DEPTH as u64 {
                    dev.wait_for_fences(&[fences[*slot]], true, u64::MAX)?;
                    let px = std::slice::from_raw_parts(b.ptr, (ext2d.width * ext2d.height * 4) as usize).to_vec();
                    if let (Some(path), Some(pm)) = (&a.screenshot, tiny_skia::Pixmap::from_vec(px, tiny_skia::IntSize::from_wh(ext2d.width, ext2d.height).unwrap())) {
                        match pm.save_png(path) {
                            Ok(()) => println!("screenshot: {path}"),
                            Err(e) => println!("screenshot failed: {e}"),
                        }
                    }
                    shot_done = true;
                }
            }
            frame = (frame + 1) % DEPTH;
            frame_no += 1;
        }

        // ---- Clean up (OpenXR first: it may still use the images) ------------------------------
        dev.device_wait_idle()?;
        if xr::sys::Handle::into_raw(profile) != 0 {
            (instance.exts().fb_foveation.unwrap().destroy_foveation_profile)(profile);
        }
        if let Some(l) = &link {
            let mut d = l.drive.lock().unwrap();
            d.held = false;
            d.steering = 0.0;
            d.throttle = 0.0;
        }
        drop((lgrip_space, rgrip_space, raim_space, lgrip_act, rgrip_act, raim_act, lsqueeze, rsqueeze, go_btn, menu_btn, pointer_btn));
        drop((swapchain, frame_wait, frame_stream, space, view_space, actions, move_stick, turn_stick, deadman, reverse, estop_btn));
        for (img, mem, view) in &depths {
            dev.destroy_image_view(*view, None);
            dev.destroy_image(*img, None);
            dev.free_memory(*mem, None);
        }
        for t in [&mut pic_tex, &mut menu_tex, &mut strip_tex] {
            t.destroy(&dev);
        }
        for b in scene_bufs.iter().chain(shot_buf.as_ref().map(|(b, _)| b)) {
            b.destroy(&dev);
        }
        for b in sphere_bufs.iter().chain([&sphere_ib, &solid_vb, &solid_ib]) {
            b.destroy(&dev);
        }
        for p in [points_pipe, tris_pipe, solid_pipe, sphere_pipe, ui_pipe] {
            dev.destroy_pipeline(p, None);
        }
        dev.destroy_pipeline_layout(scene_layout, None);
        dev.destroy_pipeline_layout(pic_layout, None);
        dev.destroy_sampler(sampler, None);
        dev.destroy_descriptor_pool(tex_pool, None);
        dev.destroy_descriptor_set_layout(tex_dsl, None);
        drop(session);
        for t in &targets {
            dev.destroy_framebuffer(t.fb, None);
            dev.destroy_image_view(t.color, None);
            if let Some(f) = t.fdm {
                dev.destroy_image_view(f, None);
            }
        }
        for f in fences {
            dev.destroy_fence(f, None);
        }
        dev.destroy_query_pool(qpool, None);
        dev.destroy_command_pool(cmd_pool, None);
        dev.destroy_pipeline(pipeline, None);
        dev.destroy_pipeline_layout(playout, None);
        dev.destroy_descriptor_pool(dpool, None);
        dev.destroy_descriptor_set_layout(dsl, None);
        for b in order_bufs.iter().chain(uni_bufs.iter()).chain([&splats_buf, &index_buf]) {
            b.destroy(&dev);
        }
        dev.destroy_render_pass(render_pass, None);
        dev.destroy_device(None);
        vk_instance.destroy_instance(None);
    }
    println!("exited cleanly");
    Ok(())
}
