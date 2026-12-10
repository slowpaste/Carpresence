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
//! Left stick: move; right stick: turn (snap) and up/down; Y: the camera picture on / off (it hangs
//! 1.5 m out from the truck's camera, the size its lens sees there, as the web view projects it).
//! With --drive: hold the right trigger and drive with the left stick (crawl mode); B: E-STOP.

mod relay;
mod splat;

use anyhow::{anyhow, bail, Context, Result};
use ash::vk::{self, Handle};
use glam::{Mat4, Quat, Vec3};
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
}

fn args() -> Result<Args> {
    let mut a = Args { gsp: String::new(), json: String::new(), foveation: true, eye_tracked: true, z_max: 1.8, opacity: 1.0, hz: None, limit: usize::MAX, drive: false, splat_id: None, offline: false };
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
    misc: [f32; 4], // x: 1 when the swapchain is sRGB (colours converted to linear)
}

struct Target {
    fb: vk::Framebuffer,
    color: vk::ImageView,
    fdm: Option<vk::ImageView>,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct Push {
    model: [f32; 16],
    params: [f32; 4],
}

/// A unit box (-1..1) as triangles, one colour.
fn box_tris(c: [f32; 3], half: Vec3, centre: Vec3, col: u32, out: &mut Vec<[u32; 4]>) {
    let corners: Vec<Vec3> = (0..8).map(|i| centre + half * Vec3::new(if i & 1 == 1 { 1.0 } else { -1.0 }, if i & 2 == 2 { 1.0 } else { -1.0 }, if i & 4 == 4 { 1.0 } else { -1.0 })).collect();
    let _ = c;
    for f in [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]] {
        for i in [0, 1, 2, 0, 2, 3] {
            let v = corners[f[i]];
            out.push([v.x.to_bits(), v.y.to_bits(), v.z.to_bits(), col]);
        }
    }
}

fn rgba(r: f32, g: f32, b: f32) -> u32 {
    u32::from_le_bytes([(r * 255.0) as u8, (g * 255.0) as u8, (b * 255.0) as u8, 255])
}

fn main() -> Result<()> {
    let argv: Vec<String> = std::env::args().collect();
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
    println!("relay: {}; driving: {}", login.as_ref().map(|l| l.url.as_str()).unwrap_or("off (not signed in)"), if a.drive && link.is_some() { "on (hold the right trigger)" } else { "off" });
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
        let deadman = actions.create_action::<f32>("deadman", "Hold to drive", &[])?;
        let estop_btn = actions.create_action::<bool>("estop", "E-STOP", &[])?;
        let panel_btn = actions.create_action::<bool>("panel", "Camera picture on or off", &[])?;
        let path = |s: &str| instance.string_to_path(s).unwrap();
        let _ = instance.suggest_interaction_profile_bindings(
            path("/interaction_profiles/oculus/touch_controller"),
            &[
                xr::Binding::new(&move_stick, path("/user/hand/left/input/thumbstick")),
                xr::Binding::new(&turn_stick, path("/user/hand/right/input/thumbstick")),
                xr::Binding::new(&deadman, path("/user/hand/right/input/trigger/value")),
                xr::Binding::new(&estop_btn, path("/user/hand/right/input/b/click")),
                xr::Binding::new(&panel_btn, path("/user/hand/left/input/y/click")),
            ],
        );
        let _ = instance.suggest_interaction_profile_bindings(
            path("/interaction_profiles/valve/index_controller"),
            &[
                xr::Binding::new(&move_stick, path("/user/hand/left/input/thumbstick")),
                xr::Binding::new(&turn_stick, path("/user/hand/right/input/thumbstick")),
                xr::Binding::new(&deadman, path("/user/hand/right/input/trigger/value")),
                xr::Binding::new(&estop_btn, path("/user/hand/right/input/b/click")),
                xr::Binding::new(&panel_btn, path("/user/hand/left/input/b/click")),
            ],
        );
        session.attach_action_sets(&[&actions])?;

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

        // Foveation profile (level high; eye-tracked when offered), applied to the swapchain
        let mut profile = <xr::sys::FoveationProfileFB as xr::sys::Handle>::from_raw(0);
        if use_fdm {
            let et = xr::sys::FoveationEyeTrackedProfileCreateInfoMETA { ty: xr::sys::FoveationEyeTrackedProfileCreateInfoMETA::TYPE, next: std::ptr::null(), flags: xr::sys::FoveationEyeTrackedProfileCreateFlagsMETA::EMPTY };
            let level = xr::sys::FoveationLevelProfileCreateInfoFB {
                ty: xr::sys::FoveationLevelProfileCreateInfoFB::TYPE,
                next: if use_offset { &et as *const _ as *mut c_void } else { std::ptr::null_mut() },
                level: xr::sys::FoveationLevelFB::HIGH,
                vertical_offset: 0.0,
                dynamic: xr::sys::FoveationDynamicFB::DISABLED,
            };
            let pci = xr::sys::FoveationProfileCreateInfoFB { ty: xr::sys::FoveationProfileCreateInfoFB::TYPE, next: &level as *const _ as *mut c_void };
            let f = instance.exts().fb_foveation.unwrap();
            let r = (f.create_foveation_profile)(session.as_raw(), &pci, &mut profile);
            if r == xr::sys::Result::SUCCESS {
                let st = xr::sys::SwapchainStateFoveationFB { ty: xr::sys::SwapchainStateFoveationFB::TYPE, next: std::ptr::null_mut(), flags: xr::sys::SwapchainStateFoveationFlagsFB::EMPTY, profile };
                let u = instance.exts().fb_swapchain_update_state.unwrap();
                let r = (u.update_swapchain)(sc_raw, &st as *const _ as *const xr::sys::SwapchainStateBaseHeaderFB);
                println!("foveation profile applied: {:?}", r);
            } else {
                println!("xrCreateFoveationProfileFB: {:?}", r);
            }
        }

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
            &vk::DescriptorPoolCreateInfo::default().max_sets(DEPTH as u32).pool_sizes(&[vk::DescriptorPoolSize { ty: vk::DescriptorType::COMBINED_IMAGE_SAMPLER, descriptor_count: DEPTH as u32 }]),
            None,
        )?;
        let tex_sets = dev.allocate_descriptor_sets(&vk::DescriptorSetAllocateInfo::default().descriptor_pool(tex_pool).set_layouts(&[tex_dsl; DEPTH]))?;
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
        let vbind = [vk::VertexInputBindingDescription { binding: 0, stride: 16, input_rate: vk::VertexInputRate::VERTEX }];
        let vattr = [
            vk::VertexInputAttributeDescription { location: 0, binding: 0, format: vk::Format::R32G32B32_SFLOAT, offset: 0 },
            vk::VertexInputAttributeDescription { location: 1, binding: 0, format: vk::Format::R8G8B8A8_UNORM, offset: 12 },
        ];
        let make = |vs: vk::ShaderModule, fs: vk::ShaderModule, layout: vk::PipelineLayout, topo: vk::PrimitiveTopology, with_verts: bool, depth: bool| -> vk::Pipeline {
            let st = [
                vk::PipelineShaderStageCreateInfo::default().stage(vk::ShaderStageFlags::VERTEX).module(vs).name(c"main"),
                vk::PipelineShaderStageCreateInfo::default().stage(vk::ShaderStageFlags::FRAGMENT).module(fs).name(c"main"),
            ];
            let vi = if with_verts { vk::PipelineVertexInputStateCreateInfo::default().vertex_binding_descriptions(&vbind).vertex_attribute_descriptions(&vattr) } else { vk::PipelineVertexInputStateCreateInfo::default() };
            dev.create_graphics_pipelines(
                vk::PipelineCache::null(),
                &[vk::GraphicsPipelineCreateInfo::default()
                    .stages(&st)
                    .vertex_input_state(&vi)
                    .input_assembly_state(&vk::PipelineInputAssemblyStateCreateInfo::default().topology(topo))
                    .viewport_state(&vk::PipelineViewportStateCreateInfo::default().viewport_count(1).scissor_count(1))
                    .rasterization_state(&vk::PipelineRasterizationStateCreateInfo::default().cull_mode(vk::CullModeFlags::NONE).polygon_mode(vk::PolygonMode::FILL).line_width(1.0))
                    .multisample_state(&vk::PipelineMultisampleStateCreateInfo::default().rasterization_samples(vk::SampleCountFlags::TYPE_1))
                    .depth_stencil_state(&vk::PipelineDepthStencilStateCreateInfo::default().depth_test_enable(depth).depth_write_enable(depth).depth_compare_op(vk::CompareOp::LESS))
                    .color_blend_state(&vk::PipelineColorBlendStateCreateInfo::default().attachments(&opaque))
                    .dynamic_state(&vk::PipelineDynamicStateCreateInfo::default().dynamic_states(&dyn_states))
                    .layout(layout)
                    .render_pass(render_pass)
                    .subpass(0)],
                None,
            )
            .map_err(|(_, e)| e)
            .unwrap()[0]
        };
        let points_pipe = make(svs, sfs, scene_layout, vk::PrimitiveTopology::POINT_LIST, true, true);
        let tris_pipe = make(svs, sfs, scene_layout, vk::PrimitiveTopology::TRIANGLE_LIST, true, true);
        let pic_pipe = make(pvs, pfs, pic_layout, vk::PrimitiveTopology::TRIANGLE_LIST, false, false);
        for m in [svs, sfs, pvs, pfs] {
            dev.destroy_shader_module(m, None);
        }
        // Per frame slot: the scene's vertices (voxels then the truck), the picture's staging buffer
        const MAX_POINTS: usize = 300_000;
        let scene_bufs: Vec<Buf> = (0..DEPTH).map(|_| make_buf(&vk_instance, pd, &dev, (MAX_POINTS + 256) as u64 * 16, vk::BufferUsageFlags::VERTEX_BUFFER)).collect::<Result<_>>()?;
        let mut scene_seq = [u64::MAX; DEPTH];
        let mut scene_counts = [(0u32, 0u32); DEPTH];
        let mut stage_bufs: Vec<Option<Buf>> = (0..DEPTH).map(|_| None).collect();
        let mut picture: Option<Picture> = None;
        let mut old_pictures: Vec<(Picture, u64)> = Vec::new();
        let mut pic_seq_shown = 0u64;
        let mut tex_bound: [Option<vk::ImageView>; DEPTH] = [None; DEPTH];
        let mut frame_no = 0u64;
        // The truck: body and a darker nose, its own frame (x forward, z up)
        let mut truck_tris = Vec::new();
        box_tris([0.0; 3], Vec3::new(0.21, 0.11, 0.07), Vec3::new(0.0, 0.0, 0.13), rgba(0.98, 0.55, 0.12), &mut truck_tris);
        box_tris([0.0; 3], Vec3::new(0.04, 0.09, 0.05), Vec3::new(0.21, 0.0, 0.12), rgba(0.25, 0.25, 0.3), &mut truck_tris);
        for (wx, wy) in [(0.14, 0.12), (0.14, -0.12), (-0.14, 0.12), (-0.14, -0.12)] {
            box_tris([0.0; 3], Vec3::new(0.05, 0.025, 0.05), Vec3::new(wx, wy, 0.05), rgba(0.1, 0.1, 0.1), &mut truck_tris);
        }
        // The camera picture (Y: on / off)
        let mut show_picture = true;
        let (mut trig_max, mut stick_max, mut trig_inactive, mut controls_seen) = (0f32, 0f32, 0u32, 0u64);
        let mut cam = relay::CamCal::default();
        let mut y_latch = false;
        let mut b_latch = false;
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
        let mut turn_latch = false;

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

            // Input: move in the head's facing, turn in 30° snaps about the head
            session.sync_actions(&[(&actions).into()])?;
            let head = view_space.locate(&space, fs_.predicted_display_time)?;
            let head_m = pose_mat(head.pose);
            let head_p = head_m.w_axis.truncate();
            let mv_in = move_stick.state(&session, xr::Path::NULL)?;
            let tn_in = turn_stick.state(&session, xr::Path::NULL)?;
            let trig = deadman.state(&session, xr::Path::NULL)?;
            let held = a.drive && trig.is_active && trig.current_state > 0.5;
            if trig.is_active {
                trig_max = trig_max.max(trig.current_state);
            } else {
                trig_inactive += 1;
            }
            if mv_in.is_active {
                stick_max = stick_max.max(mv_in.current_state.x.abs().max(mv_in.current_state.y.abs()));
            }
            let b_now = estop_btn.state(&session, xr::Path::NULL)?.current_state;
            let y_now = panel_btn.state(&session, xr::Path::NULL)?.current_state;
            if let Some(l) = &link {
                let mut d = l.drive.lock().unwrap();
                if b_now && !b_latch {
                    d.estop = !d.estop;
                    println!("E-STOP {}", if d.estop { "on" } else { "off" });
                }
                d.held = held;
                d.steering = if held && mv_in.is_active { mv_in.current_state.x } else { 0.0 };
                d.throttle = if held && mv_in.is_active { mv_in.current_state.y } else { 0.0 };
            }
            b_latch = b_now;
            if y_now && !y_latch {
                show_picture = !show_picture;
            }
            y_latch = y_now;
            if mv_in.is_active && !held {
                let fwd = (head_m.z_axis.truncate() * Vec3::new(-1.0, 0.0, -1.0)).normalize_or_zero();
                let right = (head_m.x_axis.truncate() * Vec3::new(1.0, 0.0, 1.0)).normalize_or_zero();
                let v = (fwd * mv_in.current_state.y + right * mv_in.current_state.x) * 1.5 * dt;
                nav = Mat4::from_translation(-v) * nav;
            }
            if tn_in.is_active {
                let x = tn_in.current_state.x;
                if x.abs() > 0.7 && !turn_latch {
                    let ang = if x > 0.0 { 30f32.to_radians() } else { -30f32.to_radians() }; // right: you turn right (the world turns left)
                    let pivot = Vec3::new(head_p.x, 0.0, head_p.z);
                    nav = Mat4::from_translation(pivot) * Mat4::from_rotation_y(ang) * Mat4::from_translation(-pivot) * nav;
                    turn_latch = true;
                } else if x.abs() < 0.3 {
                    turn_latch = false;
                }
                let y = tn_in.current_state.y;
                if y.abs() > 0.2 {
                    nav = Mat4::from_translation(Vec3::new(0.0, -y * 1.0 * dt, 0.0)) * nav;
                }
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

            let mut u = FrameUniform { view: [[0.0; 16]; 2], proj: [[0.0; 16]; 2], vp: [ext2d.width as f32, ext2d.height as f32, a.opacity, 0.05], misc: [if srgb { 1.0 } else { 0.0 }, 0.0, 0.0, 0.0] };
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
                if scene_seq[frame] != s.map_seq {
                    let mut v: Vec<[u32; 4]> = Vec::with_capacity(s.voxels.len().min(MAX_POINTS));
                    let step = s.voxels.len().div_ceil(MAX_POINTS).max(1);
                    for (p, ground) in s.voxels.iter().step_by(step) {
                        let h = (p[2] / 1.5).clamp(0.0, 1.0);
                        let c = if *ground { rgba(0.25, 0.3, 0.35) } else { rgba(0.3 + 0.6 * h, 0.75 - 0.3 * h, 1.0 - 0.7 * h) };
                        v.push([p[0].to_bits(), p[1].to_bits(), p[2].to_bits(), c]);
                    }
                    let nv = v.len() as u32;
                    v.extend_from_slice(&truck_tris);
                    scene_bufs[frame].write(&v);
                    scene_counts[frame] = (nv, truck_tris.len() as u32);
                    scene_seq[frame] = s.map_seq;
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
                    truck_model = Some(Mat4::from_translation(Vec3::new(sp.x, sp.y, sp.z)) * Mat4::from_rotation_z(sp.theta) * Mat4::from_rotation_y(-sp.pitch) * Mat4::from_rotation_x(sp.roll));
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
            // A new camera picture: into this slot's staging buffer (the texture follows its size)
            let mut upload = None;
            if let Some((seq, w, h, px)) = pic_new {
                if picture.as_ref().is_none_or(|p| p.w != w || p.h != h) {
                    if let Some(old) = picture.take() {
                        old_pictures.push((old, frame_no)); // freed once no frame in flight can use it
                    }
                    picture = Some(make_picture(&vk_instance, pd, &dev, w, h)?);
                    tex_bound = [None; DEPTH];
                }
                let bytes = (w * h * 4) as u64;
                if stage_bufs[frame].as_ref().is_none_or(|b| b.size < bytes) {
                    if let Some(b) = stage_bufs[frame].take() {
                        b.destroy(&dev);
                    }
                    stage_bufs[frame] = Some(make_buf(&vk_instance, pd, &dev, bytes, vk::BufferUsageFlags::TRANSFER_SRC)?);
                }
                stage_bufs[frame].as_ref().unwrap().write(&px[..]);
                upload = Some((w, h));
                pic_seq_shown = seq;
            }
            old_pictures.retain(|(p, at)| {
                if frame_no > at + DEPTH as u64 + 1 {
                    dev.destroy_image_view(p.view, None);
                    dev.destroy_image(p.img, None);
                    dev.free_memory(p.mem, None);
                    false
                } else {
                    true
                }
            });
            if let Some(p) = &picture {
                if tex_bound[frame] != Some(p.view) {
                    let ii = [vk::DescriptorImageInfo { sampler, image_view: p.view, image_layout: vk::ImageLayout::SHADER_READ_ONLY_OPTIMAL }];
                    dev.update_descriptor_sets(&[vk::WriteDescriptorSet::default().dst_set(tex_sets[frame]).dst_binding(0).descriptor_type(vk::DescriptorType::COMBINED_IMAGE_SAMPLER).image_info(&ii)], &[]);
                    tex_bound[frame] = Some(p.view);
                }
            }

            let cmd = cmds[frame];
            dev.begin_command_buffer(cmd, &vk::CommandBufferBeginInfo::default().flags(vk::CommandBufferUsageFlags::ONE_TIME_SUBMIT))?;
            dev.cmd_reset_query_pool(cmd, qpool, (frame * 2) as u32, 2);
            dev.cmd_write_timestamp(cmd, vk::PipelineStageFlags::TOP_OF_PIPE, qpool, (frame * 2) as u32);
            if let (Some((w, h)), Some(p)) = (upload, picture.as_mut()) {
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
                dev.cmd_copy_buffer_to_image(cmd, stage_bufs[frame].as_ref().unwrap().buf, p.img, vk::ImageLayout::TRANSFER_DST_OPTIMAL, &[region]);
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
            if link.is_some() && (nv > 0 || truck_model.is_some()) {
                dev.cmd_bind_descriptor_sets(cmd, vk::PipelineBindPoint::GRAPHICS, scene_layout, 0, &[sets[frame]], &[]);
                dev.cmd_bind_vertex_buffers(cmd, 0, &[scene_bufs[frame].buf], &[0]);
                if nv > 0 {
                    dev.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::GRAPHICS, points_pipe);
                    dev.cmd_push_constants(cmd, scene_layout, stages, 0, push_bytes(&push(Mat4::IDENTITY, [if large_points { 0.03 } else { 0.0 }, 0.0, 0.0, 0.0])));
                    dev.cmd_draw(cmd, nv, 1, 0, 0);
                }
                if let Some(m) = truck_model {
                    dev.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::GRAPHICS, tris_pipe);
                    dev.cmd_push_constants(cmd, scene_layout, stages, 0, push_bytes(&push(m, [0.0; 4])));
                    dev.cmd_draw(cmd, nt, 1, nv, 0);
                }
            }
            if drawn > 0 {
                dev.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::GRAPHICS, pipeline);
                dev.cmd_bind_descriptor_sets(cmd, vk::PipelineBindPoint::GRAPHICS, playout, 0, &[sets[frame]], &[]);
                dev.cmd_bind_index_buffer(cmd, index_buf.buf, 0, vk::IndexType::UINT32);
                dev.cmd_draw_indexed(cmd, (drawn * 6) as u32, 1, (skip * 6) as u32, 0, 0);
            }
            if let (Some(p), Some(tm), true) = (&picture, truck_model, show_picture) {
                if !p.fresh && tex_bound[frame] == Some(p.view) {
                    // From the truck's camera (camera-model.js cameraPose): the mount, its axes (fwd x,
                    // left y, up z; pitch up turns x toward z), then the picture at D, as wide as the lens sees
                    const D: f32 = 1.5;
                    let (hw, hh) = (D * cam.w * 0.5 / cam.fx, D * cam.h * 0.5 / cam.fy);
                    let mount = Mat4::from_translation(Vec3::from(cam.mount)) * Mat4::from_rotation_z(cam.yaw) * Mat4::from_rotation_y(-cam.pitch_up) * Mat4::from_rotation_x(cam.roll);
                    let quad = Mat4::from_cols(Vec3::new(0.0, -hw, 0.0).extend(0.0), Vec3::new(0.0, 0.0, hh).extend(0.0), Vec3::X.extend(0.0), Vec3::new(D, 0.0, 0.0).extend(1.0));
                    let m = tm * mount * quad;
                    dev.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::GRAPHICS, pic_pipe);
                    dev.cmd_bind_descriptor_sets(cmd, vk::PipelineBindPoint::GRAPHICS, pic_layout, 0, &[sets[frame], tex_sets[frame]], &[]);
                    dev.cmd_push_constants(cmd, pic_layout, stages, 0, push_bytes(&push(m, [0.0, 1.0, 0.0, 0.0])));
                    dev.cmd_draw(cmd, 6, 1, 0, 0);
                }
            }
            if use_offset {
                let mut off = vk::SubpassFragmentDensityMapOffsetEndInfoQCOM::default().fragment_density_offsets(&offsets);
                dev.cmd_end_render_pass2(cmd, &vk::SubpassEndInfo::default().push_next(&mut off));
            } else {
                dev.cmd_end_render_pass(cmd);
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
                (stat_t, stat_frames, stat_cpu, stat_gpu, stat_gpu_n, stat_late, fov_valid) = (Instant::now(), 0, 0.0, 0.0, 0, 0, 0);
                (trig_max, stick_max, trig_inactive) = (0.0, 0.0, 0);
                if let Some(l) = &link {
                    controls_seen = l.controls_queued.load(Ordering::Relaxed);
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
        drop((swapchain, frame_wait, frame_stream, space, view_space, actions, move_stick, turn_stick, deadman, estop_btn, panel_btn));
        for (img, mem, view) in &depths {
            dev.destroy_image_view(*view, None);
            dev.destroy_image(*img, None);
            dev.free_memory(*mem, None);
        }
        for p in picture.iter().chain(old_pictures.iter().map(|(p, _)| p)) {
            dev.destroy_image_view(p.view, None);
            dev.destroy_image(p.img, None);
            dev.free_memory(p.mem, None);
        }
        for b in scene_bufs.iter().chain(stage_bufs.iter().flatten()) {
            b.destroy(&dev);
        }
        for p in [points_pipe, tris_pipe, pic_pipe] {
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
