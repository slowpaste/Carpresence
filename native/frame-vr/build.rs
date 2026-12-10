// Compiles shaders/*.vert|frag to SPIR-V in OUT_DIR with glslc (shaderc; SteamOS has it).
use std::{env, path::PathBuf, process::Command};

fn main() {
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    for name in ["splat.vert", "splat.frag", "scene.vert", "scene.frag", "picture.vert", "picture.frag", "solid.vert", "solid.frag", "picmesh.vert"] {
        let src = PathBuf::from("shaders").join(name);
        println!("cargo:rerun-if-changed={}", src.display());
        let st = Command::new("glslc")
            .args(["--target-env=vulkan1.2", "-O", "-o"])
            .arg(out.join(format!("{name}.spv")))
            .arg(&src)
            .status()
            .expect("glslc not found (install shaderc)");
        assert!(st.success(), "glslc failed on {name}");
    }
}
