use std::env;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

fn generate_fx_bundle(out_dir: &PathBuf) {
    const FX_FILES: &[&str] = &[
        "vision_bundle.cjs",
        "vision_wasm_internal.js",
        "vision_wasm_internal.wasm",
        "selfie_multiclass_256x256.tflite",
    ];
    println!("cargo:rerun-if-env-changed=DVBT_CAM_EXTERNAL_FX_MODELS");
    println!("cargo:rerun-if-changed=assets/fx_models");
    let external = env::var("DVBT_CAM_EXTERNAL_FX_MODELS").unwrap_or_default() == "1";
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let models_dir = manifest_dir.join("assets").join("fx_models");

    let all_present = !external
        && FX_FILES
            .iter()
            .all(|f| models_dir.join(format!("{}.gz", f)).is_file());

    let mut code = String::new();
    code.push_str(&format!(
        "pub const FX_MODELS_EMBEDDED: bool = {};\n",
        if all_present { "true" } else { "false" }
    ));
    code.push_str("pub fn fx_bundled_asset_gz(name: &str) -> Option<&'static [u8]> {\n");
    if all_present {
        code.push_str("    match name {\n");
        for f in FX_FILES {
            let p = models_dir.join(format!("{}.gz", f));
            println!("cargo:rerun-if-changed={}", p.display());
            let abs = p.to_string_lossy().replace('\\', "/");
            code.push_str(&format!(
                "        {:?} => Some(include_bytes!({:?})),\n",
                f, abs
            ));
        }
        code.push_str("        _ => None,\n    }\n");
    } else {
        code.push_str("    let _ = name;\n    None\n");
    }
    code.push_str("}\n");
    fs::write(out_dir.join("fx_bundle.rs"), code).expect("Failed writing fx_bundle.rs");
}

fn main() {
    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR not set"));
    generate_fx_bundle(&out_dir);

    println!("cargo:rerun-if-changed=src/macos_webview.m");
    println!("cargo:rerun-if-changed=src/macos_uvc.m");
    println!("cargo:rerun-if-changed=src/macos_photos.m");
    println!("cargo:rerun-if-changed=src/macos_screen.m");
    println!("cargo:rerun-if-changed=src/macos_vision.m");
    println!("cargo:rerun-if-changed=src/macos_cam.m");
    let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    if target_os != "macos" {
        return;
    }
    // Only invoke Apple clang when running on a macOS host (allows Linux `cargo check --target *-apple-darwin`).
    if !cfg!(target_os = "macos") {
        return;
    }

    let target_arch = env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_else(|_| "aarch64".to_string());
    let clang_arch = if target_arch == "aarch64" { "arm64" } else { "x86_64" };
    let obj_wv = out_dir.join("macos_webview.o");
    let obj_uvc = out_dir.join("macos_uvc.o");
    let obj_ph = out_dir.join("macos_photos.o");
    let obj_sc = out_dir.join("macos_screen.o");
    let obj_vi = out_dir.join("macos_vision.o");
    let obj_cm = out_dir.join("macos_cam.o");
    let lib_path = out_dir.join("libmacos_webview.a");

    for (src, obj) in [
        ("src/macos_webview.m", &obj_wv),
        ("src/macos_uvc.m", &obj_uvc),
        ("src/macos_photos.m", &obj_ph),
        ("src/macos_screen.m", &obj_sc),
        ("src/macos_vision.m", &obj_vi),
        ("src/macos_cam.m", &obj_cm),
    ] {
        let status = Command::new("clang")
            .args([
                "-c",
                "-O2",
                "-fobjc-arc",
                "-arch",
                clang_arch,
                "-mmacosx-version-min=12.3",
                "-Wall",
                "-Wextra",
                src,
                "-o",
            ])
            .arg(obj)
            .status()
            .expect("Failed to invoke clang");
        assert!(status.success(), "clang failed compiling {}", src);
    }

    let ar_status = Command::new("ar")
        .args(["crus"])
        .arg(&lib_path)
        .arg(&obj_wv)
        .arg(&obj_uvc)
        .arg(&obj_ph)
        .arg(&obj_sc)
        .arg(&obj_vi)
        .arg(&obj_cm)
        .status()
        .expect("Failed to invoke ar for libmacos_webview.a");
    assert!(ar_status.success(), "ar failed archiving libmacos_webview.a");

    println!("cargo:rustc-link-search=native={}", out_dir.display());
    println!("cargo:rustc-link-lib=static=macos_webview");
    println!("cargo:rustc-link-lib=framework=Cocoa");
    println!("cargo:rustc-link-lib=framework=WebKit");
    println!("cargo:rustc-link-lib=framework=IOKit");
    println!("cargo:rustc-link-lib=framework=CoreFoundation");
    println!("cargo:rustc-link-lib=framework=Photos");
    println!("cargo:rustc-link-lib=framework=AVFoundation");
    println!("cargo:rustc-link-lib=framework=ImageIO");
    println!("cargo:rustc-link-lib=framework=CoreGraphics");
    println!("cargo:rustc-link-lib=framework=CoreMedia");
    println!("cargo:rustc-link-lib=framework=CoreVideo");
    println!("cargo:rustc-link-lib=framework=ScreenCaptureKit");
    println!("cargo:rustc-link-lib=framework=Vision");
}
