//! Compiles Box3D's C sources (`../../src`) and the shim (`shim/`) into static libraries.

use std::path::{Path, PathBuf};

fn main() {
    let manifest = PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").expect("set by cargo"));
    let root = manifest.join("../..");
    let src = root.join("src");
    let include = root.join("include");
    let shim = manifest.join("shim");
    let target_arch = std::env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default();
    let msvc = std::env::var("CARGO_CFG_TARGET_ENV").is_ok_and(|env| env == "msvc");
    let x86 = matches!(target_arch.as_str(), "x86" | "x86_64");

    let mut sources: Vec<PathBuf> = std::fs::read_dir(&src)
        .expect("Box3D's src folder")
        .filter_map(|entry| entry.ok().map(|entry| entry.path()))
        .filter(|path| path.extension().is_some_and(|ext| ext == "c"))
        .collect();
    sources.sort();
    // The 8-wide (AVX2) solver is compiled on its own: MSVC needs `/arch:AVX2` for that file alone, and Box3D picks
    // it at run time only on a CPU that has AVX2.
    let wide8 = src.join("wide8.c");
    sources.retain(|path| path.file_name() != wide8.file_name());

    let mut box3d = base(&include, &src, msvc);
    box3d
        .files(&sources)
        .file(shim.join("metallic_box3d.c"))
        .include(&shim);
    box3d.compile("box3d");

    if x86 {
        let mut avx2 = base(&include, &src, msvc);
        avx2.file(&wide8);
        if msvc {
            avx2.flag("/arch:AVX2");
        }
        avx2.compile("box3d_avx2");
    }

    println!("cargo:rerun-if-changed={}", src.display());
    println!("cargo:rerun-if-changed={}", include.display());
    println!("cargo:rerun-if-changed={}", shim.display());
    println!("cargo:include={}", include.display());
}

/// A build with Box3D's headers and its CMake's language settings: C17 with extensions (anonymous unions), quiet.
fn base(include: &Path, src: &Path, msvc: bool) -> cc::Build {
    let mut build = cc::Build::new();
    build.include(include).include(src).warnings(false);
    if msvc {
        build.flag("/std:c17");
    } else {
        build.flag("-std=gnu17");
    }
    build
}
