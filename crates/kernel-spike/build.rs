// M9 kernel spike build script — root-free OCCT linkage.
//
// If the user-local OCCT sysroot from scripts/m9-occt-sysroot.sh exists,
// compile the thin extern-C shim (occt_probe/shim.cpp, sanctioned by the
// 2026-12-03 operator ruling) against its headers and link its prebuilt
// TK* shared libs, then emit cfg(occt) so tests/m9_occt.rs compiles in.
// Without the sysroot the OCCT rungs compile out — the truck rungs (M8)
// stay green on any machine.
use std::path::PathBuf;

fn main() {
    println!("cargo::rerun-if-env-changed=OCCT_SYSROOT");
    println!("cargo::rerun-if-changed=occt_probe/shim.cpp");
    let manifest = std::env::var("CARGO_MANIFEST_DIR").unwrap();
    let sys = std::env::var("OCCT_SYSROOT")
        .map(PathBuf::from)
        .unwrap_or_else(|_| PathBuf::from(&manifest).join("../../.spike/occt-sysroot"));
    let inc = sys.join("usr/include/opencascade");
    let lib = sys.join("usr/lib/x86_64-linux-gnu");
    if !inc.join("Standard.hxx").exists() {
        eprintln!(
            "kernel-spike build.rs: OCCT sysroot not found at {} — run scripts/m9-occt-sysroot.sh; M9 rungs compile out",
            sys.display()
        );
        return;
    }

    cc::Build::new()
        .cpp(true)
        .file("occt_probe/shim.cpp")
        .include(&inc)
        .flag("-std=c++17")
        .flag("-O1")
        .flag("-fPIC")
        .compile("occt_shim_m9");

    println!("cargo:rustc-link-search=native={}", lib.display());
    let mut libs: Vec<String> = std::fs::read_dir(&lib)
        .unwrap()
        .filter_map(|e| {
            let n = e.ok()?.file_name().to_string_lossy().to_string();
            n.strip_prefix("lib")?.strip_suffix(".so").map(|s| s.to_string())
        })
        .filter(|n| n.starts_with("TK"))
        .collect();
    libs.sort();
    for l in &libs {
        println!("cargo:rustc-link-lib=dylib={l}");
    }
    println!("cargo:rustc-link-lib=dylib=tbb");
    // RPATH so the test binaries load the sysroot .so's, not system paths
    // (there are none here — that IS the packaging cost, recorded in M9).
    // Must be legacy DT_RPATH (--disable-new-dtags): RUNPATH is NOT
    // transitive, and TK libs' own DT_NEEDED chains die at load otherwise.
    println!("cargo:rustc-link-arg=-Wl,-rpath,{}", lib.display());
    println!("cargo:rustc-link-arg=-Wl,--disable-new-dtags");
    println!("cargo::rustc-cfg=occt");
}
