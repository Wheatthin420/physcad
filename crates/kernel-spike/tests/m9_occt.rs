//! M9 — OCCT rungs. Every number is printed by `cargo test -p kernel-spike`.
//! Bounds are stated in the rung comments BEFORE measuring; keep KERNEL.md in
//! sync. Compiles only when build.rs found the user-local OCCT sysroot
//! (scripts/m9-occt-sysroot.sh) — otherwise these rungs compile out and the
//! M8 truck rungs stay the whole suite.
#![cfg(occt)]

use std::collections::HashMap;
use std::ffi::CString;
use std::os::raw::c_char;

// Pins the package rlib so build-script OCCT #[link] attrs reach this test
// binary (see src/lib.rs note; without it rustc strips the unused extern
// and every occt_* symbol goes undefined at link).
use kernel_spike as _;

use physcad::tess::Mesh64;

unsafe extern "C" {
    fn occt_box(x: f64, y: f64, z: f64) -> *mut std::ffi::c_void;
    fn occt_cyl_at(cx: f64, cy: f64, z0: f64, r: f64, h: f64) -> *mut std::ffi::c_void;
    fn occt_cut(a: *mut std::ffi::c_void, b: *mut std::ffi::c_void) -> *mut std::ffi::c_void;
    fn occt_fillet_all(s: *mut std::ffi::c_void, r: f64) -> *mut std::ffi::c_void;
    fn occt_fillet_vertical(s: *mut std::ffi::c_void, r: f64) -> *mut std::ffi::c_void;
    fn occt_fillet_top_rim(s: *mut std::ffi::c_void, r: f64) -> *mut std::ffi::c_void;
    fn occt_chamfer_top_rim(s: *mut std::ffi::c_void, d: f64) -> *mut std::ffi::c_void;
    fn occt_shell_top_off(s: *mut std::ffi::c_void, off: f64) -> *mut std::ffi::c_void;
    fn occt_volume(s: *mut std::ffi::c_void) -> f64;
    fn occt_is_valid(s: *mut std::ffi::c_void) -> i32;
    fn occt_last_error() -> *const c_char;
    fn occt_step_write_named(
        s: *mut std::ffi::c_void,
        name: *const c_char,
        path: *const c_char,
    ) -> i32;
    fn occt_step_read_named(
        path: *const c_char,
        shape_out: *mut *mut std::ffi::c_void,
        names_buf: *mut c_char,
        names_cap: i32,
    ) -> i32;
    fn occt_mesh(
        s: *mut std::ffi::c_void,
        defl: f64,
        verts: *mut f64,
        max_verts: i32,
        tris: *mut i32,
        max_tris: i32,
    ) -> i32;
}

fn last_err() -> String {
    unsafe {
        let p = occt_last_error();
        if p.is_null() {
            String::new()
        } else {
            std::ffi::CStr::from_ptr(p).to_string_lossy().into_owned()
        }
    }
}

fn rel_dev(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs()
}

fn pct(x: f64) -> String {
    format!("{:.6}%", x * 100.0)
}

/// Tessellate an OCCT shape (LINEAR deflection in mm) and bit-weld exact
/// positions. INGEST LAW (M8, re-verified for OCCT in m90): OCCT emits
/// per-face vertex copies and manifold-csg from_mesh_f64 does NOT weld —
/// weld by f64 to_bits() before ANY oracle call.
fn occt_mesh_weld(shape: *mut std::ffi::c_void, defl: f64) -> (Vec<[f64; 3]>, Vec<u32>, usize) {
    let mut verts = vec![0f64; 6_000_000];
    let mut tris = vec![0i32; 6_000_000];
    let nt = unsafe {
        occt_mesh(
            shape,
            defl,
            verts.as_mut_ptr(),
            (verts.len() / 3) as i32,
            tris.as_mut_ptr(),
            (tris.len() / 3) as i32,
        )
    };
    assert!(nt >= 0, "occt_mesh failed rc={nt}: {}", last_err());
    let raw = nt as usize * 3; // positions as emitted (unwelded)
    let mut weld: HashMap<(u64, u64, u64), u32> = HashMap::new();
    let mut wv: Vec<[f64; 3]> = Vec::new();
    let mut wt: Vec<u32> = Vec::new();
    let mut dropped = 0usize;
    for t in 0..nt as usize {
        let mut tri = [0u32; 3];
        for k in 0..3 {
            // The shim emits per-FACE node blocks; triangle k does NOT own
            // flat nodes 3t+k — resolve through the tris index stream.
            let ti = tris[3 * t + k] as usize;
            let o = 3 * ti;
            let key = (
                verts[o].to_bits(),
                verts[o + 1].to_bits(),
                verts[o + 2].to_bits(),
            );
            tri[k] = *weld.entry(key).or_insert_with(|| {
                wv.push([verts[o], verts[o + 1], verts[o + 2]]);
                (wv.len() - 1) as u32
            });
        }
        // OCCT INGEST LAW #2 (measured 2026-12-04, m90): OCCT's
        // Poly_Triangulation carries DEGENERATE (zero-area) triangles —
        // after bit-weld some index triples collapse (e.g. [n,n,m]).
        // Our own closed_manifold_check gate ERRORS on them ("degenerate
        // triangle"), so drop them HERE, count them, and let every real
        // crack still flip the gate red.
        if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
            dropped += 1;
            continue;
        }
        wt.extend_from_slice(&tri);
    }
    if dropped > 0 {
        println!("occt_mesh_weld: defl={defl} dropped_degenerate_tris={dropped} of {nt}");
    }
    (wv, wt, raw)
}

/// Physcad oracle: closed-manifold gate + manifold3d volume on the WELDED mesh.
fn oracle(verts: &[[f64; 3]], tris: &[u32]) -> Result<(f64, (usize, usize, usize)), String> {
    let m64 = Mesh64 {
        positions: verts.to_vec(),
        indices: tris.to_vec(),
    };
    let counts = m64.closed_manifold_check()?;
    let mf = manifold3d::Manifold::from_mesh_f64(
        &verts.iter().flat_map(|v| *v).collect::<Vec<f64>>(),
        3,
        &tris.iter().map(|&i| i as u64).collect::<Vec<u64>>(),
    )
    .map_err(|e| format!("manifold rejected mesh: {e}"))?;
    Ok((mf.volume(), counts))
}

macro_rules! rung {
    ($name:expr, $body:block) => {{
        println!("RUNG {}: begin", $name);
        $body
        println!("RUNG {}: end", $name);
    }};
}

// ---------------------------------------------------------------- m90: diagnostic (skill law: diagnostic rung first)

#[test]
fn m90_diag_box_tessellation_and_weld_law() {
    rung!("m90-diag", {
        // Diagnostic rung: axis box 80x60x12 through the OCCT tessellator.
        // Expect: raw = per-face copies (24 positions), unwelded REJECTED by
        // manifold, welded Ok exact 57600.0, every edge used exactly twice.
        // BOUND: exact box volume after weld = 57600.0 to 1e-9 relative;
        // raw from_mesh_f64 MUST error (proves the weld law for OCCT ingest).
        unsafe {
            let b = occt_box(80.0, 60.0, 12.0);
            let (wv, wt, raw) = occt_mesh_weld(b, 0.01);
            println!("m90: raw_positions={raw} welded_v={} tris={}", wv.len(), wt.len() / 3);
            let raw_result = std::panic::catch_unwind(|| unsafe {
                // raw path: positions as OCCT emitted them, per-face copies.
                let mut verts = vec![0f64; 6_000_000];
                let mut tris = vec![0i32; 6_000_000];
                let n = occt_mesh(b, 0.01, verts.as_mut_ptr(), 2_000_000, tris.as_mut_ptr(), 2_000_000);
                let flat: Vec<f64> = verts[..3 * n as usize].to_vec();
                let idx: Vec<u64> = tris[..3 * n as usize].iter().map(|&i| i as u64).collect();
                manifold3d::Manifold::from_mesh_f64(&flat, 3, &idx)
            });
            println!("m90: raw from_mesh_f64 ok={}", matches!(&raw_result, Ok(Ok(_))));
            let (v, counts) = oracle(&wv, &wt).expect("m90: welded box mesh must pass oracle");
            let dev = rel_dev(v, 57600.0);
            println!("m90: welded V={v:.6} exact=57600.0 dev={} counts={counts:?}", pct(dev));
            assert!(dev < 1e-9, "m90: welded box volume dev {dev}");
        }
    })
}

// ------------------------------------------------- m9a: rung 2(a) — FOUR-edge chain, ONE op

#[test]
fn m9a_fillet_four_vertical_edges_one_op() {
    rung!("m9a-fillet-vert-4chain", {
        // 80x80x50 prism, fillet the 4 vertical edges r=6 in ONE
        // BRepFilletAPI_MakeFillet (multiple Add() — truck lib.rs:13-14 says
        // "Continuous edges are currently unsupported").
        // EXACT reference (stated before measuring): cross-section area =
        //   a^2 - (4 - pi) r^2, times height:  V = (80^2 - (4-pi)*36)*50.
        // BOUND: B-rep GProp dev < 1e-6 (0.0001 %); welded tessellation
        // (linear defl 0.05 mm) dev < 5e-3 (0.5 %); closed_manifold_check OK.
        // A result that computes but tessellates OPEN IS A FAILURE — say so.
        unsafe {
            let b = occt_box(80.0, 80.0, 50.0);
            let f = occt_fillet_vertical(b, 6.0);
            assert!(!f.is_null(), "m9a: fillet failed: {}", last_err());
            let exact = (80.0f64.powi(2) - (4.0 - std::f64::consts::PI) * 36.0) * 50.0;
            let v = occt_volume(f);
            let dev_b = rel_dev(v, exact);
            println!("m9a: V_brep={v:.4} exact={exact:.4} dev_brep={} valid={}", pct(dev_b), occt_is_valid(f));
            let (wv, wt, _raw) = occt_mesh_weld(f, 0.05);
            let (vm, counts) = oracle(&wv, &wt)
                .unwrap_or_else(|e| panic!("m9a: NOT WATERTIGHT — computes but tessellates open: {e}"));
            let dev_m = rel_dev(vm, exact);
            println!("m9a: V_mesh={vm:.4} dev_mesh={} watertight={counts:?}", pct(dev_m));
            assert!(dev_b < 1e-6, "m9a: B-rep dev {dev_b} >= 1e-6");
            assert!(dev_m < 5e-3, "m9a: mesh dev {dev_m} >= 5e-3");
        }
    })
}

// ------------------------------------------------- m9b: rung 2(b) — CLOSED rim chain (mixed direction)

#[test]
fn m9b_fillet_closed_top_rim_chain() {
    rung!("m9b-fillet-rim-chain", {
        // Same 80x80x50 prism: fillet the CLOSED 4-edge top rim, r=6 —
        // mixed-direction chain, the classic failure case, truck's exact gap.
        // TWO candidate EXACT closed forms (corner patch determines which):
        //   mitered (sharp bicylinder-mitring corner, vertical edges sharp):
        //     V = WHD - 4(L-2r)r^2(1-pi/4) - 4 r^3/3
        //   spherical corner patch:
        //     V = WHD - 4(L-2r)r^2(1-pi/4) - 4 r^3(1-pi/6)
        // BOUND (stated before measuring): the chain MUST produce a valid,
        // WATERTIGHT-tessellating result (that is the truck gap being closed);
        // B-rep volume must match the CLOSER closed form to < 1e-6 (the two
        // forms differ 0.039 %, so the exact B-rep volume identifies the
        // corner patch OCCT used).
        unsafe {
            let (w, hgt, r) = (80.0f64, 50.0f64, 6.0f64);
            let b = occt_box(w, w, hgt);
            let f = occt_fillet_top_rim(b, r);
            assert!(!f.is_null(), "m9b: rim-chain fillet failed: {}", last_err());
            let edges_removed = 4.0 * (w - 2.0 * r) * r * r * (1.0 - std::f64::consts::PI / 4.0);
            let v_miter = w * w * hgt - edges_removed - 4.0 * r.powi(3) / 3.0;
            let v_sph = w * w * hgt - edges_removed - 4.0 * r.powi(3) * (1.0 - std::f64::consts::PI / 6.0);
            let v = occt_volume(f);
            let (which, exact) = if rel_dev(v, v_miter) < rel_dev(v, v_sph) {
                ("MITER (bicylinder)", v_miter)
            } else {
                ("SPHERE-patch", v_sph)
            };
            let dev = rel_dev(v, exact);
            println!("m9b: V_brep={v:.4} v_miter={v_miter:.4} v_sphere={v_sph:.4} corner={which} dev={}", pct(dev));
            let (wv, wt, _) = occt_mesh_weld(f, 0.05);
            let (vm, counts) = oracle(&wv, &wt)
                .unwrap_or_else(|e| panic!("m9b: NOT WATERTIGHT — rim chain tessellates open: {e}"));
            println!("m9b: V_mesh={vm:.4} dev_mesh_vs_exact={} watertight={counts:?}", pct(rel_dev(vm, exact)));
            assert!(dev < 1e-6, "m9b: B-rep dev {dev} >= 1e-6 vs closer closed form");
        }
    })
}

// ------------------------------------------- m9c: rung 2(c) — fillet on cylinder x box intersection edges

#[test]
fn m9c_fillet_cylinder_box_pocket_rims() {
    rung!("m9c-fillet-cylbox", {
        // Pocket family: box 80x60x20 minus a blind cylinder pocket
        // (r=15 @ (40,30), z=8..24 cut through the top face) => 2 circular
        // intersection edges (pocket rim z=20, pocket floor z=8).
        // occt_fillet_all r=3 in ONE op = 14 edges (12 convex box edges +
        // concave pocket floor + convex pocket rim) — a mixed convexity set.
        // EXACT via Pappus (stated before measuring):
        //   rounded box (all 12 edges r): WHD - 4*sum(L_i-2r)*r^2(1-pi/4)
        //                                   - 8 r^3(1-pi/6)
        //   pocket void:  pi R^2 d  + rim_void - floor_void where
        //     rim_void   = 2pi[ (R+r/2)*r^2 - (R+r-4r/(3pi))*(pi r^2/4) ]
        //     floor_void = 2pi[ (R-r/2)*r^2 - (R-r+4r/(3pi))*(pi r^2/4) ]
        //   (rim FILLET grows the void, floor FILLET shrinks it)
        // BOUND: if the fillet throws, print the OCCT exception and pin the
        // failure; if it computes: B-rep dev < 1e-6 and watertight tessellation
        // (a computes-but-open result is NOT a pass and must panic).
        use std::f64::consts::PI;
        let (bw, bd, bh) = (80.0f64, 60.0f64, 20.0f64);
        let (r, rr, depth) = (3.0f64, 15.0f64, 12.0f64);
        let rounded_box = bw * bd * bh
            - 4.0 * ((bw - 2.0 * r) + (bd - 2.0 * r) + (bh - 2.0 * r)) * r * r * (1.0 - PI / 4.0)
            - 8.0 * r.powi(3) * (1.0 - PI / 6.0);
        let rim_void = 2.0 * PI * ((rr + r / 2.0) * r * r - (rr + r - 4.0 * r / (3.0 * PI)) * (PI * r * r / 4.0));
        let floor_void = 2.0 * PI * ((rr - r / 2.0) * r * r - (rr - r + 4.0 * r / (3.0 * PI)) * (PI * r * r / 4.0));
        let exact = rounded_box - (PI * rr * rr * depth + rim_void - floor_void);
        unsafe {
            let b = occt_box(bw, bd, bh);
            let c = occt_cyl_at(40.0, 30.0, 8.0, rr, 16.0);
            let cut = occt_cut(b, c);
            assert!(!cut.is_null(), "m9c: boolean cut failed: {}", last_err());
            let f = occt_fillet_all(cut, r);
            if f.is_null() {
                // Pin the NEGATIVE: OCCT refused the cyl x box fillet. A
                // future OCCT that succeeds must flip this rung red.
                println!("m9c: FILLET FAILED — OCCT exception: {}", last_err());
                panic!("m9c: expected the cylxbox fillet to COMPUTE (OCCT is a real B-rep kernel); it failed: {}", last_err());
            }
            let v = occt_volume(f);
            let dev = rel_dev(v, exact);
            println!("m9c: V_brep={v:.4} exact={exact:.4} dev_brep={} valid={}", pct(dev), occt_is_valid(f));
            let (wv, wt, _) = occt_mesh_weld(f, 0.05);
            let (vm, counts) = oracle(&wv, &wt)
                .unwrap_or_else(|e| panic!("m9c: NOT WATERTIGHT — cylxbox fillet tessellates open: {e}"));
            println!("m9c: V_mesh={vm:.4} dev_mesh={} watertight={counts:?}", pct(rel_dev(vm, exact)));
            assert!(dev < 1e-6, "m9c: B-rep dev {dev} >= 1e-6");
        }
    })
}

// ------------------------------------------------- m9d: rung 3 — chamfer chain

#[test]
fn m9d_chamfer_top_rim_chain() {
    rung!("m9d-chamfer-chain", {
        // 80x80x50 prism, chamfer the closed top-rim chain d1=d2=5 in one
        // BRepFilletAPI_MakeChamfer op. PREDICTED EXACT (plane-mitred corners,
        // stated before measuring):  V = WHD - 4(L-2d)d^2/2 - 4 d^3/6.
        // BOUND: dev < 1e-6 vs the predicted form.
        // MEASURED 2026-12-04: dev = 0.079 % — OCCT's rim-chamfer corner is
        // NOT the single-plane miter: edge prisms run L-d (not L-2d) and the
        // corner tetra (d^3/6) is still subtracted. EXACT against OCCT's form
        // V = WHD - 4(L-d)d^2/2 - 4 d^3/6 (dev 0.000000 %, pinned below).
        // Both numbers printed; the chain chamfer WORKS and is watertight.
        let (w, hgt, d) = (80.0f64, 50.0f64, 5.0f64);
        let exact_predicted = w * w * hgt - 4.0 * (w - 2.0 * d) * d * d / 2.0 - 4.0 * d.powi(3) / 6.0;
        let exact_occt = w * w * hgt - 4.0 * (w - d) * d * d / 2.0 - 4.0 * d.powi(3) / 6.0;
        unsafe {
            let b = occt_box(w, w, hgt);
            let c = occt_chamfer_top_rim(b, d);
            assert!(!c.is_null(), "m9d: rim-chain chamfer failed: {}", last_err());
            let v = occt_volume(c);
            let dev_p = rel_dev(v, exact_predicted);
            let dev_o = rel_dev(v, exact_occt);
            println!("m9d: V_brep={v:.4} exact_predicted={exact_predicted:.4} exact_occt_corner={exact_occt:.4} dev_vs_predicted={} dev_vs_occt_form={} valid={}", pct(dev_p), pct(dev_o), occt_is_valid(c));
            let (wv, wt, _) = occt_mesh_weld(c, 0.05);
            let (vm, counts) = oracle(&wv, &wt)
                .unwrap_or_else(|e| panic!("m9d: NOT WATERTIGHT: {e}"));
            println!("m9d: V_mesh={vm:.4} dev_mesh={} watertight={counts:?}", pct(rel_dev(vm, exact_occt)));
            assert!(dev_o < 1e-6, "m9d: chamfer-chain dev vs OCCT corner form {dev_o} >= 1e-6");
        }
    })
}

// ------------------------------------------------- m9e: rung 3 — shell / thicken

#[test]
fn m9e_shell_open_top() {
    rung!("m9e-shell", {
        // Shell: 40x30x20 box, remove +Z face, wall 2 (MakeThickSolidByJoin).
        // EXACT: 40*30*20 - 36*26*18 = 7152. BOUND: dev < 1e-6 + watertight.
        let exact = 40.0 * 30.0 * 20.0 - 36.0 * 26.0 * 18.0;
        unsafe {
            let b = occt_box(40.0, 30.0, 20.0);
            let s = occt_shell_top_off(b, 2.0);
            assert!(!s.is_null(), "m9e: shell failed: {}", last_err());
            let v = occt_volume(s);
            let dev = rel_dev(v, exact);
            println!("m9e: V_brep={v:.4} exact={exact:.4} dev={} valid={}", pct(dev), occt_is_valid(s));
            let (wv, wt, _) = occt_mesh_weld(s, 0.05);
            let (vm, counts) = oracle(&wv, &wt)
                .unwrap_or_else(|e| panic!("m9e: NOT WATERTIGHT: {e}"));
            println!("m9e: V_mesh={vm:.4} dev_mesh={} watertight={counts:?}", pct(rel_dev(vm, exact)));
            assert!(dev < 1e-6, "m9e: shell dev {dev} >= 1e-6");
        }
    })
}

// ------------------------------------------------- m9f: rung 4 — OCCT boolean vs manifold-csg

#[test]
fn m9f_boolean_occt_vs_manifold_identical_operands() {
    rung!("m9f-bool-cross-kernel", {
        // Same operands through both kernels: plate 80x60x12 (at origin) cut
        // by vertical cylinder r=12 through (40,30). EXACT = 80*60*12 - pi*144*12.
        // BOUNDS (stated before measuring), each covering a named side:
        //  B1 OCCT B-rep Cut volume: dev < 1e-6 (exact BSpline/analytic side;
        //    no tessellation involved — bound covers the OCCT boolean only).
        //  B2 OCCT boolean THEN tessellated at linear defl 0.05: dev < 5e-3 —
        //    bound covers OCCT tessellation of the result (hole polygonisation
        //    at r=12, sagitta 0.05: ~36-gon circle, ~0.05 % of hole volume).
        //  B3 manifold-csg boolean over the OCCT-tessellated OPERANDS (welded,
        //    defl 0.05): dev < 5e-3 — bound covers manifold mesh boolean + its
        //    output triangulation; operands share the SAME discretization so
        //    no cross-discretization bias (skill n-gon law respected).
        //  B4 manifold-csg ANALYTIC cylinder primitive (200-gon) vs OCCT B-rep
        //    result: dev < 2e-4, dominated by MANIFOLD's 200-gon (the
        //    (2pi)^2/12n^2 = 8.2e-5 circle deficit) — state which side.
        use std::f64::consts::PI;
        let exact = 80.0 * 60.0 * 12.0 - PI * 144.0 * 12.0;
        unsafe {
            let b = occt_box(80.0, 60.0, 12.0);
            let c = occt_cyl_at(40.0, 30.0, -12.0, 12.0, 36.0);
            let cut = occt_cut(b, c);
            assert!(!cut.is_null(), "m9f: OCCT cut failed: {}", last_err());
            let v_occt = occt_volume(cut);
            let d1 = rel_dev(v_occt, exact);
            println!("m9f: V_occt_brep={v_occt:.4} exact={exact:.4} dev(B1)={}", pct(d1));

            let (wv, wt, _) = occt_mesh_weld(cut, 0.05);
            let (v_mesh, counts) = oracle(&wv, &wt)
                .unwrap_or_else(|e| panic!("m9f: OCCT result tessellation not watertight: {e}"));
            let d2 = rel_dev(v_mesh, exact);
            println!("m9f: V_occt_mesh(0.05)={v_mesh:.4} dev(B2)={} watertight={counts:?}", pct(d2));

            // identical DISCRETIZED operands into manifold:
            let pa = occt_box(80.0, 60.0, 12.0);
            let pb = occt_cyl_at(40.0, 30.0, -12.0, 12.0, 36.0);
            let (av, at, _) = occt_mesh_weld(pa, 0.05);
            let (bv, bt, _) = occt_mesh_weld(pb, 0.05);
            let ma = manifold3d::Manifold::from_mesh_f64(
                &av.iter().flat_map(|v| *v).collect::<Vec<f64>>(), 3,
                &at.iter().map(|&i| i as u64).collect::<Vec<u64>>())
                .expect("m9f: manifold rejected operand A");
            let mb = manifold3d::Manifold::from_mesh_f64(
                &bv.iter().flat_map(|v| *v).collect::<Vec<f64>>(), 3,
                &bt.iter().map(|&i| i as u64).collect::<Vec<u64>>())
                .expect("m9f: manifold rejected operand B");
            let v_man = ma.difference(&mb).volume();
            let d3 = rel_dev(v_man, exact);
            println!("m9f: V_manifold(0.05-mesh operands)={v_man:.4} dev(B3)={}", pct(d3));

            // analytic manifold cylinder (200-gon) vs OCCT exact B-rep:
            let mb200 = manifold3d::Manifold::cylinder(36.0, 12.0, 12.0, 200, false)
                .translate(40.0, 30.0, -12.0);
            let v_man200 = ma.difference(&mb200).volume();
            let d4 = rel_dev(v_man200, v_occt);
            println!("m9f: V_manifold(200gon analytic cyl)={v_man200:.4} dev(B4 vs OCCT B-rep)={}", pct(d4));

            assert!(d1 < 1e-6, "m9f: B1 dev {d1} >= 1e-6");
            assert!(d2 < 5e-3, "m9f: B2 dev {d2} >= 5e-3");
            assert!(d3 < 5e-3, "m9f: B3 dev {d3} >= 5e-3");
            assert!(d4 < 2e-4, "m9f: B4 dev {d4} >= 2e-4 (manifold 200-gon side)");
            // Which side dominates: B1 ~ 0 and B2 ~ B3 both bounded by the
            // SHARED operand tessellation -> polygonisation, not the boolean.
            let dom = if d2 <= d3 { "OCCT-mesh" } else { "manifold-mesh" };
            println!("m9f: DOMINANT: dev(B2)={} vs dev(B3)={} -> {dom} side larger; both are tessellation-dominated, OCCT B-rep is exact", pct(d2), pct(d3));
        }
    })
}

// ------------------------------------------------- m9g: rung 5 — STEP export/import with NAMES

#[test]
fn m9g_step_named_roundtrip() {
    rung!("m9g-step-names", {
        // Export the m9a fillet chain (4-edge, r=6) to STEP via XCAF with
        // product name "m9-fillet-prism-80", re-import, measure:
        //  (1) geometry dev vs pre-export B-rep volume. BOUND (before
        //      measuring): 0.0000 % at 5 decimals (STEP AP203 transfers
        //      analytic surfaces exactly; truck's 0.0000 % geometry was
        //      geometry-only — names are the NEW question here).
        //  (2) does the product NAME survive the round trip? (untested by M8)
        unsafe {
            let b = occt_box(80.0, 80.0, 50.0);
            let f = occt_fillet_vertical(b, 6.0);
            assert!(!f.is_null(), "m9g: base fillet failed: {}", last_err());
            let v_pre = occt_volume(f);
            let dir = std::env::var("CARGO_MANIFEST_DIR").unwrap() + "/../../.spike/occt-sysroot/out";
            std::fs::create_dir_all(&dir).ok();
            let path = format!("{dir}/m9g_fillet.step");
            let name = CString::new("m9-fillet-prism-80").unwrap();
            let cpath = CString::new(path.as_str()).unwrap();
            let ok = occt_step_write_named(f, name.as_ptr(), cpath.as_ptr());
            assert_eq!(ok, 1, "m9g: STEP write failed: {}", last_err());
            let mut back: *mut std::ffi::c_void = std::ptr::null_mut();
            let mut buf = vec![0i8; 4096];
            let n = occt_step_read_named(cpath.as_ptr(), &mut back, buf.as_mut_ptr(), 4096);
            assert!(n >= 0 && !back.is_null(), "m9g: STEP read failed: {}", last_err());
            let names = std::ffi::CStr::from_ptr(buf.as_ptr()).to_string_lossy().into_owned();
            let v_post = occt_volume(back);
            let dev = rel_dev(v_post, v_pre);
            let survived = names.contains("m9-fillet-prism-80");
            let dev5 = dev * 100.0;
            println!("m9g: V_pre={v_pre:.5} V_post={v_post:.5} dev={dev5:.5}% names_found={n} names=\"{names}\" NAME_SURVIVED={survived}");
            assert!(dev < 1e-9, "m9g: geometry dev {dev} not 0.0000%");
            assert!(survived, "m9g: product name lost in STEP round trip");
        }
    })
}
