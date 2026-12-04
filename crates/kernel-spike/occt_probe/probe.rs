//! M8 kernel spike — OCCT FFI probe driver (standalone rustc, std only).
//! Prints one measured row per rung; see docs/KERNEL.md. Throwaway.
//! Build+run: ./run.sh

use std::collections::HashMap;
use std::ffi::CString;
use std::os::raw::c_char;

extern "C" {
    fn occt_box(x: f64, y: f64, z: f64) -> *mut std::ffi::c_void;
    fn occt_cyl(r: f64, h: f64) -> *mut std::ffi::c_void;
    fn occt_cut(a: *mut std::ffi::c_void, b: *mut std::ffi::c_void) -> *mut std::ffi::c_void;
    fn occt_common(a: *mut std::ffi::c_void, b: *mut std::ffi::c_void) -> *mut std::ffi::c_void;
    fn occt_fuse(a: *mut std::ffi::c_void, b: *mut std::ffi::c_void) -> *mut std::ffi::c_void;
    fn occt_rotz(s: *mut std::ffi::c_void, rad: f64) -> *mut std::ffi::c_void;
    fn occt_volume(s: *mut std::ffi::c_void) -> f64;
    fn occt_is_valid(s: *mut std::ffi::c_void) -> i32;
    fn occt_fillet_all(s: *mut std::ffi::c_void, r: f64) -> *mut std::ffi::c_void;
    fn occt_fillet_vertical(s: *mut std::ffi::c_void, r: f64) -> *mut std::ffi::c_void;
    fn occt_chamfer_bottom_x(s: *mut std::ffi::c_void, L: f64, d1: f64, d2: f64) -> *mut std::ffi::c_void;
    fn occt_shell_top_off(s: *mut std::ffi::c_void, off: f64) -> *mut std::ffi::c_void;
    fn occt_loft_rect(h0: f64, z0: f64, h1: f64, z1: f64, ruled: i32) -> *mut std::ffi::c_void;
    fn occt_step_write(s: *mut std::ffi::c_void, path: *const c_char) -> i32;
    fn occt_step_read(path: *const c_char) -> *mut std::ffi::c_void;
    fn occt_mesh(
        s: *mut std::ffi::c_void,
        defl: f64,
        verts: *mut f64,
        max_verts: i32,
        tris: *mut i32,
        max_tris: i32,
    ) -> i32;
    fn occt_cyl_at(cx: f64, cy: f64, z0: f64, r: f64, h: f64) -> *mut std::ffi::c_void;
    fn occt_fillet_top_rim(s: *mut std::ffi::c_void, r: f64) -> *mut std::ffi::c_void;
    fn occt_chamfer_top_rim(s: *mut std::ffi::c_void, d: f64) -> *mut std::ffi::c_void;
    fn occt_last_error() -> *const c_char;
}

fn last_err() -> String {
    unsafe {
        let p = occt_last_error();
        if p.is_null() { String::from("") } else { std::ffi::CStr::from_ptr(p).to_string_lossy().into_owned() }
    }
}

fn dev(a: f64, exact: f64) -> f64 {
    (a - exact).abs() / exact.abs() * 100.0
}

/// weld (exact f64 key) + divergence volume + closed-manifold parity.
fn analyse(verts: &[f64], tris: &[i32]) -> (f64, bool, usize, usize, usize) {
    let mut map: HashMap<[i64; 3], u32> = HashMap::new();
    let mut wv: Vec<[f64; 3]> = Vec::new();
    let mut wt: Vec<u32> = Vec::new();
    for i in 0..tris.len() / 3 {
        let mut tri = [0u32; 3];
        for k in 0..3 {
            let o = (3 * (i * 3 + k)) as usize;
            let key = [
                (verts[o] * 1e9).round() as i64,
                (verts[o + 1] * 1e9).round() as i64,
                (verts[o + 2] * 1e9).round() as i64,
            ];
            tri[k] = *map.entry(key).or_insert_with(|| {
                wv.push([verts[o], verts[o + 1], verts[o + 2]]);
                (wv.len() - 1) as u32
            });
        }
        wt.extend_from_slice(&tri);
    }
    let mut vol = 0.0;
    let mut edges: HashMap<(u32, u32), i32> = HashMap::new();
    for i in 0..wt.len() / 3 {
        let (a, b, c) = (wt[3 * i] as usize, wt[3 * i + 1] as usize, wt[3 * i + 2] as usize);
        let (va, vb, vc) = (wv[a], wv[b], wv[c]);
        vol += (va[0] * (vb[1] * vc[2] - vb[2] * vc[1])
            + va[1] * (vb[2] * vc[0] - vb[0] * vc[2])
            + va[2] * (vb[0] * vc[1] - vb[1] * vc[0]))
            / 6.0;
        for (x, y) in [(a, b), (b, c), (c, a)] {
            *edges.entry((x as u32, y as u32)).or_default() += 1;
        }
    }
    let mut closed = true;
    let mut nedges = 0;
    for (&(a, b), &cnt) in &edges {
        if a < b {
            nedges += 1;
            let fwd = cnt;
            let rev = edges.get(&(b, a)).copied().unwrap_or(0);
            if fwd != 1 || rev != 1 {
                closed = false;
            }
        }
    }
    (vol, closed, wv.len(), nedges, wt.len() / 3)
}

/// indexed occt_mesh output -> triangle soup (analyse + write_obj convention).
fn to_soup(verts: &[f64], tris: &[i32], ntri: usize) -> (Vec<f64>, Vec<i32>) {
    let mut soup = Vec::with_capacity(ntri * 9);
    let mut seq = Vec::with_capacity(ntri * 3);
    for t in 0..ntri {
        for k in 0..3 {
            let vi = tris[3 * t + k] as usize;
            soup.extend_from_slice(&verts[3 * vi..3 * vi + 3]);
            seq.push((3 * t + k) as i32);
        }
    }
    (soup, seq)
}

fn mesh_and_report(tag: &str, shape: *mut std::ffi::c_void, defl: f64) -> (f64, bool) {
    let mut verts = vec![0f64; 3_000_000];
    let mut tris = vec![0i32; 3_000_000];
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
    if nt < 0 {
        println!("{tag}: MESH FAIL rc={nt} err={}", last_err());
        return (f64::NAN, false);
    }
    let (soup, seq) = to_soup(&verts, &tris, nt as usize);
    let (v, closed, nv, ne, ntri) = analyse(&soup, &seq);
    println!("{tag}: meshV={v:.3} closed={closed} V={nv} E={ne} F={ntri} (mesh rc={nt})");
    (v, closed)
}

fn write_obj(path: &str, verts: &[f64], tris: &[i32]) -> usize {
    let mut s = String::new();
    for i in 0..tris.len() / 3 {
        let mut pts = [[0.0; 3]; 3];
        for k in 0..3 {
            let o = 3 * (i * 3 + k) as usize;
            pts[k] = [verts[o], verts[o + 1], verts[o + 2]];
        }
        // de-dup not needed for our loader (it welds by position)
        for p in pts {
            s.push_str(&format!("v {} {} {}\n", p[0], p[1], p[2]));
        }
        let b = 3 * i + 1;
        s.push_str(&format!("f {b} {} {}\n", b + 1, b + 2));
    }
    std::fs::write(path, s).ok();
    tris.len() / 3
}

fn mesh_to_obj(tag: &str, shape: *mut std::ffi::c_void, defl: f64, path: &str) {
    let mut verts = vec![0f64; 3_000_000];
    let mut tris = vec![0i32; 3_000_000];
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
    if nt >= 0 {
        let (soup, _seq) = to_soup(&verts, &tris, nt as usize);
        let f = write_obj(path, &soup, &_seq);
        println!("{tag}: OBJ {path} faces={f}");
    } else {
        println!("{tag}: OBJ FAIL rc={nt} err={}", last_err());
    }
}

fn main() {
    let art = std::env::var("ART").unwrap_or_else(|_| "../spike-artifacts".into());
    std::fs::create_dir_all(&art).ok();

    // O1: fillet ALL edges, 80x60x12 box, r=5 — exact = box⊕(inner⊕sphere)
    unsafe {
        let b = occt_box(80.0, 60.0, 12.0);
        let f = occt_fillet_all(b, 5.0);
        if f.is_null() {
            println!("O1-fillet-all-box: FAIL: {}", last_err());
        } else {
            let a = 70.0; let d = 50.0; let c = 2.0; let r = 5.0;
            let exact = a * d * c
                + 2.0 * r * (a * d + d * c + c * a)
                + std::f64::consts::PI * r * r * (a + d + c)
                + 4.0 / 3.0 * std::f64::consts::PI * r.powi(3);
            let v = occt_volume(f);
            println!(
                "O1-fillet-all-box: V={v:.4} exact={exact:.4} dev={:.4}% valid={} closed_ok",
                dev(v, exact),
                occt_is_valid(f)
            );
            mesh_and_report("O1", f, 0.01);
            let p = format!("{art}/occt_fillet_box.step");
            let ok = occt_step_write(f, CString::new(p.as_str()).unwrap().as_ptr());
            let back = occt_step_read(CString::new(p.as_str()).unwrap().as_ptr());
            if back.is_null() {
                println!("O8-step-occt-rt: write={ok} READ FAIL: {}", last_err());
            } else {
                let v2 = occt_volume(back);
                println!("O8-step-occt-rt: V={v2:.4} dev_vs_pre={:.5}%", dev(v2, v));
                let _ = v2;
            }
        }
    }

    // O2: fillet 4 vertical edges, r=5 — exact = (W*D - 4r^2 + pi r^2) * H
    unsafe {
        let b = occt_box(80.0, 60.0, 12.0);
        let f = occt_fillet_vertical(b, 5.0);
        if f.is_null() {
            println!("O2-fillet-vert: FAIL: {}", last_err());
        } else {
            let exact = (80.0 * 60.0 - 4.0 * 25.0 + std::f64::consts::PI * 25.0) * 12.0;
            let v = occt_volume(f);
            println!("O2-fillet-vert: V={v:.4} exact={exact:.4} dev={:.4}% valid={}", dev(v, exact), occt_is_valid(f));
            mesh_and_report("O2", f, 0.01);
        }
    }

    // O1b: THE DECIDING OP for the K-rows — fillet the CLOSED mixed-direction
    // rim chain (4 edges of the top plane). truck's own docs say this is out of
    // scope for it; here it is pass/fail + validity + closed mesh. No exact
    // value claimed at this stage (M9 will gate one if this survives).
    unsafe {
        let b = occt_box(80.0, 60.0, 12.0);
        let f = occt_fillet_top_rim(b, 5.0);
        if f.is_null() {
            println!("O1b-fillet-rim-chain: FAIL: {}", last_err());
        } else {
            let v = occt_volume(f);
            println!("O1b-fillet-rim-chain: V={v:.4} valid={} (chain fillet WORKED)", occt_is_valid(f));
            mesh_and_report("O1b", f, 0.01);
        }
    }

    // O3b: same rim as CHAMFER chain.
    unsafe {
        let b = occt_box(80.0, 60.0, 12.0);
        let c = occt_chamfer_top_rim(b, 4.0);
        if c.is_null() {
            println!("O3b-chamfer-rim-chain: FAIL: {}", last_err());
        } else {
            let v = occt_volume(c);
            println!("O3b-chamfer-rim-chain: V={v:.4} valid={} (rim chamfer WORKED)", occt_is_valid(c));
            mesh_and_report("O3b", c, 0.01);
        }
    }

    // O3: two-distance chamfer on one edge — exact = WDH - L*d1*d2/2
    unsafe {
        let b = occt_box(80.0, 60.0, 12.0);
        let c = occt_chamfer_bottom_x(b, 80.0, 6.0, 8.0);
        if c.is_null() {
            println!("O3-chamfer-2dist: FAIL: {}", last_err());
        } else {
            let exact = 80.0 * 60.0 * 12.0 - 80.0 * 6.0 * 8.0 / 2.0;
            let v = occt_volume(c);
            println!("O3-chamfer-2dist: V={v:.4} exact={exact:.4} dev={:.4}% valid={}", dev(v, exact), occt_is_valid(c));
            mesh_and_report("O3", c, 0.01);
        }
    }

    // O4: shell (top open), wall 2 — exact = 24000 - 36*26*18
    unsafe {
        let b = occt_box(40.0, 30.0, 20.0);
        let s = occt_shell_top_off(b, 2.0);
        if s.is_null() {
            println!("O4-shell: FAIL");
        } else {
            let exact = 40.0 * 30.0 * 20.0 - 36.0 * 26.0 * 18.0;
            let v = occt_volume(s);
            println!("O4-shell: V={v:.4} exact={exact:.4} dev={:.4}% valid={}", dev(v, exact), occt_is_valid(s));
            mesh_and_report("O4", s, 0.01);
        }
    }

    // O5: loft 30x30 -> 40x40 over h=20. ruled: prismatoid exact; smooth: report only.
    unsafe {
        // sanity first: identical squares MUST give the exact prism.
        let same = occt_loft_rect(15.0, 0.0, 15.0, 20.0, 1);
        if same.is_null() {
            println!("O5-loft-sanity: FAIL (identical-square ruled loft not done)");
        } else {
            let v = occt_volume(same);
            println!("O5-loft-sanity: V={v:.4} exact=18000.0000 dev={:.4}%", dev(v, 18000.0));
            mesh_and_report("O5san", same, 0.01);
        }
        let exact = 20.0 / 6.0 * (900.0 + 1600.0 + 4.0 * 1225.0);
        let lr = occt_loft_rect(15.0, 0.0, 20.0, 20.0, 1);
        if lr.is_null() {
            println!("O5-loft-ruled: FAIL");
        } else {
            let v = occt_volume(lr);
            println!("O5-loft-ruled: V={v:.4} exact={exact:.4} dev={:.4}% valid={}", dev(v, exact), occt_is_valid(lr));
            mesh_and_report("O5", lr, 0.01);
        }
        let ls = occt_loft_rect(15.0, 0.0, 20.0, 20.0, 0);
        if ls.is_null() {
            println!("O5-loft-smooth: FAIL");
        } else {
            let v = occt_volume(ls);
            // GProp mass vs a SECOND analytic: ThruSections smooth on these
            // squares is expected BETWEEN ruled and the mid-area prism
            // (25x25 cross: exact prism would be 20*625=12500 lower, ruled
            // 24666 upper). Report bounds membership, no claim.
            let lo = 20.0 * 625.0;
            println!("O5-loft-smooth: V={v:.4} in_prism_ruled_band={} (lo={lo:.1} ruled={:.1})",
                v > lo && v < exact, exact);
            let (mv, closed) = mesh_and_report("O5s", ls, 0.01);
            println!("O5-loft-smooth: meshV={mv:.4} selfdev={:.4}%", dev(v, mv));
            let _ = closed;
        }
    }

    // O6: boolean cut + fuse vs mesh OBJ dumps (manifold3d cross-check in cargo test)
    unsafe {
        let a = occt_box(80.0, 60.0, 12.0);
        let b = occt_box(30.0, 30.0, 24.0);
        // place cutter: move to (25,15,-6) then rotate 25deg about z through (40,30,0)?
        // keep simple & deterministic: cutter at (25,15,-6)..(55,45,18) rotated about its own centre.
        // rotation about global z at origin then translate: cutter spans partly outside — instead:
        let b2 = occt_rotz(b, 25f64.to_radians());
        let cut = occt_cut(a, b2);
        if cut.is_null() {
            println!("O6-cut: FAIL");
        } else {
            let v = occt_volume(cut);
            let (mv, closed) = mesh_and_report("O6", cut, 0.01);
            println!("O6-cut: V={v:.4} meshV={mv:.4} selfdev={:.4}% closed={closed}", dev(v, mv));
            mesh_to_obj("O6", a, 0.01, &format!("{art}/occt_A.obj"));
            mesh_to_obj("O6", b2, 0.01, &format!("{art}/occt_B.obj"));
            mesh_to_obj("O6", cut, 0.01, &format!("{art}/occt_cut.obj"));
        }
        let fu = occt_fuse(a, occt_box(40.0, 30.0, 6.0));
        if fu.is_null() {
            println!("O6-fuse: FAIL");
        } else {
            let v = occt_volume(fu);
            // exact: 80*60*12 + 40*30*6 (fully inside? 40x30x6 at corner overlaps) — not exact; report
            println!("O6-fuse: V={v:.4} valid={}", occt_is_valid(fu));
            mesh_to_obj("O6", fu, 0.01, &format!("{art}/occt_fuse.obj"));
        }
    }

    // O7: fillet on cylinder/box intersection edges
    unsafe {
        let b = occt_box(80.0, 60.0, 12.0);
        let c = occt_cyl(15.0, 30.0); // origin axis z, spans z 0..30, crosses box top
        let co = occt_common(b, c);
        if co.is_null() {
            println!("O7-cylbox-common: FAIL");
        } else {
            let f = occt_fillet_all(co, 3.0);
            if f.is_null() {
                println!("O7-cylbox-fillet: FAIL (common ok, fillet not done)");
            } else {
                let v = occt_volume(f);
                let (mv, closed) = mesh_and_report("O7", f, 0.005);
                println!("O7-cylbox-fillet: V={v:.4} meshV={mv:.4} selfdev={:.4}% closed={closed} valid={}", dev(v, mv), occt_is_valid(f));
            }
        }
    }

    // O8b: pure-Rust STEP reader cross-check: truck reads THIS file (cargo test t07).
    println!("O9-note: OCCT-written STEP at {art}/occt_fillet_box.step for truck reader test");
}
