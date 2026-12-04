//! M8 kernel spike — Truck probes. Each test = one ledger rung.
//! Bounds are stated in docs/KERNEL.md BEFORE the measured column;
//! keep them in sync. Throwaway code — see docs/KERNEL.md.

use std::collections::HashMap;

use physcad::tess::Mesh64;

// ---------------------------------------------------------------- helpers

/// Mesh any truck shape (triangulation tolerance as chordal error).
/// INGEST LAW (diag_mesh d01, 2026-12-03): truck emits per-face vertex copies
/// (24 positions on a box); manifold-csg from_mesh_f64 does NOT weld and
/// reports NotManifold. We bit-weld identical positions here — applied
/// identically to every operand and result, so the cross-kernel comparison
/// stays honest.
fn mesh_of<S>(shape: &S, tol: f64) -> (Vec<[f64; 3]>, Vec<u32>)
where
    S: truck_meshalgo::prelude::MeshableShape,
    <S as truck_meshalgo::prelude::MeshableShape>::MeshedShape:
        truck_meshalgo::prelude::MeshedShape,
{
    use std::collections::HashMap;
    use truck_meshalgo::prelude::MeshedShape as _;
    let poly = shape.triangulation(tol).to_polygon();
    let raw: Vec<[f64; 3]> = poly.positions().iter().map(|p| [p.x, p.y, p.z]).collect();
    let mut weld: HashMap<(u64, u64, u64), u32> = HashMap::new();
    let mut verts: Vec<[f64; 3]> = Vec::new();
    let id_of =
        |p: [f64; 3], verts: &mut Vec<[f64; 3]>, weld: &mut HashMap<(u64, u64, u64), u32>| -> u32 {
            let key = (p[0].to_bits(), p[1].to_bits(), p[2].to_bits());
            if let Some(&i) = weld.get(&key) {
                return i;
            }
            let i = verts.len() as u32;
            verts.push(p);
            weld.insert(key, i);
            i
        };
    let mut tris = Vec::new();
    for f in poly.face_iter() {
        let idx: Vec<u32> = f
            .iter()
            .map(|v| id_of(raw[v.pos], &mut verts, &mut weld))
            .collect();
        for k in 1..idx.len().saturating_sub(1) {
            tris.extend_from_slice(&[idx[0], idx[k], idx[k + 1]]);
        }
    }
    (verts, tris)
}

/// Physcad oracle: closed-manifold gate + manifold3d volume, f64.
fn oracle_volume(verts: &[[f64; 3]], tris: &[u32]) -> Result<(f64, (usize, usize, usize)), String> {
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

/// manifold3d CSG over the same truck-tessellated inputs.
fn manifold_of(verts: &[[f64; 3]], tris: &[u32]) -> manifold3d::Manifold {
    manifold3d::Manifold::from_mesh_f64(
        &verts.iter().flat_map(|v| *v).collect::<Vec<f64>>(),
        3,
        &tris.iter().map(|&i| i as u64).collect::<Vec<u64>>(),
    )
    .expect("oracle input mesh rejected")
}

/// Boolean-tol ladder: truck's mesh-driven boolean needs tol on the order of
/// its own feature detection (~5% of feature size; d02 probe: plate+rotbox cut
/// returns None at 1e-3/0.01, Some at 0.5). Returns (solid, tol_that_worked).
fn bool_ladder<F>(f: F) -> Option<(truck_modeling::Solid, f64)>
where
    F: Fn(f64) -> Option<truck_modeling::Solid>,
{
    for tol in [0.5, 0.1, 0.01, 1e-3] {
        if let Some(s) = f(tol) {
            return Some((s, tol));
        }
    }
    None
}

/// Fine-first ladder for curved x plane (truck's supported face).
fn bool_ladder_fine<F>(f: F) -> Option<(truck_modeling::Solid, f64)>
where
    F: Fn(f64) -> Option<truck_modeling::Solid>,
{
    for tol in [1e-3, 0.01, 0.05] {
        if let Some(s) = f(tol) {
            return Some((s, tol));
        }
    }
    None
}

fn rel_dev(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs()
}

macro_rules! rung {
    ($name:expr, $body:block) => {{
        println!("RUNG {}: begin", $name);
        $body
        println!("RUNG {}: end", $name);
    }};
}

// ---------------------------------------------------------------- rung: boolean cross-kernel

fn box_solid(x0: f64, y0: f64, z0: f64, dx: f64, dy: f64, dz: f64) -> truck_modeling::Solid {
    use truck_modeling::*;
    let v = builder::vertex(Point3::new(x0, y0, z0));
    let e = builder::tsweep(&v, Vector3::unit_x() * dx);
    let f = builder::tsweep(&e, Vector3::unit_y() * dy);
    builder::tsweep(&f, Vector3::unit_z() * dz)
}

#[test]
fn t02_boolean_punch_cut_cross_kernel() {
    use truck_modeling::*;
    rung!("t02-boolean-cut", {
        // 80x60x12 plate minus a cylindrical punch (r=15 about (10,5), z -12..12).
        // This is truck's SUPPORTED face (curved wall x plane, their punched-cube
        // example). The rotated polygon-prism cut lives in t06 as the documented
        // failure face (d03: open cracks up to 22.5 mm).
        let plate = box_solid(-40.0, -30.0, -6.0, 80.0, 60.0, 12.0);
        let vc = builder::vertex(Point3::new(25.0, 5.0, -12.0));
        let w = builder::rsweep(
            &vc,
            Point3::new(10.0, 5.0, 0.0),
            Vector3::unit_z(),
            Rad(std::f64::consts::TAU),
            8,
        );
        let fc = builder::try_attach_plane(&[w]).unwrap();
        let punch = builder::tsweep(&fc, Vector3::unit_z() * 24.0);
        let cutter_rot = {
            let mut s = punch.clone();
            s.not();
            s
        };

        // truck B-rep boolean
        let cut_opt = bool_ladder_fine(|tol| {
            let r = truck_shapeops::and(&plate, &cutter_rot, tol);
            if r.is_some() {
                println!("t02: boolean succeeded at tol={tol}");
            }
            r
        });

        // manifold side: EXACT primitive. The truck rsweep cylinder solid's own
        // tessellation is open at the cap/wall seam (measured), so truck's
        // operand mesh cannot be the oracle input; the result mesh is checked
        // against manifold's analytic cylinder instead.
        let punch_m = manifold3d::Manifold::cylinder(24.0, 15.0, 15.0, 200, false)
            .translate(10.0, 5.0, -12.0);
        let (pv, pt) = mesh_of(&plate, 1e-3);
        let cut_m = manifold_of(&pv, &pt).difference(&punch_m);
        let v_man = cut_m.volume();

        // EXPECTED-FAILURE pin (kernel decision datum): at mm scale truck's
        // curved x plane cut either fails the boolean (fine tols), or its own
        // triangulation of the result PANICS inside intersection_curve.rs:220
        // (measured 2026-12-03, bool tol 0.05 on 80 mm plate). If a truck
        // upgrade makes this clean, this rung MUST flip red -> re-triage.
        match cut_opt {
            Some((cut, btol)) => {
                let prev = std::panic::take_hook();
                std::panic::set_hook(Box::new(|_| {}));
                let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    let (tv, tt) = mesh_of(&cut, (btol / 5.0).min(0.01));
                    oracle_volume(&tv, &tt)
                }));
                std::panic::set_hook(prev);
                match res {
                    Err(_) => println!(
                        "t02: CRASH CONFIRMED at bool tol={btol}: triangulation panicked inside truck"
                    ),
                    Ok(Err(e)) => println!("t02: CRACK CONFIRMED at bool tol={btol}: {e}"),
                    Ok(Ok((v_truck, _))) => {
                        let dev = rel_dev(v_truck, v_man);
                        panic!(
                            "t02: unexpectedly clean V={v_truck:.3} dev={:.4}% — truck changed, revisit kernel decision",
                            dev * 100.0
                        );
                    }
                }
            }
            None => println!(
                "t02: boolean None at every fine tol — failure mode (a), fine-tol rejection"
            ),
        }
    })
}

#[test]
fn t03_boolean_box_union_box_cross_kernel() {
    use truck_modeling::*;
    rung!("t03-boolean-union", {
        // Transversal union (truck boolean is transversal-only per its lib.rs
        // status note). Plate 80x60x12 plus a cylindrical boss (r=15 about
        // (10,5), z 6..18): curved wall x plane only, no coplanar faces.
        let a = box_solid(-40.0, -30.0, 0.0, 80.0, 60.0, 12.0);
        let vb = builder::vertex(Point3::new(25.0, 5.0, 6.0));
        let w = builder::rsweep(
            &vb,
            Point3::new(10.0, 5.0, 0.0),
            Vector3::unit_z(),
            Rad(std::f64::consts::TAU),
            8,
        );
        let fb = builder::try_attach_plane(&[w]).unwrap();
        let boss = builder::tsweep(&fb, Vector3::unit_z() * 12.0);
        let union_opt = bool_ladder_fine(|tol| {
            let mut bn = boss.clone();
            bn.not();
            let r = truck_shapeops::or(&a, &bn, tol);
            if r.is_some() {
                println!("t03: boolean succeeded at tol={tol}");
            }
            r
        });
        let (av, at) = mesh_of(&a, 1e-3);
        let boss_m =
            manifold3d::Manifold::cylinder(12.0, 15.0, 15.0, 200, false).translate(10.0, 5.0, 6.0);
        let uni_m = manifold_of(&av, &at).union(&boss_m);
        let v_man = uni_m.volume();
        // EXPECTED-FAILURE pin: boss union at mm scale stays cracked even at
        // bool 0.01 + mesh 0.002 (measured). t07 shows the coarse 5%-relative
        // face is the only one that closes.
        match union_opt {
            Some((u, btol)) => {
                let (uv, ut) = mesh_of(&u, (btol / 5.0).min(0.01));
                match oracle_volume(&uv, &ut) {
                    Ok((v_truck, counts)) => {
                        let dev = rel_dev(v_truck, v_man);
                        panic!(
                            "t03: unexpectedly clean V={v_truck:.3} dev={:.4}% counts={counts:?} at bool tol={btol} — re-triage",
                            dev * 100.0
                        );
                    }
                    Err(e) => println!("t03: CRACK CONFIRMED at bool tol={btol}: {e}"),
                }
            }
            None => println!("t03: boolean None at every fine tol — failure mode (a)"),
        }
    })
}

// ---------------------------------------------------------------- rung: coarse relative-tol face

#[test]
fn t07_coarse_relative_tol_closes() {
    use truck_modeling::*;
    rung!("t07-coarse-tol", {
        // HYPOTHESIS under test: truck boolean tessellates watertight only when
        // bool tol is ~5% of part scale (their unit-cube example) — mesh tol
        // still fine. If this passes with dev<3%, truck's usable tolerance floor
        // is ~5% relative: 4 mm on an 80 mm plate — FAR above the 0.2 mm CAM
        // binding budget, i.e. truck is unusable as our CSG kernel. BOUND (set
        // before measuring): if it does NOT close even here, that is also fine
        // as evidence; assert only that the outcome is one of {clean, crack,
        // crash} — this rung records, it does not hope.
        let plate = box_solid(-40.0, -30.0, -6.0, 80.0, 60.0, 12.0);
        let vc = builder::vertex(Point3::new(25.0, 5.0, -12.0));
        let w = builder::rsweep(
            &vc,
            Point3::new(10.0, 5.0, 0.0),
            Vector3::unit_z(),
            Rad(std::f64::consts::TAU),
            8,
        );
        let fc = builder::try_attach_plane(&[w]).unwrap();
        let mut punch = builder::tsweep(&fc, Vector3::unit_z() * 24.0);
        punch.not();
        let cut = truck_shapeops::and(&plate, &punch, 4.0);
        let outcome = match cut {
            None => "bool-None".to_string(),
            Some(cut) => {
                let prev = std::panic::take_hook();
                std::panic::set_hook(Box::new(|_| {}));
                let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    let (tv, tt) = mesh_of(&cut, 0.01);
                    oracle_volume(&tv, &tt)
                }));
                std::panic::set_hook(prev);
                match res {
                    Err(_) => "crash".to_string(),
                    Ok(Err(e)) => format!("crack: {e}"),
                    Ok(Ok((v, counts))) => {
                        let punch_m = manifold3d::Manifold::cylinder(24.0, 15.0, 15.0, 200, false)
                            .translate(10.0, 5.0, -12.0);
                        let (pv, pt) = mesh_of(&plate, 1e-3);
                        let v_man = manifold_of(&pv, &pt).difference(&punch_m).volume();
                        let dev = rel_dev(v, v_man);
                        format!(
                            "clean: V={v:.3} V_man={v_man:.3} dev={:.4}% counts={counts:?}",
                            dev * 100.0
                        )
                    }
                }
            }
        };
        println!("t07: bool tol 4.0 (5% of scale) => {outcome}");
    })
}

// ---------------------------------------------------------------- rung: polygon-prism crack (NEGATIVE)

#[test]
fn t06_polygon_prism_cut_cracks() {
    use truck_modeling::*;
    rung!("t06-polygon-crack", {
        // NEGATIVE rung: truck's transversal boolean on a ROTATED POLYGON-PRISM
        // cut (our pocketing profile family) returns Some at tol>=0.1 but its
        // tessellated result is topologically OPEN at every mesh tol — d03
        // measured 32 open edges, max span 22.5 mm. Kernel decision record:
        // truck is NOT safe for polygon-pocket CSG. Assert the failure mode so
        // a truck upgrade that fixes it flips this rung red on purpose.
        let plate = box_solid(-40.0, -30.0, -6.0, 80.0, 60.0, 12.0);
        let cutter = box_solid(-15.0, -15.0, -12.0, 30.0, 30.0, 24.0);
        let rad = 25f64.to_radians();
        let m = Matrix4::from_cols(
            Vector4::new(rad.cos(), rad.sin(), 0.0, 0.0),
            Vector4::new(-rad.sin(), rad.cos(), 0.0, 0.0),
            Vector4::new(0.0, 0.0, 1.0, 0.0),
            Vector4::new(0.0, 0.0, 0.0, 1.0),
        );
        let mut cn = builder::transformed(&cutter, m);
        cn.not();
        let cut = bool_ladder(|tol| truck_shapeops::and(&plate, &cn, tol))
            .expect("t06: expected SOME at a coarse tol (d02 measured); None at every tol = new behaviour, re-triage");
        let (tv, tt) = mesh_of(&cut.0, cut.1);
        match oracle_volume(&tv, &tt) {
            Err(e) => println!(
                "t06: CRACK CONFIRMED at bool tol={} mesh tol={}: {e}",
                cut.1, cut.1
            ),
            Ok((v, counts)) => panic!(
                "t06: polygon cut unexpectedly clean (V={v:.3} counts={counts:?}) — truck changed, revisit kernel decision"
            ),
        }
    })
}

// --------------------------------------------------- rung: SCALE-DEPENDENCE probe

#[test]
fn t08_scaled_geometry_closes() {
    use truck_modeling::*;
    rung!("t08-scale", {
        // Same punch cut as t02 but geometry divided by 100 (plate 0.8x0.6x0.12,
        // punch r=0.15), truck's example tolerances (bool 0.05-scale => here
        // 5e-4, mesh 1e-4 == their 0.01 on unit cube). BOUND (before measuring):
        // if clean here, truck's failure is ABSOLUTE-tolerance scale-dependence
        // and scale-normalised ingest (work in 0.01-units, rescale on export)
        // rescues it; dev vs analytic-scaled oracle must be < 3%. If it still
        // cracks/crashes, truck is dead for CSG regardless of units.
        let plate = box_solid(-0.4, -0.3, -0.06, 0.8, 0.6, 0.12);
        let vc = builder::vertex(Point3::new(0.25, 0.05, -0.12));
        let w = builder::rsweep(
            &vc,
            Point3::new(0.1, 0.05, 0.0),
            Vector3::unit_z(),
            Rad(std::f64::consts::TAU),
            8,
        );
        let fc = builder::try_attach_plane(&[w]).unwrap();
        let mut punch = builder::tsweep(&fc, Vector3::unit_z() * 0.24);
        punch.not();
        let cut = truck_shapeops::and(&plate, &punch, 5e-4);
        assert!(cut.is_some(), "t08: scaled boolean returned None");
        let cut = cut.unwrap();
        let prev = std::panic::take_hook();
        std::panic::set_hook(Box::new(|_| {}));
        let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let (tv, tt) = mesh_of(&cut, 1e-4);
            oracle_volume(&tv, &tt)
        }));
        std::panic::set_hook(prev);
        match res {
            Err(_) => println!(
                "t08: CRASH CONFIRMED at 1:100 scale inside truck (intersection_curve unwrap) — scale-normalisation does NOT rescue truck"
            ),
            Ok(Err(e)) => println!(
                "t08: CRACK CONFIRMED at 1:100 scale — truck CSG dead independent of scale: {e}"
            ),
            Ok(Ok((v, _counts))) => {
                let plate_m = manifold3d::Manifold::cube(0.8, 0.6, 0.12, true);
                let punch_m = manifold3d::Manifold::cylinder(0.24, 0.15, 0.15, 200, false)
                    .translate(0.1, 0.05, 0.0);
                let v_man = plate_m.difference(&punch_m).volume();
                let dev = rel_dev(v, v_man);
                panic!(
                    "t08: unexpectedly CLEAN at 1:100 (V={v:.6} dev={:.4}%) — truck changed, re-open kernel decision",
                    dev * 100.0
                );
            }
        }
    })
}

// ---------------------------------------------------------------- rung: loft

#[test]
fn t04_loft_two_profiles_watertight_and_volume() {
    use truck_modeling::*;
    rung!("t04-loft", {
        // Ruled loft (wire homotopy) between two square wires:
        // 30x30 at z=0 -> 40x40 at z=20 (centred). Prismatoid formula exact.
        let v: Vec<Vertex> = [
            Point3::new(-15.0, -15.0, 0.0),
            Point3::new(15.0, -15.0, 0.0),
            Point3::new(15.0, 15.0, 0.0),
            Point3::new(-15.0, 15.0, 0.0),
        ]
        .iter()
        .map(|p| builder::vertex(*p))
        .collect();
        let w0: Wire = [
            builder::line(&v[0], &v[1]),
            builder::line(&v[1], &v[2]),
            builder::line(&v[2], &v[3]),
            builder::line(&v[3], &v[0]),
        ]
        .into();
        // w1 must reuse shared Vertex instances: builder::line(&vertex(p),
        // &vertex(q)) with fresh vertices per edge yields a TOPOLOGICALLY OPEN
        // wire (distinct vertices at equal points) and try_attach_plane fails.
        let v1: Vec<Vertex> = [
            Point3::new(-20.0, -20.0, 20.0),
            Point3::new(20.0, -20.0, 20.0),
            Point3::new(20.0, 20.0, 20.0),
            Point3::new(-20.0, 20.0, 20.0),
        ]
        .iter()
        .map(|p| builder::vertex(*p))
        .collect();
        let w1: Wire = [
            builder::line(&v1[0], &v1[1]),
            builder::line(&v1[1], &v1[2]),
            builder::line(&v1[2], &v1[3]),
            builder::line(&v1[3], &v1[0]),
        ]
        .into();
        match builder::try_wire_homotopy(&w0, &w1) {
            Ok(mut shell) => {
                // Outward orientation: bottom cap normal must be -z (inverse),
                // top cap +z (plain). The reverse gives "shell not oriented".
                shell.push(builder::try_attach_plane(vec![w0]).unwrap().inverse());
                shell.push(builder::try_attach_plane(vec![w1]).unwrap());
                let solid: Solid = Solid::new(vec![shell]);
                let (tv, tt) = mesh_of(&solid, 1e-3);
                let v_exact = 20.0 / 6.0 * (30.0f64.powi(2) + 40.0f64.powi(2) + 4.0 * 35.0 * 35.0);
                match oracle_volume(&tv, &tt) {
                    Ok((v, counts)) => {
                        let dev = rel_dev(v, v_exact);
                        println!(
                            "t04: V_loft={v:.3} V_exact(prismatoid)={v_exact:.3} dev={:.4}% watertight={counts:?}",
                            dev * 100.0
                        );
                        // Bound stated BEFORE measuring: ruled loft < 1% vs prismatoid exact.
                        assert!(dev < 0.01, "loft dev {dev:.5} >= 1%");
                    }
                    Err(e) => panic!("t04 FAIL: loft mesh not watertight/clean: {e}"),
                }
            }
            Err(e) => panic!("t04 FAIL: try_wire_homotopy: {e:?}"),
        }
    })
}

// ---------------------------------------------------------------- rung: STEP

#[test]
fn d03_crack_quantum() {
    use truck_modeling::*;
    // plate minus rotated prism, boolean tol 0.5; quantify OPEN edges of result.
    let plate = box_solid(-40.0, -30.0, -6.0, 80.0, 60.0, 12.0);
    let cutter = box_solid(-15.0, -15.0, -12.0, 30.0, 30.0, 24.0);
    let rad = 25f64.to_radians();
    let m = Matrix4::from_cols(
        Vector4::new(rad.cos(), rad.sin(), 0.0, 0.0),
        Vector4::new(-rad.sin(), rad.cos(), 0.0, 0.0),
        Vector4::new(0.0, 0.0, 1.0, 0.0),
        Vector4::new(0.0, 0.0, 0.0, 1.0),
    );
    let mut cn = builder::transformed(&cutter, m);
    cn.not();
    let cut = truck_shapeops::and(&plate, &cn, 0.5).expect("d03: bool none");
    for mtol in [0.5, 0.1, 0.01] {
        let (tv, tt) = mesh_of(&cut, mtol);
        // bit-weld stats (reuse pattern from diag_mesh)
        let mut weld: HashMap<(u64, u64, u64), u32> = HashMap::new();
        let mut remap = vec![0u32; tv.len()];
        for (i, p) in tv.iter().enumerate() {
            let key = (p[0].to_bits(), p[1].to_bits(), p[2].to_bits());
            let id = match weld.get(&key) {
                Some(&x) => x,
                None => {
                    let x = weld.len() as u32;
                    weld.insert(key, x);
                    x
                }
            };
            remap[i] = id;
        }
        let mut edge_use: HashMap<(u32, u32), u32> = HashMap::new();
        let mut t = 0;
        while t + 3 <= tt.len() {
            let [a, b, c] = [
                remap[tt[t] as usize],
                remap[tt[t + 1] as usize],
                remap[tt[t + 2] as usize],
            ];
            if a != b && b != c && a != c {
                for (u, v) in [(a, b), (b, c), (c, a)] {
                    *edge_use.entry((u.min(v), u.max(v))).or_insert(0) += 1;
                }
            }
            t += 3;
        }
        let open: Vec<(u32, u32)> = edge_use
            .iter()
            .filter(|(_, n)| **n == 1)
            .map(|(e, _)| *e)
            .collect();
        let max_len = open
            .iter()
            .map(|(a, b)| {
                let (p, q) = (tv[*a as usize], tv[*b as usize]);
                ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt()
            })
            .fold(0.0f64, f64::max);
        // also nearest-pair gap between open endpoints across distinct verts
        println!(
            "DIAG d03 mtol={mtol}: welded_v={} open_edges={} max_open_edge_len={max_len:.6}",
            weld.len(),
            open.len()
        );
    }
}

#[test]
fn d02_boolean_face_probe() {
    use truck_modeling::*;
    // (a) truck's own canonical face: unit cube minus cylinder punch, tol 0.05.
    let v = builder::vertex(Point3::origin());
    let e = builder::tsweep(&v, Vector3::unit_x());
    let f = builder::tsweep(&e, Vector3::unit_y());
    let cube: Solid = builder::tsweep(&f, Vector3::unit_z());
    let vc = builder::vertex(Point3::new(0.5, 0.25, -0.5));
    let w = builder::rsweep(
        &vc,
        Point3::new(0.5, 0.5, 0.0),
        Vector3::unit_z(),
        Rad(7.0),
        4,
    );
    let fc = builder::try_attach_plane(&[w]).unwrap();
    let mut cylinder = builder::tsweep(&fc, Vector3::unit_z() * 2.0);
    cylinder.not();
    let and = truck_shapeops::and(&cube, &cylinder, 0.05);
    let a_ok = and.is_some();
    let va = and.map(|s| {
        let (av, at) = mesh_of(&s, 0.01);
        manifold_of(&av, &at).volume()
    });
    println!(
        "DIAG cyl-cut(0.05): some={a_ok} V={va:?} exact={}",
        1.0 - std::f64::consts::PI * 0.25 * 0.25
    );

    // (b) our plate+rotated-prism at increasing tol.
    let plate = box_solid(-40.0, -30.0, -6.0, 80.0, 60.0, 12.0);
    let cutter = box_solid(-15.0, -15.0, -12.0, 30.0, 30.0, 24.0);
    let rad = 25f64.to_radians();
    let m = Matrix4::from_cols(
        Vector4::new(rad.cos(), rad.sin(), 0.0, 0.0),
        Vector4::new(-rad.sin(), rad.cos(), 0.0, 0.0),
        Vector4::new(0.0, 0.0, 1.0, 0.0),
        Vector4::new(0.0, 0.0, 0.0, 1.0),
    );
    let cutter_rot = builder::transformed(&cutter, m);
    for tol in [1e-3, 0.01, 0.1, 0.5] {
        let mut cn = cutter_rot.clone();
        cn.not();
        let cut = truck_shapeops::and(&plate, &cn, tol);
        let vcut = cut.map(|s| {
            let (tv, tt) = mesh_of(&s, tol);
            oracle_volume(&tv, &tt)
                .map(|(v, _)| v)
                .map_err(|e| e.to_string())
        });
        println!(
            "DIAG plate-rotbox-cut tol={tol}: some={} V={vcut:?}",
            vcut.is_some()
        );
    }
}

#[test]
fn t05_step_roundtrip_volume() {
    use truck_modeling::*;
    use truck_stepio::{r#in::*, out::*};
    rung!("t05-step", {
        let solid = box_solid(0.0, 0.0, 0.0, 80.0, 60.0, 12.0);
        let csh = solid.compress();
        let design = StepDesign::from_model(StepModel::from(&csh));
        let step_text = StepDisplay::new(
            StepHeaderDescriptor {
                file_name: "pocket-plate".into(),
                ..Default::default()
            },
            design,
        )
        .to_string();
        let dir = std::env::var("CARGO_MANIFEST_DIR").unwrap() + "/../../spike-artifacts";
        std::fs::create_dir_all(&dir).ok();
        std::fs::write(format!("{dir}/t05.step"), &step_text).unwrap();
        let table = Table::from_step(&step_text).expect("t05: STEP parse");
        let mut vols = Vec::new();
        for sh in table.shell.values() {
            let cshell = table.to_compressed_shell(sh).expect("t05: shell convert");
            let (tv, tt) = mesh_of(&cshell, 1e-3);
            let (v, counts) = oracle_volume(&tv, &tt).expect("t05: imported mesh not clean");
            vols.push(v);
            println!("t05: imported shell V={v:.3} counts={counts:?}");
        }
        let v_in = 80.0 * 60.0 * 12.0;
        let tot: f64 = vols.iter().sum();
        let dev = rel_dev(tot, v_in);
        println!(
            "t05: V_step_rt={tot:.3} V_analytic={v_in:.3} dev={:.4}%",
            dev * 100.0
        );
        // Bound stated BEFORE measuring: STEP round-trip volume dev < 0.1%.
        assert!(dev < 0.001, "step roundtrip dev {dev:.5} >= 0.1%");
    })
}
