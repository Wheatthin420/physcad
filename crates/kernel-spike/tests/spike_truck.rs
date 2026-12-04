//! M8 kernel spike — Truck probes. Each test = one ledger rung.
//! Bounds are stated in docs/KERNEL.md BEFORE the measured column;
//! keep them in sync. Throwaway code — see docs/KERNEL.md.

use physcad::tess::Mesh64;

// ---------------------------------------------------------------- helpers

/// Mesh any truck shape (triangulation tolerance as chordal error).
fn mesh_of<S>(shape: &S, tol: f64) -> (Vec<[f64; 3]>, Vec<u32>)
where
    S: truck_meshalgo::prelude::MeshableShape,
    <S as truck_meshalgo::prelude::MeshableShape>::MeshedShape:
        truck_meshalgo::prelude::MeshedShape,
{
    use truck_meshalgo::prelude::MeshedShape as _;
    let poly = shape.triangulation(tol).to_polygon();
    let verts: Vec<[f64; 3]> = poly
        .positions()
        .iter()
        .map(|p| [p.x, p.y, p.z])
        .collect();
    let mut tris = Vec::new();
    for f in poly.face_iter() {
        let idx: Vec<u32> = f.iter().map(|v| v.pos as u32).collect();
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

fn box_solid(
    x0: f64,
    y0: f64,
    z0: f64,
    dx: f64,
    dy: f64,
    dz: f64,
) -> truck_modeling::Solid {
    use truck_modeling::*;
    let v = builder::vertex(Point3::new(x0, y0, z0));
    let e = builder::tsweep(&v, Vector3::unit_x() * dx);
    let f = builder::tsweep(&e, Vector3::unit_y() * dy);
    builder::tsweep(&f, Vector3::unit_z() * dz)
}

#[test]
fn t02_boolean_box_minus_box_cross_kernel() {
    use truck_modeling::*;
    rung!("t02-boolean-cut", {
        // Inputs: 80x60x12 plate centred z, minus 30x30x24 prism rotated 25deg (z).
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

        // truck B-rep boolean
        let mut cutter_neg = cutter_rot.clone();
        cutter_neg.not();
        let cut_opt = truck_shapeops::and(&plate, &cutter_neg, 1e-3);

        // manifold3d over the SAME tessellated operands
        let (pv, pt) = mesh_of(&plate, 1e-3);
        let (cv, ct) = mesh_of(&cutter_rot, 1e-3);
        let cut_m = manifold_of(&pv, &pt).difference(&manifold_of(&cv, &ct));
        let v_man = cut_m.volume();

        match cut_opt {
            Some(cut) => {
                let (tv, tt) = mesh_of(&cut, 1e-3);
                match oracle_volume(&tv, &tt) {
                    Ok((v_truck, counts)) => {
                        let dev = rel_dev(v_truck, v_man);
                        println!(
                            "t02: V_truck={v_truck:.3} V_manifold={v_man:.3} dev={:.4}% watertight={counts:?}",
                            dev * 100.0
                        );
                        // Bound stated BEFORE measuring (KERNEL.md): cross-kernel < 3%.
                        assert!(dev < 0.03, "cross-kernel dev {dev:.5} >= 3%");
                    }
                    Err(e) => panic!("t02 FAIL: truck result mesh not oracle-clean: {e}"),
                }
            }
            None => panic!("t02 FAIL: truck_shapeops::and returned None (boolean failed)"),
        }
    })
}

#[test]
fn t03_boolean_box_union_box_cross_kernel() {
    use truck_modeling::*;
    rung!("t03-boolean-union", {
        let a = box_solid(0.0, 0.0, 0.0, 40.0, 40.0, 10.0);
        let b = box_solid(20.0, 20.0, 0.0, 40.0, 40.0, 10.0);
        let b_neg = {
            let mut x = b.clone();
            x.not();
            x
        };
        let union_opt = truck_shapeops::or(&a, &b_neg, 1e-3);
        let (av, at) = mesh_of(&a, 1e-3);
        let (bv, bt) = mesh_of(&b, 1e-3);
        let uni_m = manifold_of(&av, &at).union(&manifold_of(&bv, &bt));
        let v_man = uni_m.volume();
        match union_opt {
            Some(u) => {
                let (uv, ut) = mesh_of(&u, 1e-3);
                match oracle_volume(&uv, &ut) {
                    Ok((v_truck, counts)) => {
                        let dev = rel_dev(v_truck, v_man);
                        println!(
                            "t03: V_truck={v_truck:.3} V_manifold={v_man:.3} dev={:.4}% watertight={counts:?}",
                            dev * 100.0
                        );
                        assert!(dev < 0.03, "cross-kernel dev {dev:.5} >= 3%");
                    }
                    Err(e) => panic!("t03 FAIL: union mesh not oracle-clean: {e}"),
                }
            }
            None => panic!("t03 FAIL: truck_shapeops::or returned None (boolean failed)"),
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
        let w1: Wire = [
            builder::line(
                &builder::vertex(Point3::new(-20.0, -20.0, 20.0)),
                &builder::vertex(Point3::new(20.0, -20.0, 20.0)),
            ),
            builder::line(
                &builder::vertex(Point3::new(20.0, -20.0, 20.0)),
                &builder::vertex(Point3::new(20.0, 20.0, 20.0)),
            ),
            builder::line(
                &builder::vertex(Point3::new(20.0, 20.0, 20.0)),
                &builder::vertex(Point3::new(-20.0, 20.0, 20.0)),
            ),
            builder::line(
                &builder::vertex(Point3::new(-20.0, 20.0, 20.0)),
                &builder::vertex(Point3::new(-20.0, -20.0, 20.0)),
            ),
        ]
        .into();
        match builder::try_wire_homotopy(&w0, &w1) {
            Ok(mut shell) => {
                shell.push(builder::try_attach_plane(vec![w0]).unwrap());
                shell.push(builder::try_attach_plane(vec![w1]).unwrap().inverse());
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
fn t05_step_roundtrip_volume() {
    use truck_modeling::*;
    use truck_stepio::{out::*, r#in::*};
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
        println!("t05: V_step_rt={tot:.3} V_analytic={v_in:.3} dev={:.4}%", dev * 100.0);
        // Bound stated BEFORE measuring: STEP round-trip volume dev < 0.1%.
        assert!(dev < 0.001, "step roundtrip dev {dev:.5} >= 0.1%");
    })
}
