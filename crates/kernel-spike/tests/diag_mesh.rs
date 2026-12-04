//! M8 spike diagnostic — why does manifold say NotManifold on truck output?
//! Dumps: position dedup counts, degenerate faces, edge-use histogram.
use std::collections::HashMap;

fn mesh_of<S>(shape: &S, tol: f64) -> (Vec<[f64; 3]>, Vec<u32>)
where
    S: truck_meshalgo::prelude::MeshableShape,
    <S as truck_meshalgo::prelude::MeshableShape>::MeshedShape:
        truck_meshalgo::prelude::MeshedShape,
{
    use truck_meshalgo::prelude::MeshedShape as _;
    let poly = shape.triangulation(tol).to_polygon();
    let verts: Vec<[f64; 3]> = poly.positions().iter().map(|p| [p.x, p.y, p.z]).collect();
    let mut tris = Vec::new();
    for f in poly.face_iter() {
        let idx: Vec<u32> = f.iter().map(|v| v.pos as u32).collect();
        for k in 1..idx.len().saturating_sub(1) {
            tris.extend_from_slice(&[idx[0], idx[k], idx[k + 1]]);
        }
    }
    (verts, tris)
}

fn stats(tag: &str, verts: &[[f64; 3]], tris: &[u32]) {
    // exact-bit weld
    let mut weld: HashMap<(u64, u64, u64), u32> = HashMap::new();
    let mut remap = vec![0u32; verts.len()];
    for (i, v) in verts.iter().enumerate() {
        let key = (v[0].to_bits(), v[1].to_bits(), v[2].to_bits());
        let id = match weld.get(&key) {
            Some(&i) => i,
            None => {
                let i = weld.len() as u32;
                weld.insert(key, i);
                i
            }
        };
        remap[i] = id;
    }
    let mut degenerate = 0usize;
    let mut edge_use: HashMap<(u32, u32), u32> = HashMap::new();
    let mut t = 0usize;
    while t + 3 <= tris.len() {
        let [a, b, c] = [
            remap[tris[t] as usize],
            remap[tris[t + 1] as usize],
            remap[tris[t + 2] as usize],
        ];
        if a == b || b == c || a == c {
            degenerate += 1;
        } else {
            for (u, v) in [(a, b), (b, c), (c, a)] {
                *edge_use.entry((u.min(v), u.max(v))).or_insert(0) += 1;
            }
        }
        t += 3;
    }
    let mut hist = HashMap::<u32, usize>::new();
    for n in edge_use.values() {
        *hist.entry(*n).or_insert(0) += 1;
    }
    println!(
        "DIAG {tag}: raw_pos={} welded_pos={} tris={} degenerate={} edge_use_hist={:?}",
        verts.len(),
        weld.len(),
        tris.len() / 3,
        degenerate,
        hist
    );
}

#[test]
fn d01_plate_box_topology() {
    use truck_modeling::*;
    let v = builder::vertex(Point3::new(-40.0, -30.0, -6.0));
    let e = builder::tsweep(&v, Vector3::unit_x() * 80.0);
    let f = builder::tsweep(&e, Vector3::unit_y() * 60.0);
    let plate: truck_modeling::Solid = builder::tsweep(&f, Vector3::unit_z() * 12.0);
    let (pv, pt) = mesh_of(&plate, 1e-3);
    stats("plate-box", &pv, &pt);

    // d02 in-line: raw vs bit-welded ingest into the oracle kernel.
    let raw = manifold3d::Manifold::from_mesh_f64(
        &pv.iter().flat_map(|v| *v).collect::<Vec<f64>>(),
        3,
        &pt.iter().map(|&i| i as u64).collect::<Vec<u64>>(),
    );
    println!(
        "DIAG ingest-raw: {:?}",
        raw.as_ref().map(|m| m.volume()).map_err(|e| format!("{e}"))
    );

    let mut weld: HashMap<(u64, u64, u64), u32> = HashMap::new();
    let mut wpos: Vec<[f64; 3]> = Vec::new();
    let mut wtri: Vec<u64> = Vec::new();
    for &i in &pt {
        let p = pv[i as usize];
        let key = (p[0].to_bits(), p[1].to_bits(), p[2].to_bits());
        let id = match weld.get(&key) {
            Some(&x) => x,
            None => {
                let x = wpos.len() as u32;
                wpos.push(p);
                weld.insert(key, x);
                x
            }
        };
        wtri.push(id as u64);
    }
    let wel = manifold3d::Manifold::from_mesh_f64(
        &wpos.iter().flat_map(|v| *v).collect::<Vec<f64>>(),
        3,
        &wtri,
    );
    println!(
        "DIAG ingest-welded({}->{}): {:?}",
        pv.len(),
        wpos.len(),
        wel.as_ref().map(|m| m.volume()).map_err(|e| format!("{e}"))
    );
    assert!(wel.is_ok(), "welded truck mesh still rejected");
    let vol = wel.unwrap().volume();
    let exact = 80.0 * 60.0 * 12.0;
    println!("DIAG volume: got {vol:.4} exact {exact:.4}");
    assert!((vol - exact).abs() / exact < 1e-9, "volume dev too big");
}
