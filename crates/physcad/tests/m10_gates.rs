// PHYSCAD-M10 gates: construction planes/axes, mirror, rectangular and
// circular patterns — engine semantics first, file grammar on top.
// Volume math and named-face centroids are the arbiters, not string checks.
use physcad::csg;
use physcad::timeline::{AxisDef, FeatureId, GeoNode, PlaneDef, Timeline};

const B10: GeoNode = GeoNode::Box {
    w: 10.0,
    h: 10.0,
    d: 10.0,
};

fn cplane(n: [f64; 3], p: [f64; 3]) -> GeoNode {
    GeoNode::CPlane {
        plane: PlaneDef::PointNormal { p, n },
    }
}

fn caxis(a: [f64; 3], b: [f64; 3]) -> GeoNode {
    GeoNode::CAxis {
        axis: AxisDef::TwoPoints { a, b },
    }
}

/// A: construction features are timeline citizens (ids, names, order)
/// but never solids: they never become the root, and booleans/moves that
/// try to consume one get an error naming the construction feature.
#[test]
fn construction_never_root_and_rejected_as_boolean_operand() {
    let mut t = Timeline::default();
    let plate = t.push("plate", B10).unwrap();
    let sym = t
        .push("sym", cplane([1.0, 0.0, 0.0], [0.0, 0.0, 0.0]))
        .unwrap();
    assert_eq!(
        t.root(),
        Some(plate),
        "trailing cplane must not be the root"
    );
    t.push("bad", GeoNode::Union { a: plate, b: sym }).unwrap();
    let e = csg::evaluate(&t).expect_err("union with construction must fail");
    assert!(e.0.contains("construction geometry"), "{e}");
    assert!(e.0.contains("sym"), "error must name the operand: {e}");

    // same for move
    let mut t2 = Timeline::default();
    let spin = t2
        .push("spin", caxis([0.0, 0.0, 0.0], [0.0, 1.0, 0.0]))
        .unwrap();
    t2.push("plate", B10).unwrap();
    t2.push(
        "bad_move",
        GeoNode::Move {
            node: spin,
            x: 1.0,
            y: 0.0,
            z: 0.0,
        },
    )
    .unwrap();
    let e = csg::evaluate(&t2).expect_err("move of construction must fail");
    assert!(e.0.contains("construction geometry"), "{e}");
    // and the model still evaluates fine once the bad node is suppressed
    t2.set_suppressed(FeatureId(3), true).unwrap();
    let s = csg::evaluate(&t2).expect("solid-only evaluation");
    assert!((s.volume_mm3 - 1000.0).abs() < 1e-9);
}

/// B: mirror through a cplane — touching-box mirror merges into one
/// exact 2x-volume box (union-vs-merge semantics on a symmetric part),
/// the mirrored mesh passed the closed-manifold audit inside evaluate
/// (any winding bug fails loudly there), and mirrored faces keep the
/// ORIGINAL feature's keys as deterministic `#k` components.
#[test]
fn gate_mirror_touching_boxes_exact_double() {
    let mut t = Timeline::default();
    let cube = t.push("cube", B10).unwrap(); // F1: 10^3 centered
    let right = t
        .push(
            "right",
            GeoNode::Move {
                node: cube,
                x: 5.0,
                y: 0.0,
                z: 0.0,
            },
        ) // x in [0,10]
        .unwrap();
    let sym = t
        .push("sym", cplane([1.0, 0.0, 0.0], [0.0, 0.0, 0.0]))
        .unwrap();
    let left = t
        .push(
            "left",
            GeoNode::Mirror {
                node: right,
                plane: sym,
            },
        ) // x in [-10,0]
        .unwrap();
    t.push("pair", GeoNode::Union { a: right, b: left })
        .unwrap();
    let s = csg::evaluate(&t).expect("mirror must evaluate");
    assert!((s.volume_mm3 - 2000.0).abs() < 1e-9, "exact double volume");
    assert_eq!(s.genus, 0, "touching boxes merge into one box");

    // The mirror mints no names: both halves answer to the cube F1.
    // The seam plane x=0 (face:-x) is consumed (FM-1); face:+x resolves
    // to two disconnected components sorted by centroid (FM-2), while
    // the top/bottom/side walls JOIN across the merge seam into single
    // connected faces — components follow mesh connectivity, not
    // feature bookkeeping.
    let keys: Vec<&str> = s.faces.iter().map(|f| f.key.as_str()).collect();
    assert!(
        !keys.iter().any(|k| k.contains("face:-x")),
        "seam faces must be consumed: {keys:?}"
    );
    assert_eq!(
        keys,
        vec![
            "F1:face:+x#0",
            "F1:face:+x#1",
            "F1:face:+y",
            "F1:face:+z",
            "F1:face:-y",
            "F1:face:-z",
        ]
    );
    assert!(!keys.iter().any(|k| k.contains("unmatched")));
    let plus_x = s.face("F1:face:+x").expect("first +x component");
    assert!(
        (plus_x.centroid[0] + 10.0).abs() < 1e-9,
        "component #0 is the mirrored side: {:?}",
        plus_x.centroid
    );
}

/// B: mirror of a BOOLEAN TOOL — a second bore is the mirror image of
/// the first; the cut's walls answer to the tool feature with two
/// components at exactly mirrored centroids, and the through-cut volume
/// is the exact-polyhedral double bore.
#[test]
fn gate_mirror_bore_tool_walls_are_components_of_the_tool_key() {
    let mut t = Timeline::default();
    t.push(
        "plate",
        GeoNode::Box {
            w: 40.0,
            h: 10.0,
            d: 20.0,
        },
    )
    .unwrap();
    let bore = t
        .push(
            "bore",
            GeoNode::Cylinder {
                r: 3.0,
                h: 14.0,
                segs: 64,
            },
        )
        .unwrap();
    let bore_r = t
        .push(
            "bore_r",
            GeoNode::Move {
                node: bore,
                x: 10.0,
                y: 0.0,
                z: 0.0,
            },
        )
        .unwrap();
    let sym = t
        .push("sym", cplane([1.0, 0.0, 0.0], [0.0, 0.0, 0.0]))
        .unwrap();
    let bore_l = t
        .push(
            "bore_l",
            GeoNode::Mirror {
                node: bore_r,
                plane: sym,
            },
        )
        .unwrap();
    let bores = t
        .push(
            "bores",
            GeoNode::Union {
                a: bore_r,
                b: bore_l,
            },
        )
        .unwrap();
    t.push(
        "part",
        GeoNode::Cut {
            a: FeatureId(1),
            b: bores,
        },
    )
    .unwrap();
    let s = csg::evaluate(&t).expect("mirrored bores must cut");
    const TAU: f64 = std::f64::consts::TAU;
    let a64 = 0.5 * 64.0 * 9.0 * (TAU / 64.0).sin(); // 64-gon area, r=3
    let expect = 40.0 * 10.0 * 20.0 - 2.0 * a64 * 10.0;
    assert!(
        (s.volume_mm3 - expect).abs() < 1e-6,
        "exact double through-bore: got {:.9} expect {:.9}",
        s.volume_mm3,
        expect
    );
    assert_eq!(s.genus, 2, "two through-bores");
    // Walls: one logical key F2:wall:cyl, two components at x = -/+ 10
    // (centroid-sorted), and the mirrored cap faces consumed by the cut.
    let walls: Vec<_> = s
        .faces
        .iter()
        .filter(|f| f.key.starts_with("F2:wall:cyl"))
        .collect();
    assert_eq!(walls.len(), 2, "one component per bore: {:?}", s.faces);
    assert!((walls[0].centroid[0] + 10.0).abs() < 1e-9);
    assert!((walls[1].centroid[0] - 10.0).abs() < 1e-9);
    assert!(!s.faces.iter().any(|f| f.key.contains("unmatched")));
}

/// B: mirror over a sketch CLINE — the cline's vertical plane through
/// the extruded half-plate doubles it into an exact full prism, walls
/// split into mirrored components, and the caps that lie across the
/// mirror plane merge back into single faces.
#[test]
fn gate_mirror_over_sketch_cline_doubles_prism_exactly() {
    use physcad::sketch::{Entity, Sketch};
    let mut sk = Sketch::new("half");
    for (n, x, y) in [
        ("p0", 0.0, 0.0),
        ("p1", 10.0, 0.0),
        ("p2", 10.0, 10.0),
        ("p3", 0.0, 10.0),
        ("c0", -2.0, 0.0),
        ("c1", 12.0, 0.0),
    ] {
        sk.add_entity(n, Entity::Point { x, y }).unwrap();
    }
    for (i, (n, a, b)) in [
        ("bottom", "p0", "p1"),
        ("right", "p1", "p2"),
        ("top", "p2", "p3"),
        ("left", "p3", "p0"),
    ]
    .into_iter()
    .enumerate()
    {
        let _ = i;
        let ai = sk.entity_index(a).unwrap();
        let bi = sk.entity_index(b).unwrap();
        sk.add_entity(n, Entity::Line { a: ai, b: bi }).unwrap();
    }
    let c0 = sk.entity_index("c0").unwrap();
    let c1 = sk.entity_index("c1").unwrap();
    sk.add_entity("cl", Entity::Construction { a: c0, b: c1 })
        .unwrap();
    for (n, p, x, y) in [
        ("f0", "p0", 0.0, 0.0),
        ("f1", "p1", 10.0, 0.0),
        ("f2", "p2", 10.0, 10.0),
        ("f3", "p3", 0.0, 10.0),
    ] {
        let pi = sk.entity_index(p).unwrap();
        sk.add_constraint(n, physcad::sketch::Constraint::Fix { p: pi, x, y })
            .unwrap();
    }

    let mut t = Timeline::default();
    let half = t
        .push(
            "half",
            GeoNode::Extrude {
                sketch: "half".into(),
                height: 5.0,
                offset: 0.0,
                profile_segs: 0,
            },
        )
        .unwrap();
    let vp = t
        .push(
            "vp",
            GeoNode::CPlane {
                plane: PlaneDef::SketchCline {
                    sketch: "half".into(),
                    cline: "cl".into(),
                },
            },
        )
        .unwrap();
    let mir = t
        .push(
            "mir",
            GeoNode::Mirror {
                node: half,
                plane: vp,
            },
        )
        .unwrap();
    t.push(
        "plate",
        GeoNode::Union {
            a: FeatureId(1),
            b: mir,
        },
    )
    .unwrap();
    let s = csg::evaluate_with(&t, std::slice::from_ref(&sk)).expect("cline mirror must evaluate");
    // 10 x 10 half extruded, mirrored over the y=0 cline plane: exact
    // 10 x 20 x 5 prism.
    assert!(
        (s.volume_mm3 - 1000.0).abs() < 1e-9,
        "exact double prism: {}",
        s.volume_mm3
    );
    assert_eq!(s.genus, 0);
    // The wall ON the mirror plane (bottom, y=0) is consumed; the top
    // wall splits into mirrored components at y = +/- 10; the caps merge
    // into one face each (the mirror plane runs through the prism, the
    // cap faces join across it — 200 mm^2, not two 100 mm^2 islands).
    let caps: Vec<_> = s
        .faces
        .iter()
        .filter(|f| f.key.starts_with("F1:cap:"))
        .collect();
    assert_eq!(caps.len(), 2, "cap:bottom + cap:top, one component each");
    for c in &caps {
        assert!(
            (c.area_mm2 - 200.0).abs() < 1e-6,
            "{} merged across the mirror plane to {}",
            c.key,
            c.area_mm2
        );
    }
    let top: Vec<_> = s
        .faces
        .iter()
        .filter(|f| f.key.starts_with("F1:wall:top"))
        .collect();
    assert_eq!(top.len(), 2, "mirrored wall components");
    assert!((top[0].centroid[1] + 10.0).abs() < 1e-9 && (top[1].centroid[1] - 10.0).abs() < 1e-9);
    assert!(
        !s.faces.iter().any(|f| f.key.contains("wall:bottom")),
        "the wall on the mirror plane is consumed: {:?}",
        s.faces.iter().map(|f| &f.key).collect::<Vec<_>>()
    );
    assert!(!s.faces.iter().any(|f| f.key.contains("unmatched")));
}

/// B: the mirror plane must be a cplane — pointing a mirror at any
/// other feature (or a suppressed one) is an evaluation error that
/// names the problem, not a panic.
#[test]
fn gate_mirror_plane_operand_validation() {
    let mut t = Timeline::default();
    let cube = t.push("cube", B10).unwrap();
    let bore = t
        .push(
            "bore",
            GeoNode::Cylinder {
                r: 1.0,
                h: 2.0,
                segs: 8,
            },
        )
        .unwrap();
    t.push(
        "oops",
        GeoNode::Mirror {
            node: cube,
            plane: bore,
        },
    )
    .unwrap();
    let e = csg::evaluate(&t).expect_err("mirror over a solid must fail");
    assert!(e.0.contains("not a construction plane"), "{e}");
    assert!(e.0.contains("bore"), "error names the operand: {e}");
}

/// C: rectangular pattern on the bore-plate family — a 2x2 lattice of
/// translated bore TOOLS cut from one plate. Exact volumes (the pattern
/// duplicates DAG nodes: each instance reuses the operand manifold),
/// genus 4, and every wall component answers to the single tool key at
/// its lattice centroid.
fn bore_lattice_timeline() -> Timeline {
    let mut t = Timeline::default();
    t.push(
        "plate",
        GeoNode::Box {
            w: 60.0,
            h: 12.0,
            d: 40.0,
        },
    )
    .unwrap(); // F1
    let bore = t
        .push(
            "bore",
            GeoNode::Cylinder {
                r: 5.0,
                h: 14.0,
                segs: 96,
            },
        )
        .unwrap(); // F2
    let lattice = t
        .push(
            "lattice",
            GeoNode::RectPattern {
                node: bore,
                nx: 2,
                ny: 2,
                ux: 30.0,
                uy: 0.0,
                uz: 0.0,
                vx: 0.0,
                vy: 0.0,
                vz: 26.0,
            },
        )
        .unwrap(); // F3: 4 bores at (0,0),(30,0),(0,26),(30,26) in xz
    t.push(
        "bores",
        GeoNode::Move {
            node: lattice,
            x: -15.0,
            y: 0.0,
            z: -13.0,
        },
    )
    .unwrap(); // F4: centers at (+/-15, 0, +/-13)
    t.push(
        "part",
        GeoNode::Cut {
            a: FeatureId(1),
            b: FeatureId(4),
        },
    )
    .unwrap(); // F5
    t
}

#[test]
fn gate_rectpattern_bore_lattice_exact_volume_and_wall_components() {
    let t = bore_lattice_timeline();
    let s = csg::evaluate(&t).expect("bore lattice must cut");
    const TAU: f64 = std::f64::consts::TAU;
    let a96 = 0.5 * 96.0 * 25.0 * (TAU / 96.0).sin();
    let expect = 60.0 * 12.0 * 40.0 - 4.0 * a96 * 12.0;
    assert!(
        (s.volume_mm3 - expect).abs() < 1e-6,
        "4x through-bore exact: got {:.9} expect {:.9}",
        s.volume_mm3,
        expect
    );
    assert_eq!(s.genus, 4, "four independent through-bores");
    let mut walls: Vec<[f64; 3]> = Vec::new();
    let mut other: Vec<&String> = Vec::new();
    for f in &s.faces {
        if f.key.starts_with("F2:wall:cyl") {
            walls.push(f.centroid);
        } else if f.key.contains("unmatched") || f.key.starts_with("F2:cap") {
            other.push(&f.key);
        }
    }
    assert_eq!(walls.len(), 4, "one wall component per bore: {other:?}");
    assert!(
        other.is_empty(),
        "caps consumed, nothing unmatched: {other:?}"
    );
    // centroids must land exactly on the lattice (component sort is
    // (x,y,z), but check as a set against the analytic lattice)
    let want = [
        [-15.0, 0.0, -13.0],
        [-15.0, 0.0, 13.0],
        [15.0, 0.0, -13.0],
        [15.0, 0.0, 13.0],
    ];
    for w in &walls {
        assert!(
            want.iter()
                .any(|q| (0..3).all(|k| (w[k] - q[k]).abs() < 1e-9)),
            "wall centroid {w:?} off the lattice"
        );
    }
}

/// C: circular pattern — 8 slots x 45 deg about a named caxis cut from
/// a disc. Volume matches the exact-polyhedral analytic (128-gon disc
/// minus eight 32-gon prisms) well inside the 1e-6 RELATIVE brief bound,
/// genus is 8, and every slot's WALL component centroid matches the
/// analytic rotation (cos/sin) of the first instance — the naming
/// rotation math pinned end-to-end, not just the solid.
#[test]
fn gate_circpattern_disc_slots_rotation_centroids_exact() {
    let mut t = Timeline::default();
    t.push(
        "disc",
        GeoNode::Cylinder {
            r: 30.0,
            h: 10.0,
            segs: 128,
        },
    )
    .unwrap(); // F1
    let slot = t
        .push(
            "slot",
            GeoNode::Cylinder {
                r: 3.0,
                h: 14.0,
                segs: 32,
            },
        )
        .unwrap(); // F2
    let slot_at = t
        .push(
            "slot_at",
            GeoNode::Move {
                node: slot,
                x: 20.0,
                y: 0.0,
                z: 0.0,
            },
        )
        .unwrap(); // F3
    let ax = t
        .push("ax", caxis([0.0, 0.0, 0.0], [0.0, 10.0, 0.0]))
        .unwrap(); // F4
    t.push(
        "ring",
        GeoNode::CircPattern {
            node: slot_at,
            axis: ax,
            count: 8,
            step_deg: 45.0,
        },
    )
    .unwrap(); // F5
    t.push(
        "part",
        GeoNode::Cut {
            a: FeatureId(1),
            b: FeatureId(5),
        },
    )
    .unwrap(); // F6
    let s = csg::evaluate(&t).expect("slot ring must cut");
    const TAU: f64 = std::f64::consts::TAU;
    let a128 = 0.5 * 128.0 * 900.0 * (TAU / 128.0).sin();
    let a32 = 0.5 * 32.0 * 9.0 * (TAU / 32.0).sin();
    let expect = a128 * 10.0 - 8.0 * a32 * 10.0;
    let rel = (s.volume_mm3 - expect).abs() / expect;
    eprintln!(
        "circpattern: V={:.9} exact={:.9} rel {rel:.3e}",
        s.volume_mm3, expect
    );
    assert!(rel < 1e-6, "angular lattice volume rel dev {rel:.3e}");
    assert_eq!(s.genus, 8, "eight through-slots");
    let walls: Vec<&physcad::naming::NamedFace> = s
        .faces
        .iter()
        .filter(|f| f.key.starts_with("F2:wall:cyl"))
        .collect();
    assert_eq!(walls.len(), 8, "one wall component per slot");
    // analytic instance centers: (20 cos k*45, 0, -20 sin k*45)
    let mut used = [false; 8];
    for k in 0..8 {
        let th = TAU * k as f64 / 8.0;
        let e = [20.0 * th.cos(), 0.0, -20.0 * th.sin()];
        let best = walls
            .iter()
            .enumerate()
            .filter(|(_, w)| !used[w.component])
            .min_by(|(_, a), (_, b)| {
                let da = (a.centroid[0] - e[0]).hypot(a.centroid[2] - e[2]);
                let db = (b.centroid[0] - e[0]).hypot(b.centroid[2] - e[2]);
                da.total_cmp(&db)
            })
            .expect("unused component");
        let d = (best.1.centroid[0] - e[0])
            .hypot(best.1.centroid[1])
            .hypot(best.1.centroid[2] - e[2]);
        assert!(
            d < 1e-9,
            "slot {} wall centroid {:?} vs analytic {e:?}: dev {d:.3e}",
            k,
            best.1.centroid
        );
        used[best.1.component] = true;
    }
    assert!(!s.faces.iter().any(|f| f.key.contains("unmatched")));
}

/// C: angular OVERLAP gate — four bars stepped 90 deg about +Y are two
/// distinct bars (180/270 deg copies coincide), and their overlap is the
/// exact central 4 x 10 x 4 block: the pattern unions, it does not sum.
/// Volume = 2 * 1200 - 160 = 2240 exactly; genus 0 (one connected cross).
#[test]
fn gate_circpattern_overlap_unions_exactly_not_sums() {
    let mut t = Timeline::default();
    let bar = t
        .push(
            "bar",
            GeoNode::Box {
                w: 30.0,
                h: 10.0,
                d: 4.0,
            },
        )
        .unwrap();
    let ax = t
        .push("ax", caxis([0.0, 0.0, 0.0], [0.0, 1.0, 0.0]))
        .unwrap();
    t.push(
        "cross",
        GeoNode::CircPattern {
            node: bar,
            axis: ax,
            count: 4,
            step_deg: 90.0,
        },
    )
    .unwrap();
    let s = csg::evaluate(&t).expect("cross must evaluate");
    assert!(
        (s.volume_mm3 - 2240.0).abs() < 1e-9,
        "exact overlap union: {}",
        s.volume_mm3
    );
    assert_eq!(s.genus, 0, "connected cross");
    // naming honesty: coincident duplicate records tie by table order
    // (FM-3) — every surviving face is still a F1 key, nothing unmatched.
    assert!(!s.faces.iter().any(|f| f.key.contains("unmatched")));
    assert!(s.faces.iter().all(|f| f.key.starts_with("F1:")));
}

/// C: axis operand validation — a circpattern pointed at a non-caxis
/// feature fails by name.
#[test]
fn gate_circpattern_axis_operand_validation() {
    let mut t = Timeline::default();
    let bar = t.push("bar", B10).unwrap();
    let plate = t
        .push(
            "plate",
            GeoNode::Box {
                w: 1.0,
                h: 1.0,
                d: 1.0,
            },
        )
        .unwrap();
    t.push(
        "oops",
        GeoNode::CircPattern {
            node: bar,
            axis: plate,
            count: 3,
            step_deg: 120.0,
        },
    )
    .unwrap();
    let e = csg::evaluate(&t).expect_err("circpattern over a solid axis must fail");
    assert!(e.0.contains("not a construction axis"), "{e}");
    assert!(e.0.contains("plate"), "error names the operand: {e}");
}

/// D: patterned face records are creation-history identity — two
/// evaluations of the same timeline give the identical key multiset
/// with BIT-identical centroids and triangle counts (NAMING.md "What
/// is NOT heuristic", now covering lattice/mirror components).
#[test]
fn gate_patterned_face_records_are_bit_deterministic_across_rebuilds() {
    let t = bore_lattice_timeline();
    let a = csg::evaluate(&t).unwrap();
    let b = csg::evaluate(&t).unwrap();
    let keys = |s: &physcad::csg::Solid| -> Vec<(String, [u64; 3], usize)> {
        s.faces
            .iter()
            .map(|f| (f.key.clone(), f.centroid.map(f64::to_bits), f.num_tris))
            .collect()
    };
    assert_eq!(keys(&a), keys(&b), "patterned face map must be bit-stable");
    // and the base keys are exactly the tool/plate creation history
    let bases: std::collections::BTreeSet<String> = a
        .faces
        .iter()
        .map(|f| {
            let k = &f.key;
            k.split('#').next().unwrap_or(k).to_string()
        })
        .collect();
    assert!(
        bases.contains("F2:wall:cyl"),
        "all lattice bores are ONE logical face family: {bases:?}"
    );
}

/// D: suppress / reorder of pattern and mirror ops follow the M8 rules
/// with M6-grade identity survival: suppressing the cut reverts the
/// model, unsuppressing restores the patterned face map BIT-for-BIT;
/// suppressing a live lattice is refused; dependency order protects
/// both ends of a lattice move.
#[test]
fn gate_pattern_suppress_and_reorder_survive_m8_style() {
    let mut t = bore_lattice_timeline();
    let full = csg::evaluate(&t).unwrap();
    let snap: Vec<(String, [u64; 3])> = full
        .faces
        .iter()
        .map(|f| (f.key.clone(), f.centroid.map(f64::to_bits)))
        .collect();

    // suppress the cut root: the tool lattice becomes the model
    t.set_suppressed(FeatureId(5), true).unwrap();
    assert_eq!(t.root(), Some(FeatureId(4)));
    const TAU: f64 = std::f64::consts::TAU;
    let a96 = 0.5 * 96.0 * 25.0 * (TAU / 96.0).sin();
    let s = csg::evaluate(&t).unwrap();
    assert!(
        (s.volume_mm3 - 4.0 * a96 * 14.0).abs() < 1e-6,
        "four disjoint 96-gon prisms: {}",
        s.volume_mm3
    );
    // unsuppress: exact return, face map bit-identical
    t.set_suppressed(FeatureId(5), false).unwrap();
    let back = csg::evaluate(&t).unwrap();
    let now: Vec<(String, [u64; 3])> = back
        .faces
        .iter()
        .map(|f| (f.key.clone(), f.centroid.map(f64::to_bits)))
        .collect();
    assert_eq!(
        snap, now,
        "unsuppress restores the patterned face map exactly"
    );

    // the lattice is consumed by a live feature: suppression refused by name
    let e = t
        .set_suppressed(FeatureId(3), true)
        .expect_err("live consumer");
    assert!(e.contains("lattice") && e.contains("bores"), "{e}");

    // reorder guards: the lattice cannot jump its own operand...
    let e = t
        .move_to(FeatureId(3), 0)
        .expect_err("operand would follow");
    assert!(e.contains("operand"), "{e}");
    // ...nor can the moved lattice's consumer jump ahead of it
    let e = t
        .move_to(FeatureId(4), 4)
        .expect_err("consumer would precede");
    assert!(e.contains("live consumer"), "{e}");
    // a legal no-op reorder (plate stays first) keeps everything
    // evaluated and identity-equal (M8 position space excludes the moved
    // feature and the shipped guard refuses insert-at-consumer-index —
    // pinned in m8_gates, not re-litigated here)
    t.move_to(FeatureId(1), 0).unwrap();
    let still = csg::evaluate(&t).unwrap();
    let now2: Vec<(String, [u64; 3])> = still
        .faces
        .iter()
        .map(|f| (f.key.clone(), f.centroid.map(f64::to_bits)))
        .collect();
    assert_eq!(snap, now2, "no-op reorder is identity");
}

/// D (honesty): a patterned feature with FM-1 walls stays FM-1 per
/// instance — the ellipse wall has no analytic Surface family, so each
/// lattice copy contributes its own UNMATCHED triangle component rather
/// than a faked `wall:` key (docs/NAMING.md, ellipse/spline note).
#[test]
fn gate_patterned_ellipse_walls_stay_unmatched_not_faked() {
    use physcad::sketch::{Constraint, Entity, Sketch};
    let mut sk = Sketch::new("ell");
    sk.add_entity("c", Entity::Point { x: 0.0, y: 0.0 })
        .unwrap();
    sk.add_entity("m", Entity::Point { x: 4.0, y: 0.0 })
        .unwrap();
    sk.add_entity(
        "e",
        Entity::Ellipse {
            center: 0,
            major: 1,
            semi_minor: 3.0,
        },
    )
    .unwrap();
    sk.add_constraint(
        "fc",
        Constraint::Fix {
            p: 0,
            x: 0.0,
            y: 0.0,
        },
    )
    .unwrap();
    sk.add_constraint(
        "fm",
        Constraint::Fix {
            p: 1,
            x: 4.0,
            y: 0.0,
        },
    )
    .unwrap();

    let mut t = Timeline::default();
    let peg = t
        .push(
            "peg",
            GeoNode::Extrude {
                sketch: "ell".into(),
                height: 4.0,
                offset: 0.0,
                profile_segs: 0,
            },
        )
        .unwrap();
    t.push(
        "row",
        GeoNode::RectPattern {
            node: peg,
            nx: 2,
            ny: 1,
            ux: 12.0,
            uy: 0.0,
            uz: 0.0,
            vx: 0.0,
            vy: 0.0,
            vz: 0.0,
        },
    )
    .unwrap();
    let s = csg::evaluate_with(&t, std::slice::from_ref(&sk)).expect("ellipse row must build");
    let unmatched: Vec<_> = s
        .faces
        .iter()
        .filter(|f| f.key.contains("unmatched"))
        .collect();
    assert_eq!(
        unmatched.len(),
        2,
        "one unmatched wall band per instance: {:?}",
        s.faces.iter().map(|f| &f.key).collect::<Vec<_>>()
    );
    assert!(
        !s.faces.iter().any(|f| f.key.contains("wall:")),
        "no analytic wall family may be faked for the ellipse"
    );
    // caps ARE named (planes) and both instances' caps share them
    assert!(s.faces.iter().any(|f| f.key.starts_with("F1:cap:top")));
}
