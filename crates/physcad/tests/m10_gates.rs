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
