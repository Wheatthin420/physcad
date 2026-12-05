// M8 gates: suppress, reorder, edit-suppressed, Push/Pull — engine and
// file grammar together. Volume math is the arbiter, not string checks.
use physcad::csg;
use physcad::model;
use physcad::timeline::{FeatureId, GeoNode, Timeline};

fn vol(g: &Timeline) -> f64 {
    csg::evaluate(g).expect("evaluate").volume_mm3
}

const B: GeoNode = GeoNode::Box {
    w: 10.0,
    h: 10.0,
    d: 10.0,
};
const S: GeoNode = GeoNode::Box {
    w: 2.0,
    h: 2.0,
    d: 2.0,
};

#[test]
fn suppress_root_falls_back_to_previous_live_feature() {
    let mut t = Timeline::default();
    let plate = t.push("plate", B).unwrap();
    let boss = t.push("boss", S).unwrap();
    let boss_up = t
        .push(
            "boss_up",
            GeoNode::Move {
                node: boss,
                x: 0.0,
                y: 0.0,
                z: 6.0,
            },
        )
        .unwrap();
    t.push(
        "final",
        GeoNode::Union {
            a: plate,
            b: boss_up,
        },
    )
    .unwrap();
    let full = vol(&t); // boss sits ON the plate top (z=6): union = 1000 + 8
    assert!((full - 1008.0).abs() < 1e-9, "union baseline wrong: {full}");
    t.set_suppressed(FeatureId(4), true).unwrap();
    assert_eq!(t.root(), Some(boss_up));
    assert!(
        (vol(&t) - 8.0).abs() < 1e-9,
        "suppressed root must not evaluate"
    );
    t.set_suppressed(FeatureId(4), false).unwrap();
    assert!((vol(&t) - full).abs() < 1e-9, "unsuppress restores exactly");
}

#[test]
fn suppress_refused_while_a_live_feature_consumes_it() {
    let mut t = Timeline::default();
    let plate = t.push("plate", B).unwrap();
    let bore = t
        .push(
            "bore",
            GeoNode::Cylinder {
                r: 1.0,
                h: 20.0,
                segs: 96,
            },
        )
        .unwrap();
    let part = t.push("part", GeoNode::Cut { a: plate, b: bore }).unwrap();
    // bore is live-consumed by part: refused, with a helpful message
    let e = t.set_suppressed(bore, true).unwrap_err();
    assert!(e.contains("part") && e.contains("consumes"), "{e}");
    // chain off the consumer first, then the operand is free
    t.set_suppressed(part, true).unwrap();
    t.set_suppressed(bore, true).unwrap();
    assert_eq!(t.root(), Some(plate));
    assert!((vol(&t) - 1000.0).abs() < 1e-9);
}

#[test]
fn evaluate_reports_suppressed_operand_when_forced() {
    // Parse-level files can reference suppressed features; evaluation
    // must name the problem, not "operand not evaluated".
    let src = "plate = box(10,10,10)\n!gone = box(2,2,2)\npart = union(plate, gone)\n";
    let m = model::parse_model(src, "t.pcm").unwrap();
    let e = csg::evaluate_with(&m.graph, &m.sketches)
        .unwrap_err()
        .to_string();
    assert!(e.contains("suppressed") && e.contains("gone"), "{e}");
}

#[test]
fn pushpull_grows_the_owning_feature_volume_follows_exactly() {
    let mut t = Timeline::default();
    t.push("plate", B).unwrap();
    assert_eq!(t.push_pull("F1:face:+x", 10.0).unwrap(), FeatureId(1));
    assert!((vol(&t) - 2000.0).abs() < 1e-6, "w 10->20 doubles volume");
    assert!(
        t.push_pull("F1:face:+x", -20.0).is_err(),
        "collapse refused"
    );
    assert!(
        t.push_pull("F1:nonsense", 1.0).is_err(),
        "unknown tag refused"
    );
    assert!(t.push_pull("junk", 1.0).is_err(), "malformed key refused");
    // component suffix tolerated (M6 keys can carry #k)
    assert!(t.push_pull("F1:face:+x#0", 1.0).is_ok());
}

#[test]
fn pushpull_on_boolean_wall_edits_the_tool_and_hole_grows() {
    let mut t = Timeline::default();
    let plate = t.push("plate", B).unwrap();
    let bore = t
        .push(
            "bore",
            GeoNode::Cylinder {
                r: 1.0,
                h: 20.0,
                segs: 96,
            },
        )
        .unwrap();
    t.push("part", GeoNode::Cut { a: plate, b: bore }).unwrap();
    let before = vol(&t);
    // The wall of the HOLE carries the tool's key (NAMING.md): pulling
    // it grows the tool feature, which widens the hole.
    assert_eq!(t.push_pull("F2:wall:cyl", 1.0).unwrap(), bore);
    let after = vol(&t);
    assert!(after < before - 50.0, "hole widened: {before} -> {after}");
    // CSG nodes mint no keys of their own: F3 (the cut) has nothing to pull.
    assert!(t.push_pull("F3:wall:cyl", 1.0).is_err());
}

#[test]
fn move_to_preserves_ids_and_blocks_dependency_violations() {
    let mut t = Timeline::default();
    let plate = t.push("plate", B).unwrap();
    let bore = t
        .push(
            "bore",
            GeoNode::Cylinder {
                r: 1.0,
                h: 20.0,
                segs: 24,
            },
        )
        .unwrap();
    let part = t.push("part", GeoNode::Cut { a: plate, b: bore }).unwrap();
    // cannot move the cut before its operands
    assert!(t.move_to(part, 0).is_err());
    // cannot move an operand after its consumer
    assert!(t.move_to(bore, 2).is_err());
    // legal reorder: bore ahead of plate; ids and the cut's references hold
    t.move_to(bore, 0).unwrap();
    assert_eq!(t.id_at(0), Some(bore));
    assert_eq!(t.id_at(1), Some(plate));
    assert_eq!(t.find("part"), Some(part));
    assert!(vol(&t) > 0.0); // still evaluates
}

#[test]
fn bang_grammar_parses_and_canonical_round_trip_preserves_state() {
    let src = "param a = 10\ndensity = 7.85\nplate = box(a,a,a)\n!hidden = box(2,2,2)\n";
    let mut m = model::parse_model(src, "t.pcm").unwrap();
    assert!(m.graph.features[0].name == "plate" && !m.graph.features[0].suppressed);
    assert!(m.graph.features[1].suppressed, "'!' must mark suppressed");
    // edit while suppressed: set_op on the hidden feature, stay suppressed
    t_set_op(&mut m);
    let pcm = model::canonical_pcm(&m).unwrap();
    assert!(
        pcm.contains("!hidden@"),
        "canonical keeps '!' + pinned id:\n{pcm}"
    );
    assert!(pcm.contains("box(10, 10, 10)"), "values inlined:\n{pcm}");
    let m2 = model::parse_model(&pcm, "t2.pcm").unwrap();
    assert!(m2.graph.features[1].suppressed);
    assert!(
        (vol(&m2.graph) - 1000.0).abs() < 1e-9,
        "root skips suppressed"
    );
}

fn t_set_op(m: &mut model::Model) {
    let hid = m.graph.find("hidden").unwrap();
    m.graph
        .set_op(
            hid,
            GeoNode::Box {
                w: 4.0,
                h: 1.0,
                d: 1.0,
            },
        )
        .unwrap();
    assert!(
        m.graph.feature(hid).unwrap().suppressed,
        "edit keeps suppression"
    );
}

#[test]
fn canonical_rejects_sketch_files_instead_of_losing_them() {
    let src = "sk = newsketch()\np1 = point(sk,0,0)\np2 = point(sk,10,0)\np3 = point(sk,10,10)\n\
               l1 = line(sk,p1,p2)\nl2 = line(sk,p2,p3)\nl3 = line(sk,p3,p1)\n\
               e = extrude(sk,5)\n";
    let m = model::parse_model(src, "s.pcm").unwrap();
    assert!(
        model::canonical_pcm(&m).is_err(),
        "sketch models must be refused"
    );
}
