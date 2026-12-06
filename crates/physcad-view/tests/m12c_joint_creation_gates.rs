//! M12c joint-creation gates (state tier, m8b_smoke / m12b precedent):
//!  - offered kinds are filtered by the CLI parser's OWN grammar
//!    guards (physcad::model::joint_arity_guard / joint_admission —
//!    the functions the file parser itself delegates to): two-row
//!    operand picks, grayed kinds carry the refusal VERBATIM;
//!  - selection: first/second/mover slots fill in order, re-pick
//!    releases, deeper slots require the earlier ones;
//!  - Cancel is a model no-op (canonical bytes, solver never ran);
//!  - Create pushes the admitted Joint node through the EXISTING
//!    timeline primitive (Timeline::push, the parser's own) and auto
//!    re-solves: created+solved canonical bytes are IDENTICAL to the
//!    hand-authored joint file, and solved placements match bit-for-
//!    bit (exact closed-form kinds) or to 1e-8 (the axis LM kind);
//!  - a refused create leaves the model byte-identical;
//!  - UNSOLVED keeps the written joint (never silently dropped) and
//!    never writes placements back.

use physcad::model::{canonical_pcm, parse_model};
use physcad::timeline::{FeatureId, GeoNode, JointKind};
use physcad_view::assembly_app::AssemblyApp;

/// Five kinds, one mover each, clean exact-path geometry:
///  blk  — coincident_plane(plt, blb[, off]) -> exact (30, 10/off+10, 0)
///  post — coincident_axis(gl, ml) (LM) / distance_axial(gl, ml, 30)
///         -> exact (14, 10, 0)
///  pin  — distance(pg, ml2, 10) -> exact (12, 12, 0)
///  pl   — fixed(pl, blk) copy target (bit-exact placement copy)
const BASE: &str = "\
plate_body@1 = box(40, 10, 30)
blk_body@2   = box(10, 10, 10)
post_body@3  = box(6, 20, 6)
pin_body@4   = box(4, 4, 4)
pl@5    = component(plate_body, 0, 0, 0)
blk@6   = component(blk_body, 30, 20, 0)
post@7  = component(post_body, 14, 20, 0)
pin@8   = component(pin_body, 20, 12, 0)
plt@9   = cplane(0, 5, 0, 0, 1, 0)
blb@10  = cplane(0, -5, 0, 0, 1, 0)
gl@11   = caxis(10, -30, 0, 10, 90, 0)
ml@12   = caxis(0, -10, 0, 0, 10, 0)
pg@13   = caxis(0, 12, 0, 10, 12, 0)
ml2@14  = caxis(-2, 0, 0, 2, 0, 0)
root@15 = assembly(pl, blk, post, pin)
";

fn app_for(text: &str) -> AssemblyApp {
    let model = parse_model(text, "m12c-base.pcm").expect("base parses");
    AssemblyApp::new(model, "m12c-base.pcm".into()).expect("assembly window state builds")
}

/// kinds in offer order (joint_offer's fixed order)
fn offered(app: &AssemblyApp) -> Vec<(JointKind, Option<String>)> {
    app.joint_offer()
        .into_iter()
        .map(|o| (o.kind, o.refusal))
        .collect()
}

fn refusal_for(app: &AssemblyApp, kind: JointKind) -> Option<String> {
    offered(app)
        .into_iter()
        .find(|(k, _)| *k == kind)
        .map(|(_, r)| r)
        .expect("offer present")
}

fn placed_pose(m: &physcad::model::Model, id: FeatureId) -> [f64; 6] {
    match &m.graph.feature(id).expect("feature").op {
        GeoNode::Placed {
            x,
            y,
            z,
            rx,
            ry,
            rz,
            ..
        } => [*x, *y, *z, *rx, *ry, *rz],
        other => panic!("A{} must be Placed, got {other:?}", id.0),
    }
}

fn bits_eq(a: [f64; 6], want: [f64; 6]) -> bool {
    a.iter().zip(want).all(|(g, w)| g.to_bits() == w.to_bits())
}

fn close(a: &[f64; 6], want: [f64; 6], tol: f64) -> bool {
    a.iter().zip(want).all(|(g, w)| (g - w).abs() <= tol)
}

// ---- A: offers = the CLI grammar guards, refusal strings verbatim --

#[test]
fn offers_gate_by_the_cli_parser_guards_verbatim() {
    let mut app = app_for(BASE);
    app.begin_joint_creation();

    // no picks yet: every kind is refused by the ARITY guard, with
    // the parser's line verbatim (the UI prefilter ships nothing)
    let r = offered(&app);
    assert_eq!(r.len(), 5, "five kinds offered for the pick state");
    assert!(
        r.iter().all(|(_, refus)| refus.is_some()),
        "no picks -> all grayed"
    );
    assert_eq!(
        refusal_for(&app, JointKind::Fixed).unwrap(),
        "fixed() takes 2 nodes, got 0"
    );
    assert_eq!(
        refusal_for(&app, JointKind::CoincidentPlane).unwrap(),
        "coincident_plane() takes (PLA, PLB), (PLA, PLB, COMPONENT) or (PLA, PLB, COMPONENT, OFFSET_MM), got 0"
    );

    // two-row pick: two COMPONENT rows -> only `fixed` passes the
    // operand-kind guard; the mate kinds answer with the parser's
    // refusal lines, verbatim
    app.pick_joint_operand(FeatureId(5)).unwrap(); // pl
    app.pick_joint_operand(FeatureId(6)).unwrap(); // blk
    assert_eq!(app.joint_pick1, Some(FeatureId(5)));
    assert_eq!(app.joint_pick2, Some(FeatureId(6)));
    assert_eq!(refusal_for(&app, JointKind::Fixed), None);
    assert_eq!(
        refusal_for(&app, JointKind::CoincidentAxis).unwrap(),
        "coincident_axis(): operand 1 (\"pl\") must name a caxis node"
    );
    assert_eq!(
        refusal_for(&app, JointKind::CoincidentPlane).unwrap(),
        "coincident_plane(): operand 1 (\"pl\") must name a cplane node"
    );
    // distance kinds need a mover first: the arity guard answers
    assert_eq!(
        refusal_for(&app, JointKind::Distance).unwrap(),
        "distance() takes (ANCHOR_A, ANCHOR_B, COMPONENT, MM), got 2"
    );
    assert_eq!(
        refusal_for(&app, JointKind::DistanceAxial).unwrap(),
        "distance_axial() takes (ANCHOR_A, ANCHOR_B, COMPONENT, MM), got 2"
    );

    // release (re-pick cascades all slots) and switch to the two
    // CPLANE rows
    app.pick_joint_operand(FeatureId(5)).unwrap();
    assert_eq!(
        (app.joint_pick1, app.joint_pick2, app.joint_mover),
        (None, None, None),
        "clicking a picked row releases it (positional cascade)"
    );
    app.pick_joint_operand(FeatureId(9)).unwrap(); // plt
    app.pick_joint_operand(FeatureId(10)).unwrap(); // blb
    assert_eq!(refusal_for(&app, JointKind::CoincidentPlane), None);
    assert_eq!(
        refusal_for(&app, JointKind::Fixed).unwrap(),
        "fixed(): operand 1 (\"plt\") must be a solid or assembly feature"
    );
    assert_eq!(
        refusal_for(&app, JointKind::CoincidentAxis).unwrap(),
        "coincident_axis(): operand 1 (\"plt\") must name a caxis node"
    );

    // + mover row: coincident_plane stays allowed, the distance
    // kinds now pass arity but fail the caxis operand-kind guard
    app.pick_joint_operand(FeatureId(8)).unwrap(); // pin
    assert_eq!(app.joint_mover, Some(FeatureId(8)));
    assert_eq!(refusal_for(&app, JointKind::CoincidentPlane), None);
    assert_eq!(
        refusal_for(&app, JointKind::Distance).unwrap(),
        "distance(): operand 1 (\"plt\") must name a caxis node (its first pinned point is the anchor)"
    );

    // the CAXIS pair + mover: axis AND both distance kinds pass
    // (the distance kinds at the written mm = 0, radius >= 0)
    app.set_joint_slot(1, None).unwrap(); // cascades the release
    assert_eq!((app.joint_pick2, app.joint_mover), (None, None));
    app.pick_joint_operand(FeatureId(11)).unwrap(); // gl
    app.pick_joint_operand(FeatureId(12)).unwrap(); // ml
    app.pick_joint_operand(FeatureId(7)).unwrap(); // post
    for k in [
        JointKind::CoincidentAxis,
        JointKind::Distance,
        JointKind::DistanceAxial,
    ] {
        assert_eq!(
            refusal_for(&app, k),
            None,
            "{k:?} admitted for the caxis pair"
        );
    }
    assert_eq!(
        refusal_for(&app, JointKind::CoincidentPlane).unwrap(),
        "coincident_plane(): operand 1 (\"gl\") must name a cplane node"
    );

    // negative sphere radius: the CLI's radius guard answers verbatim
    app.joint_mm = -3.0;
    assert_eq!(
        refusal_for(&app, JointKind::Distance).unwrap(),
        "distance(): radius -3 mm must be >= 0 (a coincident-plane offset may be negative; a sphere radius may not)"
    );
}

#[test]
fn selection_slots_fill_in_order_and_release() {
    let mut app = app_for(BASE);
    app.begin_joint_creation();
    assert!(
        app.set_joint_slot(2, Some(FeatureId(6))).is_err(),
        "operand 2 needs operand 1 first"
    );
    app.set_joint_slot(1, Some(FeatureId(5))).unwrap();
    app.set_joint_slot(2, Some(FeatureId(6))).unwrap();
    // releasing slot 1 releases the deeper slots (positional grammar)
    app.set_joint_slot(1, None).unwrap();
    assert_eq!((app.joint_pick2, app.joint_mover), (None, None));
    assert!(app.set_joint_slot(9, None).is_err(), "slot must be 1..=3");
    assert!(
        app.pick_joint_operand(FeatureId(999)).is_err(),
        "unknown feature refuses"
    );
}

// ---- B: Cancel is a model no-op ------------------------------------

#[test]
fn cancel_joint_creation_leaves_the_model_untouched() {
    let mut app = app_for(BASE);
    let pristine = canonical_pcm(&app.model).unwrap();
    app.begin_joint_creation();
    app.pick_joint_operand(FeatureId(9)).unwrap();
    app.pick_joint_operand(FeatureId(10)).unwrap();
    app.pick_joint_operand(FeatureId(6)).unwrap();
    app.joint_mm = 7.5;
    app.cancel_joint_creation();
    assert!(!app.joint_create_open);
    assert_eq!(
        (app.joint_pick1, app.joint_pick2, app.joint_mover),
        (None, None, None)
    );
    assert!(
        app.status.contains("cancelled") && app.status.contains("model untouched"),
        "{}",
        app.status
    );
    assert_eq!(
        canonical_pcm(&app.model).unwrap(),
        pristine,
        "Cancel is a no-op on the model: canonical bytes identical"
    );
    assert!(
        app.last_sha.is_none(),
        "Cancel never runs the solver either"
    );
}

// ---- B: create == hand-authored joint, byte-identical --------------

fn assert_created_equals_hand_authored(
    base: &str,
    joint_line: &str,
    kind: JointKind,
    setup: &dyn Fn(&mut AssemblyApp),
    want_pose: Option<[f64; 6]>, // bit-exact solved mover pose (exact-path kinds)
    mover: FeatureId,
) {
    // GUI path: picks -> create (auto re-solve inside)
    let mut app = app_for(base);
    app.begin_joint_creation();
    setup(&mut app);
    let id = app.create_joint(kind).expect("guards pass for the picks");

    // hand-authored twin: same file, joint declared by text
    let hand_src = format!("{base}\n{joint_line}\n");
    let mut hand = parse_model(&hand_src, "m12c-hand.pcm").expect("hand parses");
    let js = physcad::joint::solve_joints(&mut hand).expect("hand solves");
    assert!(js.all_solved, "hand twin converges");

    // ONE mutation path law: the created joint node is exactly the
    // parser's joint node, and the solved canonical models are
    // byte-identical (created auto-solve == CLI solve path)
    assert_eq!(id, FeatureId(16), "joint1 takes the next free id");
    assert_eq!(
        canonical_pcm(&app.model).unwrap(),
        canonical_pcm(&hand).unwrap(),
        "created+solved canonical bytes == hand-authored joint file"
    );
    // reparse/re-emit identity of the created file
    let text = canonical_pcm(&app.model).unwrap();
    let rer = parse_model(&text, "m12c-round.pcm").expect("canonical re-parses");
    assert_eq!(canonical_pcm(&rer).unwrap(), text, "re-emit identity");

    // status face: created line + solve anchor both present
    assert!(
        app.status.contains("joint created: J16 joint1"),
        "{}",
        app.status
    );

    if let Some(want) = want_pose {
        assert!(
            bits_eq(placed_pose(&app.model, mover), want),
            "solved mover pose bit-exact: got {:?}",
            placed_pose(&app.model, mover)
        );
    }
}

#[test]
fn created_plane_joint_is_byte_identical_to_hand_authored() {
    assert_created_equals_hand_authored(
        BASE,
        "joint1 = coincident_plane(plt, blb, blk)",
        JointKind::CoincidentPlane,
        &|app| {
            app.pick_joint_operand(FeatureId(9)).unwrap(); // plt
            app.pick_joint_operand(FeatureId(10)).unwrap(); // blb
            app.pick_joint_operand(FeatureId(6)).unwrap(); // blk
        },
        Some([30.0, 10.0, 0.0, 0.0, 0.0, 0.0]),
        FeatureId(6),
    );
}

#[test]
fn created_plane_joint_with_offset_tracks_the_offset_bit_exact() {
    assert_created_equals_hand_authored(
        BASE,
        "joint1 = coincident_plane(plt, blb, blk, 2)",
        JointKind::CoincidentPlane,
        &|app| {
            app.pick_joint_operand(FeatureId(9)).unwrap();
            app.pick_joint_operand(FeatureId(10)).unwrap();
            app.pick_joint_operand(FeatureId(6)).unwrap();
            app.joint_mm = 2.0;
        },
        Some([30.0, 12.0, 0.0, 0.0, 0.0, 0.0]),
        FeatureId(6),
    );
}

#[test]
fn created_fixed_joint_is_byte_identical_to_hand_authored() {
    assert_created_equals_hand_authored(
        BASE,
        "joint1 = fixed(pl, blk)",
        JointKind::Fixed,
        &|app| {
            app.pick_joint_operand(FeatureId(5)).unwrap(); // pl
            app.pick_joint_operand(FeatureId(6)).unwrap(); // blk
        },
        None,
        FeatureId(6),
    );
    // fixed is the zero-solver COPY path: blk keeps a placement node
    // with pl's written params, bit-identical (body untouched)
    let mut app = app_for(BASE);
    app.begin_joint_creation();
    app.pick_joint_operand(FeatureId(5)).unwrap();
    app.pick_joint_operand(FeatureId(6)).unwrap();
    app.create_joint(JointKind::Fixed).unwrap();
    match &app.model.graph.feature(FeatureId(6)).unwrap().op {
        GeoNode::Component { body, x, y, z } => {
            assert_eq!(*body, FeatureId(2), "blk keeps its own body");
            assert_eq!([*x, *y, *z], [0.0, 0.0, 0.0], "pl's pose copied bit-exact");
        }
        other => panic!("fixed copies a placement node, got {other:?}"),
    }
}

#[test]
fn created_distance_joint_is_byte_identical_and_exact() {
    assert_created_equals_hand_authored(
        BASE,
        "joint1 = distance(pg, ml2, pin, 10)",
        JointKind::Distance,
        &|app| {
            app.pick_joint_operand(FeatureId(13)).unwrap(); // pg
            app.pick_joint_operand(FeatureId(14)).unwrap(); // ml2
            app.pick_joint_operand(FeatureId(8)).unwrap(); // pin
            app.joint_mm = 10.0;
        },
        Some([12.0, 12.0, 0.0, 0.0, 0.0, 0.0]),
        FeatureId(8),
    );
}

#[test]
fn created_axial_joint_is_byte_identical_and_exact() {
    assert_created_equals_hand_authored(
        BASE,
        "joint1 = distance_axial(gl, ml, post, 30)",
        JointKind::DistanceAxial,
        &|app| {
            app.pick_joint_operand(FeatureId(11)).unwrap(); // gl
            app.pick_joint_operand(FeatureId(12)).unwrap(); // ml
            app.pick_joint_operand(FeatureId(7)).unwrap(); // post
            app.joint_mm = 30.0;
        },
        Some([14.0, 10.0, 0.0, 0.0, 0.0, 0.0]),
        FeatureId(7),
    );
}

#[test]
fn created_axis_joint_matches_hand_authored_to_1e_minus_8() {
    // the coincident_axis kind runs the LM (no exact closed form):
    // created and hand-authored paths must still be byte-identical
    // (same solver, same inputs), and the mover lands on the ground
    // line to 1e-8 (m11b anchor law)
    assert_created_equals_hand_authored(
        BASE,
        "joint1 = coincident_axis(gl, ml, post)",
        JointKind::CoincidentAxis,
        &|app| {
            app.pick_joint_operand(FeatureId(11)).unwrap();
            app.pick_joint_operand(FeatureId(12)).unwrap();
            app.pick_joint_operand(FeatureId(7)).unwrap();
        },
        None,
        FeatureId(7),
    );
    let mut app = app_for(BASE);
    app.begin_joint_creation();
    app.pick_joint_operand(FeatureId(11)).unwrap();
    app.pick_joint_operand(FeatureId(12)).unwrap();
    app.pick_joint_operand(FeatureId(7)).unwrap();
    app.create_joint(JointKind::CoincidentAxis).unwrap();
    let p = placed_pose(&app.model, FeatureId(7));
    assert!(
        close(&p, [10.0, 20.0, 0.0, 0.0, 0.0, 0.0], 1e-8),
        "post pulled onto the ground line (10, 20, 0): got {p:?}"
    );
}

// ---- B: refusals touch nothing; UNSOLVED keeps the joint -----------

#[test]
fn refused_create_leaves_the_model_byte_identical() {
    let mut app = app_for(BASE);
    let pristine = canonical_pcm(&app.model).unwrap();
    app.begin_joint_creation();
    app.pick_joint_operand(FeatureId(5)).unwrap(); // pl
    app.pick_joint_operand(FeatureId(6)).unwrap(); // blk
    let e = app
        .create_joint(JointKind::CoincidentAxis)
        .expect_err("components are not caxis operands");
    assert_eq!(
        e, "coincident_axis(): operand 1 (\"pl\") must name a caxis node",
        "refusal string == the parser's, verbatim"
    );
    assert_eq!(
        canonical_pcm(&app.model).unwrap(),
        pristine,
        "a refused create pushes nothing"
    );
    assert!(app.last_sha.is_none(), "a refused create never solves");
    // picks survive the refusal (the user fixes them, no hidden state)
    assert_eq!(
        (app.joint_pick1, app.joint_pick2),
        (Some(FeatureId(5)), Some(FeatureId(6)))
    );
}

#[test]
fn unsolved_created_joint_stays_written_and_never_writes_placements() {
    // hand-authored contradictory partner: blk already plane-mated
    // at offset 0; the UI creates a second plane mate at offset 40
    let src = format!("{BASE}\nj0 = coincident_plane(plt, blb, blk)\n");
    let mut app = app_for(&src);
    app.begin_joint_creation();
    app.pick_joint_operand(FeatureId(9)).unwrap();
    app.pick_joint_operand(FeatureId(10)).unwrap();
    app.pick_joint_operand(FeatureId(6)).unwrap();
    app.joint_mm = 40.0;
    assert_eq!(
        refusal_for(&app, JointKind::CoincidentPlane),
        None,
        "grammar admits the second mate (the SOLVER decides later)"
    );
    let id = app.create_joint(JointKind::CoincidentPlane).unwrap();
    assert_eq!(id, FeatureId(17));
    // the joint is WRITTEN — never silently dropped
    let f = app.model.graph.feature(id).expect("joint node stays");
    assert!(f.op.is_joint(), "created joint survives the solve");
    // contradiction: both mates report UNSOLVED, placements NOT
    // written back — blk keeps its written pose bits
    let words: Vec<&str> = app.joint_rows.iter().map(|r| r.word).collect();
    assert!(
        words.iter().filter(|w| **w == "UNSOLVED").count() == 2,
        "both plane mates UNSOLVED: {words:?}"
    );
    match &app.model.graph.feature(FeatureId(6)).unwrap().op {
        GeoNode::Component { x, y, z, .. } => {
            assert_eq!(
                [*x, *y, *z].map(f64::to_bits),
                [30.0f64, 20.0, 0.0].map(f64::to_bits),
                "written pose survives untouched"
            );
        }
        other => panic!("blk must keep its written placement node, got {other:?}"),
    }
    // the CLI's honest failure line, in red
    assert!(app.status_err, "UNSOLVED status is honest");
    assert!(
        app.status.contains("placements not written back"),
        "{}",
        app.status
    );
    // and the solver's rows: joint1 head mirrors the readout format
    let heads: Vec<&str> = app.joint_rows.iter().map(|r| r.head.as_str()).collect();
    assert!(
        heads.contains(&"coincident_plane(F9, F10, A6, 40.000000)"),
        "created joint row head: {heads:?}"
    );
}
