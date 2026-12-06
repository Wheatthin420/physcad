//! M12b editor gates: the pose editor face verified headless (state
//! tier, same precedent as m8b_smoke / m12a_capture's list gates):
//!  - six fields prefill from the WRITTEN pose (`placed` node params
//!    bit-exact; `component`/`rotcomponent` lift through written_pose);
//!  - Cancel is a no-op gated on the model (canonical bytes unchanged,
//!    no solve ran, fields rejected after close);
//!  - Apply writes through the EXISTING edit primitive only: the same
//!    `Timeline::set_op` call done by hand produces a byte-identical
//!    canonical model (one-path law, canonical re-emit);
//!  - Apply auto re-solves and the placements TRACK the edited written
//!    pose with EXACT numbers, mirroring the m11c-D gate's bit-exact
//!    expectations (plane in-plane position is written-pinned; the
//!    distance/sphere side is written-pinned; untouched LM anchors
//!    reproduce);
//!  - UNSOLVED never writes solver placements back (face keeps the
//!    written edit) and WARN rows carry the engine's verbatim lines.

use physcad::joint;
use physcad::model::parse_model;
use physcad::timeline::{FeatureId, GeoNode};
use physcad_view::assembly_app::AssemblyApp;

fn app_for(example: &str) -> AssemblyApp {
    let path = format!("{}/../../examples/{example}", env!("CARGO_MANIFEST_DIR"));
    let src = std::fs::read_to_string(&path).expect("example model readable");
    let model = parse_model(&src, &path).expect("parses");
    AssemblyApp::new(model, path.into()).expect("assembly window state builds")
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
        other => panic!("A{} must be a Placed node, got {other:?}", id.0),
    }
}

fn bits_eq(a: [f64; 6], want: [f64; 6]) -> bool {
    a.iter().zip(want).all(|(g, w)| g.to_bits() == w.to_bits())
}

fn close(a: &[f64; 6], want: [f64; 6], tol: f64) -> bool {
    a.iter().zip(want).all(|(g, w)| (g - w).abs() <= tol)
}

// ---- A: prefill from the written pose -------------------------------

#[test]
fn pose_editor_prefills_six_fields_from_written_pose() {
    let mut app = app_for("m11c-mates.pcm");
    // grounded component(...,0,0,0): fields are the written pose
    app.open_pose_editor(FeatureId(5)).expect("grounded opens");
    assert_eq!(app.edit_target, Some(FeatureId(5)));
    assert!(bits_eq(app.edit_pose, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]));

    // mover component(blk_body, 0, 40, 0): translation lifted verbatim
    app.open_pose_editor(FeatureId(6)).expect("mover opens");
    assert!(bits_eq(app.edit_pose, [0.0, 40.0, 0.0, 0.0, 0.0, 0.0]));

    // mover placed(post_body, 37, 40, 3, 0, 25, 0): a `placed` node's
    // fields are its own mm/degrees params, bit-exact (no round trip)
    app.open_pose_editor(FeatureId(7)).expect("placed opens");
    assert!(bits_eq(app.edit_pose, [37.0, 40.0, 3.0, 0.0, 25.0, 0.0]));

    // non-placement operand: sharp refusal, editor untouched
    let before = (app.edit_target, app.edit_pose);
    let e = app
        .open_pose_editor(FeatureId(9))
        .expect_err("cplane has no pose");
    assert!(e.contains("not a placement node"), "{e}");
    assert_eq!(app.edit_target, before.0);
    assert!(bits_eq(app.edit_pose, before.1));

    // fields are gated on an open editor + finite numbers
    app.cancel_pose_edit();
    assert!(
        app.set_pose_field(0, 1.0).is_err(),
        "editor closed -> no writes"
    );
    app.open_pose_editor(FeatureId(6)).expect("reopen");
    assert!(app.set_pose_field(6, 1.0).is_err(), "field index 0..=5");
    assert!(
        app.set_pose_field(0, f64::NAN).is_err(),
        "finite numbers only"
    );
}

#[test]
fn cancel_pose_edit_leaves_the_model_untouched() {
    let mut app = app_for("m11c-mates.pcm");
    let pristine = physcad::model::canonical_pcm(&app.model).unwrap();
    app.open_pose_editor(FeatureId(6)).expect("opens");
    app.set_pose_field(2, 10.0).expect("field write");
    app.set_pose_field(4, 33.0).expect("field write");
    app.cancel_pose_edit();
    assert_eq!(app.edit_target, None, "editor closed by Cancel");
    assert!(
        app.status.contains("cancelled") && app.status.contains("model untouched"),
        "{}",
        app.status
    );
    assert_eq!(
        physcad::model::canonical_pcm(&app.model).unwrap(),
        pristine,
        "Cancel is a no-op on the model: canonical bytes identical"
    );
    assert!(
        app.last_sha.is_none(),
        "Cancel never runs the solver either"
    );
    // the next open re-prefills from the (untouched) written pose
    app.open_pose_editor(FeatureId(6)).expect("reopen");
    assert!(bits_eq(app.edit_pose, [0.0, 40.0, 0.0, 0.0, 0.0, 0.0]));
}

// ---- A: Apply writes via the EXISTING edit primitive (one path) -----

#[test]
fn apply_writes_through_the_existing_set_op_primitive() {
    // a joint-free model: auto re-solve is a no-op solve (the engine's
    // own empty-solver path), so the written edit is what stands.
    let src = "b@1 = box(10, 10, 10)\nc@2 = component(b, 1, 2, 3)\nasm@3 = assembly(c)\n";
    let model = parse_model(src, "nojoint.pcm").expect("parses");
    let mut app = AssemblyApp::new(model, "nojoint.pcm".into()).expect("builds");
    app.open_pose_editor(FeatureId(2)).expect("opens");
    app.set_pose_field(0, 5.0).expect("x");
    app.set_pose_field(1, 6.0).expect("y");
    app.set_pose_field(2, 7.0).expect("z");
    app.set_pose_field(5, 10.0).expect("rz");
    app.apply_pose_edit().expect("apply");
    assert!(bits_eq(
        placed_pose(&app.model, FeatureId(2)),
        [5.0, 6.0, 7.0, 0.0, 0.0, 10.0]
    ));
    assert!(
        app.status.contains("all joints converged"),
        "auto re-solve ran: {}",
        app.status
    );
    // fields re-prefill from the settled written pose
    assert!(bits_eq(app.edit_pose, [5.0, 6.0, 7.0, 0.0, 0.0, 10.0]));

    // ONE-PATH LAW: the same edit done by hand through Timeline::set_op
    // produces a byte-identical canonical model (the editor runs no
    // parallel mutation path).
    let mut refm = parse_model(src, "nojoint.pcm").expect("parses");
    refm.graph
        .set_op(
            FeatureId(2),
            GeoNode::Placed {
                body: FeatureId(1),
                x: 5.0,
                y: 6.0,
                z: 7.0,
                rx: 0.0,
                ry: 0.0,
                rz: 10.0,
            },
        )
        .expect("set_op is the existing primitive");
    assert_eq!(
        physcad::model::canonical_pcm(&app.model).unwrap(),
        physcad::model::canonical_pcm(&refm).unwrap(),
        "editor apply == hand set_op, byte-identical canonical re-emit"
    );
    // canonical re-emit is canonical: reparse + re-emit is identity
    let pcm = physcad::model::canonical_pcm(&app.model).unwrap();
    let again = physcad::model::canonical_pcm(&parse_model(&pcm, "nojoint.pcm").unwrap()).unwrap();
    assert_eq!(pcm, again);

    // Apply with the editor closed is a sharp no-op
    app.cancel_pose_edit();
    assert!(app.apply_pose_edit().is_err(), "editor closed -> no apply");
}

// ---- B: auto re-solve on Apply, placements track with exact numbers -
// Mirrors m11c_gates::gate_resolve_on_edit_placements_track_with_exact_
// numbers: the written-pinned closed forms move BIT-EXACT with the
// edited pose; the untouched LM anchors reproduce.

#[test]
fn apply_auto_resolves_and_placements_track_with_exact_numbers() {
    // (1) plane mover: coincident_plane pins only the NORMAL
    // coordinate — the written in-plane position stands. Edit blk
    // written z 0->10: the solved pose lands at bit-exact (0,12,10).
    let mut app = app_for("m11c-mates.pcm");
    app.open_pose_editor(FeatureId(6)).expect("opens blk");
    app.set_pose_field(2, 10.0).expect("z 0->10");
    app.apply_pose_edit().expect("apply auto-solves");
    assert!(
        app.status.contains("all joints converged"),
        "auto re-solve converged: {}",
        app.status
    );
    let sha = app.last_sha.clone().expect("solve ran (sha anchor set)");
    assert!(
        app.status.contains(&format!("sha256 {}..", &sha[..16])),
        "status carries the determinism anchor: {}",
        app.status
    );
    let blk = placed_pose(&app.model, FeatureId(6));
    assert!(
        bits_eq(blk, [0.0, 12.0, 10.0, 0.0, 0.0, 0.0]),
        "plane in-plane edit tracks to bit-exact (0, 12, 10), got {blk:?}"
    );
    // untouched anchors reproduce (m11c-D law): post stays on the
    // pinned station (LM 1e-8), pin stays bit-exact on the sphere.
    let post = placed_pose(&app.model, FeatureId(7));
    assert!(
        close(&post, [38.0, 12.0, 0.0, 0.0, 0.0, 0.0], 1e-8),
        "post anchor survives the blk edit: {post:?}"
    );
    let pin = placed_pose(&app.model, FeatureId(8));
    assert!(
        bits_eq(pin, [20.0, 32.0, 28.0, 0.0, 0.0, 0.0]),
        "untouched pin reproduces its exact sphere anchor: {pin:?}"
    );
    // WARN rows are the engine's VERBATIM lines (GUI == CLI rows)
    let pcm = physcad::model::canonical_pcm(&app.model).unwrap();
    let cli = parse_model(&pcm, "m11c-mates.pcm").expect("solved file reparses");
    let (cli_text, js) = joint::solve_text(&cli, "m11c-mates.pcm").expect("CLI solve body");
    let words: Vec<&str> = app.joint_rows.iter().map(|r| r.word).collect();
    assert_eq!(words, ["WARN", "WARN", "WARN", "WARN"]);
    for (g, e) in app.joint_rows.iter().zip(js.rows.iter()) {
        assert_eq!(g.warn, e.warn, "WARN lines verbatim, same order");
        assert!(
            cli_text.contains(&e.warn),
            "the WARN text is the CLI body's: {}",
            e.warn
        );
    }
    // fields re-prefill to the SETTLED pose after auto-solve
    assert!(bits_eq(app.edit_pose, [0.0, 12.0, 10.0, 0.0, 0.0, 0.0]));

    // (2) sphere mover: the distance closed form pins the radius on
    // the WRITTEN side. Flip pin's written pose across the anchor
    // (y 46 -> -20): the solved pose lands at bit-exact (20,-4,28) —
    // the body never jumps through the anchor, the EDIT selects the
    // side and the exact number tracks it.
    let mut app2 = app_for("m11c-mates.pcm");
    app2.open_pose_editor(FeatureId(8)).expect("opens pin");
    assert!(bits_eq(app2.edit_pose, [20.0, 46.0, 28.0, 0.0, 0.0, 0.0]));
    app2.set_pose_field(1, -20.0).expect("y 46 -> -20");
    app2.apply_pose_edit().expect("apply auto-solves");
    assert!(
        app2.status.contains("all joints converged"),
        "{}",
        app2.status
    );
    let pin2 = placed_pose(&app2.model, FeatureId(8));
    assert!(
        bits_eq(pin2, [20.0, -4.0, 28.0, 0.0, 0.0, 0.0]),
        "written-side sphere law tracks the pose edit to bit-exact y = 14 - 18, got {pin2:?}"
    );
    let blk2 = placed_pose(&app2.model, FeatureId(6));
    assert!(
        bits_eq(blk2, [0.0, 12.0, 0.0, 0.0, 0.0, 0.0]),
        "untouched plane anchor reproduces: {blk2:?}"
    );
    let post2 = placed_pose(&app2.model, FeatureId(7));
    assert!(
        close(&post2, [38.0, 12.0, 0.0, 0.0, 0.0, 0.0], 1e-8),
        "post anchor survives the pin edit: {post2:?}"
    );
}

// ---- B: the UNSOLVED rollback face (headless law mirrored) ----------

#[test]
fn unsolved_auto_solve_never_writes_placements_back() {
    // contradictory plane pair (m11c CONFLICT_SRC shape): the LM
    // cannot converge -> UNSOLVED rows and the placement is NEVER
    // written back: the mover keeps exactly the WRITTEN pose the
    // editor applied, no solver partial point.
    let src = "\
a_body@1 = box(10, 10, 10)
blk_body@2 = box(10, 10, 10)
pa@3   = component(a_body, 0, 0, 0)
blk@4  = component(blk_body, 0, 0, 30)
pl_a@5 = cplane(0, 0, 0, 0, 1, 0)
pl_b2@6 = cplane(0, 15, 0, 0, 1, 0)
pl_blk@7 = cplane(0, 5, 0, 0, 1, 0)
asm@8  = assembly(pa, blk)
j1@9   = coincident_plane(pl_a, pl_blk, blk)
j2@10  = coincident_plane(pl_b2, pl_blk, blk)
";
    let model = parse_model(src, "conflict.pcm").expect("parses");
    let mut app = AssemblyApp::new(model, "conflict.pcm".into()).expect("builds");
    app.open_pose_editor(FeatureId(4)).expect("opens blk");
    app.set_pose_field(2, 50.0).expect("z 30 -> 50");
    app.apply_pose_edit()
        .expect("apply runs; the auto-solve honestly fails");
    assert!(
        app.status.contains("UNSOLVED") && app.status.contains("placements not written back"),
        "status carries the CLI's honest failure line: {}",
        app.status
    );
    assert!(app.status_err, "failure face is the error color");
    let blk = placed_pose(&app.model, FeatureId(4));
    assert!(
        bits_eq(blk, [0.0, 0.0, 50.0, 0.0, 0.0, 0.0]),
        "UNSOLVED never writes back: the node holds exactly the written edit, got {blk:?}"
    );
    let states: Vec<&str> = app.comp_rows.iter().map(|r| r.state).collect();
    assert_eq!(states, ["FIXED", "UNSOLVED"], "worst-word face on the row");
    let words: Vec<&str> = app.joint_rows.iter().map(|r| r.word).collect();
    assert_eq!(words, ["UNSOLVED", "UNSOLVED"]);
    // fields re-prefill to the standing written pose, not a solver point
    assert!(bits_eq(app.edit_pose, [0.0, 0.0, 50.0, 0.0, 0.0, 0.0]));
}
