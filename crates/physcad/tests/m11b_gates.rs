// PHYSCAD-M11b gates: the place-from-joint solver on the two pinned
// joint kinds. `fixed` = zero-solver EXACT transform copy (bit-identity
// asserts); `coincident_axis` = 6-DOF LM on the shared sketch-solver
// core, with hand-computed placements reproduced on fully constrained
// problems, HONEST under-constraint reporting (dof + pinned WARN text +
// deterministic canonical fill re-checked, never silent), contradictory
// systems reported UNSOLVED and NOT written back, solve->interference
// composition on the SOLVED placement (AND marker + nonzero volume on
// collision), and the determinism law byte-identical across runs.
use physcad::assembly;
use physcad::csg;
use physcad::joint::{self, Outcome};
use physcad::model::parse_model;
use physcad::timeline::{FeatureId, GeoNode};

const DEMO_SRC: &str = include_str!("../../../examples/m11b-solved.pcm");
const LEGACY_SRC: &str = include_str!("../../../examples/m11-assembly.pcm");

// fixed chain: flange + lug written loose, both fixed to the plate ->
// exact copies; the copies bury inside the plate (designed collision
// to exercise the post-solve interference re-check).
const FIXED_SRC: &str = "\
plate_body@1 = box(60, 12, 40)
flange_body@2 = box(20, 6, 20)
lug_body@3 = box(20, 6, 20)
pa@4 = component(plate_body, 0, 0, 0)
fb@5 = component(flange_body, 45, 20, 0)
lg@6 = component(lug_body, -45, 20, 0)
asm@7 = assembly(pa, fb, lg)
jf@8 = fixed(pa, fb)
jg@9 = fixed(fb, lg)
";

// fully constrained by TWO coincident-axis joints (world Y line at
// x=10,z=10 and world X line at y=8,z=10): hand-computed pose is
// (10, 8, 10) with a 90-deg rotation about Y (orientation-free line
// joints allow the -90 twin; both are the SAME rotated box).
const TWO_SRC: &str = "\
plate_body@1 = box(60, 12, 40)
blk_body@2   = box(20, 10, 20)
pa@3    = component(plate_body, 0, 0, 0)
blk@4   = placed(blk_body, 25, 15, -4, 0, 20, 0)
ax1g@5  = caxis(10, -20, 10, 10, 40, 10)
ax1b@6  = caxis(0, -5, 0, 0, 5, 0)
ax2g@7  = caxis(-30, 8, 10, 30, 8, 10)
ax2b@8  = caxis(0, 0, -10, 0, 0, 10)
asm@9   = assembly(pa, blk)
j1@10   = coincident_axis(ax1g, ax1b, blk)
j2@11   = coincident_axis(ax2g, ax2b, blk)
";

// contradictory: ONE body axis asked to sit on TWO parallel ground
// axes 40 mm apart -> never converges; must be reported UNSOLVED and
// the placement must NOT be written back (no half-solve, ever).
const STALL_SRC: &str = "\
anchor_body@1 = box(10, 10, 10)
blk_body@2 = box(10, 10, 10)
pa@3 = component(anchor_body, 0, 0, 0)
blk@4 = component(blk_body, 20, 0, 0)
ax1g@5 = caxis(0, -10, 0, 0, 10, 0)
ax2g@6 = caxis(40, -10, 0, 40, 10, 0)
axb@7  = caxis(0, -5, 0, 0, 5, 0)
asm@8 = assembly(pa, blk)
j1@9 = coincident_axis(ax1g, axb, blk)
j2@10 = coincident_axis(ax2g, axb, blk)
";

fn solve_src(src: &str, name: &str) -> (physcad::model::Model, joint::JointSolve) {
    let mut m = parse_model(src, name).expect("source must parse");
    let js = joint::solve_joints(&mut m).expect("solve must run");
    (m, js)
}

/// A (pinned identity law): fixed joints are a ZERO-SOLVER exact
/// transform copy. Chain jf(pa,fb), jg(fb,lg): every copied parameter
/// is BIT-IDENTICAL to the reference's (to_bits, not epsilon), and the
/// copies carry the target's OWN body.
#[test]
fn gate_fixed_copy_is_bit_exact_transform_identity() {
    let (m, js) = solve_src(FIXED_SRC, "fixed-chain.pcm");
    assert!(js.lm.is_none(), "fixed-only files touch no solver at all");
    assert_eq!(js.rows.len(), 2);
    assert!(
        js.rows.iter().all(|r| r.outcome == Outcome::Copied),
        "both joints copied"
    );
    let pa = match &m.graph.feature(FeatureId(4)).unwrap().op {
        GeoNode::Component { x, y, z, .. } => (*x, *y, *z),
        other => panic!("pa must stay a component node, got {other:?}"),
    };
    for cid in [FeatureId(5), FeatureId(6)] {
        match &m.graph.feature(cid).unwrap().op {
            GeoNode::Component { body, x, y, z } => {
                assert_eq!((*x, *y, *z), pa, "A{cid} params copied exactly");
                assert_eq!(
                    (x.to_bits(), y.to_bits(), z.to_bits()),
                    (pa.0.to_bits(), pa.1.to_bits(), pa.2.to_bits()),
                    "copy is bit-identical, not a near-equal"
                );
                assert_ne!(*body, FeatureId(1), "target keeps its OWN body");
            }
            other => panic!("copied node must keep a placement shape, got {other:?}"),
        }
    }
}

/// C: interference re-checked ON the solved placement — the copied
/// flanges bury inside the plate and the M11 AND law reports their
/// exact (kernel-exact, unrotated pair) overlap with the marker.
#[test]
fn gate_post_solve_interference_exact_and_marker() {
    let (m, _js) = solve_src(FIXED_SRC, "fixed-chain.pcm");
    let clashes = assembly::interference(&m).unwrap();
    assert_eq!(clashes.len(), 3);
    for c in &clashes {
        assert_eq!(
            c.overlap_mm3, 2400.0,
            "solved A{} x A{} AND must be exactly 20x6x20=2400 (bits-exact law for unrotated pairs)",
            c.a.0, c.b.0
        );
    }
    let text = joint::solve_text(
        &parse_model(FIXED_SRC, "fixed-chain.pcm").unwrap(),
        "fixed-chain.pcm",
    )
    .unwrap()
    .0;
    assert!(
        text.contains("<-- INTERFERENCE"),
        "AND marker printed:\n{text}"
    );
    assert!(text.contains("interferences: 3 of 3 pair(s)"));
    assert!(text.contains("interference: run on the SOLVED placement"));
}

/// B: a lone coincident_axis joint solves to the hand-computed
/// placement (38, 12, 0, 0, 0, 0): axes coincide exactly, zero net
/// slide from the written axial offset, minimum-twist orientation.
/// The mover is rewritten as a Placed node.
#[test]
fn gate_coincident_axis_hand_exact_placement() {
    let (m, js) = solve_src(DEMO_SRC, "m11b-demo.pcm");
    assert!(js.all_solved);
    let GeoNode::Placed {
        body,
        x,
        y,
        z,
        rx,
        ry,
        rz,
    } = &m.graph.feature(FeatureId(4)).unwrap().op
    else {
        panic!("solved mover must be rewritten as a Placed node");
    };
    assert_eq!(*body, FeatureId(2), "body reference survives solve");
    let want = [38.0, 12.0, 0.0, 0.0, 0.0, 0.0];
    let got = [*x, *y, *z, *rx, *ry, *rz];
    for (g, w) in got.iter().zip(want) {
        assert!(
            (g - w).abs() <= 1e-8,
            "hand-computed solved pose (mm, deg), got {got:?}"
        );
    }
    assert!(js.post_fill_max_residual <= joint::FILL_RESIDUAL_MAX);
    // grounded: the plate carried no joint and did not move, bit-exact
    match &m.graph.feature(FeatureId(3)).unwrap().op {
        GeoNode::Component { x, y, z, .. } => {
            assert_eq!(
                (x.to_bits(), y.to_bits(), z.to_bits()),
                (0.0f64.to_bits(), 0.0f64.to_bits(), 0.0f64.to_bits())
            );
        }
        other => panic!("grounded plate untouched: {other:?}"),
    }
    // solved assembly builds clean: kernel AND exactly 0 (2 mm gap)
    let clashes = assembly::interference(&m).unwrap();
    assert_eq!(clashes[0].overlap_mm3.to_bits(), 0.0f64.to_bits());
}

/// B (hard rule): under-constrained != converged silently. dof=2 is
/// reported on the row AND the lm core report, and the pinned WARN
/// line (exact text) names the free directions and the canonical fill.
#[test]
fn gate_underconstrained_reports_honest_pinned_warning() {
    let (_m, js) = solve_src(DEMO_SRC, "m11b-demo.pcm");
    let row = js.rows.iter().find(|r| r.id == FeatureId(8)).unwrap();
    assert_eq!(row.outcome, Outcome::Solved);
    assert_eq!(row.dof, 2, "axis joint alone: rank 4 of 6");
    assert_eq!(row.rank, 4);
    let lm = js.lm.as_ref().expect("lm ran");
    assert_eq!(lm.dof, 2);
    assert_eq!(
        row.warn,
        "WARN under-constrained: dof=2 — slide along ax_g and twist about it are free; \
         canonical fill applied: zero net slide from the written placement + minimum-twist orientation"
    );
    // LM iteration count pinned by the determinism law (pinned opts):
    assert_eq!(lm.iterations, 6);
    assert!(
        lm.max_residual <= 1e-12,
        "LM point met tol: {}",
        lm.max_residual
    );
}

/// B: two perpendicular axis joints fully constrain the mover —
/// rank 6, dof 0, NO canonical fill needed, and the solved transform
/// reproduces the hand-computed pose: center (10, 8, 10), 90 deg about
/// Y (the -90 twin is the same rotated box; asserted via the applied
/// rotation, not raw sign).
#[test]
fn gate_two_axis_fully_constrained_matches_hand_transform() {
    let (m, js) = solve_src(TWO_SRC, "two-axis.pcm");
    assert!(js.all_solved);
    for r in &js.rows {
        assert_eq!(r.outcome, Outcome::Solved);
        assert_eq!(r.dof, 0, "fully constrained");
        assert_eq!(r.rank, 6);
    }
    let lm = js.lm.as_ref().unwrap();
    assert_eq!(lm.rank, 6);
    assert_eq!(lm.dof, 0);
    // orientation-free joints keep redundant alignment/point rows:
    assert!(!lm.redundant.is_empty(), "redundancy reported honestly");
    let GeoNode::Placed {
        x,
        y,
        z,
        rx,
        ry,
        rz,
        ..
    } = &m.graph.feature(FeatureId(4)).unwrap().op
    else {
        panic!("mover rewritten as Placed");
    };
    for (g, w) in [x, y, z].iter().zip([10.0, 8.0, 10.0]) {
        assert!(
            (*g - w).abs() <= 1e-8,
            "hand-computed center, got [{x},{y},{z}]"
        );
    }
    // rotation: a +-90 deg quarter turn about Y, nothing else
    let rads = [rx.to_radians(), ry.to_radians(), rz.to_radians()];
    assert!(rads[0].abs() < 1e-8 && rads[2].abs() < 1e-8, "axis is Y");
    assert!(
        (rads[1].abs() - std::f64::consts::FRAC_PI_2).abs() <= 1e-8,
        "quarter turn about Y, got ry={ry}"
    );
    // AND volume hand-computed: 20 x 3 x 20 = 1200 (rotated pair ->
    // 1e-9 tolerance per the M10 quaternion-residue convention)
    let clashes = assembly::interference(&m).unwrap();
    assert!(
        (clashes[0].overlap_mm3 - 1200.0).abs() < 1e-9,
        "post-solve collision volume: {}",
        clashes[0].overlap_mm3
    );
}

/// C: 'physcad solve' composition shows the collision on the SOLVED
/// placement with the AND marker and the nonzero volume.
#[test]
fn gate_solved_collision_prints_and_marker_with_volume() {
    let text = joint::solve_text(
        &parse_model(TWO_SRC, "two-axis.pcm").unwrap(),
        "two-axis.pcm",
    )
    .unwrap()
    .0;
    let line = text
        .lines()
        .find(|l| l.contains("A3 pa") && l.contains("A4 blk"))
        .expect("pair row present");
    assert!(
        line.contains("1200.000000") && line.contains("<-- INTERFERENCE"),
        "{line}"
    );
}

/// A+B+C: determinism law — same input -> BYTE-IDENTICAL solve text,
/// in-process twice (the LM point, iteration counts, fills and the
/// fixed copies are all deterministic closed forms).
#[test]
fn gate_solve_text_byte_identical_across_runs() {
    for (src, name) in [(DEMO_SRC, "demo"), (FIXED_SRC, "fixed"), (TWO_SRC, "two")] {
        let m = parse_model(src, name).unwrap();
        let a = joint::solve_text(&m, name).unwrap().0;
        let b = joint::solve_text(&m, name).unwrap().0;
        assert_eq!(a, b, "solve text for {name} must be byte-identical");
        assert!(
            a.lines().any(|l| l.starts_with("  A")),
            "{name}: placements section present"
        );
    }
}

/// The must-warn law applies to the LM report too: an unsolvable-by-
/// contradiction system is UNSOLVED, the placements are NOT written
/// back (bit-identical to written), and all_solved goes false (the CLI
/// exit is nonzero).
#[test]
fn gate_contradictory_joints_unsolved_never_written_back() {
    let written = parse_model(STALL_SRC, "stall.pcm").unwrap();
    let (m, js) = solve_src(STALL_SRC, "stall.pcm");
    assert!(!js.all_solved, "contradiction must surface");
    assert!(
        js.rows.iter().all(|r| r.outcome == Outcome::Unsolved),
        "both joints report UNSOLVED: {:?}",
        js.rows.iter().map(|r| r.outcome).collect::<Vec<_>>()
    );
    let lm = js.lm.as_ref().unwrap();
    assert!(
        lm.max_residual > 1e-3,
        "residuals honestly far: {}",
        lm.max_residual
    );
    for (id, want) in [
        (FeatureId(3), [0.0f64, 0.0, 0.0]),
        (FeatureId(4), [20.0f64, 0.0, 0.0]),
    ] {
        match &m.graph.feature(id).unwrap().op {
            GeoNode::Component { x, y, z, .. } => {
                assert_eq!(
                    (x.to_bits(), y.to_bits(), z.to_bits()),
                    (want[0].to_bits(), want[1].to_bits(), want[2].to_bits()),
                    "A{} NOT written back (no half-solve)",
                    id.0
                );
            }
            other => panic!("no Placed rewrite on unsolved movers: {other:?}"),
        }
    }
    // and the original file is untouched on disk-side: solve_text
    // clones; re-parsing gives the same features as before the solve.
    assert_eq!(
        written.graph.features, m.graph.features,
        "model NOT mutated by solve_text path"
    );
}

/// Old-shape joints stay honest DATA: a 2-operand coincident_axis has
/// no mover to solve -> CARRIED with a reason (never a guessed mover);
/// the legacy M11 demo solves its fixed seam and the pre-M11b overlap
/// law re-derives exactly (unrotated pair, bits-exact AND 4800.0).
#[test]
fn gate_two_arg_joints_carried_and_legacy_file_solves_exact() {
    let src = "\
body = box(10, 10, 10)
spin = caxis(0, 0, -50, 0, 0, 50)
c = component(body, 3, 0, 0)
asm = assembly(c)
jax = coincident_axis(spin, spin)
";
    let (_m, js) = solve_src(src, "two-arg.pcm");
    assert_eq!(js.carried_count(), 1);
    assert!(js.all_solved, "carried joints do not fail the solve");
    assert!(
        js.rows[0].warn.contains("no component operand"),
        "reason named: {}",
        js.rows[0].warn
    );

    let (m, js) = solve_src(LEGACY_SRC, "m11-assembly.pcm");
    assert!(js.all_solved);
    assert!(js.rows.iter().all(|r| r.outcome == Outcome::Copied));
    let clashes = assembly::interference(&m).unwrap();
    let pa_lb1 = clashes.iter().find(|c| (c.a.0, c.b.0) == (3, 4)).unwrap();
    assert_eq!(
        pa_lb1.overlap_mm3.to_bits(),
        4800.0f64.to_bits(),
        "fixed(lb1,pa) copies lb1's transform onto pa: plate lands on the lug, AND = 20x12x20 exactly"
    );
    // solved legacy model re-emits and re-parses identical (placed
    // form round-trips through the canonical grammar)
    let pcm = physcad::model::canonical_pcm(&m).unwrap();
    let m2 = parse_model(&pcm, "reemit").unwrap();
    assert_eq!(m2.graph.features, m.graph.features);
    let pcm2 = physcad::model::canonical_pcm(&m2).unwrap();
    assert_eq!(pcm, pcm2, "canonical .pcm fixed point");
    // and the solved assembly still evaluates (kernel rebuild from
    // rewritten placements, bodies shared)
    let ev = csg::evaluate_dag_with(&m.graph, &m.sketches).unwrap();
    assert!(ev.root.volume_mm3 > 0.0);
}

/// Grammar seam: written `placed(...)` nodes parse, evaluate, and are
/// assembly parts like any component; bad joint arity is refused with
/// the grammar named (old 2-arg files unaffected — compat goldens in
/// m11_gates stay green).
#[test]
fn gate_placed_grammar_accepts_and_rejects_sharply() {
    let src = "\
b = box(5, 5, 5)
p = placed(b, 1, 2, 3, 0, 90, 0)
asm = assembly(p)
";
    let m = parse_model(src, "placed.pcm").unwrap();
    let s = csg::evaluate_with(&m.graph, &m.sketches).unwrap();
    assert!(
        (s.volume_mm3 - 125.0).abs() < 1e-9,
        "rotated box keeps its volume"
    );
    let bad = parse_model(
        "b = box(1,1,1)\nc = component(b,0,0,0)\nasm = assembly(c)\nj = coincident_axis(c, c, c)",
        "bad.pcm",
    )
    .expect_err("operands 1-2 must be caxis nodes");
    assert!(bad.msg.contains("operand 1"), "{bad}");
    let bad2 = parse_model(
        "b = box(1,1,1)\nc = component(b,0,0,0)\nasm = assembly(c)\nj = fixed(b, b, b)",
        "bad2.pcm",
    )
    .expect_err("fixed keeps arity 2");
    assert!(bad2.msg.contains("fixed() takes 2 nodes"), "{bad2}");
    let bad3 = parse_model(
        "b = box(1,1,1)\nax = caxis(0,0,0, 0,1,0)\nc = component(b,0,0,0)\nasm = assembly(c)\nj = coincident_axis(ax, ax, ax)",
        "bad3.pcm",
    )
    .expect_err("mover must be a placement node");
    assert!(bad3.msg.contains("operand 3"), "{bad3}");
}
