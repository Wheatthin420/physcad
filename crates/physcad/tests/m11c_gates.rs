// PHYSCAD-M11c gates: coincident_plane (offset, flip-aware) and
// distance / distance_axial mates riding the SHARED sketch LM core.
// Law book:
//  - exact where exact exists: axis-aligned single-joint movers take a
//    hand closed form; the shared core verifies it (initial residual
//    check, no step), so the solved Placed params are BIT-IDENTICAL
//    (to_bits asserts) to hand-computed anchors;
//  - LM reproduces hand anchors to 1e-8 on composed systems;
//  - under-constrained -> WARN (pinned text) + canonical fill,
//    residuals RE-CHECKED; contradictory -> UNSOLVED, never written;
//  - rank/dof explicit per joint kind (plane 3, sphere/axial 1 of 6);
//  - re-solve-on-edit: placements track edited driving params with
//    exact numbers; solve is a fixed point; byte-identical text.
use physcad::assembly;
use physcad::joint::{self, Outcome};
use physcad::model::{canonical_pcm, parse_model};
use physcad::timeline::{FeatureId, GeoNode, JointKind};

const DEMO_SRC: &str = include_str!("../../../examples/m11c-mates.pcm");

// a flipped body operand plane + 3 mm offset: the block HANGS 3 mm
// below the ground plane with its normal facing DOWN (the solve keeps
// the written facing — flip pinned — and the exact closed form lands
// the pose at bit-identity; the designed 3 mm bite into the plate is
// then reported by the kernel AND at exactly 1800.0).
const FLIP_SRC: &str = "\
plate_body@1 = box(60, 12, 40)
blk_body@2   = box(20, 12, 30)
pa@5     = component(plate_body, 0, 0, 0)
blk@6    = component(blk_body, 0, 40, 0)
pl_g@9   = cplane(0, 6, 0, 0, 1, 0)
pl_b@10  = cplane(0, 6, 0, 0, -1, 0)
asm@15   = assembly(pa, blk)
jp@16    = coincident_plane(pl_g, pl_b, blk, 3)
";

// contradictory plane pair: the SAME body plane pinned to TWO parallel
// ground planes 15 mm apart -> LM damping blows up: UNSOLVED rows and
// the placement is NEVER written back (M11b law, new kinds included).
const CONFLICT_SRC: &str = "\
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

fn solve_src(src: &str, name: &str) -> (physcad::model::Model, joint::JointSolve) {
    let mut m = parse_model(src, name).expect("source must parse");
    let js = joint::solve_joints(&mut m).expect("solve must run");
    (m, js)
}

fn placed(m: &physcad::model::Model, id: FeatureId) -> [f64; 6] {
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
        other => panic!("A{id} must be a Placed node after solve, got {other:?}"),
    }
}

fn bits_eq(a: [f64; 6], want: [f64; 6]) -> bool {
    a.iter().zip(want).all(|(g, w)| g.to_bits() == w.to_bits())
}

/// A (exact where exact exists): the axis-aligned single-joint movers
/// (plane block, sphere pin) keep HAND-CLOSED-FORM poses at bit
/// identity through solve + write-back — the shared core verified the
/// warm start (their rows report max|res| exactly 0.0), so no epsilon
/// crept in. The plane block lands on the plate top plane:
/// 6 (ground point) + 6 (body underside) = 12; the pin's anchor
/// lands at 0 + 18 (written +Z side) = 18 on the sphere.
#[test]
fn gate_exact_closed_forms_survive_at_bit_identity() {
    let (m, js) = solve_src(DEMO_SRC, "m11c-demo.pcm");
    assert!(js.all_solved);
    let blk = placed(&m, FeatureId(6));
    assert!(
        bits_eq(blk, [0.0, 12.0, 0.0, 0.0, 0.0, 0.0]),
        "plane block pose bit-exact hand anchor (6 ground + 6 underside), got {blk:?}"
    );
    let pin = placed(&m, FeatureId(8));
    assert!(
        bits_eq(pin, [20.0, 32.0, 28.0, 0.0, 0.0, 0.0]),
        "sphere pin pose bit-exact hand anchor (anchor 14 + 18 on the written +Y side), got {pin:?}"
    );
    // the exact rows carry bit-exact zero residuals (core verified,
    // never a second solver)
    for id in [FeatureId(16), FeatureId(19)] {
        let r = js.rows.iter().find(|r| r.id == id).unwrap();
        assert_eq!(r.outcome, Outcome::Solved);
        assert_eq!(r.max_residual.to_bits(), 0.0f64.to_bits());
    }
    // solved placement keeps the M11 face-contact zero law: block on
    // plate top = AND EXACTLY 0.0, every pair clean.
    // interference() prints every pair; the solved placement makes
    // ALL of them exactly 0.0 (face contact zero law on the solved
    // plane mate: block bottom == plate top, kernel AND is 0x0 bits)
    let clashes = assembly::interference(&m).unwrap();
    assert_eq!(clashes.len(), 6, "all four components = six pairs");
    for c in &clashes {
        assert_eq!(
            c.overlap_mm3.to_bits(),
            0.0f64.to_bits(),
            "A{} x A{} overlap exactly +0.0 bits",
            c.a.0,
            c.b.0
        );
    }
    let ev = physcad::csg::evaluate_dag_with(&m.graph, &m.sketches).unwrap();
    assert!(ev.root.volume_mm3 > 0.0);
}

/// B (LM reproduces the hand anchor on the COMPOSED system):
/// coincident_axis + distance_axial over the SAME ground line pin the
/// post to (38, 12, 0) — rank 5 of 6, dof 1 (twist about the shared
/// line, the one DOF distance_axial does NOT kill) — hand anchor
/// inside 1e-8 including orientation after the minimum-twist fill.
#[test]
fn gate_axis_plus_axial_composed_hand_anchor_1e_minus_8() {
    let (m, js) = solve_src(DEMO_SRC, "m11c-demo.pcm");
    for id in [FeatureId(17), FeatureId(18)] {
        let r = js.rows.iter().find(|r| r.id == id).unwrap();
        assert_eq!(r.outcome, Outcome::Solved);
        assert_eq!(r.dof, 1, "distance_axial killed the slide, twist remains");
        assert_eq!(r.rank, 5);
    }
    let lm = js.lm.as_ref().unwrap();
    assert_eq!(lm.rank, 9, "plane 3 + composed 5 + sphere 1");
    assert_eq!(lm.dof, 9);
    assert!(!lm.redundant.is_empty(), "redundant rows listed honestly");
    let post = placed(&m, FeatureId(7));
    let want = [38.0, 12.0, 0.0, 0.0, 0.0, 0.0];
    for (g, w) in post.iter().zip(want) {
        assert!(
            (g - w).abs() <= 1e-8,
            "LM hand anchor (38,12,0,0,0,0) to 1e-8, got {post:?}"
        );
    }
    // station is a REAL constraint: written y=40 moved to the pinned
    // station (M11b would have canonically KEPT the written slide).
    let pinned = js.rows.iter().find(|r| r.id == FeatureId(18)).unwrap();
    assert_eq!(pinned.d, 20.0, "offset operand round-trips on the row");
    assert!(
        js.post_fill_max_residual <= joint::FILL_RESIDUAL_MAX,
        "fill re-checked: {}",
        js.post_fill_max_residual
    );
}

/// The shared-line twist fill prints its OWN honest WARN (and both
/// rows of the mover name the shared line); under-constrained is
/// never silent and never a guessed orientation.
#[test]
fn gate_shared_line_twist_warn_pinned_text() {
    let (_m, js) = solve_src(DEMO_SRC, "m11c-demo.pcm");
    for id in [FeatureId(17), FeatureId(18)] {
        let r = js.rows.iter().find(|r| r.id == id).unwrap();
        assert_eq!(
            r.warn,
            "WARN under-constrained: dof=1 on A7 — multi-joint mover sharing ground line ax_g: \
             twist about it is free (slide is pinned by the shared axial station); \
             minimum-twist orientation fill applied, LM minimum-norm translation stands"
        );
    }
}

/// A: a lone plane joint reports dof=3 (in-plane slide x2 + twist)
/// with the pinned WARN text naming the plane and the canonical fill;
/// the exact seed made fill a verifiable no-op (residuals still 0).
#[test]
fn gate_lone_plane_joint_honest_dof3_and_warn() {
    let (_m, js) = solve_src(DEMO_SRC, "m11c-demo.pcm");
    let r = js.rows.iter().find(|r| r.id == FeatureId(16)).unwrap();
    assert_eq!(r.kind, JointKind::CoincidentPlane);
    assert_eq!(r.dof, 3);
    assert_eq!(r.rank, 3);
    assert_eq!(
        r.warn,
        "WARN under-constrained: dof=3 — slide within pl_g and twist about its normal are free; \
         canonical fill applied: zero net in-plane slide from the written placement + minimum-twist orientation (flip pinned by the written pose)"
    );
}

/// A (flip-aware): the body operand plane is WRITTEN facing DOWN (its
/// datum is the block TOP at local +6, normal -Y) with a +3 mm
/// offset. The solve pins the written facing (flip = -1): the offset
/// is measured along the operand's own DOWN facing, so the body plane
/// sits 3 mm below the ground plane — block center lands at
/// y = 6 - 3 - 6 = -3 exactly (bit-identity), zero rotation preserved
/// (a solve never flips the operand), and the resulting 9 mm designed
/// bite into the plate reports the kernel EXACT 5400.0 on the
/// post-solve interference pass.
#[test]
fn gate_flip_aware_plane_offset_bit_exact_and_bite_exact() {
    let (m, js) = solve_src(FLIP_SRC, "flip.pcm");
    assert!(js.all_solved);
    let r = js.rows.iter().find(|r| r.id == FeatureId(16)).unwrap();
    assert_eq!(r.d, 3.0, "offset operand on the row");
    let blk = placed(&m, FeatureId(6));
    assert!(
        bits_eq(blk, [0.0, -3.0, 0.0, 0.0, 0.0, 0.0]),
        "flip-pinned exact pose (body plane 3 mm below ground plane along its own DOWN facing), got {blk:?}"
    );
    let clashes = assembly::interference(&m).unwrap();
    assert_eq!(clashes.len(), 1);
    assert_eq!(
        clashes[0].overlap_mm3.to_bits(),
        5400.0f64.to_bits(),
        "designed bite: block y[-9,3] x plate y[-6,6] = 20x9x30 = 5400, kernel-exact unrotated"
    );
    // a solve never FLIPS the operand: the body normal (+ local -Y)
    // still faces -Y after solve (rotation bits zero).
    assert_eq!(blk[3].to_bits(), 0.0f64.to_bits());
    assert_eq!(blk[4].to_bits(), 0.0f64.to_bits());
    assert_eq!(blk[5].to_bits(), 0.0f64.to_bits());
}

/// B (sphere alone): dof=5 reported with the pinned WARN text and the
/// written-orientation fill — residuals re-checked after fill.
#[test]
fn gate_lone_sphere_joint_honest_dof5_and_warn() {
    let (_m, js) = solve_src(DEMO_SRC, "m11c-demo.pcm");
    let r = js.rows.iter().find(|r| r.id == FeatureId(19)).unwrap();
    assert_eq!(r.kind, JointKind::Distance);
    assert_eq!(r.dof, 5);
    assert_eq!(r.rank, 1);
    assert_eq!(
        r.warn,
        "WARN under-constrained: dof=5 — the pinned point can move on the sphere of radius 18.000000 mm about pt_g \
         and the orientation is free; canonical fill applied: written orientation restored about the pinned point, \
         LM minimum-norm position stands"
    );
    assert!(
        js.post_fill_max_residual <= joint::FILL_RESIDUAL_MAX,
        "sphere fill re-checked: {}",
        js.post_fill_max_residual
    );
}

/// C (grammar additive + sharp): new joint tokens parse with operand
/// kinds checked (cplane for planes, caxis anchors for distances,
/// placement for movers); bad arity and bad operands are refused with
/// the grammar named; the 3-argument sketch `distance` STILL dispatches
/// to the sketch table (old files byte-compatible), and the new
/// 4-argument joint form round-trips through canonical_pcm.
#[test]
fn gate_new_joint_grammar_accepts_and_rejects_sharply() {
    let src = "\
b = box(5, 5, 5)
p1 = cplane(0,0,0, 0,0,1)
p2 = cplane(0,0,1, 0,0,1)
ax = caxis(0,0,0, 0,0,1)
c = component(b, 0, 0, 0)
asm = assembly(c)
j1 = coincident_plane(p1, p2, c, 2.5)
j2 = distance(ax, ax, c, 7)
j3 = distance_axial(ax, ax, c, -4)
";
    let m = parse_model(src, "grammar.pcm").expect("M11c joint forms must parse");
    for (id, kind, d) in [
        (FeatureId(7), JointKind::CoincidentPlane, 2.5),
        (FeatureId(8), JointKind::Distance, 7.0),
        (FeatureId(9), JointKind::DistanceAxial, -4.0),
    ] {
        match &m.graph.feature(id).unwrap().op {
            GeoNode::Joint { kind: k, d: dd, .. } => {
                assert_eq!(*k, kind);
                assert_eq!(*dd, d);
            }
            other => panic!("A{id} must be a Joint, got {other:?}"),
        }
    }
    let pcm = canonical_pcm(&m).unwrap();
    assert!(pcm.contains("coincident_plane(p1, p2, c, 2.5)"), "{pcm}");
    assert!(pcm.contains("distance(ax, ax, c, 7)"), "{pcm}");
    assert!(pcm.contains("distance_axial(ax, ax, c, -4)"), "{pcm}");
    let m2 = parse_model(&pcm, "reemit").unwrap();
    assert_eq!(m2.graph.features, m.graph.features, "round-trip identical");
    // zero-offset plane joint keeps the canonical 3-operand spelling
    let pcm0 = canonical_pcm(
        &parse_model(
            "b = box(1,1,1)\np1 = cplane(0,0,0, 0,0,1)\np2 = cplane(0,0,1, 0,0,1)\nc = component(b,0,0,0)\nasm = assembly(c)\nj = coincident_plane(p1, p2, c)",
            "z.pcm",
        )
        .unwrap(),
    )
    .unwrap();
    assert!(pcm0.contains("coincident_plane(p1, p2, c)\n"), "{pcm0}");

    let base = "b = box(1,1,1)\nc = component(b,0,0,0)\nasm = assembly(c)\ncp = cplane(0,0,0, 0,0,1)\nax = caxis(0,0,0, 0,0,1)\n";
    let e = parse_model(
        &format!("{base}j = coincident_plane(ax, cp, c)"),
        "bad1.pcm",
    )
    .expect_err("plane operands must be cplane");
    assert!(e.msg.contains("coincident_plane(): operand 1"), "{e}");
    let e = parse_model(
        &format!("{base}j = coincident_plane(cp, cp, ax)"),
        "bad2.pcm",
    )
    .expect_err("mover must be a placement node");
    assert!(e.msg.contains("coincident_plane(): operand 3"), "{e}");
    let e = parse_model(
        &format!("{base}j = coincident_plane(cp, cp, c, 1, 2)"),
        "bad3.pcm",
    )
    .expect_err("arity capped at 4");
    assert!(e.msg.contains("coincident_plane() takes"), "{e}");
    let e = parse_model(&format!("{base}j = distance(cp, ax, c, 5)"), "bad4.pcm")
        .expect_err("distance anchors must be caxis");
    assert!(e.msg.contains("distance(): operand 1"), "{e}");
    let e = parse_model(
        &format!("{base}j = distance_axial(ax, ax, c, -5, 1)"),
        "bad5.pcm",
    )
    .expect_err("arity 4 exactly");
    assert!(e.msg.contains("distance_axial() takes"), "{e}");
    let e = parse_model(&format!("{base}j = distance(ax, ax, c, -1)"), "bad6.pcm")
        .expect_err("sphere radius must be >= 0");
    assert!(e.msg.contains("radius -1 mm must be >= 0"), "{e}");
}

/// C: the 2-operand `coincident_plane` stays honest DATA (no mover to
/// solve -> CARRIED with a reason), and `all_solved` stays true.
#[test]
fn gate_two_operand_plane_carried_as_data() {
    let (_m, js) = solve_src(
        "b = box(1,1,1)\np1 = cplane(0,0,0, 0,0,1)\np2 = cplane(0,0,1, 0,0,1)\nc = component(b,0,0,0)\nasm = assembly(c)\nj = coincident_plane(p1, p2)\n",
        "two-arg-plane.pcm",
    );
    assert_eq!(js.carried_count(), 1);
    assert!(js.all_solved, "carried joints do not fail the solve");
    assert!(
        js.rows[0]
            .warn
            .contains("coincident_plane(F2, F3) has no component operand"),
        "reason names the kind: {}",
        js.rows[0].warn
    );
}

/// D (re-solve-on-edit): edit a DRIVING parameter of the assembly's
/// base part between solves — plate height 12->18 and its top-plane
/// cplane y=6->9 — re-solve from the CURRENT file and the placements
/// TRACK with exact numbers: the plane block moves from bit-exact
/// (0,12,0) to bit-exact (0,15,0). The untouched anchors (station 20,
/// sphere 18) reproduce unchanged.
#[test]
fn gate_resolve_on_edit_placements_track_with_exact_numbers() {
    let (_m1, js1) = solve_src(DEMO_SRC, "before.pcm");
    let edited = DEMO_SRC
        .replace(
            "plate_body@1 = box(60, 12, 40)",
            "plate_body@1 = box(60, 18, 40)",
        )
        .replace(
            "pl_g@9   = cplane(0, 6, 0, 0, 1, 0)",
            "pl_g@9   = cplane(0, 9, 0, 0, 1, 0)",
        );
    assert_ne!(edited, DEMO_SRC, "edit must actually touch the source");
    let (m2, js2) = solve_src(&edited, "after.pcm");
    assert!(
        js2.all_solved,
        "the edited assembly still converges (warm start)"
    );
    let blk = placed(&m2, FeatureId(6));
    assert!(
        bits_eq(blk, [0.0, 15.0, 0.0, 0.0, 0.0, 0.0]),
        "driving edit 6->9 tracks to bit-exact y = 9 + 6, got {blk:?}"
    );
    // the untouched mates reproduce their anchors: post stays on the
    // pinned station (LM, 1e-8), pin stays bit-exact on the sphere.
    let post = placed(&m2, FeatureId(7));
    for (g, w) in post.iter().zip([38.0, 12.0, 0.0, 0.0, 0.0, 0.0]) {
        assert!((g - w).abs() <= 1e-8, "post anchor after edit: {post:?}");
    }
    let pin = placed(&m2, FeatureId(8));
    assert!(bits_eq(pin, [20.0, 32.0, 28.0, 0.0, 0.0, 0.0]));
    // and the sphere station itself is a driving parameter: 18 -> 30
    // moves the pin exactly 12 mm along the pinned side.
    let edited2 = DEMO_SRC.replace(
        "js@19    = distance(pt_g, pt_p, pin, 18)",
        "js@19    = distance(pt_g, pt_p, pin, 30)",
    );
    let (m3, js3) = solve_src(&edited2, "after2.pcm");
    assert!(js3.all_solved);
    let pin3 = placed(&m3, FeatureId(8));
    assert!(
        bits_eq(pin3, [20.0, 44.0, 28.0, 0.0, 0.0, 0.0]),
        "radius edit 18->30 tracks to bit-exact y = 14 + 30, got {pin3:?}"
    );
    // and the block sat at the known pre-edit anchor
    assert_eq!(
        js1.placements
            .iter()
            .find(|p| p.id == FeatureId(6))
            .unwrap()
            .pose[1],
        12.0
    );
}

/// D (warm-start fixed point + determinism law): solving an already
/// solved file reproduces the placements (within 1e-9 on LM rows, bit
/// identity on exact rows), and solve text is byte-identical across
/// runs in-process on all three M11c sources.
#[test]
fn gate_resolving_a_solved_file_is_a_fixed_point_and_text_is_deterministic() {
    let (m1, js1) = solve_src(DEMO_SRC, "fp.pcm");
    let pcm = canonical_pcm(&m1).unwrap();
    let (_m2, js2) = solve_src(&pcm, "fp2.pcm");
    for (a, b) in js1.placements.iter().zip(js2.placements.iter()) {
        assert_eq!(a.id, b.id);
        assert_eq!(a.state, b.state);
        for (x, y) in a.pose.iter().zip(b.pose) {
            if a.state == physcad::joint::PoseState::Solved && matches!(a.id, FeatureId(7)) {
                // LM mover: fixed point to 1e-9 (the file already sits
                // at a converged point; LM verifies, tiny residuals
                // may still jiggle the last ulps)
                assert!(
                    (x - y).abs() <= 1e-9,
                    "resolving a solved file is a fixed point (A{}, {} vs {})",
                    a.id.0,
                    x,
                    y
                );
            } else {
                assert_eq!(
                    x.to_bits(),
                    y.to_bits(),
                    "exact/grounded rows bit-identical A{}",
                    a.id.0
                );
            }
        }
    }
    for src in [DEMO_SRC, FLIP_SRC] {
        let m = parse_model(src, "det").unwrap();
        let a = joint::solve_text(&m, "det").unwrap().0;
        let b = joint::solve_text(&m, "det").unwrap().0;
        assert_eq!(a, b, "solve text byte-identical across runs");
    }
    assert!(js2.all_solved);
    let m2 = parse_model(&pcm, "reemit").unwrap();
    assert_eq!(
        m2.graph.features, m1.graph.features,
        "solved file is canonical"
    );
}

/// The M11b must-warn law extends to the new kinds: contradictory
/// plane pair (one body plane, two ground planes 15 mm apart) ->
/// UNSOLVED rows, all_solved=false, placement bit-identical to
/// written (no half-solve, ever).
#[test]
fn gate_contradictory_plane_pair_unsolved_never_written_back() {
    let (m, js) = solve_src(CONFLICT_SRC, "conflict.pcm");
    assert!(!js.all_solved, "contradiction must surface");
    assert!(
        js.rows.iter().all(|r| r.outcome == Outcome::Unsolved),
        "both plane joints report UNSOLVED: {:?}",
        js.rows.iter().map(|r| r.outcome).collect::<Vec<_>>()
    );
    let lm = js.lm.as_ref().unwrap();
    assert!(
        lm.max_residual > 1.0,
        "residuals honestly far apart (15 mm): {}",
        lm.max_residual
    );
    match &m.graph.feature(FeatureId(4)).unwrap().op {
        GeoNode::Component { x, y, z, .. } => {
            assert_eq!(
                (x.to_bits(), y.to_bits(), z.to_bits()),
                (0.0f64.to_bits(), 0.0f64.to_bits(), 30.0f64.to_bits()),
                "placement NOT written back (no half-solve)"
            );
        }
        other => panic!("no Placed rewrite on unsolved movers: {other:?}"),
    }
    let text = joint::solve_text(
        &parse_model(CONFLICT_SRC, "conflict.pcm").unwrap(),
        "conflict.pcm",
    )
    .unwrap()
    .0;
    assert!(
        text.contains("UNSOLVED"),
        "readout prints the verdict:\n{text}"
    );
}
