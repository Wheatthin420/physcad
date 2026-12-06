// PHYSCAD-M11 gates: components as placed bodies, deterministic component
// keys + BOM, pairwise interference (exact overlap volumes, face-contact
// zero law), and the joint DATA seam. Volume math and bit-level keys are
// the arbiters, not string checks — with the determinism law (two runs
// byte-identical BOM output) itself gated.
use physcad::assembly;
use physcad::csg;
use physcad::model::parse_model;

const ASSEMBLY_SRC: &str = include_str!("../../../examples/m11-assembly.pcm");

fn eval(src: &str, name: &str) -> (physcad::model::Model, csg::Evaluated) {
    let m = parse_model(src, name).expect("assembly source must parse");
    let ev = csg::evaluate_dag_with(&m.graph, &m.sketches).expect("assembly must evaluate");
    (m, ev)
}

/// D (pinned law): solids touching at a face AND to EXACTLY zero — not
/// "epsilon small". The same pair's union is the exact sum: the kernel
/// welds the contact seam without eating or double-counting volume.
#[test]
fn gate_interference_face_contact_is_exactly_zero() {
    let (m, _ev) = eval(ASSEMBLY_SRC, "examples/m11-assembly.pcm");
    let clashes = assembly::interference(&m).unwrap();
    // pa x lb2: contact at plane y = -6
    let contact = clashes
        .iter()
        .find(|c| (c.a.0, c.b.0) == (3, 5))
        .expect("pair A3 x A5 reported");
    assert_eq!(
        contact.overlap_mm3.to_bits(),
        0.0f64.to_bits(),
        "face contact AND must be exactly +0.0, got {:?}",
        contact.overlap_mm3
    );
    assert!(
        !clashes.iter().any(|c| c.overlap_mm3 < 0.0),
        "AND volumes are never negative"
    );
    // union evidence: the assembly solid is the exact sum (touching adds
    // nothing, subtracts nothing)
    let s = csg::evaluate_with(&m.graph, &m.sketches).unwrap();
    assert!(
        (s.volume_mm3 - (28800.0 + 8000.0 + 8000.0 - 2400.0)).abs() < 1e-9,
        "union overlap-corrected, not summed: {}",
        s.volume_mm3
    );
}

/// D: a designed interference reports its exact overlap volume (boxes
/// are kernel-exact: 20 x 6 x 20 = 2400.0, bit-for-bit).
#[test]
fn gate_interference_designed_overlap_exact() {
    let (m, _ev) = eval(ASSEMBLY_SRC, "examples/m11-assembly.pcm");
    let clashes = assembly::interference(&m).unwrap();
    let designed = clashes
        .iter()
        .find(|c| (c.a.0, c.b.0) == (3, 4))
        .expect("pair A3 x A4 reported");
    assert_eq!(designed.overlap_mm3, 2400.0, "exact AND, no epsilon fudge");
    assert_eq!(clashes.len(), 3, "3 components -> 3 unordered pairs");
    // pairs canonically id-ordered and sorted (re-order-proof report)
    let ids: Vec<(u32, u32)> = clashes.iter().map(|c| (c.a.0, c.b.0)).collect();
    assert_eq!(ids, vec![(3, 4), (3, 5), (4, 5)]);
}

/// C: BOM groups linked copies by SHARED BODY DEFINITION, reports exact
/// per-body volumes and line totals, and rows are ordered by body id.
#[test]
fn gate_bom_quantities_exact_volumes_and_id_order() {
    let (m, _ev) = eval(ASSEMBLY_SRC, "examples/m11-assembly.pcm");
    let rows = assembly::bom(&m).unwrap();
    assert_eq!(rows.len(), 2, "two body definitions");
    assert_eq!((rows[0].body_id.0, rows[0].qty), (1, 1), "plate row first");
    assert_eq!(rows[0].unit_volume_mm3, 28800.0);
    assert_eq!(rows[1].body_id.0, 2);
    assert_eq!(rows[1].qty, 2, "lug_body placed by lb1 + lb2");
    assert_eq!(rows[1].unit_volume_mm3, 8000.0);
    assert_eq!(rows[1].total_volume_mm3, 16000.0, "exact f64 product");
    assert_eq!(
        rows[1]
            .components
            .iter()
            .map(|(id, _)| id.0)
            .collect::<Vec<_>>(),
        vec![4, 5],
        "component keys A4, A5 in id order"
    );
}

/// The determinism law: the BOM and interference readouts are
/// byte-identical across independent parse+evaluate runs (and across
/// component re-ordering — see the gauntlet).
#[test]
fn gate_bom_and_interference_are_byte_identical_across_runs() {
    let t1 = assembly::bom_text(&parse_model(ASSEMBLY_SRC, "a.pcm").unwrap(), "m11").unwrap();
    let t2 = assembly::bom_text(&parse_model(ASSEMBLY_SRC, "a.pcm").unwrap(), "m11").unwrap();
    assert_eq!(t1, t2, "BOM text must be byte-identical");
    let i1 =
        assembly::interference_text(&parse_model(ASSEMBLY_SRC, "a.pcm").unwrap(), "m11").unwrap();
    let i2 =
        assembly::interference_text(&parse_model(ASSEMBLY_SRC, "a.pcm").unwrap(), "m11").unwrap();
    assert_eq!(i1, i2, "interference text must be byte-identical");
    assert!(
        i1.contains("INTERFERENCE"),
        "designed clash flagged in text"
    );
}

/// B gauntlet (M10 pattern): re-order the component statements and the
/// assembly's parts list — ids pinned — then re-evaluate: component
/// keys identical, body volumes bit-identical, root face keys identical,
/// BOM text byte-identical. Placement order is data, never identity.
#[test]
fn gate_component_keys_stable_under_reorder_and_retes() {
    let src_a = "plate_body@1 = box(60, 12, 40)\n\
                 lug_body@2 = box(20, 20, 20)\n\
                 pa@3 = component(plate_body, 0, 0, 0)\n\
                 lb1@4 = component(lug_body, 15, 10, 0)\n\
                 lb2@5 = component(lug_body, -15, 10, 0)\n\
                 asm@6 = assembly(pa, lb1, lb2)\n";
    let src_b = "plate_body@1 = box(60, 12, 40)\n\
                 lug_body@2 = box(20, 20, 20)\n\
                 lb2@5 = component(lug_body, -15, 10, 0)\n\
                 lb1@4 = component(lug_body, 15, 10, 0)\n\
                 pa@3 = component(plate_body, 0, 0, 0)\n\
                 asm@6 = assembly(pa, lb2, lb1)\n";
    let (ma, eva) = eval(src_a, "gauntlet-a.pcm");
    let (mb, evb) = eval(src_b, "gauntlet-b.pcm");

    // component keys (A{id}) identical, in id order
    let parts = |m: &physcad::model::Model| -> Vec<u32> {
        let rid = m.graph.root().unwrap();
        if let physcad::timeline::GeoNode::Assembly { parts } = &m.graph.feature(rid).unwrap().op {
            let mut p: Vec<u32> = parts.iter().map(|f| f.0).collect();
            p.sort();
            p
        } else {
            panic!("root must be the assembly");
        }
    };
    assert_eq!(parts(&ma), parts(&mb), "component keys survive re-order");

    // body volumes bit-identical (BTreeMap by id; bodies evaluated identically)
    for (id, va) in &eva.solids {
        if let Some(vb) = evb.solids.get(id) {
            assert_eq!(
                va.volume().to_bits(),
                vb.volume().to_bits(),
                "F{id} volume must be bit-identical across re-order"
            );
        }
    }

    // root volume: equal (tolerance: kernel batch_union operand order can
    // perturb low bits; the EXACT-double claims are gated on pairs/BOM).
    // Both lugs bite 6 mm into the plate: 28800 + 16000 - 2*2400 = 40000.
    let (sa, sb) = (eva.root.volume_mm3, evb.root.volume_mm3);
    assert!(
        (sa - 40000.0).abs() < 1e-9 && (sb - sa).abs() < 1e-9,
        "root volumes agree: {sa} vs {sb}"
    );

    // root face keys identical (component faces answer to the BODY
    // feature; merged table order differs but no coincident cross-body
    // declarations exist here — FM-3 is not engaged, keys must match)
    let keys = |s: &csg::Solid| -> Vec<String> { s.faces.iter().map(|f| f.key.clone()).collect() };
    assert_eq!(
        keys(&eva.root),
        keys(&evb.root),
        "face keys stable under re-order"
    );

    // BOM text byte-identical (row order is body-id order by construction)
    assert_eq!(
        assembly::bom_text(&ma, "g").unwrap(),
        assembly::bom_text(&mb, "g").unwrap(),
        "BOM must not depend on placement order"
    );
}

/// E (data seam, no solver): joints are timeline citizens — pinned ids,
/// re-emitted canonically, suppression guards named by the joint — but
/// never solids: trailing joint is not the root, and evaluating a union
/// that consumes a joint fails by name.
#[test]
fn gate_joints_are_pinned_data_with_guards_and_never_solids() {
    let (mut m, _ev) = eval(ASSEMBLY_SRC, "examples/m11-assembly.pcm");
    let j = m.graph.find("jfix").unwrap();
    assert_eq!(j.0, 7);
    assert!(m.graph.feature(j).unwrap().op.is_joint());
    assert_eq!(
        m.graph.root().unwrap().0,
        6,
        "trailing joint never the root"
    );
    // canonical re-emission carries the joint back verbatim
    let pcm = physcad::model::canonical_pcm(&m).unwrap();
    let m2 = parse_model(&pcm, "reemit.pcm").unwrap();
    assert_eq!(m2.graph.features, m.graph.features);
    // suppression guard: suppressing a jointed component is refused by
    // the live-consumer rule (both asm and the joint consume lb1; the
    // first live consumer is named). Joint-as-consumer is unit-pinned
    // by name in timeline.rs.
    let e = m
        .graph
        .set_suppressed(physcad::timeline::FeatureId(4), true);
    let err = e.unwrap_err();
    assert!(err.contains("consumes it"), "{err}");
    // a joint used as a boolean operand fails at eval time, by name
    let mut g2 = m.graph.clone();
    use physcad::timeline::GeoNode;
    g2.push(
        "bad",
        GeoNode::Union {
            a: physcad::timeline::FeatureId(4),
            b: j,
        },
    )
    .unwrap();
    let e = csg::evaluate(&g2).expect_err("joint must not be a boolean operand");
    assert!(e.0.contains("jfix") && e.0.contains("joint"), "{e}");
}

/// A: placement transforms are volume-preserving and rotate-about-axis
/// works with the documented order (rotate about the named caxis, then
/// translate); rotated + translated lugs land exactly where designed.
#[test]
fn gate_rotcomponent_places_by_axis_then_translation() {
    // tall lug rotated 90 deg about the Z caxis: w/d swap (x 30 -> z),
    // then translated to sit flush INSIDE the plate edge x=30 with 5 mm
    // of designed overlap: x[25,55] box 30(z)x10(y)x20(x)? -- see math.
    let src = "plate_body@1 = box(60, 12, 40)\n\
               spin@2 = caxis(0, 0, -50, 0, 0, 50)\n\
               bar_body@3 = box(30, 10, 20)\n\
               pb@4 = component(plate_body, 0, 0, 0)\n\
               rb@5 = rotcomponent(bar_body, spin, 90, 32.5, 1, 0)\n\
               asm@6 = assembly(pb, rb)\n";
    let (m, ev) = eval(src, "rot.pcm");
    // bar_body: x[-15,15] y[-5,5] z[-10,10]; rotated 90 about z:
    // x[-5,5] y[-15,15] z[-10,10]; then +(32.5, 1, 0): x[27.5,37.5],
    // y[-14,16]. plate x[-30,30] y[-6,6] z[-20,20].
    // overlap: x[27.5,30]=2.5, y=12, z=20 -> 600.0 exactly.
    let clashes = assembly::interference(&m).unwrap();
    assert_eq!(clashes.len(), 1);
    // tolerance, not exact-bits: a 90-deg kernel rotation leaves a
    // ~1e-16 coordinate residue (NAMING.md M10 note); the exact-bits
    // law is pinned on the unrotated pairs above.
    assert!(
        (clashes[0].overlap_mm3 - 600.0).abs() < 1e-9,
        "rotated overlap exact to kernel noise: {}",
        clashes[0].overlap_mm3
    );
    let s = &ev.root;
    assert!(
        (s.volume_mm3 - (28800.0 + 6000.0 - 600.0)).abs() < 1e-9,
        "union exact with rotated component: {}",
        s.volume_mm3
    );
    // the rotated solid's volume is body-volume exact (rigid transform)
    let comp = ev.solids.get(&physcad::timeline::FeatureId(5)).unwrap();
    let body = ev.solids.get(&physcad::timeline::FeatureId(3)).unwrap();
    assert!(
        (comp.volume() - body.volume()).abs() < 1e-12,
        "placement preserves volume"
    );
}

/// Compat golden: every pre-M11 example file still parses, evaluates,
/// and (geometry-only files) re-emits canonically to an identical
/// feature table; the two M3 volume goldens hold at their recorded bits
/// +/- 1e-6. .pcm v-next is strictly additive.
#[test]
fn gate_old_files_still_parse_and_reemit_identically() {
    let goldens: Vec<(&str, &str, Option<f64>)> = vec![
        (
            "examples/bore-plate.pcm",
            include_str!("../../../examples/bore-plate.pcm"),
            Some(28309.777414),
        ),
        (
            "examples/torus-plate.pcm",
            include_str!("../../../examples/torus-plate.pcm"),
            Some(9903.265535),
        ),
        (
            "examples/m10-pattern.pcm",
            include_str!("../../../examples/m10-pattern.pcm"),
            None,
        ),
    ];
    for (name, src, vol) in goldens {
        let m = parse_model(src, name).unwrap_or_else(|e| panic!("{name}: {e}"));
        let s = csg::evaluate_with(&m.graph, &m.sketches).unwrap_or_else(|e| panic!("{name}: {e}"));
        if let Some(v) = vol {
            assert!(
                (s.volume_mm3 - v).abs() < 1e-6,
                "{name} volume golden drifted: {} vs {v}",
                s.volume_mm3
            );
        }
        let pcm =
            physcad::model::canonical_pcm(&m).unwrap_or_else(|e| panic!("{name}: re-emit: {e}"));
        let m2 = parse_model(&pcm, &format!("{name}.reemit")).unwrap();
        assert_eq!(m2.graph.features, m.graph.features, "{name} re-emit drift");
    }
    // sketch-bearing legacy files still parse and evaluate
    for (name, src) in [
        (
            "examples/sketch-bracket.pcm",
            include_str!("../../../examples/sketch-bracket.pcm"),
        ),
        (
            "examples/sketch-plate.pcm",
            include_str!("../../../examples/sketch-plate.pcm"),
        ),
        (
            "examples/pocket-plate.pcm",
            include_str!("../../../examples/pocket-plate.pcm"),
        ),
        (
            "examples/m9-sketch.pcm",
            include_str!("../../../examples/m9-sketch.pcm"),
        ),
    ] {
        let m = parse_model(src, name).unwrap_or_else(|e| panic!("{name}: {e}"));
        if m.graph.root().is_some() {
            csg::evaluate_with(&m.graph, &m.sketches).unwrap_or_else(|e| panic!("{name}: {e}"));
        }
    }
}

/// Reports refuse non-assembly roots with a named, actionable error
/// (never a panic, never a silent empty table).
#[test]
fn gate_reports_refuse_non_assembly_roots() {
    let src = "plate = box(1,2,3)\nbore = cylinder(0.5,4,8)\npart = cut(plate, bore)\n";
    let m = parse_model(src, "part.pcm").unwrap();
    let e = assembly::bom_text(&m, "part.pcm").unwrap_err();
    assert!(e.contains("not an assembly"), "{e}");
    assert!(e.contains("\"part\""), "error names the root: {e}");
    let e = assembly::interference_text(&m, "part.pcm").unwrap_err();
    assert!(e.contains("not an assembly"), "{e}");
}
