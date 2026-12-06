// PHYSCAD-M12d engine gates: interference face-pair attribution.
// Every named pair is hand-verified from the example geometry (the
// comments state the mm arithmetic); the pinned face-contact zero law
// is re-gated THROUGH the attribution (touch pairs at gap bits 0x0 and
// AND bits 0x0); the pre-M12d CLI format lines are asserted STABLE —
// M12d output is purely additive.
use physcad::assembly::{self, FacePair};
use physcad::model::parse_model;

const ASSEMBLY_SRC: &str = include_str!("../../../examples/m11-assembly.pcm");
const MATES_SRC: &str = include_str!("../../../examples/m11c-mates.pcm");

fn fp(a: &str, b: &str, gap: f64) -> FacePair {
    FacePair {
        a_key: a.to_string(),
        b_key: b.to_string(),
        gap_mm: gap,
    }
}

/// Designed overlap A3 x A4 (lug bites the plate): the 2400 mm^3
/// region is x 5..25, y 0..6, z -10..10 — its only bracketing plane
/// pair is the plate TOP (F1:face:+y at y=+6) against the lug BOTTOM
/// (F2:face:-y at y=+10-10=0): a 6.000000 mm slab, exact f64.
#[test]
fn designed_overlap_names_the_exact_bracketing_face_pair() {
    let m = parse_model(ASSEMBLY_SRC, "examples/m11-assembly.pcm").unwrap();
    let clashes = assembly::interference(&m).unwrap();
    let designed = clashes
        .iter()
        .find(|c| (c.a.0, c.b.0) == (3, 4))
        .expect("pair A3 x A4 reported");
    assert_eq!(
        designed.overlap_mm3, 2400.0,
        "AND volume untouched by attribution"
    );
    assert_eq!(
        designed.face_pairs,
        vec![fp("F1:face:+y", "F2:face:-y", 6.0)],
        "exact hand-verified pair, gap = the 6 mm bite"
    );
    assert_eq!(designed.face_pairs[0].gap_mm.to_bits(), 6.0f64.to_bits());
}

/// Face contact A3 x A5 (lug sits flush under the plate): AND stays
/// exactly +0.0 (pinned law re-gated THROUGH attribution) and the
/// named touch pair is plate BOTTOM (F1:face:-y at y=-6) against the
/// lug TOP (F2:face:+y at y=-16+10=-6), gap exactly 0.0 bits.
#[test]
fn face_contact_names_the_touch_pair_at_zero_bits() {
    let m = parse_model(ASSEMBLY_SRC, "examples/m11-assembly.pcm").unwrap();
    let clashes = assembly::interference(&m).unwrap();
    let contact = clashes
        .iter()
        .find(|c| (c.a.0, c.b.0) == (3, 5))
        .expect("pair A3 x A5 reported");
    assert_eq!(
        contact.overlap_mm3.to_bits(),
        0.0f64.to_bits(),
        "the zero law survives: naming never perturbs the AND"
    );
    assert_eq!(
        contact.face_pairs,
        vec![fp("F1:face:-y", "F2:face:+y", 0.0)]
    );
    assert_eq!(
        contact.face_pairs[0].gap_mm.to_bits(),
        0.0f64.to_bits(),
        "touch gap is exactly +0.0"
    );
}

/// False-positive refusal: lb1 and lb2 SHARE body F2 and their x/z
/// planes are literally COPLANAR (both x 5..25, both z -10..10), but
/// their face regions are disjoint in-plane (y 0..20 vs -26..-6) —
/// no pair is named for this pure gap.
#[test]
fn coplanar_but_disjoint_faces_name_nothing() {
    let m = parse_model(ASSEMBLY_SRC, "examples/m11-assembly.pcm").unwrap();
    let clashes = assembly::interference(&m).unwrap();
    let gap = clashes
        .iter()
        .find(|c| (c.a.0, c.b.0) == (4, 5))
        .expect("pair A4 x A5 reported");
    assert_eq!(gap.overlap_mm3.to_bits(), 0.0f64.to_bits());
    assert!(
        gap.face_pairs.is_empty(),
        "coplanar declaring planes with disjoint regions stay unnamed: {:?}",
        gap.face_pairs
    );
}

/// The plane-mate path the brief names: after `physcad solve`'s own
/// solver writes the exact placements, the solved coincident_plane
/// pair A5 x A6 reports its contact — plate top F1:face:+y (y=+6) x
/// block bottom F2:face:-y (y=+12-6=+6) — at zero bits; every other
/// pair (true gaps) names nothing.
#[test]
fn solved_plane_mate_names_its_contact_pair() {
    let mut m = parse_model(MATES_SRC, "examples/m11c-mates.pcm").unwrap();
    let js = physcad::joint::solve_joints(&mut m).expect("all mates converge");
    assert!(js.all_solved);
    let clashes = assembly::interference(&m).unwrap();
    assert_eq!(clashes.len(), 6);
    let mated = clashes
        .iter()
        .find(|c| (c.a.0, c.b.0) == (5, 6))
        .expect("pair A5 x A6 reported");
    assert_eq!(mated.overlap_mm3.to_bits(), 0.0f64.to_bits());
    assert_eq!(mated.face_pairs, vec![fp("F1:face:+y", "F2:face:-y", 0.0)]);
    for c in clashes.iter().filter(|c| (c.a.0, c.b.0) != (5, 6)) {
        assert!(
            c.face_pairs.is_empty(),
            "gap pair A{} x A{} names nothing: {:?}",
            c.a.0,
            c.b.0,
            c.face_pairs
        );
    }
}

/// Format stability law: every pre-M12d line survives VERBATIM (the
/// golden below was recorded from the pre-M12d binary at 9d233b4);
/// the new face-pair lines are pure insertions — stripping every
/// indented pair/touch line from the new text reproduces the old
/// text byte for byte.
#[test]
fn cli_output_is_additive_and_old_lines_are_stable() {
    // recorded from the pre-M12d binary (main @ 9d233b4), file arg
    // "m12d.pcm"; kept as a line list because Rust string
    // continuations eat leading spaces.
    const OLD_GOLDEN: &[&str] = &[
        "model:        m12d.pcm (assembly asm@6)",
        "components:   3",
        "pairs (kernel AND, id order; face contact reports exactly 0.0):",
        "  A3 pa             x A4 lb1            : overlap  2400.000000 mm^3  <-- INTERFERENCE",
        "  A3 pa             x A5 lb2            : overlap     0.000000 mm^3",
        "  A4 lb1            x A5 lb2            : overlap     0.000000 mm^3",
        "interferences: 1 of 3 pair(s)",
    ];
    let m = parse_model(ASSEMBLY_SRC, "m12d.pcm").unwrap();
    let text = assembly::interference_text(&m, "m12d.pcm").unwrap();
    for line in OLD_GOLDEN {
        assert!(
            text.lines().any(|l| l == *line),
            "old-format line lost: {line:?}"
        );
    }
    let stripped: Vec<&str> = text
        .lines()
        .filter(|l| !l.starts_with("    pair   ") && !l.starts_with("    touch  "))
        .collect();
    assert_eq!(
        stripped, OLD_GOLDEN,
        "M12d output is PURELY additive (strip new lines => old lines)"
    );
    assert!(
        text.contains(
            "    pair   F1:face:+y x F2:face:-y  (region bracketed     6.000000 mm apart)"
        ),
        "designed pair line present: {text}"
    );
    assert!(text.contains(
        "    touch  F1:face:-y x F2:face:+y  (exact face contact \u{2014} AND 0.0, pinned zero law)"
    ));
}

/// Determinism (in-process half of the C gate; the cross-process sha
/// x2 half is tests/m12d_determinism.rs): two independent
/// parse+evaluate+attribute runs are byte-identical, attribution
/// included.
#[test]
fn interference_text_with_attribution_is_byte_identical_across_runs() {
    let t1 = assembly::interference_text(&parse_model(ASSEMBLY_SRC, "m12d.pcm").unwrap(), "m12d")
        .unwrap();
    let t2 = assembly::interference_text(&parse_model(ASSEMBLY_SRC, "m12d.pcm").unwrap(), "m12d")
        .unwrap();
    assert_eq!(t1, t2);
    let s1 = assembly::interference_text(&parse_model(MATES_SRC, "m12d-m.pcm").unwrap(), "m12d")
        .unwrap();
    let s2 = assembly::interference_text(&parse_model(MATES_SRC, "m12d-m.pcm").unwrap(), "m12d")
        .unwrap();
    assert_eq!(s1, s2);
}
