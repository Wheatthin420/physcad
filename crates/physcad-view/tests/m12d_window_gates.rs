//! PHYSCAD-M12d window gates: the assembly window renders the BOM
//! sub-table and the collar pair names, riding the existing engine
//! paths — the window NEVER computes. BOM rows must be byte-identical
//! to the `physcad bom` verb body rows; CLASHES rows carry the CLI's
//! own `face_pair_line` texts for designed overlaps AND exact face
//! contacts (zero law visible at the bits), and the amber collar's
//! scene name carries the pair keys.

use physcad_view::assembly_app::AssemblyApp;

fn app_for(example: &str) -> AssemblyApp {
    let path = format!("{}/../../examples/{example}", env!("CARGO_MANIFEST_DIR"));
    let src = std::fs::read_to_string(&path).expect("example model readable");
    let model = physcad::model::parse_model(&src, &path).expect("parses");
    AssemblyApp::new(model, path.into()).expect("assembly window state builds")
}

/// BOM sub-table == the bom verb: the rendered lines are exactly the
/// rows `physcad bom` prints (extracted from bom_text's body), in
/// body-id order — byte-for-face, no viewer-side numbers.
#[test]
fn window_bom_rows_are_byte_identical_to_the_bom_verb() {
    for example in ["m11-assembly.pcm", "m11c-mates.pcm"] {
        let app = app_for(example);
        let path = format!("{}/../../examples/{example}", env!("CARGO_MANIFEST_DIR"));
        let m = app.model.clone();
        let verb = physcad::assembly::bom_text(&m, &path).expect("bom verb body");
        let verb_rows: Vec<&str> = verb
            .lines()
            .filter(|l| l.starts_with("  ") && l.contains("qty="))
            .collect();
        let win = app.bom_lines();
        assert_eq!(
            win, verb_rows,
            "window BOM rows must equal the bom verb rows byte-for-face ({example})"
        );
        assert!(!win.is_empty(), "the corpus models have BOM rows");
    }
    // qty/face-word spot check on the linked-copy law (m11: one body
    // placed twice — the table says qty=2, not two rows)
    let app = app_for("m11-assembly.pcm");
    assert_eq!(app.bom_lines().len(), 2, "two body definitions");
    assert!(
        app.bom_lines()
            .iter()
            .any(|l| l.contains("qty=2") && l.contains("A4 lb1, A5 lb2")),
        "linked copies ride the qty law: {:?}",
        app.bom_lines()
    );
}

/// Collar rows name the offending face pairs: the designed bite gets
/// its bracketing pair + slab, the flush contact gets its touch pair
/// at 0.000000 (zero law), and the plain gap earns no row.
#[test]
fn collar_rows_name_the_offending_face_pairs() {
    // as-written (NOT solved): the demo's fixed(lb1, pa) joint would
    // copy the plate pose onto lb1 and change the bite; the M11
    // designed/contact geometry is what this row test names.
    let mut app = app_for("m11-assembly.pcm");
    app.toggle_interference();
    assert!(app.clash_on);
    let rows = &app.clash_rows;
    assert_eq!(
        rows.len(),
        2,
        "designed pair + touch pair; the gap stays silent"
    );
    let bite = rows
        .iter()
        .find(|r| r.head == "A3 pa x A4 lb1")
        .expect("designed row");
    assert_eq!(bite.volume_word, "2400.000000 mm^3");
    assert_eq!(
        bite.pair_lines,
        vec!["    pair   F1:face:+y x F2:face:-y  (region bracketed     6.000000 mm apart)"]
    );
    let touch = rows
        .iter()
        .find(|r| r.head == "A3 pa x A5 lb2")
        .expect("contact row");
    assert_eq!(
        touch.volume_word, "0.000000 mm^3",
        "zero law on the row face"
    );
    assert_eq!(
        touch.pair_lines,
        vec![
            "    touch  F1:face:-y x F2:face:+y  (exact face contact \u{2014} AND 0.0, pinned zero law)"
        ]
    );
    // the amber collar's scene name carries the pair keys
    let marker = app
        .scene
        .iter()
        .find(|it| it.name.starts_with("interference A3 x A4"))
        .expect("collar marker present");
    assert!(
        marker.name.contains("F1:face:+y x F2:face:-y"),
        "collar name carries the pair: {:?}",
        marker.name
    );
    // toggling off clears the rows (state face)
    app.toggle_interference();
    assert!(app.clash_rows.is_empty(), "hidden means no rows");
}

/// The BOM toggle is pure state: on == rendered rows, off == hidden,
/// the model bytes never move.
#[test]
fn bom_toggle_is_state_only_and_untouches_the_model() {
    let mut app = app_for("m11c-mates.pcm");
    let before = physcad::model::canonical_pcm(&app.model).expect("canonical");
    app.toggle_bom();
    assert!(app.bom_on);
    assert_eq!(app.bom_lines().len(), 4, "four body definitions");
    assert!(app.status.contains("bom: 4 body definition(s)"));
    app.toggle_bom();
    assert!(!app.bom_on);
    let after = physcad::model::canonical_pcm(&app.model).expect("canonical");
    assert_eq!(before, after, "the BOM toggle never mutates the model");
}
