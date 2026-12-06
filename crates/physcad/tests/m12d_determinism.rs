//! PHYSCAD-M12d determinism gate (C): the face-pair attribution must
//! be process-stable, not just run-stable. `physcad interference` in
//! TWO SEPARATE processes yields byte-identical stdout (sha follows
//! the bytes); the same holds on a SOLVED placement file produced by
//! the CLI solve verb — the touched pair names come out identical
//! across processes, at the same zero bits.
use std::process::Command;

fn cli(bin: &str, args: &[&str]) -> Vec<u8> {
    let out = Command::new(bin).args(args).output().expect("CLI spawn");
    assert!(out.status.success(), "CLI {args:?} must succeed: {out:?}");
    out.stdout
}

#[test]
fn interference_stdout_is_byte_identical_across_two_processes() {
    let bin = env!("CARGO_BIN_EXE_physcad");
    let example = format!(
        "{}/../../examples/m11-assembly.pcm",
        env!("CARGO_MANIFEST_DIR")
    );
    let o1 = cli(bin, &["interference", &example]);
    let o2 = cli(bin, &["interference", &example]);
    assert_eq!(
        o1, o2,
        "two interference processes byte-identical (attribution lines included)"
    );

    // == the in-process engine path the assembly window rides
    let src = std::fs::read_to_string(&example).expect("example readable");
    let m = physcad::model::parse_model(&src, &example).expect("parses");
    let text = physcad::assembly::interference_text(&m, &example).expect("report");
    assert_eq!(
        String::from_utf8(o1).expect("utf8 stdout"),
        text,
        "CLI stdout == in-process report body (one-path law)"
    );
}

#[test]
fn solved_mates_interference_is_process_stable_at_the_zero_bits() {
    let bin = env!("CARGO_BIN_EXE_physcad");
    let tmp = env!("CARGO_TARGET_TMPDIR");
    let example = format!(
        "{}/../../examples/m11c-mates.pcm",
        env!("CARGO_MANIFEST_DIR")
    );
    let solved = format!("{tmp}/m12d-mates-solved.pcm");
    cli(bin, &["solve", &example, "--out", &solved]);
    let o1 = cli(bin, &["interference", &solved]);
    let o2 = cli(bin, &["interference", &solved]);
    assert_eq!(o1, o2, "solved-file interference byte-identical x2");
    let text = String::from_utf8(o1).expect("utf8");
    // the solved plane-mate contact is named, at the zero law
    assert!(
        text.contains("    touch  F1:face:+y x F2:face:-y"),
        "solved contact named across processes: {text}"
    );
    assert!(
        text.contains(": overlap     0.000000 mm^3"),
        "zero law reported across processes: {text}"
    );
    // and the solved file itself is process-stable (solve verb x2)
    let solved2 = format!("{tmp}/m12d-mates-solved-2.pcm");
    cli(bin, &["solve", &example, "--out", &solved2]);
    assert_eq!(
        std::fs::read(&solved).expect("solved 1"),
        std::fs::read(&solved2).expect("solved 2"),
        "solve --out byte-stable x2 (the placements attribution reads)"
    );
}
