//! M12b determinism gate: an EDITED assembly (pose edit applied via
//! the same `Timeline::set_op` primitive the GUI pose editor uses —
//! one mutation path) solved through the CLI `solve --out` verb in TWO
//! SEPARATE processes must reproduce a byte-identical solved pcm (the
//! solved file's sha256 is therefore identical too), and both runs
//! must equal the in-process engine result. This is the hard rule the
//! pose editor's auto re-solve rides on: the edited+solved file sha is
//! reproducible cross-process x2.

use physcad::model::{canonical_pcm, parse_model};
use physcad::timeline::{FeatureId, GeoNode};

const DEMO_SRC: &str = include_str!("../../../examples/m11c-mates.pcm");

#[test]
fn edited_solved_pcm_is_byte_identical_across_two_cli_processes() {
    let tmp = env!("CARGO_TARGET_TMPDIR");

    // The M12b editor's own edit, applied through the existing
    // primitive (mirrors apply_auto_resolves...: blk written z 0 -> 10).
    let mut m = parse_model(DEMO_SRC, "m12b-edited.pcm").expect("parses");
    m.graph
        .set_op(
            FeatureId(6),
            GeoNode::Placed {
                body: FeatureId(2),
                x: 0.0,
                y: 40.0,
                z: 10.0,
                rx: 0.0,
                ry: 0.0,
                rz: 0.0,
            },
        )
        .expect("set_op is the existing edit primitive");
    let edited_path = format!("{tmp}/m12b-edited.pcm");
    std::fs::write(&edited_path, canonical_pcm(&m).expect("canonical")).expect("write edited");

    let bin = env!("CARGO_BIN_EXE_physcad");
    let mut outs: [Option<Vec<u8>>; 2] = [None, None];
    for (n, slot) in outs.iter_mut().enumerate() {
        let outp = format!("{tmp}/m12b-solve-{n}.pcm");
        let st = std::process::Command::new(bin)
            .args(["solve", &edited_path, "--out", &outp])
            .status()
            .expect("CLI solve spawn");
        assert!(st.success(), "CLI solve run {n} must converge: {st}");
        *slot = Some(std::fs::read(&outp).expect("solved pcm written"));
    }
    let (o0, o1) = (outs[0].clone().unwrap(), outs[1].clone().unwrap());
    assert_eq!(
        o0, o1,
        "edited+solved pcm byte-identical across two CLI processes (sha256 follows)"
    );

    // and equal to the in-process engine path (GUI apply rides this
    // exact in-process path — one-path law end to end)
    let mut sm = parse_model(
        &std::fs::read_to_string(&edited_path).unwrap(),
        "m12b-edited.pcm",
    )
    .unwrap();
    let js = physcad::joint::solve_joints(&mut sm).expect("solve");
    assert!(js.all_solved, "the edited assembly converges (warm start)");
    assert_eq!(canonical_pcm(&sm).unwrap().into_bytes(), o0);

    // the exact-number law survives the round trip: the plane mover's
    // written in-plane edit lands bit-exact
    match &sm.graph.feature(FeatureId(6)).expect("blk").op {
        GeoNode::Placed {
            x,
            y,
            z,
            rx,
            ry,
            rz,
            ..
        } => {
            assert_eq!(
                [*x, *y, *z, *rx, *ry, *rz],
                [0.0, 12.0, 10.0, 0.0, 0.0, 0.0],
                "edited pose tracks to the bit-exact solved anchor"
            );
        }
        other => panic!("blk must be Placed after solve, got {other:?}"),
    }
}
