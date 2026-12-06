//! M12c determinism gate: a joint CREATED through the GUI's own path
//! — the CLI's `joint_admission` guard + the `Timeline::push` primitive
//! (one mutation path; the viewer ships no grammar and no second
//! writer) — solved through `physcad solve --out` in TWO SEPARATE
//! processes must reproduce a byte-identical solved pcm (sha256
//! follows), equal to the in-process engine path the assembly window
//! rides, with the exact-path solved placement bit-exact.

use physcad::model::{canonical_pcm, joint_admission, parse_model};
use physcad::timeline::{FeatureId, GeoNode};

const BASE_SRC: &str = "\
plate_body@1 = box(40, 10, 30)
blk_body@2   = box(10, 10, 10)
pl@5    = component(plate_body, 0, 0, 0)
blk@6   = component(blk_body, 30, 20, 0)
plt@9   = cplane(0, 5, 0, 0, 1, 0)
blb@10  = cplane(0, -5, 0, 0, 1, 0)
root@11 = assembly(pl, blk)
";

#[test]
fn created_solved_pcm_is_byte_identical_across_two_cli_processes() {
    let tmp = env!("CARGO_TARGET_TMPDIR");

    // The GUI create path, engine-side: the CLI's own admission guard
    // builds the node, Timeline::push writes it (exactly what
    // AssemblyApp::create_joint does).
    let mut m = parse_model(BASE_SRC, "m12c-base.pcm").expect("parses");
    let names: Vec<String> = ["plt", "blb", "blk"]
        .iter()
        .map(|s| s.to_string())
        .collect();
    let ops = [FeatureId(9), FeatureId(10), FeatureId(6)];
    let vals = [0.0; 4];
    physcad::model::joint_arity_guard("coincident_plane", 3).expect("arity passes");
    let node =
        joint_admission("coincident_plane", &m.graph, &names, &ops, &vals).expect("guards pass");
    assert!(matches!(
        node,
        GeoNode::Joint {
            comp: Some(FeatureId(6)),
            d: 0.0,
            ..
        }
    ));
    m.graph.push("joint1", node).expect("push is the primitive");

    let created_path = format!("{tmp}/m12c-created.pcm");
    std::fs::write(&created_path, canonical_pcm(&m).expect("canonical")).expect("write created");

    let bin = env!("CARGO_BIN_EXE_physcad");
    let mut outs: [Option<Vec<u8>>; 2] = [None, None];
    for (n, slot) in outs.iter_mut().enumerate() {
        let outp = format!("{tmp}/m12c-solve-{n}.pcm");
        let st = std::process::Command::new(bin)
            .args(["solve", &created_path, "--out", &outp])
            .status()
            .expect("CLI solve spawn");
        assert!(st.success(), "CLI solve run {n} must converge: {st}");
        *slot = Some(std::fs::read(&outp).expect("solved pcm written"));
    }
    let (o0, o1) = (outs[0].clone().unwrap(), outs[1].clone().unwrap());
    assert_eq!(
        o0, o1,
        "created+solved pcm byte-identical across two CLI processes (sha256 follows)"
    );

    // equal to the in-process engine path (the GUI auto re-solve rides
    // this exact path — one-path law end to end)
    let mut sm = parse_model(
        &std::fs::read_to_string(&created_path).unwrap(),
        "m12c-created.pcm",
    )
    .unwrap();
    let js = physcad::joint::solve_joints(&mut sm).expect("solve");
    assert!(
        js.all_solved,
        "the created joint converges (exact warm start)"
    );
    assert_eq!(canonical_pcm(&sm).unwrap().into_bytes(), o0);

    // exact-number law: the created plane mate lands bit-exact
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
                [30.0, 10.0, 0.0, 0.0, 0.0, 0.0],
                "created-joint solved pose is bit-exact (30, 10, 0)"
            );
        }
        other => panic!("blk must be Placed after solve, got {other:?}"),
    }
}
