//! M12a gates: the assembly window's state face verified headless
//! (component rows, verbatim face words, single-pick selection, the
//! one-path Solve anchor, CARRIED surfacing), plus the 3-stage
//! headless capture tier:
//!   stage 1 list idle   — as-written m11c demo (steel/copper/amber/
//!                         violet, movers UNSOLVED in the rows);
//!   stage 2 solved      — after the Solve verb (blue/green/cyan/
//!                         magenta, WARN face words, mate drops
//!                         re-derived in pixels);
//!   stage 3 clash       — m11-assembly solved + Interference on: the
//!                         amber AND-collar marker brackets the
//!                         designed 4800 mm^3 bite (M11 scanline law).
//! The component LIST window itself has no egui pixels headless (no
//! display): its face is state-gated here, exactly like the M8b
//! timeline window precedent (m8b_smoke.rs).

use std::path::Path;

use physcad_view::assembly_app::{AssemblyApp, CLASH_COLOR};
use physcad_view::sha256::sha256_hex;

fn app_for(example: &str) -> AssemblyApp {
    let path = format!("{}/../../examples/{example}", env!("CARGO_MANIFEST_DIR"));
    let src = std::fs::read_to_string(&path).expect("example model readable");
    let model = physcad::model::parse_model(&src, &path).expect("parses");
    AssemblyApp::new(model, path.into()).expect("assembly window state builds")
}

// ---- 1. list rows, stable key order, idle face words ---------------

#[test]
fn component_rows_stable_order_and_idle_words() {
    let app = app_for("m11c-mates.pcm");
    let keys: Vec<&str> = app.comp_rows.iter().map(|r| r.key.as_str()).collect();
    assert_eq!(
        keys,
        ["A5", "A6", "A7", "A8"],
        "id order, never file position"
    );
    let bodies: Vec<&str> = app.comp_rows.iter().map(|r| r.body.as_str()).collect();
    assert_eq!(
        bodies,
        [
            "B1 plate_body",
            "B2 blk_body",
            "B3 post_body",
            "B4 pin_body"
        ],
        "Body column carries the BOM body key (NAMING.md)"
    );
    let place: Vec<&str> = app.comp_rows.iter().map(|r| r.placement.as_str()).collect();
    assert_eq!(
        place,
        ["\u{2014}", "T", "T\u{b7}R", "T"],
        "plate at origin, block translated, post translated+tilted, pin translated"
    );
    let states: Vec<&str> = app.comp_rows.iter().map(|r| r.state).collect();
    assert_eq!(
        states,
        ["FIXED", "UNSOLVED", "UNSOLVED", "UNSOLVED"],
        "idle: grounded part FIXED, movers UNSOLVED until the engine answers"
    );
    // joint face rows, idle: kind heads mirror the solve readout format
    let jr: Vec<(&str, &str)> = app
        .joint_rows
        .iter()
        .map(|r| (r.head.as_str(), r.word))
        .collect();
    assert_eq!(
        jr,
        [
            ("coincident_plane(F9, F10, A6)", "UNSOLVED"),
            ("coincident_axis(F11, F12, A7)", "UNSOLVED"),
            ("distance_axial(F11, F12, A7, 20.000000)", "UNSOLVED"),
            ("distance(F13, F14, A8, 18.000000)", "UNSOLVED"),
        ]
    );
    // one scene item per component, no clash markers yet
    assert_eq!(app.scene.len(), 4);
    assert_eq!(app.comp_of.iter().flatten().count(), 4);
}

// ---- 2. Solve: one-path law (engine body + anchor) + face words ----

#[test]
fn solve_uses_engine_path_and_shows_anchor_and_face_words() {
    let mut app = app_for("m11c-mates.pcm");
    app.solve();
    // the exact `physcad solve` body (solve_text) is what the GUI ran
    let srcfile = format!(
        "{}/../../examples/m11c-mates.pcm",
        env!("CARGO_MANIFEST_DIR")
    );
    let cli_model = app_for("m11c-mates.pcm").model;
    let (cli_text, js) = physcad::joint::solve_text(&cli_model, &srcfile).expect("CLI solve body");
    let want_sha = sha256_hex(cli_text.as_bytes());
    assert_eq!(app.last_sha.as_deref(), Some(want_sha.as_str()));
    assert_eq!(app.last_solve_text.as_deref(), Some(cli_text.as_str()));
    assert!(
        app.status.contains("all joints converged")
            && app
                .status
                .contains(&format!("sha256 {}..", &want_sha[..16])),
        "status carries converged + sha anchor: {}",
        app.status
    );
    assert!(
        app.status.contains("FIXED 0")
            && app.status.contains("SOLVED 0")
            && app.status.contains("WARN 4")
            && app.status.contains("CARRIED 0")
            && app.status.contains("UNSOLVED 0"),
        "face-word counts: {}",
        app.status
    );
    assert!(js.all_solved, "CLI agrees the demo solves");
    // per-joint face words: every m11c mate row carries a WARN fill
    let words: Vec<&str> = app.joint_rows.iter().map(|r| r.word).collect();
    assert_eq!(words, ["WARN", "WARN", "WARN", "WARN"]);
    assert!(
        app.joint_rows
            .iter()
            .all(|r| r.warn.starts_with("WARN under-constrained:"))
    );
    // component states: grounded FIXED, movers WARN (worst word wins)
    let states: Vec<&str> = app.comp_rows.iter().map(|r| r.state).collect();
    assert_eq!(states, ["FIXED", "WARN", "WARN", "WARN"]);
    // placement markers re-read from the solved model (movers rewritten
    // to `placed` in place): post lands axis-aligned, so T only
    let place: Vec<&str> = app.comp_rows.iter().map(|r| r.placement.as_str()).collect();
    assert_eq!(place, ["\u{2014}", "T", "T", "T"]);
    // the applied model equals the CLI's applied solve, byte-identical
    let mut cli_model = app_for("m11c-mates.pcm").model;
    physcad::joint::solve_joints(&mut cli_model).expect("CLI apply");
    assert_eq!(
        physcad::model::canonical_pcm(&app.model).unwrap(),
        physcad::model::canonical_pcm(&cli_model).unwrap(),
        "GUI apply == CLI apply (one path, byte-identical)"
    );
    assert!(
        app.solved_view,
        "solved palette active after a converged solve"
    );
}

// ---- 3. fixed() joints, interference AND-collars (M11 laws) --------

#[test]
fn fixed_joint_reports_fixed_and_interference_draws_collar() {
    let mut app = app_for("m11-assembly.pcm");
    let states: Vec<&str> = app.comp_rows.iter().map(|r| r.state).collect();
    assert_eq!(
        states,
        ["FIXED", "FIXED", "FIXED"],
        "fixed(lb1, pa) mover + unjointed parts: all zero-solver FIXED, idle"
    );
    app.solve();
    assert!(
        app.status.contains("all joints converged"),
        "{}",
        app.status
    );
    assert!(app.status.contains("FIXED 1"), "{}", app.status);
    app.toggle_interference();
    assert!(
        app.status.contains("interferences: 1 of 3 pair(s)"),
        "{}",
        app.status
    );
    let marker = app
        .scene
        .iter()
        .find(|i| i.name.starts_with("interference A3 x A4"))
        .expect("amber collar for the designed bite");
    assert!(
        marker.name.contains("4800.000 mm^3"),
        "collar names the exact kernel AND volume: {}",
        marker.name
    );
    let midx = app
        .scene
        .iter()
        .position(|i| std::ptr::eq(i, marker))
        .unwrap();
    assert_eq!(app.item_color(midx), CLASH_COLOR);
    assert_eq!(app.scene.len(), 4, "3 components + 1 collar");
    // toggle back off
    app.toggle_interference();
    assert_eq!(app.scene.len(), 3);
}

// ---- 4. CARRIED surfaces from the engine's honest refusal ----------

#[test]
fn carried_joint_reports_carried() {
    let src = "b1 = box(10, 10, 10)\n\
        c1@2 = component(b1, 1, 0, 0)\n\
        ax1@3 = caxis(0, 0, 0, 0, 10, 0)\n\
        ax2@4 = caxis(5, 0, 0, 5, 10, 0)\n\
        asm@5 = assembly(c1)\n\
        jx@6 = coincident_axis(ax1, ax2)\n";
    let model = physcad::model::parse_model(src, "carried.pcm").expect("parses");
    let mut app = AssemblyApp::new(model, "carried.pcm".into()).expect("builds");
    app.solve();
    let words: Vec<&str> = app.joint_rows.iter().map(|r| r.word).collect();
    assert_eq!(words, ["CARRIED"], "2-operand joint: engine's honest word");
    assert!(
        app.status.contains("CARRIED 1") && app.status.contains("all joints converged"),
        "{}",
        app.status
    );
    let states: Vec<&str> = app.comp_rows.iter().map(|r| r.state).collect();
    assert_eq!(
        states,
        ["FIXED"],
        "carried joint moves nothing: part stays FIXED"
    );
}

// ---- 5. single-pick selection --------------------------------------

#[test]
fn selection_is_single_pick_and_highlights_viewport() {
    let mut app = app_for("m11c-mates.pcm");
    let idx_of = |id: u32| {
        app.comp_of
            .iter()
            .position(|c| c.is_some_and(|c| c.0 == id))
            .unwrap()
    };
    let i5 = idx_of(5);
    let i6 = idx_of(6);
    let base5 = app.item_color(i5);
    app.select(Some(physcad::timeline::FeatureId(5)));
    let hi5 = app.item_color(i5);
    assert_ne!(base5, hi5, "picked component paints highlighted");
    assert_eq!(
        app.item_color(i6),
        app.scene[i6].color,
        "unpicked untouched"
    );
    // single pick: picking A6 replaces A5, never adds
    app.select(Some(physcad::timeline::FeatureId(6)));
    assert_eq!(app.selected, Some(physcad::timeline::FeatureId(6)));
    assert_eq!(
        app.item_color(i5),
        base5,
        "A5 back to base after replace-pick"
    );
    // re-clicking the picked row clears the pick
    app.select(Some(physcad::timeline::FeatureId(6)));
    assert_eq!(app.selected, None);
    assert_eq!(app.item_color(i6), app.scene[i6].color);
}

// ---- 6. capture tier: 3 stages, pixel-gated like M11/M11c ----------

fn classify(px: &image::Rgba<u8>) -> &'static str {
    // same sampled thresholds as the M11c gate (identical palette)
    let [r, g, b, _] = px.0;
    let (r, g, b) = (i32::from(r), i32::from(g), i32::from(b));
    if g > r + 40 && b > r + 40 {
        "cyan"
    } else if g > r + 30 && b <= r + 40 {
        "green"
    } else if b > r + 25 && r > g + 25 {
        "violet"
    } else if b > r + 25 && g >= r - 5 {
        "blue"
    } else if r > g + 50 && b > g + 25 {
        "magenta"
    } else if r > g + 25 && g > b + 20 {
        "copper"
    } else if r >= g && g > b + 60 {
        "amber"
    } else if (r - g).abs() <= 12 && (g - b).abs() <= 16 && r < 225 && r > 60 {
        "steel"
    } else {
        "other"
    }
}

#[derive(Clone, Debug)]
struct Stage {
    counts: std::collections::BTreeMap<&'static str, u32>,
    bb: std::collections::BTreeMap<&'static str, (u32, u32, u32, u32)>,
}

fn render_stage(items: &[physcad_view::scene::SceneItem], out: &str, w: u32, h: u32) -> Stage {
    // llvmpipe is a SOFTWARE GPU and harness threads run the capture
    // tests of this binary IN PARALLEL: with three concurrent render
    // stages (M12c added stage 5) the full `-j3` suite SIGSEGVed
    // inside the driver, twice, under host memory pressure (re-run
    // of this binary alone passed). Process-wide lock: this binary
    // keeps at most one wgpu device live at a time.
    static GPU: std::sync::OnceLock<std::sync::Mutex<()>> = std::sync::OnceLock::new();
    let _gpu = GPU
        .get_or_init(|| std::sync::Mutex::new(()))
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    let camera = physcad::camera::OrbitCamera {
        target: glam::Vec3::new(0.0, 1.15, 0.0),
        distance: 10.5,
        yaw: std::f32::consts::FRAC_PI_2,
        pitch: 0.45,
        ..Default::default()
    };
    let report =
        physcad_view::renderer::render_scene_png_with_camera(items, Path::new(out), w, h, camera)
            .expect("offscreen capture must succeed (llvmpipe Vulkan fallback)");
    eprintln!(
        "adapter: {} ({} / {})",
        report.adapter_name, report.adapter_device_type, report.adapter_backend
    );
    let img = image::open(out).expect("written PNG must decode");
    assert_eq!((img.width(), img.height()), (w, h));
    let rgba = img.to_rgba8();
    let mut st = Stage {
        counts: Default::default(),
        bb: Default::default(),
    };
    for y in 0..h {
        for x in 0..w {
            let c = classify(rgba.get_pixel(x, y));
            *st.counts.entry(c).or_default() += 1;
            if c == "other" {
                continue;
            }
            let e = st.bb.entry(c).or_insert((w, h, 0, 0));
            e.0 = e.0.min(x);
            e.1 = e.1.min(y);
            e.2 = e.2.max(x);
            e.3 = e.3.max(y);
        }
    }
    eprintln!("stage {out}: counts {:?}", st.counts);
    st
}

fn big(st: &Stage, cls: &str, min: u32) {
    assert!(
        st.counts.get(cls).copied().unwrap_or(0) > min,
        "{cls} must be a big visible blob, counts: {:?}",
        st.counts
    );
}

#[test]
fn assembly_window_captures_three_stages() {
    let tmp = env!("CARGO_TARGET_TMPDIR");

    // ---- stage 1: list idle (as written) ----------------------------
    let idle_app = app_for("m11c-mates.pcm");
    let out1 = format!("{tmp}/physcad-m12a-idle.png");
    let s1 = render_stage(&idle_app.scene, &out1, 960, 540);
    for c in ["steel", "copper", "amber", "violet"] {
        big(&s1, c, 1200);
    }
    assert_eq!(
        idle_app.scene.len(),
        4,
        "one item per component, no collars"
    );
    // idle geometry facts: the block floats ABOVE the plate (its
    // bottom silhouette is above the plate's top silhouette)
    let gap_before = s1.bb["steel"].1 as i64 - s1.bb["copper"].3 as i64;
    eprintln!("idle: copper-above-steel gap {gap_before} px");
    assert!(gap_before >= 20, "block floats 28 mm above the plate");
    // and the post base floats above the plate top
    assert!(
        (s1.bb["amber"].3 as i64) < (s1.bb["steel"].1 as i64) - 15,
        "post base floats above the plate top"
    );

    // ---- stage 2: solved (the Solve verb's pixels) -------------------
    let mut solved_app = app_for("m11c-mates.pcm");
    solved_app.solve();
    assert!(solved_app.solved_view);
    let out2 = format!("{tmp}/physcad-m12a-solved.png");
    let s2 = render_stage(&solved_app.scene, &out2, 960, 540);
    for c in ["blue", "green", "cyan", "magenta"] {
        big(&s2, c, 1200);
    }
    assert!(
        s2.counts.get("amber").copied().unwrap_or(0) < 200,
        "no amber component and NO clash collar in the solved stage: {:?}",
        s2.counts
    );
    // solved facts: block sits ON the plate (silhouettes overlap),
    // post base at the pinned station (plate mid-height)
    let overlap_after = s2.bb["green"].3 as i64 - s2.bb["blue"].1 as i64;
    eprintln!("solved: green-on-blue overlap {overlap_after} px");
    assert!(overlap_after >= 20, "block sits on the plate top plane");
    let blue_mid = ((s2.bb["blue"].1 + s2.bb["blue"].3) / 2) as i64;
    assert!(
        (s2.bb["cyan"].3 as i64 - blue_mid).abs() <= 12,
        "post base at the pinned axial station (plate mid-height)"
    );
    // cross-stage drops, same camera + same ground rest: plate
    // silhouette height calibrates mm/py (12*cos + 40*sin at pitch .45)
    let mm_py = (s2.bb["blue"].3 - s2.bb["blue"].1) as f64 / 28.2;
    let rel = |st: &Stage, mv: &str, plate: &str| -> f64 {
        ((st.bb[mv].1 + st.bb[mv].3) as f64 - (st.bb[plate].1 + st.bb[plate].3) as f64) / 2.0
    };
    for (mv1, mv2, mm) in [
        ("copper", "green", 28.0),
        ("amber", "cyan", 28.0),
        ("violet", "magenta", 14.0),
    ] {
        let dy = rel(&s2, mv2, "blue") - rel(&s1, mv1, "steel");
        eprintln!("drop {mv1}->{mv2}: {dy:.1} px (expect ~{:.0})", mm * mm_py);
        assert!(
            (dy - mm * mm_py).abs() <= mm * mm_py * 0.25,
            "{mv2} fell ~{mm} mm onto its mate"
        );
    }
    // stage 2 at a second size (precedent supports 1280x720)
    let out2b = format!("{tmp}/physcad-m12a-solved-1280.png");
    let s2b = render_stage(&solved_app.scene, &out2b, 1280, 720);
    for c in ["blue", "green", "cyan", "magenta"] {
        big(&s2b, c, 2000);
    }

    // ---- stage 3: clash-highlighted (M11 AND-collar scanline) -------
    let mut clash_app = app_for("m11-assembly.pcm");
    clash_app.solve();
    clash_app.toggle_interference();
    let out3 = format!("{tmp}/physcad-m12a-clash.png");
    let s3 = render_stage(&clash_app.scene, &out3, 960, 540);
    big(&s3, "blue", 5000); // plate
    big(&s3, "green", 1000); // biting lug (palette slot 2)
    assert!(
        s3.counts.get("cyan").copied().unwrap_or(0) > 200,
        "touching lug visible"
    );
    assert!(
        s3.counts.get("amber").copied().unwrap_or(0) > 500,
        "amber AND-collar: {:?}",
        s3.counts
    );
    // M11 scanline law: a horizontal line through the collar crosses
    // blue | amber | green | amber | blue (the bite bracketed by plate)
    let mid = ((s3.bb["amber"].1 + s3.bb["amber"].3) / 2) as u32;
    let rgba3 = image::open(&out3).unwrap().to_rgba8();
    let mut seq: Vec<&str> = Vec::new();
    for x in 0..960u32 {
        let c = classify(rgba3.get_pixel(x, mid));
        if c != "other" && seq.last() != Some(&c) {
            seq.push(c);
        }
    }
    eprintln!("scanline y={mid}: {seq:?}");
    let want = ["blue", "amber", "green", "amber", "blue"];
    assert!(
        seq.windows(want.len()).any(|w| w == want),
        "collar brackets the bite: {seq:?}"
    );
}

// ---- 7. stage 4 (M12b): edited + auto-solved pose -------------------
// The pose editor's face in pixels: pick A6 (blk), edit the written
// pose x 0 -> 10, Apply (writes via set_op + auto re-solves). The
// plane mate pins only the normal coordinate, so the edited in-plane
// position STANDS: the solved block lands bit-exactly at (10, 12, 0)
// and its silhouette slides right by exactly the edit (the root
// bounding box is untouched, so scale + every other component's
// pixels are bit-identical to stage 2).

#[test]
fn assembly_window_captures_stage4_edited_solved_pose() {
    let tmp = env!("CARGO_TARGET_TMPDIR");

    // stage 2 face again, same camera, for the reference bboxes
    let mut solved_app = app_for("m11c-mates.pcm");
    solved_app.solve();
    let out2 = format!("{tmp}/physcad-m12a-solved-ref.png");
    let s2 = render_stage(&solved_app.scene, &out2, 960, 540);

    // the M12b edit: pose editor -> x field 10 -> Apply (auto-solve)
    let mut edit_app = app_for("m11c-mates.pcm");
    edit_app
        .open_pose_editor(physcad::timeline::FeatureId(6))
        .expect("blk opens");
    edit_app.set_pose_field(0, 10.0).expect("x 0 -> 10");
    edit_app
        .apply_pose_edit()
        .expect("apply writes + auto-solves");
    assert!(
        edit_app.status.contains("all joints converged"),
        "auto re-solve converged: {}",
        edit_app.status
    );
    match &edit_app
        .model
        .graph
        .feature(physcad::timeline::FeatureId(6))
        .unwrap()
        .op
    {
        physcad::timeline::GeoNode::Placed {
            x,
            y,
            z,
            rx,
            ry,
            rz,
            ..
        } => assert_eq!(
            [*x, *y, *z, *rx, *ry, *rz],
            [10.0, 12.0, 0.0, 0.0, 0.0, 0.0],
            "edited in-plane x tracks through auto re-solve to the exact anchor (10, 12, 0)"
        ),
        other => panic!("blk must be Placed after auto-solve, got {other:?}"),
    }

    let out4 = format!("{tmp}/physcad-m12a-edited.png");
    let s4 = render_stage(&edit_app.scene, &out4, 960, 540);
    for c in ["blue", "green", "cyan", "magenta"] {
        big(&s4, c, 1200);
    }
    // untouched components paint bit-identical silhouettes (the root
    // bbox is unchanged, so the fit scale is unchanged): stage 2 and
    // stage 4 agree exactly on every other blob
    for c in ["blue", "cyan", "magenta"] {
        assert_eq!(
            s2.bb[c], s4.bb[c],
            "unedited component {c} pixels identical"
        );
    }
    // the block slid 10 mm along world X = screen horizontal (probe-
    // recorded camera law): self-calibrated by the block's own 20 mm
    // screen width (green bb), so the shift must be ~half a block
    let w = (s2.bb["green"].2 - s2.bb["green"].0) as f64; // 20 mm wide
    let dx = s4.bb["green"].0 as f64 - s2.bb["green"].0 as f64;
    eprintln!("stage4: green slide dx {dx:.0} px (expect ~{:.0})", w / 2.0);
    assert!(
        (dx - w / 2.0).abs() <= w * 0.12,
        "block silhouette slides right by ~10 mm (half its own width): dx {dx:.0} px, w {w:.0} px"
    );
    assert!(
        (s4.bb["green"].1 as i64 - s2.bb["green"].1 as i64).abs() <= 2
            && (s4.bb["green"].3 as i64 - s2.bb["green"].3 as i64).abs() <= 2,
        "vertical silhouette unchanged (normal coordinate still pinned at y = 12)"
    );
}

// ---- 8. stage 5 (M12c): joint created + solved ----------------------
// The joint-creation face in pixels: pick the plate-top cplane and
// the block-bottom cplane rows, pick blk as mover, Create (guards pass
// -> Timeline::push + auto re-solve). The exact plane mate lands blk
// bit-exactly at (30, 10, 0): the block DROPS its own height (10 mm),
// the plate's pixels stay bit-identical (root x-span fit invariant),
// and the settled silhouette rests ON the plate top (contact law).

#[test]
fn assembly_window_captures_stage5_joint_created_and_solved() {
    let tmp = env!("CARGO_TARGET_TMPDIR");
    const BASE: &str = "\
plate_body@1 = box(40, 10, 30)
blk_body@2   = box(10, 10, 10)
pl@5    = component(plate_body, 0, 0, 0)
blk@6   = component(blk_body, 30, 20, 0)
plt@9   = cplane(0, 5, 0, 0, 1, 0)
blb@10  = cplane(0, -5, 0, 0, 1, 0)
root@11 = assembly(pl, blk)
";
    let mk = || -> AssemblyApp {
        let model = physcad::model::parse_model(BASE, "m12c-stage5.pcm").expect("parses");
        AssemblyApp::new(model, "m12c-stage5.pcm".into()).expect("assembly window builds")
    };

    // reference face: solved verb with NO joints (blue/green palette,
    // block WRITTEN at y 20: its whole silhouette sits above the
    // plate's on screen)
    let mut ref_app = mk();
    ref_app.solve();
    let out5r = format!("{tmp}/physcad-m12c-joint-ref.png");
    let s5r = render_stage(&ref_app.scene, &out5r, 960, 540);
    big(&s5r, "blue", 1200);
    big(&s5r, "green", 1200);
    assert!(
        s5r.bb["green"].3 < s5r.bb["blue"].1,
        "written block floats above the plate: green {:?} blue {:?}",
        s5r.bb["green"],
        s5r.bb["blue"]
    );

    // the M12c flow: New joint -> two CPLANE picks -> mover pick ->
    // Create (guards admit coincident_plane for the cplane pair)
    let mut app = mk();
    app.begin_joint_creation();
    app.pick_joint_operand(physcad::timeline::FeatureId(9))
        .expect("plt");
    app.pick_joint_operand(physcad::timeline::FeatureId(10))
        .expect("blb");
    app.pick_joint_operand(physcad::timeline::FeatureId(6))
        .expect("blk");
    let id = app
        .create_joint(physcad::timeline::JointKind::CoincidentPlane)
        .expect("guards pass -> create + auto re-solve");
    assert_eq!(id, physcad::timeline::FeatureId(12));
    assert!(
        app.status.contains("joint created: J12 joint1")
            && app.status.contains("all joints converged"),
        "{}",
        app.status
    );
    match &app
        .model
        .graph
        .feature(physcad::timeline::FeatureId(6))
        .unwrap()
        .op
    {
        physcad::timeline::GeoNode::Placed {
            x,
            y,
            z,
            rx,
            ry,
            rz,
            ..
        } => assert_eq!(
            [*x, *y, *z, *rx, *ry, *rz],
            [30.0, 10.0, 0.0, 0.0, 0.0, 0.0],
            "created plane mate solves bit-exact (30, 10, 0)"
        ),
        other => panic!("blk must be Placed after create+solve, got {other:?}"),
    }

    let out5 = format!("{tmp}/physcad-m12c-joint-created.png");
    let s5 = render_stage(&app.scene, &out5, 960, 540);
    for c in ["blue", "green"] {
        big(&s5, c, 1200);
    }
    // the plate paints bit-identical (root x-span is the fit span in
    // both faces -> same scale, same grounding)
    assert_eq!(s5r.bb["blue"], s5.bb["blue"], "plate pixels identical");
    // the block fell 10 mm straight down (the exact mate drop). At
    // the m12a camera a world-y drop projects sub-unity (pitch +
    // perspective): the probe-recorded law is 30..55 px of vertical
    // descent, x drift <= 6 px (perspective only); the block's own
    // screen height (~59 px) is NOT the ruler — the vertical
    // projection factor differs from the silhouette extent
    let dy = (s5.bb["green"].1 as f64) - (s5r.bb["green"].1 as f64);
    let dyb = (s5.bb["green"].3 as f64) - (s5r.bb["green"].3 as f64);
    let dx = ((s5.bb["green"].0 as i64) - (s5r.bb["green"].0 as i64)).abs();
    eprintln!("stage5: green drop top {dy:.0} px bottom {dyb:.0} px, x drift {dx} px");
    assert!(
        (30.0..=55.0).contains(&dy) && (30.0..=55.0).contains(&dyb),
        "block descends ~42 px (10 mm at this camera): {dy:.0}/{dyb:.0}"
    );
    assert!(
        (dy - dyb).abs() <= 3.0,
        "rigid descent, top and bottom agree"
    );
    assert!(
        dx <= 6,
        "no sideways slide (x drift {dx} px is perspective)"
    );
    // contact in pixels: the settled block rests ON the plate — its
    // bottom dips below the plate's top edge and its top still pokes
    // above it (block spans y 5..15 vs plate top at 5)
    assert!(
        s5.bb["green"].3 > s5.bb["blue"].1 && s5.bb["green"].1 < s5.bb["blue"].1,
        "block bottom rests on the plate top: green {:?} blue {:?}",
        s5.bb["green"],
        s5.bb["blue"]
    );
    // and the face words: the created joint reads SOLVED/WARN (dof=3
    // plane fill — the engine's line), never CARRIED/UNSOLVED
    let words: Vec<&str> = app.joint_rows.iter().map(|r| r.word).collect();
    assert!(
        words.iter().all(|w| *w == "WARN"),
        "created plane joint face words: {words:?}"
    );
}

// ---- 9. stage 6 (M12d): BOM visible + clash collar WITH pair name --
// The BOM sub-table rides the bom verb's own rows (rendered, never
// computed — the row equivalence is state-gated here, exactly like the
// list-window precedent: no egui pixels headless). The collar gets
// the M12d treatment: the amber AND-collar's scene name and the
// CLASHES rows carry the engine's face-pair attribution. Model is
// built for the face: a block BITES the plate top by exactly 2 mm
// (AND = 10x2x10 = 200 mm^3 exact, bracketed by plate +y at y=+5 and
// block -y at y=+3) and a linked copy RESTS flush on the same plane
// (AND 0.0, touch pair, zero law), while the two copies share coplanar
// z walls but stay disjoint in-plane — and name nothing (honest).
// The no-joint Solve only flips the palette (blue/green/cyan) so the
// amber collar never confuses the amber idle component.

#[test]
fn assembly_window_captures_stage6_bom_and_pair_named_collar() {
    let tmp = env!("CARGO_TARGET_TMPDIR");
    const SRC: &str = "\
plate_body@1 = box(40, 10, 30)
blk_body@2   = box(10, 10, 10)
pl@3   = component(plate_body, 0, 0, 0)
bite@4 = component(blk_body, 0, 8, 0)
rest@5 = component(blk_body, 15, 10, 0)
asm@6  = assembly(pl, bite, rest)
";
    let model = physcad::model::parse_model(SRC, "m12d-stage6.pcm").expect("parses");
    let mut app = AssemblyApp::new(model, "m12d-stage6.pcm".into()).expect("builds");
    app.solve(); // no joints: palette flip only, geometry untouched
    app.toggle_bom();
    app.toggle_interference();
    assert!(app.bom_on && app.clash_on);

    // ---- BOM face words: window rows == bom verb rows, byte-for-face
    let verb = physcad::assembly::bom_text(&app.model, "m12d-stage6.pcm").expect("bom verb");
    let verb_rows: Vec<&str> = verb
        .lines()
        .filter(|l| l.starts_with("  ") && l.contains("qty="))
        .collect();
    assert_eq!(app.bom_lines(), verb_rows, "window BOM == bom verb rows");
    assert_eq!(verb_rows.len(), 2, "two body definitions");
    assert!(
        verb_rows
            .iter()
            .any(|l| l.contains("qty=2") && l.contains("blk_body")),
        "linked copies counted by qty: {verb_rows:?}"
    );

    // ---- collar rows carry the pair names
    assert_eq!(
        app.clash_rows.len(),
        2,
        "bite pair + touch pair, gap silent"
    );
    let bite = app
        .clash_rows
        .iter()
        .find(|r| r.head == "A3 pl x A4 bite")
        .expect("bite row");
    assert_eq!(bite.volume_word, "200.000000 mm^3");
    assert_eq!(
        bite.pair_lines,
        vec!["    pair   F1:face:+y x F2:face:-y  (region bracketed     2.000000 mm apart)"]
    );
    let rest = app
        .clash_rows
        .iter()
        .find(|r| r.head == "A3 pl x A5 rest")
        .expect("contact row");
    assert_eq!(rest.volume_word, "0.000000 mm^3", "zero law rides the row");
    assert_eq!(
        rest.pair_lines,
        vec![
            "    touch  F1:face:+y x F2:face:-y  (exact face contact \u{2014} AND 0.0, pinned zero law)"
        ]
    );
    let marker = app
        .scene
        .iter()
        .find(|it| it.name.starts_with("interference A3 x A4"))
        .expect("amber collar");
    assert!(
        marker.name.contains("F1:face:+y x F2:face:-y"),
        "collar name carries the pair: {:?}",
        marker.name
    );

    // ---- pixels: collar brackets the bite (M11 scanline law holds
    // through the M12d scene rebuild)
    let out6 = format!("{tmp}/physcad-m12d-bom-clash.png");
    let s6 = render_stage(&app.scene, &out6, 960, 540);
    big(&s6, "blue", 5000); // plate
    big(&s6, "green", 400); // biting block
    big(&s6, "cyan", 400); // resting linked copy
    assert!(
        s6.counts.get("amber").copied().unwrap_or(0) > 300,
        "amber AND-collar: {:?}",
        s6.counts
    );
    let mid = ((s6.bb["amber"].1 + s6.bb["amber"].3) / 2) as u32;
    let rgba6 = image::open(&out6).unwrap().to_rgba8();
    let mut seq: Vec<&str> = Vec::new();
    for x in 0..960u32 {
        let c = classify(rgba6.get_pixel(x, mid));
        if c != "other" && seq.last() != Some(&c) {
            seq.push(c);
        }
    }
    eprintln!("stage6 scanline y={mid}: {seq:?}");
    let want = ["blue", "amber", "green", "amber", "blue"];
    assert!(
        seq.windows(want.len()).any(|w| w == want),
        "pair-named collar brackets the 2 mm bite: {seq:?}"
    );

    // ---- byte-stability x2 across render processes (promotion anchor)
    let out6b = format!("{tmp}/physcad-m12d-bom-clash-b.png");
    let _ = render_stage(&app.scene, &out6b, 960, 540);
    let (b1, b2) = (
        std::fs::read(&out6).expect("png1"),
        std::fs::read(&out6b).expect("png2"),
    );
    assert_eq!(
        sha256_hex(&b1),
        sha256_hex(&b2),
        "stage-6 png byte-stable across two render stages"
    );
    eprintln!("stage6 png sha256 {}", sha256_hex(&b1));
}
