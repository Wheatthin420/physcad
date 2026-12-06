//! Milestone-9 render gate: the all-entity-kinds sketch (rect/polygon,
//! ellipse, spline, cline construction) must solve from the .pcm file at
//! dof 0, and the solved curves must render headless through the real
//! wgpu pipeline — counted as pixels, not eyeballed. Construction
//! entities render DASHED: the amber scanline run-count probe proves the
//! gaps are real geometry, not a color swap. docs/m9-sketch.png is the
//! committed artifact of this capture.

use std::collections::HashMap;
use std::path::Path;

use physcad::model::parse_model;
use physcad::sketch::solver::{SolveStatus, solve};

#[test]
fn m9_sketch_solves_from_file_and_renders_headless() {
    // (a) solve gate straight from the .pcm text
    let model = parse_model(
        physcad_view::scene::M9_MODEL_SRC,
        physcad_view::scene::M9_MODEL_NAME,
    )
    .unwrap();
    let (_solved, rep) = solve(&model.sketches[0]);
    eprintln!(
        "solve gate: status={:?} max|res|={:.3e} rank={}/{} dof={} iters={}",
        rep.status, rep.max_residual, rep.rank, rep.n_params, rep.dof, rep.iterations
    );
    assert_eq!(rep.status, SolveStatus::Solved);
    assert!(rep.max_residual < 1e-9, "max residual {}", rep.max_residual);
    assert_eq!(rep.dof, 0, "M9 demo must be fully constrained");
    assert!(rep.redundant.is_empty(), "redundant: {:?}", rep.redundant);

    // (b) render gate
    let (w, h) = (960u32, 540u32);
    let out = concat!(
        env!("CARGO_TARGET_TMPDIR"),
        "/physcad-m9-sketch-capture.png"
    );
    let scene = physcad_view::scene::m9_sketch_scene().expect("M9 demo scene must build");
    let report = physcad_view::renderer::render_scene_png(&scene, Path::new(out), w, h)
        .expect("offscreen capture must succeed (Vulkan ICD; lavapipe is the software fallback)");
    eprintln!(
        "adapter: {} ({} / {})",
        report.adapter_name, report.adapter_device_type, report.adapter_backend
    );

    let img = image::open(out).expect("written PNG must decode");
    assert_eq!((img.width(), img.height()), (w, h));
    let rgba = img.to_rgba8();

    // top non-background colors, for band calibration on this box
    let mut hist: HashMap<[u8; 3], u32> = HashMap::new();
    let bg = *rgba.get_pixel(0, 0);
    for px in rgba.pixels() {
        if (px.0[0] as i16 - bg.0[0] as i16).abs()
            + (px.0[1] as i16 - bg.0[1] as i16).abs()
            + (px.0[2] as i16 - bg.0[2] as i16).abs()
            < 30
        {
            continue;
        }
        *hist.entry([px.0[0], px.0[1], px.0[2]]).or_insert(0) += 1;
    }
    let mut top: Vec<([u8; 3], u32)> = hist.into_iter().collect();
    top.sort_by_key(|(_, n)| std::cmp::Reverse(*n));
    for (c, n) in top.iter().take(8) {
        eprintln!("tone {:?}: {n} px", c);
    }
    assert!(top.len() >= 4, "need distinct curve tones");

    // bands measured from this capture run on this box (tolerance 30/ch)
    let near = |px: &image::Rgba<u8>, c: [u8; 3]| -> bool {
        (0..3).all(|k| (px.0[k] as i16 - c[k] as i16).abs() <= 30)
    };
    let (mut teal, mut amber, mut green, mut violet, mut red) = (0u32, 0u32, 0u32, 0u32, 0u32);
    for px in rgba.pixels() {
        if near(px, [89, 148, 178]) {
            teal += 1;
        } else if near(px, [236, 194, 107]) {
            amber += 1;
        } else if near(px, [136, 194, 148]) {
            green += 1;
        } else if near(px, [178, 136, 209]) {
            violet += 1;
        } else if near(px, [230, 123, 123]) {
            red += 1;
        }
    }
    eprintln!("teal {teal}, amber {amber}, green {green}, violet {violet}, red {red}");
    assert!(teal > 1000, "rect/polygon/line ribbons: {teal}");
    assert!(amber > 150, "dashed construction lines: {amber}");
    assert!(green > 250, "ellipse ring: {green}");
    assert!(violet > 100, "spline ribbon: {violet}");
    assert!(red > 200, "point markers: {red}");

    // dashed proof: the long centerline is the topmost amber feature;
    // scan its row band and count amber runs (>= 4 dash islands)
    let mut best_row = 0u32;
    let mut best_runs = 0u32;
    let mut best_px = 0u32;
    for y in 0..h {
        let mut runs = 0u32;
        let mut inrun = false;
        let mut count = 0u32;
        for x in 0..w {
            let p = rgba.get_pixel(x, y);
            if near(p, [236, 194, 107]) {
                count += 1;
                if !inrun {
                    runs += 1;
                    inrun = true;
                }
            } else {
                inrun = false;
            }
        }
        if runs > best_runs || (runs == best_runs && count > best_px) {
            best_runs = runs;
            best_px = count;
            best_row = y;
        }
    }
    eprintln!("best amber row {best_row}: {best_runs} runs, {best_px} px");
    assert!(
        best_runs >= 4,
        "construction geometry must render dashed: {best_runs} runs on row {best_row}"
    );

    assert!(
        report.distinct_colors >= 6,
        "bg + teal + amber + green + violet + red minimum (got {})",
        report.distinct_colors
    );
}
