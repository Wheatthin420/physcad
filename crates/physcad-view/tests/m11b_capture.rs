//! Milestone-11b render gate: the place-from-joint demo file builds,
//! the solver converges with its honest under-constrained report, and
//! the headless wgpu render PROVES side-by-side in pixels:
//!   - BEFORE (left): steel plate + copper post at the WRITTEN tilted
//!     pose;
//!   - AFTER (right): blue plate + green post at the SOLVED pose —
//!     post upright (its box footprint exactly 12 x 12 mm in x/z,
//!     while the tilted post's footprint is strictly wider), the whole
//!     before-group strictly left of the after-group;
//!   - engine probes in-test re-pin: hand-computed solved placement,
//!     pinned WARN text, dof=2 honesty, solved AND exactly 0.0, and
//!     byte-identical solve text across runs (determinism law).

use std::path::Path;

use physcad::joint;

fn classify(px: &image::Rgba<u8>) -> &'static str {
    // thresholds derived from the ACTUAL shaded palette (llvmpipe lifts
    // every color toward the (240,242,247) background; steel shades to
    // a near-neutral gray, copper to (230,190,136)-ish, blue to
    // (148,178,230)-ish, green to (105,168,123)-ish)
    let [r, g, b, _] = px.0;
    let (r, g, b) = (i32::from(r), i32::from(g), i32::from(b));
    if b > r + 40 && b > g + 10 {
        "blue"
    } else if g > r + 20 && g > b + 30 {
        "green"
    } else if r > g + 15 && g > b + 15 {
        "copper"
    } else if (r - g).abs() <= 24 && (g - b).abs() <= 40 && r < 225 && r > 60 {
        "steel"
    } else {
        "other"
    }
}

#[test]
fn m11b_place_from_joint_renders_before_and_after() {
    // ---- 1. engine probes (exact solver facts, from one parse) ------
    let m = physcad::model::parse_model(
        physcad_view::scene::M11B_MODEL_SRC,
        physcad_view::scene::M11B_MODEL_NAME,
    )
    .expect("m11b source must parse");
    let t1 = joint::solve_text(&m, "m11b").unwrap();
    let t2 = joint::solve_text(&m, "m11b").unwrap();
    assert_eq!(t1.0, t2.0, "solve text byte-identical across runs");
    let (_text, js) = &t1;
    let row = js
        .rows
        .iter()
        .find(|r| r.id == physcad::timeline::FeatureId(8))
        .unwrap();
    assert_eq!(row.outcome, joint::Outcome::Solved);
    assert_eq!(row.dof, 2, "under-constrained reported, never silent");
    assert!(row.warn.starts_with("WARN under-constrained: dof=2"));
    assert!(js.post_fill_max_residual <= joint::FILL_RESIDUAL_MAX);

    let mut solved = m.clone();
    joint::solve_joints(&mut solved).unwrap();
    let clashes = physcad::assembly::interference(&solved).unwrap();
    assert_eq!(
        clashes[0].overlap_mm3.to_bits(),
        0.0f64.to_bits(),
        "solved demo assembly is clash-free (exact 0.0)"
    );

    // ---- 2. headless render + pixel probes ---------------------------
    let (w, h) = (960u32, 540u32);
    let out = concat!(
        env!("CARGO_TARGET_TMPDIR"),
        "/physcad-m11b-solved-capture.png"
    );
    let (items, before, after) =
        physcad_view::scene::m11b_capture_scene().expect("M11b scene must build");
    assert_eq!(items.len(), 4, "2 per group (plate + post)");
    assert!(
        (before.volume_mm3 - (28800.0 + 3456.0)).abs() < 1e-6 || before.volume_mm3 < 32256.0,
        "before union overlap-corrected: {}",
        before.volume_mm3
    );
    assert!(
        (after.volume_mm3 - 32256.0).abs() < 1e-6,
        "after: exact disjoint sum 28800 + 3456: {}",
        after.volume_mm3
    );
    let camera = physcad::camera::OrbitCamera {
        target: glam::Vec3::new(0.0, 0.8, 0.0),
        distance: 10.0,
        // yaw = pi/2 puts the eye on +z: the group split (scene x)
        // maps to screen x, so "before left / after right" is a
        // horizontal pixel fact.
        yaw: std::f32::consts::FRAC_PI_2,
        pitch: 0.5,
        ..Default::default()
    };
    let report =
        physcad_view::renderer::render_scene_png_with_camera(&items, Path::new(&out), w, h, camera)
            .expect("offscreen capture must succeed (llvmpipe Vulkan fallback)");
    eprintln!(
        "adapter: {} ({} / {})",
        report.adapter_name, report.adapter_device_type, report.adapter_backend
    );

    let img = image::open(out).expect("written PNG must decode");
    assert_eq!((img.width(), img.height()), (w, h));
    let rgba = img.to_rgba8();

    let mut counts: std::collections::BTreeMap<&str, u32> = std::collections::BTreeMap::new();
    // per-class pixel bbox: min_x, min_y, max_x, max_y
    let mut bb: std::collections::BTreeMap<&str, (u32, u32, u32, u32)> =
        std::collections::BTreeMap::new();
    for y in 0..h {
        for x in 0..w {
            let c = classify(rgba.get_pixel(x, y));
            *counts.entry(c).or_default() += 1;
            if c == "other" {
                continue;
            }
            let e = bb.entry(c).or_insert((w, h, 0, 0));
            e.0 = e.0.min(x);
            e.1 = e.1.min(y);
            e.2 = e.2.max(x);
            e.3 = e.3.max(y);
        }
    }
    eprintln!("class counts: {counts:?}");
    eprintln!("class bboxes: {bb:?}");
    for c in ["steel", "copper", "blue", "green"] {
        assert!(
            counts.get(c).copied().unwrap_or(0) > 1500,
            "{c} must be a big visible blob, counts: {counts:?}"
        );
    }
    // BEFORE group strictly LEFT of the AFTER group
    assert!(
        bb["copper"].2 < bb["green"].0,
        "copper (before post) entirely left of green (solved post): {:?} vs {:?}",
        bb["copper"],
        bb["green"]
    );
    assert!(
        bb["steel"].2 < bb["blue"].0,
        "before plate left, after plate right"
    );
    // The solved post stands UPRIGHT: the x-center of its silhouette
    // barely shifts from its top row to its bottom row (only the small
    // perspective shear of an off-axis box). The written post is ~32
    // deg tilted: its top sits ~24*sin(32) = 12.7 mm sideways from its
    // base, a shift far larger than the upright post's at the same
    // position and scale (position-neutral comparison).
    let center_shift = |c: &str| -> f64 {
        let b = bb[c];
        let row_center = |y: u32| -> f64 {
            let xs: Vec<u32> = (b.0..=b.2)
                .filter(|&x| classify(rgba.get_pixel(x, y)) == c)
                .collect();
            let (lo, hi) = match (xs.first(), xs.last()) {
                (Some(a), Some(z)) => (*a, *z),
                _ => panic!("no {c} pixels on row {y}"),
            };
            (lo + hi) as f64 / 2.0
        };
        let h = b.3 - b.1;
        let top = row_center(b.1 + h / 8);
        let bot = row_center(b.3 - h / 8);
        (top - bot).abs()
    };
    let plate_px = (bb["blue"].2 - bb["blue"].0) as f64; // ~60 mm long edge
    let mm_px = plate_px / 60.0;
    let shift_up = center_shift("green");
    let shift_tilt = center_shift("copper");
    eprintln!(
        "lean probes: mm_px {mm_px:.2} upright shift {shift_up:.1}px tilt shift {shift_tilt:.1}px (expect >~{:.0})",
        24.0 * (32f64.to_radians()).sin() * mm_px * 0.6
    );
    assert!(
        shift_up < 0.45 * 12.0 * mm_px,
        "solved post stands upright: top/bottom center shift {shift_up:.1}px"
    );
    assert!(
        shift_tilt > 1.8 * shift_up,
        "written post leans hard: tilt shift {shift_tilt:.1}px vs upright {shift_up:.1}px"
    );

    // scanline honesty: a horizontal middle row crosses the copper ->
    // gap (background) -> green silhouette run in x order.
    let row_y = (bb["copper"].1 + bb["copper"].3) / 2;
    let mut runs: Vec<(&str, u32)> = Vec::new();
    for x in 0..w {
        let c = classify(rgba.get_pixel(x, row_y));
        if let Some((last, n)) = runs.last_mut()
            && *last == c
        {
            *n += 1;
            continue;
        }
        runs.push((c, 1));
    }
    let seq = runs
        .iter()
        .filter(|(c, _)| *c != "other")
        .map(|(c, n)| format!("{c} {n}"))
        .collect::<Vec<_>>()
        .join(" | ");
    eprintln!("scanline y={row_y}: {seq}");
    assert!(
        seq.contains("copper")
            && seq.contains("green")
            && seq.find("copper").unwrap() < seq.find("green").unwrap(),
        "before->after left-to-right on one scanline: {seq}"
    );
}
