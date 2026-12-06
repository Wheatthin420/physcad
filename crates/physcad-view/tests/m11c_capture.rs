//! Milestone-11c render gate: the coincident_plane + distance demo
//! builds, all three mate kinds solve on the shared LM core with their
//! exact/hand anchors (engine probes below), and the headless wgpu
//! render PROVES side-by-side in pixels:
//!   - BEFORE (left, as written): steel plate, copper block floating
//!     28 mm above the plate top, amber post 28 mm off its axial
//!     station, violet pin 14 mm outside its sphere;
//!   - AFTER (right, solved): blue plate, green block ON the plane
//!     (plane-drop probe 28 mm), cyan post AT the station (station
//!     drop probe 28 mm), magenta pin ON the sphere (sphere slide
//!     probe 14 mm);
//!   - blob centers re-derive the three mate motions in mm from the
//!     plate's own scale, and the whole before group is strictly LEFT
//!     of the after group.

use std::path::Path;

use physcad::joint;
use physcad::timeline::FeatureId;

fn classify(px: &image::Rgba<u8>) -> &'static str {
    // thresholds derived from the ACTUAL shaded palette sampled from
    // this scene's rendered PNG (llvmpipe lifts colors toward the
    // (248,249,252) background; each solid shows a base + dark side:
    //   copper  (230,190,136)/(179,147,105)   amber (208,190,89)/(156,142,65)
    //   violet  (151,114,184)                 cyan  (82,174,179)/(107,223,230)
    //   green   (136,216,159)/(105,168,123)   magenta (184,105,151)
    //   blue    (148,178,230)/(114,138,179)   steel (190,194,202)/(147,151,157)
    let [r, g, b, _] = px.0;
    let (r, g, b) = (i32::from(r), i32::from(g), i32::from(b));
    if g > r + 40 && b > r + 40 {
        "cyan" // after post: green AND blue both far above red
    } else if g > r + 30 && b <= r + 40 {
        "green" // after block: green high, blue tracks red
    } else if b > r + 25 && r > g + 25 {
        "violet" // before pin: blue above red above green
    } else if b > r + 25 && g >= r - 5 {
        "blue" // after plate: blue high, green ~red
    } else if r > g + 50 && b > g + 25 {
        "magenta" // after pin: red and blue pinch green
    } else if r > g + 25 && g > b + 20 {
        "copper" // before block: warm orange, green mid
    } else if r >= g && g > b + 60 {
        "amber" // before post: yellowish, r~g both >> blue
    } else if (r - g).abs() <= 12 && (g - b).abs() <= 16 && r < 225 && r > 60 {
        "steel" // before plate: near-neutral gray
    } else {
        "other"
    }
}

#[test]
fn m11c_plane_and_distance_mates_render_before_and_after() {
    // ---- 1. engine probes (exact solver facts, from one parse) ------
    let m = physcad::model::parse_model(
        physcad_view::scene::M11C_MODEL_SRC,
        physcad_view::scene::M11C_MODEL_NAME,
    )
    .expect("m11c source must parse");
    let t1 = joint::solve_text(&m, "m11c").unwrap();
    let t2 = joint::solve_text(&m, "m11c").unwrap();
    assert_eq!(t1.0, t2.0, "solve text byte-identical across runs");
    let (_text, js) = &t1;
    assert!(js.all_solved);
    let jp = js.rows.iter().find(|r| r.id == FeatureId(16)).unwrap();
    assert_eq!((jp.dof, jp.rank), (3, 3));
    assert_eq!(
        jp.max_residual.to_bits(),
        0.0f64.to_bits(),
        "plane exact row"
    );
    let jd = js.rows.iter().find(|r| r.id == FeatureId(18)).unwrap();
    assert_eq!((jd.dof, jd.rank), (1, 5), "station kills the slide");
    assert!(jd.warn.contains("sharing ground line ax_g"));
    let jsph = js.rows.iter().find(|r| r.id == FeatureId(19)).unwrap();
    assert_eq!((jsph.dof, jsph.rank), (5, 1));
    assert_eq!(
        jsph.max_residual.to_bits(),
        0.0f64.to_bits(),
        "sphere exact row"
    );
    assert!(js.post_fill_max_residual <= joint::FILL_RESIDUAL_MAX);

    let mut solved = m.clone();
    joint::solve_joints(&mut solved).unwrap();
    let clashes = physcad::assembly::interference(&solved).unwrap();
    assert_eq!(clashes.len(), 6);
    for c in &clashes {
        assert_eq!(
            c.overlap_mm3.to_bits(),
            0.0f64.to_bits(),
            "solved demo assembly: every pair exactly 0.0 (A{} x A{})",
            c.a.0,
            c.b.0
        );
    }

    // ---- 2. headless render + pixel probes ---------------------------
    let (w, h) = (960u32, 540u32);
    let out = concat!(
        env!("CARGO_TARGET_TMPDIR"),
        "/physcad-m11c-mates-capture.png"
    );
    let (items, before, after) =
        physcad_view::scene::m11c_capture_scene().expect("M11c scene must build");
    assert_eq!(items.len(), 8, "4 components per group");
    // all pairs disjoint BEFORE and AFTER: union = exact disjoint sum
    let want = 28800.0 + 7200.0 + 3456.0 + 1440.0;
    assert!(
        (before.volume_mm3 - want).abs() < 1e-6,
        "before union exact disjoint sum {want}: {}",
        before.volume_mm3
    );
    assert!(
        (after.volume_mm3 - want).abs() < 1e-6,
        "after union exact disjoint sum {want} (plane contact consumes its seam): {}",
        after.volume_mm3
    );
    let camera = physcad::camera::OrbitCamera {
        target: glam::Vec3::new(0.0, 0.9, 0.0),
        distance: 11.0,
        // yaw = pi/2 puts the eye on +z: the group split (scene x)
        // maps to screen x, so "before left / after right" is a
        // horizontal pixel fact and model Y is vertical on screen.
        yaw: std::f32::consts::FRAC_PI_2,
        pitch: 0.45,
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
    let classes = [
        "steel", "copper", "amber", "violet", "blue", "green", "cyan", "magenta",
    ];
    for c in classes {
        assert!(
            counts.get(c).copied().unwrap_or(0) > 1200,
            "{c} must be a big visible blob, counts: {counts:?}"
        );
    }

    // BEFORE group strictly LEFT of the AFTER group
    let before_right = ["steel", "copper", "amber", "violet"]
        .iter()
        .map(|c| bb[c].2)
        .max()
        .unwrap();
    let after_left = ["blue", "green", "cyan", "magenta"]
        .iter()
        .map(|c| bb[c].0)
        .min()
        .unwrap();
    assert!(
        before_right < after_left,
        "before group entirely left of after group: {before_right} vs {after_left}"
    );

    // ---- pixel probes, perspective-honest ---------------------------
    // mm-per-pixel is anisotropic under the orbit perspective, so the
    // probes compare RELATIVE silhouette positions (float-above vs
    // sit-on / hang-below) plus calibrated center-drop estimates.
    // Vertical scale from the plate silhouette: a 60x12x40 box at
    // pitch 0.45 is 12*cos + 40*sin = 28.2 mm tall on screen.
    let mm_py = (bb["steel"].3 - bb["steel"].1) as f64 / 28.2;
    let center_dy = |mv: &str, plate: &str| -> f64 {
        ((bb[mv].1 + bb[mv].3) as f64 - (bb[plate].1 + bb[plate].3) as f64) / 2.0
    };
    // coincident_plane: BEFORE the block floats fully ABOVE the plate
    // top silhouette; AFTER it sits ON the plane: its bottom edge
    // drops below the plate's top edge (silhouette overlap).
    let gap_before = bb["steel"].1 as i64 - bb["copper"].3 as i64;
    let overlap_after = bb["green"].3 as i64 - bb["blue"].1 as i64;
    eprintln!("plane probe: before gap {gap_before} px, after overlap {overlap_after} px");
    assert!(
        gap_before >= 20,
        "before: block floats above the plate (gap {gap_before} px)"
    );
    assert!(
        overlap_after >= 20,
        "after: block sits ON the plate (overlap {overlap_after} px)"
    );
    // and the block's center fell 28 mm relative to the plate center
    let dy_block = center_dy("green", "blue") - center_dy("copper", "steel");
    eprintln!(
        "plane center drop: {dy_block:.1} px (expect ~{:.0})",
        28.0 * mm_py
    );
    assert!(
        (dy_block - 28.0 * mm_py).abs() <= 28.0 * mm_py * 0.25,
        "plane mate drop ~28 mm of vertical travel, got {dy_block:.1} px"
    );

    // distance_axial (+ coincident_axis): BEFORE the post floats with
    // its base above the plate top; AFTER, the pinned station puts
    // ax_p's anchor (the post BASE) at y=0 — the plate's mid-height:
    // cyan bottom row ~= blue center row.
    let steel_top = bb["steel"].1 as i64;
    let blue_mid = ((bb["blue"].1 + bb["blue"].3) / 2) as i64;
    eprintln!(
        "station probe: before base {} (plate top {steel_top}), after base {} (plate mid {blue_mid})",
        bb["amber"].3, bb["cyan"].3
    );
    assert!(
        (bb["amber"].3 as i64) < steel_top - 15,
        "before: post base floats above the plate top"
    );
    assert!(
        (bb["cyan"].3 as i64 - blue_mid).abs() <= 12,
        "after: post base at the pinned station y=0 (plate mid-height)"
    );
    let dy_post = center_dy("cyan", "blue") - center_dy("amber", "steel");
    eprintln!(
        "station center drop: {dy_post:.1} px (expect ~{:.0})",
        28.0 * mm_py
    );
    assert!(
        (dy_post - 28.0 * mm_py).abs() <= 28.0 * mm_py * 0.25,
        "axial station drop ~28 mm of vertical travel, got {dy_post:.1} px"
    );

    // distance (sphere): the pin drops 14 mm onto the sphere. Both
    // groups sit on the same scene ground line, so base-row shifts
    // are cross-group comparable: the pin's base silhouette moves
    // ~14 mm * mm_py DOWN between before and after.
    let dy_pin = center_dy("magenta", "blue") - center_dy("violet", "steel");
    let base_shift_pin = bb["magenta"].3 as f64 - bb["violet"].3 as f64;
    eprintln!(
        "sphere: center drop {dy_pin:.1} px, base shift {base_shift_pin:.1} px (expect ~{:.0})",
        14.0 * mm_py
    );
    assert!(
        (dy_pin - 14.0 * mm_py).abs() <= 14.0 * mm_py * 0.3,
        "sphere drop ~14 mm of vertical travel, got {dy_pin:.1} px"
    );
    assert!(
        (base_shift_pin - 14.0 * mm_py).abs() <= 14.0 * mm_py * 0.3,
        "sphere: pin base moved ~14 mm down the sphere, got {base_shift_pin:.1} px"
    );
}
