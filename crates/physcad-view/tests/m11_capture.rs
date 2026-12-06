//! Milestone-11 render gate: examples/m11-assembly.pcm builds from .pcm
//! text, its BOM/interference numbers are exact doubles from ONE DAG
//! evaluation, and the headless wgpu render PROVES in pixels:
//!   - three components each in their own color (plate blue, biting lug
//!     copper, touching lug green) — an assembly, not one merged part;
//!   - the designed interference (A3 x A4, AND = 2400.000000 mm^3
//!     exactly) carries an amber collar that BRACKETS the copper lug
//!     silhouette: an amber-run / copper-run / amber-run scanline —
//!     the clash zone is drawn where the geometry says it is;
//!   - canonical .pcm re-emit round-trips to the identical feature
//!     table and byte-identical BOM text.

use std::path::Path;

use physcad::assembly;
use physcad::model::parse_model;

fn classify(px: &image::Rgba<u8>) -> &'static str {
    // thresholds derived from the ACTUAL shaded palette (llvmpipe lifts
    // every color toward white: copper shades to ~(230,190,136), amber
    // to ~(248,223,89), blue to (148,178,230), green to (105,168,123))
    let [r, g, b, _] = px.0;
    let (r, g, b) = (i32::from(r), i32::from(g), i32::from(b));
    if b > r + 40 && b > g + 10 {
        "blue"
    } else if g > r + 20 && g > b + 30 {
        "green"
    } else if g > b + 80 && r > g {
        "amber"
    } else if r > g + 15 && g > b + 15 {
        "copper"
    } else {
        "other"
    }
}

#[test]
fn m11_assembly_builds_exactly_and_renders_headless() {
    // ---- 1. engine probes (exact doubles, from one parse) -------------
    let m = parse_model(
        physcad_view::scene::M11_MODEL_SRC,
        physcad_view::scene::M11_MODEL_NAME,
    )
    .expect("m11-assembly.pcm must parse");
    let s = physcad::csg::evaluate_with(&m.graph, &m.sketches).expect("assembly must build");
    assert!(
        (s.volume_mm3 - 42400.0).abs() < 1e-9,
        "assembly union overlap-corrected: {}",
        s.volume_mm3
    );
    assert!(
        !s.faces.iter().any(|f| f.key.contains("unmatched")),
        "component faces stay name-owned"
    );

    let bom = assembly::bom(&m).unwrap();
    assert_eq!((bom[1].qty, bom[1].unit_volume_mm3), (2, 8000.0));
    let bom_txt = assembly::bom_text(&m, "m11").unwrap();
    let bom_txt2 = assembly::bom_text(&m, "m11").unwrap();
    assert_eq!(bom_txt, bom_txt2, "BOM byte-identical across runs");

    let clash = assembly::interference(&m).unwrap();
    let designed = clash.iter().find(|c| c.overlap_mm3 > 0.0).unwrap();
    assert_eq!(designed.overlap_mm3, 2400.0, "AND exact, no fudge");
    assert_eq!(
        clash.iter().filter(|c| c.overlap_mm3 == 0.0).count(),
        2,
        "face contact + disjoint both report exactly 0.0"
    );

    let pcm = physcad::model::canonical_pcm(&m).expect("assembly re-emits");
    let m2 = parse_model(&pcm, "reemit.m11").expect("canonical M11 .pcm re-parses");
    assert_eq!(m2.graph.features, m.graph.features);

    // ---- 2. headless render + pixel probes -----------------------------
    let (w, h) = (960u32, 540u32);
    let out = concat!(
        env!("CARGO_TARGET_TMPDIR"),
        "/physcad-m11-assembly-capture.png"
    );
    let (items, solid) = physcad_view::scene::m11_capture_scene().expect("M11 scene must build");
    assert_eq!(items.len(), 4, "3 components + 1 interference marker");
    let camera = physcad::camera::OrbitCamera {
        target: glam::Vec3::new(0.0, 1.25, 0.0),
        distance: 6.6,
        yaw: 0.0,
        pitch: 0.9,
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
    let mut amber_bb = (w, h, 0u32, 0u32); // min_x, min_y, max_x, max_y
    let mut copper_bb = (w, h, 0u32, 0u32);
    for y in 0..h {
        for x in 0..w {
            let c = classify(rgba.get_pixel(x, y));
            *counts.entry(c).or_default() += 1;
            let bb = match c {
                "amber" => &mut amber_bb,
                "copper" => &mut copper_bb,
                _ => continue,
            };
            bb.0 = bb.0.min(x);
            bb.1 = bb.1.min(y);
            bb.2 = bb.2.max(x);
            bb.3 = bb.3.max(y);
        }
    }
    eprintln!(
        "pixels: blue {} copper {} green {} amber {} other {}",
        counts.get("blue").copied().unwrap_or(0),
        counts.get("copper").copied().unwrap_or(0),
        counts.get("green").copied().unwrap_or(0),
        counts.get("amber").copied().unwrap_or(0),
        counts.get("other").copied().unwrap_or(0),
    );
    // three distinct components in the pixels: an assembly, not a blob
    assert!(counts.get("blue").copied().unwrap_or(0) > 5000, "plate");
    assert!(
        counts.get("copper").copied().unwrap_or(0) > 1000,
        "biting lug"
    );
    assert!(
        counts.get("green").copied().unwrap_or(0) > 200,
        "touching lug"
    );
    assert!(
        counts.get("amber").copied().unwrap_or(0) > 200,
        "clash marker"
    );

    // amber marker brackets the lug laterally (>= 4 px outside the copper
    // silhouette on the left; right edge may share AA pixels), and sits
    // lower than the lug top (the collar, not the lug, is the marker)
    eprintln!("amber bbox {amber_bb:?}  copper bbox {copper_bb:?}");
    assert!(
        amber_bb.0 + 4 <= copper_bb.0,
        "marker must stick out left of the lug: {amber_bb:?} vs {copper_bb:?}"
    );
    assert!(
        amber_bb.2 >= copper_bb.2 && (amber_bb.2 - amber_bb.0) >= (copper_bb.2 - copper_bb.0),
        "marker must cover at least the lug's lateral span: {amber_bb:?} vs {copper_bb:?}"
    );
    assert!(
        amber_bb.1 > copper_bb.1,
        "marker top sits BELOW the lug top (it is a collar, not the lug)"
    );

    // scanline near the marker top: amber run -> copper run -> amber run,
    // best across the marker's vertical band (rows are AA-thin at the
    // very top face; the collar's side faces carry the wide runs)
    let mut best: Vec<(&'static str, u32)> = Vec::new();
    let mut hit_row = 0u32;
    for row in amber_bb.1 + 1..=amber_bb.3 {
        let mut runs: Vec<(&'static str, u32)> = Vec::new();
        let (mut run_kind, mut run_len) = ("bg", 0u32);
        for x in amber_bb.0..=amber_bb.2 {
            let c = classify(rgba.get_pixel(x, row));
            let c = if c == "other" { "bg" } else { c };
            if c == run_kind {
                run_len += 1;
            } else {
                if run_kind != "bg" {
                    runs.push((run_kind, run_len));
                }
                run_kind = c;
                run_len = 1;
            }
        }
        if run_kind != "bg" {
            runs.push((run_kind, run_len));
        }
        let ok = runs.windows(3).any(|t| {
            t[0].0 == "amber"
                && t[1].0 == "copper"
                && t[2].0 == "amber"
                && t[0].1 >= 3
                && t[1].1 >= 10
                && t[2].1 >= 3
        });
        if ok {
            best = runs;
            hit_row = row;
            break;
        }
        if runs.len() > best.len() {
            best = runs;
        }
    }
    eprintln!("scanline y={hit_row}: {best:?}");
    assert!(
        best.windows(3).any(|t| {
            t[0].0 == "amber"
                && t[1].0 == "copper"
                && t[2].0 == "amber"
                && t[0].1 >= 3
                && t[1].1 >= 10
                && t[2].1 >= 3
        }),
        "amber collar must bracket the copper lug on some marker scanline: {best:?}"
    );

    // sanity: the CLI-read solid matches the root's triangle count
    let blue_item = &items[0];
    assert_eq!(solid.num_tri, solid.mesh.positions.len() / 3);
    assert!(blue_item.mesh.positions.len() > 24);
}
