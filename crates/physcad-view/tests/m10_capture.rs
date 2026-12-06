//! Milestone-10 render gate: the pattern/mirror demo file
//! (examples/m10-pattern.pcm) must build exactly from .pcm text, keep
//! its face names honest at the DAG level, and render headless through
//! the real wgpu pipeline with pixel probes that PROVE the lattices are
//! in the pixels — not just in the tessellation.
//!
//! Probe order (cheap -> expensive, each layer can fail alone):
//!   1. engine: 10 named cylindrical wall components (4 rectgrid + 6
//!      circring) > the 1 from the single-feature bore-plate baseline;
//!      genus 10; zero unmatched; exact-polyhedron volume; canonical
//!      .pcm re-emit round trip.
//!   2. pixels: plate covers the frame; background SEE-THROUGH islands
//!      along scanlines through the projected ring and grid hole rows
//!      (>= 2 separate holes per row = the lattice, not one big hole);
//!      the mirrored lug sits OUTSIDE the plate end and is solid.

use std::path::Path;

use physcad::model::parse_model;

/// Count named faces that are cylindrical walls (all `#k` components).
fn cyl_wall_faces(s: &physcad::csg::Solid) -> usize {
    s.faces
        .iter()
        .filter(|f| f.key.contains("wall:cyl"))
        .count()
}

/// Regular-polygon prism area/volume of a tessellated cylinder.
fn poly_area(n: u32, r: f64) -> f64 {
    0.5 * f64::from(n) * r * r * (std::f64::consts::TAU / f64::from(n)).sin()
}

#[test]
fn m10_pattern_file_builds_exactly_and_renders_headless() {
    // ---- 1. engine probe from the .pcm text itself -------------------
    let m = parse_model(
        physcad_view::scene::M10_MODEL_SRC,
        physcad_view::scene::M10_MODEL_NAME,
    )
    .expect("m10-pattern.pcm must parse");
    let s = physcad::csg::evaluate_with(&m.graph, &m.sketches).expect("m10 model must build");

    let baseline = physcad_view::scene::csg_demo_solid().expect("bore-plate baseline must build");
    let (n10, nbase) = (cyl_wall_faces(&s), cyl_wall_faces(&baseline));
    eprintln!("named cylindrical faces: m10 {n10} vs bore-plate baseline {nbase}");
    assert!(
        n10 > nbase,
        "patterns must multiply cylindrical faces: {n10} vs baseline {nbase}"
    );
    assert_eq!(n10, 10, "4 rect-grid + 6 circ-ring wall components");
    assert_eq!(s.genus, 10, "10 through-holes");
    assert!(
        !s.faces.iter().any(|f| f.key.contains("unmatched")),
        "every face of the demo part must be name-owned"
    );

    // Exact polyhedron: plate + 2 lugs − 4 sixtysinit-hole prisms − 6
    // forty-eight-gon prisms, all through-cuts of height plate_h.
    let expect = 60.0 * 12.0 * 40.0 + 2.0 * (8.0 * 6.0 * 16.0)
        - 4.0 * poly_area(64, 2.5) * 12.0
        - 6.0 * poly_area(48, 3.0) * 12.0;
    let rel = (s.volume_mm3 - expect).abs() / expect;
    eprintln!(
        "volume: {} vs exact-polyhedron {expect} (rel dev {rel:.2e})",
        s.volume_mm3
    );
    assert!(
        rel < 1e-6,
        "pattern volumes are exact, not eyeballed: rel {rel}"
    );

    // The .pcm grammar round trips: canonical re-emit -> parse -> same
    // solid, face keys included (grammar covers mirror/rectpattern/
    // circpattern/caxis/cplane, not just the C-API constructors).
    let pcm = physcad::model::canonical_pcm(&m).expect("M10 model must re-emit as canonical .pcm");
    let m2 = parse_model(&pcm, "re-emitted.m10").expect("canonical M10 .pcm must re-parse");
    let s2 = physcad::csg::evaluate_with(&m2.graph, &m2.sketches).expect("re-emitted build");
    assert_eq!(s.volume_mm3.to_bits(), s2.volume_mm3.to_bits());
    let keys1: Vec<&str> = s.faces.iter().map(|f| f.key.as_str()).collect();
    let keys2: Vec<&str> = s2.faces.iter().map(|f| f.key.as_str()).collect();
    assert_eq!(keys1, keys2, "re-emitted model must name faces identically");

    // ---- 2. headless render + pixel probes ----------------------------
    let (w, h) = (960u32, 540u32);
    let out = concat!(
        env!("CARGO_TARGET_TMPDIR"),
        "/physcad-m10-pattern-capture.png"
    );
    let (items, solid) = physcad_view::scene::m10_capture_scene().expect("M10 scene must build");
    let item = &items[0];
    let (scale, t) = (item.scale, item.translation);
    // steep near-top-down view: the through-holes read as background and
    // the lug silhouette sticks past the plate end.
    let camera = physcad::camera::OrbitCamera {
        target: glam::Vec3::new(0.0, 0.32, 0.0),
        distance: 5.5,
        yaw: std::f32::consts::FRAC_PI_2,
        pitch: 1.35,
        ..Default::default()
    };
    let report =
        physcad_view::renderer::render_scene_png_with_camera(&items, Path::new(out), w, h, camera)
            .expect(
                "offscreen capture must succeed (Vulkan ICD; lavapipe is the software fallback)",
            );
    eprintln!(
        "adapter: {} ({} / {})",
        report.adapter_name, report.adapter_device_type, report.adapter_backend
    );

    let img = image::open(out).expect("written PNG must decode");
    assert_eq!((img.width(), img.height()), (w, h));
    let rgba = img.to_rgba8();
    let bg = *rgba.get_pixel(0, 0);
    let is_bg = |x: u32, y: u32| -> bool {
        let [r, g, b, _] = rgba.get_pixel(x, y).0;
        (r as i32 - i32::from(bg.0[0])).abs()
            + (g as i32 - i32::from(bg.0[1])).abs()
            + (b as i32 - i32::from(bg.0[2])).abs()
            < 30
    };

    // plate covers a real chunk of the frame (single blue item)
    let mut blue = 0u32;
    for px in rgba.pixels() {
        let [r, g, b, _] = px.0;
        if b as i16 > r as i16 + 20 && b as i16 > g as i16 + 10 {
            blue += 1;
        }
    }
    eprintln!("plate blue px: {blue}");
    assert!(blue > 5000, "patterned plate must cover pixels: {blue}");
    assert!(report.distinct_colors > 5, "shading must produce tones");

    // project a MODEL point through the scene transform + camera
    let project = |p: [f64; 3]| -> (f32, f32) {
        let world = t + glam::Vec3::new(p[0] as f32, p[1] as f32, p[2] as f32) * scale;
        let q = camera
            .view_projection(w as f32 / h as f32)
            .project_point3(world);
        (
            (q.x * 0.5 + 0.5) * w as f32,
            (1.0 - (q.y * 0.5 + 0.5)) * h as f32,
        )
    };

    // max background islands along rows through a pair of projected hole
    // centers on the top face (y = 6). Islands = bg runs of >= 3 px fully
    // inside the probed x band.
    let islands = |holes: [[f64; 3]; 2]| -> u32 {
        let [a, b] = holes.map(project);
        let x0 = (a.0.min(b.0) - 26.0).max(0.0) as i32;
        let x1 = (a.0.max(b.0) + 26.0).min(w as f32 - 1.0) as i32;
        let y0 = (a.1.min(b.1) - 10.0).max(0.0) as i32;
        let y1 = (a.1.max(b.1) + 10.0).min(h as f32 - 1.0) as i32;
        let mut best = 0u32;
        for y in y0..=y1 {
            let (mut runs, mut run) = (0u32, 0i32);
            for x in x0..=x1 {
                if is_bg(x as u32, y as u32) {
                    run += 1;
                } else {
                    if run >= 3 {
                        runs += 1;
                    }
                    run = 0;
                }
            }
            if run >= 3 {
                runs += 1;
            }
            best = best.max(runs);
        }
        best
    };

    // ring pair at z = 0 (model x = -24 and -6) and grid row z = -6
    // (model x = 12 and 21): each row must see >= 2 SEPARATE through-
    // holes — a single merged blob would give 1.
    let ring = islands([[-24.0, 6.0, 0.0], [-6.0, 6.0, 0.0]]);
    let grid = islands([[12.0, 6.0, -6.0], [21.0, 6.0, -6.0]]);
    eprintln!("see-through islands: ring row {ring}, grid row {grid}");
    assert!(ring >= 2, "two distinct ring holes on one scanline: {ring}");
    assert!(grid >= 2, "two distinct grid holes on one scanline: {grid}");

    // mirrored lug: projects PAST the plate end and is solid there
    let lug = project([34.0, 6.0, 0.0]);
    let edge = project([30.0, 6.0, 0.0]);
    eprintln!(
        "lug center ({:.1},{:.1}) vs plate +x edge ({:.1},{:.1})",
        lug.0, lug.1, edge.0, edge.1
    );
    assert!(
        lug.0 - edge.0 >= 12.0,
        "lug silhouette must stick past the plate end: {} px",
        lug.0 - edge.0
    );
    let (cx, cy) = (lug.0 as i32, lug.1 as i32);
    let (mut solid_px, mut win) = (0u32, 0u32);
    for y in cy - 7..=cy + 7 {
        for x in cx - 7..=cx + 7 {
            win += 1;
            if !is_bg(x as u32, y as u32) {
                solid_px += 1;
            }
        }
    }
    eprintln!("lug window {win} px, solid inside: {solid_px}");
    assert!(
        10 * solid_px >= 6 * win,
        "mirrored lug must render solid past the plate: {solid_px}/{win}"
    );

    // sanity: solid we probed is the one the CLI reads out
    assert_eq!(solid.num_tri, item.mesh.positions.len() / 3);
}
