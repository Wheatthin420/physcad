//! Milestone-9 sketch-depth gates: the 4 new entity kinds (ellipse,
//! spline, polygon/rect, construction), the 7 new constraints (parallel,
//! perpendicular, equal, concentric, on-curve, symmetric, equal_spacing)
//! and the sketch edit ops (trim/extend/offset/fillet-at-sketch).
//! Same discipline as sketch_gates.rs: known geometry solved to max
//! residual < 1e-9, exact-polyhedral volume devs where the mesh IS the
//! polyhedron, honest errors never panics.

use physcad::csg;
use physcad::model::parse_model;

use physcad::sketch::{Entity, Sketch};

// ---------------------------------------------------------------- entities

#[test]
fn ellipse_entity_owns_semi_minor_and_extrudes_to_exact_polyhedral_prism() {
    // Ellipse a=10 b=6 at origin, extruded 5 mm sampled as a 64-gon of
    // the uniform-parameter map: the cap polygon area is exactly
    // n/2 * a * b * sin(2pi/n) (linear image of the regular n-gon).
    let src = "s = newsketch()
        oc  = point(s, 0, 0)
        om  = point(s, 10, 0)
        e   = ellipse(s, oc, om, 6)
        slab = extrude(s, 5, 0, 64)
        ";
    let m = parse_model(src, "ellipse.pcm").unwrap();
    let sk = &m.sketches[0];
    assert_eq!(sk.n_params(), 2 + 2 + 1, "point 2 + point 2 + semi-minor 1");
    let solid = csg::evaluate_with(&m.graph, &m.sketches).unwrap();
    let exact = 0.5 * 64.0 * 10.0 * 6.0 * (std::f64::consts::TAU / 64.0).sin() * 5.0;
    let dev = (solid.volume_mm3 - exact).abs();
    eprintln!(
        "[ellipse-extrude] V={:.9} exact={:.9} dev {:.3e} genus {}",
        solid.volume_mm3, exact, dev, solid.genus
    );
    assert!(dev < 1e-9, "exact-polyhedral dev {dev:.3e}");
    assert_eq!(solid.genus, 0);
}

#[test]
fn polygon_and_rect_entities_close_regions_with_exact_volumes() {
    // hand-rolled polygon (triangle) and rect() sugar (axis-aligned
    // rectangle from two corners); extruded -> exact prism volumes.
    let src = "s = newsketch()
        t0 = point(s, 0, 0)
        t1 = point(s, 10, 0)
        t2 = point(s, 0, 6)
        tri = polygon(s, t0, t1, t2)
        p1 = point(s, 30, 0)
        p2 = point(s, 50, 12)
        rq = rect(s, p1, p2)
        ";
    let m = parse_model(src, "polygon.pcm").unwrap();
    let sk = &m.sketches[0];
    // 5 user points + 2 auto rect corners + 1 polygon + 1 rect = 9
    assert_eq!(sk.entities.len(), 9);
    let rq = sk.entity_index("rq").unwrap();
    let pts = match sk.entities[rq].1 {
        Entity::Polygon { ref pts } => pts.clone(),
        _ => panic!("rq must be a polygon"),
    };
    // corners walk: (30,0) -> (50,0) -> (50,12) -> (30,12)
    let want = [[30.0, 0.0], [50.0, 0.0], [50.0, 12.0], [30.0, 12.0]];
    for (k, p) in pts.iter().enumerate() {
        assert_eq!(sk.point(*p), want[k], "rect corner {k}");
    }
    // extrude both regions in one sketch: V = tri 30 + rect 240 = 270, x5 tall
    let src2 = format!("{}\nslab = extrude(s, 5)\n", src);
    let m2 = parse_model(&src2, "polygon2.pcm").unwrap();
    let solid = csg::evaluate_with(&m2.graph, &m2.sketches).unwrap();
    let dev = (solid.volume_mm3 - (30.0 + 240.0) * 5.0).abs();
    eprintln!(
        "[polygon-rect-extrude] V={:.9} dev {:.3e}",
        solid.volume_mm3, dev
    );
    assert!(dev < 1e-9, "exact volumes: {dev:.3e}");
    assert_eq!(solid.genus, -1, "two disjoint shells -> genus -1 (chi 4)");
}

#[test]
fn construction_centerline_drives_revolve_and_never_closes_a_region() {
    // The cline is the revolve axis: legal operand, excluded from region
    // extraction. The profile rectangle revolves to the exact-polyhedral
    // annulus prism about x = 0.
    let src = "s = newsketch()
        ax0 = point(s, 0, -2)
        ax1 = point(s, 0, 10)
        cl  = cline(s, ax0, ax1)
        a = point(s, 2, 0)
        b = point(s, 6, 0)
        c = point(s, 6, 8)
        d = point(s, 2, 8)
        ab = line(s, a, b)
        bc = line(s, b, c)
        cd = line(s, c, d)
        da = line(s, d, a)
        bush = revolve(s, cl, 360, 96)
        ";
    let m = parse_model(src, "cline-revolve.pcm").unwrap();
    let solid = csg::evaluate_with(&m.graph, &m.sketches).unwrap();
    let t = std::f64::consts::TAU / 96.0;
    let exact = (0.5 * 96.0 * 36.0 * t.sin() - 0.5 * 96.0 * 4.0 * t.sin()) * 8.0;
    let dev = (solid.volume_mm3 - exact).abs();
    eprintln!(
        "[cline-revolve] V={:.9} exact={:.9} dev {:.3e}",
        solid.volume_mm3, exact, dev
    );
    assert!(dev < 1e-9, "cline-axis revolve exact dev {dev:.3e}");
    assert_eq!(solid.genus, 1, "through-bore");
}

#[test]
fn spline_passes_through_control_points_and_closes_a_region_with_a_line() {
    // Catmull-Rom through (0,0),(5,3),(10,0) clamped at the ends; the
    // polyline must interpolate the control points; region with the
    // closing line is a valid closed solid.
    let mut sk = Sketch::new("sp");
    let mut ids = Vec::new();
    for (k, (x, y)) in [(0.0, 0.0), (5.0, 3.0), (10.0, 0.0)]
        .into_iter()
        .enumerate()
    {
        ids.push(
            sk.add_entity(&format!("p{k}"), Entity::Point { x, y })
                .unwrap(),
        );
    }
    sk.add_entity("sp", Entity::Spline { pts: ids.clone() })
        .unwrap();
    sk.add_entity(
        "base",
        Entity::Line {
            a: ids[2],
            b: ids[0],
        },
    )
    .unwrap();
    let pl = sk.polylines(0.02);
    let spline_pl = &pl[pl.len() - 2]; // entity order: 3 points, spline, base
    for id in &ids {
        let want = sk.point(*id);
        assert!(
            spline_pl
                .iter()
                .any(|p| (p[0] - want[0]).abs() < 1e-12 && (p[1] - want[1]).abs() < 1e-12),
            "Catmull-Rom must interpolate control point {want:?}"
        );
    }
    let regs = physcad::sketch::loops::regions(
        &sk,
        physcad::sketch::loops::Sample::Chord(0.02),
        1e-9,
        &[],
    )
    .unwrap();
    assert_eq!(regs.len(), 1);
    let area: f64 = {
        let l = &regs[0].outer;
        let mut s = 0.0;
        for i in 0..l.len() {
            let (a, b) = (l[i], l[(i + 1) % l.len()]);
            s += a[0] * b[1] - b[0] * a[1];
        }
        s.abs() / 2.0
    };
    // between the triangle (15) and the parabolic bound 2/3 * base * h = 50
    eprintln!("[spline-region] area {area:.6} pts {}", regs[0].outer.len());
    assert!(area > 15.0 - 1e-9 && area < 50.0, "sane arch area {area}");
    // and through the kernel: extrude closes a manifold
    let src = "s = newsketch()
        p0 = point(s, 0, 0)
        p1 = point(s, 5, 3)
        p2 = point(s, 10, 0)
        sp = spline(s, p0, p1, p2)
        base = line(s, p2, p0)
        slab = extrude(s, 2)
        ";
    let m = parse_model(src, "spline-extrude.pcm").unwrap();
    let solid = csg::evaluate_with(&m.graph, &m.sketches).unwrap();
    assert!(solid.volume_mm3 > 30.0 && solid.volume_mm3 < 100.0);
    eprintln!(
        "[spline-extrude] V={:.6} genus {}",
        solid.volume_mm3, solid.genus
    );
}

#[test]
fn new_entity_parse_errors_are_located_and_specific() {
    // polygon below minimum arity
    let e = parse_model(
        "s = newsketch()\na = point(s,0,0)\nb = point(s,1,0)\np = polygon(s,a,b)",
        "x.pcm",
    )
    .unwrap_err();
    assert!(
        e.msg.contains("polygon() takes a sketch + >= 3 points"),
        "{e}"
    );
    // spline with one point
    let e = parse_model(
        "s = newsketch()\na = point(s,0,0)\nsp = spline(s,a)",
        "x.pcm",
    )
    .unwrap_err();
    assert!(
        e.msg.contains("spline() takes a sketch + >= 2 points"),
        "{e}"
    );
    // ellipse operand is not a point
    let e = parse_model(
        "s = newsketch()\na = point(s,0,0)\nb = point(s,5,0)\nl = line(s,a,b)\nel = ellipse(s,l,a,2)",
        "x.pcm",
    )
    .unwrap_err();
    assert!(e.msg.contains("center #2 is line, must be a point"), "{e}");
    // internal rect corners are not referenceable as identifiers
    let e = parse_model(
        "s = newsketch()\np = point(s,0,0)\nq = point(s,4,4)\nr = rect(s,p,q)\nx = point(s,r$c0,1)",
        "x.pcm",
    )
    .unwrap_err();
    // '$' cannot appear in an identifier: parser error, located
    assert!(e.line >= 5, "located at the bad statement: {e}");
}

#[test]
fn entity_add_guards_reject_bad_operands_without_panic() {
    let mut sk = Sketch::new("g");
    let a = sk
        .add_entity("a", Entity::Point { x: 0.0, y: 0.0 })
        .unwrap();
    let b = sk
        .add_entity("b", Entity::Point { x: 1.0, y: 0.0 })
        .unwrap();
    let l = sk.add_entity("l", Entity::Line { a, b }).unwrap();
    // spline forward-reference (operand defined later)
    let e = sk
        .add_entity("sp", Entity::Spline { pts: vec![a, 99] })
        .unwrap_err();
    assert!(e.0.contains("before definition"), "{e}");
    // ellipse centered on a line
    let e = sk
        .add_entity(
            "el",
            Entity::Ellipse {
                center: l,
                major: a,
                semi_minor: 1.0,
            },
        )
        .unwrap_err();
    assert!(e.0.contains("must be a point"), "{e}");
}
