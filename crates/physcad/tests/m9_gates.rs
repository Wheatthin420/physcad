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

use physcad::sketch::solver;

const DOD_TOL: f64 = 1e-9;

fn report_case(tag: &str, r: &solver::SolveReport) {
    eprintln!(
        "[{tag}] status={:?} iters={} max|res|={:.3e} l2={:.3e} rank={}/{} dof={} eqs={}",
        r.status,
        r.iterations,
        r.max_residual,
        r.l2_residual,
        r.rank,
        r.n_params,
        r.dof,
        r.n_equations
    );
    if !r.redundant.is_empty() {
        eprintln!("[{tag}] redundant constraints: {:?}", r.redundant);
    }
}

fn solve_src(src: &str, tag: &str) -> (physcad::sketch::Sketch, solver::SolveReport) {
    let m = parse_model(src, "m9.pcm").expect("parse");
    let sk = m.sketches.first().expect("one sketch");
    let (solved, rep) = solver::solve(sk);
    report_case(tag, &rep);
    assert_eq!(rep.status, solver::SolveStatus::Solved, "{tag}: {rep}");
    assert!(
        rep.max_residual < DOD_TOL,
        "{tag} residual {}",
        rep.max_residual
    );
    (solved, rep)
}

fn pt(sk: &physcad::sketch::Sketch, name: &str) -> [f64; 2] {
    sk.point(sk.entity_index(name).unwrap())
}
fn rad(sk: &physcad::sketch::Sketch, name: &str) -> f64 {
    match sk.entities[sk.entity_index(name).unwrap()].1 {
        physcad::sketch::Entity::Circle { radius, .. } => radius,
        _ => panic!("{name} not a circle"),
    }
}
fn close(a: [f64; 2], b: [f64; 2]) -> bool {
    (a[0] - b[0]).abs() < 1e-9 && (a[1] - b[1]).abs() < 1e-9
}

// ------------------------------------------------------------- constraints

#[test]
fn parallel_and_perpendicular_fully_constrain_free_endpoints() {
    let (solved, rep) = solve_src(
        "s = newsketch()
        a = point(s, 0, 0)
        b = point(s, 10, 0)
        ab = line(s, a, b)
        fa = fix(a, 0, 0)
        fb = fix(b, 10, 0)
        c = point(s, 2, 4)
        d = point(s, 8, 3.5)
        cd = line(s, c, d)
        fc = fix(c, 2, 4)
        par = parallel(cd, ab)
        dl  = distance(c, d, 6)
        e = point(s, 5, 0)
        h = point(s, 6, 6)
        eh = line(s, e, h)
        fe = fix(e, 5, 0)
        per = perpendicular(eh, ab)
        hl = distance(e, h, 3)
        ",
        "parallel-perp",
    );
    assert_eq!(rep.dof, 0, "fully constrained");
    assert!(rep.redundant.is_empty());
    assert!(
        close(pt(&solved, "d"), [8.0, 4.0]),
        "d = {:?}",
        pt(&solved, "d")
    );
    assert!(
        close(pt(&solved, "h"), [5.0, 3.0]),
        "h = {:?}",
        pt(&solved, "h")
    );
}

#[test]
fn equal_length_and_equal_radius_solve_exact() {
    let (solved, rep) = solve_src(
        "s = newsketch()
        p = point(s, 0, 0)
        q = point(s, 6, 0)
        r = point(s, 0, 3)
        sv = point(s, 0.2, 7.1)
        pq = line(s, p, q)
        rs = line(s, r, sv)
        fp = fix(p, 0, 0)
        fq = fix(q, 6, 0)
        fr = fix(r, 0, 3)
        vs = vertical(rs)
        eq = equal(pq, rs)
        o1 = point(s, 0, 0)
        o2 = point(s, 8, 1)
        c1 = circle(s, o1, 3)
        c2 = circle(s, o2, 5)
        fo1 = fix(o1, 0, 0)
        fo2 = fix(o2, 8, 1)
        eqr = equal(c1, c2)
        r4 = radius(c1, 4)
        ",
        "equal",
    );
    assert_eq!(rep.dof, 0);
    // |pq| = 6, rs vertical through (0,3): sv lands at (0, 9) (the branch
    // nearest the (0.2, 7.1) guess)
    assert!(
        close(pt(&solved, "sv"), [0.0, 9.0]),
        "sv = {:?}",
        pt(&solved, "sv")
    );
    assert!((rad(&solved, "c1") - 4.0).abs() < 1e-9);
    assert!((rad(&solved, "c2") - 4.0).abs() < 1e-9);
}

#[test]
fn concentric_plus_equal_merges_circle_and_arc_carrier() {
    let (solved, rep) = solve_src(
        "s = newsketch()
        o3 = point(s, 20, 0)
        c3 = circle(s, o3, 2.5)
        fo = fix(o3, 20, 0)
        r25 = radius(c3, 2.5)
        o4 = point(s, 19.8, 0.2)
        st = point(s, 22.4, 0.1)
        en = point(s, 21.0, 2.0)
        fen = fix(en, 21, 2)
        ar = arc(s, o4, st, en)
        con = concentric(c3, ar)
        eq = equal(c3, ar)
        ",
        "concentric-equal",
    );
    // start slides on the merged carrier: dof 1, honestly reported
    assert_eq!(rep.dof, 1, "start point free along circle");
    assert!(
        close(pt(&solved, "o4"), [20.0, 0.0]),
        "o4 = {:?}",
        pt(&solved, "o4")
    );
    let stp = pt(&solved, "st");
    let r = ((stp[0] - 20.0).powi(2) + (stp[1] - 0.0).powi(2)).sqrt();
    eprintln!("[concentric-equal] arc radius {r:.12}");
    assert!((r - 2.5).abs() < 1e-9);
}

#[test]
fn symmetric_about_centerline_reflects_exactly() {
    let (solved, rep) = solve_src(
        "s = newsketch()
        pa = point(s, 0, -5)
        pb = point(s, 0, 5)
        cl = cline(s, pa, pb)
        fpa = fix(pa, 0, -5)
        fpb = fix(pb, 0, 5)
        u = point(s, 3.2, 2.1)
        v = point(s, -2.9, 1.7)
        fu = fix(u, 3, 2)
        sym = symmetric(u, v, cl)
        ",
        "symmetric",
    );
    assert_eq!(rep.dof, 0);
    assert!(
        close(pt(&solved, "v"), [-3.0, 2.0]),
        "v = {:?}",
        pt(&solved, "v")
    );
}

#[test]
fn equal_spacing_lands_the_midpoint_on_exact_arithmetic_progression() {
    let (solved, rep) = solve_src(
        "s = newsketch()
        p0 = point(s, 0, 0)
        p1 = point(s, 4.9, 0.02)
        p2 = point(s, 10, 0)
        fp0 = fix(p0, 0, 0)
        fp2 = fix(p2, 10, 0)
        esp = equal_spacing(p0, p1, p2)
        ",
        "equal-spacing",
    );
    assert_eq!(rep.dof, 0);
    assert!(
        close(pt(&solved, "p1"), [5.0, 0.0]),
        "p1 = {:?}",
        pt(&solved, "p1")
    );
}

#[test]
fn oncurve_pins_points_on_line_circle_and_ellipse_carriers() {
    // line carrier: q at y=2 on circle r=5 -> x = sqrt(21) (positive root
    // from the 3.1 guess). ellipse carrier (a=10,b=6 via radius-on-ellipse):
    // w at y=2 -> x = 10*sqrt(1 - 4/36) = 20*sqrt(2)/3.
    let (solved, rep) = solve_src(
        "s = newsketch()
        o = point(s, 0, 0)
        ci = circle(s, o, 5)
        fo = fix(o, 0, 0)
        rc5 = radius(ci, 5)
        q = point(s, 3.1, 2.9)
        oc1 = oncurve(q, ci)
        la = point(s, 0, 2)
        lb = point(s, 8, 2)
        hl = cline(s, la, lb)
        fla = fix(la, 0, 2)
        flb = fix(lb, 8, 2)
        oc2 = oncurve(q, hl)
        ec = point(s, 0, 0)
        em = point(s, 10, 0)
        el = ellipse(s, ec, em, 5.5)
        fec = fix(ec, 0, 0)
        fem = fix(em, 10, 0)
        rb = radius(el, 6)
        w = point(s, 4, 2.5)
        oc3 = oncurve(w, el)
        la2 = point(s, 0, 2.5)
        lb2 = point(s, 8, 2.5)
        hl2 = cline(s, la2, lb2)
        fla2 = fix(la2, 0, 2.5)
        flb2 = fix(lb2, 8, 2.5)
        oc4 = oncurve(w, hl2)
        ",
        "oncurve",
    );
    assert_eq!(rep.dof, 0);
    let q = pt(&solved, "q");
    let x21 = 21.0f64.sqrt();
    eprintln!(
        "[oncurve] q=({:.12}, {:.12}) want ({:.12}, 2)",
        q[0], q[1], x21
    );
    assert!((q[0] - x21).abs() < 1e-9 && (q[1] - 2.0).abs() < 1e-9);
    let w = pt(&solved, "w");
    let xwant: f64 = 10.0 * (1.0 - 6.25f64 / 36.0).sqrt();
    eprintln!(
        "[oncurve] w=({:.12}, {:.12}) want ({:.12}, 2.5)",
        w[0], w[1], xwant
    );
    assert!((w[0] - xwant).abs() < 1e-9 && (w[1] - 2.5).abs() < 1e-9);
    // rotated frame: implicit eq must hold off-axis too (residual gate above
    // already proves it; spot-check the semi-minor landed)
    let el_i = solved.entity_index("el").unwrap();
    let (c, maj, b) = solved.ellipse_frame(el_i);
    let _ = (c, maj);
    assert!((b - 6.0).abs() < 1e-9, "radius() on ellipse set semi-minor");
}

#[test]
fn m9_constraint_parse_errors_name_the_operand_kinds() {
    let e = parse_model(
        "s = newsketch()\na = point(s,0,0)\nb = point(s,1,0)\noc = oncurve(a, b)",
        "x.pcm",
    )
    .unwrap_err();
    assert!(e.msg.contains("oncurve(P, point)"), "{e}");
    let e = parse_model(
        "s = newsketch()\na = point(s,0,0)\nb = point(s,5,0)\nl = line(s,a,b)\nc = circle(s,a,2)\neq = equal(l, c)",
        "x.pcm",
    )
    .unwrap_err();
    assert!(e.msg.contains("equal(line, circle)"), "{e}");
    let e = parse_model(
        "s = newsketch()\na = point(s,0,0)\nb = point(s,1,0)\npar = parallel(a, b)",
        "x.pcm",
    )
    .unwrap_err();
    assert!(
        e.msg
            .contains("operand a #0 is point, must be line or construction"),
        "{e}"
    );
}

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
