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

// ----------------------------------------------------- M9-C: sketch edit ops

use physcad::model;
use physcad::sketch::Constraint;
use physcad::sketch::ops::{self, EndAt};

fn ap(sk: &mut Sketch, name: &str, xy: [f64; 2]) -> usize {
    sk.add_entity(name, Entity::Point { x: xy[0], y: xy[1] })
        .expect("point add")
}

fn endpoints(sk: &Sketch, line: &str) -> ([f64; 2], [f64; 2]) {
    let i = sk.entity_index(line).expect("entity exists");
    match sk.entities[i].1 {
        Entity::Line { a, b } | Entity::Construction { a, b } => (sk.point(a), sk.point(b)),
        Entity::Arc { center, start, end } => {
            let _ = center;
            (sk.point(start), sk.point(end))
        }
        _ => panic!("{line} has no endpoints"),
    }
}

#[test]
fn gate_ops_trim_split_reports_touched() {
    let mut sk = Sketch::new("ops");
    let p0 = ap(&mut sk, "p0", [0.0, 0.0]);
    let p1 = ap(&mut sk, "p1", [10.0, 0.0]);
    sk.add_entity("l", Entity::Line { a: p0, b: p1 }).unwrap();
    sk.add_constraint("h", Constraint::Horizontal { l: p0 + 2 })
        .unwrap();
    let ed = ops::trim(&sk, "l", 0.2, 0.7).expect("trim split");
    // original keeps [0, t0]; a new entity l$t takes [t1, 1]
    assert_eq!(endpoints(&ed.sketch, "l"), ([0.0, 0.0], [2.0, 0.0]));
    assert_eq!(endpoints(&ed.sketch, "l$t"), ([7.0, 0.0], [10.0, 0.0]));
    // the constraint object still names the surviving carrier
    assert_eq!(ed.touched, vec!["h".to_string()]);
    // interior arc split is refused, honest end trims accepted
    let mut sk2 = Sketch::new("arc");
    let c = ap(&mut sk2, "c", [0.0, 0.0]);
    let s = ap(&mut sk2, "s", [5.0, 0.0]);
    let e = ap(&mut sk2, "e", [0.0, 5.0]);
    sk2.add_entity(
        "q",
        Entity::Arc {
            center: c,
            start: s,
            end: e,
        },
    )
    .unwrap();
    assert!(
        ops::trim(&sk2, "q", 0.25, 0.5).is_err(),
        "mid-sweep split refused"
    );
    let ed2 = ops::trim(&sk2, "q", 0.0, 0.5).expect("arc end trim");
    let r2 = std::f64::consts::FRAC_1_SQRT_2 * 5.0;
    assert_eq!(
        endpoints(&ed2.sketch, "q").0[0].total_cmp(&r2),
        std::cmp::Ordering::Equal
    );
    let (sa, ea) = endpoints(&ed2.sketch, "q");
    assert!(
        (sa[0] - r2).abs() < 1e-12 && (sa[1] - r2).abs() < 1e-12,
        "trim start at 45 deg: {sa:?}"
    );
    assert_eq!(ea, [0.0, 5.0]);
    // degenerate guards
    assert!(
        ops::trim(&sk2, "q", 0.0, 1.0).is_err(),
        "whole-entity trim refused"
    );
    assert!(
        ops::trim(&sk2, "c", 0.0, 0.5).is_err(),
        "trim on point refused"
    );
}

#[test]
fn gate_ops_extend_line_circle_and_errors() {
    let mut sk = Sketch::new("ops");
    let p0 = ap(&mut sk, "p0", [0.0, 0.0]);
    let p1 = ap(&mut sk, "p1", [5.0, 0.0]);
    sk.add_entity("l", Entity::Line { a: p0, b: p1 }).unwrap();
    let q0 = ap(&mut sk, "q0", [10.0, -5.0]);
    let q1 = ap(&mut sk, "q1", [10.0, 5.0]);
    sk.add_entity("cl", Entity::Construction { a: q0, b: q1 })
        .unwrap();
    let cc = ap(&mut sk, "cc", [7.0, 0.0]);
    sk.add_entity(
        "ci",
        Entity::Circle {
            center: cc,
            radius: 2.0,
        },
    )
    .unwrap();
    // line -> cline: grows to the carrier intersection beyond the end
    let ed = ops::extend(&sk, "l", "cl", EndAt::End).expect("extend to cline");
    assert_eq!(endpoints(&ed.sketch, "l"), ([0.0, 0.0], [10.0, 0.0]));
    // line -> circle: first hit strictly beyond the end wins
    let ed2 = ops::extend(&sk, "l", "ci", EndAt::End).expect("extend to circle");
    assert_eq!(endpoints(&ed2.sketch, "l").1, [9.0, 0.0]);
    // parallel carriers and no-reach are errors, never wrong geometry
    let mut skp = sk.clone();
    let m0 = ap(&mut skp, "m0", [0.0, 1.0]);
    let m1 = ap(&mut skp, "m1", [0.0, 5.0]);
    skp.add_entity("m", Entity::Line { a: m0, b: m1 }).unwrap();
    let err = ops::extend(&skp, "m", "cl", EndAt::End).unwrap_err();
    assert!(err.0.contains("parallel"), "{err:?}");
    let mut skr = sk.clone();
    let r0 = ap(&mut skr, "r0", [0.0, 0.0]);
    let r1 = ap(&mut skr, "r1", [50.0, 0.0]);
    skr.add_entity("r", Entity::Line { a: r0, b: r1 }).unwrap();
    let err = ops::extend(&skr, "r", "cl", EndAt::End).unwrap_err();
    assert!(err.0.contains("no carrier intersection"), "{err:?}");
}

#[test]
fn gate_ops_offset_chain_miter_and_circle_arc() {
    let mut sk = Sketch::new("ops");
    let p0 = ap(&mut sk, "p0", [0.0, 0.0]);
    let p1 = ap(&mut sk, "p1", [10.0, 0.0]);
    let p2 = ap(&mut sk, "p2", [10.0, 10.0]);
    sk.add_entity("l1", Entity::Line { a: p0, b: p1 }).unwrap();
    sk.add_entity("l2", Entity::Line { a: p1, b: p2 }).unwrap();
    let ed = ops::offset(&sk, &["l1", "l2"], 2.0).expect("offset chain");
    // left-of-travel copy, mitered at the shared joint: (0,2)-(8,2)-(8,10)
    assert_eq!(endpoints(&ed.sketch, "l1$o"), ([0.0, 2.0], [8.0, 2.0]));
    assert_eq!(endpoints(&ed.sketch, "l2$o"), ([8.0, 2.0], [8.0, 10.0]));
    // the miter corner is ONE merged point entity shared by both lines
    let i1 = ed.sketch.entity_index("l1$o").unwrap();
    let i2 = ed.sketch.entity_index("l2$o").unwrap();
    let (l1a, l1b) = match ed.sketch.entities[i1].1 {
        Entity::Line { a, b } => (a, b),
        _ => unreachable!(),
    };
    let (l2a, l2b) = match ed.sketch.entities[i2].1 {
        Entity::Line { a, b } => (a, b),
        _ => unreachable!(),
    };
    assert_eq!(l1b, l2a, "miter point shared");
    let _ = l1a;
    let _ = l2b;
    // circle: radius shift, center entity reused
    let cc = ap(&mut sk, "cc", [0.0, 0.0]);
    sk.add_entity(
        "ci",
        Entity::Circle {
            center: cc,
            radius: 5.0,
        },
    )
    .unwrap();
    let ed2 = ops::offset(&sk, &["ci"], 2.0).expect("offset circle");
    let ic = ed2.sketch.entity_index("ci$o").unwrap();
    match ed2.sketch.entities[ic].1 {
        Entity::Circle { center, radius } => {
            assert_eq!(center, cc, "center entity reused");
            assert!((radius - 7.0).abs() < 1e-12, "radius {radius}");
        }
        _ => unreachable!(),
    }
    assert!(
        ops::offset(&sk, &["ci"], -6.0)
            .unwrap_err()
            .0
            .contains("collapses")
    );
    // lone arc: radius shift along the radial endpoints
    let c = ap(&mut sk, "c", [0.0, 0.0]);
    let s = ap(&mut sk, "s", [5.0, 0.0]);
    let e = ap(&mut sk, "e", [0.0, 5.0]);
    sk.add_entity(
        "q",
        Entity::Arc {
            center: c,
            start: s,
            end: e,
        },
    )
    .unwrap();
    let ed3 = ops::offset(&sk, &["q"], 2.0).expect("offset arc");
    let (qa, qb) = endpoints(&ed3.sketch, "q$o");
    assert!((qa[0] - 7.0).abs() < 1e-12 && qa[1].abs() < 1e-12, "{qa:?}");
    assert!(qb[0].abs() < 1e-12 && (qb[1] - 7.0).abs() < 1e-12, "{qb:?}");
}

#[test]
fn gate_ops_fillet_right_corner() {
    let mut sk = Sketch::new("ops");
    let p0 = ap(&mut sk, "p0", [0.0, 0.0]);
    let pc = ap(&mut sk, "pc", [10.0, 0.0]);
    let p2 = ap(&mut sk, "p2", [10.0, 10.0]);
    sk.add_entity("a", Entity::Line { a: p0, b: pc }).unwrap();
    sk.add_entity("b", Entity::Line { a: pc, b: p2 }).unwrap();
    let ed = ops::fillet(&sk, "a", "b", 2.0).expect("fillet");
    // lines trimmed to the tangent points; arc inscribed at the corner.
    // tan(pi/4) is not exactly 1, so tangent points carry ulp noise:
    // tolerance 1e-9, not exact equality.
    let near = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).abs() < 1e-9 && (p[1] - q[1]).abs() < 1e-9;
    let (a0, a1) = endpoints(&ed.sketch, "a");
    let (b0, b1) = endpoints(&ed.sketch, "b");
    assert!(
        near(a0, [0.0, 0.0]) && near(a1, [8.0, 0.0]),
        "a: {a0:?} {a1:?}"
    );
    assert!(
        near(b0, [10.0, 2.0]) && near(b1, [10.0, 10.0]),
        "b: {b0:?} {b1:?}"
    );
    let fi = ed.sketch.entity_index("a$fillet").unwrap();
    let (center, start, end) = match ed.sketch.entities[fi].1 {
        Entity::Arc { center, start, end } => (center, start, end),
        _ => unreachable!(),
    };
    let (c, s, e) = (
        ed.sketch.point(center),
        ed.sketch.point(start),
        ed.sketch.point(end),
    );
    assert!(near(c, [8.0, 2.0]), "center {c:?}");
    assert!(near(s, [8.0, 0.0]), "start {s:?}");
    assert!(near(e, [10.0, 2.0]), "end {e:?}");
    // CCW short way passes the wedge interior at 45 deg toward the corner
    let a0 = (s[1] - c[1]).atan2(s[0] - c[0]);
    let mut sweep = (e[1] - c[1]).atan2(e[0] - c[0]) - a0;
    while sweep <= 0.0 {
        sweep += std::f64::consts::TAU;
    }
    assert!(
        (sweep - std::f64::consts::FRAC_PI_2).abs() < 1e-9,
        "quarter sweep, got {sweep}"
    );
    let mid = a0 + sweep / 2.0;
    let mx = c[0] + 2.0 * mid.cos();
    let my = c[1] + 2.0 * mid.sin();
    let k = std::f64::consts::FRAC_1_SQRT_2 * 2.0;
    assert!(
        (mx - (8.0 + k)).abs() < 1e-9 && (my - (2.0 - k)).abs() < 1e-9,
        "arc mid ({mx}, {my})"
    );
    // errors: oversized radius, non-touching lines, non-line operand
    let err = ops::fillet(&sk, "a", "b", 11.0).unwrap_err();
    assert!(err.0.contains("needs tangent length"), "{err:?}");
    let mut sk2 = sk.clone();
    let d0 = ap(&mut sk2, "d0", [100.0, 0.0]);
    let d1 = ap(&mut sk2, "d1", [110.0, 0.0]);
    sk2.add_entity("d", Entity::Line { a: d0, b: d1 }).unwrap();
    let err = ops::fillet(&sk2, "a", "d", 2.0).unwrap_err();
    assert!(err.0.contains("share no endpoint"), "{err:?}");
    let err = ops::fillet(&sk, "p0", "b", 2.0).unwrap_err();
    assert!(err.0.contains("needs line entities"), "{err:?}");
}

#[test]
fn gate_ops_emitter_roundtrip() {
    // an ops-edited sketch re-emitted as .pcm re-parses to the same graph
    let src = "s = newsketch()\np0 = point(s, 0, 0)\np1 = point(s, 10, 0)\np2 = point(s, 10, 10)\nl1 = line(s, p0, p1)\nl2 = line(s, p1, p2)\n";
    let m0 = parse_model(src, "rt.pcm").expect("parse");
    let sk0 = m0.sketches.first().unwrap().clone();
    let ed = ops::fillet(&sk0, "l1", "l2", 2.0).expect("fillet");
    let pcm = model::sketch_pcm(&ed.sketch);
    let m1 = parse_model(&pcm, "rt2.pcm").expect("re-parse of emitted .pcm");
    let sk1 = m1.sketches.first().unwrap();
    assert_eq!(
        sk1.entities.len(),
        ed.sketch.entities.len(),
        "entity count\n{pcm}"
    );
    assert_eq!(sk1.constraints.len(), ed.sketch.constraints.len());
    // the emitted file re-stabilises declaration order (points first) and
    // renames internal '$' helpers to '_' (documented on sketch_pcm), so
    // equivalence is checked as coordinate multisets, not by index
    let sig = |sk: &physcad::sketch::Sketch| -> Vec<(String, Vec<String>)> {
        let mut v: Vec<(String, Vec<String>)> = Vec::new();
        for (n, e) in &sk.entities {
            let _ = n;
            let coords: Vec<[f64; 2]> = match e.clone() {
                Entity::Point { x, y } => vec![[x, y]],
                Entity::Line { a, b } | Entity::Construction { a, b } => {
                    vec![sk.point(a), sk.point(b)]
                }
                Entity::Circle { center, radius } => vec![sk.point(center), [radius, 0.0]],
                Entity::Arc { center, start, end } => {
                    vec![sk.point(center), sk.point(start), sk.point(end)]
                }
                Entity::Ellipse {
                    center,
                    major,
                    semi_minor,
                } => vec![sk.point(center), sk.point(major), [semi_minor, 0.0]],
                Entity::Spline { pts } | Entity::Polygon { pts } => {
                    pts.iter().map(|&i| sk.point(i)).collect()
                }
            };
            v.push((
                physcad::sketch::entity_kind(e).to_string(),
                coords
                    .iter()
                    .map(|c| format!("{:.9} {:.9}", c[0], c[1]))
                    .collect(),
            ));
        }
        v.sort();
        v
    };
    let sig_a = sig(&ed.sketch);
    let sig_b = sig(sk1);
    assert_eq!(sig_a, sig_b, "emitted graph differs: {pcm}");
    // and the re-parsed sketch solves: the fillet arc kept its CCW
    // short-way endpoint order through emit + re-parse
    let (solved, rep) = solver::solve(sk1);
    report_case("rt-reparse", &rep);
    assert_eq!(rep.status, solver::SolveStatus::Solved, "{rep}");
    let fi = solved
        .entity_index("l1_fillet")
        .expect("fillet arc survives as l1_fillet");
    assert_eq!(physcad::sketch::entity_kind(&solved.entities[fi].1), "arc");
}

// ------------------------------------------------- M9-D: rect self-anchor

#[test]
fn rect_pins_its_hidden_corners_leaving_no_free_dof() {
    // rect() sugar owns its hidden corners: two anchored diagonal points
    // must fully constrain the quad, even though '$' names are not
    // referenceable in .pcm grammar.
    let src = "s = newsketch()\n\
               a = point(s, -0.3, 0.4)\n\
               b = point(s, 60.2, 39.7)\n\
               rq = rect(s, a, b)\n\
               af = fix(a, 0, 0)\n\
               bf = fix(b, 60, 40)\n";
    let m = parse_model(src, "m9.pcm").expect("parse");
    let sk = m.sketches.first().unwrap();
    let (solved, rep) = solver::solve(sk);
    report_case("rect-self", &rep);
    assert_eq!(rep.status, solver::SolveStatus::Solved, "{rep}");
    assert_eq!(rep.dof, 0, "rect must self-constrain: {rep}");
    assert!(rep.redundant.is_empty(), "{:?}", rep.redundant);
    let c0 = solved.point(solved.entity_index("rq$c0").expect("corner 0"));
    let c2 = solved.point(solved.entity_index("rq$c2").expect("corner 2"));
    assert!(
        (c0[0] - 60.0).abs() < 1e-9 && c0[1].abs() < 1e-9,
        "c0 {c0:?}"
    );
    assert!(
        c2[0].abs() < 1e-9 && (c2[1] - 40.0).abs() < 1e-9,
        "c2 {c2:?}"
    );
    // aligned_h/aligned_v are first-class grammar verbs too
    let src2 = "s = newsketch()\n\
                p = point(s, 4.1, 9.6)\n\
                q = point(s, 17.2, 3.3)\n\
                ah = aligned_h(p, q)\n\
                pf = fix(p, 5, 8)\n\
                qx = fix(q, 12, 8)\n";
    let (sk2, rep2) = solve_src(src2, "aligned-grammar");
    assert_eq!(rep2.dof, 0);
    let q = sk2.point(sk2.entity_index("q").unwrap());
    assert!((q[1] - 8.0).abs() < 1e-9, "aligned_h pulled q: {q:?}");
    // kind guard: alignment is point-to-point
    let bad = "s = newsketch()\n\
               p = point(s, 1, 1)\n\
               q = point(s, 9, 2)\n\
               l = line(s, p, q)\n\
               ah = aligned_h(p, l)\n";
    let err = parse_model(bad, "bad.pcm").unwrap_err();
    assert!(err.msg.contains("must be point"), "{err:?}");
}
