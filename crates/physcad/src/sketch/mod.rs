//! Milestone 4: 2D sketch entities + geometric constraints, solved by our
//! own Levenberg-Marquardt (`solver`). slvs is GPL-3.0 (M1 survey) and
//! stays vendored-out without explicit user approval, so the solver here
//! is our own; 3BCAD (Apache-2.0) was studied for design, not linked.
//! All linear algebra is hand-rolled, all f64.
//!
//! The DOF model (FreeCAD-sketcher style, simpler):
//! - `Point` owns 2 params (x, y).
//! - `Circle` owns 1 param (radius); its center is a `Point` entity.
//! - `Line` and `Arc` own *no* params: they reference point entities, so
//!   endpoint sharing is structural (no coincident bookkeeping needed for
//!   the common case) and coincident remains available to merge points.
//!
//! Coordinates are millimetres in the sketch plane; constraint angles are
//! radians in the API (the .pcm file writes degrees).

pub mod loops;
pub mod ops;
pub mod solver;

use std::fmt;

#[derive(Clone, Debug, PartialEq)]
pub enum Entity {
    Point {
        x: f64,
        y: f64,
    },
    Line {
        a: usize,
        b: usize,
    },
    Circle {
        center: usize,
        radius: f64,
    },
    /// Center + start + end point entities; renders sweep CCW from start.
    Arc {
        center: usize,
        start: usize,
        end: usize,
    },
    /// M9 conic: center point + major-axis ENDPOINT point (its offset from
    /// the center gives direction and the semi-major length) + 1 own
    /// param (semi-minor). CCW parameterization theta in [0, 2pi).
    Ellipse {
        center: usize,
        major: usize,
        semi_minor: f64,
    },
    /// M9 fit-point spline: Catmull-Rom chain through >= 2 point
    /// entities (end tangents clamp to the end points). Owns no params:
    /// the control points are the DOF.
    Spline {
        pts: Vec<usize>,
    },
    /// M9 closed shape: >= 3 point entities walked in order, self-closing
    /// like a circle (never shares weld nodes with other chains).
    Polygon {
        pts: Vec<usize>,
    },
    /// M9 construction geometry (centerlines, axes): full line DOF model
    /// (two point entities) but never part of a region boundary, drawn
    /// dashed in the viewer, and legal as a revolve axis.
    Construction {
        a: usize,
        b: usize,
    },
}

#[derive(Clone, Debug, PartialEq)]
pub enum Constraint {
    /// Merge two point entities (2 equations).
    Coincident {
        a: usize,
        b: usize,
    },
    /// |pa - pb| = value (1 eq).
    Distance {
        a: usize,
        b: usize,
        value: f64,
    },
    /// Signed CCW angle from direction of line `a` to line `b`.
    Angle {
        a: usize,
        b: usize,
        radians: f64,
    },
    Horizontal {
        l: usize,
    },
    Vertical {
        l: usize,
    },
    /// Circle/arc radius = value (1 eq). For arcs the radius is derived
    /// from |start - center|.
    Radius {
        c: usize,
        value: f64,
    },
    /// Line tangent to circle: signed distance from center to line
    /// (either side allowed; solved as distance² = radius²).
    TangentLineCircle {
        line: usize,
        circle: usize,
    },
    /// Line tangent to arc, same convention: distance² = |start-center|².
    TangentLineArc {
        line: usize,
        arc: usize,
    },
    /// Two circles externally tangent: |c1 - c2| = r1 + r2.
    TangentCircles {
        a: usize,
        b: usize,
    },
    /// Pin a point entity to fixed coordinates (2 eqs).
    Fix {
        p: usize,
        x: f64,
        y: f64,
    },
    /// M9: direction of line `a` parallel to line `b`
    /// (cross(dir_a, dir_b) = 0, 1 eq). Construction lines allowed.
    Parallel {
        a: usize,
        b: usize,
    },
    /// M9: dir(a) . dir(b) = 0 (1 eq). Construction lines allowed.
    Perpendicular {
        a: usize,
        b: usize,
    },
    /// M9: equal line lengths (1 eq). Kind split like `tangent()`: the
    /// slot layout the term reads depends on the operand kinds.
    EqualLength {
        a: usize,
        b: usize,
    },
    /// M9: equal circle radii / arc radii / mixed (1 eq each).
    EqualCircles {
        a: usize,
        b: usize,
    },
    EqualArcs {
        a: usize,
        b: usize,
    },
    EqualCircleArc {
        circle: usize,
        arc: usize,
    },
    EqualArcCircle {
        arc: usize,
        circle: usize,
    },
    /// M9: centers of two circle/arc/ellipse entities coincide (2 eqs).
    Concentric {
        a: usize,
        b: usize,
    },
    /// M9: point lies on a carrier (1 eq). Split by curve kind:
    /// ellipse uses the implicit-frame equation, arc the carrier circle
    /// (on the carrier, not inside the angular span — v1 semantics).
    OnLine {
        p: usize,
        line: usize,
    },
    OnCircle {
        p: usize,
        circle: usize,
    },
    OnArc {
        p: usize,
        arc: usize,
    },
    OnEllipse {
        p: usize,
        ellipse: usize,
    },
    /// M9: points `a` and `b` mirror-symmetric about line `axis`
    /// (2 eqs: midpoint on the axis, chord perpendicular to it).
    Symmetric {
        a: usize,
        b: usize,
        axis: usize,
    },
    /// M9: three points with equal spacing: (b - a) - (c - b) = 0
    /// (2 eqs; implies collinear + equidistant).
    EqualSpacing {
        a: usize,
        b: usize,
        c: usize,
    },
    /// M9-C: two points sharing a y (AlignedH) or x (AlignedV) coordinate,
    /// 1 eq each. Grammar verbs aligned_h/aligned_v; also emitted by
    /// rect() against its hidden corners, which '$'-unreferenceable users
    /// could never constrain themselves.
    AlignedH {
        a: usize,
        b: usize,
    },
    AlignedV {
        a: usize,
        b: usize,
    },
}

#[derive(Clone, Debug, PartialEq)]
pub struct NamedConstraint {
    pub name: String,
    pub kind: Constraint,
}

#[derive(Clone, Debug)]
pub struct SketchError(pub String);

impl fmt::Display for SketchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

impl std::error::Error for SketchError {}

/// A sketch: ordered named entities + ordered named constraints.
/// Entity operands are indices into `entities` and always reference
/// *earlier* entities (declaration order = dependency order, matching
/// the GeoGraph convention from M3).
#[derive(Clone, Debug)]
pub struct Sketch {
    pub name: String,
    pub entities: Vec<(String, Entity)>,
    pub constraints: Vec<NamedConstraint>,
}

impl Sketch {
    pub fn new(name: &str) -> Self {
        Self {
            name: name.to_string(),
            entities: Vec::new(),
            constraints: Vec::new(),
        }
    }

    pub fn entity_index(&self, name: &str) -> Option<usize> {
        self.entities.iter().position(|(n, _)| n == name)
    }

    pub fn constraint_index(&self, name: &str) -> Option<usize> {
        self.constraints.iter().position(|c| c.name == name)
    }

    /// Add an entity; operands must exist already and names must be unique.
    pub fn add_entity(&mut self, name: &str, e: Entity) -> Result<usize, SketchError> {
        if self.entity_index(name).is_some() {
            return Err(SketchError(format!(
                "sketch {}: entity {name:?} defined twice",
                self.name
            )));
        }
        let idx = self.entities.len();
        for op in Self::entity_operands(&e) {
            if op >= idx {
                return Err(SketchError(format!(
                    "sketch {}: entity {name} references operand #{op} before definition",
                    self.name
                )));
            }
        }
        // Kind checks: Line/Arc endpoints and Circle centers must be points.
        let expect_point = |i: usize, role: &str| -> Result<(), SketchError> {
            match self.entities.get(i).map(|(_, e)| e) {
                Some(Entity::Point { .. }) => Ok(()),
                Some(other) => Err(SketchError(format!(
                    "sketch {}: entity {name}: {role} #{i} is {}, must be a point",
                    self.name,
                    entity_kind(other)
                ))),
                None => Err(SketchError(format!(
                    "sketch {}: entity {name}: {role} #{i} does not exist",
                    self.name
                ))),
            }
        };
        match &e {
            Entity::Line { a, b } => {
                expect_point(*a, "endpoint a")?;
                expect_point(*b, "endpoint b")?;
            }
            Entity::Circle { center, .. } => expect_point(*center, "center")?,
            Entity::Arc { center, start, end } => {
                expect_point(*center, "center")?;
                expect_point(*start, "start")?;
                expect_point(*end, "end")?;
            }
            Entity::Ellipse { center, major, .. } => {
                expect_point(*center, "center")?;
                expect_point(*major, "major-axis endpoint")?;
            }
            Entity::Spline { pts } => {
                if pts.len() < 2 {
                    return Err(SketchError(format!(
                        "sketch {}: entity {name}: spline needs >= 2 control points, got {}",
                        self.name,
                        pts.len()
                    )));
                }
                for (k, &p) in pts.iter().enumerate() {
                    expect_point(p, &format!("control point #{k}"))?;
                }
            }
            Entity::Polygon { pts } => {
                if pts.len() < 3 {
                    return Err(SketchError(format!(
                        "sketch {}: entity {name}: polygon needs >= 3 points, got {}",
                        self.name,
                        pts.len()
                    )));
                }
                for (k, &p) in pts.iter().enumerate() {
                    expect_point(p, &format!("corner #{k}"))?;
                }
            }
            Entity::Construction { a, b } => {
                expect_point(*a, "endpoint a")?;
                expect_point(*b, "endpoint b")?;
            }
            Entity::Point { .. } => {}
        }
        self.entities.push((name.to_string(), e));
        Ok(idx)
    }

    /// Add a constraint; all entity operands must exist and match the
    /// kinds the constraint requires (diagnostics, never a panic).
    pub fn add_constraint(&mut self, name: &str, c: Constraint) -> Result<(), SketchError> {
        if self.constraint_index(name).is_some() {
            return Err(SketchError(format!(
                "sketch {}: constraint {name:?} defined twice",
                self.name
            )));
        }
        let need = |i: usize, what: &str, kinds: &[&str]| -> Result<(), SketchError> {
            match self.entities.get(i).map(|(_, e)| e) {
                Some(e) if kinds.contains(&entity_kind(e)) => Ok(()),
                Some(e) => Err(SketchError(format!(
                    "sketch {}: constraint {name}: {what} #{i} is {}, must be {}",
                    self.name,
                    entity_kind(e),
                    kinds.join(" or ")
                ))),
                None => Err(SketchError(format!(
                    "sketch {}: constraint {name}: {what} #{i} does not exist",
                    self.name
                ))),
            }
        };
        const PT: &[&str] = &["point"];
        const LN: &[&str] = &["line"];
        const LNCL: &[&str] = &["line", "construction"];
        const CR: &[&str] = &["circle"];
        const ARC: &[&str] = &["arc"];
        const CC: &[&str] = &["circle", "arc", "ellipse"];
        match &c {
            Constraint::Coincident { a, b } | Constraint::Distance { a, b, .. } => {
                need(*a, "operand a", PT)?;
                need(*b, "operand b", PT)?;
            }
            Constraint::Angle { a, b, .. } => {
                need(*a, "operand a", LN)?;
                need(*b, "operand b", LN)?;
            }
            Constraint::Horizontal { l } | Constraint::Vertical { l } => need(*l, "line", LN)?,
            Constraint::Radius { c, .. } => {
                // on an ellipse the value constrains its semi-minor
                need(*c, "circle-arc-or-ellipse", CC)?;
            }
            Constraint::TangentLineCircle { line, circle } => {
                need(*line, "line", LN)?;
                need(*circle, "circle", CR)?;
            }
            Constraint::TangentLineArc { line, arc } => {
                need(*line, "line", LN)?;
                need(*arc, "arc", ARC)?;
            }
            Constraint::TangentCircles { a, b } => {
                need(*a, "circle a", CR)?;
                need(*b, "circle b", CR)?;
            }
            Constraint::Fix { p, .. } => need(*p, "point", PT)?,
            Constraint::Parallel { a, b } | Constraint::Perpendicular { a, b } => {
                need(*a, "operand a", LNCL)?;
                need(*b, "operand b", LNCL)?;
            }
            Constraint::EqualLength { a, b } => {
                need(*a, "operand a", LNCL)?;
                need(*b, "operand b", LNCL)?;
            }
            Constraint::EqualCircles { a, b } => {
                need(*a, "operand a", CR)?;
                need(*b, "operand b", CR)?;
            }
            Constraint::EqualArcs { a, b } => {
                need(*a, "operand a", ARC)?;
                need(*b, "operand b", ARC)?;
            }
            Constraint::EqualCircleArc { circle, arc } => {
                need(*circle, "circle", CR)?;
                need(*arc, "arc", ARC)?;
            }
            Constraint::EqualArcCircle { arc, circle } => {
                need(*arc, "arc", ARC)?;
                need(*circle, "circle", CR)?;
            }
            Constraint::Concentric { a, b } => {
                need(*a, "operand a", CC)?;
                need(*b, "operand b", CC)?;
            }
            Constraint::OnLine { p, line } => {
                need(*p, "point", PT)?;
                need(*line, "line", LNCL)?;
            }
            Constraint::OnCircle { p, circle } => {
                need(*p, "point", PT)?;
                need(*circle, "circle", CR)?;
            }
            Constraint::OnArc { p, arc } => {
                need(*p, "point", PT)?;
                need(*arc, "arc", ARC)?;
            }
            Constraint::OnEllipse { p, ellipse } => {
                need(*p, "point", PT)?;
                need(*ellipse, "ellipse", &["ellipse"])?;
            }
            Constraint::Symmetric { a, b, axis } => {
                need(*a, "point a", PT)?;
                need(*b, "point b", PT)?;
                need(*axis, "axis", LNCL)?;
            }
            Constraint::EqualSpacing { a, b, c } => {
                need(*a, "point a", PT)?;
                need(*b, "point b", PT)?;
                need(*c, "point c", PT)?;
            }
            Constraint::AlignedH { a, b } | Constraint::AlignedV { a, b } => {
                need(*a, "point a", PT)?;
                need(*b, "point b", PT)?;
            }
        }
        self.constraints.push(NamedConstraint {
            name: name.to_string(),
            kind: c,
        });
        Ok(())
    }

    fn entity_operands(e: &Entity) -> Vec<usize> {
        match e {
            Entity::Point { .. } => vec![],
            Entity::Line { a, b } => vec![*a, *b],
            Entity::Circle { center, .. } => vec![*center],
            Entity::Arc { center, start, end } => vec![*center, *start, *end],
            Entity::Ellipse { center, major, .. } => vec![*center, *major],
            Entity::Spline { pts } | Entity::Polygon { pts } => pts.clone(),
            Entity::Construction { a, b } => vec![*a, *b],
        }
    }

    /// Scalar params OWNED by an entity kind (point coords are the point
    /// entity's own 2; circles own the radius, ellipses the semi-minor).
    fn kind_params(e: &Entity) -> usize {
        match e {
            Entity::Point { .. } => 2,
            Entity::Circle { .. } | Entity::Ellipse { .. } => 1,
            _ => 0,
        }
    }

    /// Total scalar DOF: point 2, circle 1 (radius), ellipse 1
    /// (semi-minor), line/arc/spline/polygon/construction 0.
    pub fn n_params(&self) -> usize {
        self.entities
            .iter()
            .map(|(_, e)| Self::kind_params(e))
            .sum()
    }

    /// Global index of the first param owned by entity `i`.
    pub fn entity_dof(&self, i: usize) -> usize {
        self.entities[..i]
            .iter()
            .map(|(_, e)| Self::kind_params(e))
            .sum()
    }

    /// Flattened parameter vector in DOF-layout order (x0 y0 x1 y1 ... plus
    /// one radius slot after the center point of each circle, one
    /// semi-minor slot per ellipse).
    pub fn params_vec(&self) -> Vec<f64> {
        let mut v = Vec::with_capacity(self.n_params());
        for (_, e) in &self.entities {
            match e {
                Entity::Point { x, y } => {
                    v.push(*x);
                    v.push(*y);
                }
                Entity::Circle { radius, .. } => v.push(*radius),
                Entity::Ellipse { semi_minor, .. } => v.push(*semi_minor),
                _ => {}
            }
        }
        v
    }

    /// Write a solved parameter vector back into a copy of this sketch.
    pub fn with_solution(&self, p: &[f64]) -> Sketch {
        assert_eq!(p.len(), self.n_params(), "solution length mismatch");
        let mut out = self.clone();
        let mut k = 0usize;
        for (_, e) in &mut out.entities {
            match e {
                Entity::Point { x, y } => {
                    *x = p[k];
                    *y = p[k + 1];
                    k += 2;
                }
                Entity::Circle { radius, .. } => {
                    *radius = p[k];
                    k += 1;
                }
                Entity::Ellipse { semi_minor, .. } => {
                    *semi_minor = p[k];
                    k += 1;
                }
                _ => {}
            }
        }
        out
    }

    /// Global param indices touched by a constraint, in the slot order that
    /// `eval_term` (solver) expects. This function and the term evaluators
    /// are the *only* two places that define the layout.
    pub fn term_params(&self, c: &Constraint) -> Vec<usize> {
        let mut v = Vec::new();
        let point = |i: usize, v: &mut Vec<usize>| {
            let d = self.entity_dof(i);
            v.extend_from_slice(&[d, d + 1]);
        };
        let line = |i: usize, v: &mut Vec<usize>| {
            if let Entity::Line { a, b } = &self.entities[i].1 {
                point(*a, v);
                point(*b, v);
            }
        };
        let circle = |i: usize, v: &mut Vec<usize>| {
            if let Entity::Circle { center, .. } = &self.entities[i].1 {
                point(*center, v);
                v.push(self.entity_dof(i));
            }
        };
        let arc = |i: usize, v: &mut Vec<usize>| {
            if let Entity::Arc { center, start, .. } = &self.entities[i].1 {
                point(*center, v);
                point(*start, v);
            }
        };
        let anyline = |i: usize, v: &mut Vec<usize>| {
            if let Entity::Line { a, b } | Entity::Construction { a, b } = &self.entities[i].1 {
                point(*a, v);
                point(*b, v);
            }
        };
        let center = |i: usize, v: &mut Vec<usize>| match &self.entities[i].1 {
            Entity::Circle { center, .. }
            | Entity::Arc { center, .. }
            | Entity::Ellipse { center, .. } => point(*center, v),
            _ => {}
        };
        let ellipse = |i: usize, v: &mut Vec<usize>| {
            if let Entity::Ellipse { center, major, .. } = &self.entities[i].1 {
                point(*center, v);
                point(*major, v);
                v.push(self.entity_dof(i));
            }
        };
        match c {
            Constraint::Coincident { a, b } | Constraint::Distance { a, b, .. } => {
                point(*a, &mut v);
                point(*b, &mut v);
            }
            Constraint::Angle { a, b, .. } => {
                line(*a, &mut v);
                line(*b, &mut v);
            }
            Constraint::Horizontal { l } | Constraint::Vertical { l } => line(*l, &mut v),
            Constraint::Radius { c, .. } => v.push(self.entity_dof(*c)),
            Constraint::TangentLineCircle {
                line: l,
                circle: ci,
            } => {
                line(*l, &mut v);
                circle(*ci, &mut v);
            }
            Constraint::TangentLineArc { line: l, arc: a } => {
                line(*l, &mut v);
                arc(*a, &mut v);
            }
            Constraint::TangentCircles { a, b } => {
                circle(*a, &mut v);
                circle(*b, &mut v);
            }
            Constraint::Fix { p, .. } => point(*p, &mut v),
            Constraint::Parallel { a, b }
            | Constraint::Perpendicular { a, b }
            | Constraint::EqualLength { a, b } => {
                anyline(*a, &mut v);
                anyline(*b, &mut v);
            }
            Constraint::EqualCircles { a, b } => {
                circle(*a, &mut v);
                circle(*b, &mut v);
            }
            Constraint::EqualArcs { a, b } => {
                arc(*a, &mut v);
                arc(*b, &mut v);
            }
            Constraint::EqualCircleArc {
                circle: ci,
                arc: ai,
            } => {
                circle(*ci, &mut v);
                arc(*ai, &mut v);
            }
            Constraint::EqualArcCircle {
                arc: ai,
                circle: ci,
            } => {
                arc(*ai, &mut v);
                circle(*ci, &mut v);
            }
            Constraint::Concentric { a, b } => {
                center(*a, &mut v);
                center(*b, &mut v);
            }
            Constraint::OnLine { p, line: li } => {
                anyline(*li, &mut v);
                point(*p, &mut v);
            }
            Constraint::OnCircle { p, circle: ci } => {
                circle(*ci, &mut v);
                point(*p, &mut v);
            }
            Constraint::OnArc { p, arc: ai } => {
                arc(*ai, &mut v);
                point(*p, &mut v);
            }
            Constraint::OnEllipse { p, ellipse: eii } => {
                ellipse(*eii, &mut v);
                point(*p, &mut v);
            }
            Constraint::Symmetric { a, b, axis } => {
                point(*a, &mut v);
                point(*b, &mut v);
                anyline(*axis, &mut v);
            }
            Constraint::EqualSpacing { a, b, c } => {
                point(*a, &mut v);
                point(*b, &mut v);
                point(*c, &mut v);
            }
            Constraint::AlignedH { a, b } | Constraint::AlignedV { a, b } => {
                point(*a, &mut v);
                point(*b, &mut v);
            }
        }
        v
    }

    /// Equation count of a constraint (rows it contributes to the Jacobian).
    pub fn term_equations(c: &Constraint) -> usize {
        match c {
            Constraint::Coincident { .. }
            | Constraint::Fix { .. }
            | Constraint::Concentric { .. }
            | Constraint::Symmetric { .. }
            | Constraint::EqualSpacing { .. } => 2,
            _ => 1,
        }
    }

    /// Polyline approximation of every entity, for rendering/debug export.
    /// Arcs sweep CCW from start to end; segment counts are deterministic
    /// (max 7.5 deg per segment, circles 48-gons). M9 kinds: ellipses are
    /// affine-sampled at uniform parameter using the larger semi-axis as
    /// the curvature bound; splines are Catmull-Rom spans chord-sampled
    /// with the span length as curvature bound; polygons are closed
    /// chains; construction lines render like lines.
    pub fn polylines(&self, chord_tol_mm: f64) -> Vec<Vec<[f64; 2]>> {
        let pt = |i: usize| match self.entities[i].1 {
            Entity::Point { x, y } => [x, y],
            _ => unreachable!("entity kind checked at add time"),
        };
        let mut out = Vec::new();
        for (ei, (_, e)) in self.entities.iter().enumerate() {
            match e {
                Entity::Point { x, y } => out.push(vec![[*x, *y]]),
                Entity::Line { a, b } => out.push(vec![pt(*a), pt(*b)]),
                Entity::Construction { a, b } => out.push(vec![pt(*a), pt(*b)]),
                Entity::Circle { center, radius } => {
                    let c = pt(*center);
                    out.push(sample_arc(
                        c,
                        *radius,
                        0.0,
                        std::f64::consts::TAU,
                        chord_tol_mm,
                    ));
                }
                Entity::Arc { center, start, end } => {
                    let c = pt(*center);
                    let s = pt(*start);
                    let en = pt(*end);
                    let r = ((s[0] - c[0]).powi(2) + (s[1] - c[1]).powi(2)).sqrt();
                    let a0 = (s[1] - c[1]).atan2(s[0] - c[0]);
                    let a1 = (en[1] - c[1]).atan2(en[0] - c[0]);
                    let mut sweep = a1 - a0;
                    while sweep <= 0.0 {
                        sweep += std::f64::consts::TAU;
                    }
                    out.push(sample_arc(c, r, a0, a0 + sweep, chord_tol_mm));
                }
                Entity::Ellipse { .. } => {
                    let (_, major_vec, b) = self.ellipse_frame(ei);
                    let a = (major_vec[0].powi(2) + major_vec[1].powi(2)).sqrt();
                    let r_eff = a.max(b);
                    let segs = arc_segments(std::f64::consts::TAU, r_eff, chord_tol_mm);
                    out.push(sample_ellipse(&self.ellipse_frame(ei), segs));
                }
                Entity::Spline { pts } => {
                    let poly: Vec<[f64; 2]> = pts.iter().map(|&i| pt(i)).collect();
                    let segs: Vec<usize> = poly
                        .windows(2)
                        .map(|w| {
                            let span =
                                ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt();
                            arc_segments(std::f64::consts::PI, span.max(1e-9), chord_tol_mm)
                        })
                        .collect();
                    out.push(catmull_rom(&poly, &segs));
                }
                Entity::Polygon { pts } => {
                    let mut poly: Vec<[f64; 2]> = pts.iter().map(|&i| pt(i)).collect();
                    poly.push(poly[0]);
                    out.push(poly);
                }
            }
        }
        out
    }

    /// Coordinates of a point entity (kind checked at add time).
    pub fn point(&self, i: usize) -> [f64; 2] {
        match self.entities[i].1 {
            Entity::Point { x, y } => [x, y],
            _ => unreachable!("entity kind checked at add time"),
        }
    }

    /// Ellipse frame for entity `i`: (center, semi-major vector,
    /// semi-minor length). The semi-major vector's length is `a`.
    pub fn ellipse_frame(&self, i: usize) -> ([f64; 2], [f64; 2], f64) {
        let Entity::Ellipse {
            center,
            major,
            semi_minor,
        } = self.entities[i].1
        else {
            unreachable!("ellipse_frame on {}", entity_kind(&self.entities[i].1));
        };
        let c = self.point(center);
        let m = self.point(major);
        (c, [m[0] - c[0], m[1] - c[1]], semi_minor)
    }
}

pub fn entity_kind(e: &Entity) -> &'static str {
    match e {
        Entity::Point { .. } => "point",
        Entity::Line { .. } => "line",
        Entity::Circle { .. } => "circle",
        Entity::Arc { .. } => "arc",
        Entity::Ellipse { .. } => "ellipse",
        Entity::Spline { .. } => "spline",
        Entity::Polygon { .. } => "polygon",
        Entity::Construction { .. } => "construction",
    }
}

/// Segment count for an arc of `sweep` rad at radius `r` under a chord
/// sagitta budget of `chord_tol_mm` (shared by arcs, ellipses, splines).
pub(crate) fn arc_segments(sweep: f64, r: f64, chord_tol_mm: f64) -> usize {
    // chord sagitta s = r(1-cos(dθ/2)) <= tol  =>  dθ <= 2 acos(1-tol/r)
    let dmax = if chord_tol_mm >= r {
        std::f64::consts::PI / 24.0 // tiny circle: fall back to 7.5-deg steps
    } else {
        2.0 * (1.0 - chord_tol_mm / r).acos()
    };
    (sweep.abs() / dmax).ceil().max(1.0) as usize
}

/// Affine-sampled ellipse ring: p(θ) = c + a·cosθ·e1 + b·sinθ·e2 with
/// uniform θ (an exact n-gon under the linear map of the unit circle).
pub(crate) fn sample_ellipse(frame: &([f64; 2], [f64; 2], f64), segs: usize) -> Vec<[f64; 2]> {
    let (c, maj, b) = *frame;
    let a = (maj[0].powi(2) + maj[1].powi(2)).sqrt().max(1e-12);
    let (e1x, e1y) = (maj[0] / a, maj[1] / a);
    let (e2x, e2y) = (-e1y, e1x);
    (0..segs)
        .map(|k| {
            let t = std::f64::consts::TAU * k as f64 / segs as f64;
            let (co, si) = (t.cos(), t.sin());
            [
                c[0] + a * co * e1x + b * si * e2x,
                c[1] + a * co * e1y + b * si * e2y,
            ]
        })
        .collect()
}

/// Catmull-Rom chain through `poly` (end tangents clamped by repeating
/// the end points); `segs[k]` subdivisions for span k. Deterministic.
pub(crate) fn catmull_rom(poly: &[[f64; 2]], segs: &[usize]) -> Vec<[f64; 2]> {
    let n = poly.len();
    let mut out = Vec::new();
    for i in 0..n - 1 {
        let p0 = poly[i.saturating_sub(1)];
        let p1 = poly[i];
        let p2 = poly[i + 1];
        let p3 = poly[(i + 2).min(n - 1)];
        let steps = segs[i].max(1);
        for k in 0..steps {
            let t = k as f64 / steps as f64;
            let t2 = t * t;
            let t3 = t2 * t;
            let cr = |q: &[f64; 2], r: &[f64; 2], s: &[f64; 2], u: &[f64; 2], c: usize| {
                0.5 * (2.0 * r[c]
                    + (-q[c] + s[c]) * t
                    + (2.0 * q[c] - 5.0 * r[c] + 4.0 * s[c] - u[c]) * t2
                    + (-q[c] + 3.0 * r[c] - 3.0 * s[c] + u[c]) * t3)
            };
            out.push([cr(&p0, &p1, &p2, &p3, 0), cr(&p0, &p1, &p2, &p3, 1)]);
        }
    }
    out.push(poly[n - 1]);
    out
}

fn sample_arc(c: [f64; 2], r: f64, a0: f64, a1: f64, chord_tol_mm: f64) -> Vec<[f64; 2]> {
    let sweep = a1 - a0;
    let segs = arc_segments(sweep, r, chord_tol_mm);
    let d = sweep / segs as f64;
    (0..=segs)
        .map(|k| {
            let a = a0 + d * k as f64;
            [c[0] + r * a.cos(), c[1] + r * a.sin()]
        })
        .collect()
}
