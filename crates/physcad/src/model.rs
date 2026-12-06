//! `.pcm` model files: text -> parameters + CSG graph.
//!
//! Grammar (one statement per line; `#` starts a comment):
//!
//! ```text
//!   param NAME = EXPR              # numeric parameter, EXPR may use earlier params
//!   density = EXPR                 # material readout, g/cm^3 (geometry-irrelevant)
//!   NAME = box(W, H, D)
//!   NAME = cylinder(R, H, SEGS)
//!   NAME = sphere(R, RINGS, SEGS)
//!   NAME = torus(RING_R, TUBE_R, MAJOR_SEGS, MINOR_SEGS)
//!   NAME = move(NODE, X, Y, Z)
//!   NAME = union(A, B) | cut(A, B) | intersect(A, B)
//!
//!   # --- M4: sketches (entities + constraints; solved on demand) ---
//!   NAME = newsketch()
//!   NAME = point(SKETCH, X, Y)
//!   NAME = line(SKETCH, P1, P2)          # endpoints are point entities
//!   NAME = circle(SKETCH, CENTER, R)
//!   NAME = arc(SKETCH, CENTER, START, END)
//!   NAME = coincident(P1, P2) | distance(P1, P2, D) | angle(L1, L2, DEG)
//!   NAME = horizontal(L) | vertical(L) | radius(C, R) | fix(P, X, Y)
//!   NAME = tangent(L, C) | tangent(L, ARC) | tangent(C1, C2)
//!
//!   # --- M9: seven more constraints (parity ledger's missing set) ---
//!   NAME = parallel(L1, L2) | perpendicular(L1, L2) | equal(A, B)
//!   NAME = concentric(C1, C2) | oncurve(P, CURVE) | symmetric(P1, P2, AXIS)
//!   NAME = equal_spacing(P1, P2, P3)   # (b-a)-(c-b) = 0, 2 eqs
//!
//!   # --- M9: more entity kinds (see docs/MODEL_FILE.md for semantics) ---
//!   NAME = ellipse(SKETCH, CENTER, MAJOR_PT, SEMI_MINOR)
//!   NAME = spline(SKETCH, P1, P2, ...)   # Catmull-Rom through >= 2 points
//!   NAME = polygon(SKETCH, P1, P2, ...)  # closed chain, >= 3 points
//!   NAME = rect(SKETCH, P1, P2)          # axis-aligned rect from 2 corners
//!   NAME = cline(SKETCH, P1, P2)         # construction line / centerline
//!
//!   # --- M5: sketch regions -> solids (compose with CSG like any node) ---
//!   NAME = extrude(SKETCH, H)                 # solid z in [0, H]
//!   NAME = extrude(SKETCH, H, OFF)            # solid z in [OFF, OFF+H]
//!   NAME = extrude(SKETCH, H, OFF, SEGS)      # arcs/circles sampled as
//!                                             # SEGS-gons (0/omitted = chord tol)
//!   NAME = revolve(SKETCH, AXIS_LINE)         # full 360 deg about in-plane line
//!   NAME = revolve(SKETCH, AXIS_LINE, DEG)    # partial sweep (0 < DEG <= 360)
//!   NAME = revolve(SKETCH, AX, DEG, SWEEP_SEGS[, PROFILE_SEGS])
//!
//!   # --- M10-A: model-level construction geometry (named, referenceable) ---
//!   NAME = cplane(X, Y, Z, NX, NY, NZ)        # plane from point + normal
//!   NAME = cplane(SKETCH, CLINE)              # vertical plane through a
//!                                             # sketch line/cline (the 3D
//!                                             # meaning of that centerline)
//!   NAME = caxis(X1, Y1, Z1, X2, Y2, Z2)      # axis through two model points
//!   NAME = caxis(SKETCH, CLINE)               # sketch line/cline lifted to 3D
//!
//!   # --- M10-B/C: mirror + pattern lattices ---
//!   NAME = mirror(NODE, PLANE)                # PLANE must name a cplane
//!   NAME = rectpattern(NODE, NX, NY, UX,UY,UZ, VX,VY,VZ)
//!                                             # NX*NY translated copies,
//!                                             # instance (i,j) at i*u + j*v
//!   NAME = circpattern(NODE, AXIS, N, DEG)    # N copies rotated about a
//!                                             # named caxis, DEG apart
//!
//!   # --- M11: assemblies — placed components, BOM, interference ---
//!   NAME = component(BODY, X, Y, Z)           # place a body (any solid
//!                                             # feature, even a nested
//!                                             # assembly) by translation
//!   NAME = rotcomponent(BODY, AXIS, DEG, X, Y, Z)
//!                                             # rotate about a named
//!                                             # caxis, then translate
//!   NAME = placed(BODY, X, Y, Z, RX, RY, RZ)   # M11b: full rigid pose —
//!                                             # rotate about the world
//!                                             # origin by rotation
//!                                             # vector (rx,ry,rz deg),
//!                                             # then translate (the
//!                                             # data form a joint
//!                                             # solve writes back)
//!   NAME = assembly(C1, C2, ...)              # ordered components; the
//!                                             # assembly solid is their
//!                                             # exact union (overlaps
//!                                             # union, never sum)
//!   NAME = fixed(A, B)                        # M11 joint; M11b: the
//!                                             # solver copies A's
//!                                             # placement transform to B
//!   NAME = coincident_axis(AXIS_A, AXIS_B)    # both must name a caxis
//!   NAME = coincident_axis(AXIS_A, AXIS_B, C) # M11b: C (a component)
//!                                             # is the solved mover;
//!                                             # AXIS_B rides in C's
//!                                             # body-local space
//!   NAME = coincident_plane(PLA, PLB[, C[, OFF]])
//!                                             # M11c: cplane operands;
//!                                             # C the mover, OFF the
//!                                             # flip-aware offset (mm)
//!   NAME = distance(PTA, PTB, C, R)           # M11c: caxis ANCHOR
//!                                             # points at sphere radius
//!                                             # R; C's anchor rides in
//!                                             # its body-local space
//!   NAME = distance_axial(LINE, AXB, C, S)    # M11c: C's anchor pinned
//!                                             # at axial station S (mm)
//!                                             # along the ground line
//! ```
//!
//! The root of the solid is the LAST solid node defined (M10-A: trailing
//! construction nodes never become the root). Units: millimetres.
//! Node operands are plain names and must already be defined (files read
//! top-to-bottom — declaration order is the dependency order, typed as a
//! `Timeline` of features instead of parsed at draw time).
//!
//! M6: a geometry statement may PIN its feature id — `NAME@K = call(...)`
//! — making that feature's identity stable across renames of *other*
//! features and across insertion of new features mid-file. Unpinned
//! features take the next monotonic id at parse time (safe for appends;
//! insertion BEFORE an unpinned feature renumbers it — the documented
//! failure mode FM-6, why the editor must always pin).

use std::collections::BTreeMap;
use std::fmt;

use crate::expr;
use crate::sketch::{Constraint, Entity, Sketch};
use crate::timeline::{AxisDef, FeatureId, GeoNode, PlaneDef, Timeline};

#[derive(Clone, Debug)]
pub struct ModelError {
    pub file: String,
    pub line: usize,
    pub col: usize,
    pub msg: String,
}

impl fmt::Display for ModelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}:{}:{}: {}", self.file, self.line, self.col, self.msg)
    }
}

impl std::error::Error for ModelError {}

#[derive(Clone, Debug)]
pub struct Model {
    pub name: String,
    pub density_g_cm3: f64,
    pub graph: Timeline,
    /// M4: sketches declared in the same file (solved on demand).
    pub sketches: Vec<Sketch>,
}

/// Split arg list at top-level commas (nesting-aware; exprs may contain
/// their own parentheses).
fn split_args(s: &str) -> Result<Vec<String>, (usize, String)> {
    let mut depth = 0i32;
    let mut cur = String::new();
    let mut out = Vec::new();
    for ch in s.chars() {
        match ch {
            '(' => {
                depth += 1;
                cur.push(ch);
            }
            ')' => {
                depth -= 1;
                if depth < 0 {
                    return Err((0, "unbalanced ')' in call".into()));
                }
                cur.push(ch);
            }
            ',' if depth == 0 => {
                out.push(std::mem::take(&mut cur));
            }
            _ => cur.push(ch),
        }
    }
    if depth != 0 {
        return Err((0, "unbalanced '(' in call".into()));
    }
    out.push(cur);
    Ok(out)
}

/// `NAME = call(...)` right-hand side: returns (call_name, arg_strings).
fn parse_call(rhs: &str) -> Result<(String, Vec<String>), (usize, String)> {
    let t = rhs.trim();
    let open = t
        .find('(')
        .ok_or((1usize, "expected NAME = call(args...)".to_string()))?;
    let head = t[..open].trim();
    if !t.ends_with(')') {
        return Err((t.len(), "call must end with ')'".into()));
    }
    let inner = &t[open + 1..t.len() - 1];
    if inner.trim().is_empty() {
        return Ok((head.to_string(), Vec::new()));
    }
    let args = split_args(inner)?;
    Ok((head.to_string(), args))
}

fn ident(s: &str) -> Option<String> {
    let s = s.trim();
    let mut c = s.chars();
    let first = c.next()?;
    if !(first.is_ascii_alphabetic() || first == '_') {
        return None;
    }
    if c.all(|ch| ch.is_ascii_alphanumeric() || ch == '_') {
        Some(s.to_string())
    } else {
        None
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ArgKind {
    Num,
    Node,
    /// M5: a declared sketch name (resolved against the sketch table).
    Sketch,
    /// M5: a declared sketch entity name (resolved against ent_names).
    SketchEntity,
}

/// True if `call` is one of the M4 sketch statements (handled outside the
/// geometry-node path).
fn is_sketch_call(call: &str) -> bool {
    matches!(
        call,
        "newsketch"
            | "point"
            | "line"
            | "circle"
            | "arc"
            | "ellipse"
            | "spline"
            | "polygon"
            | "rect"
            | "cline"
            | "coincident"
            | "distance"
            | "angle"
            | "horizontal"
            | "vertical"
            | "radius"
            | "tangent"
            | "fix"
            | "parallel"
            | "perpendicular"
            | "equal"
            | "concentric"
            | "oncurve"
            | "symmetric"
            | "equal_spacing"
            | "aligned_h"
            | "aligned_v"
    )
}

fn sketch_arg_ident(
    arg: &str,
    file: &str,
    lineno: usize,
    what: &str,
) -> Result<String, ModelError> {
    ident(arg).ok_or_else(|| ModelError {
        file: file.to_string(),
        line: lineno,
        col: 1,
        msg: format!("{what}: operand {arg:?} is not a plain identifier"),
    })
}

/// Apply one sketch statement to the model's sketch list. Entity names
/// share the global namespace with geometry nodes (duplicate = error).
#[allow(clippy::too_many_arguments)] // parser context bundle, not an API
fn apply_sketch_call(
    call: &str,
    name: &str,
    args: &[String],
    lineno: usize,
    file: &str,
    params: &BTreeMap<String, f64>,
    graph: &Timeline,
    sketches: &mut Vec<Sketch>,
    ent_names: &mut BTreeMap<String, (usize, usize)>,
) -> Result<(), ModelError> {
    let err = |col: usize, msg: String| ModelError {
        file: file.to_string(),
        line: lineno,
        col,
        msg,
    };
    let argc = |want: usize| -> Result<(), ModelError> {
        if args.len() != want {
            return Err(err(
                1,
                format!("{call}() takes {want} arguments, got {}", args.len()),
            ));
        }
        Ok(())
    };
    let num = |s: &str| -> Result<f64, ModelError> {
        let e = expr::parse(s).map_err(|e| err(e.col, e.msg))?;
        let v = e.eval(params).map_err(|e| err(e.col, e.msg))?;
        if !v.is_finite() {
            return Err(err(1, format!("{call} {name}: value is not finite")));
        }
        Ok(v)
    };
    let find_sk = |n: &str| -> Result<usize, ModelError> {
        let n = sketch_arg_ident(n, file, lineno, call)?;
        sketches.iter().position(|s| s.name == n).ok_or_else(|| {
            err(
                1,
                format!("{call}: {n:?} is not a sketch (declare `NAME = newsketch()` above)"),
            )
        })
    };
    let find_ent = |n: &str| -> Result<(usize, usize), ModelError> {
        let n = sketch_arg_ident(n, file, lineno, call)?;
        ent_names.get(&n).copied().ok_or_else(|| {
            err(
                1,
                format!("{call}: entity {n:?} is not defined (entities must be declared above)"),
            )
        })
    };
    if call != "newsketch"
        && (graph.find(name).is_some()
            || ent_names.contains_key(name)
            || sketches.iter().any(|s| s.name == name))
    {
        return Err(err(1, format!("name {name:?} defined twice")));
    }
    match call {
        "newsketch" => {
            argc(0)?;
            if sketches.iter().any(|s| s.name == name) {
                return Err(err(1, format!("sketch {name:?} defined twice")));
            }
            sketches.push(Sketch::new(name));
        }
        "point" => {
            argc(3)?;
            let ski = find_sk(&args[0])?;
            let (x, y) = (num(&args[1])?, num(&args[2])?);
            let idx = sketches[ski]
                .add_entity(name, Entity::Point { x, y })
                .map_err(|e| err(1, e.to_string()))?;
            ent_names.insert(name.to_string(), (ski, idx));
        }
        "line" => {
            argc(3)?;
            let ski = find_sk(&args[0])?;
            let (sa, ia) = find_ent(&args[1])?;
            let (sb, ib) = find_ent(&args[2])?;
            same_sketch(sketches, call, ski, sa, sb, file, lineno)?;
            let idx = sketches[ski]
                .add_entity(name, Entity::Line { a: ia, b: ib })
                .map_err(|e| err(1, e.to_string()))?;
            ent_names.insert(name.to_string(), (ski, idx));
        }
        "circle" => {
            argc(3)?;
            let ski = find_sk(&args[0])?;
            let (sc, ic) = find_ent(&args[1])?;
            same_sketch(sketches, call, ski, sc, sc, file, lineno)?;
            let r = num(&args[2])?;
            let idx = sketches[ski]
                .add_entity(
                    name,
                    Entity::Circle {
                        center: ic,
                        radius: r,
                    },
                )
                .map_err(|e| err(1, e.to_string()))?;
            ent_names.insert(name.to_string(), (ski, idx));
        }
        "arc" => {
            argc(4)?;
            let ski = find_sk(&args[0])?;
            let (sc, ic) = find_ent(&args[1])?;
            let (ss, is_) = find_ent(&args[2])?;
            let (se, ie) = find_ent(&args[3])?;
            same_sketch(sketches, call, ski, sc, ss, file, lineno)?;
            same_sketch(sketches, call, ski, sc, se, file, lineno)?;
            let idx = sketches[ski]
                .add_entity(
                    name,
                    Entity::Arc {
                        center: ic,
                        start: is_,
                        end: ie,
                    },
                )
                .map_err(|e| err(1, e.to_string()))?;
            ent_names.insert(name.to_string(), (ski, idx));
        }
        // --- M9 entity kinds -------------------------------------------
        "ellipse" => {
            argc(4)?;
            let ski = find_sk(&args[0])?;
            let (sc, ic) = find_ent(&args[1])?;
            let (sm, im) = find_ent(&args[2])?;
            same_sketch(sketches, call, ski, sc, sm, file, lineno)?;
            let b = num(&args[3])?;
            let idx = sketches[ski]
                .add_entity(
                    name,
                    Entity::Ellipse {
                        center: ic,
                        major: im,
                        semi_minor: b,
                    },
                )
                .map_err(|e| err(1, e.to_string()))?;
            ent_names.insert(name.to_string(), (ski, idx));
        }
        "spline" => {
            if args.len() < 3 {
                return Err(err(
                    1,
                    format!("spline() takes a sketch + >= 2 points, got {}", args.len()),
                ));
            }
            let ski = find_sk(&args[0])?;
            let mut pts = Vec::with_capacity(args.len() - 1);
            for a in &args[1..] {
                let (s, i) = find_ent(a)?;
                same_sketch(sketches, call, ski, s, s, file, lineno)?;
                pts.push(i);
            }
            let idx = sketches[ski]
                .add_entity(name, Entity::Spline { pts })
                .map_err(|e| err(1, e.to_string()))?;
            ent_names.insert(name.to_string(), (ski, idx));
        }
        "polygon" => {
            if args.len() < 4 {
                return Err(err(
                    1,
                    format!("polygon() takes a sketch + >= 3 points, got {}", args.len()),
                ));
            }
            let ski = find_sk(&args[0])?;
            let mut pts = Vec::with_capacity(args.len() - 1);
            for a in &args[1..] {
                let (s, i) = find_ent(a)?;
                same_sketch(sketches, call, ski, s, s, file, lineno)?;
                pts.push(i);
            }
            let idx = sketches[ski]
                .add_entity(name, Entity::Polygon { pts })
                .map_err(|e| err(1, e.to_string()))?;
            ent_names.insert(name.to_string(), (ski, idx));
        }
        "rect" => {
            // axis-aligned rectangle from two opposite corners; the other
            // two corners get auto names carrying '$', which plain .pcm
            // identifiers cannot contain, so user name collisions are
            // impossible by construction.
            argc(3)?;
            let ski = find_sk(&args[0])?;
            let (sa, ia) = find_ent(&args[1])?;
            let (sb, ib) = find_ent(&args[2])?;
            same_sketch(sketches, call, ski, sa, sb, file, lineno)?;
            let [ax, ay] = sketches[ski].point(ia);
            let [bx, by] = sketches[ski].point(ib);
            let mut pts = vec![ia];
            let mut hidden: Vec<usize> = Vec::new();
            for (k, (x, y)) in [(bx, ay), (bx, by), (ax, by)].into_iter().enumerate() {
                if k == 1 {
                    pts.push(ib); // the second declared corner
                    continue;
                }
                let cn = format!("{name}$c{k}");
                if ent_names.contains_key(&cn) {
                    return Err(err(1, format!("internal rect corner {cn:?} defined twice")));
                }
                let ci = sketches[ski]
                    .add_entity(&cn, Entity::Point { x, y })
                    .map_err(|e| err(1, e.to_string()))?;
                ent_names.insert(cn, (ski, ci));
                pts.push(ci);
                hidden.push(ci);
            }
            let idx = sketches[ski]
                .add_entity(name, Entity::Polygon { pts })
                .map_err(|e| err(1, e.to_string()))?;
            ent_names.insert(name.to_string(), (ski, idx));
            // hidden corners are '$'-unreferenceable by the user, so the
            // sugar itself pins them axis-aligned to the declared pair:
            // a rect is a rect even under solving, with no free DOF left
            // dangling on entities nobody can name.
            let [c0, c2] = [hidden[0], hidden[1]];
            for (k, c) in [
                Constraint::AlignedH { a: ia, b: c0 },
                Constraint::AlignedV { a: ib, b: c0 },
                Constraint::AlignedV { a: ia, b: c2 },
                Constraint::AlignedH { a: ib, b: c2 },
            ]
            .into_iter()
            .enumerate()
            {
                sketches[ski]
                    .add_constraint(&format!("{name}$a{k}"), c)
                    .map_err(|e| err(1, e.to_string()))?;
            }
        }
        "aligned_h" | "aligned_v" => {
            argc(2)?;
            let (sa, ia) = find_ent(&args[0])?;
            let (sb, ib) = find_ent(&args[1])?;
            same_sketch(sketches, call, sa, sa, sb, file, lineno)?;
            let c = if call == "aligned_h" {
                Constraint::AlignedH { a: ia, b: ib }
            } else {
                Constraint::AlignedV { a: ia, b: ib }
            };
            sketches[sa]
                .add_constraint(name, c)
                .map_err(|e| err(1, e.to_string()))?;
        }
        "cline" => {
            argc(3)?;
            let ski = find_sk(&args[0])?;
            let (sa, ia) = find_ent(&args[1])?;
            let (sb, ib) = find_ent(&args[2])?;
            same_sketch(sketches, call, ski, sa, sb, file, lineno)?;
            let idx = sketches[ski]
                .add_entity(name, Entity::Construction { a: ia, b: ib })
                .map_err(|e| err(1, e.to_string()))?;
            ent_names.insert(name.to_string(), (ski, idx));
        }
        "coincident" => {
            argc(2)?;
            let (sa, ia) = find_ent(&args[0])?;
            let (sb, ib) = find_ent(&args[1])?;
            same_sketch(sketches, call, sa, sa, sb, file, lineno)?;
            sketches[sa]
                .add_constraint(name, Constraint::Coincident { a: ia, b: ib })
                .map_err(|e| err(1, e.to_string()))?;
        }
        "distance" => {
            argc(3)?;
            let (sa, ia) = find_ent(&args[0])?;
            let (sb, ib) = find_ent(&args[1])?;
            same_sketch(sketches, call, sa, sa, sb, file, lineno)?;
            let v = num(&args[2])?;
            sketches[sa]
                .add_constraint(
                    name,
                    Constraint::Distance {
                        a: ia,
                        b: ib,
                        value: v,
                    },
                )
                .map_err(|e| err(1, e.to_string()))?;
        }
        "angle" => {
            argc(3)?;
            let (sa, ia) = find_ent(&args[0])?;
            let (sb, ib) = find_ent(&args[1])?;
            same_sketch(sketches, call, sa, sa, sb, file, lineno)?;
            let deg = num(&args[2])?;
            sketches[sa]
                .add_constraint(
                    name,
                    Constraint::Angle {
                        a: ia,
                        b: ib,
                        radians: deg.to_radians(),
                    },
                )
                .map_err(|e| err(1, e.to_string()))?;
        }
        "horizontal" | "vertical" => {
            argc(1)?;
            let (sa, ia) = find_ent(&args[0])?;
            let c = if call == "horizontal" {
                Constraint::Horizontal { l: ia }
            } else {
                Constraint::Vertical { l: ia }
            };
            sketches[sa]
                .add_constraint(name, c)
                .map_err(|e| err(1, e.to_string()))?;
        }
        "radius" => {
            argc(2)?;
            let (sa, ia) = find_ent(&args[0])?;
            let v = num(&args[1])?;
            sketches[sa]
                .add_constraint(name, Constraint::Radius { c: ia, value: v })
                .map_err(|e| err(1, e.to_string()))?;
        }
        "tangent" => {
            argc(2)?;
            let (sa, ia) = find_ent(&args[0])?;
            let (sb, ib) = find_ent(&args[1])?;
            same_sketch(sketches, call, sa, sa, sb, file, lineno)?;
            // classify by entity kinds; order-insensitive pair match
            let ka = entity_kind_name(sketches, sa, ia);
            let kb = entity_kind_name(sketches, sb, ib);
            let c = if ka == "line" || kb == "line" {
                let (li, ci) = if ka == "line" { (ia, ib) } else { (ib, ia) };
                let ck = if ka == "line" { kb } else { ka };
                match ck {
                    "circle" => Constraint::TangentLineCircle {
                        line: li,
                        circle: ci,
                    },
                    "arc" => Constraint::TangentLineArc { line: li, arc: ci },
                    other => {
                        return Err(err(
                            1,
                            format!(
                                "tangent(line, {other}): use line+circle, line+arc or circle+circle"
                            ),
                        ));
                    }
                }
            } else if ka == "circle" && kb == "circle" {
                Constraint::TangentCircles { a: ia, b: ib }
            } else {
                return Err(err(
                    1,
                    format!("tangent({ka}, {kb}): use line+circle, line+arc or circle+circle"),
                ));
            };
            sketches[sa]
                .add_constraint(name, c)
                .map_err(|e| err(1, e.to_string()))?;
        }
        "fix" => {
            argc(3)?;
            let (sa, ia) = find_ent(&args[0])?;
            let (x, y) = (num(&args[1])?, num(&args[2])?);
            sketches[sa]
                .add_constraint(name, Constraint::Fix { p: ia, x, y })
                .map_err(|e| err(1, e.to_string()))?;
        }
        // --- M9 constraints (kind-dispatched pair ops like tangent) ---
        "parallel" | "perpendicular" => {
            argc(2)?;
            let (sa, ia) = find_ent(&args[0])?;
            let (sb, ib) = find_ent(&args[1])?;
            same_sketch(sketches, call, sa, sa, sb, file, lineno)?;
            let c = if call == "parallel" {
                Constraint::Parallel { a: ia, b: ib }
            } else {
                Constraint::Perpendicular { a: ia, b: ib }
            };
            sketches[sa]
                .add_constraint(name, c)
                .map_err(|e| err(1, e.to_string()))?;
        }
        "equal" => {
            argc(2)?;
            let (sa, ia) = find_ent(&args[0])?;
            let (sb, ib) = find_ent(&args[1])?;
            same_sketch(sketches, call, sa, sa, sb, file, lineno)?;
            let ka = entity_kind_name(sketches, sa, ia);
            let kb = entity_kind_name(sketches, sb, ib);
            let c = match (ka, kb) {
                ("line", "line") | ("construction", "line") | ("line", "construction") => {
                    Constraint::EqualLength { a: ia, b: ib }
                }
                ("construction", "construction") => Constraint::EqualLength { a: ia, b: ib },
                ("circle", "circle") => Constraint::EqualCircles { a: ia, b: ib },
                ("arc", "arc") => Constraint::EqualArcs { a: ia, b: ib },
                ("circle", "arc") => Constraint::EqualCircleArc {
                    circle: ia,
                    arc: ib,
                },
                ("arc", "circle") => Constraint::EqualArcCircle {
                    arc: ia,
                    circle: ib,
                },
                _ => {
                    return Err(err(
                        1,
                        format!(
                            "equal({ka}, {kb}): needs line/line, circle/circle, arc/arc or circle/arc"
                        ),
                    ));
                }
            };
            sketches[sa]
                .add_constraint(name, c)
                .map_err(|e| err(1, e.to_string()))?;
        }
        "concentric" => {
            argc(2)?;
            let (sa, ia) = find_ent(&args[0])?;
            let (sb, ib) = find_ent(&args[1])?;
            same_sketch(sketches, call, sa, sa, sb, file, lineno)?;
            sketches[sa]
                .add_constraint(name, Constraint::Concentric { a: ia, b: ib })
                .map_err(|e| err(1, e.to_string()))?;
        }
        "oncurve" => {
            argc(2)?;
            let (sa, ip) = find_ent(&args[0])?;
            let (sb, ic) = find_ent(&args[1])?;
            same_sketch(sketches, call, sa, sa, sb, file, lineno)?;
            let kc = entity_kind_name(sketches, sb, ic);
            let c = match kc {
                "line" | "construction" => Constraint::OnLine { p: ip, line: ic },
                "circle" => Constraint::OnCircle { p: ip, circle: ic },
                "arc" => Constraint::OnArc { p: ip, arc: ic },
                "ellipse" => Constraint::OnEllipse { p: ip, ellipse: ic },
                other => {
                    return Err(err(
                        1,
                        format!("oncurve(P, {other}): curve must be line/cline/circle/arc/ellipse"),
                    ));
                }
            };
            sketches[sa]
                .add_constraint(name, c)
                .map_err(|e| err(1, e.to_string()))?;
        }
        "symmetric" => {
            argc(3)?;
            let (sa, ia) = find_ent(&args[0])?;
            let (sb, ib) = find_ent(&args[1])?;
            let (sc, ic) = find_ent(&args[2])?;
            same_sketch(sketches, call, sa, sa, sb, file, lineno)?;
            same_sketch(sketches, call, sa, sa, sc, file, lineno)?;
            sketches[sa]
                .add_constraint(
                    name,
                    Constraint::Symmetric {
                        a: ia,
                        b: ib,
                        axis: ic,
                    },
                )
                .map_err(|e| err(1, e.to_string()))?;
        }
        "equal_spacing" => {
            argc(3)?;
            let (sa, ia) = find_ent(&args[0])?;
            let (sb, ib) = find_ent(&args[1])?;
            let (sc, ic) = find_ent(&args[2])?;
            same_sketch(sketches, call, sa, sa, sb, file, lineno)?;
            same_sketch(sketches, call, sa, sa, sc, file, lineno)?;
            sketches[sa]
                .add_constraint(
                    name,
                    Constraint::EqualSpacing {
                        a: ia,
                        b: ib,
                        c: ic,
                    },
                )
                .map_err(|e| err(1, e.to_string()))?;
        }
        _ => return Err(err(1, format!("unknown sketch call {call:?}"))),
    }
    Ok(())
}

fn same_sketch(
    sketches: &[Sketch],
    call: &str,
    want: usize,
    a: usize,
    b: usize,
    file: &str,
    lineno: usize,
) -> Result<(), ModelError> {
    let off = |i: usize| ModelError {
        file: file.to_string(),
        line: lineno,
        col: 1,
        msg: format!(
            "{call}: operand is in sketch {:?}, expected {:?}",
            sketches[i].name, sketches[want].name
        ),
    };
    if a != want {
        return Err(off(a));
    }
    if b != want {
        return Err(off(b));
    }
    Ok(())
}

fn entity_kind_name(sketches: &[Sketch], ski: usize, ent: usize) -> &'static str {
    crate::sketch::entity_kind(&sketches[ski].entities[ent].1)
}

/// Parse model source into parameters + a GeoGraph (no kernel work yet).
pub fn parse_model(src: &str, file: &str) -> Result<Model, ModelError> {
    let mut graph = Timeline::default();
    let mut params: BTreeMap<String, f64> = BTreeMap::new();
    let mut density: Option<f64> = None;
    let mut sketches: Vec<Sketch> = Vec::new();
    let mut ent_names: BTreeMap<String, (usize, usize)> = BTreeMap::new();
    let mut node_count = 0usize;

    let err = |line: usize, col: usize, msg: String| ModelError {
        file: file.to_string(),
        line,
        col,
        msg,
    };

    for (lineno, raw) in src.lines().enumerate().map(|(i, l)| (i + 1, l)) {
        let line = raw.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let Some(eq) = line.find('=') else {
            return Err(err(
                lineno,
                1,
                format!("expected 'name = ...', got {line:?}"),
            ));
        };
        let lhs = line[..eq].trim();
        let rhs = &line[eq + 1..];

        if lhs == "density" {
            let e = expr::parse(rhs).map_err(|e| err(lineno, e.col, e.msg))?;
            let v = e.eval(&params).map_err(|e| err(lineno, e.col, e.msg))?;
            if v <= 0.0 || !v.is_finite() {
                return Err(err(
                    lineno,
                    1,
                    "density must be a positive finite number".to_string(),
                ));
            }
            density = Some(v);
            continue;
        }

        if let Some(rest) = lhs.strip_prefix("param") {
            let Some(name) = ident(rest) else {
                return Err(err(
                    lineno,
                    1,
                    format!("bad parameter name {:?}", rest.trim()),
                ));
            };
            let e = expr::parse(rhs).map_err(|e| err(lineno, e.col, e.msg))?;
            let v = e.eval(&params).map_err(|e| err(lineno, e.col, e.msg))?;
            if !v.is_finite() {
                return Err(err(lineno, 1, format!("param {name} is not finite")));
            }
            params.insert(name, v);
            continue;
        }

        // M8: a leading '!' marks the feature suppressed in the file
        // (grammar docs/MODEL_FILE.md). Stripped before the id-pin split.
        let (suppressed, lhs) = match lhs.strip_prefix('!') {
            Some(rest) => (true, rest.trim()),
            None => (false, lhs),
        };
        // M6: optional feature-id pin `NAME@K` on geometry statements.
        let (nm, pin) = match lhs.split_once('@') {
            Some((n, k)) => {
                let Ok(k) = k.trim().parse::<u32>() else {
                    return Err(err(
                        lineno,
                        1,
                        format!("feature id {k:?} must be an integer (NAME@K, K >= 1)"),
                    ));
                };
                (n, Some(FeatureId(k)))
            }
            None => (lhs, None),
        };
        let Some(name) = ident(nm) else {
            return Err(err(lineno, 1, format!("bad node name {lhs:?}")));
        };
        let (call, args) = parse_call(rhs).map_err(|(col, m)| err(lineno, eq + 1 + col, m))?;

        // M4 sketch statements live in their own tables, not the timeline.
        // M11c carve-out: a FOUR-argument `distance` is an assembly joint
        // (`distance(PTA, PTB, C, R)`); the sketch form is exactly 3 args,
        // so every pre-M11c file dispatches exactly as before.
        if is_sketch_call(&call) && !(call == "distance" && args.len() == 4) {
            if suppressed {
                return Err(err(
                    lineno,
                    1,
                    "suppression marker (!) is only allowed on geometry nodes".to_string(),
                ));
            }
            if pin.is_some() {
                return Err(err(
                    lineno,
                    1,
                    "feature id pin (@K) is only allowed on geometry nodes".to_string(),
                ));
            }
            apply_sketch_call(
                &call,
                &name,
                &args,
                lineno,
                file,
                &params,
                &graph,
                &mut sketches,
                &mut ent_names,
            )?;
            continue;
        }

        // Per-call argument signature: numeric expressions vs node names
        // vs (M5) sketch/entity names. Evaluating a node-name slot as an
        // expression would surface the wrong error ("unknown variable"),
        // so classify before evaluating. extrude/revolve have optional
        // trailing args, hence arity-keyed signatures.
        let sig: Vec<ArgKind> = match call.as_str() {
            "box" | "cylinder" | "sphere" => vec![ArgKind::Num; 3],
            "torus" => vec![ArgKind::Num; 4],
            "move" => vec![ArgKind::Node, ArgKind::Num, ArgKind::Num, ArgKind::Num],
            "union" | "cut" | "intersect" => vec![ArgKind::Node; 2],
            // M10-A: construction geometry. Point+normal plane / two-point
            // axis (6 nums), or a sketch line/cline reference (2 names).
            "cplane" | "caxis" => match args.len() {
                6 => vec![ArgKind::Num; 6],
                2 => vec![ArgKind::Sketch, ArgKind::SketchEntity],
                n => {
                    return Err(err(
                        lineno,
                        1,
                        format!("{call}() takes 6 numbers or (SKETCH, CLINE), got {n} arguments"),
                    ));
                }
            },
            // M10-B/C: mirror + pattern lattices.
            "mirror" => vec![ArgKind::Node; 2],
            "rectpattern" => {
                if args.len() != 9 {
                    return Err(err(
                        lineno,
                        1,
                        format!(
                            "rectpattern() takes NODE, NX, NY, UX,UY,UZ, VX,VY,VZ (9 args), got {}",
                            args.len()
                        ),
                    ));
                }
                vec![
                    ArgKind::Node,
                    ArgKind::Num,
                    ArgKind::Num,
                    ArgKind::Num,
                    ArgKind::Num,
                    ArgKind::Num,
                    ArgKind::Num,
                    ArgKind::Num,
                    ArgKind::Num,
                ]
            }
            "circpattern" => vec![ArgKind::Node, ArgKind::Node, ArgKind::Num, ArgKind::Num],
            // M11: assembly placement + joint data seams.
            "component" => vec![ArgKind::Node, ArgKind::Num, ArgKind::Num, ArgKind::Num],
            "rotcomponent" => vec![
                ArgKind::Node,
                ArgKind::Node,
                ArgKind::Num,
                ArgKind::Num,
                ArgKind::Num,
                ArgKind::Num,
            ],
            // M11b: full rigid placement (6-DOF solved-pose form).
            "placed" => vec![
                ArgKind::Node,
                ArgKind::Num,
                ArgKind::Num,
                ArgKind::Num,
                ArgKind::Num,
                ArgKind::Num,
                ArgKind::Num,
            ],
            "assembly" => {
                if args.is_empty() {
                    return Err(err(
                        lineno,
                        1,
                        "assembly() needs >= 1 component".to_string(),
                    ));
                }
                vec![ArgKind::Node; args.len()]
            }
            // M11/M11c joint calls: the arity signature lives in ONE
            // function the M12c joint-creation UI also runs (shared
            // grammar guard — the refusal strings cannot drift).
            "fixed" | "coincident_axis" | "coincident_plane" | "distance" | "distance_axial" => {
                joint_arg_sig(&call, args.len()).map_err(|m| err(lineno, 1, m))?
            }
            "extrude" => match args.len() {
                2 => vec![ArgKind::Sketch, ArgKind::Num],
                3 => vec![ArgKind::Sketch, ArgKind::Num, ArgKind::Num],
                4 => vec![ArgKind::Sketch, ArgKind::Num, ArgKind::Num, ArgKind::Num],
                n => {
                    return Err(err(
                        lineno,
                        1,
                        format!("extrude() takes 2..4 arguments, got {n}"),
                    ));
                }
            },
            "revolve" => match args.len() {
                2 => vec![ArgKind::Sketch, ArgKind::SketchEntity],
                3 => vec![ArgKind::Sketch, ArgKind::SketchEntity, ArgKind::Num],
                4 => vec![
                    ArgKind::Sketch,
                    ArgKind::SketchEntity,
                    ArgKind::Num,
                    ArgKind::Num,
                ],
                5 => vec![
                    ArgKind::Sketch,
                    ArgKind::SketchEntity,
                    ArgKind::Num,
                    ArgKind::Num,
                    ArgKind::Num,
                ],
                n => {
                    return Err(err(
                        lineno,
                        1,
                        format!("revolve() takes 2..5 arguments, got {n}"),
                    ));
                }
            },
            other => {
                return Err(err(
                    lineno,
                    1,
                    format!("unknown geometry call {other:?} (args: {})", args.len()),
                ));
            }
        };
        if args.len() != sig.len() {
            return Err(err(
                lineno,
                1,
                format!(
                    "{}() takes {} arguments, got {}",
                    call,
                    sig.len(),
                    args.len()
                ),
            ));
        }

        let mut vals: Vec<f64> = Vec::with_capacity(args.len());
        let mut idx: Vec<usize> = Vec::with_capacity(args.len());
        let mut names: Vec<String> = Vec::with_capacity(args.len());
        // M6: node-name slots carry stable FeatureIds (sketch/entity
        // slots keep FeatureId(0) and are never read for operands).
        let mut ops: Vec<FeatureId> = Vec::with_capacity(args.len());
        for (k, kind) in sig.iter().enumerate() {
            match kind {
                ArgKind::Num => {
                    let e = expr::parse(&args[k]).map_err(|e| err(lineno, e.col, e.msg))?;
                    vals.push(e.eval(&params).map_err(|e| err(lineno, e.col, e.msg))?);
                    idx.push(usize::MAX);
                    names.push(String::new());
                    ops.push(FeatureId(0));
                }
                ArgKind::Node => {
                    let n = ident(&args[k]).ok_or_else(|| {
                        err(
                            lineno,
                            1,
                            format!("{}() argument {} must be a node name", call, k + 1),
                        )
                    })?;
                    let fid = graph.find(&n).ok_or_else(|| {
                        err(
                            lineno,
                            1,
                            format!("{}() references undefined node {n:?}", call),
                        )
                    })?;
                    ops.push(fid);
                    idx.push(usize::MAX);
                    vals.push(0.0);
                    names.push(n);
                }
                ArgKind::Sketch => {
                    ops.push(FeatureId(0));
                    let n = ident(&args[k]).ok_or_else(|| {
                        err(
                            lineno,
                            1,
                            format!("{}() argument {} must be a sketch name", call, k + 1),
                        )
                    })?;
                    let si = sketches.iter().position(|s| s.name == n).ok_or_else(|| {
                        err(
                            lineno,
                            1,
                            format!("{}() references undefined sketch {n:?}", call),
                        )
                    })?;
                    idx.push(si);
                    vals.push(0.0);
                    names.push(n);
                }
                ArgKind::SketchEntity => {
                    ops.push(FeatureId(0));
                    let n = ident(&args[k]).ok_or_else(|| {
                        err(
                            lineno,
                            1,
                            format!("{}() argument {} must be a sketch entity name", call, k + 1),
                        )
                    })?;
                    let (ski, ei) = ent_names.get(&n).copied().ok_or_else(|| {
                        err(
                            lineno,
                            1,
                            format!("{}() references undefined sketch entity {n:?}", call),
                        )
                    })?;
                    let kind_name = crate::sketch::entity_kind(&sketches[ski].entities[ei].1);
                    // revolve axes may be real lines or M9 construction
                    // centerlines (docs: centerlines give a Revolve axis).
                    if kind_name != "line" && kind_name != "construction" {
                        return Err(err(
                            lineno,
                            1,
                            format!(
                                "{}() axis {n:?} is {kind_name}, must be a line or cline entity",
                                call
                            ),
                        ));
                    }
                    idx.push(ei);
                    vals.push(0.0);
                    names.push(n);
                }
            }
        }
        let int_arg = |slot: usize, lo: i64, v: f64| -> Result<usize, ModelError> {
            if v.fract() != 0.0 || v < lo as f64 || v > 4_000_000.0 {
                return Err(err(
                    lineno,
                    1,
                    format!(
                        "{}() argument {} must be a whole number >= {lo} (got {v})",
                        call,
                        slot + 1
                    ),
                ));
            }
            Ok(v as usize)
        };
        let node = match call.as_str() {
            "box" => GeoNode::Box {
                w: vals[0],
                h: vals[1],
                d: vals[2],
            },
            "cylinder" => GeoNode::Cylinder {
                r: vals[0],
                h: vals[1],
                segs: int_arg(2, 3, vals[2])?,
            },
            "sphere" => GeoNode::Sphere {
                r: vals[0],
                rings: int_arg(1, 2, vals[1])?,
                segs: int_arg(2, 3, vals[2])?,
            },
            "torus" => GeoNode::Torus {
                r: vals[0],
                tube: vals[1],
                major_segs: int_arg(2, 3, vals[2])?,
                minor_segs: int_arg(3, 3, vals[3])?,
            },
            "extrude" => GeoNode::Extrude {
                sketch: names[0].clone(),
                height: vals[1],
                offset: if args.len() >= 3 { vals[2] } else { 0.0 },
                profile_segs: if args.len() >= 4 {
                    int_arg(3, 3, vals[3])?
                } else {
                    0
                },
            },
            "revolve" => {
                let deg = if args.len() >= 3 { vals[2] } else { 360.0 };
                if !(deg > 0.0 && deg <= 360.0) {
                    return Err(err(
                        lineno,
                        1,
                        format!("revolve() sweep angle must be in (0, 360] degrees (got {deg})"),
                    ));
                }
                GeoNode::Revolve {
                    sketch: names[0].clone(),
                    axis: names[1].clone(),
                    angle: deg.to_radians(),
                    sweep_segs: if args.len() >= 4 {
                        int_arg(3, 3, vals[3])?
                    } else {
                        96
                    },
                    profile_segs: if args.len() >= 5 {
                        int_arg(4, 3, vals[4])?
                    } else {
                        0
                    },
                }
            }
            "move" => GeoNode::Move {
                node: ops[0],
                x: vals[1],
                y: vals[2],
                z: vals[3],
            },
            // M10-A: construction geometry nodes.
            "cplane" => {
                if args.len() == 6 {
                    let n = [vals[3], vals[4], vals[5]];
                    let norm = glam::DVec3::from(n).length();
                    if !(n.iter().all(|v| v.is_finite())) || norm < 1e-12 {
                        return Err(err(
                            lineno,
                            1,
                            "cplane(): normal must be finite and non-zero".to_string(),
                        ));
                    }
                    GeoNode::CPlane {
                        plane: PlaneDef::PointNormal {
                            p: [vals[0], vals[1], vals[2]],
                            n,
                        },
                    }
                } else {
                    GeoNode::CPlane {
                        plane: PlaneDef::SketchCline {
                            sketch: names[0].clone(),
                            cline: names[1].clone(),
                        },
                    }
                }
            }
            "caxis" => {
                if args.len() == 6 {
                    let (a, b) = ([vals[0], vals[1], vals[2]], [vals[3], vals[4], vals[5]]);
                    let d = glam::DVec3::from(b) - glam::DVec3::from(a);
                    if a.iter().chain(b.iter()).any(|v| !v.is_finite())
                        || d.length_squared() < 1e-24
                    {
                        return Err(err(
                            lineno,
                            1,
                            "caxis(): points must be finite and distinct".to_string(),
                        ));
                    }
                    GeoNode::CAxis {
                        axis: AxisDef::TwoPoints { a, b },
                    }
                } else {
                    GeoNode::CAxis {
                        axis: AxisDef::SketchCline {
                            sketch: names[0].clone(),
                            cline: names[1].clone(),
                        },
                    }
                }
            }
            "union" => GeoNode::Union {
                a: ops[0],
                b: ops[1],
            },
            "cut" => GeoNode::Cut {
                a: ops[0],
                b: ops[1],
            },
            "intersect" => GeoNode::Intersect {
                a: ops[0],
                b: ops[1],
            },
            // M10-B/C: operand kinds are checked at PARSE time here;
            // resolve_plane/resolve_axis keep the same messages for
            // programmatically built timelines (eval time).
            "mirror" => {
                let is_plane = matches!(
                    graph.feature(ops[1]).map(|f| &f.op),
                    Some(GeoNode::CPlane { .. })
                );
                if !is_plane {
                    return Err(err(
                        lineno,
                        1,
                        format!(
                            "mirror(): plane argument {:?} must name a cplane node",
                            names[1]
                        ),
                    ));
                }
                if graph
                    .feature(ops[0])
                    .is_some_and(|f| f.op.is_construction())
                {
                    return Err(err(
                        lineno,
                        1,
                        format!(
                            "mirror(): cannot mirror construction geometry ({:?})",
                            names[0]
                        ),
                    ));
                }
                GeoNode::Mirror {
                    node: ops[0],
                    plane: ops[1],
                }
            }
            "rectpattern" => {
                if graph
                    .feature(ops[0])
                    .is_some_and(|f| f.op.is_construction())
                {
                    return Err(err(
                        lineno,
                        1,
                        format!(
                            "rectpattern(): cannot pattern construction geometry ({:?})",
                            names[0]
                        ),
                    ));
                }
                GeoNode::RectPattern {
                    node: ops[0],
                    nx: int_arg(1, 1, vals[1])?,
                    ny: int_arg(2, 1, vals[2])?,
                    ux: vals[3],
                    uy: vals[4],
                    uz: vals[5],
                    vx: vals[6],
                    vy: vals[7],
                    vz: vals[8],
                }
            }
            "circpattern" => {
                let is_axis = matches!(
                    graph.feature(ops[1]).map(|f| &f.op),
                    Some(GeoNode::CAxis { .. })
                );
                if !is_axis {
                    return Err(err(
                        lineno,
                        1,
                        format!(
                            "circpattern(): axis argument {:?} must name a caxis node",
                            names[1]
                        ),
                    ));
                }
                if graph
                    .feature(ops[0])
                    .is_some_and(|f| f.op.is_construction())
                {
                    return Err(err(
                        lineno,
                        1,
                        format!(
                            "circpattern(): cannot pattern construction geometry ({:?})",
                            names[0]
                        ),
                    ));
                }
                GeoNode::CircPattern {
                    node: ops[0],
                    axis: ops[1],
                    count: int_arg(2, 1, vals[2])?,
                    step_deg: vals[3],
                }
            }
            // M11: assembly placement + joint data seams. Operand kinds
            // are checked at PARSE time here (same discipline as
            // M10-B/C); eval-time guards cover programmatic timelines.
            "component" => {
                let f = graph.feature(ops[0]).map(|f| f.op.is_solid_operand());
                if !matches!(f, Some(true)) {
                    return Err(err(
                        lineno,
                        1,
                        format!(
                            "component(): body {:?} must be an existing solid feature",
                            names[0]
                        ),
                    ));
                }
                GeoNode::Component {
                    body: ops[0],
                    x: vals[1],
                    y: vals[2],
                    z: vals[3],
                }
            }
            "rotcomponent" => {
                if !graph
                    .feature(ops[0])
                    .is_some_and(|f| f.op.is_solid_operand())
                {
                    return Err(err(
                        lineno,
                        1,
                        format!(
                            "rotcomponent(): body {:?} must be an existing solid feature",
                            names[0]
                        ),
                    ));
                }
                if !matches!(
                    graph.feature(ops[1]).map(|f| &f.op),
                    Some(GeoNode::CAxis { .. })
                ) {
                    return Err(err(
                        lineno,
                        1,
                        format!(
                            "rotcomponent(): axis argument {:?} must name a caxis node",
                            names[1]
                        ),
                    ));
                }
                GeoNode::RotComponent {
                    body: ops[0],
                    axis: ops[1],
                    deg: vals[2],
                    x: vals[3],
                    y: vals[4],
                    z: vals[5],
                }
            }
            "placed" => {
                if !graph
                    .feature(ops[0])
                    .is_some_and(|f| f.op.is_solid_operand())
                {
                    return Err(err(
                        lineno,
                        1,
                        format!(
                            "placed(): body {:?} must be an existing solid feature",
                            names[0]
                        ),
                    ));
                }
                GeoNode::Placed {
                    body: ops[0],
                    x: vals[1],
                    y: vals[2],
                    z: vals[3],
                    rx: vals[4],
                    ry: vals[5],
                    rz: vals[6],
                }
            }
            "assembly" => {
                for (k, pid) in ops.iter().enumerate() {
                    if !graph.feature(*pid).is_some_and(|f| f.op.is_component()) {
                        return Err(err(
                            lineno,
                            1,
                            format!(
                                "assembly(): part {} ({:?}) must be a component or rotcomponent node",
                                k + 1,
                                names[k]
                            ),
                        ));
                    }
                }
                GeoNode::Assembly { parts: ops.clone() }
            }
            // M11/M11c joint kinds: the operand-kind guards and node
            // construction live in ONE pub function (joint_admission)
            // that the M12c joint-creation UI also calls — shared
            // grammar, verbatim refusal strings, no reimplementation.
            "fixed" | "coincident_axis" | "coincident_plane" | "distance" | "distance_axial" => {
                joint_admission(&call, &graph, &names, &ops, &vals)
                    .map_err(|m| err(lineno, 1, m))?
            }
            _ => unreachable!("signature matched above"),
        };
        let new_id = match pin {
            Some(id) => {
                graph
                    .push_with_id(&name, id, node)
                    .map_err(|m| err(lineno, 1, m))?;
                id
            }
            None => graph.push(&name, node).map_err(|m| err(lineno, 1, m))?,
        };
        if suppressed && let Some(f) = graph.features.iter_mut().find(|f| f.id == new_id) {
            f.suppressed = true;
        }
        node_count += 1;
    }

    if node_count == 0 && sketches.is_empty() {
        return Err(err(
            0,
            0,
            "model defines no geometry or sketches".to_string(),
        ));
    }
    Ok(Model {
        name: file.to_string(),
        density_g_cm3: density.unwrap_or(1.0),
        graph,
        sketches,
    })
}

// ------------------------------------------------- M12c shared guards
//
// The joint-call grammar checks, lifted VERBATIM out of the file
// parser: the parser's joint arms now delegate to these functions, and
// the M12c assembly-window joint-creation UI queries the SAME ones —
// the guards are the CLI's, not reimplemented, and the refusal strings
// cannot drift (shown verbatim on grayed-out kinds).

/// The joint-call arity signature (what the parser's `sig` phase
/// computes for the five joint kinds). `Err` carries the parser's
/// verbatim arity refusal line.
fn joint_arg_sig(call: &str, argc: usize) -> Result<Vec<ArgKind>, String> {
    match call {
        "fixed" => {
            if argc != 2 {
                return Err(format!("fixed() takes 2 nodes, got {argc}"));
            }
            Ok(vec![ArgKind::Node; 2])
        }
        "coincident_axis" => {
            if !(2..=3).contains(&argc) {
                return Err(format!(
                    "coincident_axis() takes (AXIS_A, AXIS_B) or (AXIS_A, AXIS_B, COMPONENT), got {argc}"
                ));
            }
            Ok(vec![ArgKind::Node; argc])
        }
        // M11c: three more mate kinds on the same joint data seam.
        "coincident_plane" => {
            if !(2..=4).contains(&argc) {
                return Err(format!(
                    "coincident_plane() takes (PLA, PLB), (PLA, PLB, COMPONENT) or (PLA, PLB, COMPONENT, OFFSET_MM), got {argc}"
                ));
            }
            let mut sig = vec![ArgKind::Node; argc.min(3)];
            if argc == 4 {
                sig.push(ArgKind::Num);
            }
            Ok(sig)
        }
        "distance" | "distance_axial" => {
            // (only the 4-arg `distance` reaches this path — the
            // 3-arg sketch constraint dispatched earlier)
            if argc != 4 {
                return Err(format!(
                    "{call}() takes (ANCHOR_A, ANCHOR_B, COMPONENT, MM), got {argc}"
                ));
            }
            Ok(vec![
                ArgKind::Node,
                ArgKind::Node,
                ArgKind::Node,
                ArgKind::Num,
            ])
        }
        _ => unreachable!("joint_arg_sig called for non-joint call {call:?}"),
    }
}

/// The CLI's joint ARITY guard, exposed for the M12c joint-creation UI
/// (the offered-kinds filter runs the same arity check the parser
/// does; the refusal line is the parser's, verbatim).
pub fn joint_arity_guard(call: &str, argc: usize) -> Result<(), String> {
    joint_arg_sig(call, argc).map(|_| ())
}

/// The CLI's joint OPERAND-KIND guards + joint-node construction,
/// exposed for the M12c joint-creation UI (arity must already pass —
/// the parser's order). `names`/`ops`/`vals` are the positional arrays
/// the parser builds (node slots carry the resolved FeatureId, numeric
/// slots F0/0.0/its value). `Err` carries the refusal string verbatim;
/// `Ok(GeoNode::Joint)` is the node the parser would push.
pub fn joint_admission(
    call: &str,
    graph: &Timeline,
    names: &[String],
    ops: &[FeatureId],
    vals: &[f64],
) -> Result<GeoNode, String> {
    match call {
        "fixed" => {
            for (k, pid) in ops.iter().enumerate() {
                match graph.feature(*pid).map(|f| f.op.is_solid_operand()) {
                    Some(true) => {}
                    _ => {
                        return Err(format!(
                            "fixed(): operand {} ({:?}) must be a solid or assembly feature",
                            k + 1,
                            names[k]
                        ));
                    }
                }
            }
            Ok(GeoNode::Joint {
                kind: crate::timeline::JointKind::Fixed,
                a: ops[0],
                b: ops[1],
                comp: None,
                d: 0.0,
            })
        }
        "coincident_axis" => {
            for (k, pid) in ops.iter().enumerate().take(2) {
                if !matches!(
                    graph.feature(*pid).map(|f| &f.op),
                    Some(GeoNode::CAxis { .. })
                ) {
                    return Err(format!(
                        "coincident_axis(): operand {} ({:?}) must name a caxis node",
                        k + 1,
                        names[k]
                    ));
                }
            }
            let comp = if ops.len() == 3 {
                // M11b: the mover operand must be a placement node
                if !graph.feature(ops[2]).is_some_and(|f| f.op.is_component()) {
                    return Err(format!(
                        "coincident_axis(): operand 3 ({:?}) must name a component, rotcomponent, or placed node (the part to move)",
                        names[2]
                    ));
                }
                Some(ops[2])
            } else {
                None
            };
            Ok(GeoNode::Joint {
                kind: crate::timeline::JointKind::CoincidentAxis,
                a: ops[0],
                b: ops[1],
                comp,
                d: 0.0,
            })
        }
        // M11c: coincident_plane / distance / distance_axial.
        // Operand kinds, same discipline as above: coincident_plane
        // answers to cplane nodes (its semantics are flip-aware
        // ORIENTED planes, see joint.rs), the two distance kinds to
        // caxis anchors.
        "coincident_plane" => {
            for (k, pid) in ops.iter().enumerate().take(2) {
                if !matches!(
                    graph.feature(*pid).map(|f| &f.op),
                    Some(GeoNode::CPlane { .. })
                ) {
                    return Err(format!(
                        "coincident_plane(): operand {} ({:?}) must name a cplane node",
                        k + 1,
                        names[k]
                    ));
                }
            }
            let comp = if ops.len() >= 3 {
                if !graph.feature(ops[2]).is_some_and(|f| f.op.is_component()) {
                    return Err(format!(
                        "coincident_plane(): operand 3 ({:?}) must name a component, rotcomponent, or placed node (the part to move)",
                        names[2]
                    ));
                }
                Some(ops[2])
            } else {
                None
            };
            Ok(GeoNode::Joint {
                kind: crate::timeline::JointKind::CoincidentPlane,
                a: ops[0],
                b: ops[1],
                comp,
                d: if ops.len() == 4 { vals[3] } else { 0.0 },
            })
        }
        "distance" | "distance_axial" => {
            for (k, pid) in ops.iter().enumerate().take(2) {
                if !matches!(
                    graph.feature(*pid).map(|f| &f.op),
                    Some(GeoNode::CAxis { .. })
                ) {
                    return Err(format!(
                        "{call}(): operand {} ({:?}) must name a caxis node (its first pinned point is the anchor)",
                        k + 1,
                        names[k]
                    ));
                }
            }
            if !graph.feature(ops[2]).is_some_and(|f| f.op.is_component()) {
                return Err(format!(
                    "{call}(): operand 3 ({:?}) must name a component, rotcomponent, or placed node (the part to move)",
                    names[2]
                ));
            }
            let kind = if call == "distance" {
                if vals[3] < 0.0 {
                    return Err(format!(
                        "distance(): radius {} mm must be >= 0 (a coincident-plane offset may be negative; a sphere radius may not)",
                        vals[3]
                    ));
                }
                crate::timeline::JointKind::Distance
            } else {
                crate::timeline::JointKind::DistanceAxial
            };
            Ok(GeoNode::Joint {
                kind,
                a: ops[0],
                b: ops[1],
                comp: Some(ops[2]),
                d: vals[3],
            })
        }
        _ => unreachable!("joint_admission called for non-joint call {call:?}"),
    }
}

/// M8: canonical re-emission for `physcad edit --out`. Values inlined
/// (params collapse to their evaluated numbers), comments dropped,
/// every id pinned (`name@K`) so later edits/inserts are stable, and
/// suppressed features re-emitted with the `!` marker. Files that
/// contain sketches are REFUSED rather than emitted with them lost.
pub fn canonical_pcm(m: &Model) -> Result<String, String> {
    if !m.sketches.is_empty() {
        return Err(
            "canonical re-emission does not yet support sketch statements (M8 limit)".to_string(),
        );
    }
    let n_of = |id: FeatureId| -> String {
        m.graph
            .feature(id)
            .map(|f| f.name.clone())
            .unwrap_or_else(|| format!("MISSING-{id}"))
    };
    let mut out =
        String::from("# canonical re-emission by physcad edit (values inlined; ids pinned)\n");
    if (m.density_g_cm3 - 1.0).abs() > f64::EPSILON {
        out.push_str(&format!("density = {}\n", m.density_g_cm3));
    }
    for f in &m.graph.features {
        let bang = if f.suppressed { "!" } else { "" };
        let call = match &f.op {
            GeoNode::Box { w, h, d } => format!("box({}, {}, {})", w, h, d),
            GeoNode::Cylinder { r, h, segs } => format!("cylinder({}, {}, {})", r, h, segs),
            GeoNode::Sphere { r, rings, segs } => format!("sphere({}, {}, {})", r, rings, segs),
            GeoNode::Torus {
                r,
                tube,
                major_segs,
                minor_segs,
            } => format!("torus({}, {}, {}, {})", r, tube, major_segs, minor_segs),
            GeoNode::Move { node, x, y, z } => {
                format!("move({}, {}, {}, {})", n_of(*node), x, y, z)
            }
            GeoNode::Mirror { node, plane } => {
                format!("mirror({}, {})", n_of(*node), n_of(*plane))
            }
            GeoNode::RectPattern {
                node,
                nx,
                ny,
                ux,
                uy,
                uz,
                vx,
                vy,
                vz,
            } => format!(
                "rectpattern({}, {}, {}, {}, {}, {}, {}, {}, {})",
                n_of(*node),
                nx,
                ny,
                ux,
                uy,
                uz,
                vx,
                vy,
                vz
            ),
            GeoNode::CircPattern {
                node,
                axis,
                count,
                step_deg,
            } => format!(
                "circpattern({}, {}, {}, {})",
                n_of(*node),
                n_of(*axis),
                count,
                step_deg
            ),
            GeoNode::Component { body, x, y, z } => {
                format!("component({}, {}, {}, {})", n_of(*body), x, y, z)
            }
            GeoNode::RotComponent {
                body,
                axis,
                deg,
                x,
                y,
                z,
            } => format!(
                "rotcomponent({}, {}, {}, {}, {}, {})",
                n_of(*body),
                n_of(*axis),
                deg,
                x,
                y,
                z
            ),
            GeoNode::Assembly { parts } => format!(
                "assembly({})",
                parts
                    .iter()
                    .map(|p| n_of(*p))
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
            GeoNode::Placed {
                body,
                x,
                y,
                z,
                rx,
                ry,
                rz,
            } => format!(
                "placed({}, {}, {}, {}, {}, {}, {})",
                n_of(*body),
                x,
                y,
                z,
                rx,
                ry,
                rz
            ),
            GeoNode::Joint {
                kind,
                a,
                b,
                comp,
                d,
            } => match kind {
                crate::timeline::JointKind::Fixed => {
                    format!("fixed({}, {})", n_of(*a), n_of(*b))
                }
                crate::timeline::JointKind::CoincidentAxis => match comp {
                    Some(c) => format!("coincident_axis({}, {}, {})", n_of(*a), n_of(*b), n_of(*c)),
                    None => format!("coincident_axis({}, {})", n_of(*a), n_of(*b)),
                },
                // M11c: the offset operand round-trips; a zero plane
                // offset keeps the canonical 3-operand spelling (and
                // 2-operand data forms stay 2-operand).
                crate::timeline::JointKind::CoincidentPlane => match comp {
                    None => format!("coincident_plane({}, {})", n_of(*a), n_of(*b)),
                    Some(c) if *d == 0.0 => {
                        format!("coincident_plane({}, {}, {})", n_of(*a), n_of(*b), n_of(*c))
                    }
                    Some(c) => format!(
                        "coincident_plane({}, {}, {}, {})",
                        n_of(*a),
                        n_of(*b),
                        n_of(*c),
                        *d
                    ),
                },
                crate::timeline::JointKind::Distance => format!(
                    "distance({}, {}, {}, {})",
                    n_of(*a),
                    n_of(*b),
                    n_of(comp.expect("distance always has a mover")),
                    *d
                ),
                crate::timeline::JointKind::DistanceAxial => format!(
                    "distance_axial({}, {}, {}, {})",
                    n_of(*a),
                    n_of(*b),
                    n_of(comp.expect("distance_axial always has a mover")),
                    *d
                ),
            },
            GeoNode::Union { a, b } => format!("union({}, {})", n_of(*a), n_of(*b)),
            GeoNode::Cut { a, b } => format!("cut({}, {})", n_of(*a), n_of(*b)),
            GeoNode::Intersect { a, b } => format!("intersect({}, {})", n_of(*a), n_of(*b)),
            GeoNode::CPlane { plane } => match plane {
                PlaneDef::PointNormal { p, n } => format!(
                    "cplane({}, {}, {}, {}, {}, {})",
                    p[0], p[1], p[2], n[0], n[1], n[2]
                ),
                PlaneDef::SketchCline { sketch, cline } => {
                    format!("cplane({sketch}, {cline})")
                }
            },
            GeoNode::CAxis { axis } => match axis {
                AxisDef::TwoPoints { a, b } => format!(
                    "caxis({}, {}, {}, {}, {}, {})",
                    a[0], a[1], a[2], b[0], b[1], b[2]
                ),
                AxisDef::SketchCline { sketch, cline } => {
                    format!("caxis({sketch}, {cline})")
                }
            },
            GeoNode::Extrude { .. } | GeoNode::Revolve { .. } => {
                return Err("model references sketches; canonical re-emission blocked".into());
            }
        };
        out.push_str(&format!("{bang}{}@{} = {call}\n", f.name, f.id.0));
    }
    Ok(out)
}

/// M9: canonical inline re-emission of ONE sketch (values inlined,
/// every entity and constraint statement emitted). Used by the
/// `physcad sketch` op verbs' `--out`. `rect()` sugar re-emits as its
/// underlying polygon + corner points, so the geometry round-trips
/// losslessly even though the emitted form is more primitive.
/// Internal '$'-helpers (ops-generated) become legal identifiers by
/// mapping '$' -> '_' (collision-resolved with 'x' suffixes): the
/// flattened file re-parses to the same graph; names may differ.
pub fn sketch_pcm(sk: &Sketch) -> String {
    // sanitized display names, one per entity index, '$'-free and unique:
    // user-chosen names pass through; internal helpers get '$' -> '_' and
    // an 'xN' suffix only when that would collide with someone else's name
    let mut names: Vec<String> = Vec::with_capacity(sk.entities.len());
    for (k, (n, _)) in sk.entities.iter().enumerate() {
        if !n.contains('$') {
            names.push(n.clone());
            continue;
        }
        let base = n.replace('$', "_");
        let mut j = 0usize;
        let cand = loop {
            j += 1;
            let c = if j == 1 {
                base.clone()
            } else {
                format!("{base}x{j}")
            };
            let clash = sk
                .entities
                .iter()
                .enumerate()
                .any(|(i, (m, _))| i != k && *m == c)
                || names.contains(&c);
            if !clash {
                break c;
            }
        };
        names.push(cand);
    }
    let en = |i: usize| names[i].as_str();
    let mut out = format!("{} = newsketch()\n", sk.name);
    // points before curves: curves reference point entities and the parser
    // requires declare-above; ops append helper points AFTER the curves they
    // feed, so emission order must be re-stabilised, not vec order
    let mut order: Vec<usize> = (0..sk.entities.len())
        .filter(|&k| matches!(sk.entities[k].1, Entity::Point { .. }))
        .chain(
            (0..sk.entities.len()).filter(|&k| !matches!(sk.entities[k].1, Entity::Point { .. })),
        )
        .collect();
    order.dedup();
    for k in order {
        let e = &sk.entities[k].1;
        let call = match e {
            Entity::Point { x, y } => format!("point({}, {}, {})", sk.name, x, y),
            Entity::Line { a, b } => format!("line({}, {}, {})", sk.name, en(*a), en(*b)),
            Entity::Circle { center, radius } => {
                format!("circle({}, {}, {})", sk.name, en(*center), radius)
            }
            Entity::Arc { center, start, end } => format!(
                "arc({}, {}, {}, {})",
                sk.name,
                en(*center),
                en(*start),
                en(*end)
            ),
            Entity::Ellipse {
                center,
                major,
                semi_minor,
            } => format!(
                "ellipse({}, {}, {}, {})",
                sk.name,
                en(*center),
                en(*major),
                semi_minor
            ),
            Entity::Spline { pts } => format!(
                "spline({}, {})",
                sk.name,
                pts.iter().map(|&i| en(i)).collect::<Vec<_>>().join(", ")
            ),
            Entity::Polygon { pts } => format!(
                "polygon({}, {})",
                sk.name,
                pts.iter().map(|&i| en(i)).collect::<Vec<_>>().join(", ")
            ),
            Entity::Construction { a, b } => format!("cline({}, {}, {})", sk.name, en(*a), en(*b)),
        };
        out.push_str(&format!("{} = {call}\n", names[k]));
    }
    for nc in &sk.constraints {
        let k = &nc.kind;
        let call = match k {
            Constraint::Coincident { a, b } => format!("coincident({}, {})", en(*a), en(*b)),
            Constraint::Distance { a, b, value } => {
                format!("distance({}, {}, {})", en(*a), en(*b), value)
            }
            Constraint::Angle { a, b, radians } => {
                format!("angle({}, {}, {})", en(*a), en(*b), radians.to_degrees())
            }
            Constraint::Horizontal { l } => format!("horizontal({})", en(*l)),
            Constraint::Vertical { l } => format!("vertical({})", en(*l)),
            Constraint::Radius { c, value } => format!("radius({}, {})", en(*c), value),
            Constraint::TangentLineCircle { line, circle } => {
                format!("tangent({}, {})", en(*line), en(*circle))
            }
            Constraint::TangentLineArc { line, arc } => {
                format!("tangent({}, {})", en(*line), en(*arc))
            }
            Constraint::TangentCircles { a, b } => format!("tangent({}, {})", en(*a), en(*b)),
            Constraint::Fix { p, x, y } => format!("fix({}, {}, {})", en(*p), x, y),
            Constraint::Parallel { a, b } => format!("parallel({}, {})", en(*a), en(*b)),
            Constraint::Perpendicular { a, b } => {
                format!("perpendicular({}, {})", en(*a), en(*b))
            }
            Constraint::EqualLength { a, b } => format!("equal({}, {})", en(*a), en(*b)),
            Constraint::EqualCircles { a, b } => format!("equal({}, {})", en(*a), en(*b)),
            Constraint::EqualArcs { a, b } => format!("equal({}, {})", en(*a), en(*b)),
            Constraint::EqualCircleArc { circle, arc } => {
                format!("equal({}, {})", en(*circle), en(*arc))
            }
            Constraint::EqualArcCircle { arc, circle } => {
                format!("equal({}, {})", en(*arc), en(*circle))
            }
            Constraint::Concentric { a, b } => format!("concentric({}, {})", en(*a), en(*b)),
            Constraint::OnLine { p, line } => format!("oncurve({}, {})", en(*p), en(*line)),
            Constraint::OnCircle { p, circle } => format!("oncurve({}, {})", en(*p), en(*circle)),
            Constraint::OnArc { p, arc } => format!("oncurve({}, {})", en(*p), en(*arc)),
            Constraint::OnEllipse { p, ellipse } => {
                format!("oncurve({}, {})", en(*p), en(*ellipse))
            }
            Constraint::Symmetric { a, b, axis } => {
                format!("symmetric({}, {}, {})", en(*a), en(*b), en(*axis))
            }
            Constraint::EqualSpacing { a, b, c } => {
                format!("equal_spacing({}, {}, {})", en(*a), en(*b), en(*c))
            }
            Constraint::AlignedH { a, b } => format!("aligned_h({}, {})", en(*a), en(*b)),
            Constraint::AlignedV { a, b } => format!("aligned_v({}, {})", en(*a), en(*b)),
        };
        out.push_str(&format!("{} = {call}\n", nc.name));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::csg;
    use crate::stl;

    const DEMO: &str = "
# bracket demo: parameters drive geometry through expressions
density = 7.85
param plate_w = 60
param plate_h = plate_w / 5          # 12
param bore_r  = plate_h / 2 - 1      # 5
plate = box(plate_w, plate_h, 40)
bore  = cylinder(bore_r, plate_h + 4, 64)
part  = cut(plate, bore)
";

    #[test]
    fn demo_file_parses_to_expected_graph() {
        let m = parse_model(DEMO, "demo.pcm").expect("demo must parse");
        assert_eq!(m.density_g_cm3, 7.85);
        assert_eq!(m.graph.features.len(), 3);
        assert_eq!(m.graph.root(), Some(FeatureId(3)));
        assert_eq!(m.graph.find("bore"), Some(FeatureId(2)));
        let GeoNode::Cut { a, b } = m.graph.features[2].op else {
            panic!("last node must be the cut");
        };
        assert_eq!((a, b), (FeatureId(1), FeatureId(2)));
        let GeoNode::Cylinder { r, h, segs } = m.graph.features[1].op else {
            panic!("bore must be a cylinder");
        };
        assert_eq!(
            (r, h, segs),
            (5.0, 16.0, 64),
            "expressions must chain params"
        );
    }

    /// torus(RING, TUBE, MAJOR, MINOR): a major/minor swap or argument
    /// drift in the wiring must be test-visible. Pinned 2026-11-24 after
    /// a gate red run whose "2^21 tris" figure made a resolution-parameter
    /// bug the prime suspect (it wasn't one — but the guard now exists).
    #[test]
    fn torus_segment_args_wire_in_order() {
        let m = parse_model("ring = torus(1.0, 0.25, 48, 32)", "t.pcm").unwrap();
        let GeoNode::Torus {
            r,
            tube,
            major_segs,
            minor_segs,
        } = m.graph.features[0].op
        else {
            panic!("ring must be a torus");
        };
        assert_eq!((r, tube, major_segs, minor_segs), (1.0, 0.25, 48, 32));
    }

    #[test]
    fn demo_file_builds_and_mass_readout() {
        let m = parse_model(DEMO, "demo.pcm").unwrap();
        let s = csg::evaluate(&m.graph).unwrap();
        let inscribed = 0.5 * 64.0 * 25.0 * (std::f64::consts::TAU / 64.0).sin() * 12.0;
        assert!(
            (s.volume_mm3 - (28800.0 - inscribed)).abs() < 1e-9,
            "plate 60x12x40 = 28800 minus inscribed-64 prism"
        );
        assert_eq!(s.genus, 1);
        let mass = s.mass_g(m.density_g_cm3);
        assert!((mass - (s.volume_mm3 * 7.85 / 1000.0)).abs() < 1e-12);
        eprintln!(
            "demo: V={:.6} mm^3  mass={:.4} g  tris={}",
            s.volume_mm3, mass, s.num_tri
        );
    }

    #[test]
    fn rebuild_is_bit_stable() {
        let m = parse_model(DEMO, "demo.pcm").unwrap();
        let s1 = csg::evaluate(&m.graph).unwrap();
        let s2 = csg::evaluate(&m.graph).unwrap();
        assert_eq!(s1.volume_mm3.to_bits(), s2.volume_mm3.to_bits());
        assert_eq!(s1.mesh, s2.mesh);
        assert_eq!(stl::to_stl_binary(&s1.mesh), stl::to_stl_binary(&s2.mesh));
    }

    #[test]
    fn parse_errors_are_located() {
        let e = parse_model("part = box(1, 2, )", "x.pcm").unwrap_err();
        assert_eq!((e.line, e.file.as_str()), (1, "x.pcm"));
        let e = parse_model("a = box(1,2,3)\nb = union(c, a)", "x.pcm").unwrap_err();
        assert_eq!(e.line, 2);
        assert!(e.msg.contains("undefined node \"c\""), "{e}");
        let e = parse_model("a = box(1,2,3)\na = box(2,2,2)", "x.pcm").unwrap_err();
        assert!(e.msg.contains("defined twice"), "{e}");
        let e = parse_model("a = cylinder(1, 2, 3.5)", "x.pcm").unwrap_err();
        assert!(e.msg.contains("whole number"), "{e}");
        let e = parse_model("a = box(1,2,3)\nb = cut(a, box(1,1,1))", "x.pcm").unwrap_err();
        assert!(e.msg.contains("must be a node name"), "{e}");
        let e = parse_model("a = frobnicate(1)", "x.pcm").unwrap_err();
        assert!(e.msg.contains("unknown geometry call"), "{e}");
        let e = parse_model("# only comments", "x.pcm").unwrap_err();
        assert!(e.msg.contains("no geometry or sketches"), "{e}");
        let e = parse_model("param a = 1 +\nb = box(a,1,1)", "x.pcm").unwrap_err();
        assert!(e.msg.contains("expression ends early"), "{e}");
        let e = parse_model("density = -2\na = box(1,1,1)", "x.pcm").unwrap_err();
        assert!(e.msg.contains("density"), "{e}");
        let e = parse_model("param r = 0\nb = sphere(r, 8, 8)\nc = box(1,1,1)", "x.pcm");
        // radius 0 survives parsing; the *kernel* must reject it.
        let m = e.unwrap();
        assert!(
            csg::evaluate(&m.graph).is_err(),
            "zero-radius sphere must fail at the kernel"
        );
    }

    #[test]
    fn comment_and_whitespace_robustness() {
        let src =
            "  # leading comment\n\n  a = box(1, 2, 3)   # inline\n  b = move ( a , 1 , 0 , 0 ) \n";
        let m = parse_model(src, "ws.pcm").unwrap();
        assert_eq!(m.graph.features.len(), 2);
    }

    const SKETCH_DEMO: &str = include_str!("../../../examples/sketch-bracket.pcm");

    #[test]
    fn sketch_file_parses_and_solves_exact() {
        use crate::sketch::solver::{SolveStatus, solve};
        let m = parse_model(SKETCH_DEMO, "examples/sketch-bracket.pcm").unwrap();
        assert_eq!(m.sketches.len(), 1);
        assert_eq!(m.graph.features.len(), 1, "the plate box stays the root");
        let sk = &m.sketches[0];
        assert_eq!(sk.name, "br");
        assert_eq!(sk.entities.len(), 14);
        assert_eq!(sk.constraints.len(), 13);
        let (solved, rep) = solve(sk);
        eprintln!(
            "sketch-bracket: {rep} | max|res| {:.3e} l2 {:.3e} iters {}",
            rep.max_residual, rep.l2_residual, rep.iterations
        );
        assert_eq!(rep.status, SolveStatus::Solved);
        assert!(rep.max_residual < 1e-9, "residual {}", rep.max_residual);
        assert_eq!(rep.dof, 0);
        assert!(rep.redundant.is_empty());
        // fillet center must land at (w - fil, fil) = (68, 12)
        let ci = sk.entity_index("fillet").unwrap();
        let oc = match solved.entities[ci].1 {
            crate::sketch::Entity::Circle { center, radius } => (center, radius),
            _ => panic!(),
        };
        let (cx, cy) = match solved.entities[oc.0].1 {
            crate::sketch::Entity::Point { x, y } => (x, y),
            _ => panic!(),
        };
        eprintln!("fillet center ({cx:.12}, {cy:.12}) r {:.12}", oc.1);
        assert!((cx - 68.0).abs() < 1e-9 && (cy - 12.0).abs() < 1e-9);
        assert!((oc.1 - 12.0).abs() < 1e-9);
    }

    #[test]
    fn sketch_parse_errors_are_located_and_specific() {
        // constraint before its entity exists
        let e = parse_model("s = newsketch()\nd = distance(p, q, 5)", "x.pcm").unwrap_err();
        assert_eq!(e.line, 2);
        assert!(e.msg.contains("entity \"p\" is not defined"), "{e}");
        // wrong entity kind for the constraint
        let e = parse_model(
            "s = newsketch()\na = point(s,0,0)\nb = point(s,1,0)\nl = line(s,a,b)\nh = horizontal(a)",
            "x.pcm",
        )
        .unwrap_err();
        assert!(e.msg.contains("must be line"), "{e}");
        // tangent with an unsupported pair
        let e = parse_model(
            "s = newsketch()\na = point(s,0,0)\nb = point(s,1,0)\nt = tangent(a,b)",
            "x.pcm",
        )
        .unwrap_err();
        assert!(e.msg.contains("tangent(point, point)"), "{e}");
        // cross-sketch constraint
        let e = parse_model(
            "s1 = newsketch()\ns2 = newsketch()\na = point(s1,0,0)\nb = point(s2,1,0)\nd = distance(a,b,1)",
            "x.pcm",
        )
        .unwrap_err();
        assert!(e.msg.contains("expected \"s1\""), "{e}");
        // name clash with a geometry node
        let e = parse_model(
            "part = box(1,2,3)\ns = newsketch()\npart = point(s,0,0)",
            "x.pcm",
        )
        .unwrap_err();
        assert!(e.msg.contains("defined twice"), "{e}");
        // entity attached to something that is not a sketch
        let e = parse_model("part = box(1,2,3)\np = point(part,0,0)", "x.pcm").unwrap_err();
        assert!(e.msg.contains("not a sketch"), "{e}");
        // sketch-only file is legal now
        let m = parse_model("s = newsketch()\na = point(s, 1, 2)", "only.pcm").unwrap();
        assert_eq!(m.sketches.len(), 1);
        assert!(m.graph.features.is_empty());
        assert!(m.graph.root().is_none());
    }

    /// M6: `NAME@K` pins a stable feature id; unpinned features take the
    /// next monotonic id. Bad pins must be located errors, never panic.
    #[test]
    fn feature_id_pins_parse_and_validate() {
        let m = parse_model(
            "plate@5 = box(1,1,1)\nbore@9 = cylinder(0.5,2,8)\nlate = box(1,1,1)",
            "pin.pcm",
        )
        .unwrap();
        assert_eq!(m.graph.find("plate"), Some(FeatureId(5)));
        assert_eq!(m.graph.find("bore"), Some(FeatureId(9)));
        assert_eq!(m.graph.find("late"), Some(FeatureId(10))); // next after max pin
        assert!(matches!(m.graph.features[2].op, GeoNode::Box { .. }));
        let e = parse_model("a@1 = box(1,1,1)\nb@1 = box(1,1,1)", "p.pcm").unwrap_err();
        assert!(e.msg.contains("already used"), "{e}");
        let e = parse_model("a@0 = box(1,1,1)", "p.pcm").unwrap_err();
        assert!(e.msg.contains("invalid"), "{e}");
        let e = parse_model("a@x = box(1,1,1)", "p.pcm").unwrap_err();
        assert!(e.msg.contains("must be an integer"), "{e}");
        let e = parse_model("s@2 = newsketch()", "p.pcm").unwrap_err();
        assert!(e.msg.contains("only allowed on geometry nodes"), "{e}");
        // pinned operands resolve by name to the pinned id
        let m = parse_model("a@8 = box(1,1,1)\nb@3 = move(a, 1, 0, 0)", "p.pcm").unwrap();
        let GeoNode::Move { node, .. } = m.graph.features[1].op else {
            panic!("b must be a move");
        };
        assert_eq!(node, FeatureId(8));
    }

    /// M10-A: construction geometry grammar — all four constructor
    /// forms parse, validation errors are located and named, trailing
    /// construction never becomes the root, and the canonical
    /// re-emission round-trips through the parser.
    #[test]
    fn construction_grammar_parses_validates_and_reemits() {
        let src = "plate@1 = box(2,2,2)\
                   \nsym = cplane(0, 0, 0, 1, 0, 0)\
                   \nspin = caxis(0, 0, 0, 0, 10, 0)";
        let m = parse_model(src, "c.pcm").unwrap();
        assert_eq!(
            m.graph.root(),
            Some(FeatureId(1)),
            "trailing caxis is not a solid"
        );
        assert!(m.graph.features[1].op.is_construction());
        assert!(m.graph.features[2].op.is_construction());
        let GeoNode::CPlane {
            plane: PlaneDef::PointNormal { p, n },
        } = m.graph.features[1].op
        else {
            panic!("sym must be a point-normal cplane");
        };
        assert_eq!((p, n), ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]));
        let GeoNode::CAxis {
            axis: AxisDef::TwoPoints { a, b },
        } = m.graph.features[2].op
        else {
            panic!("spin must be a two-point caxis");
        };
        assert_eq!((a, b), ([0.0, 0.0, 0.0], [0.0, 10.0, 0.0]));

        // sketch-cline forms: vertical plane and lifted axis
        let sk_src = "s = newsketch()\na = point(s, 0, 0)\nb = point(s, 10, 0)\
                      \ncl = cline(s, a, b)\
                      \nvp = cplane(s, cl)\nax = caxis(s, cl)\
                      \nplate = box(1,1,1)";
        let m = parse_model(sk_src, "cs.pcm").unwrap();
        assert!(matches!(
            m.graph.features[0].op,
            GeoNode::CPlane {
                plane: PlaneDef::SketchCline { .. }
            }
        ));
        assert!(matches!(
            m.graph.features[1].op,
            GeoNode::CAxis {
                axis: AxisDef::SketchCline { .. }
            }
        ));

        // validation: located, named errors
        let e = parse_model("p = cplane(0,0,0, 0,0,0)", "x.pcm").unwrap_err();
        assert!(e.msg.contains("normal must be finite and non-zero"), "{e}");
        let e = parse_model("p = caxis(1,2,3, 1,2,3)", "x.pcm").unwrap_err();
        assert!(e.msg.contains("finite and distinct"), "{e}");
        let e = parse_model("p = cplane(1,2,3)", "x.pcm").unwrap_err();
        assert!(e.msg.contains("6 numbers or (SKETCH, CLINE)"), "{e}");
        let e = parse_model("p = cplane(nope, cl)", "x.pcm").unwrap_err();
        assert!(e.msg.contains("undefined sketch"), "{e}");
        let e = parse_model(
            "s = newsketch()\na = point(s,0,0)\np = caxis(s, a)",
            "x.pcm",
        )
        .unwrap_err();
        assert!(e.msg.contains("must be a line or cline entity"), "{e}");

        // canonical re-emission round trip (ids pinned, construction survives)
        let m = parse_model(
            "plate@1 = box(2,2,2)\nsym = cplane(0,0,0, 1,0,0)\nspin = caxis(0,0,0, 0,10,0)",
            "c.pcm",
        )
        .unwrap();
        let pcm = canonical_pcm(&m).expect("construction-only-carrying geometry file re-emits");
        let m2 = parse_model(&pcm, "c.reemit.pcm").expect("canonical form must re-parse");
        assert_eq!(m2.graph.root(), Some(FeatureId(1)));
        assert_eq!(m2.graph.find("sym"), Some(FeatureId(2)));
        assert_eq!(m2.graph.find("spin"), Some(FeatureId(3)));
        assert_eq!(m2.graph.features, m.graph.features);
    }

    #[test]
    fn pattern_and_mirror_grammar_round_trips_and_rejects_bad_operands() {
        let src = "plate = box(20, 10, 10)\n\
                   b = box(4, 4, 4)\n\
                   g = rectpattern(b, 2, 1, 8, 0, 0, 0, 1, 0)\n\
                   ga = move(g, -4, 0, 3)\n\
                   c1 = cut(plate, ga)\n\
                   sym = cplane(0, 0, 0, 1, 0, 0)\n\
                   m1 = mirror(c1, sym)\n\
                   spin = caxis(0, -5, 0, 0, 5, 0)\n\
                   c2 = circpattern(m1, spin, 3, 120)";
        let m = parse_model(src, "p.pcm").unwrap();
        assert!(matches!(
            m.graph.features[2].op,
            GeoNode::RectPattern { nx: 2, ny: 1, .. }
        ));
        assert!(matches!(m.graph.features[6].op, GeoNode::Mirror { .. }));
        assert!(matches!(
            m.graph.features[8].op,
            GeoNode::CircPattern { count: 3, .. }
        ));
        let s = csg::evaluate_with(&m.graph, &m.sketches).unwrap();
        assert!(s.volume_mm3 > 0.0);

        // canonical re-emit re-parses to the identical feature table
        let pcm = super::canonical_pcm(&m).unwrap();
        let m2 = parse_model(&pcm, "p-reemit.pcm").unwrap();
        assert_eq!(m2.graph.features, m.graph.features);

        // operand-kind errors are parse-time, with named verbs
        let bad_plane = "p2 = box(1,1,1)\nm = mirror(p2, p2)";
        assert!(
            parse_model(bad_plane, "e.pcm")
                .unwrap_err()
                .msg
                .contains("must name a cplane node")
        );
        let bad_axis = "p2 = box(1,1,1)\nc = circpattern(p2, p2, 4, 90)";
        assert!(
            parse_model(bad_axis, "e.pcm")
                .unwrap_err()
                .msg
                .contains("must name a caxis node")
        );
        let mirror_cplane = "p2 = box(1,1,1)\nsym = cplane(0,0,0,1,0,0)\nm = mirror(sym, sym)";
        assert!(
            parse_model(mirror_cplane, "e.pcm")
                .unwrap_err()
                .msg
                .contains("cannot mirror construction geometry")
        );
        let arity = "p2 = box(1,1,1)\ng = rectpattern(p2, 2, 0, 1, 0, 0, 0, 0, 1, 9, 9)";
        assert!(
            parse_model(arity, "e.pcm")
                .unwrap_err()
                .msg
                .contains("rectpattern() takes")
        );
    }

    /// M11: assembly grammar — components placed (translated + rotated),
    /// an assembly root, joint data seams; all round-trip through
    /// canonical re-emission, and bad operand kinds are parse-time errors.
    #[test]
    fn assembly_grammar_parses_evaluates_and_reemits() {
        let src = "plate_body@1 = box(60, 12, 40)\n\
                   lug_body@2 = box(20, 20, 20)\n\
                   pa@3 = component(plate_body, 0, 0, 0)\n\
                   lb1@4 = component(lug_body, 15, 10, 0)\n\
                   lb2@5 = component(lug_body, 15, -16, 0)\n\
                   spin@6 = caxis(0, 0, -50, 0, 0, 50)\n\
                   lb3@7 = rotcomponent(lug_body, spin, 90, 40, 10, 0)\n\
                   asm@8 = assembly(pa, lb1, lb2, lb3)\n\
                   jfix@9 = fixed(lb1, pa)\n\
                   jax@10 = coincident_axis(spin, spin)";
        let m = parse_model(src, "a.pcm").unwrap();
        assert_eq!(
            m.graph.root(),
            Some(FeatureId(8)),
            "trailing joints are not solids"
        );
        let s = csg::evaluate_with(&m.graph, &m.sketches).unwrap();
        // plate 28800 + 3 lugs 24000 - designed overlap 2400 (lb1);
        // lb2 only touches (zero overlap), lb3 is rotated 90 about +z
        // and lands clear: union is overlap-corrected, never summed.
        assert!(
            (s.volume_mm3 - (28800.0 + 24000.0 - 2400.0)).abs() < 1e-9,
            "assembly union is exact, got {}",
            s.volume_mm3
        );
        assert!(
            !s.faces.iter().any(|f| f.key.contains("unmatched")),
            "component faces stay name-owned: {:?}",
            s.faces.iter().map(|f| &f.key).collect::<Vec<_>>()
        );

        // canonical re-emission round trips to the identical feature table
        let pcm = canonical_pcm(&m).unwrap();
        let m2 = parse_model(&pcm, "a.reemit.pcm").unwrap();
        assert_eq!(m2.graph.features, m.graph.features);

        // parse-time operand-kind refusals, each naming the verb
        let e = parse_model(
            "p = box(1,1,1)\nc = component(p, 0, 0, 0)\nasm = assembly(p)",
            "e.pcm",
        )
        .unwrap_err();
        assert!(e.msg.contains("assembly(): part 1"), "{e}");
        assert!(e.msg.contains("must be a component"), "{e}");
        let e = parse_model(
            "c = caxis(0,0,0, 0,0,1)\nr = rotcomponent(c, c, 90, 0,0,0)",
            "e.pcm",
        )
        .unwrap_err();
        assert!(e.msg.contains("rotcomponent(): body"), "{e}");
        let e = parse_model(
            "p = box(1,1,1)\nc = caxis(0,0,0, 0,0,1)\nr = rotcomponent(p, p, 90, 0,0,0)",
            "e.pcm",
        )
        .unwrap_err();
        assert!(e.msg.contains("must name a caxis node"), "{e}");
        let e = parse_model(
            "p = box(1,1,1)\npl = cplane(0,0,0, 1,0,0)\nj = fixed(p, pl)",
            "e.pcm",
        )
        .unwrap_err();
        assert!(e.msg.contains("fixed(): operand 2"), "{e}");
        let e = parse_model(
            "p = box(1,1,1)\nc = caxis(0,0,0, 0,0,1)\nj = coincident_axis(p, c)",
            "e.pcm",
        )
        .unwrap_err();
        assert!(e.msg.contains("coincident_axis(): operand 1"), "{e}");
        let e = parse_model("asm = assembly()", "e.pcm").unwrap_err();
        assert!(e.msg.contains("assembly() needs >= 1"), "{e}");
    }
}
