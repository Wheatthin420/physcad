//! M9 sketch edit ops: trim, extend, offset, fillet-at-sketch.
//!
//! These are *graph-edit* operations: each consumes a solved `Sketch`
//! and returns a new `Sketch` whose entity set was edited (points
//! appended, operands rewired, new entities added). Nothing here needs
//! the B-rep kernel; everything is 2D polyline/carrier math.
//!
//! Semantics contract (pinned by crates/physcad/tests/m9_gates.rs):
//! - trim(sk, name, t0, t1) removes the parameter span [t0, t1] (t in
//!   [0,1]; linear along a line, angular along an arc). The carrier is
//!   preserved, so direction-based constraints (horizontal, parallel,
//!   angle) stay geometrically valid; constraints naming an edited
//!   entity are reported as `touched`, never silently trusted.
//! - extend(sk, name, target, end) grows one endpoint of a line to the
//!   first carrier intersection beyond that end (line/cline against
//!   line/cline/circle/arc). Refuses parallel / no-reach with a message.
//! - offset(sk, chain, dist) builds a NEW parallel chain: line chains
//!   miter at shared joints, a lone circle/arc shifts radius (positive
//!   dist = left of travel for directed lines, outward for circles).
//! - fillet(sk, la, lb, r) is the 2D corner arc: both lines are trimmed
//!   to the tangent points of a radius-r arc inscribed in the corner
//!   they share at a common endpoint, and the arc entity is added.
//!
//! Generated entities carry '$' in their names (`ab$o`, `ab$t1`); '$'
//! is not a legal identifier char in .pcm, so collisions with
//! user-declared names are impossible by construction.

use super::{Constraint, Entity, Sketch, SketchError};

#[derive(Clone, Debug)]
pub struct Edit {
    pub sketch: Sketch,
    /// Existing constraints that name an edited entity: still present in
    /// the sketch, flagged so callers (CLI/GUI) can review them.
    pub touched: Vec<String>,
}

/// Which endpoint of a line an operation addresses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EndAt {
    Start,
    End,
}

fn ent<'a>(sk: &'a Sketch, name: &str) -> Result<(usize, &'a Entity), SketchError> {
    let i = sk
        .entity_index(name)
        .ok_or_else(|| SketchError(format!("sketch {}: no entity {name:?}", sk.name)))?;
    Ok((i, &sk.entities[i].1))
}

fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn lerp(a: [f64; 2], b: [f64; 2], t: f64) -> [f64; 2] {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
}

/// Append a point entity with a collision-free internal name.
fn add_point(sk: &mut Sketch, base: &str, p: [f64; 2]) -> usize {
    let mut k = 0usize;
    let name = loop {
        k += 1;
        let n = format!("{base}$p{k}");
        if sk.entity_index(&n).is_none() {
            break n;
        }
    };
    sk.add_entity(&name, Entity::Point { x: p[0], y: p[1] })
        .expect("fresh '$'-suffixed name cannot collide or forward-reference")
}

/// Collision-free internal curve name.
fn fresh_name(sk: &Sketch, base: &str, tag: &str) -> String {
    let mut k = 0usize;
    loop {
        k += 1;
        let n = if k == 1 {
            format!("{base}${tag}")
        } else {
            format!("{base}${tag}{k}")
        };
        if sk.entity_index(&n).is_none() {
            return n;
        }
    }
}

/// Constraints naming entity `i` (by name, for the touched report).
#[allow(clippy::single_match_else)] // operand-set scan reads best as one match
fn constraints_on(sk: &Sketch, i: usize) -> Vec<String> {
    let mut out = Vec::new();
    for nc in &sk.constraints {
        let hit = match nc.kind {
            Constraint::Coincident { a, b }
            | Constraint::Distance { a, b, .. }
            | Constraint::Angle { a, b, .. }
            | Constraint::Parallel { a, b }
            | Constraint::Perpendicular { a, b }
            | Constraint::EqualLength { a, b }
            | Constraint::EqualCircles { a, b }
            | Constraint::EqualArcs { a, b }
            | Constraint::Concentric { a, b } => a == i || b == i,
            Constraint::Horizontal { l } | Constraint::Vertical { l } => l == i,
            Constraint::Radius { c, .. } => c == i,
            Constraint::TangentLineCircle { line, circle } => line == i || circle == i,
            Constraint::TangentLineArc { line, arc } => line == i || arc == i,
            Constraint::TangentCircles { a, b } => a == i || b == i,
            Constraint::Fix { p, .. } => p == i,
            Constraint::EqualCircleArc { circle, arc } => circle == i || arc == i,
            Constraint::EqualArcCircle { arc, circle } => arc == i || circle == i,
            Constraint::OnLine { p, line } => p == i || line == i,
            Constraint::OnCircle { p, circle } => p == i || circle == i,
            Constraint::OnArc { p, arc } => p == i || arc == i,
            Constraint::OnEllipse { p, ellipse } => p == i || ellipse == i,
            Constraint::Symmetric { a, b, axis } => a == i || b == i || axis == i,
            Constraint::EqualSpacing { a, b, c } => a == i || b == i || c == i,
            Constraint::AlignedH { a, b } | Constraint::AlignedV { a, b } => a == i || b == i,
        };
        if hit {
            out.push(nc.name.clone());
        }
    }
    out
}

/// Intersection of the infinite lines (a1->a2) and (b1->b2); None when
/// parallel (normalized-cross magnitude below 1e-12).
fn line_line_hit(a1: [f64; 2], a2: [f64; 2], b1: [f64; 2], b2: [f64; 2]) -> Option<[f64; 2]> {
    let d1 = [a2[0] - a1[0], a2[1] - a1[1]];
    let d2 = [b2[0] - b1[0], b2[1] - b1[1]];
    let cross = d1[0] * d2[1] - d1[1] * d2[0];
    let norm = (d1[0] * d1[0] + d1[1] * d1[1]).sqrt() * (d2[0] * d2[0] + d2[1] * d2[1]).sqrt();
    if norm < 1e-18 || cross.abs() < 1e-12 * norm {
        return None;
    }
    let t = ((b1[0] - a1[0]) * d2[1] - (b1[1] - a1[1]) * d2[0]) / cross;
    Some(lerp(a1, a2, t))
}

/// Real intersections of the infinite line through (pa,pb) with the
/// circle (c, r): 0, 1 or 2 points.
fn ray_circle(pa: [f64; 2], pb: [f64; 2], c: [f64; 2], r: f64) -> Vec<[f64; 2]> {
    let d = [pb[0] - pa[0], pb[1] - pa[1]];
    let f = [pa[0] - c[0], pa[1] - c[1]];
    let a = d[0] * d[0] + d[1] * d[1];
    if a < 1e-18 {
        return Vec::new();
    }
    let b = 2.0 * (f[0] * d[0] + f[1] * d[1]);
    let cc = f[0] * f[0] + f[1] * f[1] - r * r;
    let disc = b * b - 4.0 * a * cc;
    if disc < 0.0 {
        return Vec::new();
    }
    let sq = disc.sqrt();
    let t1 = (-b - sq) / (2.0 * a);
    let t2 = (-b + sq) / (2.0 * a);
    if disc == 0.0 {
        vec![lerp(pa, pb, t1)]
    } else {
        vec![lerp(pa, pb, t1), lerp(pa, pb, t2)]
    }
}

// ------------------------------------------------------------------ trim

pub fn trim(sk: &Sketch, name: &str, t0: f64, t1: f64) -> Result<Edit, SketchError> {
    if !(0.0..=1.0).contains(&t0) || !(0.0..=1.0).contains(&t1) || t0 >= t1 {
        return Err(SketchError(format!(
            "sketch {}: trim needs 0 <= t0 < t1 <= 1, got {t0}, {t1}",
            sk.name
        )));
    }
    if t0 <= 1e-9 && t1 >= 1.0 - 1e-9 {
        return Err(SketchError(format!(
            "sketch {}: trim({name}, {t0}, {t1}) deletes the whole entity - edit the file instead",
            sk.name
        )));
    }
    let (i, _) = ent(sk, name)?;
    let mut out = sk.clone();
    match out.entities[i].1 {
        Entity::Line { a, b } | Entity::Construction { a, b } => {
            let (pa, pb) = (sk.point(a), sk.point(b));
            let is_line = matches!(out.entities[i].1, Entity::Line { .. });
            let keep_start = t0 > 1e-9;
            let keep_end = t1 < 1.0 - 1e-9;
            if keep_start && keep_end {
                // split: original keeps [0, t0]; a new entity takes [t1, 1]
                let p0 = add_point(&mut out, name, lerp(pa, pb, t0));
                match &mut out.entities[i].1 {
                    Entity::Line { b: ob, .. } | Entity::Construction { b: ob, .. } => *ob = p0,
                    _ => unreachable!(),
                }
                let p1 = add_point(&mut out, name, lerp(pa, pb, t1));
                let na = fresh_name(&out, name, "t");
                let add = if is_line {
                    out.add_entity(&na, Entity::Line { a: p1, b })
                } else {
                    out.add_entity(&na, Entity::Construction { a: p1, b })
                };
                add.map_err(|e| SketchError(e.0))?;
            } else if keep_start {
                let p = add_point(&mut out, name, lerp(pa, pb, t0));
                match &mut out.entities[i].1 {
                    Entity::Line { b: ob, .. } | Entity::Construction { b: ob, .. } => *ob = p,
                    _ => unreachable!(),
                }
            } else {
                let p = add_point(&mut out, name, lerp(pa, pb, t1));
                match &mut out.entities[i].1 {
                    Entity::Line { a: oa, .. } | Entity::Construction { a: oa, .. } => *oa = p,
                    _ => unreachable!(),
                }
            }
        }
        Entity::Arc { center, start, end } => {
            let c = sk.point(center);
            let (s, e) = (sk.point(start), sk.point(end));
            let r = dist(s, c);
            let a0 = (s[1] - c[1]).atan2(s[0] - c[0]);
            let mut sweep = (e[1] - c[1]).atan2(e[0] - c[0]) - a0;
            while sweep <= 0.0 {
                sweep += std::f64::consts::TAU;
            }
            let at = |t: f64| {
                let a = a0 + sweep * t;
                [c[0] + r * a.cos(), c[1] + r * a.sin()]
            };
            let keep_start = t0 > 1e-9;
            let keep_end = t1 < 1.0 - 1e-9;
            if keep_start && keep_end {
                return Err(SketchError(format!(
                    "sketch {}: interior trim of an arc (splitting mid-sweep) is not supported (v1)",
                    sk.name
                )));
            } else if keep_start {
                let p = add_point(&mut out, name, at(t0));
                match &mut out.entities[i].1 {
                    Entity::Arc { end: oe, .. } => *oe = p,
                    _ => unreachable!(),
                }
            } else {
                let p = add_point(&mut out, name, at(t1));
                match &mut out.entities[i].1 {
                    Entity::Arc { start: os, .. } => *os = p,
                    _ => unreachable!(),
                }
            }
        }
        _ => {
            return Err(SketchError(format!(
                "sketch {}: trim({name}) on {} supports line/cline/arc (v1)",
                sk.name,
                super::entity_kind(&out.entities[i].1)
            )));
        }
    }
    // degenerate-result guard: never emit zero-length survivors
    match out.entities[i].1 {
        Entity::Line { a, b } | Entity::Construction { a, b } => {
            if dist(out.point(a), out.point(b)) < 1e-9 {
                return Err(SketchError(format!(
                    "sketch {}: trim({name}) would leave a zero-length line",
                    sk.name
                )));
            }
        }
        Entity::Arc { start, end, .. } if dist(out.point(start), out.point(end)) < 1e-9 => {
            return Err(SketchError(format!(
                "sketch {}: trim({name}) would close the arc fully",
                sk.name
            )));
        }
        Entity::Arc { .. } => {}
        _ => {}
    }
    Ok(Edit {
        sketch: out,
        touched: constraints_on(sk, i),
    })
}

// ---------------------------------------------------------------- extend

pub fn extend(sk: &Sketch, name: &str, target: &str, at: EndAt) -> Result<Edit, SketchError> {
    let (i, e) = ent(sk, name)?;
    let (a, b) = match e {
        Entity::Line { a, b } | Entity::Construction { a, b } => (*a, *b),
        other => {
            return Err(SketchError(format!(
                "sketch {}: extend({name}) needs a line/cline, got {}",
                sk.name,
                super::entity_kind(other)
            )));
        }
    };
    let (pa, pb) = (sk.point(a), sk.point(b));
    let (_, te) = ent(sk, target)?;
    let hits: Vec<[f64; 2]> = match *te {
        Entity::Line { a: ta, b: tb } | Entity::Construction { a: ta, b: tb } => {
            let (q1, q2) = (sk.point(ta), sk.point(tb));
            match line_line_hit(pa, pb, q1, q2) {
                Some(p) => vec![p],
                None => {
                    return Err(SketchError(format!(
                        "sketch {}: extend({name}, {target}): carriers are parallel",
                        sk.name
                    )));
                }
            }
        }
        Entity::Circle { center, radius } => ray_circle(pa, pb, sk.point(center), radius),
        Entity::Arc { center, start, .. } => {
            let r = dist(sk.point(start), sk.point(center));
            ray_circle(pa, pb, sk.point(center), r)
        }
        _ => {
            return Err(SketchError(format!(
                "sketch {}: extend to {target} is {}, not line/cline/circle/arc",
                sk.name,
                super::entity_kind(te)
            )));
        }
    };
    // parameter of each hit on the edited line's a->b carrier
    let d = [pb[0] - pa[0], pb[1] - pa[1]];
    let dd = d[0] * d[0] + d[1] * d[1];
    if dd < 1e-18 {
        return Err(SketchError(format!(
            "sketch {}: extend({name}): zero-length line",
            sk.name
        )));
    }
    let tparam = |p: [f64; 2]| ((p[0] - pa[0]) * d[0] + (p[1] - pa[1]) * d[1]) / dd;
    let pick: Option<(f64, [f64; 2])> = match at {
        EndAt::End => hits
            .iter()
            .map(|&p| (tparam(p), p))
            .filter(|(t, _)| *t > 1.0 + 1e-9)
            .min_by(|x, y| x.0.total_cmp(&y.0)),
        EndAt::Start => hits
            .iter()
            .map(|&p| (tparam(p), p))
            .filter(|(t, _)| *t < -1e-9)
            .max_by(|x, y| x.0.total_cmp(&y.0)),
    };
    let (t, hit) = pick.ok_or_else(|| {
        SketchError(format!(
            "sketch {}: extend({name}, {target}): no carrier intersection beyond the {at:?} end (candidate t = {:?})",
            sk.name,
            hits.iter().map(|p| tparam(*p)).collect::<Vec<_>>(),
        ))
    })?;
    let mut out = sk.clone();
    let p = add_point(&mut out, name, hit);
    match (&mut out.entities[i].1, at) {
        (Entity::Line { a: oa, .. } | Entity::Construction { a: oa, .. }, EndAt::Start) => *oa = p,
        (Entity::Line { b: ob, .. } | Entity::Construction { b: ob, .. }, EndAt::End) => *ob = p,
        _ => unreachable!(),
    }
    let _ = t;
    Ok(Edit {
        sketch: out,
        touched: constraints_on(sk, i),
    })
}

// ---------------------------------------------------------------- offset

/// Offset a chain of entities by `dist`, appending NEW entities (the
/// originals stay). One name: circle/arc -> radius shift (positive dist
/// = outward). Many names (lines/clines): parallel copy with miters at
/// shared joints; the chain may be closed.
pub fn offset(sk: &Sketch, chain: &[&str], d: f64) -> Result<Edit, SketchError> {
    if chain.is_empty() {
        return Err(SketchError("offset needs a non-empty chain".into()));
    }
    if d == 0.0 || !d.is_finite() {
        return Err(SketchError(format!(
            "sketch {}: offset distance must be finite and non-zero, got {d}",
            sk.name
        )));
    }
    let mut out = sk.clone();
    let mut touched = Vec::new();
    let mut ids: Vec<usize> = Vec::new();
    for n in chain {
        let (i, e) = ent(sk, n)?;
        ids.push(i);
        touched.extend(constraints_on(sk, i));
        let _ = e;
    }

    if chain.len() == 1 {
        let i = ids[0];
        // clone the operand data first: the arms append to `out`, which the
        // match scrutinee would otherwise keep borrowed (2024 edition)
        let single = out.entities[i].1.clone();
        match single {
            Entity::Circle { center, radius } => {
                let r = radius + d;
                if r <= 1e-9 {
                    return Err(SketchError(format!(
                        "sketch {}: circle offset collapses radius to {r}",
                        sk.name
                    )));
                }
                let nn = fresh_name(&out, chain[0], "o");
                out.add_entity(&nn, Entity::Circle { center, radius: r })
                    .map_err(|e| SketchError(e.0))?;
            }
            Entity::Arc { center, start, end } => {
                let c = sk.point(center);
                let (ps, pe) = (sk.point(start), sk.point(end));
                let (rs, re) = (dist(ps, c), dist(pe, c));
                if (rs - re).abs() > 1e-6 {
                    return Err(SketchError(format!(
                        "sketch {}: arc {name} is not constant-radius (|start-c| {rs} vs |end-c| {re})",
                        sk.name,
                        name = chain[0]
                    )));
                }
                let rn = rs + d;
                if rn <= 1e-9 {
                    return Err(SketchError(format!(
                        "sketch {}: arc offset collapses radius to {rn}",
                        sk.name
                    )));
                }
                let ns = add_point(
                    &mut out,
                    chain[0],
                    [
                        c[0] + (ps[0] - c[0]) / rs * rn,
                        c[1] + (ps[1] - c[1]) / rs * rn,
                    ],
                );
                let ne = add_point(
                    &mut out,
                    chain[0],
                    [
                        c[0] + (pe[0] - c[0]) / re * rn,
                        c[1] + (pe[1] - c[1]) / re * rn,
                    ],
                );
                let nn = fresh_name(&out, chain[0], "o");
                out.add_entity(
                    &nn,
                    Entity::Arc {
                        center,
                        start: ns,
                        end: ne,
                    },
                )
                .map_err(|e| SketchError(e.0))?;
            }
            _ => {
                return Err(SketchError(format!(
                    "sketch {}: single-entity offset supports circle/arc, found {} (chain the lines for miters)",
                    sk.name,
                    super::entity_kind(&out.entities[i].1)
                )));
            }
        }
        return Ok(Edit {
            sketch: out,
            touched,
        });
    }

    // line chain: require all lines/clines
    let mut lines: Vec<([f64; 2], [f64; 2])> = Vec::new();
    for (&i, n) in ids.iter().zip(chain) {
        match out.entities[i].1 {
            Entity::Line { a, b } | Entity::Construction { a, b } => {
                lines.push((out.point(a), out.point(b)));
            }
            _ => {
                return Err(SketchError(format!(
                    "sketch {}: offset chain {n:?} must be a line/cline",
                    sk.name
                )));
            }
        }
    }
    // shifted carriers: left normal (rot90ccw of travel) * dist
    let shifted: Vec<([f64; 2], [f64; 2])> = lines
        .iter()
        .map(|(a, b)| {
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let l = (dx * dx + dy * dy).sqrt().max(1e-12);
            let (nx, ny) = (-dy / l * d, dx / l * d);
            ([a[0] + nx, a[1] + ny], [b[0] + nx, b[1] + ny])
        })
        .collect();
    // joint = consecutive chain members whose touching endpoints share a
    // point entity or match coordinates; read from `sk` so the scan does
    // not keep `out` borrowed while the emit loop mutates it
    let shared = |x: usize, y: usize| -> bool {
        let ex = match sk.entities[ids[x]].1 {
            Entity::Line { b, .. } | Entity::Construction { b, .. } => b,
            _ => unreachable!(),
        };
        let ey = match sk.entities[ids[y]].1 {
            Entity::Line { a, .. } | Entity::Construction { a, .. } => a,
            _ => unreachable!(),
        };
        ex == ey || dist(sk.point(ex), sk.point(ey)) < 1e-9
    };
    let n = lines.len();
    let closed = n > 2 && shared(n - 1, 0);
    let miter = |k: usize, j: usize| -> Result<[f64; 2], SketchError> {
        let (pa, pb) = shifted[k];
        let (qa, qb) = shifted[j];
        line_line_hit(pa, pb, qa, qb).ok_or_else(|| {
            SketchError(format!(
                "sketch {}: offset chain lines {k} and {j} are parallel - miter undefined",
                sk.name
            ))
        })
    };
    // one merged point per mitre coordinate (shared corners)
    let mut pt_cache: Vec<([f64; 2], usize)> = Vec::new();
    for k in 0..n {
        let (pa, pb) = shifted[k];
        let start = if k == 0 {
            if closed { miter(k, n - 1)? } else { pa }
        } else if shared(k - 1, k) {
            miter(k, k - 1)?
        } else {
            pa
        };
        let end = if k + 1 == n {
            if closed { miter(k, 0)? } else { pb }
        } else if shared(k, k + 1) {
            miter(k, k + 1)?
        } else {
            pb
        };
        let mut pofs = |p: [f64; 2]| -> usize {
            if let Some((_, id)) = pt_cache.iter().find(|(q, _)| dist(*q, p) < 1e-12) {
                return *id;
            }
            let id = add_point(&mut out, chain[k], p);
            pt_cache.push((p, id));
            id
        };
        let sa = pofs(start);
        let ea = pofs(end);
        drop(pofs);
        let nn = fresh_name(&out, chain[k], "o");
        let is_cline = matches!(out.entities[ids[k]].1, Entity::Construction { .. });
        let add = if is_cline {
            out.add_entity(&nn, Entity::Construction { a: sa, b: ea })
        } else {
            out.add_entity(&nn, Entity::Line { a: sa, b: ea })
        };
        add.map_err(|e| SketchError(e.0))?;
    }
    Ok(Edit {
        sketch: out,
        touched,
    })
}

// ------------------------------------------------------------- filleting

pub fn fillet(sk: &Sketch, la: &str, lb: &str, r: f64) -> Result<Edit, SketchError> {
    if r <= 0.0 || !r.is_finite() {
        return Err(SketchError(format!(
            "sketch {}: fillet radius must be positive and finite, got {r}",
            sk.name
        )));
    }
    let (ia, ea) = ent(sk, la)?;
    let (ib, eb) = ent(sk, lb)?;
    let (a1, a2) = match ea {
        Entity::Line { a, b } => (*a, *b),
        other => {
            return Err(SketchError(format!(
                "sketch {}: fillet needs line entities, {la} is {}",
                sk.name,
                super::entity_kind(other)
            )));
        }
    };
    let (b1, b2) = match eb {
        Entity::Line { a, b } => (*a, *b),
        other => {
            return Err(SketchError(format!(
                "sketch {}: fillet needs line entities, {lb} is {}",
                sk.name,
                super::entity_kind(other)
            )));
        }
    };
    // shared corner (coord match; solved sketches are ~1e-14 exact)
    let corner = [(a1, b1), (a1, b2), (a2, b1), (a2, b2)]
        .into_iter()
        .find(|(x, y)| dist(sk.point(*x), sk.point(*y)) < 1e-6)
        .ok_or_else(|| {
            SketchError(format!(
                "sketch {}: fillet({la}, {lb}): lines share no endpoint (v1 corner fillets only)",
                sk.name
            ))
        })?;
    let (a_end, b_end) = corner;
    let p = sk.point(a_end);
    let far_a = if a_end == a1 {
        sk.point(a2)
    } else {
        sk.point(a1)
    };
    let far_b = if b_end == b1 {
        sk.point(b2)
    } else {
        sk.point(b1)
    };
    let (l1, l2) = (dist(p, far_a), dist(p, far_b));
    if l1 < 1e-12 || l2 < 1e-12 {
        return Err(SketchError(format!(
            "sketch {}: fillet({la}, {lb}): degenerate zero-length leg",
            sk.name
        )));
    }
    let d1 = [(far_a[0] - p[0]) / l1, (far_a[1] - p[1]) / l1];
    let d2 = [(far_b[0] - p[0]) / l2, (far_b[1] - p[1]) / l2];
    let cross = d1[0] * d2[1] - d1[1] * d2[0];
    let dot = d1[0] * d2[0] + d1[1] * d2[1];
    // interior angle between the two rays is always in (0, pi); the sign
    // of `cross` only picks the arc's start/end ordering below
    let theta = cross.atan2(dot).abs();
    if theta < 1e-6 || theta > std::f64::consts::PI - 1e-6 {
        return Err(SketchError(format!(
            "sketch {}: fillet({la}, {lb}): corner angle {:.3} deg is degenerate",
            sk.name,
            theta.to_degrees()
        )));
    }
    let lt = r / (theta / 2.0).tan();
    if lt > l1 - 1e-9 || lt > l2 - 1e-9 {
        return Err(SketchError(format!(
            "sketch {}: fillet radius {r} needs tangent length {lt:.4} but the shorter leg is {:.4}",
            sk.name,
            l1.min(l2)
        )));
    }
    let (bx, by) = (d1[0] + d2[0], d1[1] + d2[1]);
    let bl = (bx * bx + by * by).sqrt();
    let dc = r / (theta / 2.0).sin();
    let center = [p[0] + bx / bl * dc, p[1] + by / bl * dc];
    let t1 = [p[0] + d1[0] * lt, p[1] + d1[1] * lt];
    let t2 = [p[0] + d2[0] * lt, p[1] + d2[1] * lt];
    let mut out = sk.clone();
    let pc = add_point(&mut out, la, center);
    let pt1 = add_point(&mut out, la, t1);
    let pt2 = add_point(&mut out, lb, t2);
    // rewire the corner-side endpoint of each line to its tangent point
    match &mut out.entities[ia].1 {
        Entity::Line { a, b } => {
            if *a == a_end {
                *a = pt1;
            } else {
                *b = pt1;
            }
        }
        _ => unreachable!(),
    }
    match &mut out.entities[ib].1 {
        Entity::Line { a, b } => {
            if *a == b_end {
                *a = pt2;
            } else {
                *b = pt2;
            }
        }
        _ => unreachable!(),
    }
    // arc order: CCW from start to end must take the short way through
    // the wedge interior (side rule verified by the gate arcs)
    let (ns, ne) = if cross > 0.0 { (pt2, pt1) } else { (pt1, pt2) };
    let nn = fresh_name(&out, la, "fillet");
    out.add_entity(
        &nn,
        Entity::Arc {
            center: pc,
            start: ns,
            end: ne,
        },
    )
    .map_err(|e| SketchError(e.0))?;
    let mut touched = constraints_on(sk, ia);
    touched.extend(constraints_on(sk, ib));
    Ok(Edit {
        sketch: out,
        touched,
    })
}
