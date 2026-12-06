//! M11: assembly reports — deterministic BOM and pairwise interference.
//!
//! Both reports run on ONE DAG evaluation (`csg::evaluate_dag_with`):
//! component volumes come from the exact kernel manifolds the root
//! result was built from (no second tessellation, same bits), and every
//! ordering is by `FeatureId` — never by user name, never by file
//! position beyond identity. Same text + same binary => byte-identical
//! output (the determinism law; gated in tests/m11_gates.rs).
//!
//! Component keys are `A{feature id}` (docs/NAMING.md M11); BOM rows
//! key on the shared BODY definition (`B{feature id}`) so linked
//! copies — several components placing one body — count as a quantity.
//! Interference is the pairwise kernel AND (intersection): designed
//! overlaps report their exact overlap volume, and solids touching at
//! a face report exactly 0.0 (pinned law, gated).

use std::collections::BTreeMap;

use glam::DVec3;
use manifold3d::Manifold;

use crate::csg::{self, KernelError};
use crate::model::Model;
use crate::naming::{FaceRecord, FaceTable, MATCH_EPS, Surface};
use crate::timeline::{FeatureId, GeoNode};

/// One BOM line: a body definition and every component placing it.
#[derive(Clone, Debug)]
pub struct BomRow {
    /// `B{feature id}` of the body definition (deterministic row key).
    pub body_key: String,
    pub body_id: FeatureId,
    pub body_name: String,
    /// linked copies: components sharing this exact body definition.
    pub qty: usize,
    /// exact kernel volume of the body definition (placement is rigid:
    /// every copy carries the same volume).
    pub unit_volume_mm3: f64,
    /// qty * unit (exact f64 product).
    pub total_volume_mm3: f64,
    /// the placed components: (component id, component name), id order.
    pub components: Vec<(FeatureId, String)>,
}

/// M12d: one face-pair attribution of a pair's interaction region,
/// keyed per the NAMING law (`F{declaring feature}:{tag}` — never a
/// mesh index that could drift). Two kinds share this shape:
///
/// * nonzero overlap: the pair of declaring PLANE faces that bracket
///   the overlap region along a common normal (`gap_mm` = the slab
///   thickness between the two supporting planes, exact f64 diff);
/// * exact face touch (`gap_mm` bits `0x0`): the pair of declaring
///   plane faces that are coplanar (within `MATCH_EPS`, the NAMING
///   classification tolerance) and whose in-plane regions genuinely
///   overlap — the pinned zero law still reports the AND at exactly
///   +0.0; naming a touch pair never touches a volume bit.
#[derive(Clone, Debug, PartialEq)]
pub struct FacePair {
    /// the A-component side face key (A = the canonically-lower id).
    pub a_key: String,
    /// the B-component side face key.
    pub b_key: String,
    /// separation of the supporting planes along the shared normal;
    /// exactly 0.0 for touch pairs (never `-0.0`).
    pub gap_mm: f64,
}

/// One interference line: the pairwise kernel AND of two components.
#[derive(Clone, Debug)]
pub struct Clash {
    /// component ids, canonically ordered (a < b) so re-ordering the
    /// assembly's parts list cannot reorder the report.
    pub a: FeatureId,
    pub b: FeatureId,
    pub a_name: String,
    pub b_name: String,
    /// exact AND volume; 0.0 also for face contact (pinned law).
    pub overlap_mm3: f64,
    /// M12d: face-pair attribution (see [`FacePair`]), sorted by
    /// (a_key, b_key, gap bits). Empty for gaps (no interaction) and
    /// for overlaps no declaring PLANE faces bound.
    pub face_pairs: Vec<FacePair>,
}

// ------------------------------------------------- M12d attribution

/// Plane records of a table as (normal, canonical offset) — the
/// geometry the bracket/coplanar tests run on. Non-plane families
/// (walls, caps on cylinders...) participate in naming but not in
/// pair attribution this rung (honest: no curved-face pairing yet).
fn plane_records(table: &FaceTable) -> Vec<(FaceRecord, DVec3, f64)> {
    table
        .iter()
        .filter_map(|r| match r.surface {
            Surface::Plane { n, off } => Some((r.clone(), DVec3::from_array(n), off)),
            _ => None,
        })
        .collect()
}

/// The NAMING surface test, same law as naming's private tri_matches:
/// every vertex of the triangle within MATCH_EPS of the surface.
fn tri_on(tri: &[DVec3; 3], s: &Surface) -> bool {
    tri.iter().all(|p| s.distance(*p) <= MATCH_EPS)
}

/// Triangles of a mesh lying on one record's surface (the facet of
/// that face on this mesh — the region the pair names).
fn facet_tris(verts: &[DVec3], tris: &[[u32; 3]], r: &FaceRecord) -> Vec<usize> {
    tris.iter()
        .enumerate()
        .filter(|(_, t)| {
            tri_on(
                &[
                    verts[t[0] as usize],
                    verts[t[1] as usize],
                    verts[t[2] as usize],
                ],
                &r.surface,
            )
        })
        .map(|(i, _)| i)
        .collect()
}

/// Weld-connected component id per triangle (weld by vertex-position
/// bits — the same weld law naming::name_faces uses for `#k`
/// splitting). Deterministic; pure f64 bit keys.
fn region_components(verts: &[DVec3], tris: &[[u32; 3]]) -> Vec<usize> {
    let mut parent: Vec<usize> = (0..tris.len()).collect();
    fn find(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut weld: BTreeMap<[u64; 3], usize> = BTreeMap::new();
    for (ti, t) in tris.iter().enumerate() {
        for &v in t {
            let key = verts[v as usize].to_array().map(f64::to_bits);
            if let Some(&other) = weld.get(&key) {
                let (ra, rb) = (find(&mut parent, ti), find(&mut parent, other));
                if ra != rb {
                    parent[ra] = rb;
                }
            } else {
                weld.insert(key, ti);
            }
        }
    }
    (0..tris.len()).map(|ti| find(&mut parent, ti)).collect()
}

/// Parallel-plane normal agreement: 1 minus |dot| must beat the
/// ~2e-16 quaternion residue the rotated records carry (NAMING M10
/// note); 1e-9 dwarfs it and still refuses any real tilt.
fn parallel(na: &DVec3, nb: &DVec3) -> Option<f64> {
    let s = na.dot(*nb);
    if s.abs() < 1.0 - 1e-9 {
        None
    } else {
        Some(s.signum())
    }
}

/// Face-pair attribution of a NONZERO overlap region: for every weld
/// component of the AND boundary, the pairs of declaring plane faces —
/// one from each side — that bracket the whole component between their
/// planes (every triangle of the component between the two supporting
/// planes, facets nonempty on both). `gap_mm` is the exact slab
/// thickness. Pairs deduplicate and sort by (a_key, b_key, gap bits).
fn overlap_face_pairs(and_m: &Manifold, ta: &FaceTable, tb: &FaceTable) -> Vec<FacePair> {
    let (verts, tris) = csg::kernel_mesh_f64(and_m);
    if tris.is_empty() {
        return Vec::new();
    }
    let comp_of = region_components(&verts, &tris);
    // facets: (record key, normal, plane height, components it sits on)
    let facets = |table: &FaceTable| -> Vec<(FaceRecord, DVec3, f64, Vec<usize>)> {
        plane_records(table)
            .into_iter()
            .map(|(r, n, o)| {
                let mut comps: Vec<usize> = facet_tris(&verts, &tris, &r)
                    .iter()
                    .map(|ti| comp_of[*ti])
                    .collect();
                comps.sort_unstable();
                comps.dedup();
                (r, n, o, comps)
            })
            .filter(|f| !f.3.is_empty())
            .collect()
    };
    let mut out: Vec<FacePair> = Vec::new();
    for (ra, na, ha, ca) in facets(ta) {
        for (rb, nb, hb0, cb) in facets(tb) {
            if parallel(&na, &nb).is_none() {
                continue;
            }
            // B's plane height measured in A's normal coordinate
            let hb = plane_height_in(hb0, &na, &nb);
            let (lo, hi) = if ha <= hb { (ha, hb) } else { (hb, ha) };
            if hi - lo <= MATCH_EPS {
                continue; // coincident planes bracket no slab (touch law handles those)
            }
            // the pair must share at least one boundary component
            let shared = ca.iter().any(|c| cb.contains(c));
            if !shared {
                continue;
            }
            // every triangle of every SHARED component must sit inside
            // the slab: the pair brackets the overlap region, not just
            // touches its boundary at one facet
            let inside = tris.iter().enumerate().all(|(ti, t)| {
                if !ca.contains(&comp_of[ti]) || !cb.contains(&comp_of[ti]) {
                    return true;
                }
                [t[0], t[1], t[2]].iter().all(|&v| {
                    let h = na.dot(verts[v as usize]);
                    h >= lo - MATCH_EPS && h <= hi + MATCH_EPS
                })
            });
            if !inside {
                continue;
            }
            out.push(FacePair {
                a_key: ra.key(),
                b_key: rb.key(),
                gap_mm: hi - lo,
            });
        }
    }
    dedup_sorted(out)
}

/// plane_b: dot(nb, p) = hb0 expressed as dot(na, p) (na, nb parallel).
fn plane_height_in(hb0: f64, na: &DVec3, nb: &DVec3) -> f64 {
    if na.dot(*nb) >= 0.0 { hb0 } else { -hb0 }
}

/// Sort by (a_key, b_key, gap bits) and drop exact duplicate pairs
/// (the same keys+gap reached through several shared components).
fn dedup_sorted(mut out: Vec<FacePair>) -> Vec<FacePair> {
    out.sort_by(|x, y| {
        (&x.a_key, &x.b_key, x.gap_mm.to_bits()).cmp(&(&y.a_key, &y.b_key, y.gap_mm.to_bits()))
    });
    out.dedup_by(|x, y| {
        x.a_key == y.a_key && x.b_key == y.b_key && x.gap_mm.to_bits() == y.gap_mm.to_bits()
    });
    out
}

/// Area floor for the in-plane touch test: real contact regions are
/// mm²-scale (corpus minimum 400 mm²), while shared-edge/vertex
/// contact clips to a degenerate polygon (exact 0.0 up to ~1e-9 mm²
/// of projection noise). Anything between is refused honestly.
const TOUCH_AREA_MM2: f64 = 1e-6;

/// Deterministic orthonormal in-plane basis: the world axis most
/// perpendicular to `u` seeds the cross product.
fn plane_basis(u: &DVec3) -> (DVec3, DVec3) {
    let a = [DVec3::X, DVec3::Y, DVec3::Z]
        .into_iter()
        .min_by(|p, q| p.dot(*u).abs().total_cmp(&q.dot(*u).abs()))
        .expect("three axes");
    let e1 = u.cross(a).normalize();
    let e2 = u.cross(e1);
    (e1, e2)
}

fn poly_area_abs(p: &[(f64, f64)]) -> f64 {
    if p.len() < 3 {
        return 0.0;
    }
    let mut s = 0.0;
    for k in 0..p.len() {
        let (a, b) = (p[k], p[(k + 1) % p.len()]);
        s += a.0 * b.1 - b.0 * a.1;
    }
    (s / 2.0).abs()
}

/// Sutherland-Hodgman: area of the intersection of triangle `a` with
/// triangle `b` in a shared 2D basis. Pure f64 arithmetic — the same
/// bits in every process.
fn tri_tri_overlap_area(a: [(f64, f64); 3], b: [(f64, f64); 3]) -> f64 {
    let signed = |t: &[(f64, f64)]| -> f64 {
        let mut s = 0.0;
        for k in 0..t.len() {
            let (p, q) = (t[k], t[(k + 1) % t.len()]);
            s += p.0 * q.1 - q.0 * p.1;
        }
        s
    };
    let mut clip = b;
    if signed(&clip) < 0.0 {
        clip = [b[0], b[2], b[1]];
    }
    let mut poly: Vec<(f64, f64)> = a.to_vec();
    for k in 0..3 {
        if poly.is_empty() {
            return 0.0;
        }
        let (s, t) = (clip[k], clip[(k + 1) % 3]);
        let (ex, ey) = (t.0 - s.0, t.1 - s.1);
        let side = |p: &(f64, f64)| ex * (p.1 - s.1) - ey * (p.0 - s.0);
        let mut next: Vec<(f64, f64)> = Vec::new();
        for j in 0..poly.len() {
            let (p, q) = (poly[j], poly[(j + 1) % poly.len()]);
            let (sp, sq) = (side(&p), side(&q));
            if sp >= 0.0 {
                next.push(p);
            }
            if (sp < 0.0 && sq > 0.0) || (sp > 0.0 && sq < 0.0) {
                let tpar = sp / (sp - sq);
                next.push((p.0 + tpar * (q.0 - p.0), p.1 + tpar * (q.1 - p.1)));
            }
        }
        poly = next;
    }
    poly_area_abs(&poly)
}

/// Face-pair attribution of an exact-0.0 pair: declaring plane faces,
/// one per side, COPLANAR within MATCH_EPS (the NAMING classification
/// tolerance) whose in-plane facet regions overlap by more than
/// TOUCH_AREA_MM2 (a real contact region, not a shared edge). The AND
/// volume stays exactly +0.0 — naming never perturbs it (pinned zero
/// law). Solved coincident_plane mates land here: their placement
/// makes the operand faces' declaring planes coincide bit-exactly.
fn touch_face_pairs(ma: &Manifold, mb: &Manifold, ta: &FaceTable, tb: &FaceTable) -> Vec<FacePair> {
    let (va, tra) = csg::kernel_mesh_f64(ma);
    let (vb, trb) = csg::kernel_mesh_f64(mb);
    let mut out: Vec<FacePair> = Vec::new();
    for (ra, na, ha) in plane_records(ta) {
        let fa = facet_tris(&va, &tra, &ra);
        if fa.is_empty() {
            continue;
        }
        for (rb, nb, hb0) in plane_records(tb) {
            if parallel(&na, &nb).is_none() {
                continue;
            }
            if (ha - plane_height_in(hb0, &na, &nb)).abs() > MATCH_EPS {
                continue; // not coplanar: a gap pair, never named
            }
            let fb = facet_tris(&vb, &trb, &rb);
            if fb.is_empty() {
                continue;
            }
            let (e1, e2) = plane_basis(&na);
            let proj = |verts: &[DVec3], t: &[u32; 3]| -> [(f64, f64); 3] {
                t.map(|v| {
                    let p = verts[v as usize];
                    (p.dot(e1), p.dot(e2))
                })
            };
            let hit = fa.iter().any(|&i| {
                fb.iter().any(|&j| {
                    tri_tri_overlap_area(proj(&va, &tra[i]), proj(&vb, &trb[j])) > TOUCH_AREA_MM2
                })
            });
            if hit {
                out.push(FacePair {
                    a_key: ra.key(),
                    b_key: rb.key(),
                    gap_mm: 0.0,
                });
            }
        }
    }
    dedup_sorted(out)
}

/// Locate the root assembly node: (assembly id, assembly name, parts).
fn root_assembly(m: &Model) -> Result<(FeatureId, String, Vec<FeatureId>), String> {
    let rid = m
        .graph
        .root()
        .ok_or_else(|| "model has no solid root".to_string())?;
    let feat = m.graph.feature(rid).expect("root feature exists");
    let GeoNode::Assembly { parts } = &feat.op else {
        return Err(format!(
            "model root {:?} ({rid}) is not an assembly — end the file with `asm = assembly(...)` over component nodes",
            feat.name
        ));
    };
    Ok((rid, feat.name.clone(), parts.clone()))
}

fn component_body(graph: &crate::timeline::Timeline, cid: FeatureId) -> Result<FeatureId, String> {
    let f = graph
        .feature(cid)
        .ok_or_else(|| format!("component {cid} is not defined"))?;
    match &f.op {
        GeoNode::Component { body, .. } => Ok(*body),
        GeoNode::RotComponent { body, .. } => Ok(*body),
        GeoNode::Placed { body, .. } => Ok(*body),
        other => Err(format!(
            "{cid} ({:?}) is not a component node (got {other:?} shape)",
            f.name
        )),
    }
}

/// Evaluate the DAG once, then build the BOM rows (body-definition
/// order by id) and the component list (id order).
pub fn bom(m: &Model) -> Result<Vec<BomRow>, String> {
    let (_, _, parts) = root_assembly(m)?;
    let ev = csg::evaluate_dag_with(&m.graph, &m.sketches).map_err(|e| e.0)?;
    let mut rows: BTreeMap<FeatureId, BomRow> = BTreeMap::new();
    let mut cid = parts.to_vec();
    cid.sort();
    for cid in cid {
        let body = component_body(&m.graph, cid)?;
        let cf = m.graph.feature(cid).expect("checked above");
        let unit = ev
            .solids
            .get(&body)
            .ok_or_else(|| format!("body {body} of component {:?} was not evaluated", cf.name))?
            .volume();
        let row = rows.entry(body).or_insert_with(|| BomRow {
            body_key: format!("B{}", body.0),
            body_id: body,
            body_name: m
                .graph
                .feature(body)
                .map(|f| f.name.clone())
                .unwrap_or_default(),
            qty: 0,
            unit_volume_mm3: unit,
            total_volume_mm3: 0.0,
            components: Vec::new(),
        });
        row.qty += 1;
        row.total_volume_mm3 = row.unit_volume_mm3 * row.qty as f64;
        row.components.push((cid, cf.name.clone()));
    }
    Ok(rows.into_values().collect())
}

/// Pairwise component interference: every unordered pair (canonically
/// id-ordered, report sorted by (a, b)) ANDed through the kernel,
/// each line face-pair attributed (M12d) against the components'
/// own declaring face tables (`Evaluated::tables` — the same records
/// evaluation built, no second table, NAMING keys).
pub fn interference(m: &Model) -> Result<Vec<Clash>, KernelError> {
    let (_, _, parts) = root_assembly(m).map_err(KernelError)?;
    let ev = csg::evaluate_dag_with(&m.graph, &m.sketches)?;
    let mut cid = parts;
    cid.sort();
    let mut out = Vec::new();
    for (i, a) in cid.iter().enumerate() {
        for b in &cid[i + 1..] {
            let ma = ev.solids.get(a).ok_or_else(|| {
                KernelError(format!("component {a} was not evaluated (suppressed?)"))
            })?;
            let mb = ev.solids.get(b).ok_or_else(|| {
                KernelError(format!("component {b} was not evaluated (suppressed?)"))
            })?;
            let and_m = ma.intersection(mb);
            let overlap_mm3 = and_m.volume();
            let empty = FaceTable::new();
            let ta = ev.tables.get(a).unwrap_or(&empty);
            let tb = ev.tables.get(b).unwrap_or(&empty);
            // nonzero overlaps attribute the bracketing face pairs of
            // the AND region; exact-0.0 pairs attribute touching face
            // pairs (gap 0.0) when declaring faces genuinely meet.
            let face_pairs = if overlap_mm3 > 0.0 {
                overlap_face_pairs(&and_m, ta, tb)
            } else {
                touch_face_pairs(ma, mb, ta, tb)
            };
            out.push(Clash {
                a: *a,
                b: *b,
                a_name: m
                    .graph
                    .feature(*a)
                    .map(|f| f.name.clone())
                    .unwrap_or_default(),
                b_name: m
                    .graph
                    .feature(*b)
                    .map(|f| f.name.clone())
                    .unwrap_or_default(),
                overlap_mm3,
                face_pairs,
            });
        }
    }
    Ok(out)
}

/// The ONE BOM row format (M12d): bom_text prints these lines and the
/// assembly window renders the SAME strings (one-path law: the GUI
/// renders, never computes — gate m12d BOM rows == bom verb output).
pub fn bom_row_line(r: &BomRow) -> String {
    format!(
        "  {:<4} {:<14} qty={:<3} unit={:>12.6} mm^3  line={:>13.6}  [{}]",
        r.body_key,
        r.body_name,
        r.qty,
        r.unit_volume_mm3,
        r.total_volume_mm3,
        r.components
            .iter()
            .map(|(id, n)| format!("A{} {n}", id.0))
            .collect::<Vec<_>>()
            .join(", ")
    )
}

/// Deterministic BOM text (the `physcad bom` readout body): rows in
/// body-id order, volumes to 6 decimals (exact doubles print exact).
pub fn bom_text(m: &Model, file: &str) -> Result<String, String> {
    let (aid, aname, parts) = root_assembly(m)?;
    let rows = bom(m)?;
    let ev = csg::evaluate_dag_with(&m.graph, &m.sketches).map_err(|e| e.0)?;
    let mut out = String::new();
    out.push_str(&format!(
        "model:        {file} (assembly {aname}@{})\n",
        aid.0
    ));
    out.push_str(&format!("components:   {}\n", parts.len()));
    out.push_str("bom (by body definition, id order):\n");
    for r in &rows {
        out.push_str(&bom_row_line(r));
        out.push('\n');
    }
    let sum: f64 = rows.iter().fold(0.0, |acc, r| acc + r.total_volume_mm3);
    out.push_str(&format!(
        "assembly volume: {:.6} mm^3 (overlap-corrected union; raw component sum {:.6})\n",
        ev.root.volume_mm3, sum
    ));
    Ok(out)
}

/// The ONE face-pair readout format (M12d, additive): the CLI prints
/// these lines under their pair line and the assembly window renders
/// the same strings in its collar rows (one-path law).
pub fn face_pair_line(fp: &FacePair) -> String {
    if fp.gap_mm.to_bits() == 0.0f64.to_bits() {
        format!(
            "    touch  {} x {}  (exact face contact \u{2014} AND 0.0, pinned zero law)",
            fp.a_key, fp.b_key
        )
    } else {
        format!(
            "    pair   {} x {}  (region bracketed {:>12.6} mm apart)",
            fp.a_key, fp.b_key, fp.gap_mm
        )
    }
}

/// Deterministic interference text (the `physcad interference` body).
/// M12d is ADDITIVE: every pre-M12d line keeps its exact format; face
/// pairs appear as extra indented lines under the pair they name.
pub fn interference_text(m: &Model, file: &str) -> Result<String, String> {
    let (aid, aname, parts) = root_assembly(m)?;
    let clashes = interference(m).map_err(|e| e.0)?;
    let mut out = String::new();
    out.push_str(&format!(
        "model:        {file} (assembly {aname}@{})\n",
        aid.0
    ));
    out.push_str(&format!("components:   {}\n", parts.len()));
    out.push_str("pairs (kernel AND, id order; face contact reports exactly 0.0):\n");
    let mut n_clash = 0usize;
    for c in &clashes {
        if c.overlap_mm3 > 0.0 {
            n_clash += 1;
        }
        out.push_str(&format!(
            "  A{} {:<14} x A{} {:<14} : overlap {:>12.6} mm^3{}\n",
            c.a.0,
            c.a_name,
            c.b.0,
            c.b_name,
            c.overlap_mm3,
            if c.overlap_mm3 > 0.0 {
                "  <-- INTERFERENCE"
            } else {
                ""
            }
        ));
        for fp in &c.face_pairs {
            out.push_str(&face_pair_line(fp));
            out.push('\n');
        }
    }
    out.push_str(&format!(
        "interferences: {n_clash} of {} pair(s)\n",
        clashes.len()
    ));
    Ok(out)
}
