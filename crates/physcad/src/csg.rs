//! CSG evaluation over the feature timeline (`crate::timeline::Timeline`)
//! — solids built through manifold3d + stable face naming per M6.
//!
//! The model itself is typed feature data with stable ids (timeline.rs);
//! this module lowers it to geometry: each feature is evaluated exactly
//! once (DAG semantics: operand FeatureIds resolve to earlier positions
//! via the timeline index), and every position publishes a
//! `naming::FaceTable` — the analytic surfaces its named faces live on.
//! CSG nodes *merge* operand tables (first operand wins coincident
//! ties); a cut wall therefore inherits the TOOL feature's name, and
//! `move` translates the operand's surfaces. The root solid's kernel
//! triangles are then re-identified against the root table
//! (`naming::name_faces`), which is what keeps named faces bound across
//! parameter edits and mid-timeline insertions — see docs/NAMING.md.
//!
//! The tree is typed Rust data (mission rule): operands are
//! `FeatureId`s, so evaluation order, sharing and identity are
//! compiler/test-visible, and a model file parses into a timeline, not
//! a string soup.
//!
//! Precision contract: primitives are tessellated in f64 (`tess`), fed
//! to manifold via `from_mesh_f64`, and volume/genus/face naming run in
//! f64. Only the *display* mesh narrows to f32 (`Mesh`), and STL is f32
//! by format.

use std::collections::HashMap;

use glam::DVec3;
use manifold3d::Manifold;

use crate::naming::{self, FaceRecord, FaceTable, NamedFace};
use crate::primitives::Mesh;
use crate::sketch::Sketch;
use crate::sketch::loops::{Sample, regions};
use crate::sketch::solver::{SolveStatus, solve};
use crate::sweep::{Axis2, extrude_region, revolve_region};
use crate::tess::{Mesh64, box64, cylinder64, sphere64, torus64};
// The data model lives in `timeline` (M6); re-exported here so the
// evaluator and its input model stay one import for consumers.
pub use crate::timeline::{FeatureId, GeoNode, Timeline};

/// Kernel failure, flattened to a message suitable for CLI/report output.
#[derive(Clone, Debug)]
pub struct KernelError(pub String);

impl std::fmt::Display for KernelError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.0)
    }
}

impl std::error::Error for KernelError {}

/// Evaluated solid: display mesh (f32), exact-kernel volume (f64, mm^3),
/// topological genus, triangle count, and the M6 named-face table.
#[derive(Clone, Debug)]
pub struct Solid {
    pub mesh: Mesh,
    pub volume_mm3: f64,
    pub genus: i32,
    pub num_tri: usize,
    /// M6: named faces of the root solid, sorted by
    /// (feature id, tag, component). Unmatched kernel triangles group
    /// under key `F0:unmatched` — naming failures stay visible.
    pub faces: Vec<NamedFace>,
    /// M7: the declaring root face table the faces were re-identified
    /// against. CAM ops bind to faces *analytically* through this table
    /// (a pocket needs the top face's plane, not just its centroid), and
    /// the binding survives renames because keys embed ids.
    pub table: FaceTable,
}

impl Solid {
    /// Mass in grams for a material density in g/cm^3 (model units are mm:
    /// 1 cm^3 = 1000 mm^3).
    pub fn mass_g(&self, density_g_cm3: f64) -> f64 {
        self.volume_mm3 * density_g_cm3 / 1000.0
    }

    /// M6/M8: look up a named face. An exact `key` match wins; if the
    /// logical face split into mesh components (`key#0`, `key#1`, … —
    /// NAMING.md component suffixes), the bare logical key resolves to
    /// its deterministic FIRST component. All components lie on the
    /// same plane, so callers who need "the face" (CAM
    /// top-of-pocket, picking) get a sound answer, while `faces` keeps
    /// every component visible for callers who need them all.
    pub fn face(&self, key: &str) -> Option<&NamedFace> {
        self.faces.iter().find(|f| f.key == key).or_else(|| {
            self.faces
                .iter()
                .find(|f| f.key.starts_with(&format!("{key}#")))
        })
    }
}

/// Welded -> deduplicated f64 vertex arrays for the kernel: exact bit keys
/// (M2 lesson: only feed the kernel positions that already match bitwise).
fn to_kernel_mesh(m: &Mesh64) -> (Vec<f64>, Vec<u64>) {
    let mut map: HashMap<[u64; 3], u32> = HashMap::new();
    let mut verts: Vec<f64> = Vec::with_capacity(m.positions.len() * 3);
    let mut remap = Vec::with_capacity(m.positions.len());
    for p in &m.positions {
        let key = [p[0].to_bits(), p[1].to_bits(), p[2].to_bits()];
        let id = if let Some(&id) = map.get(&key) {
            id
        } else {
            let id = map.len() as u32;
            map.insert(key, id);
            verts.extend_from_slice(p);
            id
        };
        remap.push(id as u64);
    }
    let tris: Vec<u64> = m.indices.iter().map(|i| remap[*i as usize]).collect();
    (verts, tris)
}

fn mesh_to_manifold(m: &Mesh64) -> Result<Manifold, KernelError> {
    let (verts, tris) = to_kernel_mesh(m);
    Manifold::from_mesh_f64(&verts, 3, &tris)
        .map_err(|e| KernelError(format!("kernel rejected primitive mesh: {e}")))
}

/// Kernel output in f64: welded positions + triangle index triples
/// (welded by construction — manifold deduplicates vertices itself).
pub(crate) fn kernel_mesh_f64(manifold: &Manifold) -> (Vec<DVec3>, Vec<[u32; 3]>) {
    let (props, n_props, tris) = manifold.to_mesh_f64();
    debug_assert!(n_props >= 3);
    let nv = tris.iter().map(|&i| i as usize).max().map_or(0, |m| m + 1);
    let mut verts: Vec<DVec3> = Vec::with_capacity(nv);
    for k in 0..nv {
        let b = k * n_props;
        verts.push(DVec3::new(props[b], props[b + 1], props[b + 2]));
    }
    let out = tris
        .chunks(3)
        .map(|t| [t[0] as u32, t[1] as u32, t[2] as u32])
        .collect();
    (verts, out)
}

/// Flat-shaded triangle soup from welded f64 kernel output: one vertex
/// per face corner with the face normal (kernel output welds vertices;
/// display wants hard edges, and STL carries face normals anyway).
fn display_from_kernel(verts: &[DVec3], tris: &[[u32; 3]]) -> Mesh {
    let mut mesh = Mesh::new();
    for t in tris {
        let p = [
            verts[t[0] as usize],
            verts[t[1] as usize],
            verts[t[2] as usize],
        ];
        let n = (p[1] - p[0]).cross(p[2] - p[0]);
        let n = if n.length_squared() > 0.0 {
            n.normalize()
        } else {
            DVec3::Y
        };
        for v in p {
            let idx = mesh.positions.len() as u32;
            mesh.positions.push(v.as_vec3().to_array());
            mesh.normals.push(n.as_vec3().to_array());
            mesh.indices.push(idx);
        }
    }
    mesh
}

/// Cached-manifold lookup with a kernel-level error (internal invariant:
/// operands are always evaluated before their parent node).
fn get(cache: &[Option<Manifold>], i: usize) -> Result<&Manifold, KernelError> {
    cache[i]
        .as_ref()
        .ok_or_else(|| KernelError(format!("operand #{i} not evaluated")))
}

/// M10-A: solid-operand lookup. A construction feature (cplane/caxis)
/// resolves through the timeline but is not a solid: booleans and moves
/// must say so by name instead of hitting the empty-cache invariant.
fn get_solid<'a>(
    graph: &'a Timeline,
    cache: &'a [Option<Manifold>],
    i: usize,
    what: &str,
) -> Result<&'a Manifold, KernelError> {
    if graph.features[i].op.is_construction() {
        return Err(KernelError(format!(
            "{what}: operand {:?} is construction geometry — reference it from mirror/pattern, not a boolean",
            graph.features[i].name
        )));
    }
    if graph.features[i].op.is_joint() {
        return Err(KernelError(format!(
            "{what}: operand {:?} is a joint (M11 data seam), not a solid",
            graph.features[i].name
        )));
    }
    get(cache, i)
}

/// Validate primitive dimensions before tessellation: file input is
/// untrusted, and the tessellators assert (debug) — the library path must
/// answer with an error instead.
fn dim_ok(name: &str, pairs: &[(&str, f64)]) -> Result<(), KernelError> {
    for (what, v) in pairs {
        if !v.is_finite() || *v <= 0.0 {
            return Err(KernelError(format!(
                "{name}: {what} must be > 0 and finite (got {v})"
            )));
        }
    }
    Ok(())
}

/// Solve a sketch and extract closed regions. `profile_segs` 0 = chord
/// tolerance sampling (renderer behaviour); N = N segments per full turn
/// (what the exact-polyhedral gates rely on). Also returns the SOLVED
/// sketch so naming can declare wall surfaces from entity parameters
/// without re-solving (identical result — the solver is deterministic).
fn sketch_regions(
    sk: &Sketch,
    profile_segs: usize,
    skip_entities: &[usize],
) -> Result<(Vec<crate::sketch::loops::Region2>, Sketch), KernelError> {
    let (solved, rep) = solve(sk);
    if rep.status != SolveStatus::Solved {
        return Err(KernelError(format!(
            "sketch {}: solver did not converge (max|res| {:.3e}): {}",
            sk.name, rep.max_residual, rep.message
        )));
    }
    let sample = if profile_segs > 0 {
        Sample::Segs(profile_segs)
    } else {
        Sample::Chord(0.02)
    };
    let regs = regions(&solved, sample, 1e-9, skip_entities)
        .map_err(|e| KernelError(format!("sketch {}: {e}", sk.name)))?;
    Ok((regs, solved))
}

fn find_sketch<'a>(
    sketches: &'a [Sketch],
    name: &str,
    node: &str,
) -> Result<&'a Sketch, KernelError> {
    sketches.iter().find(|s| s.name == name).ok_or_else(|| {
        KernelError(format!(
            "node {node}: sketch {name:?} not defined in this model"
        ))
    })
}

/// M10-B: solved endpoints (lifted to model z=0) of a sketch line/cline
/// entity, for construction-plane/-axis references. The sketch is
/// solved here — same determinism contract as the revolve axis path.
fn solved_line3(
    sketches: &[Sketch],
    sketch: &str,
    ent: &str,
    node: &str,
) -> Result<(DVec3, DVec3), KernelError> {
    let sk = find_sketch(sketches, sketch, node)?;
    let (solved, rep) = solve(sk);
    if rep.status != SolveStatus::Solved {
        return Err(KernelError(format!(
            "sketch {}: solver did not converge (max|res| {:.3e}): {}",
            sk.name, rep.max_residual, rep.message
        )));
    }
    let i = solved
        .entity_index(ent)
        .ok_or_else(|| KernelError(format!("{node}: entity {ent:?} not in sketch {sketch}")))?;
    match solved.entities[i].1 {
        crate::sketch::Entity::Line { a, b } | crate::sketch::Entity::Construction { a, b } => {
            let pa = point_xy(&solved, a)?;
            let pb = point_xy(&solved, b)?;
            Ok((DVec3::new(pa[0], pa[1], 0.0), DVec3::new(pb[0], pb[1], 0.0)))
        }
        _ => Err(KernelError(format!(
            "{node}: entity {ent:?} must be a line or cline to carry construction geometry"
        ))),
    }
}

/// M10-C: resolve a `CAxis` feature into (origin, unit direction).
/// Resolve a `CAxis` feature into a normalized world-space line
/// (point, unit direction). Shared with the M11b joint solver.
pub(crate) fn resolve_axis(
    graph: &Timeline,
    sketches: &[Sketch],
    fid: FeatureId,
    node: &str,
) -> Result<(DVec3, DVec3), KernelError> {
    let p = graph
        .pos_of(fid)
        .ok_or_else(|| KernelError(format!("{node}: axis operand {fid} is not defined")))?;
    let feat = &graph.features[p];
    let GeoNode::CAxis { axis } = &feat.op else {
        return Err(KernelError(format!(
            "{node}: operand {:?} is not a construction axis (caxis)",
            feat.name
        )));
    };
    if feat.suppressed {
        return Err(KernelError(format!(
            "{node}: construction axis {:?} is suppressed",
            feat.name
        )));
    }
    match axis {
        crate::timeline::AxisDef::TwoPoints { a, b } => {
            let (pa, pb) = (DVec3::from_array(*a), DVec3::from_array(*b));
            let d = pb - pa;
            if d.length_squared() < 1e-24 {
                return Err(KernelError(format!(
                    "{node}: caxis {:?} is degenerate",
                    feat.name
                )));
            }
            Ok((pa, d.normalize()))
        }
        crate::timeline::AxisDef::SketchCline { sketch, cline } => {
            let (pa, pb) = solved_line3(sketches, sketch, cline, node)?;
            let d = pb - pa;
            if d.length_squared() < 1e-24 {
                return Err(KernelError(format!(
                    "{node}: caxis from cline {cline:?} is degenerate"
                )));
            }
            Ok((pa, d.normalize()))
        }
    }
}

/// M11c: resolve a `CPlane` feature into an ORIENTED unit plane
/// (point, unit normal). Unlike `resolve_plane` this does NOT
/// sign-canonicalize: a coincident-plane joint is flip-aware, so the
/// written operand orientation is part of the joint semantics
/// (docs/MODEL_FILE.md M11). Shared with the joint solver.
pub(crate) fn resolve_plane_oriented(
    graph: &Timeline,
    sketches: &[Sketch],
    fid: FeatureId,
    node: &str,
) -> Result<(DVec3, DVec3), KernelError> {
    let p = graph
        .pos_of(fid)
        .ok_or_else(|| KernelError(format!("{node}: plane operand {fid} is not defined")))?;
    let feat = &graph.features[p];
    let GeoNode::CPlane { plane } = &feat.op else {
        return Err(KernelError(format!(
            "{node}: operand {:?} is not a construction plane (cplane)",
            feat.name
        )));
    };
    if feat.suppressed {
        return Err(KernelError(format!(
            "{node}: construction plane {:?} is suppressed",
            feat.name
        )));
    }
    Ok(match plane {
        crate::timeline::PlaneDef::PointNormal { p, n } => {
            let nv = DVec3::from_array(*n);
            if nv.length_squared() < 1e-24 {
                return Err(KernelError(format!(
                    "{node}: cplane {:?} has a degenerate normal",
                    feat.name
                )));
            }
            (DVec3::from_array(*p), nv.normalize())
        }
        crate::timeline::PlaneDef::SketchCline { sketch, cline } => {
            let (pa, pb) = solved_line3(sketches, sketch, cline, node)?;
            let n = (pb - pa).cross(DVec3::Z);
            if n.length_squared() < 1e-24 {
                return Err(KernelError(format!(
                    "{node}: cplane from cline {cline:?} is degenerate",
                )));
            }
            (pa, n.normalize())
        }
    })
}

/// M10-B: resolve a `CPlane` feature into its normalized analytic plane
/// (unit normal, canonicalized so mirrored records compare identically).
fn resolve_plane(
    graph: &Timeline,
    sketches: &[Sketch],
    fid: FeatureId,
    node: &str,
) -> Result<naming::Surface, KernelError> {
    let p = graph
        .pos_of(fid)
        .ok_or_else(|| KernelError(format!("{node}: plane operand {fid} is not defined")))?;
    let feat = &graph.features[p];
    let GeoNode::CPlane { plane } = &feat.op else {
        return Err(KernelError(format!(
            "{node}: operand {:?} is not a construction plane (cplane)",
            feat.name
        )));
    };
    if feat.suppressed {
        return Err(KernelError(format!(
            "{node}: construction plane {:?} is suppressed",
            feat.name
        )));
    }
    Ok(match plane {
        crate::timeline::PlaneDef::PointNormal { p, n } => {
            let nv = DVec3::from_array(*n);
            if nv.length_squared() < 1e-24 {
                return Err(KernelError(format!(
                    "{node}: cplane {:?} has a degenerate normal",
                    feat.name
                )));
            }
            naming::Surface::plane(nv, DVec3::from_array(*p))
        }
        crate::timeline::PlaneDef::SketchCline { sketch, cline } => {
            let (pa, pb) = solved_line3(sketches, sketch, cline, node)?;
            // Vertical plane containing the cline AND the sketch normal
            // (+z): its normal is the in-plane perpendicular of the cline.
            naming::Surface::plane((pb - pa).cross(DVec3::Z), pa)
        }
    })
}

/// Coordinates of a point entity (kind was checked at add time).
fn point_xy(sk: &Sketch, i: usize) -> Result<[f64; 2], KernelError> {
    match sk.entities.get(i).map(|(_, e)| e) {
        Some(crate::sketch::Entity::Point { x, y }) => Ok([*x, *y]),
        _ => Err(KernelError(format!(
            "sketch {}: entity #{i} is not a point",
            sk.name
        ))),
    }
}

/// Sweep a region set through our own mesh builders, insist our
/// closed-manifold check passes BEFORE the kernel sees it, and union the
/// per-region solids into one manifold (sketch may hold several regions).
fn swept_manifold(
    name: &str,
    regs: &[crate::sketch::loops::Region2],
    build: impl Fn(&crate::sketch::loops::Region2) -> Result<Mesh64, crate::sweep::SweepError>,
) -> Result<Manifold, KernelError> {
    let mut acc: Option<Manifold> = None;
    for (ri, r) in regs.iter().enumerate() {
        let m = build(r).map_err(|e| KernelError(format!("{name}: region #{ri}: {e}")))?;
        if let Err(e) = m.closed_manifold_check() {
            return Err(KernelError(format!(
                "{name}: generated sweep mesh failed closed-manifold check: {e}"
            )));
        }
        let man = mesh_to_manifold(&m)?;
        acc = Some(match acc {
            None => man,
            Some(prev) => prev.union(&man),
        });
    }
    acc.ok_or_else(|| KernelError(format!("{name}: sketch produced no regions")))
}

/// Merge two operand tables (M6 convention: operand A first — coincident
/// surfaces tie-break deterministically toward A; docs/NAMING.md FM-3).
fn merged_table(a: &FaceTable, b: &FaceTable) -> FaceTable {
    let mut t = a.clone();
    t.extend(b.iter().cloned());
    t
}

/// Evaluate the whole timeline; each feature is built exactly once and
/// shared features reuse their kernel manifold (DAG semantics). Sketch-
/// backed features resolve their sketch by name from `sketches`.
pub fn evaluate_with(graph: &Timeline, sketches: &[Sketch]) -> Result<Solid, KernelError> {
    Ok(evaluate_dag_with(graph, sketches)?.root)
}

/// M11: every live solid's kernel manifold, exactly as cached during
/// the root evaluation — no second tessellation (same bits). BOM and
/// interference consume this instead of rebuilding per component.
pub struct Evaluated {
    pub root: Solid,
    /// live solid features by id (construction features and M11
    /// joints are absent; suppressed features never made it to the cache)
    pub solids: std::collections::BTreeMap<FeatureId, Manifold>,
    /// M12d: the declaring face table each live solid was built with,
    /// already transformed by the feature's own placement (component/
    /// rotcomponent/placed arms) — the per-component records the
    /// interference face-pair attribution classifies against
    /// (docs/NAMING.md M12d). Same records, same order: no second
    /// table is derived.
    pub tables: std::collections::BTreeMap<FeatureId, FaceTable>,
}

/// Evaluate the whole DAG and keep every intermediate kernel manifold.
pub fn evaluate_dag_with(graph: &Timeline, sketches: &[Sketch]) -> Result<Evaluated, KernelError> {
    let root = graph
        .root_pos()
        .ok_or_else(|| KernelError("empty timeline".into()))?;
    let mut cache: Vec<Option<Manifold>> = (0..graph.features.len()).map(|_| None).collect();
    let mut tables: Vec<FaceTable> = vec![Vec::new(); graph.features.len()];
    let pos_of = |fid: FeatureId| -> Result<usize, KernelError> {
        let p = graph
            .pos_of(fid)
            .ok_or_else(|| KernelError(format!("operand {fid} is not defined in this timeline")))?;
        if graph.features[p].suppressed {
            return Err(KernelError(format!(
                "operand {fid} ({}) is suppressed",
                graph.features[p].name
            )));
        }
        Ok(p)
    };
    for i in 0..=root {
        let feat = &graph.features[i];
        if feat.suppressed {
            // M8: suppressed features keep their id/name/references but
            // are not evaluated; root() already skips past them.
            continue;
        }
        let name = feat.name.clone();
        let id = feat.id;
        if feat.op.is_construction() {
            // M10-A: construction geometry carries identity (id, name,
            // @K pin, consumer guards) but evaluates to nothing; the
            // cache slot stays None and get_solid names it if a boolean
            // or move ever tries to consume it.
            continue;
        }
        if feat.op.is_joint() {
            // M11: joints are pinned DATA (placement intent), not
            // geometry: identity survives, nothing is evaluated. The
            // solver step stays M11b — we never half-solve.
            continue;
        }
        let built = match &feat.op {
            GeoNode::Box { w, h, d } => {
                dim_ok(&name, &[("width", *w), ("height", *h), ("depth", *d)])?;
                tables[i] = naming::records_box(id, *w, *h, *d);
                mesh_to_manifold(&box64(*w, *h, *d))?
            }
            GeoNode::Cylinder { r, h, segs } => {
                dim_ok(&name, &[("radius", *r), ("height", *h)])?;
                if *segs < 3 {
                    return Err(KernelError(format!(
                        "{name}: cylinder segments must be >= 3"
                    )));
                }
                tables[i] = naming::records_cylinder(id, *r, *h);
                mesh_to_manifold(&cylinder64(*r, *h, *segs))?
            }
            GeoNode::Sphere { r, rings, segs } => {
                dim_ok(&name, &[("radius", *r)])?;
                if *rings < 2 || *segs < 3 {
                    return Err(KernelError(format!(
                        "{name}: sphere needs rings>=2, segs>=3"
                    )));
                }
                tables[i] = naming::records_sphere(id, *r);
                mesh_to_manifold(&sphere64(*r, *rings, *segs))?
            }
            GeoNode::Torus {
                r,
                tube,
                major_segs,
                minor_segs,
            } => {
                dim_ok(&name, &[("ring radius", *r), ("tube radius", *tube)])?;
                if *major_segs < 3 || *minor_segs < 3 {
                    return Err(KernelError(format!(
                        "{name}: torus needs major/minor segs >= 3"
                    )));
                }
                tables[i] = naming::records_torus(id, *r, *tube);
                mesh_to_manifold(&torus64(*r, *tube, *major_segs, *minor_segs))?
            }
            GeoNode::Extrude {
                sketch,
                height,
                offset,
                profile_segs,
            } => {
                dim_ok(&name, &[("extrude height", *height)])?;
                if !offset.is_finite() {
                    return Err(KernelError(format!("{name}: offset must be finite")));
                }
                let sk = find_sketch(sketches, sketch, &name)?;
                let (regs, solved) = sketch_regions(sk, *profile_segs, &[])?;
                let (z0, z1) = (*offset, *offset + *height);
                tables[i] = naming::records_extrude(id, &solved, z0, z1);
                swept_manifold(&name, &regs, |r| extrude_region(r, z0, z1))?
            }
            GeoNode::Revolve {
                sketch,
                axis,
                angle,
                sweep_segs,
                profile_segs,
            } => {
                if *sweep_segs < 3 {
                    return Err(KernelError(format!(
                        "{name}: revolve sweep segments must be >= 3"
                    )));
                }
                let sk = find_sketch(sketches, sketch, &name)?;
                // the axis line is a construction entity: excluded from
                // region extraction (same skip set M5 used)
                let (solved_pre, rep) = solve(sk);
                if rep.status != SolveStatus::Solved {
                    return Err(KernelError(format!(
                        "sketch {}: solver did not converge (max|res| {:.3e}): {}",
                        sk.name, rep.max_residual, rep.message
                    )));
                }
                let ai = solved_pre.entity_index(axis).ok_or_else(|| {
                    KernelError(format!(
                        "{name}: axis entity {axis:?} not in sketch {sketch}"
                    ))
                })?;
                let (pa, pb) = match solved_pre.entities[ai].1 {
                    crate::sketch::Entity::Line { a, b }
                    | crate::sketch::Entity::Construction { a, b } => {
                        (point_xy(&solved_pre, a)?, point_xy(&solved_pre, b)?)
                    }
                    _ => {
                        return Err(KernelError(format!(
                            "{name}: revolve axis {axis:?} must be a line or construction entity"
                        )));
                    }
                };
                let axis2 =
                    Axis2::through(pa, pb).map_err(|e| KernelError(format!("{name}: {e}")))?;
                let (regs, solved) = sketch_regions(sk, *profile_segs, &[ai])?;
                tables[i] = naming::records_revolve(id, &solved, axis2, *angle, axis, &regs);
                swept_manifold(&name, &regs, |r| {
                    revolve_region(r, axis2, *angle, *sweep_segs)
                })?
            }
            GeoNode::Move { node, x, y, z } => {
                let p = pos_of(*node)?;
                let t = DVec3::new(*x, *y, *z);
                tables[i] = tables[p]
                    .iter()
                    .map(|r| FaceRecord {
                        surface: r.surface.translate(t),
                        ..r.clone()
                    })
                    .collect();
                get_solid(graph, &cache, p, "move")?.translate(*x, *y, *z)
            }
            GeoNode::Mirror { node, plane } => {
                let p = pos_of(*node)?;
                let surf = resolve_plane(graph, sketches, *plane, &name)?;
                let (na, off) = match surf {
                    naming::Surface::Plane { n, off } => (DVec3::from_array(n), off),
                    _ => unreachable!("resolve_plane always yields a Plane"),
                };
                // Determinant-flip transform through the existing mesh
                // path: reflect the operand's welded f64 kernel mesh and
                // swap triangle winding. The reflection's det = -1 cancels
                // the winding flip, so CCW-outside should survive — but we
                // PROVE that (orientation fix + manifold re-orient proof),
                // never assume: the closed-manifold edge-pairing audit
                // runs before the kernel sees the mirrored mesh.
                let base = get_solid(graph, &cache, p, "mirror")?;
                let (verts, tris) = kernel_mesh_f64(base);
                let m64 = Mesh64 {
                    positions: verts
                        .iter()
                        .map(|q| (q - na * (2.0 * (na.dot(*q) - off))).to_array())
                        .collect(),
                    indices: tris.iter().flat_map(|t| [t[0], t[2], t[1]]).collect(),
                };
                if let Err(why) = m64.closed_manifold_check() {
                    return Err(KernelError(format!(
                        "{name}: mirrored mesh failed closed-manifold check: {why}"
                    )));
                }
                // Face records reflect analytically: the mirror mints no
                // new names — mirrored walls keep the declaring feature's
                // key and join its component list (NAMING.md FM-2).
                tables[i] = tables[p]
                    .iter()
                    .map(|r| naming::FaceRecord {
                        surface: r.surface.reflect(na, off),
                        ..r.clone()
                    })
                    .collect();
                mesh_to_manifold(&m64)?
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
            } => {
                // DAG-level lattice: every instance reuses the operand's
                // cached manifold (kernel translate) and translates its
                // face records — NOT a copy of a post-CSG result mesh.
                let p = pos_of(*node)?;
                let n_inst = (*nx as u64) * (*ny as u64);
                if *nx == 0 || *ny == 0 {
                    return Err(KernelError(format!(
                        "{name}: pattern counts must be >= 1 (got {nx} x {ny})"
                    )));
                }
                if n_inst > 4096 {
                    return Err(KernelError(format!(
                        "{name}: pattern instance count {n_inst} exceeds the 4096 per-node guard"
                    )));
                }
                let offs = [
                    [ux.is_finite(), uy.is_finite(), uz.is_finite()],
                    [vx.is_finite(), vy.is_finite(), vz.is_finite()],
                ];
                if offs.iter().any(|r| r.iter().any(|v| !v)) {
                    return Err(KernelError(format!(
                        "{name}: pattern offset vectors must be finite"
                    )));
                }
                let base = get_solid(graph, &cache, p, "rectpattern")?;
                let u = DVec3::new(*ux, *uy, *uz);
                let v = DVec3::new(*vx, *vy, *vz);
                let mut copies = Vec::with_capacity(n_inst as usize);
                let mut tab = naming::FaceTable::new();
                for i in 0..*nx {
                    for j in 0..*ny {
                        let t = u * i as f64 + v * j as f64;
                        copies.push(base.translate(t.x, t.y, t.z));
                        tab.extend(tables[p].iter().map(|r| naming::FaceRecord {
                            surface: r.surface.translate(t),
                            ..r.clone()
                        }));
                    }
                }
                tables[i] = tab;
                Manifold::batch_union(&copies)
            }
            GeoNode::CircPattern {
                node,
                axis,
                count,
                step_deg,
            } => {
                let p = pos_of(*node)?;
                if *count == 0 || *count > 4096 {
                    return Err(KernelError(format!(
                        "{name}: pattern count must be in 1..=4096 (got {count})"
                    )));
                }
                if !step_deg.is_finite() {
                    return Err(KernelError(format!(
                        "{name}: pattern step angle must be finite"
                    )));
                }
                let (o, d) = resolve_axis(graph, sketches, *axis, &name)?;
                let base = get_solid(graph, &cache, p, "circpattern")?;
                let mut copies = Vec::with_capacity(*count);
                let mut tab = naming::FaceTable::new();
                for k in 0..*count {
                    let theta = (k as f64) * step_deg.to_radians();
                    if k == 0 {
                        copies.push(base.clone());
                        tab.extend(tables[p].iter().cloned());
                        continue;
                    }
                    // Kernel rotation about an arbitrary axis: the
                    // column-major 4x3 affine for T(o) * R * T(-o).
                    let q = glam::DQuat::from_axis_angle(d, theta);
                    let m4 = glam::DMat4::from_translation(o)
                        * glam::DMat4::from_quat(q)
                        * glam::DMat4::from_translation(-o);
                    let c = m4.to_cols_array();
                    copies.push(base.transform(&[
                        c[0], c[1], c[2], c[4], c[5], c[6], c[8], c[9], c[10], c[12], c[13], c[14],
                    ]));
                    tab.extend(tables[p].iter().map(|r| naming::FaceRecord {
                        surface: r.surface.rotate(o, d, theta),
                        ..r.clone()
                    }));
                }
                tables[i] = tab;
                Manifold::batch_union(&copies)
            }
            GeoNode::Component { body, x, y, z } => {
                // M11: a placed component is a rigid translation of its
                // body's cached manifold — the body is evaluated once
                // and shared across every component that places it
                // (BOM quantity rides that sharing).
                let p = pos_of(*body)?;
                let t = DVec3::new(*x, *y, *z);
                tables[i] = tables[p]
                    .iter()
                    .map(|r| FaceRecord {
                        surface: r.surface.translate(t),
                        ..r.clone()
                    })
                    .collect();
                get_solid(graph, &cache, p, "component")?.translate(*x, *y, *z)
            }
            GeoNode::RotComponent {
                body,
                axis,
                deg,
                x,
                y,
                z,
            } => {
                // M11: rotate about a named caxis, then translate
                // (contract order). Same kernel-affine path as the
                // circular pattern's rotated instances.
                let p = pos_of(*body)?;
                if !deg.is_finite() {
                    return Err(KernelError(format!(
                        "{name}: component rotation angle must be finite"
                    )));
                }
                let (o, d) = resolve_axis(graph, sketches, *axis, &name)?;
                let base = get_solid(graph, &cache, p, "rotcomponent")?;
                let q = glam::DQuat::from_axis_angle(d, deg.to_radians());
                let m4 = glam::DMat4::from_translation(o)
                    * glam::DMat4::from_quat(q)
                    * glam::DMat4::from_translation(-o);
                let c = m4.to_cols_array();
                let placed = base.transform(&[
                    c[0], c[1], c[2], c[4], c[5], c[6], c[8], c[9], c[10], c[12], c[13], c[14],
                ]);
                let placed = placed.translate(*x, *y, *z);
                let t = DVec3::new(*x, *y, *z);
                tables[i] = tables[p]
                    .iter()
                    .map(|r| FaceRecord {
                        surface: r.surface.rotate(o, d, deg.to_radians()).translate(t),
                        ..r.clone()
                    })
                    .collect();
                placed
            }
            GeoNode::Placed {
                body,
                x,
                y,
                z,
                rx,
                ry,
                rz,
            } => {
                // M11b: the solved-pose node — rotate about the world
                // origin by the rotation vector (rx, ry, rz degrees),
                // then translate. Same kernel-affine path as
                // rotcomponent; the rotation is axis/angle form of the
                // rotation vector (direction = axis, norm = angle).
                let p = pos_of(*body)?;
                if [x, y, z, rx, ry, rz].iter().any(|v| !v.is_finite()) {
                    return Err(KernelError(format!(
                        "{name}: placed() pose parameters must be finite"
                    )));
                }
                let v = DVec3::new(rx.to_radians(), ry.to_radians(), rz.to_radians());
                let theta = v.length();
                let (k, theta) = if theta > 0.0 {
                    (v / theta, theta)
                } else {
                    (DVec3::X, 0.0)
                };
                let base = get_solid(graph, &cache, p, "placed")?;
                let q = glam::DQuat::from_axis_angle(k, theta);
                let m4 = glam::DMat4::from_translation(DVec3::new(*x, *y, *z))
                    * glam::DMat4::from_quat(q);
                let c = m4.to_cols_array();
                let placed = base.transform(&[
                    c[0], c[1], c[2], c[4], c[5], c[6], c[8], c[9], c[10], c[12], c[13], c[14],
                ]);
                let t = DVec3::new(*x, *y, *z);
                tables[i] = tables[p]
                    .iter()
                    .map(|r| naming::FaceRecord {
                        surface: r.surface.rotate(DVec3::ZERO, k, theta).translate(t),
                        ..r.clone()
                    })
                    .collect();
                placed
            }
            GeoNode::Assembly { parts } => {
                // M11: the assembly solid is the exact kernel union of
                // its placed components — designed overlaps union
                // exactly, never summed (M10 lattice law at assembly
                // level). Face tables merge in declaration order
                // (FM-3 A-first tie-break is assembly-order here).
                if parts.is_empty() {
                    return Err(KernelError(format!("{name}: assembly has no parts")));
                }
                let mut copies = Vec::with_capacity(parts.len());
                let mut tab = naming::FaceTable::new();
                for pid in parts {
                    let p = pos_of(*pid)?;
                    if !graph.features[p].op.is_component() {
                        return Err(KernelError(format!(
                            "{name}: part {:?} is not a component (use component() or rotcomponent())",
                            graph.features[p].name
                        )));
                    }
                    copies.push(get_solid(graph, &cache, p, "assembly")?.clone());
                    tab.extend(tables[p].iter().cloned());
                }
                tables[i] = tab;
                Manifold::batch_union(&copies)
            }
            GeoNode::Union { a, b } => {
                let (pa, pb) = (pos_of(*a)?, pos_of(*b)?);
                tables[i] = merged_table(&tables[pa], &tables[pb]);
                let ca = get_solid(graph, &cache, pa, "union")?;
                let cb = get_solid(graph, &cache, pb, "union")?;
                ca.union(cb)
            }
            GeoNode::Cut { a, b } => {
                let (pa, pb) = (pos_of(*a)?, pos_of(*b)?);
                tables[i] = merged_table(&tables[pa], &tables[pb]);
                let ca = get_solid(graph, &cache, pa, "cut")?;
                let cb = get_solid(graph, &cache, pb, "cut")?;
                ca.difference(cb)
            }
            GeoNode::Intersect { a, b } => {
                let (pa, pb) = (pos_of(*a)?, pos_of(*b)?);
                tables[i] = merged_table(&tables[pa], &tables[pb]);
                let ca = get_solid(graph, &cache, pa, "intersect")?;
                let cb = get_solid(graph, &cache, pb, "intersect")?;
                ca.intersection(cb)
            }
            GeoNode::CPlane { .. } | GeoNode::CAxis { .. } | GeoNode::Joint { .. } => {
                // unreachable: construction geometry and M11 joints are
                // skipped by the guards above the match (M10-A / M11)
                unreachable!("construction/joint features are never evaluated as solids")
            }
        };
        cache[i] = Some(built);
    }
    let root_m = cache[root]
        .as_ref()
        .ok_or_else(|| KernelError("root not evaluated".into()))?;
    let volume_mm3 = root_m.volume();
    let genus = root_m.genus();
    let num_tri = root_m.num_tri();
    let (verts, tris) = kernel_mesh_f64(root_m);
    // M6: re-identify the rebuilt mesh against the declaring face table.
    let faces = naming::name_faces(&verts, &tris, &tables[root]);
    let mesh = display_from_kernel(&verts, &tris);
    if let Err(why) = mesh.closed_manifold_check() {
        // Kernel guarantees manifoldness; if this ever fires we have a
        // conversion bug or corrupted data, not a geometry bug — fail
        // loudly, never ship it. Carry BOTH counts and the sub-check
        // text: equal counts + unpaired edges => the mesh bytes changed
        // between kernel and audit (process memory corruption — this
        // box has documented bad-page-state events); display != kernel
        // tris => conversion bug in display_from_kernel; a specific
        // (a,b) edge => geometry bug. (2026-11-24: the first version
        // dropped `why` and one red run was un-forensicable.)
        return Err(KernelError(format!(
            "internal: kernel output failed closed-manifold check \
             (kernel {num_tri} tris, display {} tris): {why}",
            mesh.triangle_count()
        )));
    }
    // M11: hand back the per-feature cache manifolds too (clones share
    // kernel internals; no geometry is rebuilt).
    let mut solids: std::collections::BTreeMap<FeatureId, Manifold> = Default::default();
    let mut tables_by_id: std::collections::BTreeMap<FeatureId, FaceTable> = Default::default();
    for (p, f) in graph.features.iter().enumerate() {
        if let Some(m) = cache[p].clone() {
            solids.insert(f.id, m);
            tables_by_id.insert(f.id, tables[p].clone());
        }
    }
    Ok(Evaluated {
        root: Solid {
            mesh,
            volume_mm3,
            genus,
            num_tri,
            faces,
            table: tables[root].clone(),
        },
        solids,
        tables: tables_by_id,
    })
}

/// M7: kernel manifold from our own f64 mesh builder (same contract as
/// the internal path: closed-manifold check first, then `from_mesh_f64`).
/// Used by the CAM simulator to build swept-tool solids.
pub fn manifold_from_mesh64(m: &Mesh64) -> Result<Manifold, KernelError> {
    mesh_to_manifold(m)
}

/// M11: wrap a kernel manifold (e.g. the AND of two components) as a
/// `Solid` for display/probing. No face naming: the interference
/// marker names its participants by pair, not by face keys.
pub fn solid_from_manifold(m: &Manifold) -> Solid {
    let (verts, tris) = kernel_mesh_f64(m);
    Solid {
        mesh: display_from_kernel(&verts, &tris),
        volume_mm3: m.volume(),
        genus: m.genus(),
        num_tri: m.num_tri(),
        faces: Vec::new(),
        table: naming::FaceTable::new(),
    }
}

/// M7: rebuild a kernel `Manifold` from an evaluated solid's f32 display
/// mesh (vertices welded bitwise on the way in). The CAM simulator needs
/// the stock as a boolean operand again; the display mesh is exactly the
/// kernel output widened to f32, and CSG-plane coordinates here are
/// f32-exact, so no geometry moves. Deliberate limitation: a mesh that
/// the kernel smoothed differently in f32 would re-manifold differently;
/// the simulator's cross-check gate is what keeps that honest.
pub fn manifold_from_display(mesh: &Mesh) -> Result<Manifold, KernelError> {
    let m64 = Mesh64 {
        positions: mesh
            .positions
            .iter()
            .map(|p| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])])
            .collect(),
        indices: mesh.indices.clone(),
    };
    mesh_to_manifold(&m64)
}

/// Compatibility wrapper for pure-geometry timelines (no sketch nodes).
pub fn evaluate(graph: &Timeline) -> Result<Solid, KernelError> {
    evaluate_with(graph, &[])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn g() -> Timeline {
        Timeline::default()
    }

    #[test]
    fn push_rejects_bad_names_and_forward_refs() {
        let mut gr = g();
        gr.push(
            "a",
            GeoNode::Box {
                w: 1.0,
                h: 1.0,
                d: 1.0,
            },
        )
        .unwrap();
        assert!(
            gr.push(
                "a",
                GeoNode::Box {
                    w: 2.0,
                    h: 1.0,
                    d: 1.0
                }
            )
            .is_err()
        );
        // operand id 5 was never defined -> rejected
        assert!(
            gr.push(
                "b",
                GeoNode::Union {
                    a: FeatureId(5),
                    b: FeatureId(1)
                }
            )
            .is_err()
        );
    }

    #[test]
    fn union_of_disjoint_boxes_sums_volumes() {
        let mut gr = g();
        let a = gr
            .push(
                "a",
                GeoNode::Box {
                    w: 2.0,
                    h: 2.0,
                    d: 2.0,
                },
            )
            .unwrap();
        let m = gr
            .push(
                "m",
                GeoNode::Move {
                    node: a,
                    x: 3.0,
                    y: 0.0,
                    z: 0.0,
                },
            )
            .unwrap();
        gr.push("u", GeoNode::Union { a, b: m }).unwrap();
        let s = evaluate(&gr).unwrap();
        assert!((s.volume_mm3 - 16.0).abs() < 1e-9);
        // manifold's genus for a DISCONNECTED 2-component union is -1
        // (single-shell formula 1 - chi/2 with chi = 4); verified, not a bug.
        assert_eq!(s.genus, -1);
    }

    #[test]
    fn cut_hole_gives_exact_box_minus_prism_volume_and_genus() {
        // plate 30x10x20 with through-bore r=5, h=14 (protrudes both sides)
        let mut gr = g();
        let plate = gr
            .push(
                "plate",
                GeoNode::Box {
                    w: 30.0,
                    h: 10.0,
                    d: 20.0,
                },
            )
            .unwrap();
        let bore = gr
            .push(
                "bore",
                GeoNode::Cylinder {
                    r: 5.0,
                    h: 14.0,
                    segs: 32,
                },
            )
            .unwrap();
        gr.push("part", GeoNode::Cut { a: plate, b: bore }).unwrap();
        let s = evaluate(&gr).unwrap();
        let inscribed = 0.5 * 32.0 * 25.0 * (TAU / 32.0).sin() * 10.0;
        assert!((s.volume_mm3 - (6000.0 - inscribed)).abs() < 1e-9);
        assert_eq!(s.genus, 1, "through-hole must make genus 1");
    }

    const TAU: f64 = std::f64::consts::TAU;

    #[test]
    fn intersect_keeps_common_region() {
        let mut gr = g();
        let a = gr
            .push(
                "a",
                GeoNode::Box {
                    w: 4.0,
                    h: 4.0,
                    d: 4.0,
                },
            )
            .unwrap();
        let b = gr
            .push(
                "b",
                GeoNode::Box {
                    w: 2.0,
                    h: 8.0,
                    d: 2.0,
                },
            )
            .unwrap();
        gr.push("i", GeoNode::Intersect { a, b }).unwrap();
        let s = evaluate(&gr).unwrap();
        assert!(
            (s.volume_mm3 - 16.0).abs() < 1e-9,
            "intersection is 2 x 4 x 2"
        );
    }

    #[test]
    fn dag_sharing_does_not_double_evaluate() {
        // u = union(a, m) where m = move of a: a is referenced twice.
        let mut gr = g();
        let a = gr
            .push(
                "a",
                GeoNode::Box {
                    w: 1.0,
                    h: 1.0,
                    d: 1.0,
                },
            )
            .unwrap();
        let m = gr
            .push(
                "m",
                GeoNode::Move {
                    node: a,
                    x: 2.0,
                    y: 0.0,
                    z: 0.0,
                },
            )
            .unwrap();
        gr.push("u", GeoNode::Union { a, b: m }).unwrap();
        let s = evaluate(&gr).unwrap();
        assert!((s.volume_mm3 - 2.0).abs() < 1e-9);
    }

    /// The M6 face table on a bare primitive: all six box faces must be
    /// named and match their declaring planes (this is the unit that the
    /// cross-rebuild identity tests build on).
    #[test]
    fn box_root_gets_six_named_faces() {
        let mut gr = g();
        gr.push(
            "block",
            GeoNode::Box {
                w: 10.0,
                h: 4.0,
                d: 2.0,
            },
        )
        .unwrap();
        let s = evaluate(&gr).unwrap();
        assert_eq!(s.faces.len(), 6, "box faces: {:?}", keys(&s));
        assert!(s.face("F1:face:+x").is_some());
        assert!(s.face("F1:face:-x").is_some());
        assert!(s.face("F1:face:+y").is_some());
        assert!(s.face("F1:face:-y").is_some());
        assert!(s.face("F1:face:+z").is_some());
        assert!(s.face("F1:face:-z").is_some());
        assert!(!keys(&s).iter().any(|k| k.contains("unmatched")));
    }

    fn keys(s: &Solid) -> Vec<String> {
        s.faces.iter().map(|f| f.key.clone()).collect()
    }

    /// The M3 gate torus (R=0.3, tube=0.06 @1024x1024) through the full
    /// kernel path must pass the closed-manifold audit inside `evaluate`,
    /// and its counts must be exactly the requested tessellation. Locked
    /// 2026-11-24 after one non-reproducible red run (docs/MILESTONES.md,
    /// M3 repair): the audit is deterministic and green 18/18 probe
    /// rounds, so any future fire is real corruption or a real geometry
    /// bug, and the message now says which. M6: every triangle must also
    /// re-identify onto the torus surface record (1 face, 0 unmatched).
    #[test]
    fn torus_gate_resolution_stays_closed_manifold() {
        let mut gr = g();
        gr.push(
            "ring",
            GeoNode::Torus {
                r: 0.3,
                tube: 0.06,
                major_segs: 1024,
                minor_segs: 1024,
            },
        )
        .unwrap();
        let s = evaluate(&gr).expect("gate-resolution torus must stay closed-manifold");
        assert_eq!(s.num_tri, 2 * 1024 * 1024, "kernel tri count == 2*segs^2");
        assert_eq!(
            s.mesh.triangle_count(),
            s.num_tri,
            "display tris must match kernel tris"
        );
        assert_eq!(s.genus, 1);
        assert_eq!(s.faces.len(), 1, "one torus surface: {:?}", keys(&s));
        assert_eq!(s.faces[0].num_tris, s.num_tri);
    }
}
