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

use crate::csg::{self, KernelError};
use crate::model::Model;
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
/// id-ordered, report sorted by (a, b)) ANDed through the kernel.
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
                overlap_mm3: ma.intersection(mb).volume(),
            });
        }
    }
    Ok(out)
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
        out.push_str(&format!(
            "  {:<4} {:<14} qty={:<3} unit={:>12.6} mm^3  line={:>13.6}  [{}]\n",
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
        ));
    }
    let sum: f64 = rows.iter().fold(0.0, |acc, r| acc + r.total_volume_mm3);
    out.push_str(&format!(
        "assembly volume: {:.6} mm^3 (overlap-corrected union; raw component sum {:.6})\n",
        ev.root.volume_mm3, sum
    ));
    Ok(out)
}

/// Deterministic interference text (the `physcad interference` body).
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
    }
    out.push_str(&format!(
        "interferences: {n_clash} of {} pair(s)\n",
        clashes.len()
    ));
    Ok(out)
}
