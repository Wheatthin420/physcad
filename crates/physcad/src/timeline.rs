//! M6: the feature timeline — the ordered model of *what was made, in
//! what order*, with stable identity per feature.
//!
//! This is the creation-history carrier demanded by docs/SURVEY.md §2:
//! face/edge identity across rebuilds is keyed by `FeatureId`, never by
//! traversal order or by the user-visible name. Two consequences typed
//! as data:
//!
//! - **`FeatureId`** (nonzero, monotonic, never reused) survives renames
//!   and mid-timeline insertion. `GeoNode` operands reference features by
//!   `FeatureId`, so cutting `part` after inserting a feature between its
//!   operands still points at the same two solids (M3/M4/M5 positional
//!   operands were the exact renumbering bug this kills).
//! - **Ordering is still data**: `features` is the dependency-ordered
//!   vector (operands must be defined *before* the insertion point —
//!   checked in `push`/`insert_at`), and `root` is the last feature.
//!
//! `.pcm` files may pin ids explicitly (`name@7 = ...`); an unpinned
//! feature gets `next_id` at parse time. Pinned ids are what make the
//! *file* survive an insertion mid-timeline; the editor UI must assign
//! ids at feature-creation time and never renumber (documented failure
//! mode FM-6 in docs/NAMING.md).

use std::collections::BTreeMap;

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
pub struct FeatureId(pub u32);

impl FeatureId {
    /// `F0` is reserved for "unmatched face" bookkeeping in naming; real
    /// ids start at 1, so every real id sorts after it.
    pub const UNKNOWN: FeatureId = FeatureId(0);

    pub fn is_real(self) -> bool {
        self.0 >= 1
    }
}

impl std::fmt::Display for FeatureId {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "F{}", self.0)
    }
}

/// One node of the geometry graph: what kind of feature and which earlier
/// features (by stable id) it consumes. Operands are always features that
/// were defined earlier in the owning `Timeline` (dependency order).
#[derive(Clone, Debug, PartialEq)]
pub enum GeoNode {
    Box {
        w: f64,
        h: f64,
        d: f64,
    },
    Cylinder {
        r: f64,
        h: f64,
        segs: usize,
    },
    Sphere {
        r: f64,
        rings: usize,
        segs: usize,
    },
    /// Torus around +Y: tube of radius `tube` swept along a circle of
    /// radius `r` in the XZ plane (matches `csg`'s cylinder axis).
    Torus {
        r: f64,
        tube: f64,
        major_segs: usize,
        minor_segs: usize,
    },
    /// M5: extrude every closed region of a (solved) sketch along +z
    /// from `offset` to `offset + height`. `profile_segs` = 0 selects
    /// chord-tolerance sampling of arcs; N > 0 forces N segments per
    /// full turn (exact-polyhedral gates). Regions union into one node.
    Extrude {
        sketch: String,
        height: f64,
        offset: f64,
        profile_segs: usize,
    },
    /// M5: revolve every closed region of a (solved) sketch about an
    /// in-plane line ENTITY (`axis`), `angle` radians in (0, 2pi].
    Revolve {
        sketch: String,
        axis: String,
        angle: f64,
        sweep_segs: usize,
        profile_segs: usize,
    },
    Move {
        node: FeatureId,
        x: f64,
        y: f64,
        z: f64,
    },
    Union {
        a: FeatureId,
        b: FeatureId,
    },
    /// `a` minus `b`.
    Cut {
        a: FeatureId,
        b: FeatureId,
    },
    Intersect {
        a: FeatureId,
        b: FeatureId,
    },
    /// M10-A: named construction geometry — an infinite plane, either
    /// from a point + normal or as the vertical plane through a sketch
    /// line/cline (sketch plane lifts to model z=0). A construction
    /// feature carries identity (id, name, `@K` pin, suppression,
    /// consumers) but no solid: it is never the root and never a
    /// boolean operand; mirror/axis-using ops reference it by
    /// `FeatureId`.
    CPlane {
        plane: PlaneDef,
    },
    /// M10-A: named construction geometry — an infinite axis: two model
    /// points, or a sketch line/cline lifted into model space. Consumed
    /// by rotation-lattice ops (M10-C).
    CAxis {
        axis: AxisDef,
    },
    /// M10-B: mirror image of a feature through a named `CPlane`. The
    /// operand's kernel mesh is reflected (determinant-flip transform),
    /// its triangle winding swapped, and the result must pass the
    /// closed-manifold check before the kernel sees it again — the same
    /// audit discipline as the M5 sweep meshes. Face records reflect
    /// analytically, so every patterned/mirrored wall keeps the
    /// ORIGINAL declaring feature's key (with `#k` component suffixes,
    /// NAMING.md FM-2).
    Mirror {
        node: FeatureId,
        plane: FeatureId,
    },
    /// M10-C: rectangular pattern — an `nx` x `ny` translation lattice
    /// of a feature node: instance (i, j) is the operand moved by
    /// `i*u + j*v` (instance (0, 0) is the original). Duplicated at the
    /// DAG level: every instance reuses the operand's cached kernel
    /// manifold and face records (translated), *not* a post-CSG mesh
    /// copy. Instances union (overlap allowed — exact union volume).
    RectPattern {
        node: FeatureId,
        nx: usize,
        ny: usize,
        ux: f64,
        uy: f64,
        uz: f64,
        vx: f64,
        vy: f64,
        vz: f64,
    },
    /// M10-C: circular pattern — `count` copies of a feature rotated
    /// about a named `CAxis` in steps of `step_deg` (instance 0 is the
    /// original). DAG-level duplication like `RectPattern`; overlapping
    /// steps are allowed and union exactly (e.g. 4 x 90 deg crossing
    /// bars -> one exact cross).
    CircPattern {
        node: FeatureId,
        axis: FeatureId,
        count: usize,
        step_deg: f64,
    },
    /// M11: one assembly component — an existing solid (`body`: a
    /// feature-tree body, or even a nested `Assembly` for
    /// sub-assemblies) placed by rigid translation. A component is a
    /// solid; an `Assembly`'s parts list references components by
    /// `FeatureId`, so placement identity is pinned like any feature.
    Component {
        body: FeatureId,
        x: f64,
        y: f64,
        z: f64,
    },
    /// M11: component placement with rotation: rotate the body about a
    /// named `CAxis` by `deg`, then translate by (x, y, z). Order is
    /// part of the contract (rotation first, placement second).
    RotComponent {
        body: FeatureId,
        axis: FeatureId,
        deg: f64,
        x: f64,
        y: f64,
        z: f64,
    },
    /// M11b: full rigid placement — rotate the body about the world
    /// origin by the rotation vector (`rx`, `ry`, `rz`, degrees:
    /// direction = axis, norm = angle), then translate by (x, y, z).
    /// Same contract order as `RotComponent` (rotation first). This is
    /// the data shape a place-from-joint solve writes back: the joint
    /// solver's LM variable vector is exactly (x, y, z, rx, ry, rz),
    /// and no `caxis` can express a general orientation, so the solved
    /// pose needs its own additive node kind (grammar stays
    /// additive: pre-M11b files never contain it).
    Placed {
        body: FeatureId,
        x: f64,
        y: f64,
        z: f64,
        rx: f64,
        ry: f64,
        rz: f64,
    },
    /// M11: the assembly node — an ordered list of component features.
    /// Evaluates to the exact kernel union of its placed components
    /// (overlaps union exactly, never summed — the M10 lattice law at
    /// assembly level); its face table merges part records in
    /// declaration order (A-first FM-3 tie-break, docs/NAMING.md).
    Assembly {
        parts: Vec<FeatureId>,
    },
    /// M11 seam: a joint pinned as DATA. M11b adds the place-from-joint
    /// solver (`joint::solve_joints`): `Fixed` copies the reference
    /// component's placement transform exactly (zero-solver path) and
    /// `CoincidentAxis` drives the LM core (shared with the sketch
    /// solver) on the placed component's 6-DOF pose. The joint records
    /// which features answer to which constraint class, so placement
    /// intent survives files, renames, and suppression guards.
    /// Reference-only like construction geometry: never the root, never
    /// a boolean operand, never evaluated as a solid.
    Joint {
        kind: JointKind,
        a: FeatureId,
        b: FeatureId,
        /// M11b: for solvable mover kinds, the component whose
        /// placement is the solve variable; operand `b` is then
        /// interpreted in that component's body-local space. `None`
        /// (all pre-M11b files) keeps the joint as pure data — the
        /// solver reports that honestly instead of guessing a mover.
        comp: Option<FeatureId>,
        /// M11c: offset operand in mm. `CoincidentPlane`: signed
        /// distance between the planes along the ground normal
        /// (flip-aware: measured with the operand-plane orientation
        /// pinned by the written pose); `Distance`: sphere radius
        /// between the two anchor points; `DistanceAxial`: axial
        /// station of the body anchor along the ground line from the
        /// ground anchor point. Always 0.0 for `Fixed` and
        /// `CoincidentAxis` (pre-M11c files never carry one).
        d: f64,
    },
}

/// M11/M11b/M11c: the joint classes the solver understands. `Fixed`
/// pins the second operand at an exact copy of the first operand's
/// placement transform (everything locked); `CoincidentAxis` makes two
/// named construction axes coincident — direction alignment plus
/// point-on-line distance; M11c adds `CoincidentPlane` (two named
/// construction planes coplanar — normal alignment plus point
/// coincidence along the normal, with a flip-aware offset),
/// `Distance` (the two caxis ANCHOR points at a fixed sphere radius)
/// and `DistanceAxial` (the body anchor pinned at an axial station
/// along the ground line — the slide-killer next to a
/// `CoincidentAxis`). Their DOF bookkeeping lives in `joint.rs`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum JointKind {
    Fixed,
    CoincidentAxis,
    CoincidentPlane,
    Distance,
    DistanceAxial,
}

/// How a `CPlane` is pinned. `SketchCline` resolves to the plane that
/// contains the (solved) cline and the sketch normal — the 3D meaning of
/// "mirror over this centerline" for sketch-plane geometry.
#[derive(Clone, Debug, PartialEq)]
pub enum PlaneDef {
    PointNormal { p: [f64; 3], n: [f64; 3] },
    SketchCline { sketch: String, cline: String },
}

/// How a `CAxis` is pinned; sketch cline endpoints lift to (x, y, 0).
#[derive(Clone, Debug, PartialEq)]
pub enum AxisDef {
    TwoPoints { a: [f64; 3], b: [f64; 3] },
    SketchCline { sketch: String, cline: String },
}

impl GeoNode {
    /// True for construction geometry (M10-A): carries references but no
    /// solid — excluded from root selection and rejected as a boolean
    /// or move operand.
    pub fn is_construction(&self) -> bool {
        matches!(self, GeoNode::CPlane { .. } | GeoNode::CAxis { .. })
    }

    /// True for M11 joints: reference-only data seams (like
    /// construction geometry: id, name, `@K` pin, suppression, and
    /// consumer guards, but never a solid and never an operand of one).
    pub fn is_joint(&self) -> bool {
        matches!(self, GeoNode::Joint { .. })
    }

    /// True for M11 placement nodes: `component` / `rotcomponent` /
    /// `placed` (M11b solved pose).
    pub fn is_component(&self) -> bool {
        matches!(
            self,
            GeoNode::Component { .. } | GeoNode::RotComponent { .. } | GeoNode::Placed { .. }
        )
    }

    /// True for anything a placement or joint may legitimately consume:
    /// a real solid feature (primitive, sweep, boolean, pattern,
    /// component, or nested assembly) — not construction, not a joint.
    pub fn is_solid_operand(&self) -> bool {
        !self.is_construction() && !self.is_joint()
    }
}

/// A feature: identity, user-visible name, and the typed operation.
/// M8: `suppressed` features stay in the timeline (ids, names and
/// references survive) but are skipped by evaluation — the "is it in the
/// model right now?" bit of the creation history.
#[derive(Clone, Debug, PartialEq)]
pub struct Feature {
    pub id: FeatureId,
    pub name: String,
    pub op: GeoNode,
    pub suppressed: bool,
}

/// Ordered feature timeline with stable ids. The `features` vector order
/// *is* the evaluation order; ids are the identity used by face naming
/// and by cross-feature references (`GeoNode` operands).
#[derive(Clone, Debug)]
pub struct Timeline {
    pub features: Vec<Feature>,
    by_name: BTreeMap<String, usize>,
    by_id: BTreeMap<FeatureId, usize>,
    next_id: u32,
}

impl Default for Timeline {
    fn default() -> Self {
        Self {
            features: Vec::new(),
            by_name: BTreeMap::new(),
            by_id: BTreeMap::new(),
            // ids start at F1; F0 is reserved (naming "unmatched")
            next_id: 1,
        }
    }
}

impl Timeline {
    pub fn push(&mut self, name: &str, op: GeoNode) -> Result<FeatureId, String> {
        let id = FeatureId(self.next_id);
        self.insert_with_id(self.features.len(), name, id, op)?;
        Ok(id)
    }

    /// Append a feature whose id is pinned by the file (`name@K`).
    pub fn push_with_id(
        &mut self,
        name: &str,
        id: FeatureId,
        op: GeoNode,
    ) -> Result<usize, String> {
        self.insert_with_id(self.features.len(), name, id, op)
    }

    /// Insert a feature at timeline position `pos` (0..=len). Later
    /// features keep their ids and their relative order — this is the
    /// mid-timeline-edit primitive the milestone is about. Operands must
    /// already exist AND sit before `pos` (dependency order).
    pub fn insert_at(
        &mut self,
        pos: usize,
        name: &str,
        id: Option<FeatureId>,
        op: GeoNode,
    ) -> Result<FeatureId, String> {
        let id = match id {
            Some(id) => id,
            None => FeatureId(self.next_id),
        };
        self.insert_with_id(pos, name, id, op)?;
        Ok(id)
    }

    fn insert_with_id(
        &mut self,
        pos: usize,
        name: &str,
        id: FeatureId,
        op: GeoNode,
    ) -> Result<usize, String> {
        if !id.is_real() {
            return Err(format!(
                "feature id {id} is invalid (ids start at F1; F0 is reserved)"
            ));
        }
        if pos > self.features.len() {
            return Err(format!("insert position {pos} out of range"));
        }
        if self.by_name.contains_key(name) {
            return Err(format!("node {name:?} defined twice"));
        }
        if self.by_id.contains_key(&id) {
            return Err(format!(
                "feature id {id} already used by node {:?}",
                self.features[self.by_id[&id]].name
            ));
        }
        for op_id in Self::operands(&op) {
            match self.by_id.get(&op_id) {
                Some(&p) if p < pos => {}
                Some(_) => {
                    return Err(format!(
                        "node {name} references operand {op_id} at or after its own position"
                    ));
                }
                None => {
                    return Err(format!("node {name} references undefined operand {op_id}"));
                }
            }
        }
        self.features.insert(
            pos,
            Feature {
                id,
                name: name.into(),
                op,
                suppressed: false,
            },
        );
        self.next_id = self.next_id.max(id.0 + 1);
        self.reindex();
        Ok(pos)
    }

    /// Rename a feature *without* touching its id — references and face
    /// keys (which embed ids, not names) are unaffected by construction.
    pub fn rename(&mut self, id: FeatureId, new_name: &str) -> Result<(), String> {
        if self.by_name.contains_key(new_name) {
            return Err(format!("name {new_name:?} already used"));
        }
        let pos = self
            .by_id
            .get(&id)
            .copied()
            .ok_or_else(|| format!("no feature with id {id}"))?;
        self.features[pos].name = new_name.to_string();
        self.reindex();
        Ok(())
    }

    pub fn find(&self, name: &str) -> Option<FeatureId> {
        self.by_name.get(name).map(|&p| self.features[p].id)
    }

    /// M8: positions (in current order) of live features that consume `id`.
    fn consumers_of(&self, id: FeatureId) -> Vec<usize> {
        (0..self.features.len())
            .filter(|&p| {
                let f = &self.features[p];
                !f.suppressed && Self::operands(&f.op).contains(&id)
            })
            .collect()
    }

    /// M8: suppress/unsuppress a feature. Suppression is refused while
    /// some LIVE feature consumes it (the model would evaluate a hole);
    /// the feature's identity, name and references survive either way —
    /// unsuppressing restores it exactly (edit-suppressed workflow).
    pub fn set_suppressed(&mut self, id: FeatureId, on: bool) -> Result<(), String> {
        let pos = self
            .pos_of(id)
            .ok_or_else(|| format!("no feature with id {id}"))?;
        if on && let Some(cp) = self.consumers_of(id).first() {
            return Err(format!(
                "{} is suppressed but live feature {:?} ({}) consumes it",
                self.features[pos].name, self.features[*cp].name, self.features[*cp].id
            ));
        }
        self.features[pos].suppressed = on;
        Ok(())
    }

    /// M8: reorder — move feature `id` to timeline position `new_pos`
    /// (position space of the timeline WITHOUT the moved feature).
    /// Dependency order is enforced both ways: its operands must land
    /// before it, and every live consumer must stay after it. Ids are
    /// untouched by construction.
    pub fn move_to(&mut self, id: FeatureId, new_pos: usize) -> Result<usize, String> {
        let pos = self
            .pos_of(id)
            .ok_or_else(|| format!("no feature with id {id}"))?;
        let feat = self.features.remove(pos);
        let new_pos = new_pos.min(self.features.len());
        // operands must sit before new_pos (positions after removal)
        for op_id in Self::operands(&feat.op) {
            match self.by_id.get(&op_id) {
                Some(&p) if p < new_pos => {}
                Some(_) => {
                    self.features.insert(pos, feat);
                    self.reindex();
                    return Err(format!(
                        "cannot move to {new_pos}: operand {op_id} would land at or after it"
                    ));
                }
                None => {
                    self.features.insert(pos, feat);
                    self.reindex();
                    return Err(format!("operand {op_id} is not defined"));
                }
            }
        }
        // consumers must stay after: recompute their positions post-removal
        let consumers: Vec<usize> = (0..self.features.len())
            .filter(|&p| {
                let f = &self.features[p];
                !f.suppressed && Self::operands(&f.op).contains(&id)
            })
            .collect();
        if let Some(&cp) = consumers.first()
            && cp < new_pos + 1
        {
            self.features.insert(pos, feat);
            self.reindex();
            return Err(format!(
                "cannot move to {new_pos}: live consumer {:?} ({}) would land before it",
                self.features[cp].name, self.features[cp].id
            ));
        }
        self.features.insert(new_pos, feat);
        self.reindex();
        Ok(new_pos)
    }

    /// M8: replace a feature's operation (the "edit" half of
    /// edit-suppressed). Suppression state is untouched; operand rules
    /// are the same as insert (defined + strictly earlier).
    pub fn set_op(&mut self, id: FeatureId, op: GeoNode) -> Result<(), String> {
        let pos = self
            .pos_of(id)
            .ok_or_else(|| format!("no feature with id {id}"))?;
        for op_id in Self::operands(&op) {
            match self.by_id.get(&op_id) {
                Some(&p) if p < pos => {}
                Some(_) => {
                    return Err(format!(
                        "new op for {} references operand {op_id} at or after itself",
                        self.features[pos].name
                    ));
                }
                None => {
                    return Err(format!(
                        "new op for {} references undefined operand {op_id}",
                        self.features[pos].name
                    ));
                }
            }
        }
        self.features[pos].op = op;
        Ok(())
    }

    /// M8: direct-modeling Push/Pull. Takes a M6 face key (`F<id>:<tag>`,
    /// optional `#k` component suffix) and moves that face `delta` mm
    /// along its outward normal by rewriting the OWNING feature's
    /// parameters — ids and names untouched, so every downstream
    /// reference and face key survives the pull (that's the whole point
    /// of the M6 identity model). CSG nodes mint no keys, so pulling a
    /// cut's wall edits the TOOL feature, exactly as direct modelers do.
    ///
    /// v1 semantics (documented deviations): boxes/cylinders are
    /// origin-centered, so cap pulls grow symmetrically (a one-sided
    /// face move would need a placement feature; parked); sketch-profile
    /// walls and revolve caps are rejected with a reason, not silently.
    pub fn push_pull(&mut self, face_key: &str, delta: f64) -> Result<FeatureId, String> {
        if !delta.is_finite() {
            return Err("push/pull delta must be finite".into());
        }
        let (fid_s, tag_full) = face_key
            .split_once(':')
            .ok_or_else(|| format!("face key {face_key:?} must look like F<id>:<tag>"))?;
        let tag = tag_full.split('#').next().unwrap_or(tag_full);
        let fid = match fid_s.trim().strip_prefix('F') {
            Some(n) => n
                .parse::<u32>()
                .map(FeatureId)
                .map_err(|_| format!("bad feature id in face key {face_key:?}"))?,
            None => return Err(format!("face key {face_key:?} must start with F<id>:")),
        };
        let pos = self
            .pos_of(fid)
            .ok_or_else(|| format!("no feature with id {fid}"))?;
        if delta == 0.0 {
            return Ok(fid);
        }
        use GeoNode::*;
        match &mut self.features[pos].op {
            Extrude { height, offset, .. } => match tag {
                "cap:top" => {
                    let h = *height + delta;
                    if h <= 0.0 {
                        return Err(format!("push/pull would collapse extrude height to {h}"));
                    }
                    *height = h;
                }
                "cap:bottom" => {
                    let h = *height + delta;
                    if h <= 0.0 {
                        return Err(format!("push/pull would collapse extrude height to {h}"));
                    }
                    *offset -= delta;
                    *height = h;
                }
                other if other.starts_with("wall:") => {
                    return Err(
                        "profile walls are pushed by editing the sketch, not the extrude".into(),
                    );
                }
                other => return Err(format!("unknown extrude face tag {other:?}")),
            },
            Box { w, h, d } => match tag {
                "face:+x" | "face:-x" => {
                    let v = *w + delta;
                    if v <= 0.0 {
                        return Err(format!("push/pull would collapse width to {v}"));
                    }
                    *w = v;
                }
                "face:+y" | "face:-y" => {
                    let v = *h + delta;
                    if v <= 0.0 {
                        return Err(format!("push/pull would collapse height to {v}"));
                    }
                    *h = v;
                }
                "face:+z" | "face:-z" => {
                    let v = *d + delta;
                    if v <= 0.0 {
                        return Err(format!("push/pull would collapse depth to {v}"));
                    }
                    *d = v;
                }
                other => return Err(format!("unknown box face tag {other:?}")),
            },
            Cylinder { r, h, .. } => match tag {
                "cap:+y" | "cap:-y" => {
                    let v = *h + delta;
                    if v <= 0.0 {
                        return Err(format!("push/pull would collapse cylinder height to {v}"));
                    }
                    *h = v;
                }
                "wall:cyl" => {
                    let v = *r + delta;
                    if v <= 0.0 {
                        return Err(format!("push/pull would collapse cylinder radius to {v}"));
                    }
                    *r = v;
                }
                other => return Err(format!("unknown cylinder face tag {other:?}")),
            },
            Sphere { r, .. } => {
                if tag != "surface" {
                    return Err(format!("unknown sphere face tag {tag:?}"));
                }
                let v = *r + delta;
                if v <= 0.0 {
                    return Err(format!("push/pull would collapse sphere radius to {v}"));
                }
                *r = v;
            }
            Torus { .. } => {
                return Err(
                    "torus push/pull is parked: two radii, which one moves is a design call".into(),
                );
            }
            Revolve { .. } => {
                return Err("revolve caps are angular sweeps; push/pull there is parked".into());
            }
            Move { node, .. } => {
                return Err(format!(
                    "F{fid} is a move; its faces belong to the moved feature (pull F{}:<tag> instead)",
                    node.0
                ));
            }
            Mirror { node, .. } => {
                return Err(format!(
                    "F{fid} is a mirror; its faces belong to the mirrored feature (pull F{}:<tag> instead)",
                    node.0
                ));
            }
            RectPattern { node, .. } | CircPattern { node, .. } => {
                return Err(format!(
                    "F{fid} is a pattern; its faces belong to the patterned feature (pull F{}:<tag> instead)",
                    node.0
                ));
            }
            Component { body, .. } | RotComponent { body, .. } | Placed { body, .. } => {
                return Err(format!(
                    "F{fid} is a placed component; its faces belong to the body feature (pull F{}:<tag> instead)",
                    body.0
                ));
            }
            Assembly { .. } => {
                return Err(format!(
                    "F{fid} is an assembly; boolean faces inherit the declaring feature — pull the component body"
                ));
            }
            Joint { .. } => {
                return Err(format!(
                    "F{fid} is a joint (M11 data seam); it has no faces to push/pull"
                ));
            }
            Union { .. } | Cut { .. } | Intersect { .. } => {
                return Err(format!(
                    "F{fid} is a boolean; boolean faces inherit the tool's key — pull the tool"
                ));
            }
            CPlane { .. } | CAxis { .. } => {
                return Err(format!(
                    "F{fid} is construction geometry; it has no faces to push/pull"
                ));
            }
        }
        Ok(fid)
    }

    /// Timeline position of a feature id.
    pub fn pos_of(&self, id: FeatureId) -> Option<usize> {
        self.by_id.get(&id).copied()
    }

    pub fn id_at(&self, pos: usize) -> Option<FeatureId> {
        self.features.get(pos).map(|f| f.id)
    }

    pub fn feature(&self, id: FeatureId) -> Option<&Feature> {
        self.pos_of(id).map(|p| &self.features[p])
    }

    /// The root solid is the LAST **live solid** feature (M8: suppressed
    /// features are skipped; M10-A: construction features are never
    /// solids, so they never become the root; M11: joints are
    /// reference-only data, likewise never a root; with nothing
    /// suppressed this is the M3 last-feature convention).
    pub fn root(&self) -> Option<FeatureId> {
        self.features
            .iter()
            .rev()
            .find(|f| !f.suppressed && !f.op.is_construction() && !f.op.is_joint())
            .map(|f| f.id)
    }

    pub fn root_pos(&self) -> Option<usize> {
        self.features
            .iter()
            .rposition(|f| !f.suppressed && !f.op.is_construction() && !f.op.is_joint())
    }

    fn operands(op: &GeoNode) -> Vec<FeatureId> {
        match op {
            GeoNode::Move { node, .. } => vec![*node],
            GeoNode::Mirror { node, plane } => vec![*node, *plane],
            GeoNode::RectPattern { node, .. } => vec![*node],
            GeoNode::CircPattern { node, axis, .. } => vec![*node, *axis],
            GeoNode::Union { a, b } | GeoNode::Cut { a, b } | GeoNode::Intersect { a, b } => {
                vec![*a, *b]
            }
            GeoNode::Component { body, .. } => vec![*body],
            GeoNode::RotComponent { body, axis, .. } => vec![*body, *axis],
            GeoNode::Placed { body, .. } => vec![*body],
            GeoNode::Assembly { parts } => parts.clone(),
            GeoNode::Joint { a, b, comp, .. } => {
                let mut v = vec![*a, *b];
                if let Some(c) = comp {
                    v.push(*c);
                }
                v
            }
            _ => vec![],
        }
    }

    fn reindex(&mut self) {
        self.by_name.clear();
        self.by_id.clear();
        for (pos, f) in self.features.iter().enumerate() {
            self.by_name.insert(f.name.clone(), pos);
            self.by_id.insert(f.id, pos);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const B: GeoNode = GeoNode::Box {
        w: 1.0,
        h: 1.0,
        d: 1.0,
    };

    fn timeline() -> Timeline {
        let mut t = Timeline::default();
        t.push("plate", B).unwrap();
        t.push(
            "bore",
            GeoNode::Cylinder {
                r: 1.0,
                h: 2.0,
                segs: 8,
            },
        )
        .unwrap();
        let p = t.find("plate").unwrap();
        let b = t.find("bore").unwrap();
        t.push("part", GeoNode::Cut { a: p, b }).unwrap();
        t
    }

    #[test]
    fn ids_are_sequential_and_reserved_zero_is_rejected() {
        let t = timeline();
        assert_eq!(t.find("plate"), Some(FeatureId(1)));
        assert_eq!(t.find("bore"), Some(FeatureId(2)));
        assert_eq!(t.find("part"), Some(FeatureId(3)));
        let mut u = Timeline::default();
        assert!(u.push_with_id("x", FeatureId(0), B).is_err());
    }

    #[test]
    fn insert_mid_timeline_keeps_later_ids_and_references() {
        let mut t = timeline();
        // Insert a new feature BETWEEN plate/bore and part.
        let id = t
            .insert_at(
                2,
                "notch",
                None,
                GeoNode::Box {
                    w: 2.0,
                    h: 2.0,
                    d: 2.0,
                },
            )
            .unwrap();
        assert_eq!(id, FeatureId(4)); // fresh id, NOT a shift
        assert_eq!(t.find("plate"), Some(FeatureId(1)));
        assert_eq!(t.find("bore"), Some(FeatureId(2)));
        assert_eq!(t.find("part"), Some(FeatureId(3)));
        assert_eq!(t.root(), Some(FeatureId(3))); // root identity stable
        // part's operands still resolve, and they precede it in order.
        let pos = t.pos_of(FeatureId(3)).unwrap();
        if let GeoNode::Cut { a, b } = &t.features[pos].op {
            assert_eq!((*a, *b), (FeatureId(1), FeatureId(2)));
            assert!(t.pos_of(*a).unwrap() < pos && t.pos_of(*b).unwrap() < pos);
        } else {
            panic!("part must stay a cut");
        }
    }

    #[test]
    fn insert_rejects_forward_and_self_operands() {
        let mut t = timeline();
        let p = t.find("plate").unwrap();
        // part (id 3) is at position 2; inserting at 2 a feature that
        // uses it would evaluate an operand before it exists.
        assert!(
            t.insert_at(
                2,
                "bad",
                None,
                GeoNode::Union {
                    a: p,
                    b: FeatureId(3)
                }
            )
            .is_err()
        );
    }

    #[test]
    fn rename_preserves_identity_and_blocks_collisions() {
        let mut t = timeline();
        t.rename(FeatureId(2), "hole").unwrap();
        assert_eq!(t.find("hole"), Some(FeatureId(2)));
        assert_eq!(t.find("bore"), None);
        assert!(t.rename(FeatureId(2), "plate").is_err());
        assert!(t.rename(FeatureId(99), "x").is_err());
    }

    #[test]
    fn pinned_ids_survive_file_order_gaps() {
        let mut t = Timeline::default();
        t.push_with_id(
            "part",
            FeatureId(7),
            GeoNode::Cut {
                a: FeatureId(1),
                b: FeatureId(2),
            },
        )
        .unwrap_err(); // operands not defined yet
        t.push_with_id("plate", FeatureId(1), B).unwrap();
        t.push_with_id("bore", FeatureId(2), B).unwrap();
        t.push_with_id(
            "part",
            FeatureId(7),
            GeoNode::Cut {
                a: FeatureId(1),
                b: FeatureId(2),
            },
        )
        .unwrap();
        assert_eq!(t.root(), Some(FeatureId(7)));
        assert!(t.push("late", B).is_ok_and(|id| id == FeatureId(8)));
        assert!(t.push_with_id("dup", FeatureId(1), B).is_err());
    }

    /// M10-A: construction features carry timeline identity but are not
    /// solids — never root, push_pull rejects them, and suppression of a
    /// live consumer's plane is refused like any other consumed feature.
    #[test]
    fn construction_features_have_identity_but_are_never_solids() {
        let plane = GeoNode::CPlane {
            plane: PlaneDef::PointNormal {
                p: [0.0, 0.0, 0.0],
                n: [1.0, 0.0, 0.0],
            },
        };
        let mut t = Timeline::default();
        t.push("plate", B).unwrap();
        t.push("mid", plane.clone()).unwrap();
        t.push(
            "bore",
            GeoNode::Cylinder {
                r: 1.0,
                h: 2.0,
                segs: 8,
            },
        )
        .unwrap();
        // M10 convention: the construction node sits between solids and
        // takes an id, but root selection skips it AND trailing
        // construction: a cplane defined LAST must not become the model.
        assert_eq!(t.root(), Some(FeatureId(3)));
        t.push("sym", plane).unwrap();
        assert_eq!(t.root(), Some(FeatureId(3)));
        assert_eq!(t.find("sym"), Some(FeatureId(4)));
        // identity ops survive
        t.rename(FeatureId(4), "mirror_sym").unwrap();
        assert!(t.push_pull("F4:face:+x", 1.0).is_err());
        // suppression works but a live consumer would block it (rule is
        // operand-generic; mirrors arrive in M10-B to exercise it for real)
        t.set_suppressed(FeatureId(4), true).unwrap();
        t.set_suppressed(FeatureId(4), false).unwrap();
    }

    /// M10-C: pattern operands are timeline citizens like any others —
    /// an axis defined AFTER the pattern is rejected (dependency order),
    /// and suppressing a live pattern's axis is refused by name.
    #[test]
    fn pattern_operands_follow_dependency_and_consumer_rules() {
        let mut t = Timeline::default();
        let bore = t
            .push(
                "bore",
                GeoNode::Cylinder {
                    r: 1.0,
                    h: 2.0,
                    segs: 8,
                },
            )
            .unwrap();
        // axis not defined yet -> insert must refuse, not renumber
        let e = t.insert_at(
            1,
            "spin",
            None,
            GeoNode::CircPattern {
                node: bore,
                axis: FeatureId(7), // nowhere
                count: 6,
                step_deg: 60.0,
            },
        );
        assert!(e.is_err(), "undefined axis must be rejected: {e:?}");
        let ax = t
            .push(
                "ax",
                GeoNode::CAxis {
                    axis: AxisDef::TwoPoints {
                        a: [0.0, 0.0, 0.0],
                        b: [0.0, 1.0, 0.0],
                    },
                },
            )
            .unwrap();
        t.push(
            "ring",
            GeoNode::CircPattern {
                node: bore,
                axis: ax,
                count: 6,
                step_deg: 60.0,
            },
        )
        .unwrap();
        // live consumer: suppressing the axis is refused and names the pattern
        let e = t
            .set_suppressed(ax, true)
            .expect_err("axis consumed by ring");
        assert!(e.contains("ring"), "{e}");
        assert!(e.contains("F3"), "message carries the consumer id: {e}");
    }

    /// M11: joints are reference-only timeline citizens — ids, pins and
    /// consumer guards apply (suppressing a jointed component while the
    /// joint is live is refused), but a trailing joint never becomes the
    /// root and a joint has nothing to push/pull.
    #[test]
    fn joints_are_identity_data_but_never_solids() {
        let mut t = Timeline::default();
        let bad = t.push(
            "plate",
            GeoNode::Component {
                body: FeatureId(0),
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert!(bad.is_err(), "component body F0 is not defined");
        let plate = bad.unwrap_err();
        assert!(plate.contains("F0"), "{plate}");
        let body = t.push("body", B).unwrap();
        let comp = t
            .push(
                "comp",
                GeoNode::Component {
                    body,
                    x: 5.0,
                    y: 0.0,
                    z: 0.0,
                },
            )
            .unwrap();
        let asm = t
            .push("asm", GeoNode::Assembly { parts: vec![comp] })
            .unwrap();
        assert_eq!(t.root(), Some(asm));
        let j = t
            .push(
                "j1",
                GeoNode::Joint {
                    kind: JointKind::Fixed,
                    a: asm,
                    b: comp,
                    comp: None,
                    d: 0.0,
                },
            )
            .unwrap();
        assert_eq!(t.root(), Some(asm), "trailing joint is not a solid");
        assert!(t.feature(j).unwrap().op.is_joint());
        // consumer guard: the joint consumes asm -> suppressing asm is
        // refused by the joint's name
        let e = t.set_suppressed(asm, true).expect_err("joint consumes asm");
        assert!(e.contains("j1"), "{e}");
        assert!(t.push_pull(&format!("F{}:face:+x", j.0), 1.0).is_err());
        // and the component's faces answer to the BODY, not the placement
        let e = t
            .push_pull(&format!("F{}:face:+x", comp.0), 1.0)
            .unwrap_err();
        assert!(e.contains("placed component"), "{e}");
        assert!(
            e.contains(&format!("F{}", body.0)),
            "directs the pull at the body: {e}"
        );
    }

    /// M11: assembly parts follow dependency order like any operands:
    /// a part defined after the assembly is rejected, never renumbered.
    #[test]
    fn assembly_parts_follow_dependency_order() {
        let mut t = Timeline::default();
        let body = t.push("body", B).unwrap();
        let comp = t
            .push(
                "comp",
                GeoNode::Component {
                    body,
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            )
            .unwrap();
        let e = t.insert_at(
            1,
            "early_asm",
            None,
            GeoNode::Assembly {
                parts: vec![comp, FeatureId(99)],
            },
        );
        assert!(e.is_err(), "part not yet defined / forward ref: {e:?}");
        t.push("asm", GeoNode::Assembly { parts: vec![comp] })
            .unwrap();
        assert_eq!(t.root(), Some(FeatureId(3)));
    }
}
