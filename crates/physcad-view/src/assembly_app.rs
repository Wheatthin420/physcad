//! M12a: the assembly GUI face — component list window + solve wired
//! into the viewer.
//!
//! Layout follows the timeline-window precedent (app.rs M8b): right
//! dock = the component list (BROWSER analog: one row per component in
//! stable `A{id}` key order, columns Key | Body | Placement | Solve
//! state, row pick = single-pick viewport highlight), joints listed
//! under it with the SAME face words the `physcad solve` readout
//! prints (FIXED / SOLVED / WARN / CARRIED / UNSOLVED — verbatim-string
//! law, docs/NAMING.md + M11b/M11c verdicts), bottom strip = model
//! name, Solve / Interference verbs, status readout at the strip's
//! right end.
//!
//! One-path law: Solve calls `physcad::joint::solve_text` (the exact
//! `physcad solve` report body) then `physcad::joint::solve_joints` to
//! apply the solved placements — literally the same two calls the CLI
//! `solve FILE --out` makes, no viewer-side solver. The status line
//! carries convergence + the sha256 of the solve body (the same
//! determinism anchor the CLI verdicts cite) + the face-word counts.
//! Interference runs `physcad::assembly::interference` (the existing
//! engine pairwise kernel AND) and draws the M11 amber AND-collar
//! marker per clashing pair (same documented exaggeration as
//! scene::m11_capture_scene: 1.45x in x/z about the AND centroid,
//! +3 mm y lift; the gate asserts the AND volume itself, not the
//! marker size).
//!
//! State-word mapping (honest, recorded in the M12a verdict):
//! FIXED   = the zero-solver exact states the engine prints as
//!           `fixed(...)` kind rows (COPIED outcome, "exact
//!           placement-transform copy") and grounded components
//!           ("carries no joint: grounded at its written placement");
//! SOLVED  = Outcome::Solved with no warn line;
//! WARN    = Outcome::Solved carrying a WARN fill line (the cell shows
//!           WARN, the full verbatim WARN text sits in the joint list);
//! CARRIED = Outcome::Carried (comp operand named but not a placement
//!           node — carried as data);
//! UNSOLVED= Outcome::Unsolved (placement NOT written back) — also the
//!           honest idle word for movers before the first Solve press.
//!
//! M12b adds the pose editor: pick a placement row -> six numeric
//! fields (x,y,z mm; rx,ry,rz degrees) prefilled from the WRITTEN pose;
//! Apply writes the six fields back as a `placed()` node through the
//! EXISTING timeline edit primitive `Timeline::set_op` (the same
//! primitive `push_pull` and the solver's own write-back use — one
//! mutation path, no viewer-side model surgery) and AUTO RE-SOLVES
//! through the unchanged Solve verb, riding the gated M11c-D re-solve
//! seam (exact-number tracking; an UNSOLVED solve never writes solver
//! placements back; WARN rows carry the engine's verbatim lines).
//! Cancel is a pure no-op on the model (gated). Drag UX and
//! expression input stay resisted.

use std::path::PathBuf;

use egui::Sense;
use glam::Vec3;
use physcad::camera::OrbitCamera;
use physcad::joint::{self, JointRow, JointSolve, Outcome};
use physcad::model::Model;
use physcad::timeline::{FeatureId, GeoNode, JointKind};

use crate::scene::SceneItem;

/// Per-component palettes mirroring the M11b/M11c capture law: the
/// as-written group draws steel/copper/amber/violet, the solved group
/// draws blue/green/cyan/magenta (the capture classification thresholds
/// are the same ones the M11c gate sampled).
pub const IDLE_COLORS: &[[f32; 3]] = &[
    [0.52, 0.55, 0.60], // steel
    [0.80, 0.52, 0.25], // copper
    [0.95, 0.78, 0.15], // amber
    [0.55, 0.30, 0.85], // violet
    [0.30, 0.45, 0.80], // blue (spare, >4 components)
    [0.25, 0.70, 0.35], // green (spare)
];
pub const SOLVED_COLORS: &[[f32; 3]] = &[
    [0.30, 0.45, 0.80], // blue
    [0.25, 0.70, 0.35], // green
    [0.15, 0.75, 0.80], // cyan
    [0.85, 0.25, 0.55], // magenta
    [0.52, 0.55, 0.60], // steel (spare)
    [0.80, 0.52, 0.25], // copper (spare)
];
pub const CLASH_COLOR: [f32; 3] = [0.95, 0.75, 0.10];

/// State priority when a mover answers several joints: the worst
/// honest word wins (a component is UNSOLVED if any of its joints is).
fn state_rank(word: &str) -> u8 {
    match word {
        "UNSOLVED" => 4,
        "CARRIED" => 3,
        "WARN" => 2,
        "SOLVED" => 1,
        _ => 0, // FIXED
    }
}

/// The face word one joint row earns (engine outcome -> GUI word).
fn joint_word(r: &JointRow) -> &'static str {
    if r.kind == JointKind::Fixed {
        return "FIXED";
    }
    match r.outcome {
        Outcome::Solved => {
            if r.warn.is_empty() {
                "SOLVED"
            } else {
                "WARN"
            }
        }
        Outcome::Copied => "FIXED",
        Outcome::Carried => "CARRIED",
        Outcome::Unsolved => "UNSOLVED",
    }
}

/// Which component a joint moves: the comp operand for mover kinds;
/// for `fixed(a, b)` the engine copies a's transform ONTO b, so b is
/// the mover (the M11 demo's fixed(lb1, pa) grounds pa, gated there).
fn joint_mover(r: &JointRow) -> Option<FeatureId> {
    if r.kind == JointKind::Fixed {
        Some(r.b)
    } else {
        r.comp
    }
}

/// Kind words exactly as the solve readout prints them.
pub fn kind_word(kind: JointKind) -> &'static str {
    match kind {
        JointKind::Fixed => "fixed",
        JointKind::CoincidentAxis => "coincident_axis",
        JointKind::CoincidentPlane => "coincident_plane",
        JointKind::Distance => "distance",
        JointKind::DistanceAxial => "distance_axial",
    }
}

/// Joint head text mirroring the solve readout format (same fields:
/// d shown for the distance kinds always, for coincident_plane only
/// when nonzero).
fn joint_head(
    kind: JointKind,
    a: FeatureId,
    b: FeatureId,
    comp: Option<FeatureId>,
    d: f64,
) -> String {
    let kind = kind_word(kind);
    let with_d =
        matches!(kind, "distance" | "distance_axial") || (kind == "coincident_plane" && d != 0.0);
    match comp {
        Some(c) if with_d => format!("{kind}({a}, {b}, A{}, {:.6})", c.0, d),
        Some(c) => format!("{kind}({a}, {b}, A{})", c.0),
        None => format!("{kind}({a}, {b})"),
    }
}

#[derive(Clone, Debug)]
pub struct ComponentRow {
    pub id: FeatureId,
    pub key: String,         // stable `A{id}` (NAMING.md M11)
    pub body: String,        // `B{id} name` (BOM body-definition key)
    pub placement: String,   // "—" | "T" | "R" | "T·R" from the pose params
    pub state: &'static str, // FIXED / SOLVED / WARN / CARRIED / UNSOLVED
    pub warn: String,        // verbatim WARN line(s) joined, for hover
}

#[derive(Clone, Debug)]
pub struct JointFaceRow {
    pub id: FeatureId,
    pub name: String,
    pub head: String,
    pub word: &'static str,
    pub warn: String,
}

pub struct AssemblyApp {
    camera: OrbitCamera,
    pub model: Model,
    pub source: PathBuf,
    pub scene: Vec<SceneItem>,
    /// scene item -> the component it draws (None = clash marker / misc)
    pub comp_of: Vec<Option<FeatureId>>,
    pub visible: Vec<bool>,
    pub comp_rows: Vec<ComponentRow>,
    pub joint_rows: Vec<JointFaceRow>,
    pub selected: Option<FeatureId>,
    pub solved_view: bool,
    pub clash_on: bool,
    pub status: String,
    pub status_err: bool,
    /// the exact `physcad solve` body text from the last Solve press
    pub last_solve_text: Option<String>,
    /// sha256 hex of last_solve_text (the CLI-verdict anchor)
    pub last_sha: Option<String>,
    last_js: Option<JointSolve>,
    /// M12b: pose editor — the picked placement component and its six
    /// fields in `placed()` node units (mm, degrees). Apply writes
    /// through the existing timeline edit primitive (`set_op`) and
    /// auto re-solves; Cancel leaves the model untouched.
    pub edit_target: Option<FeatureId>,
    pub edit_pose: [f64; 6],
}

/// Root assembly parts, id-sorted — the same component order the BOM
/// and interference reports use (id order, never file position).
pub fn component_ids(m: &Model) -> Result<Vec<FeatureId>, String> {
    let rid = m
        .graph
        .root()
        .ok_or_else(|| "model has no solid root".to_string())?;
    let feat = m.graph.feature(rid).ok_or("root feature missing")?;
    let GeoNode::Assembly { parts } = &feat.op else {
        return Err(format!(
            "model root {:?} ({rid}) is not an assembly — end the file with `assembly(...)` over component nodes",
            feat.name
        ));
    };
    let mut ids = parts.clone();
    ids.sort();
    Ok(ids)
}

/// Translated/rotated marker from the placement node's own parameters
/// (rotations lifted through joint::written_pose, so rotcomponent and
/// solved placed poses both read honestly).
fn placement_marker(m: &Model, id: FeatureId) -> String {
    let Some(p) = joint::written_pose(&m.graph, id) else {
        return "?".to_string();
    };
    let t = p[0].abs() > 1e-12 || p[1].abs() > 1e-12 || p[2].abs() > 1e-12;
    let r = p[3].abs() > 1e-12 || p[4].abs() > 1e-12 || p[5].abs() > 1e-12;
    match (t, r) {
        (false, false) => "\u{2014}".to_string(), // —
        (true, false) => "T".to_string(),
        (false, true) => "R".to_string(),
        (true, true) => "T\u{b7}R".to_string(), // T·R
    }
}

/// The body operand of a placement node (None for non-placements) —
/// the pose editor keeps the body and rewrites only the six pose
/// parameters through `set_op`.
fn placement_body(m: &Model, id: FeatureId) -> Option<FeatureId> {
    match &m.graph.feature(id).map(|f| f.op.clone()) {
        Some(GeoNode::Component { body, .. })
        | Some(GeoNode::RotComponent { body, .. })
        | Some(GeoNode::Placed { body, .. }) => Some(*body),
        _ => None,
    }
}

impl AssemblyApp {
    pub fn new(model: Model, source: PathBuf) -> Result<Self, String> {
        let mut app = Self {
            camera: OrbitCamera {
                target: glam::Vec3::new(0.0, 1.0, 0.0),
                ..OrbitCamera::default()
            },
            model,
            source,
            scene: Vec::new(),
            comp_of: Vec::new(),
            visible: Vec::new(),
            comp_rows: Vec::new(),
            joint_rows: Vec::new(),
            selected: None,
            solved_view: false,
            clash_on: false,
            status: "ready".to_string(),
            status_err: false,
            last_solve_text: None,
            last_sha: None,
            last_js: None,
            edit_target: None,
            edit_pose: [0.0; 6],
        };
        app.rebuild_rows();
        app.rebuild_scene()?;
        Ok(app)
    }

    fn set_status(&mut self, msg: impl Into<String>, err: bool) {
        self.status = msg.into();
        self.status_err = err;
    }

    /// Rebuild the list rows. Idle (no Solve yet): grounded/fixed parts
    /// read FIXED, movers read UNSOLVED until the engine answers.
    /// After Solve: words come from the engine's own JointSolve rows.
    fn rebuild_rows(&mut self) {
        let ids = match component_ids(&self.model) {
            Ok(v) => v,
            Err(e) => {
                self.set_status(e, true);
                return;
            }
        };
        let mut states: Vec<&'static str> = vec!["FIXED"; ids.len()];
        let mut warns: Vec<String> = vec![String::new(); ids.len()];
        let mut jrows = Vec::new();
        if let Some(js) = &self.last_js {
            for r in &js.rows {
                let word = joint_word(r);
                let head = joint_head(r.kind, r.a, r.b, r.comp, r.d);
                jrows.push(JointFaceRow {
                    id: r.id,
                    name: r.name.clone(),
                    head,
                    word,
                    warn: r.warn.clone(),
                });
                if let Some(mv) = joint_mover(r)
                    && let Some(k) = ids.iter().position(|c| *c == mv)
                {
                    if state_rank(word) > state_rank(states[k]) {
                        states[k] = word;
                    }
                    if !r.warn.is_empty() && warns[k].is_empty() {
                        warns[k] = r.warn.clone();
                    }
                }
            }
        } else {
            // Idle face words straight off the grammar (no solver run):
            // fixed() movers and unjointed parts are FIXED; every other
            // comp operand is UNSOLVED — its placement has not solved.
            for f in self.model.graph.features.iter() {
                if let GeoNode::Joint {
                    kind,
                    a,
                    b,
                    comp,
                    d,
                } = &f.op
                {
                    let (mv, word) = if *kind == JointKind::Fixed {
                        (*b, "FIXED")
                    } else if let Some(c) = comp {
                        (*c, "UNSOLVED")
                    } else {
                        continue;
                    };
                    if let Some(k) = ids.iter().position(|c| *c == mv)
                        && state_rank(word) > state_rank(states[k])
                    {
                        states[k] = word;
                    }
                    jrows.push(JointFaceRow {
                        id: f.id,
                        name: f.name.clone(),
                        head: joint_head(*kind, *a, *b, *comp, *d),
                        word,
                        warn: String::new(),
                    });
                }
            }
        }
        jrows.sort_by_key(|r| r.id);
        self.joint_rows = jrows;
        self.comp_rows = ids
            .iter()
            .enumerate()
            .map(|(k, id)| {
                let body = match &self.model.graph.feature(*id).map(|f| f.op.clone()) {
                    Some(GeoNode::Component { body, .. })
                    | Some(GeoNode::RotComponent { body, .. })
                    | Some(GeoNode::Placed { body, .. }) => format!(
                        "B{} {}",
                        body.0,
                        self.model
                            .graph
                            .feature(*body)
                            .map(|f| f.name.clone())
                            .unwrap_or_default()
                    ),
                    _ => "?".to_string(),
                };
                ComponentRow {
                    id: *id,
                    key: format!("A{}", id.0),
                    body,
                    placement: placement_marker(&self.model, *id),
                    state: states[k],
                    warn: warns[k].clone(),
                }
            })
            .collect();
    }

    /// Evaluate the assembly through the same DAG path the CLI reports
    /// use (`csg::evaluate_dag_with`), one item per component plus the
    /// amber AND-collar clash markers when Interference is on.
    pub fn rebuild_scene(&mut self) -> Result<(), String> {
        let ids = component_ids(&self.model)?;
        let ev = physcad::csg::evaluate_dag_with(&self.model.graph, &self.model.sketches)
            .map_err(|e| e.0.to_string())?;
        let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
        for p in &ev.root.mesh.positions {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        let span = (hi[0] - lo[0])
            .max(hi[1] - lo[1])
            .max(hi[2] - lo[2])
            .max(1e-6);
        let scale = 4.4 / span;
        let t0 = Vec3::new(
            -(lo[0] + hi[0]) * 0.5 * scale,
            -lo[1] * scale,
            -(lo[2] + hi[2]) * 0.5 * scale,
        );
        let palette = if self.solved_view {
            SOLVED_COLORS
        } else {
            IDLE_COLORS
        };
        let mut items = Vec::new();
        let mut comp_of = Vec::new();
        for (k, id) in ids.iter().enumerate() {
            let m = ev
                .solids
                .get(id)
                .ok_or_else(|| format!("component {id} not evaluated"))?;
            let s = physcad::csg::solid_from_manifold(m);
            items.push(SceneItem {
                name: self
                    .model
                    .graph
                    .feature(*id)
                    .map(|f| f.name.clone())
                    .unwrap_or_default(),
                mesh: s.mesh,
                translation: t0,
                scale,
                color: palette[k % palette.len()],
                info: format!("A{} V {:.3} mm^3", id.0, s.volume_mm3),
            });
            comp_of.push(Some(*id));
        }
        if self.clash_on {
            let clashes =
                physcad::assembly::interference(&self.model).map_err(|e| e.0.to_string())?;
            for c in clashes.iter().filter(|c| c.overlap_mm3 > 0.0) {
                let and = ev
                    .solids
                    .get(&c.a)
                    .zip(ev.solids.get(&c.b))
                    .map(|(a, b)| a.intersection(b))
                    .ok_or_else(|| format!("clash pair {:?}/{:?} missing", c.a, c.b))?;
                // documented M11 visibility exaggeration: 1.45x x/z
                // about the AND centroid + 3 mm y lift (the VOLUME the
                // row names is the exact kernel AND, not the marker's)
                let s0 = physcad::csg::solid_from_manifold(&and);
                let (mut alo, mut ahi) = ([f32::MAX; 3], [f32::MIN; 3]);
                for p in &s0.mesh.positions {
                    for k in 0..3 {
                        alo[k] = alo[k].min(p[k]);
                        ahi[k] = ahi[k].max(p[k]);
                    }
                }
                let c3 = [
                    (alo[0] + ahi[0]) * 0.5,
                    (alo[1] + ahi[1]) * 0.5,
                    (alo[2] + ahi[2]) * 0.5,
                ];
                let (sx, sz) = (1.45f32, 1.45f32);
                let and2 = and.transform(&[
                    f64::from(sx),
                    0.0,
                    0.0,
                    0.0,
                    1.0,
                    0.0,
                    0.0,
                    0.0,
                    f64::from(sz),
                    f64::from(c3[0] - sx * c3[0]),
                    3.0,
                    f64::from(c3[2] - sz * c3[2]),
                ]);
                let marker = physcad::csg::solid_from_manifold(&and2);
                items.push(SceneItem {
                    name: format!(
                        "interference A{} x A{} ({:.3} mm^3)",
                        c.a.0, c.b.0, c.overlap_mm3
                    ),
                    mesh: marker.mesh,
                    translation: t0,
                    scale,
                    color: CLASH_COLOR,
                    info: "kernel AND (marker exaggerated 1.45x x/z, +3 mm y)".to_string(),
                });
                comp_of.push(None);
            }
        }
        self.scene = items;
        self.comp_of = comp_of;
        self.visible = vec![true; self.scene.len()];
        Ok(())
    }

    /// The Solve verb: the SAME two engine calls the CLI `solve`
    /// makes — solve_text (report body, printed by the CLI) then
    /// solve_joints (applied model, written by the CLI `--out`).
    pub fn solve(&mut self) {
        let file = self.source.display().to_string();
        let (text, _report) = match joint::solve_text(&self.model, &file) {
            Ok(v) => v,
            Err(e) => {
                self.set_status(e, true);
                return;
            }
        };
        match joint::solve_joints(&mut self.model) {
            Ok(js) => {
                self.last_js = Some(js.clone());
                self.rebuild_rows();
                let mut counts: std::collections::BTreeMap<&str, usize> =
                    std::collections::BTreeMap::new();
                for r in &self.joint_rows {
                    *counts.entry(r.word).or_default() += 1;
                }
                let summary = ["FIXED", "SOLVED", "WARN", "CARRIED", "UNSOLVED"]
                    .iter()
                    .map(|w| format!("{w} {}", counts.get(w).copied().unwrap_or(0)))
                    .collect::<Vec<_>>()
                    .join(" ");
                let sha = crate::sha256::sha256_hex(text.as_bytes());
                let anchor = format!("sha256 {}..", &sha[..16]);
                if js.all_solved {
                    self.set_status(
                        format!("solve: all joints converged | {anchor} | {summary}"),
                        false,
                    );
                    self.solved_view = true;
                } else {
                    // the CLI's honest failure line, verbatim
                    self.set_status(
                        format!(
                            "solve: {} joint(s) UNSOLVED \u{2014} placements not written back for those movers | {anchor} | {summary}",
                            js.unsolved_count()
                        ),
                        true,
                    );
                }
                self.last_solve_text = Some(text);
                self.last_sha = Some(sha);
                if let Err(e) = self.rebuild_scene() {
                    self.set_status(format!("rebuild failed: {e}"), true);
                }
            }
            Err(e) => self.set_status(e, true),
        }
    }

    /// The Interference verb: the existing engine pairwise AND; each
    /// clashing pair gets the M11 amber AND-collar drawn in the scene.
    pub fn toggle_interference(&mut self) {
        if !self.clash_on {
            let clashes = match physcad::assembly::interference(&self.model) {
                Ok(v) => v,
                Err(e) => {
                    self.set_status(e.0.to_string(), true);
                    return;
                }
            };
            let n = clashes.iter().filter(|c| c.overlap_mm3 > 0.0).count();
            self.clash_on = true;
            self.set_status(
                format!("interferences: {n} of {} pair(s)", clashes.len()),
                n > 0,
            );
        } else {
            self.clash_on = false;
            self.set_status("clash markers hidden", false);
        }
        if let Err(e) = self.rebuild_scene() {
            self.set_status(format!("rebuild failed: {e}"), true);
        }
    }

    /// Single pick: selecting replaces the pick; re-clicking the picked
    /// row clears it.
    pub fn select(&mut self, id: Option<FeatureId>) {
        self.selected = if self.selected == id && id.is_some() {
            None
        } else {
            id
        };
        if let Some(id) = self.selected {
            self.set_status(format!("picked A{}", id.0), false);
        } else {
            self.set_status("pick cleared", false);
        }
    }

    // ---- M12b: the pose editor --------------------------------------

    /// Prefill the six fields from the node's WRITTEN pose without
    /// touching the status line. A `placed` node's fields are its own
    /// parameters (bit-exact round trip); `component`/`rotcomponent`
    /// lift through `joint::written_pose` (radians -> degrees).
    fn prefill_pose(&mut self, id: FeatureId) -> Result<(), String> {
        let p = match &self.model.graph.feature(id).map(|f| f.op.clone()) {
            Some(GeoNode::Placed {
                x,
                y,
                z,
                rx,
                ry,
                rz,
                ..
            }) => [*x, *y, *z, *rx, *ry, *rz],
            _ => {
                let w = joint::written_pose(&self.model.graph, id).ok_or_else(|| {
                    format!("A{} is not a placement node — no pose to edit", id.0)
                })?;
                [
                    w[0],
                    w[1],
                    w[2],
                    w[3].to_degrees(),
                    w[4].to_degrees(),
                    w[5].to_degrees(),
                ]
            }
        };
        self.edit_target = Some(id);
        self.edit_pose = p;
        Ok(())
    }

    /// The list row opens the editor: six fields prefilled from the
    /// written pose, in `placed()` node units (mm, degrees).
    pub fn open_pose_editor(&mut self, id: FeatureId) -> Result<(), String> {
        self.prefill_pose(id)?;
        self.set_status(format!("pose editor open on A{} (mm, deg)", id.0), false);
        Ok(())
    }

    /// Field write: k in 0..=5 is x, y, z (mm), rx, ry, rz (deg).
    pub fn set_pose_field(&mut self, k: usize, v: f64) -> Result<(), String> {
        if self.edit_target.is_none() {
            return Err("pose editor is not open".to_string());
        }
        if k > 5 {
            return Err("pose field index must be 0..=5 (x y z rx ry rz)".to_string());
        }
        if !v.is_finite() {
            return Err(format!("pose field {k} must be a finite number, got {v}"));
        }
        self.edit_pose[k] = v;
        Ok(())
    }

    /// Cancel: the editor closes, the model is NOT touched (gated:
    /// cancel_pose_edit_leaves_the_model_untouched).
    pub fn cancel_pose_edit(&mut self) {
        if self.edit_target.take().is_some() {
            self.edit_pose = [0.0; 6];
            self.set_status("pose edit cancelled \u{2014} model untouched", false);
        }
    }

    /// Apply: write the six fields as a `placed()` node through the
    /// EXISTING timeline edit primitive `Timeline::set_op` — the same
    /// primitive `push_pull` and `joint::solve_joints`' write-back use
    /// (one-path law: no viewer-side mutation) — then auto re-solve
    /// through the same `solve()` verb the Solve button runs (M12b B:
    /// riding the gated M11c-D re-solve seam; an UNSOLVED solve never
    /// writes solver placements back, the engine law mirrored here).
    /// A rejected write leaves the model untouched; on success the
    /// fields re-prefill from the settled written pose.
    pub fn apply_pose_edit(&mut self) -> Result<(), String> {
        let id = self
            .edit_target
            .ok_or_else(|| "pose editor is not open".to_string())?;
        let body = placement_body(&self.model, id)
            .ok_or_else(|| format!("A{} is not a placement node — no pose to edit", id.0))?;
        let [x, y, z, rx, ry, rz] = self.edit_pose;
        // set_op validates operands BEFORE mutating: Err leaves the
        // model byte-identical (gated).
        self.model.graph.set_op(
            id,
            GeoNode::Placed {
                body,
                x,
                y,
                z,
                rx,
                ry,
                rz,
            },
        )?;
        self.solve(); // auto re-solve: the existing Solve verb, unchanged
        if self.edit_target == Some(id) {
            let _ = self.prefill_pose(id); // fields show the settled pose
        }
        Ok(())
    }

    /// Final viewport color for scene item `idx` (selection highlight:
    /// the picked component mixes 50% toward white).
    pub fn item_color(&self, idx: usize) -> [f32; 3] {
        let base = self.scene[idx].color;
        let picked = self
            .selected
            .is_some_and(|s| self.comp_of.get(idx).copied().flatten() == Some(s));
        if picked {
            [
                base[0] + (1.0 - base[0]) * 0.5,
                base[1] + (1.0 - base[1]) * 0.5,
                base[2] + (1.0 - base[2]) * 0.5,
            ]
        } else {
            base
        }
    }
}

impl eframe::App for AssemblyApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        // --- right dock: ASSEMBLY component list + joints ------------
        egui::Panel::right("assembly_browser")
            .default_size(360.0)
            .resizable(true)
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new("ASSEMBLY")
                            .strong()
                            .color(egui::Color32::from_rgb(190, 190, 200)),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            egui::RichText::new(format!("{} COMPONENTS", self.comp_rows.len()))
                                .weak()
                                .small(),
                        );
                    });
                });
                ui.label(
                    egui::RichText::new("Key    Body          Place  Solve")
                        .weak()
                        .monospace()
                        .small(),
                );
                let mut picked: Option<Option<FeatureId>> = None;
                egui::ScrollArea::vertical()
                    .max_height(ui.available_height() * 0.42)
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        for row in &self.comp_rows {
                            let id = row.id;
                            let key = row.key.clone();
                            let body = row.body.clone();
                            let place = row.placement.clone();
                            let warn = row.warn.clone();
                            let is_sel = self.selected == Some(id);
                            // state cell visibility per index (checkbox
                            // state lives in self.visible; find the
                            // scene item for this component)
                            let sidx = self.comp_of.iter().position(|c| *c == Some(id));
                            let mut vis = sidx.map(|i| self.visible[i]).unwrap_or(true);
                            ui.horizontal(|ui| {
                                if ui
                                    .add(
                                        egui::Button::new(egui::RichText::new(&key).monospace())
                                            .selected(is_sel)
                                            .min_size(egui::vec2(40.0, 0.0)),
                                    )
                                    .clicked()
                                {
                                    picked = Some(if is_sel { None } else { Some(id) });
                                }
                                ui.label(egui::RichText::new(body).monospace().small());
                                ui.label(egui::RichText::new(place).monospace().small());
                                let word = row.state;
                                let color = match word {
                                    "UNSOLVED" => egui::Color32::from_rgb(220, 90, 90),
                                    "CARRIED" => egui::Color32::from_rgb(170, 170, 170),
                                    "WARN" => egui::Color32::from_rgb(235, 195, 80),
                                    "SOLVED" => egui::Color32::from_rgb(110, 200, 130),
                                    _ => egui::Color32::from_rgb(140, 170, 230),
                                };
                                let st = ui.label(
                                    egui::RichText::new(word).monospace().small().color(color),
                                );
                                if !warn.is_empty() {
                                    st.on_hover_text(warn);
                                }
                                if let Some(i) = sidx
                                    && ui.checkbox(&mut vis, "").changed()
                                {
                                    self.visible[i] = vis;
                                }
                            });
                        }
                    });
                if let Some(p) = picked {
                    self.selected = p;
                    if let Some(id) = self.selected {
                        self.set_status(format!("picked A{}", id.0), false);
                    }
                }

                ui.separator();
                ui.label(
                    egui::RichText::new("JOINTS")
                        .strong()
                        .color(egui::Color32::from_rgb(190, 190, 200)),
                );
                if self.joint_rows.is_empty() {
                    ui.weak("no joints in this model");
                }
                egui::ScrollArea::vertical()
                    .max_height(ui.available_height() * 0.30)
                    .show(ui, |ui| {
                        for r in &self.joint_rows {
                            let word = r.word;
                            let color = match word {
                                "UNSOLVED" => egui::Color32::from_rgb(220, 90, 90),
                                "CARRIED" => egui::Color32::from_rgb(170, 170, 170),
                                "WARN" => egui::Color32::from_rgb(235, 195, 80),
                                "SOLVED" => egui::Color32::from_rgb(110, 200, 130),
                                _ => egui::Color32::from_rgb(140, 170, 230),
                            };
                            ui.label(
                                egui::RichText::new(format!("J{} {}  [{word}]", r.id.0, r.head))
                                    .monospace()
                                    .small()
                                    .color(color),
                            );
                            if !r.warn.is_empty() {
                                ui.label(egui::RichText::new(&r.warn).weak().small());
                            }
                        }
                    });
                // M12b: the pose editor follows the pick — a placement
                // row opens six fields prefilled from the written pose;
                // picking anything else (or clearing) closes it.
                let want = self
                    .selected
                    .filter(|id| placement_body(&self.model, *id).is_some());
                if want != self.edit_target {
                    if let Some(id) = want {
                        let _ = self.prefill_pose(id);
                    } else {
                        self.edit_target = None;
                    }
                }
                if let Some(id) = self.edit_target {
                    ui.separator();
                    ui.label(
                        egui::RichText::new(format!("POSE A{} (mm, deg)", id.0))
                            .strong()
                            .color(egui::Color32::from_rgb(190, 190, 200)),
                    );
                    let mut pose = self.edit_pose;
                    let mut dirty = false;
                    egui::Grid::new("pose_fields")
                        .num_columns(2)
                        .spacing([8.0, 4.0])
                        .show(ui, |ui| {
                            for (k, label) in ["x", "y", "z", "rx", "ry", "rz"].iter().enumerate() {
                                ui.label(egui::RichText::new(*label).monospace().small());
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut pose[k])
                                            .speed(0.25)
                                            .max_decimals(4),
                                    )
                                    .changed()
                                {
                                    dirty = true;
                                }
                                if k % 2 == 1 {
                                    ui.end_row();
                                }
                            }
                        });
                    if dirty {
                        for (k, v) in pose.iter().enumerate() {
                            let _ = self.set_pose_field(k, *v);
                        }
                    }
                    ui.horizontal(|ui| {
                        if ui.button("Apply pose").clicked()
                            && let Err(e) = self.apply_pose_edit()
                        {
                            self.set_status(format!("pose apply failed: {e}"), true);
                        }
                        if ui.button("Cancel pose edit").clicked() {
                            self.cancel_pose_edit();
                        }
                    });
                }
                ui.with_layout(egui::Layout::bottom_up(egui::Align::LEFT), |ui| {
                    let rt = if self.status_err {
                        egui::RichText::new(&self.status)
                            .color(egui::Color32::from_rgb(220, 90, 90))
                            .small()
                    } else {
                        egui::RichText::new(&self.status).weak().small()
                    };
                    ui.add_space(4.0);
                    ui.label(rt);
                });
            });

        // --- bottom strip: verbs + status ----------------------------
        egui::Panel::bottom("assembly_strip")
            .default_size(40.0)
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new(self.model.name.clone())
                            .color(egui::Color32::from_rgb(80, 160, 255)),
                    );
                    ui.separator();
                    if ui.button("Solve").clicked() {
                        self.solve();
                    }
                    if ui.button("Interference").clicked() {
                        self.toggle_interference();
                    }
                    if ui.button("Save solved .pcm").clicked() {
                        match physcad::model::canonical_pcm(&self.model) {
                            Ok(text) => {
                                let out = self.source.with_extension("solved.pcm");
                                match std::fs::write(&out, text) {
                                    Ok(()) => {
                                        self.set_status(format!("saved {}", out.display()), false)
                                    }
                                    Err(e) => self.set_status(format!("write failed: {e}"), true),
                                }
                            }
                            Err(e) => self.set_status(e, true),
                        }
                    }
                    if ui.button("reset view").clicked() {
                        self.camera = OrbitCamera {
                            target: glam::Vec3::new(0.0, 1.0, 0.0),
                            ..OrbitCamera::default()
                        };
                    }
                    let rt = if self.status_err {
                        egui::RichText::new(&self.status)
                            .color(egui::Color32::from_rgb(220, 90, 90))
                    } else {
                        egui::RichText::new(&self.status).weak()
                    };
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.add_space(6.0);
                        ui.label(rt);
                    });
                });
            });

        // --- viewport -------------------------------------------------
        egui::CentralPanel::default().show(ui, |ui| {
            let rect = ui.available_rect_before_wrap();
            let resp = ui
                .interact(rect, egui::Id::unique("physcad-scene"), Sense::drag())
                .on_hover_cursor(egui::CursorIcon::Grab);
            if resp.dragged() {
                let d = resp.drag_delta();
                self.camera.orbit(d.x, d.y);
            }
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0.0 {
                self.camera.zoom(scroll);
            }
            crate::app::paint_scene_tinted(
                ui,
                rect,
                &self.camera,
                &self.scene,
                &self.visible,
                &|i| {
                    if self.scene[i].color != self.item_color(i) {
                        Some(self.item_color(i))
                    } else {
                        None
                    }
                },
            );
        });
    }
}

pub fn run_assembly(model: Model, source: PathBuf) -> eframe::Result {
    let title = format!("PhysCAD \u{2014} {} (assembly)", model.name);
    let app = match AssemblyApp::new(model, source) {
        Ok(app) => app,
        Err(e) => {
            eprintln!("assembly failed to build: {e}");
            std::process::exit(1);
        }
    };
    let opts = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1180.0, 720.0])
            .with_title(title),
        renderer: eframe::Renderer::Wgpu,
        ..Default::default()
    };
    eframe::run_native("physcad-view", opts, Box::new(move |_| Ok(Box::new(app))))
}
