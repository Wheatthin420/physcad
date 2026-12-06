//! M11b: the place-from-joint solver over the M11 joint data seam.
//!
//! Two solvable joint classes (docs/MODEL_FILE.md M11 grammar):
//!
//! - `fixed(A, B)` — zero-solver path: B's placement becomes an EXACT
//!   copy of A's placement transform (bit-identical parameters for
//!   translation-only references; joints process in `FeatureId` order,
//!   so a chain `fixed(A,B)`, `fixed(B,C)` propagates A's transform).
//! - `coincident_axis(AX, AY, COMP)` — 6-DOF LM solve. The variable
//!   vector is one block (x, y, z, rx, ry, rz) per moved component —
//!   `COMP`'s placement — and each joint contributes six residuals over
//!   its component's block: direction alignment `cross(d_b, d_a)` and
//!   point-on-line distance `cross(p_b - p_a, d_a)` between the ground
//!   axis `AX` (world space) and axis `AY` carried in `COMP`'s
//!   body-local space (transformed by the placement). The numerics run
//!   through the SAME LM core the sketch solver uses
//!   (`sketch::solver::LmSystem` / `solve_lm`: dual-number Jacobians,
//!   damped normal equations, Cholesky, Jacobi rank report) — no new
//!   dependencies, no second solver.
//!
//! Honest under-constraint: a lone coincident-axis joint has rank 4 of
//! 6 — twist about the axis and slide along it are free. The solver
//! reports the DOF (never a silent convergence), and applies a
//! DETERMINISTIC canonical fill: zero net slide of the placement origin
//! along the axis from the written pose (so a "bracket at a distance"
//! keeps its written axial offset) and minimum-twist orientation (the
//! pose becomes the canonical minimum-rotation map of the body axis
//! onto the joint axis, independent of the written roll). Both fills
//! are exact symmetries of the axis-line residuals — the line maps to
//! itself under slide-along and twist-about — so residuals stay at the
//! LM-converged level; they are RE-CHECKED after fill, never assumed.
//! Multi-joint movers with leftover DOF get the honest warning but NO
//! fill (their free direction may belong to no single joint's axis).
//!
//! Determinism law (brief): `SolveOptions` are pinned here (max_iter
//! 200, tol 1e-12, the core's fixed lambda schedule), movers and joints
//! are ordered by `FeatureId`, fills are order-free closed forms, and
//! every float printed by `solve_text` uses fixed formatting — same
//! input file, byte-identical output across runs (gated).
//!
//! Solved poses write back as `GeoNode::Placed` (rotate about the world
//! origin by rotation vector, then translate — the grammar form of a
//! 6-DOF pose), so `physcad solve` composes solve -> interference on
//! the SOLVED placement (scope C) and the capture draws before/after.

use glam::{DQuat, DVec3};

use crate::model::Model;
use crate::sketch::solver::{self, LmSystem, Scalar, SolveOptions, SolveReport};
use crate::timeline::{FeatureId, GeoNode, JointKind, Timeline};

/// Pinned LM options for joint placement (determinism law: never
/// retuned per file; byte-identical solve text gates these indirectly).
pub fn joint_solve_options() -> SolveOptions {
    SolveOptions {
        max_iter: 200,
        tol: 1e-12,
    }
}

/// Fill-stage residual gate: canonical fills are exact line
/// symmetries, so anything past 1e-9 (mm / rad) means a fill bug or a
/// non-coincident LM point — reported in the row, never hidden.
pub const FILL_RESIDUAL_MAX: f64 = 1e-9;

// ---------------------------------------------------------------- poses

/// A component's placement lifted into the solver's 6-DOF form:
/// (x, y, z, rx, ry, rz) with TRANSLATIONS IN mm and ROTATIONS IN
/// RADIANS as a rotation vector (direction = axis, norm = angle). The
/// represented transform is `p' = R p + t` (rotation about the world
/// origin first, then translate — same contract order as
/// `rotcomponent`).
pub type Pose6 = [f64; 6];

/// Read a placement node's pose in 6-DOF form (radians). `None` for
/// non-placement nodes — the solver reports those honestly.
pub fn written_pose(graph: &Timeline, id: FeatureId) -> Option<Pose6> {
    let f = graph.feature(id)?;
    match &f.op {
        GeoNode::Component { x, y, z, .. } => Some([*x, *y, *z, 0.0, 0.0, 0.0]),
        GeoNode::RotComponent {
            axis, deg, x, y, z, ..
        } => {
            // rotate-about-(named line), then translate == rotate about
            // the origin by d*theta, then translate by t + o - R o.
            let (o, d) = crate::csg::resolve_axis(graph, &[], *axis, "joint solver").ok()?;
            let theta = deg.to_radians();
            let q = DQuat::from_axis_angle(d, theta);
            let t = DVec3::new(*x, *y, *z) + o - (q * o);
            Some([t.x, t.y, t.z, d.x * theta, d.y * theta, d.z * theta])
        }
        GeoNode::Placed {
            x,
            y,
            z,
            rx,
            ry,
            rz,
            ..
        } => Some([
            *x,
            *y,
            *z,
            rx.to_radians(),
            ry.to_radians(),
            rz.to_radians(),
        ]),
        _ => None,
    }
}

/// The placement node's body operand (None for non-placement nodes).
fn placement_body(graph: &Timeline, id: FeatureId) -> Option<FeatureId> {
    match &graph.feature(id)?.op {
        GeoNode::Component { body, .. }
        | GeoNode::RotComponent { body, .. }
        | GeoNode::Placed { body, .. } => Some(*body),
        _ => None,
    }
}

/// Rotation vector (radians) -> unit quaternion (identity at zero).
fn pose_quat(p: &Pose6) -> DQuat {
    let v = DVec3::new(p[3], p[4], p[5]);
    let th = v.length();
    if th > 0.0 {
        DQuat::from_axis_angle(v / th, th)
    } else {
        DQuat::IDENTITY
    }
}

/// Pose (mm, radians) -> [x, y, z, rx, ry, rz] node units (mm, degrees).
fn pose_to_degrees(p: &Pose6) -> [f64; 6] {
    [
        p[0],
        p[1],
        p[2],
        p[3].to_degrees(),
        p[4].to_degrees(),
        p[5].to_degrees(),
    ]
}

// ------------------------------------------------------- the LM system

/// One solvable `coincident_axis` joint: ground line (a), body-local
/// axis line (b), and the mover it drives.
#[derive(Clone, Debug)]
struct AxisJoint {
    id: FeatureId,
    name: String,
    comp: FeatureId,
    a_axis_name: String,
    pa: DVec3,
    da: DVec3,
    pb0: DVec3,
    db0: DVec3,
}

/// The dense LM system for all admitted coincident-axis joints (mover
/// blocks concatenated in `FeatureId` order — determinism law).
pub struct AxisSystem {
    joints: Vec<AxisJoint>,
    /// Mover components, ascending id; block k occupies columns
    /// 6k..6k+6.
    movers: Vec<FeatureId>,
}

impl AxisSystem {
    pub fn mover_cols(&self, mover: usize) -> Vec<usize> {
        (0..6).map(|k| mover * 6 + k).collect()
    }
    fn mover_of(&self, comp: FeatureId) -> usize {
        self.movers
            .iter()
            .position(|c| *c == comp)
            .expect("joint mover is in the block list")
    }
}

/// Rodrigues coefficients for rotation vector v: `R x = x*c +
/// (v x x)*s1 + v*(v.x)*s2` with `s1 = sin(t)/t`, `s2 = (1-cos t)/t^2`
/// (t = |v|). Below w = t^2 < 1e-8 the Maclaurin series take over —
/// both branches are restrictions of the same smooth functions, so
/// dual-number derivatives stay consistent across the switch and the
/// value-level difference is < 1e-25 (no kink, no NaN at zero angle).
fn rot_coeffs<S: Scalar>(vx: S, vy: S, vz: S) -> (S, S, S) {
    let w = vx * vx + vy * vy + vz * vz;
    if w.re() < 1e-8 {
        let c = S::from(1.0) - w / S::from(2.0) + (w * w) / S::from(24.0);
        let s1 = S::from(1.0) - w / S::from(6.0) + (w * w) / S::from(120.0);
        let s2 = S::from(0.5) - w / S::from(24.0) + (w * w) / S::from(720.0);
        (c, s1, s2)
    } else {
        let th = (w + S::from(1e-300)).sqrt_v();
        let c = th.cos_v();
        (c, th.sin_v() / th, (S::from(1.0) - c) / w)
    }
}

/// Rodrigues-apply, generic over `Scalar` (values and duals alike).
fn rot_apply<S: Scalar>(v: [S; 3], c: S, s1: S, s2: S, p: [S; 3]) -> [S; 3] {
    let dot = v[0] * p[0] + v[1] * p[1] + v[2] * p[2];
    let cr = [
        v[1] * p[2] - v[2] * p[1],
        v[2] * p[0] - v[0] * p[2],
        v[0] * p[1] - v[1] * p[0],
    ];
    std::array::from_fn(|i| p[i] * c + cr[i] * s1 + v[i] * dot * s2)
}

impl LmSystem for AxisSystem {
    fn n_params(&self) -> usize {
        self.movers.len() * 6
    }
    fn n_terms(&self) -> usize {
        self.joints.len()
    }
    fn term_slots(&self, term: usize) -> Vec<usize> {
        self.mover_cols(self.mover_of(self.joints[term].comp))
    }
    fn term_equations(&self, _term: usize) -> usize {
        6
    }
    fn eval_term<S: Scalar>(&self, term: usize, s: &[S]) -> Vec<S> {
        let j = &self.joints[term];
        let t = [s[0], s[1], s[2]];
        let v = [s[3], s[4], s[5]];
        let (c, s1, s2) = rot_coeffs(v[0], v[1], v[2]);
        let db = rot_apply(v, c, s1, s2, j.db0.to_array().map(S::from));
        let pbw = rot_apply(v, c, s1, s2, j.pb0.to_array().map(S::from));
        let pb = [pbw[0] + t[0], pbw[1] + t[1], pbw[2] + t[2]];
        // direction alignment (rank 2 near alignment — the twist
        // direction is exactly null; reported, never hidden)
        let (dax, day, daz) = (S::from(j.da.x), S::from(j.da.y), S::from(j.da.z));
        let align = [
            db[1] * daz - db[2] * day,
            db[2] * dax - db[0] * daz,
            db[0] * day - db[1] * dax,
        ];
        // point-on-line distance (rank 2 — the slide direction is
        // exactly null; reported, never hidden)
        let q = [
            pb[0] - S::from(j.pa.x),
            pb[1] - S::from(j.pa.y),
            pb[2] - S::from(j.pa.z),
        ];
        let dist = [
            q[1] * daz - q[2] * day,
            q[2] * dax - q[0] * daz,
            q[0] * day - q[1] * dax,
        ];
        [align, dist].concat()
    }
    fn param_labels(&self) -> Vec<String> {
        let mut out = Vec::new();
        for c in &self.movers {
            for k in ["x", "y", "z", "rx", "ry", "rz"] {
                out.push(format!("A{}.{k}", c.0));
            }
        }
        out
    }
    fn term_labels(&self) -> Vec<String> {
        self.joints.iter().map(|j| j.name.clone()).collect()
    }
}

// ------------------------------------------------------------- reports

/// How one joint answered the solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// LM converged on this joint's residuals to within tol.
    Solved,
    /// Exact placement-transform copy (zero-solver path).
    Copied,
    /// Not solvable in M11b shape (no component operand, operands that
    /// are not placement nodes) — carried as data, reported honestly.
    Carried,
    /// LM did not converge: the placement was NOT written back.
    Unsolved,
}

#[derive(Clone, Debug)]
pub struct JointRow {
    pub id: FeatureId,
    pub name: String,
    pub kind: JointKind,
    pub a: FeatureId,
    pub b: FeatureId,
    pub comp: Option<FeatureId>,
    pub outcome: Outcome,
    pub iterations: usize,
    pub max_residual: f64,
    /// Local DOF of the mover's 6-column Jacobian block.
    pub dof: usize,
    pub rank: usize,
    pub warn: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PoseState {
    Grounded,
    Solved,
    Copied,
}

#[derive(Clone, Debug)]
pub struct PlacementRow {
    pub id: FeatureId,
    pub name: String,
    pub state: PoseState,
    /// Final pose in node units (mm, degrees).
    pub pose: [f64; 6],
}

#[derive(Clone, Debug)]
pub struct JointSolve {
    pub rows: Vec<JointRow>,
    pub placements: Vec<PlacementRow>,
    /// Shared-core LM report over ALL admitted coincident-axis joints
    /// (`None` when there are none — fixed-only files need no solver).
    pub lm: Option<SolveReport>,
    /// Max axis residual AFTER canonical fills (re-checked, not assumed).
    pub post_fill_max_residual: f64,
    pub all_solved: bool,
}

impl JointSolve {
    pub fn unsolved_count(&self) -> usize {
        self.rows
            .iter()
            .filter(|r| r.outcome == Outcome::Unsolved)
            .count()
    }
    pub fn carried_count(&self) -> usize {
        self.rows
            .iter()
            .filter(|r| r.outcome == Outcome::Carried)
            .count()
    }
}

/// Canonicalize a rotation vector to norm in (-pi, pi] radians: the
/// transform is EXACTLY the same rotation (axis flips when the angle
/// crosses pi), but the written model shows the shortest
/// representation. LM paths can wind past 2pi on orientation-free
/// joints (a line coincidence never pins twist sign of the mapping);
/// this closed form keeps output honest and stable (determinism law).
fn canonical_rotvec(rv: &mut [f64; 3]) {
    let th = (rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2]).sqrt();
    if th > std::f64::consts::PI {
        let tau = std::f64::consts::TAU;
        let mut thn = th.rem_euclid(tau);
        if thn > std::f64::consts::PI {
            thn -= tau;
        }
        let s = thn / th;
        for c in rv.iter_mut() {
            *c *= s;
        }
    }
}

// ---------------------------------------------------------- canonical fill

/// Minimum-twist rotation carrying unit `from` onto unit `to`
/// (canonical: rotation about `from x to`; identity when equal; 180 deg
/// about the first canonical perpendicular when opposite).
fn min_twist(from: DVec3, to: DVec3) -> DQuat {
    let cr = from.cross(to);
    if cr.length_squared() < 1e-24 {
        if from.dot(to) > 0.0 {
            return DQuat::IDENTITY;
        }
        let k = if from.x.abs() < 0.9 {
            DVec3::X
        } else {
            DVec3::Y
        };
        let axis = from.cross(k).normalize();
        return DQuat::from_axis_angle(axis, std::f64::consts::PI);
    }
    DQuat::from_axis_angle(cr.normalize(), from.dot(to).clamp(-1.0, 1.0).acos())
}

/// Twist angle of orientation `q` relative to `canon` about world unit
/// `axis`, measured on the canonical marker (first of X/Y/Z least
/// aligned with `axis`).
fn twist_about(q: DQuat, canon: DQuat, axis: DVec3) -> f64 {
    let m = [DVec3::X, DVec3::Y, DVec3::Z]
        .into_iter()
        .min_by(|a, b| a.dot(axis).abs().total_cmp(&b.dot(axis).abs()))
        .expect("3 candidates");
    let proj = |v: DVec3| v - axis * v.dot(axis);
    let g1 = proj(q * m);
    let g0 = proj(canon * m);
    g1.cross(g0).dot(axis).atan2(g1.dot(g0))
}

/// The pinned canonical fill for a single-axis-joint mover with free
/// slide/twist: (1) undo net slide of the placement origin along the
/// ground axis from the WRITTEN pose (design distance survives), (2)
/// twist the orientation about the ground axis through the ground
/// point onto the minimum-twist pose (canonical, roll-independent).
/// Both are exact symmetries of the axis-line residuals.
fn canonical_fill(j: &AxisJoint, written: &Pose6, solved: &mut Pose6) {
    let mut t = DVec3::new(solved[0], solved[1], solved[2]);
    let t0 = DVec3::new(written[0], written[1], written[2]);
    // (1) zero net slide along the axis
    t -= j.da * (t - t0).dot(j.da);
    // (2) zero net twist: rotate the pose about the ground line. phi
    // is the signed angle taking the solved marker onto the
    // minimum-twist marker, so the correcting rotation is +phi about
    // the axis (R(axis, phi) g1 = g0).
    let q = pose_quat(solved);
    let phi = twist_about(q, min_twist(j.db0.normalize(), j.da), j.da);
    if phi != 0.0 {
        let qc = DQuat::from_axis_angle(j.da, phi);
        t = j.pa + qc * (t - j.pa);
        let (axis, ang) = (qc * q).to_axis_angle();
        solved[3] = axis.x * ang;
        solved[4] = axis.y * ang;
        solved[5] = axis.z * ang;
    }
    solved[0] = t.x;
    solved[1] = t.y;
    solved[2] = t.z;
}

// ---------------------------------------------------------------- solve

/// Solve every joint in the model IN PLACE: mover placement nodes are
/// rewritten to `Placed`, fixed targets are rewritten to copies of
/// their reference's placement node shape — bodies, ids and names are
/// untouched, so placement identity survives exactly like every
/// M6/M11 rule. Same input model -> same output bits (determinism law).
pub fn solve_joints(m: &mut Model) -> Result<JointSolve, String> {
    // 1. Joints in FeatureId order (never file position beyond identity).
    let mut joint_feats: Vec<(
        FeatureId,
        JointKind,
        FeatureId,
        FeatureId,
        Option<FeatureId>,
    )> = m
        .graph
        .features
        .iter()
        .filter(|f| f.op.is_joint() && !f.suppressed)
        .map(|f| {
            let GeoNode::Joint { kind, a, b, comp } = f.op else {
                unreachable!("is_joint")
            };
            (f.id, kind, a, b, comp)
        })
        .collect();
    joint_feats.sort_by_key(|(id, ..)| *id);

    let mut rows: Vec<JointRow> = Vec::new();
    let mut axis_joints: Vec<AxisJoint> = Vec::new();
    let mut movers: Vec<FeatureId> = Vec::new();

    let row = |id: FeatureId,
               name: String,
               kind: JointKind,
               a: FeatureId,
               b: FeatureId,
               comp: Option<FeatureId>,
               outcome: Outcome,
               warn: String|
     -> JointRow {
        JointRow {
            id,
            name,
            kind,
            a,
            b,
            comp,
            outcome,
            iterations: 0,
            max_residual: 0.0,
            dof: 0,
            rank: 0,
            warn,
        }
    };

    // 2. Admit solvable coincident_axis joints; carry the rest by name.
    for (jid, kind, a, b, comp) in &joint_feats {
        let name = m
            .graph
            .feature(*jid)
            .map(|f| f.name.clone())
            .unwrap_or_default();
        if *kind != JointKind::CoincidentAxis {
            continue; // fixed runs in the zero-solver pass below
        }
        let Some(comp) = comp else {
            rows.push(row(
                *jid,
                name,
                *kind,
                *a,
                *b,
                None,
                Outcome::Carried,
                format!(
                    "coincident_axis({a}, {b}) has no component operand — carried as data (name the component to move as the 3rd operand to solve it)"
                ),
            ));
            continue;
        };
        if written_pose(&m.graph, *comp).is_none() {
            rows.push(row(
                *jid,
                name,
                *kind,
                *a,
                *b,
                Some(*comp),
                Outcome::Carried,
                format!(
                    "coincident_axis operand 3 ({comp}) is not a placement node — carried as data"
                ),
            ));
            continue;
        }
        let (pa, da) = crate::csg::resolve_axis(&m.graph, &m.sketches, *a, "coincident_axis")
            .map_err(|e| format!("joint {jid}: {}", e.0))?;
        let (pb0, db0) = crate::csg::resolve_axis(&m.graph, &m.sketches, *b, "coincident_axis")
            .map_err(|e| format!("joint {jid}: {}", e.0))?;
        if !movers.contains(comp) {
            movers.push(*comp);
        }
        let a_axis_name = m
            .graph
            .feature(*a)
            .map(|f| f.name.clone())
            .unwrap_or_default();
        axis_joints.push(AxisJoint {
            id: *jid,
            name,
            comp: *comp,
            a_axis_name,
            pa,
            da,
            pb0,
            db0,
        });
    }
    movers.sort();
    axis_joints.sort_by_key(|j| j.id);

    // 3. One shared-core LM pass over all admitted joints.
    let opts = joint_solve_options();
    let mut lm: Option<SolveReport> = None;
    let mut post_fill_max_residual = 0.0f64;
    if !axis_joints.is_empty() {
        let sys = AxisSystem {
            joints: axis_joints.clone(),
            movers: movers.clone(),
        };
        let written: Vec<Pose6> = movers
            .iter()
            .map(|c| written_pose(&m.graph, *c).expect("checked when admitted"))
            .collect();
        let mut x: Vec<f64> = written.iter().flatten().copied().collect();
        let rep = solver::solve_lm(&sys, &mut x, &opts);
        let (jac, _) = solver::jacobian_sys(&sys, &x);
        let block_dof: Vec<usize> = (0..sys.movers.len())
            .map(|k| 6 - solver::block_rank(&jac, &sys.mover_cols(k)))
            .collect();

        // per-joint residuals at the LM point (term spans of 6)
        let res = solver::residuals_sys(&sys, &x);
        let joint_ok: Vec<bool> = sys
            .joints
            .iter()
            .enumerate()
            .map(|(t, _)| {
                res[6 * t..6 * t + 6]
                    .iter()
                    .fold(0.0f64, |a, v| a.max(v.abs()))
                    <= opts.tol
            })
            .collect();

        // canonical fill on single-joint movers with block DOF
        for (k, comp) in movers.iter().enumerate() {
            let js: Vec<usize> = (0..sys.joints.len())
                .filter(|&t| sys.joints[t].comp == *comp)
                .collect();
            if !js.iter().all(|&t| joint_ok[t]) {
                continue; // never fill a mover that did not converge
            }
            let pose = &mut x[6 * k..6 * k + 6];
            let mut p: Pose6 = pose.try_into().expect("6 columns");
            if js.len() == 1 && block_dof[k] > 0 {
                canonical_fill(&sys.joints[js[0]], &written[k], &mut p);
            }
            // multi-joint movers with leftover DOF: honest warning in
            // the row, NO fill (the free direction may belong to no
            // single joint's axis)
            pose.copy_from_slice(&p);
        }

        // canonical rotation-vector form for every mover (same
        // transform, shortest representation in the written model)
        for k in 0..movers.len() {
            let mut rv = [x[6 * k + 3], x[6 * k + 4], x[6 * k + 5]];
            canonical_rotvec(&mut rv);
            x[6 * k + 3] = rv[0];
            x[6 * k + 4] = rv[1];
            x[6 * k + 5] = rv[2];
        }

        // re-check residuals after fill (never assume the fill is clean)
        let res_post = solver::residuals_sys(&sys, &x);
        post_fill_max_residual = res_post.iter().fold(0.0f64, |a, v| a.max(v.abs()));

        // write back converged movers
        for (k, comp) in movers.iter().enumerate() {
            let js: Vec<usize> = (0..sys.joints.len())
                .filter(|&t| sys.joints[t].comp == *comp)
                .collect();
            let mover_ok = js.iter().all(|&t| joint_ok[t]);
            if !mover_ok {
                continue; // never write back a half-solved placement
            }
            let pose: Pose6 = x[6 * k..6 * k + 6].try_into().expect("6 columns");
            let body = placement_body(&m.graph, *comp).expect("placement node checked");
            let d = pose_to_degrees(&pose);
            m.graph
                .set_op(
                    *comp,
                    GeoNode::Placed {
                        body,
                        x: d[0],
                        y: d[1],
                        z: d[2],
                        rx: d[3],
                        ry: d[4],
                        rz: d[5],
                    },
                )
                .map_err(|e| format!("joint solve write-back on {comp}: {e}"))?;
        }

        // rows for the coincident joints
        for (t, j) in sys.joints.iter().enumerate() {
            let k = sys.mover_of(j.comp);
            let maxres = res_post[6 * t..6 * t + 6]
                .iter()
                .fold(0.0f64, |a, v| a.max(v.abs()));
            let outcome = if joint_ok[t] {
                Outcome::Solved
            } else {
                Outcome::Unsolved
            };
            let multi = (0..sys.joints.len())
                .filter(|&u| sys.joints[u].comp == j.comp)
                .count()
                > 1;
            let warn = if outcome == Outcome::Solved && block_dof[k] > 0 {
                if multi {
                    format!(
                        "WARN under-constrained: dof={} on A{} — multi-joint mover: canonical fill not applied, LM minimum-norm result stands",
                        block_dof[k], j.comp.0
                    )
                } else {
                    format!(
                        "WARN under-constrained: dof={} — slide along {} and twist about it are free; canonical fill applied: zero net slide from the written placement + minimum-twist orientation",
                        block_dof[k], j.a_axis_name
                    )
                }
            } else if outcome == Outcome::Unsolved {
                rep.message.clone()
            } else {
                String::new()
            };
            rows.push(JointRow {
                id: j.id,
                name: j.name.clone(),
                kind: JointKind::CoincidentAxis,
                a: match joint_feats.iter().find(|(id, ..)| *id == j.id) {
                    Some((_, _, a, _, _)) => *a,
                    None => FeatureId(0),
                },
                b: match joint_feats.iter().find(|(id, ..)| *id == j.id) {
                    Some((_, _, _, b, _)) => *b,
                    None => FeatureId(0),
                },
                comp: Some(j.comp),
                outcome,
                iterations: rep.iterations,
                max_residual: maxres,
                dof: block_dof[k],
                rank: 6 - block_dof[k],
                warn,
            });
        }
        lm = Some(rep);
    }

    // 4. Fixed pass (zero-solver, after LM so chains copy SOLVED poses).
    for (jid, kind, a, b, _comp) in &joint_feats {
        if *kind != JointKind::Fixed {
            continue;
        }
        let name = m
            .graph
            .feature(*jid)
            .map(|f| f.name.clone())
            .unwrap_or_default();
        let (Some(pose_a), Some(body_b)) =
            (written_pose(&m.graph, *a), placement_body(&m.graph, *b))
        else {
            rows.push(row(
                *jid,
                name,
                *kind,
                *a,
                *b,
                None,
                Outcome::Carried,
                format!(
                    "fixed({a}, {b}): both operands must be placement nodes (component / rotcomponent / placed) to copy a transform — carried as data"
                ),
            ));
            continue;
        };
        // Exact copy: rebuild B's node with A's placement shape params
        // (bit-identical doubles; A's body reference is NEVER reused —
        // B keeps its own body).
        let node = match &m.graph.feature(*a).expect("pose_a exists").op {
            GeoNode::Component { x, y, z, .. } => GeoNode::Component {
                body: body_b,
                x: *x,
                y: *y,
                z: *z,
            },
            GeoNode::RotComponent {
                axis, deg, x, y, z, ..
            } => GeoNode::RotComponent {
                body: body_b,
                axis: *axis,
                deg: *deg,
                x: *x,
                y: *y,
                z: *z,
            },
            GeoNode::Placed {
                x,
                y,
                z,
                rx,
                ry,
                rz,
                ..
            } => GeoNode::Placed {
                body: body_b,
                x: *x,
                y: *y,
                z: *z,
                rx: *rx,
                ry: *ry,
                rz: *rz,
            },
            _ => unreachable!("pose_a was Some"),
        };
        let _ = pose_a; // the copy below is param-exact; pose_a only gates admissibility
        m.graph
            .set_op(*b, node)
            .map_err(|e| format!("joint solve copy on {b}: {e}"))?;
        rows.push(JointRow {
            warn: format!("exact placement-transform copy: A{} -> A{}", a.0, b.0),
            ..row(
                *jid,
                name,
                *kind,
                *a,
                *b,
                None,
                Outcome::Copied,
                String::new(),
            )
        });
    }
    rows.sort_by_key(|r| r.id);

    // 5. Placement readout: every placement node, id order.
    let mut placements = Vec::new();
    let mut ids: Vec<FeatureId> = m
        .graph
        .features
        .iter()
        .filter(|f| f.op.is_component())
        .map(|f| f.id)
        .collect();
    ids.sort();
    for id in ids {
        let pose = written_pose(&m.graph, id).expect("placement node");
        let d = pose_to_degrees(&pose);
        let state = if rows
            .iter()
            .any(|r| r.outcome == Outcome::Copied && r.b == id)
        {
            PoseState::Copied
        } else if rows
            .iter()
            .any(|r| r.outcome == Outcome::Solved && r.comp == Some(id))
        {
            PoseState::Solved
        } else {
            PoseState::Grounded
        };
        placements.push(PlacementRow {
            id,
            name: m
                .graph
                .feature(id)
                .map(|f| f.name.clone())
                .unwrap_or_default(),
            state,
            pose: d,
        });
    }

    let all_solved = rows.iter().all(|r| r.outcome != Outcome::Unsolved);
    Ok(JointSolve {
        rows,
        placements,
        lm,
        post_fill_max_residual,
        all_solved,
    })
}

// ---------------------------------------------------------- readout text

/// Deterministic solve readout + post-solve interference (the
/// `physcad solve` body): the solve report on this model, then the
/// M11 interference body re-run ON THE SOLVED PLACEMENT (scope C).
/// Same file -> byte-identical text (gated). Also returns the
/// `JointSolve` so the CLI can set an honest exit code.
pub fn solve_text(m: &Model, file: &str) -> Result<(String, JointSolve), String> {
    let mut sm = m.clone();
    let js = solve_joints(&mut sm)?;
    let opts = joint_solve_options();
    let mut out = String::new();
    out.push_str(&format!("model:        {file}\n"));
    out.push_str(&format!(
        "joints:       {} (lm core: sketch solver, pinned max_iter={} tol={:.1e})\n",
        js.rows.len(),
        opts.max_iter,
        opts.tol
    ));
    out.push_str("solve (place-from-joint):\n");
    for r in &js.rows {
        let kind = match r.kind {
            JointKind::Fixed => "fixed",
            JointKind::CoincidentAxis => "coincident_axis",
        };
        let head = match r.comp {
            Some(c) => format!("{kind}({}, {}, A{})", r.a, r.b, c.0),
            None => format!("{kind}({}, {})", r.a, r.b),
        };
        match r.outcome {
            Outcome::Solved => out.push_str(&format!(
                "  J{} {:<12} {head}: SOLVED iters={} rank={}/6 dof={} max|res|={:.3e}\n",
                r.id.0, r.name, r.iterations, r.rank, r.dof, r.max_residual
            )),
            Outcome::Copied => out.push_str(&format!(
                "  J{} {:<12} {head}: COPIED (zero-solver exact transform copy)\n",
                r.id.0, r.name
            )),
            Outcome::Carried => out.push_str(&format!(
                "  J{} {:<12} {head}: CARRIED as data\n",
                r.id.0, r.name
            )),
            Outcome::Unsolved => out.push_str(&format!(
                "  J{} {:<12} {head}: UNSOLVED max|res|={:.3e} (placement NOT written back)\n",
                r.id.0, r.name, r.max_residual
            )),
        }
        if !r.warn.is_empty() {
            out.push_str(&format!("    {}\n", r.warn));
        }
    }
    out.push_str("placements after solve (mm, deg):\n");
    for p in &js.placements {
        let state = match p.state {
            PoseState::Grounded => "grounded",
            PoseState::Solved => "solved",
            PoseState::Copied => "copied",
        };
        out.push_str(&format!(
            "  A{} {:<12} x={:>10.6} y={:>10.6} z={:>10.6} rx={:>9.6} ry={:>9.6} rz={:>9.6}  [{state}]\n",
            p.id.0, p.name, p.pose[0], p.pose[1], p.pose[2], p.pose[3], p.pose[4], p.pose[5]
        ));
    }
    if let Some(rep) = &js.lm {
        out.push_str(&format!("lm core report: {rep}\n"));
        if rep.dof > 0 {
            out.push_str(&format!(
                "fill re-check: max|res| after canonical fill {:.3e} (fill gate {:.1e})\n",
                js.post_fill_max_residual, FILL_RESIDUAL_MAX
            ));
        }
    }
    // scope C: interference on the SOLVED placement, same law as the
    // `physcad interference` verb (AND marker + nonzero volume on clash).
    let solved = js
        .rows
        .iter()
        .any(|r| matches!(r.outcome, Outcome::Solved | Outcome::Copied));
    out.push_str(&format!(
        "interference: run on {} placement\n",
        if solved {
            "the SOLVED"
        } else {
            "the AS-WRITTEN (nothing to solve)"
        }
    ));
    out.push_str(&crate::assembly::interference_text(&sm, file)?);
    Ok((out, js))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The generic Rodrigues path (used for residuals and dual
    /// Jacobians) must agree with the DQuat path (used for kernel
    /// transforms) — the solver's math and the kernel's math are one
    /// rotation, verified at small, medium and large angles.
    #[test]
    fn rodrigues_coeffs_match_dquat_across_angles() {
        let cases = [
            [0.0f64, 0.0, 0.0],
            [1e-6, 0.0, 0.0],
            [0.3, 0.0, -0.2],
            [0.0, std::f64::consts::PI * 0.9, 0.0],
            [-1.2, 2.1, 0.4],
        ];
        for v in cases {
            let (c, s1, s2) = rot_coeffs(v[0], v[1], v[2]);
            for p in [[1.0f64, 0.0, 0.0], [0.0, 1.0, 0.0], [0.3, -0.7, 2.0]] {
                let r = rot_apply(v, c, s1, s2, p);
                let q = pose_quat(&[0.0, 0.0, 0.0, v[0], v[1], v[2]]);
                let rq = q * DVec3::from_array(p);
                for k in 0..3 {
                    assert!(
                        (r[k] - rq.to_array()[k]).abs() < 1e-12,
                        "v={v:?} p={p:?} k={k}: rodrigues {r:?} vs quat {rq:?}"
                    );
                }
            }
        }
    }

    /// canonical_rotvec changes the PRINTED parameters but never the
    /// transform (and lands the norm in (-pi, pi]).
    #[test]
    fn canonical_rotvec_preserves_the_transform() {
        let mut rv = [0.0f64, 630f64.to_radians(), 0.0];
        let q0 = pose_quat(&[0.0, 0.0, 0.0, rv[0], rv[1], rv[2]]);
        canonical_rotvec(&mut rv);
        let q1 = pose_quat(&[0.0, 0.0, 0.0, rv[0], rv[1], rv[2]]);
        assert!(
            (rv[1] - (-90f64).to_radians()).abs() < 1e-12,
            "630 deg -> -90 deg"
        );
        for p in [[1.0f64, 2.0, 3.0], [-4.0, 0.5, 0.0]] {
            let a = q0 * DVec3::from_array(p);
            let b = q1 * DVec3::from_array(p);
            for k in 0..3 {
                assert!((a.to_array()[k] - b.to_array()[k]).abs() < 1e-12);
            }
        }
    }
}
