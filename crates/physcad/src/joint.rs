//! M11b/M11c: the place-from-joint solver over the M11 joint data seam.
//!
//! Solvable joint classes (docs/MODEL_FILE.md M11 grammar):
//!
//! - `fixed(A, B)` — zero-solver path: B's placement becomes an EXACT
//!   copy of A's placement transform (bit-identical parameters for
//!   translation-only references; joints process in `FeatureId` order,
//!   so a chain `fixed(A,B)`, `fixed(B,C)` propagates A's transform).
//! - `coincident_axis(AX, AY, COMP)` — 6-DOF LM. The variable
//!   vector is one block (x, y, z, rx, ry, rz) per moved component —
//!   `COMP`'s placement — and each joint contributes six residuals over
//!   its component's block: direction alignment `cross(d_b, d_a)` and
//!   point-on-line distance `cross(p_b - p_a, d_a)` between the ground
//!   axis `AX` (world space) and axis `AY` carried in `COMP`'s
//!   body-local space (transformed by the placement).
//! - M11c `coincident_plane(PLA, PLB, COMP[, OFF])` — four residuals:
//!   normal alignment `cross(n_b, n_a)` (rank 2) plus coplanarity
//!   `dot(p_b - p_a, n_a) - flip*OFF` (rank 1): the mover keeps three
//!   free directions (slide inside the plane, twist about the normal).
//!   The mate is FLIP-AWARE: the operand plane orientation is pinned
//!   at admission from the WRITTEN pose (`flip = sign(dot(R_w n_b0,
//!   n_a))`, ±1), so the offset is measured with the operand facing
//!   the way it was modeled and a solve never flips a plane mid-run.
//! - M11c `distance(AX_A, AX_B, COMP, D)` — one residual: the caxis
//!   ANCHOR point of `AX_A` (world) and the anchor of `AX_B` carried
//!   in the body-local space sit at sphere radius `D`
//!   (`|p_b - p_a| - D`); five directions stay free.
//! - M11c `distance_axial(L, AX_B, COMP, D)` — one residual: the body
//!   anchor sits at axial station `D` along the ground line `L` from
//!   its anchor (`dot(p_b - p_a, d_L) - D`). Paired with a
//!   `coincident_axis` over the same line it KILLS the slide DOF that
//!   M11b could only canonically fill.
//!
//! THE LM IS THE SKETCH SOLVER'S: every class above runs through the
//! SAME core (`sketch::solver::LmSystem` / `solve_lm`: dual-number
//! Jacobians, damped normal equations, Cholesky, Jacobi rank report).
//! One dense `PlacementSystem` holds ALL admitted joints as
//! heterogeneous terms (6/4/1/1 equations each) over the shared
//! per-mover 6-DOF blocks — no second numerics implementation.
//!
//! Exact where exact exists (M11c brief): a mover with exactly ONE
//! M11c joint whose written pose is axis-aligned at `to_bits` level
//! (zero written rotation, axis-unit normals/directions) gets its
//! hand-closed-form pose as the LM WARM START — the core's initial
//! residual check then short-circuits without a step, so the exact
//! bits flow through to write-back (gated at `f64::to_bits`). LM runs
//! for everything else, and its converged points must reproduce the
//! hand-computed anchors to 1e-8 (gated).
//!
//! Honest under-constraint: every joint class has free directions
//! (axis: slide+twist; plane: in-plane slide + twist; distance/
//! axial: four more). The solver reports the DOF (never a silent
//! convergence), and applies a DETERMINISTIC canonical fill on
//! single-joint movers: axis — zero net slide + minimum twist
//! (M11b); plane — zero net IN-PLANE slide from the written pose +
//! minimum twist about the ground normal (with the pinned flip);
//! distance/axial — written orientation restored about the pinned
//! point (any rotation about the body anchor leaves the point fixed,
//! an exact residual symmetry; the LM minimum-norm position stands).
//! All fills are exact symmetries of their residuals and are
//! RE-CHECKED after fill, never assumed. Multi-joint movers get a
//! fill ONLY under the narrow M11c shared-datum law — one
//! `coincident_axis` over line L plus `distance_axial` station
//! joint(s) over the SAME L, where twist about L is an exact symmetry
//! of the whole residual set (minimum-twist orientation, no slide:
//! the station is a real constraint). Any other multi-joint mover
//! with leftover DOF gets the honest warning but NO fill (its free
//! direction may belong to no single joint's datum).
//!
//! Determinism law (brief): `SolveOptions` are pinned here (max_iter
//! 200, tol 1e-12, the core's fixed lambda schedule), movers and joints
//! are ordered by `FeatureId`, fills and exact seeds are order-free
//! closed forms, and every float printed by `solve_text` uses fixed
//! formatting — same input file, byte-identical output across runs
//! (gated).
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

/// Fill-stage residual gate: canonical fills are exact line/plane/
/// point symmetries, so anything past 1e-9 (mm / rad) means a fill bug
/// or a non-coincident LM point — reported in the row, never hidden.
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

/// One solvable M11c `coincident_plane` joint: ground plane (pa, na)
/// world-fixed, operand plane (pb0, nb0) in the mover's body-local
/// space, signed offset along the ground normal, and the flip pinned
/// at admission from the WRITTEN pose (+1 operand faces +normal):
/// the coplanarity residual is `dot(p_b - p_a, n_a) - flip*offset`,
/// so the solve keeps the modeled facing and never flips mid-run.
#[derive(Clone, Debug)]
struct PlaneJoint {
    id: FeatureId,
    name: String,
    comp: FeatureId,
    a_plane_name: String,
    pa: DVec3,
    na: DVec3,
    pb0: DVec3,
    nb0: DVec3,
    offset: f64,
    flip: f64,
}

/// One solvable M11c `distance` joint: sphere over the two caxis
/// anchors (`|p_b - p_a| = radius`). Anchor = a caxis' first pinned
/// point; `AX_B`'s anchor rides in the mover's body-local space.
#[derive(Clone, Debug)]
struct DistanceJoint {
    id: FeatureId,
    name: String,
    comp: FeatureId,
    a_name: String,
    pa: DVec3,
    pb0: DVec3,
    radius: f64,
}

/// One solvable M11c `distance_axial` joint: the body anchor pinned
/// at axial station `axial` along the ground line (`dot(p_b - p_a,
/// d_a) = axial`): the complement of a coincident_axis joint's point-
/// on-line block, so together they pin the line AND the station.
#[derive(Clone, Debug)]
struct AxialJoint {
    id: FeatureId,
    name: String,
    comp: FeatureId,
    a_name: String,
    pa: DVec3,
    da: DVec3,
    pb0: DVec3,
    axial: f64,
}

/// A joint term admitted into the shared placement system.
#[derive(Clone, Debug)]
enum JointTerm {
    Axis(AxisJoint),
    Plane(PlaneJoint),
    Point(DistanceJoint),
    Axial(AxialJoint),
}

impl JointTerm {
    fn id(&self) -> FeatureId {
        match self {
            JointTerm::Axis(j) => j.id,
            JointTerm::Plane(j) => j.id,
            JointTerm::Point(j) => j.id,
            JointTerm::Axial(j) => j.id,
        }
    }
    fn name(&self) -> &str {
        match self {
            JointTerm::Axis(j) => &j.name,
            JointTerm::Plane(j) => &j.name,
            JointTerm::Point(j) => &j.name,
            JointTerm::Axial(j) => &j.name,
        }
    }
    fn comp(&self) -> FeatureId {
        match self {
            JointTerm::Axis(j) => j.comp,
            JointTerm::Plane(j) => j.comp,
            JointTerm::Point(j) => j.comp,
            JointTerm::Axial(j) => j.comp,
        }
    }
    fn kind(&self) -> JointKind {
        match self {
            JointTerm::Axis(_) => JointKind::CoincidentAxis,
            JointTerm::Plane(_) => JointKind::CoincidentPlane,
            JointTerm::Point(_) => JointKind::Distance,
            JointTerm::Axial(_) => JointKind::DistanceAxial,
        }
    }
    fn n_eq(&self) -> usize {
        match self {
            JointTerm::Axis(_) => 6,
            JointTerm::Plane(_) => 4,
            JointTerm::Point(_) | JointTerm::Axial(_) => 1,
        }
    }
}

/// The dense LM system for ALL admitted joints (mover blocks
/// concatenated in `FeatureId` order — determinism law). Terms carry
/// different equation counts (6/4/1/1); the core walks them with
/// `term_equations`.
pub struct PlacementSystem {
    terms: Vec<JointTerm>,
    /// Mover components, ascending id; block k occupies columns
    /// 6k..6k+6.
    movers: Vec<FeatureId>,
}

impl PlacementSystem {
    pub fn mover_cols(&self, mover: usize) -> Vec<usize> {
        (0..6).map(|k| mover * 6 + k).collect()
    }
    fn mover_of(&self, comp: FeatureId) -> usize {
        self.movers
            .iter()
            .position(|c| *c == comp)
            .expect("joint mover is in the block list")
    }
    /// First residual row index of term `t` (variable equation spans).
    fn term_row_start(&self, t: usize) -> usize {
        (0..t).map(|u| self.terms[u].n_eq()).sum()
    }
    /// Residual slice of term `t` inside a full residual vector.
    fn term_res<'a>(&self, res: &'a [f64], t: usize) -> &'a [f64] {
        let s = self.term_row_start(t);
        &res[s..s + self.terms[t].n_eq()]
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

/// Body-local point `p0` mapped by the mover pose block `s` =
/// (t, v): `R(v) p0 + t`. (Value identity of the M11b axis path's
/// inline `pbw + t`, reused by the M11c point-carrying terms.)
fn mapped_point<S: Scalar>(t: [S; 3], v: [S; 3], p0: DVec3) -> [S; 3] {
    let (c, s1, s2) = rot_coeffs(v[0], v[1], v[2]);
    let w = rot_apply(v, c, s1, s2, p0.to_array().map(S::from));
    [w[0] + t[0], w[1] + t[1], w[2] + t[2]]
}

impl LmSystem for PlacementSystem {
    fn n_params(&self) -> usize {
        self.movers.len() * 6
    }
    fn n_terms(&self) -> usize {
        self.terms.len()
    }
    fn term_slots(&self, term: usize) -> Vec<usize> {
        self.mover_cols(self.mover_of(self.terms[term].comp()))
    }
    fn term_equations(&self, term: usize) -> usize {
        self.terms[term].n_eq()
    }
    fn eval_term<S: Scalar>(&self, term: usize, s: &[S]) -> Vec<S> {
        let t = [s[0], s[1], s[2]];
        let v = [s[3], s[4], s[5]];
        match &self.terms[term] {
            JointTerm::Axis(j) => {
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
            JointTerm::Plane(j) => {
                let (c, s1, s2) = rot_coeffs(v[0], v[1], v[2]);
                let nb = rot_apply(v, c, s1, s2, j.nb0.to_array().map(S::from));
                let pbw = rot_apply(v, c, s1, s2, j.pb0.to_array().map(S::from));
                let pb = [pbw[0] + t[0], pbw[1] + t[1], pbw[2] + t[2]];
                // normal alignment (rank 2 — twist about the normal is
                // exactly null; reported, never hidden)
                let (nax, nay, naz) = (S::from(j.na.x), S::from(j.na.y), S::from(j.na.z));
                let align = [
                    nb[1] * naz - nb[2] * nay,
                    nb[2] * nax - nb[0] * naz,
                    nb[0] * nay - nb[1] * nax,
                ];
                // coplanarity along the normal, offset measured with the
                // flip pinned at admission (never mid-solve)
                let coplanar = (pb[0] - S::from(j.pa.x)) * nax
                    + (pb[1] - S::from(j.pa.y)) * nay
                    + (pb[2] - S::from(j.pa.z)) * naz
                    - S::from(j.flip * j.offset);
                let mut out = align.to_vec();
                out.push(coplanar);
                out
            }
            JointTerm::Point(j) => {
                let pb = mapped_point(t, v, j.pb0);
                let q = [
                    pb[0] - S::from(j.pa.x),
                    pb[1] - S::from(j.pa.y),
                    pb[2] - S::from(j.pa.z),
                ];
                // |q| - radius (1e-300 floor keeps Dual sqrt differentiable
                // at a degenerate zero lever; biases f64 by < 1e-150)
                let len = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + S::from(1e-300)).sqrt_v();
                vec![len - S::from(j.radius)]
            }
            JointTerm::Axial(j) => {
                let pb = mapped_point(t, v, j.pb0);
                let q = [
                    pb[0] - S::from(j.pa.x),
                    pb[1] - S::from(j.pa.y),
                    pb[2] - S::from(j.pa.z),
                ];
                let d = S::from(j.da.x) * q[0] + S::from(j.da.y) * q[1] + S::from(j.da.z) * q[2];
                vec![d - S::from(j.axial)]
            }
        }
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
        self.terms.iter().map(|j| j.name().to_string()).collect()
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
    /// Not solvable in the current shape (no component operand, operands that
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
    /// Offset operand (mm) for the M11c kinds; 0.0 for the others.
    pub d: f64,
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
    /// Shared-core LM report over ALL admitted joints (`None` when
    /// there are none — fixed-only files need no solver).
    pub lm: Option<SolveReport>,
    /// Max residual (all admitted joints) AFTER canonical fills
    /// (re-checked, not assumed).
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

/// M11c fill for a single-plane-joint mover with free slide/twist:
/// (1) undo net IN-PLANE slide of the placement origin from the
/// WRITTEN pose (the written in-plane position survives; the normal
/// coordinate is the constraint), (2) twist the orientation about the
/// ground normal through the ground point onto the minimum-twist pose
/// carrying `nb0` onto `flip * na` (canonical, respects the pinned
/// flip). Both are exact symmetries of the plane residuals: in-plane
/// translation leaves alignment and coplanarity alone, rotation about
/// the normal maps the plane to itself.
fn plane_fill(j: &PlaneJoint, written: &Pose6, solved: &mut Pose6) {
    let mut t = DVec3::new(solved[0], solved[1], solved[2]);
    let t0 = DVec3::new(written[0], written[1], written[2]);
    // (1) zero net in-plane slide (keep the normal-direction change)
    let d = t - t0;
    t -= d - j.na * d.dot(j.na);
    // (2) zero net twist about the ground normal
    let q = pose_quat(solved);
    let phi = twist_about(q, min_twist(j.nb0.normalize(), j.na * j.flip), j.na);
    if phi != 0.0 {
        let qc = DQuat::from_axis_angle(j.na, phi);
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

/// M11c fill for a single point-carrying distance joint (sphere or
/// axial station): the point `p_b` is the constrained datum, so the
/// canonical choice restores the WRITTEN orientation about it — the
/// new pose pins `pb0` at exactly the LM-converged point with the
/// written rotation, an exact residual symmetry (rotations about any
/// line through `p_b` leave `|p_b - p_a|` and the axial station
/// alone). The LM minimum-norm position of the point stands.
fn keep_written_orientation(pb0: DVec3, written: &Pose6, solved: &mut Pose6) {
    let p_b = pose_quat(solved) * pb0 + DVec3::new(solved[0], solved[1], solved[2]);
    let q0 = pose_quat(written);
    let t = p_b - q0 * pb0;
    solved[0] = t.x;
    solved[1] = t.y;
    solved[2] = t.z;
    solved[3] = written[3];
    solved[4] = written[4];
    solved[5] = written[5];
}

// ------------------------------------------------------ exact closed forms

/// `v` is EXACTLY an axis unit vector (one component ±1.0 at to_bits,
/// the other two exactly 0.0)? Returns (axis index, sign).
fn exact_axis_unit(v: DVec3) -> Option<(usize, f64)> {
    let a = v.to_array();
    let k = (0..3).find(|&k| a[k] == 1.0 || a[k] == -1.0)?;
    let others_zero = (0..3).filter(|&j| j != k).all(|j| a[j] == 0.0);
    if others_zero { Some((k, a[k])) } else { None }
}

/// M11c exact-path gate: when a mover's single joint admits a hand
/// closed form (zero written rotation at to_bits AND the datum
/// directions/lever axis-aligned at to_bits), return the EXACT solved
/// pose. It is fed to the shared LM core as the WARM START — the
/// core's initial residual check short-circuits without a step, so
/// the exact bits flow through solve and write-back unchanged (and
/// any gate miss would surface as LM moving a seeded pose, never as a
/// silent second solver).
fn exact_single_joint_pose(term: &JointTerm, written: &Pose6) -> Option<Pose6> {
    // The exact path covers axis-aligned written poses only.
    if written[3] != 0.0 || written[4] != 0.0 || written[5] != 0.0 {
        return None;
    }
    let mut p = *written;
    match term {
        // axis joints keep the M11b LM path (its anchors are pinned
        // by the 1e-8 gates and iteration-count determinism already)
        JointTerm::Axis(_) => None,
        JointTerm::Plane(j) => {
            let (k, s) = exact_axis_unit(j.na)?;
            let (k2, s2) = exact_axis_unit(j.nb0)?;
            if k != k2 {
                return None; // written normals not exactly parallel: LM
            }
            // flip consistency: nb0 = s2*e_k, na = s*e_k (R = identity)
            if j.flip != s * s2 {
                return None;
            }
            // keep the written in-plane position; pin the normal
            // coordinate: dot(t + pb0 - pa, na) == flip * offset
            p[k] = j.pa[k] + j.flip * j.offset * s - j.pb0[k];
            Some(p)
        }
        JointTerm::Point(j) => {
            if j.radius < 0.0 {
                return None;
            }
            // lever r = t + pb0 - pa must be EXACTLY along one axis
            let r = DVec3::new(
                written[0] + j.pb0.x - j.pa.x,
                written[1] + j.pb0.y - j.pa.y,
                written[2] + j.pb0.z - j.pa.z,
            );
            let (k, s) = exact_axis_unit(r / r.length())?;
            if r.to_array().iter().filter(|c| **c != 0.0).count() != 1 {
                return None;
            }
            // pin the radius along the WRITTEN side (never jump the
            // body through the anchor: the flip is the written side)
            p[k] = j.pa[k] + s * j.radius - j.pb0[k];
            Some(p)
        }
        JointTerm::Axial(j) => {
            let (k, s) = exact_axis_unit(j.da)?;
            // pin the axial station; everything else written
            p[k] = j.pa[k] + s * j.axial - j.pb0[k];
            Some(p)
        }
    }
}

/// M11c twist-only fill for the narrow SHARED-DATUM multi-joint case:
/// one `coincident_axis` over line L plus `distance_axial` joint(s)
/// over the SAME L (component-exact operands). The whole residual set
/// of such a mover is exactly invariant under twist about L (every
/// row either measures the body axis onto L, distance to L, or the
/// station along L), so the minimum-twist orientation fill from the
/// axis joint applies. NO slide fill — the station is a real
/// constraint. Residuals re-checked after, as always.
fn shared_twist_fill(j: &AxisJoint, solved: &mut Pose6) {
    let q = pose_quat(solved);
    let phi = twist_about(q, min_twist(j.db0.normalize(), j.da), j.da);
    if phi != 0.0 {
        let qc = DQuat::from_axis_angle(j.da, phi);
        let mut t = DVec3::new(solved[0], solved[1], solved[2]);
        t = j.pa + qc * (t - j.pa);
        let (axis, ang) = (qc * q).to_axis_angle();
        solved[0] = t.x;
        solved[1] = t.y;
        solved[2] = t.z;
        solved[3] = axis.x * ang;
        solved[4] = axis.y * ang;
        solved[5] = axis.z * ang;
    }
}

/// Which fill (if any) ran on a mover — drives the honest WARN text.
#[derive(Clone, Copy, PartialEq, Eq)]
enum FillKind {
    None,
    Single(JointKind),
    SharedTwist,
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
        f64,
    )> = m
        .graph
        .features
        .iter()
        .filter(|f| f.op.is_joint() && !f.suppressed)
        .map(|f| {
            let GeoNode::Joint {
                kind,
                a,
                b,
                comp,
                d,
            } = f.op
            else {
                unreachable!("is_joint")
            };
            (f.id, kind, a, b, comp, d)
        })
        .collect();
    joint_feats.sort_by_key(|(id, ..)| *id);

    let mut rows: Vec<JointRow> = Vec::new();
    let mut terms: Vec<JointTerm> = Vec::new();
    let mut movers: Vec<FeatureId> = Vec::new();

    let row = |id: FeatureId,
               name: String,
               kind: JointKind,
               a: FeatureId,
               b: FeatureId,
               comp: Option<FeatureId>,
               d: f64,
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
            d,
            outcome,
            iterations: 0,
            max_residual: 0.0,
            dof: 0,
            rank: 0,
            warn,
        }
    };

    // 2. Admit solvable joints; carry the rest by name.
    for (jid, kind, a, b, comp, d) in &joint_feats {
        let name = m
            .graph
            .feature(*jid)
            .map(|f| f.name.clone())
            .unwrap_or_default();
        if *kind == JointKind::Fixed {
            continue; // fixed runs in the zero-solver pass below
        }
        let kind_str = match *kind {
            JointKind::Fixed => unreachable!("skipped above"),
            JointKind::CoincidentAxis => "coincident_axis",
            JointKind::CoincidentPlane => "coincident_plane",
            JointKind::Distance => "distance",
            JointKind::DistanceAxial => "distance_axial",
        };
        let Some(comp) = comp else {
            rows.push(row(
                *jid,
                name,
                *kind,
                *a,
                *b,
                None,
                *d,
                Outcome::Carried,
                format!(
                    "{kind_str}({a}, {b}) has no component operand — carried as data (name the component to move as the 3rd operand to solve it)"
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
                *d,
                Outcome::Carried,
                format!("{kind_str} operand 3 ({comp}) is not a placement node — carried as data"),
            ));
            continue;
        }
        let a_name = m
            .graph
            .feature(*a)
            .map(|f| f.name.clone())
            .unwrap_or_default();
        match *kind {
            JointKind::CoincidentAxis => {
                let (pa, da) =
                    crate::csg::resolve_axis(&m.graph, &m.sketches, *a, "coincident_axis")
                        .map_err(|e| format!("joint {jid}: {}", e.0))?;
                let (pb0, db0) =
                    crate::csg::resolve_axis(&m.graph, &m.sketches, *b, "coincident_axis")
                        .map_err(|e| format!("joint {jid}: {}", e.0))?;
                terms.push(JointTerm::Axis(AxisJoint {
                    id: *jid,
                    name,
                    comp: *comp,
                    a_axis_name: a_name,
                    pa,
                    da,
                    pb0,
                    db0,
                }));
            }
            JointKind::CoincidentPlane => {
                let (pa, na) = crate::csg::resolve_plane_oriented(
                    &m.graph,
                    &m.sketches,
                    *a,
                    "coincident_plane",
                )
                .map_err(|e| format!("joint {jid}: {}", e.0))?;
                let (pb0, nb0) = crate::csg::resolve_plane_oriented(
                    &m.graph,
                    &m.sketches,
                    *b,
                    "coincident_plane",
                )
                .map_err(|e| format!("joint {jid}: {}", e.0))?;
                // FLIP PINNED at admission: the operand faces the way
                // the WRITTEN pose has it facing (>= 0 takes the +
                // branch, deterministic at the perpendicular knife
                // edge). The residual then measures the offset with
                // that facing; a solve never flips a plane mid-run.
                let w = written_pose(&m.graph, *comp).expect("checked when admitted");
                let flip = if (pose_quat(&w) * nb0).dot(na) >= 0.0 {
                    1.0
                } else {
                    -1.0
                };
                terms.push(JointTerm::Plane(PlaneJoint {
                    id: *jid,
                    name,
                    comp: *comp,
                    a_plane_name: a_name,
                    pa,
                    na,
                    pb0,
                    nb0,
                    offset: *d,
                    flip,
                }));
            }
            JointKind::Distance => {
                // anchors: the caxis' first pinned point (physcad has
                // no standalone cpoint; the caxis pins it)
                let (pa, _da) = crate::csg::resolve_axis(&m.graph, &m.sketches, *a, "distance")
                    .map_err(|e| format!("joint {jid}: {}", e.0))?;
                let (pb0, _db0) = crate::csg::resolve_axis(&m.graph, &m.sketches, *b, "distance")
                    .map_err(|e| format!("joint {jid}: {}", e.0))?;
                terms.push(JointTerm::Point(DistanceJoint {
                    id: *jid,
                    name,
                    comp: *comp,
                    a_name,
                    pa,
                    pb0,
                    radius: *d,
                }));
            }
            JointKind::DistanceAxial => {
                let (pa, da) =
                    crate::csg::resolve_axis(&m.graph, &m.sketches, *a, "distance_axial")
                        .map_err(|e| format!("joint {jid}: {}", e.0))?;
                let (pb0, _db0) =
                    crate::csg::resolve_axis(&m.graph, &m.sketches, *b, "distance_axial")
                        .map_err(|e| format!("joint {jid}: {}", e.0))?;
                terms.push(JointTerm::Axial(AxialJoint {
                    id: *jid,
                    name,
                    comp: *comp,
                    a_name,
                    pa,
                    da,
                    pb0,
                    axial: *d,
                }));
            }
            JointKind::Fixed => unreachable!("skipped above"),
        }
        if !movers.contains(comp) {
            movers.push(*comp);
        }
    }
    movers.sort();
    terms.sort_by_key(|j| j.id());

    // 3. One shared-core LM pass over all admitted joints.
    let opts = joint_solve_options();
    let mut lm: Option<SolveReport> = None;
    let mut post_fill_max_residual = 0.0f64;
    if !terms.is_empty() {
        let sys = PlacementSystem {
            terms: terms.clone(),
            movers: movers.clone(),
        };
        let written: Vec<Pose6> = movers
            .iter()
            .map(|c| written_pose(&m.graph, *c).expect("checked when admitted"))
            .collect();
        let mut x: Vec<f64> = written.iter().flatten().copied().collect();

        // M11c exact seeds: a single-joint mover whose joint admits a
        // closed form gets the EXACT pose as warm start; the core's
        // initial check (max|res| <= tol at it 0) short-circuits
        // without touching x, so the exact bits survive to write-back.
        for (k, comp) in movers.iter().enumerate() {
            let ts: Vec<usize> = (0..sys.terms.len())
                .filter(|&t| sys.terms[t].comp() == *comp)
                .collect();
            if ts.len() == 1
                && let Some(p) = exact_single_joint_pose(&sys.terms[ts[0]], &written[k])
            {
                x[6 * k..6 * k + 6].copy_from_slice(&p);
            }
        }

        let rep = solver::solve_lm(&sys, &mut x, &opts);
        let (jac, _) = solver::jacobian_sys(&sys, &x);
        let block_dof: Vec<usize> = (0..sys.movers.len())
            .map(|k| 6 - solver::block_rank(&jac, &sys.mover_cols(k)))
            .collect();

        // per-joint residuals at the LM point (per-kind term spans)
        let res = solver::residuals_sys(&sys, &x);
        let joint_ok: Vec<bool> = (0..sys.terms.len())
            .map(|t| {
                sys.term_res(&res, t)
                    .iter()
                    .fold(0.0f64, |a, v| a.max(v.abs()))
                    <= opts.tol
            })
            .collect();

        // canonical fill on movers with block DOF (single-joint: the
        // kind's own fill; multi-joint: ONLY the narrow shared-line
        // twist law below — otherwise the free direction may belong to
        // no single joint's datum and no fill is honest)
        let mut fills: Vec<FillKind> = vec![FillKind::None; movers.len()];
        for (k, comp) in movers.iter().enumerate() {
            let js: Vec<usize> = (0..sys.terms.len())
                .filter(|&t| sys.terms[t].comp() == *comp)
                .collect();
            if !js.iter().all(|&t| joint_ok[t]) {
                continue; // never fill a mover that did not converge
            }
            let pose = &mut x[6 * k..6 * k + 6];
            let mut p: Pose6 = pose.try_into().expect("6 columns");
            if block_dof[k] > 0 {
                if js.len() == 1 {
                    match &sys.terms[js[0]] {
                        JointTerm::Axis(j) => canonical_fill(j, &written[k], &mut p),
                        JointTerm::Plane(j) => plane_fill(j, &written[k], &mut p),
                        JointTerm::Point(j) => keep_written_orientation(j.pb0, &written[k], &mut p),
                        JointTerm::Axial(j) => keep_written_orientation(j.pb0, &written[k], &mut p),
                    }
                    fills[k] = FillKind::Single(sys.terms[js[0]].kind());
                } else {
                    // M11c shared-datum law: exactly one axis joint over
                    // line L and every other joint on this mover an
                    // axial-station joint over the SAME L (component
                    // exact) -> twist about L is an exact symmetry of
                    // the whole residual set: minimum-twist fill, no
                    // slide fill.
                    let axes: Vec<usize> = js
                        .iter()
                        .copied()
                        .filter(|&t| matches!(sys.terms[t], JointTerm::Axis(_)))
                        .collect();
                    let shares = |t: usize| -> bool {
                        match &sys.terms[t] {
                            JointTerm::Axial(a) => {
                                if let JointTerm::Axis(g) = &sys.terms[axes[0]] {
                                    a.pa.x == g.pa.x
                                        && a.pa.y == g.pa.y
                                        && a.pa.z == g.pa.z
                                        && a.da.x == g.da.x
                                        && a.da.y == g.da.y
                                        && a.da.z == g.da.z
                                } else {
                                    false
                                }
                            }
                            _ => false,
                        }
                    };
                    if axes.len() == 1
                        && js
                            .iter()
                            .all(|&t| matches!(sys.terms[t], JointTerm::Axis(_)) || shares(t))
                        && let JointTerm::Axis(j) = &sys.terms[axes[0]]
                    {
                        shared_twist_fill(j, &mut p);
                        fills[k] = FillKind::SharedTwist;
                    }
                    // any other multi-joint shape: honest warning, NO fill
                }
            }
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
            let js: Vec<usize> = (0..sys.terms.len())
                .filter(|&t| sys.terms[t].comp() == *comp)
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

        // rows for the coincident/distance joints
        for (t, j) in sys.terms.iter().enumerate() {
            let k = sys.mover_of(j.comp());
            let maxres = sys
                .term_res(&res_post, t)
                .iter()
                .fold(0.0f64, |a, v| a.max(v.abs()));
            let outcome = if joint_ok[t] {
                Outcome::Solved
            } else {
                Outcome::Unsolved
            };
            let multi = (0..sys.terms.len())
                .filter(|&u| sys.terms[u].comp() == j.comp())
                .count()
                > 1;
            let dof_txt = block_dof[k];
            let warn = if outcome == Outcome::Solved && block_dof[k] > 0 {
                match fills[k] {
                    FillKind::SharedTwist => {
                        let line = sys
                            .terms
                            .iter()
                            .find(|u| u.comp() == j.comp() && matches!(u, JointTerm::Axis(_)))
                            .map(|u| match u {
                                JointTerm::Axis(ax) => ax.a_axis_name.clone(),
                                _ => unreachable!("matched Axis above"),
                            })
                            .unwrap_or_default();
                        format!(
                            "WARN under-constrained: dof={dof_txt} on A{} — multi-joint mover sharing ground line {line}: twist about it is free (slide is pinned by the shared axial station); minimum-twist orientation fill applied, LM minimum-norm translation stands",
                            j.comp().0
                        )
                    }
                    FillKind::None if multi => format!(
                        "WARN under-constrained: dof={dof_txt} on A{} — multi-joint mover: canonical fill not applied, LM minimum-norm result stands",
                        j.comp().0
                    ),
                    FillKind::None => String::new(), // unreachable: dof>0 always filled or multi
                    FillKind::Single(_) => match j {
                        JointTerm::Axis(ax) => format!(
                            "WARN under-constrained: dof={dof_txt} — slide along {} and twist about it are free; canonical fill applied: zero net slide from the written placement + minimum-twist orientation",
                            ax.a_axis_name
                        ),
                        JointTerm::Plane(pl) => format!(
                            "WARN under-constrained: dof={dof_txt} — slide within {} and twist about its normal are free; canonical fill applied: zero net in-plane slide from the written placement + minimum-twist orientation (flip pinned by the written pose)",
                            pl.a_plane_name
                        ),
                        JointTerm::Point(pj) => format!(
                            "WARN under-constrained: dof={dof_txt} — the pinned point can move on the sphere of radius {:.6} mm about {} and the orientation is free; canonical fill applied: written orientation restored about the pinned point, LM minimum-norm position stands",
                            pj.radius, pj.a_name
                        ),
                        JointTerm::Axial(aj) => format!(
                            "WARN under-constrained: dof={dof_txt} — the pinned point can move in the plane normal to {} at its axial station and the orientation is free; canonical fill applied: written orientation restored about the pinned point, LM minimum-norm position stands",
                            aj.a_name
                        ),
                    },
                }
            } else if outcome == Outcome::Unsolved {
                rep.message.clone()
            } else {
                String::new()
            };
            rows.push(JointRow {
                id: j.id(),
                name: j.name().to_string(),
                kind: j.kind(),
                a: match joint_feats.iter().find(|(id, ..)| *id == j.id()) {
                    Some((_, _, a, _, _, _)) => *a,
                    None => FeatureId(0),
                },
                b: match joint_feats.iter().find(|(id, ..)| *id == j.id()) {
                    Some((_, _, _, b, _, _)) => *b,
                    None => FeatureId(0),
                },
                comp: Some(j.comp()),
                d: match joint_feats.iter().find(|(id, ..)| *id == j.id()) {
                    Some((_, _, _, _, _, d)) => *d,
                    None => 0.0,
                },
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
    for (jid, kind, a, b, _comp, _d) in &joint_feats {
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
                0.0,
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
                0.0,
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
            JointKind::CoincidentPlane => "coincident_plane",
            JointKind::Distance => "distance",
            JointKind::DistanceAxial => "distance_axial",
        };
        // M11c kinds carry an offset operand: distance kinds always
        // show it, coincident_plane only when nonzero (fixed fmt).
        let with_d = matches!(r.kind, JointKind::Distance | JointKind::DistanceAxial)
            || (r.kind == JointKind::CoincidentPlane && r.d != 0.0);
        let head = match r.comp {
            Some(c) if with_d => format!("{kind}({}, {}, A{}, {:.6})", r.a, r.b, c.0, r.d),
            Some(c) => format!("{kind}({}, {}, A{})", r.a, r.b, c.0),
            None => format!("{kind}({}, {})", r.a, r.b),
        };
        match r.outcome {
            Outcome::Solved => out.push_str(&format!(
                "  J{} {:<16} {head}: SOLVED iters={} rank={}/6 dof={} max|res|={:.3e}\n",
                r.id.0, r.name, r.iterations, r.rank, r.dof, r.max_residual
            )),
            Outcome::Copied => out.push_str(&format!(
                "  J{} {:<16} {head}: COPIED (zero-solver exact transform copy)\n",
                r.id.0, r.name
            )),
            Outcome::Carried => out.push_str(&format!(
                "  J{} {:<16} {head}: CARRIED as data\n",
                r.id.0, r.name
            )),
            Outcome::Unsolved => out.push_str(&format!(
                "  J{} {:<16} {head}: UNSOLVED max|res|={:.3e} (placement NOT written back)\n",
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

    /// M11c unit: the EXACT closed-form seeds must satisfy their
    /// residuals at BIT-EXACT 0.0 on clean axis-aligned data (plane
    /// with flip and offset, sphere with pinned side, axial station).
    /// This is the arithmetic the LM warm start seeds — if it ever
    /// missed by an epsilon, the gates would show LM moving the pose.
    #[test]
    fn exact_seeds_land_on_their_own_residuals_bit_exactly() {
        let written = [8.0, 40.0, 0.0, 0.0, 0.0, 0.0];
        let plane = JointTerm::Plane(PlaneJoint {
            id: FeatureId(1),
            name: "jp".into(),
            comp: FeatureId(2),
            a_plane_name: "pl_g".into(),
            pa: DVec3::new(0.0, 6.0, 0.0),
            na: DVec3::Y,
            pb0: DVec3::new(0.0, -5.0, 0.0),
            nb0: -DVec3::Y, // written flipped operand
            offset: 3.0,
            flip: -1.0,
        });
        let p = exact_single_joint_pose(&plane, &written).expect("axis-aligned admits exact");
        assert_eq!(p[1].to_bits(), 8.0f64.to_bits()); // 6 + (-1)(3)(1) + 5
        let sys = PlacementSystem {
            terms: vec![plane.clone()],
            movers: vec![FeatureId(2)],
        };
        let res = solver::residuals_sys(&sys, &p);
        assert_eq!(
            res.iter().fold(0.0f64, |a, v| a.max(v.abs())).to_bits(),
            0.0f64.to_bits(),
            "plane exact seed: residuals exactly 0.0, got {res:?}"
        );

        let point = JointTerm::Point(DistanceJoint {
            id: FeatureId(3),
            name: "jd".into(),
            comp: FeatureId(2),
            a_name: "pt_g".into(),
            pa: DVec3::ZERO,
            pb0: DVec3::ZERO,
            radius: 25.0,
        });
        let p = exact_single_joint_pose(&point, &[0.0, 0.0, 30.0, 0.0, 0.0, 0.0])
            .expect("axis-aligned lever admits exact");
        assert_eq!(p[2].to_bits(), 25.0f64.to_bits());
        let sys = PlacementSystem {
            terms: vec![point],
            movers: vec![FeatureId(2)],
        };
        let res = solver::residuals_sys(&sys, &p);
        assert_eq!(
            res.iter().fold(0.0f64, |a, v| a.max(v.abs())).to_bits(),
            0.0f64.to_bits(),
            "sphere exact seed: residual exactly 0.0, got {res:?}"
        );

        let axial = JointTerm::Axial(AxialJoint {
            id: FeatureId(4),
            name: "ja".into(),
            comp: FeatureId(2),
            a_name: "ax_g".into(),
            pa: DVec3::new(38.0, -20.0, 0.0),
            da: DVec3::Y,
            pb0: DVec3::new(0.0, -12.0, 0.0),
            axial: 20.0,
        });
        let p = exact_single_joint_pose(&axial, &[37.0, 14.0, 3.0, 0.0, 0.0, 0.0])
            .expect("axis-aligned line admits exact");
        assert_eq!(p[1].to_bits(), 12.0f64.to_bits()); // -20 + 20 + 12
        let sys = PlacementSystem {
            terms: vec![axial],
            movers: vec![FeatureId(2)],
        };
        let res = solver::residuals_sys(&sys, &p);
        assert_eq!(
            res.iter().fold(0.0f64, |a, v| a.max(v.abs())).to_bits(),
            0.0f64.to_bits(),
            "axial exact seed: residual exactly 0.0, got {res:?}"
        );

        // non-axis-aligned written poses NEVER take the exact path
        assert!(
            exact_single_joint_pose(&plane, &[0.0, 40.0, 0.0, 0.01, 0.0, 0.0]).is_none(),
            "written rotation past exactly-zero -> LM path"
        );
    }
}
