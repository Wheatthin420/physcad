//! Scene contents for both render paths.
//!
//! M2 sample (box/cylinder/torus primitives) plus the M3 CSG demo: the
//! bore-plate model file is *built by the kernel* (model file -> params ->
//! CSG tree -> manifold booleans) and its resulting mesh is what the
//! viewer draws — the same `physcad::csg::evaluate` the CLI runs.
//! M4 adds the solved-sketch demo: sketch entities -> LM solver -> curve
//! polylines drawn as flat ribbons on the ground plane.
//! Y-up world, primitives resting on the ground plane y=0.

use glam::Vec3;
use physcad::csg;
use physcad::model::parse_model;
use physcad::primitives::{Mesh, box_mesh, cylinder_mesh, torus_mesh};
use physcad::sketch::solver::{SolveStatus, solve};

pub const DEMO_MODEL_SRC: &str = include_str!("../../../examples/bore-plate.pcm");
pub const DEMO_MODEL_NAME: &str = "examples/bore-plate.pcm";
pub const SKETCH_MODEL_SRC: &str = include_str!("../../../examples/sketch-bracket.pcm");
pub const SKETCH_MODEL_NAME: &str = "examples/sketch-bracket.pcm";
pub const M5_MODEL_SRC: &str = include_str!("../../../examples/sketch-plate.pcm");
pub const M5_MODEL_NAME: &str = "examples/sketch-plate.pcm";
pub const M9_MODEL_SRC: &str = include_str!("../../../examples/m9-sketch.pcm");
pub const M9_MODEL_NAME: &str = "examples/m9-sketch.pcm";
pub const M10_MODEL_SRC: &str = include_str!("../../../examples/m10-pattern.pcm");
pub const M10_MODEL_NAME: &str = "examples/m10-pattern.pcm";
pub const M11_MODEL_SRC: &str = include_str!("../../../examples/m11-assembly.pcm");
pub const M11_MODEL_NAME: &str = "examples/m11-assembly.pcm";
pub const M11B_MODEL_SRC: &str = include_str!("../../../examples/m11b-solved.pcm");
pub const M11B_MODEL_NAME: &str = "examples/m11b-solved.pcm";

#[derive(Clone, Debug)]
pub struct SceneItem {
    pub name: String,
    pub mesh: Mesh,
    pub translation: Vec3,
    /// Uniform scale (mm -> scene units for kernel-built parts).
    pub scale: f32,
    pub color: [f32; 3],
    /// Stats line shown in the interactive panel (volume/mass for CSG).
    pub info: String,
}

impl SceneItem {
    /// Model matrix: uniform scale + translation (normals survive after
    /// re-normalizing; app.rs and the WGSL shader both do).
    pub fn model_matrix(&self) -> glam::Mat4 {
        glam::Mat4::from_scale_rotation_translation(
            Vec3::splat(self.scale),
            glam::Quat::IDENTITY,
            self.translation,
        )
    }
}

pub fn sample_scene() -> Vec<SceneItem> {
    let plain = |name: &str, mesh, translation, color| SceneItem {
        name: name.to_string(),
        mesh,
        translation,
        scale: 1.0,
        color,
        info: String::new(),
    };
    vec![
        plain(
            "box",
            box_mesh(2.0, 2.0, 2.0),
            Vec3::new(-3.4, 1.0, 0.0),
            [0.20, 0.45, 0.85],
        ),
        plain(
            "cylinder",
            cylinder_mesh(1.0, 2.5, 48),
            Vec3::new(0.0, 1.25, 0.0),
            [0.85, 0.35, 0.25],
        ),
        plain(
            "torus",
            torus_mesh(1.0, 0.4, 64, 32),
            Vec3::new(3.4, 0.4, 0.0),
            [0.25, 0.70, 0.35],
        ),
    ]
}

/// Build the CSG demo model (file text -> kernel -> solid).
pub fn csg_demo_solid() -> Result<csg::Solid, String> {
    let m = parse_model(DEMO_MODEL_SRC, DEMO_MODEL_NAME).map_err(|e| e.to_string())?;
    csg::evaluate(&m.graph).map_err(|e| e.to_string())
}

/// Kernel torus for the render gate — built by the same file grammar, at
/// *render* tessellation (96x48; the 1e-6 analytic gates for tori live in
/// crates/physcad/tests/m3_gates.rs).
pub const TORUS_DEMO_SRC: &str = "ring = torus(8, 2, 96, 48)\n";

pub fn torus_demo_solid() -> Result<csg::Solid, String> {
    let m = parse_model(TORUS_DEMO_SRC, "render-torus.pcm").map_err(|e| e.to_string())?;
    csg::evaluate(&m.graph).map_err(|e| e.to_string())
}

/// Kernel-built parts: the bore-plate plus a standing torus ring, scaled
/// mm -> scene units and resting on the ground plane.
pub fn csg_demo_scene() -> Result<Vec<SceneItem>, String> {
    let model = parse_model(DEMO_MODEL_SRC, DEMO_MODEL_NAME).map_err(|e| e.to_string())?;
    let s = csg::evaluate(&model.graph).map_err(|e| e.to_string())?;
    let t = torus_demo_solid()?;
    let scale = 0.05f32; // 60 mm -> 3 scene units
    Ok(vec![
        SceneItem {
            name: "bore-plate (CSG)".to_string(),
            mesh: s.mesh.clone(),
            translation: Vec3::new(0.0, 6.0 * scale, 0.0), // half plate height in scene units
            scale,
            color: [0.30, 0.45, 0.80],
            info: format!(
                "V {:.1} mm^3 | m {:.1} g | genus {} | {} tris",
                s.volume_mm3,
                s.mass_g(model.density_g_cm3),
                s.genus,
                s.num_tri
            ),
        },
        SceneItem {
            name: "torus ring (CSG)".to_string(),
            mesh: t.mesh,
            // R=8, tube=2 mm -> outer dia 20 mm -> 1.0 scene unit; center at
            // tube radius so the ring rests flat on the ground plane.
            translation: Vec3::new(2.4, 2.0 * scale, 2.2),
            scale,
            color: [0.80, 0.52, 0.25],
            info: format!(
                "V {:.1} mm^3 | genus {} | {} tris",
                t.volume_mm3, t.genus, t.num_tri
            ),
        },
    ])
}

/// Flat ribbon for one polyline of the solved sketch: quads on the y=lift
/// plane with +Y normals (winding derived from a rule, M2 lesson).
fn ribbon_mesh(points: &[Vec3], hw: f32, lift: f32, out: &mut Mesh) {
    for seg in points.windows(2) {
        let (a, b) = (seg[0], seg[1]);
        let d = b - a;
        // perp = normalize(cross(dir, up)) * hw; degenerate segments skipped
        let perp = d.cross(Vec3::Y);
        if perp.length_squared() < 1e-12 {
            continue;
        }
        let perp = perp.normalize_or_zero() * hw;
        let (q1, q2) = (a + perp, b + perp);
        let (q3, q4) = (b - perp, a - perp);
        for (v0, v1, v2) in [(q1, q2, q3), (q1, q3, q4)] {
            let n = (v1 - v0).cross(v2 - v0);
            let n = if n.dot(Vec3::Y) < 0.0 { -n } else { n };
            let n = n.normalize_or_zero();
            let base = out.positions.len() as u32;
            for v in [v0, v1, v2] {
                out.positions.push([v.x, lift, v.z]);
                out.normals.push(n.to_array());
            }
            out.indices.extend_from_slice(&[base, base + 1, base + 2]);
        }
    }
}

/// Small hexagon dot marking a sketch point, +Y normal, CCW from above.
fn dot_mesh(center: Vec3, r: f32, lift: f32, out: &mut Mesh) {
    let c = out.positions.len() as u32;
    out.positions.push([center.x, lift, center.z]);
    out.normals.push(Vec3::Y.to_array());
    for k in 0..6 {
        let a = std::f32::consts::TAU * k as f32 / 6.0;
        out.positions
            .push([center.x + r * a.cos(), lift, center.z + r * a.sin()]);
        out.normals.push(Vec3::Y.to_array());
    }
    for k in 0..6u32 {
        // world XZ plane: increasing angle is CW seen from +Y, so the
        // fan must be (center, v[k+1], v[k]) to face up.
        out.indices
            .extend_from_slice(&[c, c + 1 + (k + 1) % 6, c + 1 + k]);
    }
}

/// Build the M4 sketch demo scene: parse the .pcm sketch, solve it with
/// the LM solver, tessellate the *solved* entities, and lay the curves
/// flat on the ground plane (sketch +x -> world +x, +y -> world -z).
pub fn sketch_demo_scene() -> Result<Vec<SceneItem>, String> {
    let model = parse_model(SKETCH_MODEL_SRC, SKETCH_MODEL_NAME).map_err(|e| e.to_string())?;
    let sk = model
        .sketches
        .first()
        .ok_or("demo sketch file declares no sketch")?;
    let (solved, rep) = solve(sk);
    if rep.status != SolveStatus::Solved {
        return Err(format!("demo sketch must solve: {rep}"));
    }
    let scale = 0.05f32; // 80 mm -> 4 scene units
    let polylines = solved.polylines(0.02);
    // center the sketch bbox on the world origin
    let pts: Vec<[f64; 2]> = polylines.iter().flat_map(|p| p.iter().copied()).collect();
    let minx = pts.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
    let maxx = pts.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
    let miny = pts.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    let maxy = pts.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
    let (cx, cy) = ((minx + maxx) / 2.0, (miny + maxy) / 2.0);
    let world = |p: [f64; 2]| {
        Vec3::new(
            ((p[0] - cx) * scale as f64) as f32,
            0.0,
            (-(p[1] - cy) * scale as f64) as f32,
        )
    };
    let lift = 0.01f32;
    let info = format!(
        "max|res| {:.3e} | rank {}/{} | dof {} | {} iters",
        rep.max_residual, rep.rank, rep.n_params, rep.dof, rep.iterations
    );
    let mut items = Vec::new();
    for (i, pl) in polylines.iter().enumerate() {
        let mut mesh = Mesh::new();
        let entity_name = solved.entities[i].0.as_str();
        let is_point = pl.len() == 1;
        let color = if is_point {
            dot_mesh(world(pl[0]), 0.075, lift, &mut mesh);
            [0.80, 0.20, 0.20]
        } else {
            let wpts: Vec<Vec3> = pl.iter().map(|p| world(*p)).collect();
            ribbon_mesh(&wpts, 0.050, lift, &mut mesh);
            if entity_name == "fillet" || entity_name == "qa" {
                [0.85, 0.55, 0.15]
            } else {
                [0.10, 0.30, 0.45]
            }
        };
        items.push(SceneItem {
            name: if is_point {
                "sketch point".to_string()
            } else {
                "sketch curve".to_string()
            },
            mesh,
            translation: Vec3::ZERO,
            scale: 1.0,
            color,
            info: if items.is_empty() {
                info.clone()
            } else {
                String::new()
            },
        });
    }
    Ok(items)
}

/// Dashed flat ribbon: alternating dash/gap runs along the polyline,
/// one mesh (disconnected islands) — the construction-geometry cue.
fn dashed_ribbon(points: &[Vec3], hw: f32, lift: f32, dash: f32, gap: f32, out: &mut Mesh) {
    let mut run: Vec<Vec3> = Vec::new();
    let mut carried = 0.0f32;
    let mut drawing = true;
    for seg in points.windows(2) {
        let (mut a, b) = (seg[0], seg[1]);
        let mut left = (b - a).length();
        while left > 1e-9 {
            let room = if drawing {
                dash - carried
            } else {
                gap - carried
            };
            let take = room.min(left);
            let b2 = a + (b - a) * (take / left);
            if drawing {
                if run.is_empty() {
                    run.push(a);
                }
                run.push(b2);
            }
            carried += take;
            left -= take;
            a = b2;
            if carried >= (if drawing { dash } else { gap }) - 1e-6 {
                if drawing && run.len() >= 2 {
                    ribbon_mesh(&run, hw, lift, out);
                }
                run.clear();
                drawing = !drawing;
                carried = 0.0;
            }
        }
    }
    if drawing && run.len() >= 2 {
        ribbon_mesh(&run, hw, lift, out);
    }
}

/// M9: the all-entity-kinds demo: rect/ellipse/spline/polygon + cline
/// construction geometry and the full M9 constraint set solved from the
/// file, with construction entities rendered DASHED (the missing visual
/// cue the FEATURE-PARITY Construction row used to defer).
pub fn m9_sketch_scene() -> Result<Vec<SceneItem>, String> {
    let model = parse_model(M9_MODEL_SRC, M9_MODEL_NAME).map_err(|e| e.to_string())?;
    let sk = model
        .sketches
        .first()
        .ok_or("M9 demo file declares no sketch")?;
    let (solved, rep) = solve(sk);
    if rep.status != SolveStatus::Solved {
        return Err(format!("M9 demo sketch must solve: {rep}"));
    }
    let scale = 0.03f32; // 110 mm -> ~3.3 scene units
    let polylines = solved.polylines(0.02);
    let pts: Vec<[f64; 2]> = polylines.iter().flat_map(|p| p.iter().copied()).collect();
    let minx = pts.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
    let maxx = pts.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
    let miny = pts.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    let maxy = pts.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
    let (cx, cy) = ((minx + maxx) / 2.0, (miny + maxy) / 2.0);
    let world = |p: [f64; 2]| {
        Vec3::new(
            ((p[0] - cx) * scale as f64) as f32,
            0.0,
            (-(p[1] - cy) * scale as f64) as f32,
        )
    };
    let lift = 0.01f32;
    let info = format!(
        "max|res| {:.3e} | rank {}/{} | dof {} | {} iters",
        rep.max_residual, rep.rank, rep.n_params, rep.dof, rep.iterations
    );
    let mut items = Vec::new();
    for (i, pl) in polylines.iter().enumerate() {
        let mut mesh = Mesh::new();
        let kind = physcad::sketch::entity_kind(&solved.entities[i].1);
        let (color, is_point, dashed) = match kind {
            "point" => ([0.80, 0.20, 0.20], true, false),
            "construction" => ([0.85, 0.55, 0.15], false, true),
            "ellipse" => ([0.25, 0.55, 0.30], false, false),
            "spline" => ([0.45, 0.25, 0.65], false, false),
            _ => ([0.10, 0.30, 0.45], false, false),
        };
        if is_point {
            dot_mesh(world(pl[0]), 0.055, lift, &mut mesh);
        } else {
            let wpts: Vec<Vec3> = pl.iter().map(|p| world(*p)).collect();
            if dashed {
                dashed_ribbon(&wpts, 0.040, lift, 0.16, 0.10, &mut mesh);
            } else {
                ribbon_mesh(&wpts, 0.040, lift, &mut mesh);
            }
        }
        items.push(SceneItem {
            name: format!("sketch {kind}"),
            mesh,
            translation: Vec3::ZERO,
            scale: 1.0,
            color,
            info: if items.is_empty() {
                info.clone()
            } else {
                String::new()
            },
        });
    }
    Ok(items)
}

/// M5: the bore-plate-from-sketch model (LM solve -> regions -> extrude
/// -> CSG cut) through the same kernel path the CLI runs.
pub fn m5_demo_solid() -> Result<csg::Solid, String> {
    let m = parse_model(M5_MODEL_SRC, M5_MODEL_NAME).map_err(|e| e.to_string())?;
    csg::evaluate_with(&m.graph, &m.sketches).map_err(|e| e.to_string())
}

/// M5 revolve demo: 10..14 mm ring bushing, 8 mm long, exact-polyhedral
/// 96-step sweep (crates/physcad/tests/m5_gates.rs gates the 64-step one).
pub const REVOLVE_DEMO_SRC: &str = "s = newsketch()\n\
    a = point(s, 10, 0)\nb = point(s, 14, 0)\nc = point(s, 14, 8)\nd = point(s, 10, 8)\n\
    ab = line(s, a, b)\nbc = line(s, b, c)\ncd = line(s, c, d)\nda = line(s, d, a)\n\
    ax0 = point(s, 0, -2)\nax1 = point(s, 0, 10)\naxl = line(s, ax0, ax1)\n\
    bush = revolve(s, axl, 360, 96)\n";

pub fn m5_revolve_solid() -> Result<csg::Solid, String> {
    let m = parse_model(REVOLVE_DEMO_SRC, "render-revolve.pcm").map_err(|e| e.to_string())?;
    csg::evaluate_with(&m.graph, &m.sketches).map_err(|e| e.to_string())
}

/// M10: the pattern/mirror demo file through the same kernel path the
/// CLI runs. Returns the scene items (their `scale`/`translation` fields
/// are the auto-fit transform the renderer applies, so probes can project
/// MODEL-space points through it) and the evaluated solid.
pub fn m10_capture_scene() -> Result<(Vec<SceneItem>, physcad::csg::Solid), String> {
    let model = parse_model(M10_MODEL_SRC, M10_MODEL_NAME).map_err(|e| e.to_string())?;
    let (items, solid) = model_scene(&model)?;
    Ok((items, solid))
}

/// M11 render gate scene: the assembly file evaluated ONCE through
/// `evaluate_dag_with` — each component drawn with its own color, plus
/// the designed interference (kernel AND of pa x lb1, exact 2400 mm^3)
/// rendered as an AMBER highlight box: the AND solid scaled 1.25x in
/// x/z about its own centroid and lifted +3 mm, so the marker collar
/// peeks out around the lug above the plate top instead of hiding
/// inside the union. (The exaggeration is a render marker; the gate
/// asserts the AND volume itself, not the marker's size.)
pub fn m11_capture_scene() -> Result<(Vec<SceneItem>, physcad::csg::Solid), String> {
    use physcad::timeline::FeatureId;
    let model = parse_model(M11_MODEL_SRC, M11_MODEL_NAME).map_err(|e| e.to_string())?;
    let ev = physcad::csg::evaluate_dag_with(&model.graph, &model.sketches)
        .map_err(|e| e.0.to_string())?;
    // shared fit: scale the whole assembly to 4 scene units max-span
    let (mut lo, mut hi) = ([f32::MAX; 3], ([f32::MIN; 3]));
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
    let scale = 4.0 / span;
    let t0 = Vec3::new(
        -(lo[0] + hi[0]) * 0.5 * scale,
        -lo[1] * scale,
        -(lo[2] + hi[2]) * 0.5 * scale,
    );
    let item = |id: FeatureId, color: [f32; 3]| -> Result<SceneItem, String> {
        let m = ev
            .solids
            .get(&id)
            .ok_or_else(|| format!("component {id} not evaluated"))?;
        let s = physcad::csg::solid_from_manifold(m);
        let f = model.graph.feature(id).ok_or("missing feature")?;
        Ok(SceneItem {
            name: f.name.clone(),
            mesh: s.mesh,
            translation: t0,
            scale,
            color,
            info: format!("A{} V {:.1} mm^3", id.0, s.volume_mm3),
        })
    };
    let mut items = vec![
        item(FeatureId(3), [0.30, 0.45, 0.80])?, // plate component (blue)
        item(FeatureId(4), [0.80, 0.52, 0.25])?, // biting lug (copper)
        item(FeatureId(5), [0.25, 0.70, 0.35])?, // touching lug (green)
    ];
    // interference marker: exact kernel AND of A3 x A4, then the
    // documented highlight affine (1.25x in x/z about centroid, +3 mm y)
    let and = ev
        .solids
        .get(&FeatureId(3))
        .zip(ev.solids.get(&FeatureId(4)))
        .map(|(a, b)| a.intersection(b))
        .ok_or("components missing")?;
    if and.volume() != 2400.0 {
        return Err(format!(
            "designed interference AND drifted: {:?}",
            and.volume()
        ));
    }
    // AND box is x[5,25] y[0,6] z[-10,10]: centroid (15, 3, 0).
    // p' = S*p + (c - S*c) + (0, 3, 0): columns of the affine:
    let m_and = {
        let c = [15.0f64, 3.0, 0.0];
        let s = [1.45f64, 1.0, 1.45];
        let t = [
            c[0] - s[0] * c[0],
            c[1] - s[1] * c[1] + 3.0,
            c[2] - s[2] * c[2],
        ];
        and.transform(&[
            s[0], 0.0, 0.0, 0.0, s[1], 0.0, 0.0, 0.0, s[2], t[0], t[1], t[2],
        ])
    };
    let marker = physcad::csg::solid_from_manifold(&m_and);
    items.push(SceneItem {
        name: "interference A3 x A4 (2400.000 mm^3)".to_string(),
        mesh: marker.mesh,
        translation: t0,
        scale,
        color: [0.95, 0.75, 0.10],
        info: format!(
            "AND V {:.3} mm^3 (marker scaled for visibility)",
            marker.volume_mm3
        ),
    });
    Ok((items, ev.root))
}

/// M11b render gate scene: BEFORE (loose, as-written) vs AFTER
/// (place-from-joint solved) side by side, off ONE example file. The
/// left group draws the model as written — steel plate A3 + copper
/// post A4 at its ~32 deg tilted pose; the right group draws the
/// SOLVED model — blue plate + green post, post upright with its
/// local axis exactly on the ground axis line (x=38, z=0), base
/// cleared 2 mm from the plate edge (kernel AND exactly 0.0). The
/// joint itself is text-side (solve readout + pinned WARN line); the
/// pixels prove the pose moved where the joint math says it moved.
pub fn m11b_capture_scene()
-> Result<(Vec<SceneItem>, physcad::csg::Solid, physcad::csg::Solid), String> {
    use physcad::timeline::FeatureId;
    let before_model = parse_model(M11B_MODEL_SRC, M11B_MODEL_NAME).map_err(|e| e.to_string())?;
    let mut after_model = before_model.clone();
    let js = physcad::joint::solve_joints(&mut after_model)?;
    if !js.all_solved {
        return Err("m11b demo must solve cleanly".into());
    }
    let evb = physcad::csg::evaluate_dag_with(&before_model.graph, &before_model.sketches)
        .map_err(|e| e.0.to_string())?;
    let eva = physcad::csg::evaluate_dag_with(&after_model.graph, &after_model.sketches)
        .map_err(|e| e.0.to_string())?;

    // shared fit: max span of EITHER assembly maps to 4.2 scene units;
    // groups centered at x = -2.75 and +2.75, bottoms on the ground.
    let bbox = |s: &physcad::csg::Solid| -> ([f32; 3], [f32; 3]) {
        let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
        for p in &s.mesh.positions {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        (lo, hi)
    };
    let (blo, bhi) = bbox(&evb.root);
    let (alo, ahi) = bbox(&eva.root);
    let span = (bhi[0] - blo[0])
        .max(bhi[1] - blo[1])
        .max(bhi[2] - blo[2])
        .max(ahi[0] - alo[0])
        .max(ahi[1] - alo[1])
        .max(ahi[2] - alo[2])
        .max(1e-6);
    let scale = 4.2 / span;
    let group_t = |lo: [f32; 3], hi: [f32; 3], side: f32| -> Vec3 {
        Vec3::new(
            -(lo[0] + hi[0]) * 0.5 * scale + side,
            -lo[1] * scale,
            -(lo[2] + hi[2]) * 0.5 * scale,
        )
    };
    let tb = group_t(blo, bhi, -2.75);
    let ta = group_t(alo, ahi, 2.75);
    let item = |ev: &physcad::csg::Evaluated,
                graph: &physcad::timeline::Timeline,
                id: FeatureId,
                color: [f32; 3],
                t: Vec3|
     -> Result<SceneItem, String> {
        let m = ev
            .solids
            .get(&id)
            .ok_or_else(|| format!("component {id} not evaluated"))?;
        let s = physcad::csg::solid_from_manifold(m);
        Ok(SceneItem {
            name: graph
                .feature(id)
                .map(|f| f.name.clone())
                .unwrap_or_default(),
            mesh: s.mesh,
            translation: t,
            scale,
            color,
            info: format!("A{} V {:.3} mm^3", id.0, s.volume_mm3),
        })
    };
    let steel = [0.52, 0.55, 0.60];
    let items = vec![
        item(&evb, &before_model.graph, FeatureId(3), steel, tb)?, // before: plate (steel)
        item(
            &evb,
            &before_model.graph,
            FeatureId(4),
            [0.80, 0.52, 0.25],
            tb,
        )?, // before: loose post (copper)
        item(
            &eva,
            &after_model.graph,
            FeatureId(3),
            [0.30, 0.45, 0.80],
            ta,
        )?, // after: plate (blue)
        item(
            &eva,
            &after_model.graph,
            FeatureId(4),
            [0.25, 0.70, 0.35],
            ta,
        )?, // after: solved post (green)
    ];
    Ok((items, evb.root, eva.root))
}

/// Rotate a model-space solid (sketch plane XY, thickness +z) into the
/// viewer's Y-up world: (x, y, z) -> (x, z, -y). Baked into the mesh
/// because SceneItem only carries translation+scale.
fn lay_flat(mesh: &Mesh) -> Mesh {
    let mapv = |v: [f32; 3]| [v[0], v[2], -v[1]];
    Mesh {
        positions: mesh.positions.iter().map(|p| mapv(*p)).collect(),
        normals: mesh.normals.iter().map(|n| mapv(*n)).collect(),
        indices: mesh.indices.clone(),
    }
}

/// Kernel-built M5 parts: sketch-extruded plate with corner pocket (blue,
/// extrude+CSG composition) and a revolved bushing lying on its side
/// (copper). Both laid flat on the ground plane, 0.05 scene scale.
pub fn m5_scene() -> Result<Vec<SceneItem>, String> {
    let model = parse_model(M5_MODEL_SRC, M5_MODEL_NAME).map_err(|e| e.to_string())?;
    let plate = csg::evaluate_with(&model.graph, &model.sketches).map_err(|e| e.to_string())?;
    let bush = m5_revolve_solid()?;
    let scale = 0.05f32; // 60 mm -> 3 scene units
    Ok(vec![
        SceneItem {
            name: "sketch-plate (extrude+CSG)".to_string(),
            mesh: lay_flat(&plate.mesh),
            translation: Vec3::ZERO, // z in [0,12] -> world y in [0,0.6], rests on ground
            scale,
            color: [0.30, 0.45, 0.80],
            info: format!(
                "V {:.1} mm^3 | m {:.1} g | genus {} | {} tris",
                plate.volume_mm3,
                plate.mass_g(model.density_g_cm3),
                plate.genus,
                plate.num_tri
            ),
        },
        SceneItem {
            name: "revolved bushing".to_string(),
            mesh: lay_flat(&bush.mesh),
            translation: Vec3::new(2.6, 14.0 * scale, 0.0), // radius 14 -> rests on ground
            scale,
            color: [0.80, 0.52, 0.25],
            info: format!(
                "V {:.1} mm^3 | genus {} | {} tris",
                bush.volume_mm3, bush.genus, bush.num_tri
            ),
        },
    ])
}

/// M8b: evaluate a .pcm model into a single SceneItem, auto-scaled to fit
/// ~4 scene units and resting on the ground plane, plus the evaluated
/// Solid so the UI can list its face keys for Push/Pull.
pub fn model_scene(
    model: &physcad::model::Model,
) -> Result<(Vec<SceneItem>, physcad::csg::Solid), String> {
    let solid =
        physcad::csg::evaluate_with(&model.graph, &model.sketches).map_err(|e| e.to_string())?;
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    for p in &solid.mesh.positions {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let span = (hi[0] - lo[0])
        .max(hi[1] - lo[1])
        .max(hi[2] - lo[2])
        .max(1e-6);
    let scale = 4.0 / span;
    let translation = Vec3::new(
        -(lo[0] + hi[0]) * 0.5 * scale,
        -lo[1] * scale,
        -(lo[2] + hi[2]) * 0.5 * scale,
    );
    Ok((
        vec![SceneItem {
            name: model.name.clone(),
            mesh: solid.mesh.clone(),
            translation,
            scale,
            color: [0.30, 0.45, 0.80],
            info: format!(
                "V {:.1} mm^3 | m {:.1} g | genus {} | {} tris",
                solid.volume_mm3,
                solid.mass_g(model.density_g_cm3),
                solid.genus,
                solid.num_tri,
            ),
        }],
        solid,
    ))
}

pub const M11C_MODEL_SRC: &str = include_str!("../../../examples/m11c-mates.pcm");
pub const M11C_MODEL_NAME: &str = "examples/m11c-mates.pcm";

/// M11c render gate scene: BEFORE (as written) vs AFTER (M11c mates
/// solved) side by side, off ONE example file. Left group: steel plate
/// A5, copper block A6 floating 28 mm above the plate top plane, amber
/// post A7 floating 28 mm off its axial station, violet pin A8 14 mm
/// outside its sphere. Right group: blue plate, green block BIT-EXACT
/// on the plate top (coincident_plane), orange post on the ground line
/// at the pinned station (coincident_axis + distance_axial), magenta
/// pin slid onto the sphere (distance). The pixel probes in the test
/// re-derive the three mate drops from blob centers.
pub fn m11c_capture_scene()
-> Result<(Vec<SceneItem>, physcad::csg::Solid, physcad::csg::Solid), String> {
    use physcad::timeline::FeatureId;
    let before_model = parse_model(M11C_MODEL_SRC, M11C_MODEL_NAME).map_err(|e| e.to_string())?;
    let mut after_model = before_model.clone();
    let js = physcad::joint::solve_joints(&mut after_model)?;
    if !js.all_solved {
        return Err("m11c demo must solve cleanly".into());
    }
    let evb = physcad::csg::evaluate_dag_with(&before_model.graph, &before_model.sketches)
        .map_err(|e| e.0.to_string())?;
    let eva = physcad::csg::evaluate_dag_with(&after_model.graph, &after_model.sketches)
        .map_err(|e| e.0.to_string())?;

    let bbox = |s: &physcad::csg::Solid| -> ([f32; 3], [f32; 3]) {
        let (mut lo, mut hi) = ([f32::MAX; 3], ([f32::MIN; 3]));
        for p in &s.mesh.positions {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        (lo, hi)
    };
    let (blo, bhi) = bbox(&evb.root);
    let (alo, ahi) = bbox(&eva.root);
    let span = (bhi[0] - blo[0])
        .max(bhi[1] - blo[1])
        .max(bhi[2] - blo[2])
        .max(ahi[0] - alo[0])
        .max(ahi[1] - alo[1])
        .max(ahi[2] - alo[2])
        .max(1e-6);
    let scale = 4.4 / span;
    let group_t = |lo: [f32; 3], hi: [f32; 3], side: f32| -> Vec3 {
        Vec3::new(
            -(lo[0] + hi[0]) * 0.5 * scale + side,
            -lo[1] * scale,
            -(lo[2] + hi[2]) * 0.5 * scale,
        )
    };
    let tb = group_t(blo, bhi, -3.1);
    let ta = group_t(alo, ahi, 3.1);
    let item = |ev: &physcad::csg::Evaluated,
                graph: &physcad::timeline::Timeline,
                id: FeatureId,
                color: [f32; 3],
                t: Vec3|
     -> Result<SceneItem, String> {
        let m = ev
            .solids
            .get(&id)
            .ok_or_else(|| format!("component {id} not evaluated"))?;
        let s = physcad::csg::solid_from_manifold(m);
        Ok(SceneItem {
            name: graph
                .feature(id)
                .map(|f| f.name.clone())
                .unwrap_or_default(),
            mesh: s.mesh,
            translation: t,
            scale,
            color,
            info: format!("A{} V {:.3} mm^3", id.0, s.volume_mm3),
        })
    };
    let steel = [0.52, 0.55, 0.60];
    let items = vec![
        item(&evb, &before_model.graph, FeatureId(5), steel, tb)?, // before plate
        item(
            &evb,
            &before_model.graph,
            FeatureId(6),
            [0.80, 0.52, 0.25],
            tb,
        )?, // before block (floating)
        item(
            &evb,
            &before_model.graph,
            FeatureId(7),
            [0.95, 0.78, 0.15],
            tb,
        )?, // before post (off-station)
        item(
            &evb,
            &before_model.graph,
            FeatureId(8),
            [0.55, 0.30, 0.85],
            tb,
        )?, // before pin (off-sphere)
        item(
            &eva,
            &after_model.graph,
            FeatureId(5),
            [0.30, 0.45, 0.80],
            ta,
        )?, // after plate
        item(
            &eva,
            &after_model.graph,
            FeatureId(6),
            [0.25, 0.70, 0.35],
            ta,
        )?, // after block (ON the plane)
        item(
            &eva,
            &after_model.graph,
            FeatureId(7),
            [0.15, 0.75, 0.80],
            ta,
        )?, // after post (at the station)
        item(
            &eva,
            &after_model.graph,
            FeatureId(8),
            [0.85, 0.25, 0.55],
            ta,
        )?, // after pin (ON the sphere)
    ];
    Ok((items, evb.root, eva.root))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn m5_scene_solids_are_closed_with_exact_bushing_volume() {
        let items = m5_scene().expect("m5 demo model must build");
        assert_eq!(items.len(), 2);
        for item in &items {
            let (v, e, f) = item
                .mesh
                .closed_manifold_check()
                .unwrap_or_else(|why| panic!("{}: {why}", item.name));
            let chi = v as i64 - e as i64 + f as i64;
            assert_eq!(chi, 0, "{}: single genus-1 shell", item.name);
        }
        // the bushing at render tessellation (96-step full sweep) has an
        // EXACT polyhedral volume: (A_96(14) - A_96(10)) * 8
        let b = m5_revolve_solid().unwrap();
        let exact = (0.5 * 96.0 * 196.0 * (std::f64::consts::TAU / 96.0).sin()
            - 0.5 * 96.0 * 100.0 * (std::f64::consts::TAU / 96.0).sin())
            * 8.0;
        let dev = (b.volume_mm3 - exact).abs();
        eprintln!(
            "m5 bushing: V={:.9} exact={:.9} dev {dev:.3e}",
            b.volume_mm3, exact
        );
        assert!(dev < 1e-6, "bushing exact-polyhedral dev {dev:.3e}");
    }

    #[test]
    fn sample_scene_primitives_are_closed_manifolds() {
        for item in sample_scene() {
            item.mesh
                .closed_manifold_check()
                .unwrap_or_else(|e| panic!("{}: {e}", item.name));
        }
    }

    #[test]
    fn csg_demo_scene_mesh_is_closed_and_volumes_match_kernel() {
        let items = csg_demo_scene().expect("demo model must build");
        assert_eq!(items.len(), 2);
        for item in &items {
            let (v, e, f) = item.mesh.closed_manifold_check().unwrap();
            let chi = v as i64 - e as i64 + f as i64;
            // Bored plate (genus 1 through-hole) and solid torus ring both
            // have single-shell chi = 0.
            assert_eq!(chi, 0, "{}: single genus-1 shell", item.name);
        }
        // Kernel torus vs analytic 2*pi^2*R*r^2 at RENDER tessellation
        // (96x48): inscribed-polygon slop is ~1e-3 relative here — the
        // 1e-6 analytic gates run in crates/physcad/tests/m3_gates.rs.
        let t = torus_demo_solid().unwrap();
        let analytic = 2.0 * std::f64::consts::PI * std::f64::consts::PI * 8.0 * 2.0 * 2.0;
        let rel = (t.volume_mm3 - analytic).abs() / analytic;
        eprintln!(
            "render torus: kernel V={:.4} analytic {analytic:.4} rel {rel:.3e}, genus {}",
            t.volume_mm3, t.genus
        );
        assert!(rel < 2e-2, "render-tessellation torus rel {rel:.3e}");
        assert_eq!(t.genus, 1, "kernel torus is genus 1");
    }

    #[test]
    fn sketch_demo_scene_all_face_normals_point_up() {
        let items = sketch_demo_scene().expect("sketch demo must solve and build");
        // 8 points + 4 rectangle lines + 1 fillet circle + 1 quarter arc
        assert_eq!(items.len(), 14);
        let mut tris = 0usize;
        for item in &items {
            for tri in item.mesh.indices.chunks(3) {
                let p = [0, 1, 2].map(|k| glam::Vec3::from(item.mesh.positions[tri[k] as usize]));
                let n = (p[1] - p[0]).cross(p[2] - p[0]);
                assert!(
                    n.dot(Vec3::Y) > 0.0,
                    "{}: ribbon triangle faces down",
                    item.name
                );
                let stored = item.mesh.normals[tri[0] as usize];
                assert!(
                    (stored[1] - 1.0).abs() < 1e-3
                        && stored[0].abs() < 1e-3
                        && stored[2].abs() < 1e-3,
                    "{}: stored normal {stored:?}",
                    item.name
                );
                tris += 1;
            }
        }
        eprintln!("sketch demo: {} items, {tris} triangles", items.len());
        // 55-seg circle + 13-seg arc + 4 line quads + 8 hex dots = 192
        assert_eq!(tris, 192, "tessellation count must match chord tol");
    }
}
