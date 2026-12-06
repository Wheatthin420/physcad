// physcad CLI (M3): build a model file, print readout, export STL.
use std::path::PathBuf;
use std::process::ExitCode;

use physcad::csg;
use physcad::model;
use physcad::stl;

fn usage() -> ! {
    eprintln!(
        "usage: physcad build MODEL.pcm [--stl OUT.stl]\n\
         \x20 builds the scripted model (params + expressions + CSG) and\n\
         \x20 prints volume/mass/genus/triangle readout\n\
         \n\
         physcad edit MODEL.pcm [--suppress NAME] [--unsuppress NAME]\n\
         \x20            [--move NAME POS] [--pushpull FACE_KEY DELTA_MM] [--out OUT.pcm]\n\
         \x20 M8: suppress/reorder/push-pull on the feature timeline;\n\
         \x20 FACE_KEY is a build readout name, e.g. F2:wall:cyl\n\
         \n\
         physcad sketch MODEL.pcm SKETCH [--trim NAME:T0:T1]\n\
         \x20               [--extend NAME:TARGET:start|end] [--offset L1+L2+..:DIST]\n\
         \x20               [--fillet LA:LB:R] [--out EDITED.pcm]\n\
         \x20 M9: sketch edit ops (solved first, ops applied in flag order;\n\
         \x20 --out writes the edited sketch as inline .pcm statements)\n\
         \n\
         physcad bom MODEL.pcm\n\
         \x20 M11: deterministic bill of materials of an assembly file\n\
         \x20 (rows by shared body definition, quantities, exact volumes;\n\
         \x20 component keys A<id>, body keys B<id> — docs/NAMING.md)\n\
         \n\
         physcad interference MODEL.pcm\n\
         \x20 M11: pairwise component interference via kernel AND; designed\n\
         \x20 overlaps report their exact overlap volume, face contact 0.0\n\
         \x20 M12d: interacting pairs are face-pair attributed with NAMING\n\
         \x20 keys (bracketing faces for overlaps, touch pairs at 0.0)\n\
         \n\
         physcad solve MODEL.pcm [--out SOLVED.pcm]\n\
         \x20 M11b: place-from-joint solve (fixed = exact transform copy;\n\
         \x20 coincident_axis = 6-DOF LM on the shared sketch-solver core),\n\
         \x20 then interference re-checked on the SOLVED placement; under-\n\
         \x20 constrained DOFs are reported (WARN + canonical fill), never\n\
         \x20 hidden; --out writes the solved model as canonical .pcm"
    );
    std::process::exit(2);
}

/// M9: the sketch verb — solve the named sketch, apply graph-edit ops
/// in flag order, print the entity readout, optionally write the edited
/// sketch as inline .pcm (`model::sketch_pcm`).
fn sketch_main(args: Vec<String>) -> Result<(), String> {
    let mut it = args.into_iter();
    let Some(file) = it.next() else { usage() };
    let Some(sketch_name) = it.next() else {
        return Err("physcad sketch needs MODEL.pcm and SKETCH names".into());
    };
    enum Op {
        Trim(String, f64, f64),
        Extend(String, String, physcad::sketch::ops::EndAt),
        Offset(Vec<String>, f64),
        Fillet(String, String, f64),
    }
    let mut ops: Vec<Op> = Vec::new();
    let mut out: Option<PathBuf> = None;
    let triple = |a: &str, spec: &str, n: usize| -> Result<Vec<String>, String> {
        let parts: Vec<String> = spec.split(':').map(|s| s.to_string()).collect();
        if parts.len() != n {
            return Err(format!(
                "{a} needs {n} colon-separated fields, got {spec:?}"
            ));
        }
        Ok(parts)
    };
    while let Some(a) = it.next() {
        match a.as_str() {
            "--trim" => {
                let p = triple(&a, &it.next().ok_or("--trim needs NAME:T0:T1")?, 3)?;
                ops.push(Op::Trim(
                    p[0].clone(),
                    p[1].parse().map_err(|_| "trim t0 must be a number")?,
                    p[2].parse().map_err(|_| "trim t1 must be a number")?,
                ));
            }
            "--extend" => {
                let p = triple(&a, &it.next().ok_or("--extend needs NAME:TARGET:END")?, 3)?;
                let at = match p[2].as_str() {
                    "start" => physcad::sketch::ops::EndAt::Start,
                    "end" => physcad::sketch::ops::EndAt::End,
                    other => return Err(format!("extend end must be start|end, got {other:?}")),
                };
                ops.push(Op::Extend(p[0].clone(), p[1].clone(), at));
            }
            "--offset" => {
                let spec = it.next().ok_or("--offset needs NAMES:DIST")?;
                let (names, d) = spec.rsplit_once(':').ok_or("--offset NAMES:DIST")?;
                ops.push(Op::Offset(
                    names.split('+').map(|s| s.to_string()).collect(),
                    d.parse().map_err(|_| "offset distance must be a number")?,
                ));
            }
            "--fillet" => {
                let p = triple(&a, &it.next().ok_or("--fillet needs LA:LB:R")?, 3)?;
                ops.push(Op::Fillet(
                    p[0].clone(),
                    p[1].clone(),
                    p[2].parse().map_err(|_| "fillet radius must be a number")?,
                ));
            }
            "--out" => {
                let Some(p) = it.next() else {
                    return Err("--out requires a path".into());
                };
                out = Some(PathBuf::from(p));
            }
            other => return Err(format!("unknown argument {other:?}")),
        }
    }

    let src = std::fs::read_to_string(&file).map_err(|e| format!("cannot read {file}: {e}"))?;
    let m = model::parse_model(&src, &file).map_err(|e| e.to_string())?;
    let sk = m
        .sketches
        .iter()
        .find(|s| s.name == sketch_name)
        .ok_or_else(|| format!("model has no sketch {sketch_name:?}"))?
        .clone();
    let (mut sk, rep) = physcad::sketch::solver::solve(&sk);
    if rep.status != physcad::sketch::solver::SolveStatus::Solved {
        return Err(format!(
            "sketch {sketch_name} must solve before editing: {rep}"
        ));
    }
    println!("sketch:       {sketch_name} (solved: {rep})");
    for op in ops {
        let ed = match op {
            Op::Trim(name, t0, t1) => {
                physcad::sketch::ops::trim(&sk, &name, t0, t1).map_err(|e| e.to_string())?
            }
            Op::Extend(name, target, at) => {
                physcad::sketch::ops::extend(&sk, &name, &target, at).map_err(|e| e.to_string())?
            }
            Op::Offset(names, d) => {
                let refs: Vec<&str> = names.iter().map(|s| s.as_str()).collect();
                physcad::sketch::ops::offset(&sk, &refs, d).map_err(|e| e.to_string())?
            }
            Op::Fillet(a, b, r) => {
                physcad::sketch::ops::fillet(&sk, &a, &b, r).map_err(|e| e.to_string())?
            }
        };
        sk = ed.sketch;
        if !ed.touched.is_empty() {
            println!(
                "  touched constraints (kept, review before re-solving): {}",
                ed.touched.join(", ")
            );
        }
    }
    println!("entities:     {}", sk.entities.len());
    for (i, (n, e)) in sk.entities.iter().enumerate() {
        if matches!(e, physcad::sketch::Entity::Point { .. }) {
            let p = sk.point(i);
            println!("  {n:<16} point ({:.4}, {:.4})", p[0], p[1]);
        } else {
            println!("  {n:<16} {}", physcad::sketch::entity_kind(e));
        }
    }
    println!("constraints:  {}", sk.constraints.len());
    if let Some(path) = out {
        let pcm = model::sketch_pcm(&sk);
        std::fs::write(&path, &pcm).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
        println!("out:          {}", path.display());
    }
    Ok(())
}

/// M8: the edit verb — apply timeline ops in order, print the edited
/// readout, optionally write a canonical .pcm (value-inlined; ids pinned).
fn edit_main(args: Vec<String>) -> Result<(), String> {
    let mut it = args.into_iter();
    let Some(file) = it.next() else { usage() };
    let mut ops: Vec<(String, String, Option<String>)> = Vec::new();
    let mut out: Option<PathBuf> = None;
    while let Some(a) = it.next() {
        match a.as_str() {
            "--suppress" | "--unsuppress" => {
                let Some(n) = it.next() else {
                    return Err(format!("{a} requires a feature name"));
                };
                ops.push((a.clone(), n, None));
            }
            "--move" => {
                let Some(n) = it.next() else {
                    return Err("--move requires NAME POS".into());
                };
                let Some(p) = it.next() else {
                    return Err("--move requires NAME POS".into());
                };
                ops.push((a.clone(), n, Some(p)));
            }
            "--pushpull" => {
                let Some(k) = it.next() else {
                    return Err("--pushpull requires FACE_KEY DELTA".into());
                };
                let Some(d) = it.next() else {
                    return Err("--pushpull requires FACE_KEY DELTA".into());
                };
                ops.push((a.clone(), k, Some(d)));
            }
            "--out" => {
                let Some(p) = it.next() else {
                    return Err("--out requires a path".into());
                };
                out = Some(PathBuf::from(p));
            }
            other => return Err(format!("unknown argument {other:?}")),
        }
    }

    let src = std::fs::read_to_string(&file).map_err(|e| format!("cannot read {file}: {e}"))?;
    let mut m = model::parse_model(&src, &file).map_err(|e| e.to_string())?;
    for (op, arg, extra) in ops {
        match op.as_str() {
            "--suppress" | "--unsuppress" => {
                let id = m
                    .graph
                    .find(&arg)
                    .ok_or_else(|| format!("no feature named {arg:?}"))?;
                m.graph.set_suppressed(id, op == "--suppress")?;
            }
            "--move" => {
                let id = m
                    .graph
                    .find(&arg)
                    .ok_or_else(|| format!("no feature named {arg:?}"))?;
                let pos = extra
                    .unwrap()
                    .parse::<usize>()
                    .map_err(|_| "move position must be an integer")?;
                m.graph.move_to(id, pos)?;
            }
            "--pushpull" => {
                let d = extra
                    .unwrap()
                    .parse::<f64>()
                    .map_err(|_| "push/pull delta must be a number")?;
                let fid = m.graph.push_pull(&arg, d)?;
                println!("pushpull:   {arg} on {fid} by {d} mm");
            }
            other => unreachable!("unknown op {other}"),
        }
    }

    println!("model:        {file} (edited)");
    for (i, f) in m.graph.features.iter().enumerate() {
        println!(
            "  #{i:<2} {} {:<12}{}",
            f.id,
            f.name,
            if f.suppressed { " [suppressed]" } else { "" }
        );
    }
    if let Some(rid) = m.graph.root() {
        let s = csg::evaluate_with(&m.graph, &m.sketches).map_err(|e| e.to_string())?;
        println!(
            "root:         {}",
            m.graph
                .feature(rid)
                .map(|f| f.name.clone())
                .unwrap_or_default()
        );
        println!("volume_mm3:   {:.6}", s.volume_mm3);
    }
    if let Some(path) = out {
        let pcm = model::canonical_pcm(&m)?;
        std::fs::write(&path, &pcm).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
        println!("out:          {}", path.display());
    }
    Ok(())
}

/// M11b: the solve verb — place-from-joint solve, then the interference
/// report re-run on the SOLVED placement (scope C composition). Exit is
/// nonzero when any joint is UNSOLVED (the report still prints first —
/// honest failure, never a silent partial write).
fn solve_main(args: Vec<String>) -> Result<(), String> {
    let mut it = args.into_iter();
    let Some(file) = it.next() else { usage() };
    let mut out: Option<PathBuf> = None;
    while let Some(a) = it.next() {
        match a.as_str() {
            "--out" => {
                let Some(p) = it.next() else {
                    return Err("--out requires a path".into());
                };
                out = Some(PathBuf::from(p));
            }
            other => return Err(format!("unknown argument {other:?}")),
        }
    }
    let src = std::fs::read_to_string(&file).map_err(|e| format!("cannot read {file}: {e}"))?;
    let m = model::parse_model(&src, &file).map_err(|e| e.to_string())?;
    let (text, js) = physcad::joint::solve_text(&m, &file)?;
    print!("{text}");
    if let Some(path) = out {
        let mut sm = m.clone();
        physcad::joint::solve_joints(&mut sm)?;
        let pcm = model::canonical_pcm(&sm)?;
        std::fs::write(&path, pcm).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
        println!("solved pcm:   {}", path.display());
    }
    if !js.all_solved {
        return Err(format!(
            "{} joint(s) UNSOLVED — placements not written back for those movers",
            js.unsolved_count()
        ));
    }
    Ok(())
}

fn run(args: Vec<String>) -> Result<(), String> {
    let mut it = args.into_iter();
    let Some(verb) = it.next() else { usage() };
    if verb == "edit" {
        return edit_main(it.collect());
    }
    if verb == "sketch" {
        return sketch_main(it.collect());
    }
    if verb == "solve" {
        return solve_main(it.collect());
    }
    // M11: the assembly report verbs — one file argument, deterministic text.
    if verb == "bom" || verb == "interference" {
        let Some(file) = it.next() else { usage() };
        if it.next().is_some() {
            return Err(format!("{verb} takes only MODEL.pcm"));
        }
        let src = std::fs::read_to_string(&file).map_err(|e| format!("cannot read {file}: {e}"))?;
        let m = model::parse_model(&src, &file).map_err(|e| e.to_string())?;
        let text = if verb == "bom" {
            physcad::assembly::bom_text(&m, &file)?
        } else {
            physcad::assembly::interference_text(&m, &file)?
        };
        print!("{text}");
        return Ok(());
    }
    if verb != "build" {
        usage();
    }
    let Some(file) = it.next() else { usage() };
    let mut stl_out: Option<PathBuf> = None;
    while let Some(a) = it.next() {
        match a.as_str() {
            "--stl" => {
                let Some(p) = it.next() else {
                    return Err("--stl requires a path".into());
                };
                stl_out = Some(PathBuf::from(p));
            }
            other => return Err(format!("unknown argument {other:?}")),
        }
    }

    let src = std::fs::read_to_string(&file).map_err(|e| format!("cannot read {file}: {e}"))?;
    let m = model::parse_model(&src, &file).map_err(|e| e.to_string())?;

    println!("model:        {file}");
    println!("features:     {}", m.graph.features.len());
    for (i, feat) in m.graph.features.iter().enumerate() {
        let name = feat.name.clone();
        let id = feat.id;
        let kind = match &feat.op {
            csg::GeoNode::Box { .. } => "box",
            csg::GeoNode::Cylinder { .. } => "cylinder",
            csg::GeoNode::Sphere { .. } => "sphere",
            csg::GeoNode::Torus { .. } => "torus",
            csg::GeoNode::Extrude { sketch, .. } => {
                println!("  #{i:<2} {id} {name:<12} extrude(sketch {sketch})");
                continue;
            }
            csg::GeoNode::Revolve { sketch, axis, .. } => {
                println!("  #{i:<2} {id} {name:<12} revolve(sketch {sketch} about {axis})");
                continue;
            }
            csg::GeoNode::Move { .. } => "move",
            csg::GeoNode::Mirror { node, plane } => {
                let nn = |id| {
                    m.graph
                        .feature(id)
                        .map(|f| f.name.clone())
                        .unwrap_or_else(|| format!("{id}"))
                };
                println!(
                    "  #{i:<2} {id} {name:<12} mirror({} over {})",
                    nn(*node),
                    nn(*plane)
                );
                continue;
            }
            csg::GeoNode::RectPattern {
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
                let nn = |id| {
                    m.graph
                        .feature(id)
                        .map(|f| f.name.clone())
                        .unwrap_or_else(|| format!("{id}"))
                };
                println!(
                    "  #{i:<2} {id} {name:<12} rectpattern({}, {nx} x {ny}, u=({ux}, {uy}, {uz}), v=({vx}, {vy}, {vz}))",
                    nn(*node)
                );
                continue;
            }
            csg::GeoNode::CircPattern {
                node,
                axis,
                count,
                step_deg,
            } => {
                let nn = |id| {
                    m.graph
                        .feature(id)
                        .map(|f| f.name.clone())
                        .unwrap_or_else(|| format!("{id}"))
                };
                println!(
                    "  #{i:<2} {id} {name:<12} circpattern({}, {count} x {step_deg} deg about {})",
                    nn(*node),
                    nn(*axis)
                );
                continue;
            }
            csg::GeoNode::Component { body, x, y, z } => {
                let nn = |id| {
                    m.graph
                        .feature(id)
                        .map(|f| f.name.clone())
                        .unwrap_or_else(|| format!("{id}"))
                };
                println!(
                    "  #{i:<2} {id} {name:<12} component({}, {x}, {y}, {z})",
                    nn(*body)
                );
                continue;
            }
            csg::GeoNode::RotComponent {
                body,
                axis,
                deg,
                x,
                y,
                z,
            } => {
                let nn = |id| {
                    m.graph
                        .feature(id)
                        .map(|f| f.name.clone())
                        .unwrap_or_else(|| format!("{id}"))
                };
                println!(
                    "  #{i:<2} {id} {name:<12} rotcomponent({}, {}, {deg} deg, {x}, {y}, {z})",
                    nn(*body),
                    nn(*axis)
                );
                continue;
            }
            csg::GeoNode::Assembly { parts } => {
                let nn = |id| {
                    m.graph
                        .feature(id)
                        .map(|f| f.name.clone())
                        .unwrap_or_else(|| format!("{id}"))
                };
                println!(
                    "  #{i:<2} {id} {name:<12} assembly({})",
                    parts.iter().map(|p| nn(*p)).collect::<Vec<_>>().join(", ")
                );
                continue;
            }
            csg::GeoNode::Placed {
                body,
                x,
                y,
                z,
                rx,
                ry,
                rz,
            } => {
                let nn = |id| {
                    m.graph
                        .feature(id)
                        .map(|f| f.name.clone())
                        .unwrap_or_else(|| format!("{id}"))
                };
                println!(
                    "  #{i:<2} {id} {name:<12} placed({}, {x}, {y}, {z}, {rx}, {ry}, {rz})",
                    nn(*body)
                );
                continue;
            }
            csg::GeoNode::Joint {
                kind,
                a,
                b,
                comp,
                d,
            } => {
                let kind = match kind {
                    physcad::timeline::JointKind::Fixed => "fixed",
                    physcad::timeline::JointKind::CoincidentAxis => "coincident_axis",
                    physcad::timeline::JointKind::CoincidentPlane => "coincident_plane",
                    physcad::timeline::JointKind::Distance => "distance",
                    physcad::timeline::JointKind::DistanceAxial => "distance_axial",
                };
                let comp = comp.map(|c| format!(", {c}")).unwrap_or_default();
                let d = if matches!(kind, "distance" | "distance_axial")
                    || (kind == "coincident_plane" && *d != 0.0)
                {
                    format!(", {d}")
                } else {
                    String::new()
                };
                println!(
                    "  #{i:<2} {id} {name:<12} joint({kind}, {a}, {b}{comp}{d}) [solver: physcad solve]"
                );
                continue;
            }
            csg::GeoNode::Union { .. } => "union",
            csg::GeoNode::Cut { .. } => "cut",
            csg::GeoNode::Intersect { .. } => "intersect",
            csg::GeoNode::CPlane { plane } => {
                let what = match plane {
                    physcad::timeline::PlaneDef::PointNormal { p, n } => format!(
                        "cplane point ({}, {}, {}) normal ({}, {}, {})",
                        p[0], p[1], p[2], n[0], n[1], n[2]
                    ),
                    physcad::timeline::PlaneDef::SketchCline { sketch, cline } => {
                        format!("cplane vertical through cline {cline} (sketch {sketch})")
                    }
                };
                println!("  #{i:<2} {id} {name:<12} {what}");
                continue;
            }
            csg::GeoNode::CAxis { axis } => {
                let what = match axis {
                    physcad::timeline::AxisDef::TwoPoints { a, b } => format!(
                        "caxis ({}, {}, {}) -> ({}, {}, {})",
                        a[0], a[1], a[2], b[0], b[1], b[2]
                    ),
                    physcad::timeline::AxisDef::SketchCline { sketch, cline } => {
                        format!("caxis lifted from cline {cline} (sketch {sketch})")
                    }
                };
                println!("  #{i:<2} {id} {name:<12} {what}");
                continue;
            }
        };
        println!("  #{i:<2} {id} {name:<12} {kind}");
    }

    // M4: solve every sketch in the file; diagnostics, never a panic.
    if !m.sketches.is_empty() {
        println!("sketches:     {}", m.sketches.len());
    }
    for sk in &m.sketches {
        let (_solved, rep) = physcad::sketch::solver::solve(sk);
        println!(
            "  {} ({} entities, {} constraints): {}",
            sk.name,
            sk.entities.len(),
            sk.constraints.len(),
            rep
        );
        if rep.status != physcad::sketch::solver::SolveStatus::Solved {
            eprintln!(
                "warning: sketch {:?} did not converge: {}",
                sk.name, rep.message
            );
        }
        if rep.dof > 0 {
            eprintln!(
                "note: sketch {:?} under-constrained: {} dof",
                sk.name, rep.dof
            );
        }
    }

    let Some(root_id) = m.graph.root() else {
        // sketch-only file: the readout above is the whole story
        return Ok(());
    };
    println!(
        "root:         {}",
        m.graph
            .feature(root_id)
            .map(|f| f.name.clone())
            .unwrap_or_default()
    );
    let s = csg::evaluate_with(&m.graph, &m.sketches).map_err(|e| e.to_string())?;
    println!("volume_mm3:   {:.6}", s.volume_mm3);
    println!(
        "mass_g:       {:.4}   (density {:.3} g/cm^3)",
        s.mass_g(m.density_g_cm3),
        m.density_g_cm3
    );
    println!("genus:        {}", s.genus);
    println!("triangles:    {}", s.num_tri);

    // M6: named faces — identity survives rebuilds (docs/NAMING.md).
    println!("named_faces:  {}", s.faces.len());
    for f in &s.faces {
        println!(
            "  {:<28} tris={:<7} area={:>11.4} mm^2  centroid=({:>9.3}, {:>9.3}, {:>9.3})",
            f.key, f.num_tris, f.area_mm2, f.centroid[0], f.centroid[1], f.centroid[2]
        );
    }
    let unmatched = s.faces.iter().filter(|f| !f.feature.is_real()).count();
    if unmatched > 0 {
        eprintln!(
            "warning: {unmatched} unmatched triangle group(s): the naming heuristic \
             could not bind every face — see docs/NAMING.md failure modes"
        );
    }

    if let Some(path) = stl_out {
        let bytes = stl::to_stl_binary(&s.mesh);
        std::fs::write(&path, &bytes)
            .map_err(|e| format!("cannot write {}: {e}", path.display()))?;
        println!("stl:          {} ({} bytes)", path.display(), bytes.len());
    }
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        usage();
    }
    match run(args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}
