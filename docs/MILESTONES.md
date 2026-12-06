# MILESTONES.md — status per rung (ladder defined in physcad-mission skill)

| # | Milestone | Status | Date | Evidence |
|---|---|---|---|---|
| 1 | SURVEY.md field survey + shortlist | DONE | 2026-11-24 | docs/SURVEY.md; all licenses read from project LICENSE files + crates.io API same day |
| 2 | Viewer shell (wgpu + egui, orbit, primitives, screenshot) | DONE | 2026-11-24 | crates/physcad + crates/physcad-view; docs/m2-capture.png (1280x720, llvmpipe Cpu/Vulkan adapter, sha256 in commit msg body); LICENSES.md opened |
| 3 | Mesh kernel slice (manifold3d CSG → STL, params+expressions) | DONE | 2026-11-24 | crates/physcad {expr,tess,csg,model,stl}.rs + src/bin/physcad.rs; crates/physcad/tests/m3_gates.rs (7 analytic volume gates + mass gate + bit-stability, incl. torus); crates/physcad-view/tests/csg_capture.rs (headless render of CSG result incl. kernel torus + exact-polyhedral volume check); examples/bore-plate.pcm + examples/torus-plate.pcm; docs/m3-csg.png; evidence below |
| 4 | Sketches + constraint solver (own LM; slvs blocked GPL-3.0) | DONE | 2026-11-24 | crates/physcad/src/sketch/{mod,solver}.rs (dual-number exact Jacobians, dense LM, Jacobi-eigen rank/DOF, Gram-Schmidt named redundancy) + .pcm sketch grammar in model.rs + examples/sketch-bracket.pcm + crates/physcad/tests/sketch_gates.rs (10 gates, residuals below) + crates/physcad-view/tests/m4_sketch_capture.rs (headless wgpu render of solved sketch; docs/m4-sketch.png). Developed on branch `m4-sketch` (concurrent M3-torus session held the tree), fast-forward merged to main 2026-11-24 |
| 5 | Extrude/revolve from closed sketch loops | DONE | 2026-11-24 | crates/physcad/src/sketch/loops.rs (weld+walk+nesting) + src/sweep.rs (own bridge+ear-clip cap triangulator, extrude/revolve mesh builders) + Mesh64::closed_manifold_check + GeoNode::Extrude/Revolve + .pcm grammar + examples/sketch-plate.pcm (solved sketch -> extrude -> CSG cut) + crates/physcad/tests/m5_gates.rs (11 gates; exact-polyhedral devs 0.0..1.8e-11, torus-poly rel 5.7e-3 < 6e-3 bound w/ 4x convergence) + crates/physcad-view/tests/m5_capture.rs (headless render, bore see-through probe, STL round trip; docs/m5-extrude-csg.png). Developed on branch `m5-sweep` (worktree ~/physcad-m5; concurrent repair session held main), merged to main. B-rep migration stays a documented decision point. Evidence below |
| 6 | Timeline data model + stable topology naming | DONE | 2026-11-24 | crates/physcad/src/timeline.rs (FeatureId + Timeline + insert_at/rename edit ops) + src/naming.rs (analytic FaceRecords per feature: Plane/Cylinder/Sphere/Cone/Torus; triangle re-identification + component grouping) + GeoNode operands upgraded positional usize -> FeatureId + `NAME@K` id pins in .pcm + Solid.faces readout in CLI. Mesh-based continuity heuristic, no B-rep (decision + algorithm + failure modes FM-1..FM-7 in docs/NAMING.md). crates/physcad/tests/m6_gates.rs: 12 gates incl. the DoD re-bind suite (param edit w60->80: same 7 keys, +x centroid 30->40, bore wall fixed; mid-tree rename bore->hole: keys AND centroids identical; mid-tree insertion: keys identical bit-identical centroids; extrude walls named by sketch entity; revolve cyl/plane/cone families; 180-deg cap coincidence pinned as deterministic FM-3). Evidence below |
| 7 | CAM draft (adaptive pocket → GRBL-dialect G-code + sim) | DONE | 2026-11-24 | crates/physcad/src/cam/{mod,gcode,plan,sim,feeds}.rs + Solid.table face-binding for CAM ops + examples/pocket-plate.pcm (non-convex C + island) + crates/physcad/tests/m7_gates.rs (3 gates: computed feeds; full pipeline = plan -> emit -> OUR grammar gate -> THIRD-PARTY `gcode` crate parse -> manifold sim vs CSG boolean, vol diff 0.39% < 3% bound, gouge 0.40% < 0.5% bound, coverage self-cert 0.048 mm < 0.1 mm; face-key binding survives param edit t12->t15: whole bound path shifts +1.5 mm exactly) + docs/CAM.md (dialect subset table, every claim cited to grbl wiki/source + Harvey Tool chart) + docs/m7-toolpath.png (rendered from the sim's PARSED segments, pixel probes assert). Evidence below |
| 8 | Timeline UX: suppress / reorder / edit-suppressed + direct Push/Pull (+ GUI windows M8b/M8c) | DONE | 2026-12-05 | Feature.suppressed + set_suppressed/move_to/set_op/push_pull + `!` marker + canonical_pcm + CLI `physcad edit` + physcad-view timeline window (same engine verbs) + m8_gates + m8b_smoke. Evidence: M8/M8b/M8c sections below |
| 9 | Sketch depth: 4 entity kinds + 7 constraints + trim/extend/offset/fillet-at-sketch | DONE | 2026-12-06 | A+B+C shipped: Entity::{Ellipse,Spline,Polygon,Construction} + grammar (ellipse/spline/polygon/rect/cline) + region/extrude/revolve integration; Constraint::{Parallel,Perpendicular,Equal*,Concentric,On*,Symmetric,EqualSpacing} with dual-number Jacobians; sketch::ops trim/extend/offset/fillet-at-sketch (graph edits, touched-constraint report) + `physcad sketch` CLI verb + sketch_pcm re-emission (points-first order, $-helpers renamed). m9_gates.rs 19 tests (exact-poly devs 0.0; constraint gates max|res| ≤ 3.9e-13; op gates: miter (8,2) shared point, corner-fillet tangent/center exact to 1e-9, emit round-trip solves, rect self-anchors hidden $-corners to dof 0 via new aligned_h/aligned_v). D: examples/m9-sketch.pcm (every entity kind + M9 constraint set, 56 eqs/56 params rank 56 dof 0, max|res| 4.2e-14) through the headless wgpu capture stage — m9_capture.rs pixel probes (teal 1579, green ellipse 434, violet spline 156, amber dashed clines 245 with 4-run scanline proving the gaps, red dots 280); docs/m9-sketch.png sha256 7d752156e3791b9b91fbb5204432a785c2407a7e81c8fbb1379ec375a10cfc9e. E: ledger recount 9/27/186=222 verified row-by-row; stale roadmap claims in 'What the numbers actually say' corrected to shipped-state. Evidence: M9 section below. |
| 10 | Pattern (rect/circular) + mirror + model-level construction planes/axes — engine, naming, grammar, render | DONE | 2026-12-06 | A: `cplane()`/`caxis()` timeline citizens (pinned/renameable/suppressible, never root, refused as boolean/move operands, MODEL_FILE.md M10-A, viewer glyphs ◫/↕). B: `GeoNode::Mirror` over a named cplane (point-normal or vertical-through-sketch-cline, resolved vs the SOLVED sketch): det(−1) mesh reflection + winding swap gated by mandatory `closed_manifold_check()`, analytic `Surface::reflect` for all 5 record families, exact-double volumes. C: `rectpattern`/`circpattern` duplicate the DAG (cached manifold + analytic records per instance; overlap unions exact not summed; 8×45° centroid rotation rel dev 0.000e0; ≤4096-instance guard). D: NAMING.md M10 section + bit-determinism/suppress-reorder/FM-1-honesty gates. E: .pcm verbs with parse-time operand-kind checks + CLI readout + examples/m10-pattern.pcm + m10_capture.rs (10 named cylindrical faces vs 1 bore-plate baseline, genus 10, exact-polyhedron volume rel dev 1.33e-16, ring+grid scanline see-through islands, mirrored-lug past-edge window 225/225 solid) + docs/m10-pattern.png. m10_gates.rs 12 gates + 3 unit tests + 1 capture gate; 188 tests green (FMT/CLIPPY/TEST rc 0); ledger recount 9/29/184=222 verified row-by-row. No kernel/B-rep, no GUI interactive editing — pattern GUI editor, path pattern, face/edge mirror operands stay open. Commits 3b82e4c / 7d5eed0 / 745c3b1 / 791a30f / (E docs+capture). Evidence: M10 section below. |
| 11 | Assemblies first rung: components as placed bodies, placement, deterministic BOM, CSG interference, joints pinned as DATA | DONE | 2026-12-06 | A: `component(BODY,X,Y,Z)` / `rotcomponent(BODY,AXIS,DEG,X,Y,Z)` (rotate-about-named-caxis then translate; contract order) place any solid body incl. nested assemblies; `assembly(...)` root = exact kernel union, overlap-corrected (42400.000000 exact on the demo, never the 44800 sum); joints `fixed`/`coincident_axis` are reference-only timeline citizens (ids/pins/guards; never root, never operand, parse+eval refusals; NO solver — M11b). `.pcm` v-next strictly additive: old-file compat goldens gate (bore-plate 28309.777414, torus-plate 9903.265535, parse+evaluate+canonical re-emit tables identical). B: NAMING.md M11 section — component keys `A{id}`, body keys `B{id}`; m10-style gauntlet (`gate_component_keys_stable_under_reorder_and_retes`): re-order statements+parts → identical keys, bit-identical body volumes, identical face keys, byte-identical BOM. C: `physcad bom` — rows by shared body definition (qty = linked copies, exact f64 unit/line volumes), id order; byte-identical in-process x2 and cross-process (sha256 8d39383572593782..). D: `physcad interference` — pairwise kernel AND: designed overlap EXACT 2400.0, face-contact zero law pinned at the bits (`overlap_mm3.to_bits()==0.0`), pairs canonically id-ordered; text sha256 b1f334d03f827c1b.. E: headless capture m11_capture.rs: 4 items (plate blue A3 / biting lug copper A4 / touching lug green A5 / amber AND-marker 1.45x collar = documented visibility exaggeration of the exact 2400 mm^3 intersection); pixels blue 46038, copper 30810, green 2196, amber 16814; scanline blue|amber16|copper164|amber16|blue brackets the clash zone at the geometry's own location; vision self-check clean; docs/m11-assembly.png sha256 fa244c3535794926.. F: honest flips Components DONE, BOM DONE, Joints PARTIAL (data seam), Move-and-Align PARTIAL, Limits-and-collisions PARTIAL (static interference); ledger recount 11/32/179=222 verified row-by-row by script. m11_gates.rs 9 gates + 3 lib unit tests + 1 capture gate; 201 tests green (FMT/CLIPPY/TEST rc 0, log ~/hotline-harness/m11-tests.txt). No kernel/B-rep, no new crates, no GUI edits. Commits 80fd364 / 477fc49 / ed532bd / (docs). Evidence: M11 section below. |

| 11b | Joint SOLVER on the two pinned kinds (solver reuse) + solve->interference composition | DONE | 2026-12-06 | A: `fixed(A,B)` zero-solver exact transform copy — bit-identity gated, chains in id order; the legacy `m11-assembly.pcm` fixed seam now solves (AND 4800.0 bits-exact). B: `coincident_axis(AX,AY,COMP)` 6-DOF LM (x,y,z,rx,ry,rz per mover, cross-product axis-line residuals, dual-number Jacobians) through the FACTORED shared core `sketch::solver::LmSystem`/`solve_lm` — one LM for sketches AND joints, no new deps (Cargo.lock byte-identical); hand-exact solved placements (translation-only 38/12/0 to 1e-8; two-joint block (10,8,10) +-90 deg Y, AND 1200 at 1e-9); under-constrained honest: dof=2 + PINNED WARN text + deterministic canonical fill (zero net slide from written pose, minimum-twist) with residuals re-checked after fill (<=1e-9); contradictions UNSOLVED, placements NOT written back; 2-operand coincident_axis CARRIED as data with reason. Grammar additive: `placed(BODY,X,Y,Z,RX,RY,RZ)` + 3-operand coincident_axis; solved movers rewritten to `placed` in place (ids/keys/body refs survive). C: `physcad solve MODEL.pcm [--out SOLVED.pcm]` = solve -> interference re-check on the SOLVED placement (AND marker + nonzero volume; nonzero exit on UNSOLVED). D: examples/m11b-solved.pcm + m11b_capture.rs side-by-side before/after: steel+copper loose LEFT, blue+green solved RIGHT; lean probe upright 3px vs tilt 68px; vision clean; docs/m11b-solved.png sha256 58c091b4315a6a88.. E: docs + honest recount (Joints/Move-and-Align/Limits-and-collisions rows deepened; ledger 11/32/179=222 unchanged — no status flips, evidence deeper); m11b_gates.rs 10 gates + 2 lib units + 1 capture gate; 214 tests green (FMT/CLIPPY/TEST rc 0, log ~/hotline-harness/m11b-tests.txt). Commits 47137bd / c8488dc. Evidence: M11b section below. |
| 11c | Coincident_PLANE (offset, flip-aware) + DISTANCE (point-point sphere / point-line axial station) mates on the shared LM core; re-solve-on-edit seam | DONE | 2026-12-06 | A: `coincident_plane(PLA,PLB[,C[,OFF]])` — normal alignment cross(n_b,n_a) (rank 2) + coplanarity dot(p_b−p_a,n_a)−flip·OFF along the normal; FLIP pinned at admission from the WRITTEN operand facing (a solve never flips mid-run; offset measured along the operand's own facing — flip gate: written DOWN-facing operand + 3 mm offset hangs the block bit-exact (0,−3,0) and the designed 9 mm bite is kernel-EXACT 5400.0). dof=3 (in-plane slide x2, twist about normal) honest WARN + plane canonical fill (zero net in-plane slide + minimum twist, flip-respecting). B: `distance(A,B,C,D)` — sphere over the two caxis ANCHOR points (4-arg dispatch carve-out keeps 3-arg sketch `distance` byte-compatible; dof=5 WARN + written-orientation fill), and `distance_axial(L,AXB,C,S)` — the body anchor pinned at axial station S along the ground line: the slide-KILLER next to a coincident_axis over the same line (composed rank 5/6, dof 1 = twist; NARROW shared-line twist fill — minimum-twist only, NO slide fill, station is a real constraint; the M11b no-fill law stands for every other multi-joint shape). Exact where exact exists: axis-aligned single-joint movers take their hand closed form as the shared LM's WARM START (initial residual check short-circuits, zero steps) -> solved Placed params BIT-IDENTICAL to hand anchors (block (0,12,0), pin (20,32,28)) with bit-exact 0.0 max|res| rows; LM reproduces the composed anchor (38,12,0,0,0,0) to 1e-8. C: grammar additive + sharp (operand kinds checked at parse: cplane planes / caxis anchors / placement mover, radius >= 0, offset round-trips canonical_pcm); 2-operand coincident_plane CARRIED as data. D: re-solve-on-edit: solve -> edit driving params (plate height 12->18 WITH its top-plane cplane y 6->9; sphere radius 18->30) -> re-solve from CURRENT placements: track with BIT-EXACT numbers (block y 12->15; pin y 32->44), untouched anchors reproduce (post 1e-8), resolving a solved file is a fixed point, solve text byte-identical x2 cross-process (demo 9c9d216a.., edited 4d96dd1f.., re-solve-of-solved 0e51a527..). E: examples/m11c-mates.pcm + m11c_capture.rs BEFORE(steel/copper/amber/violet, floating) vs AFTER(blue/green/cyan/magenta, solved) side by side: 8 classes > 1200 px, before strictly left, plane silhouette gap +41 px -> contact overlap +44 px, post base at plate mid-height +/-5 px (station y=0), center-drop probes re-derive 28/28/14 mm within 25-30% of the plate-calibrated mm_py; unions exact disjoint sum 40896 (+-1e-6) before AND after, all 6 solved-pair ANDs EXACTLY +0.0 bits; docs/m11c-mates.png sha256 02e28a6f.. byte-stable x2; vision self-check clean. Docs E: MODEL_FILE/NAMING/FEATURE-PARITY deepened — Joints/Move-and-Align/Limits rows deeper, NO status flips (ledger recount 11/32/179=222, counted programmatically). m11c_gates.rs 11 gates + 1 lib unit + 1 capture gate; 227 tests green (FMT/CLIPPY/TEST rc 0, log ~/hotline-harness/m11c-tests.txt); Cargo.lock untouched. No kernel, no GUI, no new deps. Commits 2c68230 / 1048e74. Evidence: M11c section below. |
| 12a | Assembly GUI: component list window + `solve` wired into the viewer (M11c candidate 1) | DONE | 2026-12-06 | A: `physcad-view --model ASM.pcm` (assembly root auto-dispatches; `--timeline` forces the M8b editor) opens the assembly window — right-dock component list, rows in stable `A{id}` id order (same order law as BOM/interference), columns Key | Body (`B{id} name`) | Placement marker (—/T/R/T·R, lifted from the node params through `joint::written_pose`, re-read after solve) | Solve state with the engine's VERBATIM face words FIXED/SOLVED/WARN/CARRIED/UNSOLVED (idle: unjointed+fixed() parts FIXED, movers UNSOLVED; post-solve words come from `JointSolve` rows only — worst word wins per multi-joint mover); JOINTS section lists each joint with a head mirroring the solve readout format + the full verbatim WARN line; single-pick: row pick highlights the component in the viewport (50% toward white via `paint_scene_tinted`, re-click clears). Word mapping pinned: FIXED = the zero-solver engine faces (kind `fixed(...)`/COPIED outcome + grounded "no joint: written placement"), WARN = SOLVED carrying a canonical-fill WARN. B: Solve button rides the SAME path as the CLI — `joint::solve_text` (exact `physcad solve` body) then `joint::solve_joints` apply (the two calls `solve FILE --out` makes; viewer ships NO solver); status line: "solve: all joints converged | sha256 <16>.. | FIXED n SOLVED n WARN n CARRIED n UNSOLVED n" (and the CLI's honest "N joint(s) UNSOLVED — placements not written back for those movers" line on failure); gate: GUI solve body == CLI solve_text bytes and applied canonical_pcm byte-identical to CLI apply; sha256 anchor from a new in-crate FIPS-180-4 SHA-256 (no new deps; Cargo.lock untouched) unit-gated against `sha256sum` vectors. Interference button runs the existing `assembly::interference` and draws the M11 amber AND-collar per clashing pair (same documented 1.45x x/z + 3 mm y exaggeration; row names the EXACT AND volume). C: capture tier m12a_capture.rs (6 gates + 1 sha lib unit): stage idle (steel/copper/amber/violet each >1200 px, block floats 40 px above plate, post base 15+ px above plate top), stage solved (blue/green/cyan/magenta >1200, NO amber collar <200, block ON plate overlap 48 px, post base at plate mid-height +/-12 px, cross-stage center-drop probes re-derive 28/28/14 mm within 25% of plate-calibrated mm_py; same scene also rendered 1280x720 for size independence), stage clash (m11-assembly solved + Interference: scanline through the collar = blue|amber|green|amber|blue at the bite's own location, M11 scanline law; collar names 4800.000 mm^3). docs/m12a-assembly-gui-{idle,solved,clash}.png sha 03d9a24f../39c649dc../22748f4b.. byte-stable x2. Honest scope note: the LIST chrome itself has no headless egui pixels (no display) — state-gated headless like the M8b m8b_smoke precedent, NOT a new gate framework (no existing gating script to extend); vision self-check skipped this session (vision endpoint timed out x2) — pixel-class gates carry the claim. D: docs (this row + parity deepen, NO status flips — ledger 11/32/179=222 unchanged, recount by script); AUTO-RE-SOLVE-ON-EDIT deliberately NOT shipped: the assembly window has no param editor yet, so the seam has nothing to watch — recorded as M12b candidate 1 with the gated headless seam (M11c D) cited. m12a_capture.rs 6 gates + 1 lib unit; 234 tests green (FMT/CLIPPY/TEST rc 0, log ~/hotline-harness/m12a-tests.txt); 28 suites. Commits 1a9b537 / 87e3709 / (docs). Evidence: M12a section below. |
| 12b | Assembly pose editor + AUTO RE-SOLVE on Apply (M12a candidate 1 prerequisite chain) | DONE | 2026-12-06 | A: picking a placement row in the assembly window opens `POSE A{id} (mm, deg)` — six numeric fields prefilled from the WRITTEN pose (`placed` node params bit-exact; `component`/`rotcomponent` lifted through `joint::written_pose`, rad→deg; non-placement operands refuse sharply). Apply = the EXISTING timeline edit primitive `Timeline::set_op` writing a `placed()` node (same primitive `push_pull` and `solve_joints`' write-back use — ONE mutation path, gated: hand-`set_op` of the same edit yields a byte-identical canonical model) + canonical re-emit (reparse/re-emit identity gated). Cancel = model no-op (canonical bytes identical, solver never ran, later field writes rejected, next open re-prefills). Numbers only: drag UX and expression input resisted. B: Apply AUTO RE-SOLVES through the UNCHANGED Solve verb — the gated M11c-D seam now has an editor to watch: status line = converged / sha256 anchor / face-word counts (CLI's honest "placements not written back" line in red on UNSOLVED); WARN joint rows carry the engine's VERBATIM lines (gated equal to the CLI body); fields re-prefill to the settled pose. C: gates — m12b_editor_gates.rs (5): prefill bit-exact, cancel no-op, apply==set_op one-path, auto-solve EXACT-number tracking mirroring m11c-D expectations (plane in-plane edit z 0→10 → bit-exact (0,12,10); sphere written-side flip pin y 46→−20 → bit-exact (20,−4,28); untouched LM post anchor reproduces 1e-8), UNSOLVED never writes back (node keeps exactly the written edit, bits asserted); m12b_determinism.rs (1): edited+solved pcm byte-identical across TWO separate `physcad solve --out` processes (sha follows) == in-process engine path. D: capture stage 4 in the m12a tier (m12a_capture.rs test 7): blk x 0→10 Apply → solved (10,12,0), blue/cyan/magenta bboxes bit-identical to stage 2, green silhouette slides right ~half its own width (10 mm self-calibrated); docs/m12a-assembly-gui-edited.png sha 264b1d6d.. byte-stable x2. E: docs (this row + parity deepen, NO status flips — ledger recount unchanged). Gates: fmt 0 / clippy -D warnings 0 / 241 tests green in 28 suites (234 baseline kept) → ~/hotline-harness/m12b-tests.txt rc 0 (honesty note: 7a92732 claimed fmt 0 but was fmt-dirty; fixed in cccba93). Commits e72499e / 7a92732 / cccba93 / (docs). Evidence: M12b section below. |
| 12c | Assembly JOINT CREATION: two-row operand pick, five kinds offered by the parser's OWN guards | DONE | 2026-12-06 | A: `New joint` opens the pick state in the assembly window: component rows + a DATUMS (caxis/cplane) section, first/second operand picks highlighted (`#1/#2` marks) + optional mover pick + mm field; slots fill positionally (grammar order), re-pick releases with cascade, deeper slots require the earlier ones. The FIVE kinds are offered ONLY where the CLI parser's own grammar guards pass for the picks: the arity and operand-kind checks were lifted VERBATIM out of the parser (model.rs `joint_arg_sig` + pub `joint_arity_guard`/`joint_admission` — the parser's joint arms now DELEGATE to them; refusal strings shared by construction, reimplementation forbidden) and the GUI runs arity-first then operand-kind, the parser's order; grayed kinds carry the refusal line VERBATIM on hover (honest-disabled law), e.g. `coincident_axis(): operand 1 ("pl") must name a caxis node`, `distance() takes (ANCHOR_A, ANCHOR_B, COMPONENT, MM), got 2`, `distance(): radius -3 mm must be >= 0 ...`. B: Create pushes the admitted `Joint` node through the EXISTING timeline primitive `Timeline::push` (the parser's own writer — one mutation path; deterministic name `joint{N}`) and AUTO RE-SOLVES through the unchanged Solve verb (M12b seam). Cancel is a model no-op (canonical bytes, solver never ran). A refused create pushes nothing (canonical bytes gated) and keeps the picks. UNSOLVED KEEPS THE WRITTEN JOINT — the engine never drops joint features and never writes placements back (contradictory-mate gate: rows UNSOLVED, written pose bits survive, honest red line). C: gates — m12c_joint_creation_gates.rs (11): guard-parity offers (arity+operand-kind verbatim), slot order/cascade, cancel no-op, created==hand-authored canonical bytes for all five kinds (fixed/axis/plane+0/plane+2/distance/distance_axial) with solved poses BIT-EXACT on the exact-path kinds (plane (30,10,0)/(30,12,0), distance (12,12,0), axial (14,10,0)) and 1e-8 on the axis LM kind; refused-create no-op; UNSOLVED-keeps-written. m12c_determinism.rs (1): created+solved pcm byte-identical across TWO `solve --out` processes == in-process path (joint built by joint_admission+push). D: capture stage 5 in the m12a tier (m12a_capture.rs test 8): created plane mate lands bit-exact (30,10,0); plate pixels bit-identical; green descends ~42 px (10 mm at this camera; probe-recorded 30..55 band, rigid +/-3 px, x-drift <=6 px perspective); resting contact law (green bottom dips below plate top edge). docs/m12a-assembly-gui-joint-created.png sha dc63188d.. byte-stable x2. llvmpipe fix: process-wide GPU lock in render_stage (a 3rd concurrent capture thread SIGSEGVed in the software-GPU driver x2 under host memory pressure during full `-j3` runs; binary alone passed; fix recorded in the gate law comment). E: docs (this row + parity deepen, NO status flips — ledger recount unchanged). Gates: fmt 0 / clippy -D warnings 0 / 254 tests green in 30 suites (241 baseline kept) -> ~/hotline-harness/m12c-tests.txt rc 0. Commits 9a2f93c / 551b5a0 / 4d7856a / 785cb03 / (docs). Evidence: M12c section below. |
| 12d | Interference FACE-PAIR attribution (NAMING keys) + BOM sub-table in the assembly window | DONE | 2026-12-06 | A: `assembly::Clash` gains `face_pairs` — nonzero ANDs attribute, per weld component of the overlap region (same vertex-bit weld law as `#k` splitting), the declaring PLANE face pairs that BRACKET it (parallel within 1e-9 — dwarfs the 2e-16 rotated-record residue — facets nonempty on both sides, whole component inside the slab; gap = exact f64 slab thickness); exact-0.0 ANDs attribute COPLANAR (MATCH_EPS) declaring faces whose in-plane facet regions genuinely overlap (Sutherland-Hodgman f64 triangle-clip area > 1e-6 mm^2) — the pinned zero law re-gated THROUGH attribution at the bits (designed bite 2400.0 names `F1:face:+y x F2:face:-y` bracketed 6.000000 mm; flush lug names its touch pair at gap 0.0 bits; solved coincident_plane mates name the contact faces the solver generated; coplanar-but-disjoint lug twins name NOTHING — false-positive refusal; containment names nothing — honest). `Evaluated::tables` hands back the per-feature transformed face tables evaluation already built (no second table, one-path law). CLI `physcad interference` output strictly ADDITIVE: indented `    pair ...`/`    touch ...` lines; stripping them reproduces the pre-M12d golden byte-for-byte (golden recorded from the 9d233b4 binary, pinned), old lines verbatim. B: assembly window: `BOM` toggle renders the `physcad bom` verb's OWN rows via the single `assembly::bom_row_line` format (GUI renders, never computes; qty=2 linked-copy law included); CLASHES section + amber collar scene names render the CLI's own `face_pair_line` texts (bite row + contact row; gaps silent); toggle state-only (canonical model bytes identical). C: gates — m12d_gates.rs (6): exact hand-verified pair names (6 mm slab gap at the bits), touch pair at 0.0 bits THROUGH attribution, disjoint-coplanar refusal, solved plane-mate contact pair, additive-format golden, byte-identical x2 in-process; m12d_determinism.rs (2): `physcad interference` stdout byte-identical across TWO processes == in-process body; solved-mates interference process-stable x2 named at the zero bits + solve --out pcm x2; m12d_window_gates.rs (3): window BOM rows == bom verb rows byte-for-face (both demos), collar rows name the exact pairs (bite + touch; gap earns no row), BOM toggle no-op on the model. D: capture stage 6 appended to the m12a tier (m12a_capture.rs test 9): purpose-built model — 2 mm bite ANDs EXACTLY 200.000000 mm^3 bracketed by F1:face:+y x F2:face:-y (2.000000 mm slab named), flush linked copy touches the SAME plane pair at 0.000000, coplanar-but-disjoint z walls name nothing; scanline blue|amber|green|amber|blue descends from stage 3 unchanged through the attribution path; window rows == verb rows state-gated; promoted docs/m12a-assembly-gui-bom-clash.png sha256 84fca790dd79f13c17fe3a60b25ef38c6e08f907123b634d81f76d0ebdb6bcec byte-stable x2 (in-test x2 renders + rerun process; process-wide GPU lock held). E: docs additive (NAMING.md M12d attribution laws; MODEL_FILE.md readout lines + CLI usage line; this row; parity deepen NO status flips — Limits-and-collisions + Bill-of-Materials rows deepened with cited gates, ledger recount 11/32/179=222 by script). Gates: fmt 0 / clippy -D warnings 0 / 266 tests green (254 baseline kept + 12 new) in 35 report targets -> ~/hotline-harness/m12d-tests.txt rc 0. Verdict: ~/hotline-harness/car-briefs/physcad-m12d-verdict.md. Commits 0461a2d / 7355e61 / 5ca79cd / d9f202f / (docs). Evidence: M12d section below. |

Key survey findings that changed the ladder:
- slvs = GPL-3.0; M4 proceeds with own LM solver unless user approves GPL.
- `csg` crate (old M3 fallback) does not exist on crates.io; manifold3d (Apache-2.0
  OR MIT) is the M3 kernel, period.
- First real license gate moves to M5+ (B-rep migration): monstertruck (Apache-2.0)
  vs OCCT (LGPL-2.1+exception, only needed for STEP in v2).

## M3 evidence (all commands run on this box, 2026-11-24)

Gates: `cargo fmt` clean; `cargo clippy -j 3 --all-targets` -> 0 warnings;
`cargo test -j 3` -> 43 lib + 8 gate + 3 view lib + 4 capture/integration
tests, 0 failed (post-merge tree with M4; re-run twice, green both; one
pre-rerun flake `cut_box_minus_torus_cavity_analytic` FAILED once in the
first post-merge full-suite run with no captured panic text — all 8 gates
green on the same binary in three subsequent runs; hypothesis: transient
kernel allocation rejection under memory pressure with the inference
engine holding ~59% RAM; re-run is the mitigation).

Analytic volume gates (`cargo test -j 3 -p physcad --test m3_gates -- --nocapture`),
tolerance 1e-6 mm^3 absolute, kernel volume = manifold f64:

```
GATE union box+cyl:        got 4506.283185153  analytic 4506.283185307  |err| 1.540e-7
GATE cut cyl bore:         got  193.716814847  analytic  193.716814693  |err| 1.540e-7
GATE intersect box∩cyl:    got    9.424777730  analytic    9.424777961  |err| 2.310e-7
GATE union box+hemisphere: got    1.032724641  analytic    1.032724923  |err| 2.824e-7
GATE cut spherical cavity: got    0.934550718  analytic    0.934550153  |err| 5.647e-7
GATE torus:                got    0.021318078  analytic    0.021318346  |err| 2.675e-7
GATE cut box-torus cavity: got    0.978681922  analytic    0.978681654  |err| 2.675e-7
GATE mass@7.85:            got    0.000167347  analytic    0.000167349  |err| 2.100e-9  (g)
```

Math: cylinders = inscribed 16384-gon prisms (error budget V·(2π/n)²/6 ≈
1.5e-7 — measured matches); spheres = UV-polyhedra r=1/4 at 1024×1024
(measured ≈2.3× the naive (π²/m²+4π²/3n²)/6 estimate, still 1.8× margin);
boxes exact. Tori (ring R=0.3, tube r=0.06, 1024×1024, analytic 2π²Rr²)
show textbook quadratic convergence — measured |err| 4.28e-6 → 1.07e-6 →
2.675e-7 as segments double (4.0x drop per step, asserted in
tess::torus64_error_scaling_matches_quadratic). Demo-part cross-check
(csg_capture test) matches its exact polyhedral closed form (prismoid sum)
at dev 0.000e0.

Genus conventions verified against manifold (encoded in tests):
through-hole -> +1; an extra closed SHELL contributes −chi_shell/2, so a
spherical cavity (chi=2) -> genus −1 total, but a TORUS cavity (chi=0)
leaves genus 0; a solid torus alone is genus 1.

Bit-stability:
- In-process: `scripted_rebuild_is_bit_stable` — two evaluates of the same
  parsed model (now including a torus + move + all three CSG ops) -> volume
  bit-identical, mesh equal, 491984 STL bytes equal.
- Cross-process: two `./target/debug/physcad build examples/bore-plate.pcm --stl …`
  runs -> both `sha256 16004736ee145b81aa7a6c3590dc855673304fd62c447d4e574a376202068ace`,
  CLI readout identical (V=28309.777414 mm^3, mass 222.2318 g @7.85 g/cm^3,
  genus 1, 5010 tris). Same sha re-verified after the torus work (no drift).
- Torus cross-process: two `build examples/torus-plate.pcm --stl …` runs ->
  both `sha256 1ecf0f21843ec770fdb6641957138279e71342403373fb7f5866a2e244aa5af9`
  (442484 bytes), readout identical (V=9903.265535 mm^3, 77.7406 g, genus 1,
  8848 tris — hand-checked: 9600 plate + 472.8 half-ring − 169.5 bore).
- STL f32 quantization, f64-summed: relative volume drift 5.3e-10.

Kernel setup: manifold3d 0.4.2 w/o default features (no TBB; single-threaded
upstream manifold v3.5.5, LICENSE verified in build tree, see LICENSES.md).
cmake 3.31.6 standalone at ~/.local/opt/cmake (no apt on box, PEP 668
blocked pip) — added to PATH via ~/.bashrc.

Genus convention (verified, tests encode it): through-hole -> +1; extra
closed shell contributes -chi/2 (spherical shell -> -1; torus shell, chi=0,
-> no change); solid torus alone -> genus 1.

Render gate (csg_capture): the scene now holds TWO kernel-built solids —
the bore-plate and `torus(8, 2, 96, 48)` (render tessellation; analytic
slop 3.6e-3 relative, the 1e-6 gates stay in m3_gates.rs). llvmpipe CPU
adapter at 640x360; pixel checks count 7913 blue (plate) + 1622 copper
(ring) off-background pixels, and the copper bbox (61x44) contains 1062
background pixels -> the ring hole sees through. docs/m3-csg.png
(sha256 91ec982c7c647698bc10cfe23defad83b13f5b5336d4695faa0fbd76e16da43b,
regenerated post-merge with the corrected cull_mode: None renderer; pixel
counts above unchanged). Vision self-check (aux.vision) confirms plate +
bore spot + dome knob + ring with visible hole; zero black px in the file
(vision's "letterbox bars" were confabulation — pixel probe wins).

Known limits after M3: no rotations yet (move only), UV-sphere poles pinch
triangle sizes, spindle tori (tube > ring radius) not gated, no units
system, ASCII STL not implemented.

## M4 evidence (all commands run on this box, 2026-11-24)

Gates: `cargo fmt` clean; `cargo clippy -j 3 --all-targets` -> 0 warnings;
`cargo test -j 3` -> 41 lib + 6 m3 + 10 sketch_gates + 3 view lib + 2 csg
+ 1 m4 capture + 1 offscreen, 0 failed. (Counts at M4 merge time; the tree
grew to 43 lib + 8 m3 after the m3-torus rebase — see M3 evidence above
for the combined post-merge totals.)

Exact solve residuals (`cargo test -j 3 -p physcad --test sketch_gates -- --nocapture`),
max |residual| per equation, convergence tol 1e-12:

```
triangle-3-4-5 (3 side lengths)      max|res| 8.882e-16  iters 6   rank 3/6  dof 3  (rigid body)
rect to axes (h/v/dims/anchor)       max|res| 1.421e-14  iters 6   rank 8/8  dof 0  exact corners
circle tangent 2 perp. lines         max|res| 8.527e-14  iters 8   rank 9/9  dof 0  center (4,4)
circle in 60-deg wedge (angle cons)  max|res| 2.138e-13  iters 9   rank 8/9  dof 1  center (4*sqrt3, 4)
over-constrained (dup distance)      max|res| 8.882e-16  iters 6   redundant: [ab_again]
contradictory sides 1-1-5            Unsolved status,   max|res| 1.000e0   no panic, honest message
coincident merge                     max|res| 1.554e-15  iters 5   rank 4/4  dof 0
line tangent arc (parabola)          max|res| 7.105e-15  iters 7   rank 9/10 dof 1  parabola dev 7.1e-15
two tangent circles (over-pinned)    max|res| 1.659e-16  iters 5   redundant: [tan]  |c1-c2| = 8.000000000000
determinism (same sketch twice)      params bit-identical, residuals bit-identical
```

.pcm integration (`./target/debug/physcad build examples/sketch-bracket.pcm`):
`br (14 entities, 13 constraints): solved: 17 eqs, 17 params, rank 17, dof 0,
max|res| 5.684e-14, 8 iters`. Parse errors carry file:line:col and name the
offending operand kind ("horizontal: line #0 is point, must be line").

Render gate (`cargo test -j 3 -p physcad-view --test m4_sketch_capture`):
llvmpipe Cpu/Vulkan, 640x360, measured px: teal curves 956, amber
fillet+arc 417, red point dots 89, x-span 195; solved sketch drawn as
flat ribbons. docs/m4-sketch.png sha256
7c64787b73887a63db8f6bd5bd63abf9f2c3616abf00d95bd00035f3d6dfe36d.

Solver design facts worth remembering:
- Exact Jacobians via dual numbers (one residual implementation serves
  value + derivative passes); 3BCAD's lambda*(1+diag(JtJ)) damping trick
  keeps rank-deficient columns solvable.
- Rank/DOF at the solution: eigen of JtJ (cyclic Jacobi), etol =
  1e-10*max(lmax,1); null eigenvectors name free params; redundant
  constraints named by greedy Gram-Schmidt over Jacobian rows.
- line-circle / line-arc tangency solved as distance^2 = radius^2:
  sign-agnostic (either side), polynomial-smooth, no |x| kink.
- Viewer finding: wgpu y-down framebuffer + our CCW-outside convention
  means `cull_mode: Front` culled the CAMERA-FACING surfaces; closed
  solids survived only via depth-tested far walls. Now `cull_mode: None`.

License gate: NO new third-party deps added for M4 (nalgebra considered,
license crates.io-verified Apache-2.0/BSD-3 — not needed; our dense LA is
~200 LoC). slvs GPL-3.0 remains blocked pending user approval.

Known limits after M4: no ellipse/spline entities; angle between arcs or
point-line distance constraints not implemented; no construction geometry;
sketch loops not yet extracted for extrude (M5); solver is dense O(n^3)
fine up to a few hundred params, component-splitting (3BCAD) when needed.

## M3 repair — torus gate red-run forensics (2026-11-24, main@aa43a19)

Observed (parent session): `cargo test -j 3` on main@aa43a19 failed
`torus_analytic_volume_mass_and_genus` with
`kernel output failed closed-manifold check (2097152 tris)` — 7/8 gates.

Could NOT reproduce on source (every command on this box, same day):
- 5/5 full m3_gates runs green (incl. the parent's exact 8-test binary), plus
  an instrumented probe replaying the exact gate path: 6/6 release + 12/12
  dev-profile rounds green.
- Probe audit of the kernel output at gate resolution, INDEPENDENT of the
  gate's own check: torus64 grid 1,048,576 verts with 0 bitwise-duplicate
  positions; manifold round trip -> 2,097,152 tris, 6,291,456 directed edges,
  0 degenerate tris, 0 edges with count != 1, 0 missing opposite pairs,
  0 f64->f32 vertex collisions.
- The Rust path (torus64 -> weld-dedup -> from_mesh_f64 -> to_mesh_f64 ->
  f32 narrow -> edge audit) is pure; manifold-csg-sys 3.5.106 builds
  single-threaded (default-features=false). Same source + same data cannot
  give different verdicts, so the red run did not have the source tree's data.

The 2^21 figure is NOT a smoking gun: 2*1024*1024 = 2,097,152 is exactly the
CORRECT triangle count for the requested 1024x1024 torus. A resolution
parameter bug (the prime suspicion) would show a different count; the wiring
model.rs -> GeoNode::Torus -> torus64 was checked argument-by-argument and is
now pinned by tests (model::torus_segment_args_wire_in_order with asymmetric
48/32 segs; gate asserts num_tri == 2*1024*1024).

Root cause classification for the single red run — environmental, one of:
1. Live memory corruption in the test process. Kernel journal the same day:
   `BUG: Bad page state in process strata` at 07:51:14, 07:51:15, 08:29:46
   (documented DKMS amdgpu 7.2.3 page-corruption issue on this box; a data
   bit-flip in the ~1GB of fresh HashMap/mesh pages breaks the edge audit
   while every count stays normal — precisely the observed signature).
2. Stale pre-merge artifacts (the documented M4 repair failure mode): the
   aa43a19 commit message itself quotes "41 lib + 8 gate + 2 view lib +
   3 capture" while main's tree measures 43 lib + 8 + 3 view lib + 4 capture
   — those numbers came from a worktree build, not the merge result.

The real SOFTWARE defect found: `evaluate` discarded the sub-check's Err text
(`closed_manifold_check().is_err()`), leaving only a raw tri count in the
failure — un-forensicable. Fixed: the error now carries the failing
sub-check string plus BOTH kernel and display triangle counts, which
distinguishes corruption (counts equal, edges unpaired) from conversion bugs
(counts differ) from geometry bugs (specific named edge) in one line.

Hardening (same commit): csg::torus_gate_resolution_stays_closed_manifold
(full kernel audit at gate resolution, exact counts + genus),
tess::torus64_gate_grid_is_welded_and_unique (1,048,576 bitwise-unique grid
verts), model::torus_segment_args_wire_in_order, gate num_tri assert.
The gate was strengthened, not weakened; 1024x1024 is proven feasible.

Sample-STL decision: artifacts/*.stl are regenerable CLI outputs, now
git-ignored (source of truth = examples/*.pcm + this file's sha256 records).
Regenerate: `cargo run --release --bin physcad -- build examples/<name>.pcm
--stl artifacts/<name>.stl`. Re-verified byte-identical to the aa43a19 records:
bore-plate  16004736ee145b81aa7a6c3590dc855673304fd62c447d4e574a376202068ace
torus-plate 1ecf0f21843ec770fdb6641957138279e71342403373fb7f5866a2e244aa5af9

Post-repair gates on main@4839fda (run in a clean worktree of that HEAD to
exclude a concurrent session's uncommitted WIP sitting in the main checkout):
`cargo fmt --check` clean; `cargo clippy -j 3 --all-targets` 0 warning lines;
`cargo test -j 3` exit 0 — 46 lib + 8 m3_gates + 10 sketch_gates + 3 view lib
+ 2 csg_capture + 1 m4 capture + 1 offscreen = 71 passed, 0 failed.

## M5 evidence (all commands run on this box, 2026-11-24, branch m5-sweep)

Gates: `cargo fmt` clean; `cargo clippy -j 3 --all-targets` -> 0 warnings;
`cargo test -j 3` -> see run log below (counts at merge).

Exact-polyhedral volume gates (`cargo test -j 3 -p physcad --test m5_gates -- --nocapture`);
the generated mesh IS the polyhedron, so bounds are 1e-9 absolute, not
tessellation slop:

```
GATE rect-extrude:          got 240.000000000   exact 240.000000000   dev 0.000e0
GATE circ64-extrude:        got 768.454380184   exact 768.454380184   dev 0.000e0
GATE bore-plate(sketch):    got 2415.162449238  exact 2415.162449238  dev 4.547e-13  (rect - 96-gon bore, chi 0, genus 1)
GATE revolve360 shell:      got 2408.869240739  exact 2408.869240739  dev 4.547e-13  ((A64(14)-A64(10))*8, chi 0)
GATE revolve90 shell:       got 603.170649820   exact 603.170649820   dev 8.072e-12  (chi 2; analytic sector 603.185789489;
                                      convergence vs continuous: e(32) 2.422e-1 -> e(128) 1.514e-2, ~16x for 4x steps)
GATE extrude+cut:           got 2367.162449238  exact 2367.162449238  dev 4.547e-13  (pocket -48 exact, genus 1)
GATE two-region extrude:    got 100.000000000   exact 100.000000000   dev 1.421e-14  (genus -1 two shells, chi 4)
GATE offset extrude:        z span [3.000, 9.000] pinned, V 240 exact
GATE torus-poly(48,48):     got 628.055170      analytic 631.654682   rel 5.699e-3  (< stated 6e-3 bound; chi 0, genus 1)
GATE torus-poly(96,96):     rel 1.427e-3                                              (4.0x drop: quadratic)
GATE sketch-plate.pcm:      V=26854.299840599   exact 26854.299840599 dev 1.819e-11 (bore sampled chord-tol -> 36-gon)
   solve from file: plate (10 entities, 9 constraints): 11 eqs, 11 params, rank 11, dof 0, max|res| 1.776e-14, 5 iters
   STL export: 8884 bytes; f64-sum reread rel vol drift 3.084e-10; cross-process sha256 e50c381b71de0685... twice
```

Closed-manifold discipline: every sweep mesh passes
`tess::Mesh64::closed_manifold_check` (edge pairing + Euler) inside
`evaluate_with` BEFORE kernel submission (KernelError names the node and
the sub-check), and `evaluate` re-checks the display mesh after kernel
round trip (M3's hardened forensics message path). Euler chars asserted
per gate: box=2, annulus extrude=0, full revolve=0, partial=2, two
shells=4.

Cap triangulator design (sweep.rs): bridge each hole into the outer
polygon with the shortest fully-clear cut traversed OUT AND BACK between
the same vertex pair (bridge terms cancel in the shoelace sum), then
ear-clip with bridge-corner ids never clipped unless nothing else is
available. Invariants checked in-module: area(merged) == area(outer) -
sum|area(holes)| and sum(triangle areas) == region area (1e-9*scale) — a
wrong-side bridge fails loudly instead of shipping slivers.

Orientation contract that made winding one rule: region loops are
"material on the left" (outers CCW, holes CW). For extrude the wall
normal = right-of-travel; for revolve the (u,v) axis basis is left-
handed (n x d = -1), so dP/dt x dP/dalpha is INWARD and the outward
wall triangulation is (a,c,b),(a,e,c) — pinned by signed-volume gates,
not eyeballed. Partial revolve of a profile on the -u side of the axis
folds to +u with the sweep origin rotated by pi (the wedge stays in
place; full sweeps are set-identical either way).

Render gate (`cargo test -j 3 -p physcad-view --test m5_capture`):
llvmpipe Cpu/Vulkan, 640x360, camera pitch 1.1 rad (steep — a 20-deg
elevation hides the through-bore inside the top-face band; see limit
note), measured px: plate blue 18933, bushing copper 5078, bore window
(background inside = see-through) 145 px anchored on the PROJECTED bore
center via the same view matrix; bushing tube-open probe 73 px.
docs/m5-extrude-csg.png sha256
8a3e01dfbd70083dcf6de610fe593ed0fd3b489a574488acd41f02d991950c5d
(640x360 RGBA, regenerated by the test; STL export path exercised by the
second m5_capture test on the same model).

License gate: NO new third-party deps in M5 — the loop extractor, bridge
ear-clipper and sweep builders are all in-house (license-clean by
construction); glam + manifold3d are pre-existing, already in LICENSES.md.

Known limits after M5:
- Revolve profile must lie STRICTLY on one side of the axis; profiles
  touching/crossing the axis (lathe solids) need degenerate-ring
  handling — deferred to the M6 timeline work, honest error until then.
- Vertices where >2 chains meet are rejected (no planar-face extraction
  yet); self-intersecting regions refused at triangulation.
- Extrude is straight +z only (no draft/partial twist); no rounded
  fillets between sketch and walls.
- Cap ear-clip is O(n^2)-ish; chord-tol 0.02 mm default keeps demo
  parts ~100-200 boundary points — fine; revisit for 10k-vertex blobs.
- No rotations in the CSG layer yet (move only) — carried from M3.

## M6 evidence (all commands run on this box, 2026-11-24)

Gates: `cargo fmt --check` clean; `cargo clippy -j 3 --all-targets` ->
0 warnings; `cargo test -j 3` -> 73 lib + 8 m3 + 11 m5 + 12 m6 + 10
sketch + 4 view lib + 6 capture/integration = 124 tests, 0 failed.

The DoD re-bind gate (`cargo test -j 3 -p physcad --test m6_gates
param_edit_rebinds_named_faces -- --nocapture`), verbatim before/after
face tables for `param plate_w = 60 -> 80` across
`plate@1/bore@2/part@3 = cut(plate, bore)`:

```
re-bind evidence (w=60):               re-bind evidence (w=80):
  F1:face:+x  c=( 30.000,0,0) a=480      F1:face:+x  c=( 40.000,0,0) a=480
  F1:face:-x  c=(-30.000,0,0) a=480      F1:face:-x  c=(-40.000,0,0) a=480
  F1:face:+y  c=(0, 6.000,0)  a=2321.59  F1:face:+y  c=(0, 6.000,0)  a=3121.59
  F1:face:-y  c=(0,-6.000,0)  a=2321.59  F1:face:-y  c=(0,-6.000,0)  a=3121.59
  F1:face:+z  c=(0,0, 20.000) a=720      F1:face:+z  c=(0,0, 20.000) a=960
  F1:face:-z  c=(0,0,-20.000) a=720      F1:face:-z  c=(0,0,-20.000) a=960
  F2:wall:cyl c=(0,0,0) tris=128 a=376.84  (identical: bore params untouched)
```

Same 7 keys, per-key triangle counts equal, centroids moved exactly
where the parameter says and nowhere else; volume delta = 20*12*40
within 1e-6. Rename `bore->hole` (keeping `@2`) and mid-tree insertion
(`knob@4`, `knob_at@5` between bore and `part@3`): face KEY SETS equal
and centroids BIT-identical (gated via f64::to_bits). Timeline API
(`Timeline::insert_at`, `Timeline::rename`) gates the same guarantees
without a file round trip.

Sketch-entity naming: extruded plate (4 lines + 1 circle) resolves
exactly `cap:bottom|top + wall:ab|bc|cd|da + wall:hole` (7 faces);
height edit 8->12 keeps all keys, `cap:top` centroid z 8->12, walls
stretch (tri counts fixed, areas grow). Full revolve of a rectangle
profile names 2 cylinders + 2 planes by profile entity; 90/120-deg
sweeps add `cap:start/cap:end`; the 180-deg sweep is PINNED as the
FM-3 contract: cap planes coincide, first record wins, both half-annuli
come back as `F1:cap:start#0/#1` — deterministic and visible, never
silently relabeled.

CLI readout on the example corpus (`./target/debug/physcad build …`),
zero `F0:unmatched`:
- examples/sketch-plate.pcm: 12 named faces — extrude family F1 (caps +
  5 entity walls; cap:top trimmed by the pocket: 2321.86 -> 2069.86
  = annulus − pocket footprint) + pocket walls F2:face:±x/±y/−z named
  by the TOOL box feature (cut generates no new names).
- examples/bore-plate.pcm: 8 named faces — 6 plate planes + F2:wall:cyl
  + F3:sphere surface (union/cut/move chain: sphere knob fused through
  box wall re-identifies across the oblique union seam, 4512 tris).

Failure modes FM-1..FM-7 (consumed names, split components, coincident
record-order ties, unbindable slivers, sliver false-positives, unpinned
id shifts, sketch-entity renames) documented in docs/NAMING.md; FM-3
and FM-1 pinned by executable tests. No B-rep kernel: the naming layer
is kernel-agnostic — it consumes only the welded f64 kernel mesh.

License gate: NO new third-party deps in M6 (timeline/naming are
in-house; LICENSES.md untouched).

## M7 evidence (2026-11-24)

Independent parser (hard-compat rule): `gcode` 0.7.0 — "A gcode
parser for no-std applications", license `MIT OR Apache-2.0` read from
crates.io API (User-Agent required) 2026-11-24. Every emitted program
is parsed by it in `emitted_program_passes_the_gate` (unit test) and
`sim::replay` consumes ONLY its AST. Rejected candidate noted in
LICENSES.md: crates.io `nc` is now a syscalls crate, not a G-code
parser (verified via its repo description same day).

Dialect: docs/CAM.md table — every modal claim cited to
github.com/gnea/grbl wiki (Commands `$G` modal groups + Configuration
$$ table) and grbl source (`protocol.h:31-32` LINE_BUFFER_SIZE 80;
comments stripped per protocol.c). Subset actually emitted: G21 G90
G17 G94 G40 preamble, G0/G1 only, F on every G1, M3 S../M5, one G4
dwell, M2 end, `(...)` header. No arcs/probing/canned-cycles/comp/
incremental/inverse-feed — and no claim GRBL lacks them.

Feeds (gate `gate_feed_rates_are_computed_not_guessed`, printed):
`FEEDS rpm_raw=12937 rpm_used=10000 feed_raw=1016.0 feed_used=1000.0
mm/min chip_used=0.0500 mm/tooth clamped=(true, true)` — RPM/IPM from
Harvey Tool chart (SFM 800, 1/4" -> .002 IPT, RPM=(3.82*SFM)/D,
IPM=RPM*IPT*T), ceilings from MachineSpec, not guessed constants.

Sim vs CSG (same ground truth as M3/M5): pocket prism from the exact
solved region polygon; sim union from parsed G-code swept prisms:
`SIM pocket_csg=6983.4 mm3 sim_removed=6955.9 mm3 diff=0.3942%
gouge=28.21 mm3 (0.4039%) uncut=55.74 mm3 cut_xy=212 cut_z=8
rapids=10 lines=236 coverage_excess=0.0480 mm rest_area=9.66 mm2` — bounds asserted:
3% volume, 0.5% gouge, 2.5% uncut. Unit sim gate vs analytic stadium:
199.16 vs 199.27 mm3 (2% bound).

Coverage self-cert: every r-disc-reachable raster pixel within
r + 2*pixel of a cut path (worst 0.048 mm <= 0.10 mm or planning
fails); no-disc-reachable rest area reported at 9.66 mm2 — rest
roughing deferred and honestly counted in `uncut`.

Figure: docs/m7-toolpath.png rendered from the SIM's PARSED segments
(dogfood), pixel probes assert green cut=16122, black outline=11019,
gray rapid=4938, red plunge markers=64; vision gestalt check done.
Program text itself: docs/m7-pocket.nc (236 lines) for human review.

Binding (gate 3): thickness 12->15 on F1 moves named face `F1:face:+z`
by +1.5 mm (centered box) and the entire toolpath floor/plunge/level Z
follows by the same shift; XY of every cut move unchanged.

Gates (this commit): `cargo fmt --check` clean; `cargo clippy -j 3
--all-targets` 0 warnings; `cargo test -j 3` -> 85 lib + 8 m3 + 11 m5
+ 12 m6 + 3 m7 + 10 sketch + 4 view-lib + 6 view-capture = 139 passed,
0 failed, CARGO_EXIT=0.

License gate: 1 new dep (`gcode` 0.7.0, MIT OR Apache-2.0, Rust only)
recorded in LICENSES.md before use.

## M8 evidence (all commands run on this box, 2026-12-05, main@a6a83c7 base)

Delivered (timeline UX + direct editing rung):
- `Feature.suppressed` + `Timeline::set_suppressed` — suppressed features
  keep id/name/face-keys/references but are skipped by evaluation and by
  root selection; suppression is REFUSED while a live feature consumes one.
- `Timeline::move_to` — reorder with two-way dependency check (operands
  before, live consumers after); ids untouched.
- `Timeline::set_op` — the edit-suppressed workflow (op swap on a disabled
  feature; suppression state preserved).
- `Timeline::push_pull(face_key, delta)` — direct Push/Pull keyed by M6 face
  identity (`F<id>:<tag>`, `#k` tolerated): extrude caps, box faces,
  cylinder caps/wall, sphere radius; pulling a boolean's wall edits the
  TOOL feature (the M6 key-inheritance law doing real work). v1 semantics
  pinned in tests: centered solids grow symmetrically (one-sided placement
  parked); profile-wall, revolve-cap and torus pulls rejected with reasons.
- `.pcm` grammar: `!name = ...` defines suppressed (MODEL_FILE.md §M8);
  `model::canonical_pcm` re-emits value-inlined, id-pinned, `!`-preserving
  text; sketch-bearing files are REFUSED, not silently lossified.
- CLI: `physcad edit MODEL.pcm --suppress/--unsuppress/--move/--pushpull
  [--out]` (engine fn -> CLI verb done; GUI window is M8b).

M7 repair forensics (red-at-commit, caught by checking disk state):
- `cargo test` at b2c4554 itself: m7_gates 1/3 pass — the M7 ledger's
  "139 passed, 0 failed" was never true of the committed tree.
- Defect 1: `Solid::face` exact-key lookup could not resolve a logical
  face that split into mesh components (`F1:face:+z` vs `#0/#1`) — CAM
  face binding failed on the C-plate where the top face legitimately has
  two components (island ring + main region). Fix: bare logical key
  resolves to the deterministic first component; all components stay
  listed. (csg.rs)
- Defect 2: gate_pocket_c replayed the toolpath against the ALREADY-POCKETED
  part as stock: pocket ∩ stock = empty -> `pocket_csg=0`, `sim_removed=28.2`.
  Fix: stock = raw plate via M8 suppression of the pocket booleans
  (57600 mm^3 asserted). Post-fix cross-check (real numbers, first time
  this gate ever ran honest): `pocket_csg=6983.4 sim_removed=6955.9
  diff=0.3942% gouge=28.21 (0.4039%) uncut=55.74` — inside the 3%/0.5%/2.5%
  bounds.
- Lesson banked: a car's gate claim is a hypothesis; the parent re-runs
  the suite on the committed tree before the ledger entry is trusted.

Gates (this commit): `cargo fmt --all --check` clean;
`cargo clippy --workspace --all-targets` 0 warnings; `cargo test
--workspace` = 147 passed, 0 failed (85 lib + 8 m3 + 11 m5 + 12 m6 +
3 m7 + 8 m8 + 10 sketch + 4 view-lib + 6 view-capture + misc binaries).

License gate: 0 new dependencies.

## M8b evidence (2026-12-05, GUI timeline window)

- `physcad-view --model FILE.pcm` opens the M8b timeline window: every
  panel action calls the same engine method as the CLI verb (set_suppressed
  / move_to / push_pull / canonical_pcm) — parity law holds at the window.
- Guard refusals surface verbatim in the status line (red), state untouched
  ("panel says why and puts it back").
- Push/Pull lists the selected feature's M6 face keys from the evaluated
  solid (evaluate_with: sketch-bearing models included — caught at smoke).
- Save writes the canonical re-emission to `<name>.edited.pcm`; sketch-file
  refusal from the writer shows as status error, nothing written.
- Scene auto-scales any model to ~4 units resting on the ground plane.
- Headless smoke gate: TimelineApp state builds from examples/pocket-plate.pcm
  (scene tris + named-face inventory asserted) — window logic testable
  without a display.
- Not yet: pixel-pinned labels/layout vs target screenshots (none public;
  awaiting operator references), undo/redo, groups, failed-feature badge.

Gates: fmt clean; clippy 0 warnings; `cargo test --workspace` =
148 passed, 0 failed (was 147; +1 m8b_smoke).

## M8c evidence (2026-12-05, reference-mined layout)

Operator said the target was "meant to be like SolidWorks"; no screenshots
available, so frames were mined from the OFFICIAL tutorial videos
(Physics Anonymous: UI+Sketches o-HwaRaLR24, Modeling iaX9kNWFOCw) at
480p, one frame/20s + targeted 3x crops. Facts extracted (layout/labels
only; no assets copied):
- BROWSER tree docked top-right: "BROWSER" header + count ("N BODIES"
  style), Search box, tree rows ~18px with disclosure/icon/name;
  preferences expose Show checkboxes / icons / names / feature type.
- Timeline is a HORIZONTAL bottom strip: accent component-name label,
  transport glyphs (skip-first |<<, prev <, next >, skip-last >>|),
  separator, one ICON chip per op (no text; hover shows name), active
  chip blue-highlighted, vertical playhead marker at the end.
- Command panels (Push/Pull, Fillet/Chamfer) dock right below the tree,
  key/value rows + accent confirm button.
- Status readout at bottom-right ("0 ms. Messages"); tool hint bottom-left.

Applied to TimelineApp: right BROWSER dock (count header, Search filter,
rows), bottom chip strip with working transport (step_by/select_edge,
headless-tested), PUSH / PULL command block, status at strip's right end.
Rollback playhead semantics NOT faked: engine lacks a history marker
(ladder row); transport currently moves selection only — stated in code.

Gates: fmt clean; clippy 0; cargo test --workspace = 149 passed, 0 failed
(+1 transport test). Frame extracts live in the session scratch dir only.

## M9 evidence (2026-12-05/06, sketch depth; commits 4586838 / 9cde4dc / bfb9761 / d7ca005)

A — entity kinds (4586838): Entity::{Ellipse,Spline,Polygon,Construction} +
.pcm verbs ellipse/spline/polygon/rect/cline; wired through solver params
(ellipse owns .b), loops.rs region extraction (Construction never a
boundary; cline is a legal revolve axis), naming.rs walls (polygon edges
get `wall:NAME#k` plane records; ellipse/spline walls documented FM-1
unmatched-triangle remainders). Exact-poly volume gates:
[polygon-rect-extrude] dev 0.000e0; [cline-revolve] V=803.673651980
exact dev 0.000e0; [ellipse-extrude] V=940.964547164 dev 0.000e0;
spline region area 17.739620 (39 pts).

B — constraints (9cde4dc): Parallel, Perpendicular, Equal (5 kind-split
variants mirroring the tangent() precedent), Concentric, OnLine/OnCircle/
OnArc/OnEllipse, Symmetric, EqualSpacing; dual-number exact Jacobians,
own LM solver (slvs stays vendored-out: GPL-3.0). m9_gates constraint
blocks: max|res| <= 3.9e-13, rank/dof as designed, closed-form
coordinates to ~1e-12 (on-curve ellipse x = 10*sqrt(1-6.25/36)).

C — ops + CLI (bfb9761): sketch::ops trim/extend/offset/fillet-at-sketch
as graph edits (carriers preserved; touched-constraint report; '$'-named
generated helpers unreferenceable by grammar by construction); CLI
`physcad sketch MODEL.pcm SK --trim/--extend/--offset/--fillet/--out`;
model::sketch_pcm standalone re-emission (points-before-curves, $->$'_'
sanitizer). Op gates: mitered chain (0,2)-(8,2)-(8,10) shared miter
point; fillet tangent/center/quarter-sweep to 1e-9; emit->re-parse
multiset equivalence + re-solve; honest-error paths (parallel extend,
no-reach, oversized fillet, whole-entity trim, arc-split refusal).

D — capture (d7ca005): examples/m9-sketch.pcm solves 56 eqs / 56 params
rank 56 dof 0 max|res| 4.155e-14 8 iters no redundant; headless wgpu
capture probes teal 1579 / green 434 / violet 156 / amber 245 / red 280
px, amber scanline run probe 4 runs with gaps = dashed construction
render shipped; docs/m9-sketch.png sha256
7d752156e3791b9b91fbb5204432a785c2407a7e81c8fbb1379ec375a10cfc9e.
Engine fix found on the way: rect() self-anchors its hidden corners via
new Constraint::AlignedH/AlignedV (grammar aligned_h/aligned_v), dof 0
gate included.

E — honesty: ledger recount row-by-row (DONE 9 + PARTIAL 27 +
MISSING 186 = 222 matches header and all 14 section summary rows);
'What the numbers actually say' rewritten from roadmap voice to
shipped voice for M8/M9.

Gates each commit: cargo fmt --all --check rc 0;
cargo clippy --workspace --all-targets -j 3 -- -D warnings rc 0;
cargo test --workspace -j 3 rc 0 — final 169 passed, 0 failed,
19 blocks (~/hotline-harness/m9-tests.txt). No --release. No new
crates (Cargo.lock byte-identical to baseline 2d4d229).

Known remainders (honest): interactive in-canvas sketch editing (ops
are engine+CLI only), diameter + driven dimensions, tangent/3-point
shape variants, ellipse/spline analytic wall naming (FM-1), mid-sweep
arc split (trim v1), ellipse/spline offset (chain+circle/arc only),
3D sketch, and everything behind the 33 kernel rows.

## M10 evidence (2026-12-05/06, patterns + mirror + construction; commits 3b82e4c / 7d5eed0 / 745c3b1 / 791a30f)

Gates, this box, `main` after E: `cargo fmt --all --check` rc 0;
`cargo clippy --workspace --all-targets -j 3 -- -D warnings` rc 0;
`cargo test --workspace -j 3` rc 0 — 188 passed / 0 failed
(authoritative log: ~/hotline-harness/m10-tests.txt). Baseline was 169;
M10 adds 12 m10_gates integration gates, 3 lib unit tests (timeline
construction rules, timeline pattern dependency/consumer rules, model
grammar round-trip + parse-time operand-kind refusals), 1 headless
capture gate. No new crates (Cargo.lock diff-clean 439dac1..HEAD).

Engine facts proven by gates (not assumed):
- touching-box mirror merges to one 20x10x10 box, genus 0; face list
  exactly `F1:face:+x#0/#1` + single +-y/+-z faces (kernel merges,
  `face:-x` consumed by the shared boundary) — FM-2 behaved.
- 2x2 bore lattice volume vs exact polyhedron `28800 - 4*a96*12`:
  rel dev < 1e-6; genus 4; wall centroids (±15, 0, ±13) exactly.
- 8 slots x 45 deg about an off-origin caxis: every wall centroid
  equals the cos/sin rotation of instance 0 (rel dev 0.000e0).
- 4 bars x 90 deg overlap: union is one cross, never the summed volume.
- pattern records are bit-identical across rebuilds (keys + centroid
  f64::to_bits + num_tris); suppress/reorder survive M8 guards.
- patterned ellipse/spline walls stay `F0:unmatched` — we never mint
  fake analytic records (NAMING.md M10, gate_patterned_ellipse_walls_*).

E render gate (m10_capture.rs, llvmpipe/Vulkan): examples/m10-pattern.pcm
builds from text to genus-10 solid, exact-polyhedron volume rel dev
1.33e-16; 10 named cylindrical wall components vs the bore-plate
baseline's 1; canonical .pcm re-emit re-parses to identical volume bits
and identical face-key list; pixels: blue plate 88108, see-through
background islands per scanline = 2 (ring row) and 2 (grid row), mirrored
lug projects 23 px past the plate +x edge with a 225/225-px solid window.
Image committed at docs/m10-pattern.png (also vision-checked: 6-hole
bolt circle, 2x2 grid, both lugs, no artifacts).

What M10 does NOT claim: path/curve-driven patterns; mirror or pattern
over faces/edges as operands; derived construction planes (offset,
angle, tangent, midplane); GUI pattern/mirror editors (M10 brief: no
GUI interactive editing); FM-2 component-index stability when pattern
instances cross (documented, deferred to the editor milestone).

## M11 evidence (2026-12-06, assemblies first rung; commits 80fd364 / 477fc49 / ed532bd)

Gates, this box, `main` after F: `cargo fmt --all --check` rc 0;
`cargo clippy --workspace --all-targets -j 3 -- -D warnings` rc 0;
`cargo test --workspace -j3` rc 0 — 201 passed / 0 failed
(authoritative log: ~/hotline-harness/m11-tests.txt). Baseline 188;
M11 adds 9 m11_gates integration gates, 3 lib unit tests (timeline
joint/assembly rules, model grammar round-trip + parse-time operand-kind
refusals), 1 headless capture gate. No new crates (Cargo.lock untouched
vs baseline bb8edf3). No kernel swap, no GUI edits.

Engine facts proven by gates (not assumed):
- face-contact zero law: AND of solids touching at a face has
  `volume().to_bits() == 0x0` — EXACT zero, not epsilon; the touching
  union is the exact sum. Designed box overlap AND == 2400.0 exactly.
- assembly union is overlap-corrected, never summed: demo
  28800 + 16000 − 2400 = 42400.000000 (raw sum 44800 printed alongside).
- rotcomponent: rotate-about-named-caxis then translate lands the bar
  with overlap 600.0 (1e-9 tolerance — the ~2e-16 quaternion residue
  documented in NAMING.md M10; unrotated pairs gated at the bits).
- determinism law: BOM + interference text byte-identical across
  independent runs (in-process gates; cross-process
  `physcad bom examples/m11-assembly.pcm | sha256sum` twice =
  8d39383572593782fc30330a1e8e396e822f181f123c1cad8047989f91c838ee;
  `physcad interference` twice =
  b1f334d03f827c1b5b2e99c96ada0d40266daa6b272dee0a32a158f3fe05aece).
- naming gauntlet: re-ordering component statements + assembly parts
  (ids pinned) -> identical component keys A{id}, bit-identical body
  volumes, identical root face-key list, byte-identical BOM text.
- old-file compat golden: every pre-M11 example parses + evaluates +
  (geometry-only) canonical re-emits to an identical feature table;
  M3 volume goldens hold (bore-plate 28309.777414, torus-plate
  9903.265535, |dev| < 1e-6).
- joints are DATA: pinned ids survive canonical re-emit; a boolean
  consuming a joint fails at eval time naming it; trailing joint never
  becomes the root; suppression of jointed features hits the live-
  consumer guard. No solver math anywhere (`fixed`/`coincident_axis`
  evaluate to nothing — we never half-solve).

E render gate (m11_capture.rs, llvmpipe/Vulkan): one `evaluate_dag_with`
feeds all four scene items; components in their own colors prove the
pixel file is an assembly, not a blob (blue 46038, copper 30810, green
2196, amber 16814 px); the amber marker (exact kernel AND, 1.45x
x/z-scaled collar +3 mm y, documented as a visibility exaggeration)
brackets the copper lug: amber bbox >= copper lateral span with >=4 px
margin, marker top below the lug top, and a marker-band scanline
`blue|amber 16|copper 164|amber 16|blue`. Image committed at
docs/m11-assembly.png (sha256 fa244c3535794926f17cfa7d682c14dc7b7613f99ef6db2be8d0792bc48ef88d;
vision self-check: plate + copper box + hanging green box + amber
collar around the copper base, no artifacts).

What M11 does NOT claim (honest): the joint SOLVER (only the
`fixed`/`coincident_axis` data seam ships — placing a component FROM a
joint is M11b); GUI assembly tree / drag-place editing; interactive
Move & Align; joint limits and motion-time collision; cross-file
linked parts (sub-assemblies nest in-file only); interference is
static pairwise component ANDs (no per-face clash classification,
no tri-conditional triple checks); FM-2/`#k` component-instance
references are unchanged from M10.

## M11b evidence (2026-12-06, place-from-joint solver; commits 47137bd / c8488dc)

Gates (recorded rc, no --release): `cargo fmt --all --check` rc 0;
`cargo clippy --workspace --all-targets -j 3 -- -D warnings` rc 0;
`cargo test --workspace -j3` rc 0 — **214 passed / 0 failed**
(authoritative log: ~/hotline-harness/m11b-tests.txt; baseline 201,
+10 m11b_gates +2 joint.rs unit tests +1 m11b_capture). Cargo.lock
byte-identical to baseline (no new crate deps). No kernel swap; GUI
untouched (capture-only farm).

Solver reuse (the roadmap line this rung was about): the M4/M9 LM core
was FACTORED in place — `sketch::solver::LmSystem` (terms + slots +
labels over a generic `Scalar`), `solve_lm`, Cholesky step, Jacobi
eigen rank report and `block_rank` now serve BOTH consumers; the
sketch solver is an adapter (`SketchSystem`) and its 201 baseline
gates stayed green on the refactored core (only numerics additions:
`sin_v`/`cos_v` on Scalar for smooth Rodrigues coefficients).

A — fixed = exact copy (zero solver): `gate_fixed_copy_is_bit_exact_transform_identity`
asserts copied (x,y,z) via `f64::to_bits`, targets keep their OWN body,
chain jf(pa,fb)+jg(fb,lg) propagates. Legacy `examples/m11-assembly.pcm`
(`jfix = fixed(lb1, pa)`) now SOLVES: `gate_two_arg_joints_carried_and_legacy_file_solves_exact`
re-pins the post-solve AND at exactly 4800.0 bits (plate copied onto the
lug) and the solved file round-trips canonical .pcm (fixed point x2).

B — coincident_axis = 6-DOF LM: residuals = cross(d_b,d_a) +
cross(p_b-p_a,d_a) over (x,y,z,rx,ry,rz) (rotation vector, radians in
the solve; mm/deg in the grammar). Demo `examples/m11b-solved.pcm`:
written post at (36,12,0)+25/0/-20 deg tilt solves to (38,12,0,0,0,0)
within 1e-8 (hand-computed: ground axis line x=38,z=0; zero net slide
keeps the written axial offset y=12; minimum-twist kills the roll),
LM 6 iters, max|res| 9.5e-14, dof=2 REPORTED with the pinned WARN line
(`gate_underconstrained_reports_honest_pinned_warning` re-asserts the
exact text). Two perpendicular joints fully constrain a block
(rank 6, dof 0, redundancy honestly listed): center (10,8,10) +-1e-8
and a +-90 deg quarter turn about Y, post-solve AND 1200.0 +-1e-9
(`gate_two_axis_fully_constrained_matches_hand_transform`).
Contradictory pair (one body axis on two parallel ground lines 40 mm
apart): UNSOLVED rows, `all_solved=false`, placements bit-identical to
written (never half-written), LM report max|res| > 1e-3
(`gate_contradictory_joints_unsolved_never_written_back`).
Canonical fill symmetry re-checked, not assumed: post-fill max|res|
<= 1e-9 gate constant `FILL_RESIDUAL_MAX`.

C — solve -> interference: `physcad solve examples/m11b-solved.pcm`
prints joint rows, placement readout (mm,deg), the LM core report, then
the M11 interference body on the SOLVED placement; collision cases print
`<-- INTERFERENCE` + nonzero exact volumes (fixed-buried 2400.0 x3
bits-exact; LM two-joint block 1200.0 +-1e-9); `--out` writes solved
canonical .pcm. Determinism: `gate_solve_text_byte_identical_across_runs`
on three sources; cross-process CLI x2:
`sha256` of solve output recorded in the verdict.

D — capture: docs/m11b-solved.png (960x540, llvmpipe): BEFORE group
(steel plate 19312 px, copper tilted post 3202 px) strictly LEFT of
AFTER group (blue plate 19519 px, green upright post 4477 px);
position-neutral lean probe — top-vs-bottom silhouette center shift
upright ~3 px vs tilted ~68 px (24*sin(32 deg)*mm_px expected scale),
upright silhouette = the 12 mm edge; scanline cross-order proves
before->after left-to-right; solved assembly union = exact disjoint sum
28800 + 3456 = 32256 (+-1e-6), kernel AND exactly 0.0. Vision
self-check clean. sha256 58c091b4315a6a88168e2acba8e4b0839689612a318dc9585ac2ec88a9e2f2d8.

E — docs: MODEL_FILE.md M11 grammar (`placed()` + 3-operand
coincident_axis + solve semantics), NAMING.md M11 section (solve
preserves A{id}/face keys; UNSOLVED/CARRIED honesty), FEATURE-PARITY
Joints / Move-and-Align / Limits-and-collisions rows deepened (no
status flips — ledger 11 DONE / 32 PARTIAL / 179 MISSING = 222,
recounted programmatically). Non-claims: GUI assembly list, select-and-place
verbs, dragging, motion/limits, mate types beyond the two.

## M11c evidence (2026-12-06, plane + distance mates on the shared core; commits 2c68230 / 1048e74)

Shared numerics only: `sketch::solver::LmSystem` gained heterogeneous
terms (6/4/1/1 equations per joint kind) — sketch constraints and ALL
five joint kinds run the same iteration, Cholesky step and Jacobi rank
report. No second LM, no new deps (Cargo.lock byte-identical).

A — coincident_plane: `gate_exact_closed_forms_survive_at_bit_identity`
(axis-aligned written pose -> closed form seeded as LM warm start ->
Placed params bit-identical to the hand anchor (0,12,0) and pin
(20,32,28), row max|res| EXACTLY 0.0 bits, and the solved block-on-plate
face contact AND is exactly +0.0 for all six pairs);
`gate_lone_plane_joint_honest_dof3_and_warn` (dof=3 + pinned WARN text
naming the plane and the fill); `gate_flip_aware_plane_offset_bit_exact_and_bite_exact`
(operand written facing DOWN + offset 3 -> flip pinned -1 -> pose
(0,-3,0) bit-exact, zero rotation preserved = never flipped, designed
bite EXACT 5400.0); `gate_contradictory_plane_pair_unsolved_never_written_back`
(M11b must-warn law extends to new kinds: UNSOLVED rows, placements
bit-identical to written).

B — distance kinds: sphere `|p_b - p_a| - R` over caxis ANCHOR points
(dof=5 WARN + written-orientation fill, `gate_lone_sphere_joint_honest_dof5_and_warn`);
axial station `dot(p_b - p_a, d_L) - S` (`gate_axis_plus_axial_composed_hand_anchor_1e_minus_8`:
composed mover rank 5/6 dof 1 — distance_axial KILLED the slide DOF
M11b could only canonically fill — LM anchor (38,12,0,0,0,0) to 1e-8
including orientation after the shared-line minimum-twist fill;
`gate_shared_line_twist_warn_pinned_text`). Exact-path unit law
(joint.rs lib test): closed-form seeds satisfy their own residuals at
bit-exact 0.0 before the LM ever steps.

C — grammar additive: `gate_new_joint_grammar_accepts_and_rejects_sharply`
(new tokens parse; caxis-as-plane / plane-as-anchor / non-placement
mover / arity / negative-radius refusals name the grammar; offset
round-trips; zero-offset plane joint keeps the 3-operand canonical
spelling; 3-arg sketch `distance` untouched);
`gate_two_operand_plane_carried_as_data`.

D — re-solve-on-edit: `gate_resolve_on_edit_placements_track_with_exact_numbers`
(plate height 12->18 + plane y 6->9 -> block y 12->15 BIT-exact;
radius 18->30 -> pin y 32->44 BIT-exact; untouched post reproduces its
LM anchor); `gate_resolving_a_solved_file_is_a_fixed_point_and_text_is_deterministic`.
Cross-process CLI sha256 x2 this session: `physcad solve
examples/m11c-mates.pcm` 9c9d216a5df1e1a0.. IDENTICAL x2; edited
variant 4d96dd1fb9d4709e.. IDENTICAL x2; solve of the solved --out
file 0e51a527bfc92b47.. IDENTICAL x2.

E — capture: docs/m11c-mates.png (960x540, llvmpipe): steel 13041 /
copper 4432 / amber 3177 / violet 2350 px LEFT of blue 10106 / green
4002 / cyan 3013 / magenta 3162 px; plane probe before gap +41 px vs
after overlap +44 px (block ON the plane); station probe post base at
plate mid-height (blue center row) within 5 px; center-drop probes
re-derive 28 mm (plane), 28 mm (station), 14 mm (sphere) within
25-30% of the plate-silhouette mm_py = 3.01; unions exact disjoint
sum 40896 (+-1e-6) both sides. Vision self-check clean; the purple
column's apparent touch and the cyan hover are projection/by-design
positions (pin is behind the plate in z; post stands beside it).
sha256 02e28a6fe7dc2a38eb3ee7012e7442cd369fb6c62562a56629b52d8a816332fb
(byte-stable across two process runs).

E — docs: MODEL_FILE.md M11 grammar (+coincident_plane/distance/
distance_axial, offset semantics, flip law), NAMING.md M11 section
(new joint kinds mint no faces; solve identity law unchanged),
FEATURE-PARITY Joints / Move-and-Align / Limits-and-collisions rows
deepened (no status flips — ledger 11 DONE / 32 PARTIAL / 179 MISSING
= 222, recount counted programmatically). Non-claims: GUI assembly
list, select-and-place, dragging, motion/limits, gear/rack/limit/
parallel/tangent mates, parent joints.

## M12a evidence (2026-12-06, assembly GUI face; commits 1a9b537 / 87e3709 / (docs))

Scope: the M11c verdict's candidate 1 — the assembly GUI face. Engine
work: NONE (zero engine diff: no solver, no grammar, no report change;
Cargo.lock untouched). GUI work: crates/physcad-view/src/assembly_app.rs
(the AssemblyApp state + eframe window), one paint hook in app.rs
(`paint_scene_tinted`, existing viewers behavior-identical), main.rs
dispatch (assembly root -> assembly window, `--timeline` overrides),
sha256.rs (FIPS-180-4, in-crate, no deps; unit-gated: empty / "abc" /
56-char vector verified against `sha256sum` output).

A — list window face (state-gated headless, m12a_capture.rs gates 1-5):
rows in A-id order (A5..A8 on the m11c demo), Body column carries the
BOM body key (`B1 plate_body`..), Placement column —/T/T·R/T lifted
through `joint::written_pose` (the post's written 25° tilt reads T·R
idle and T after the solve rewrites it axis-aligned), Solve state
column shows ONLY words earned from engine data: idle FIXED (grounded
+ fixed()-mover) / UNSOLVED (unsolved movers), post-solve words from
`JointSolve` rows (m11c demo: FIXED + 3 WARN — every m11c mate kind
carries its honest fill WARN; m11-assembly: FIXED 1 joint row; the
carried gate's 2-operand coincident_axis: CARRIED). Single pick,
replace-on-pick, re-click-clears, viewport highlight via color mix.

B — one-path proof (gate 2): the GUI stores the exact
`joint::solve_text` body it ran; test recomputes solve_text on a fresh
parse of the same file and asserts BYTE equality (body and its sha256
shown in the status), and canonical_pcm(GUI-applied model) ==
canonical_pcm(CLI-applied model) byte-for-byte. The CLI line
"placements not written back for those movers" is reused verbatim on
honest failure.

C — pixels (gate 6): stage idle 4 classes >1200 px (steel 17467,
copper 4910, amber 5092, violet 4241), block 40 px clear above the
plate; stage solved 4 classes >1200 px (blue 13392, green 4994, cyan
3746, magenta 3921), amber < 200 (no collar, no amber part), block-on-
plate silhouette overlap 48 px, post base within 12 px of plate mid-
height, plate-calibrated center drops 84.5/81.5/51.0 px vs the 91/91/46
px expected for 28/28/14 mm mates (25% gate); second size 1280x720
same classes >2000 px. Stage clash (m11-assembly, Solve then
Interference): collar scanline y=161 = blue|amber|green|amber|blue —
the M11 bracket law at the bite's own location; collar row names the
exact 4800.000 mm^3. PNGs promoted (shas above), byte-stable x2.
Vision self-check NOT run this session (endpoint timed out twice) —
the pixel-class gates above carry the claim instead.

Not claimed (M12b menu): auto-re-solve-on-edit (the window has no
param editor to hook — M11c's D seam stays headless-only), GUI
placement/joint editing, drag-to-place/snap-to, BOM qty aggregation in
the list, joint-limit and motion-time collision, per-face clash
classification, and pixel-gating of the egui chrome itself (needs a
display or an egui offscreen harness that does not exist here).

## M12b evidence (2026-12-06, pose editor + auto re-solve; commits e72499e / 7a92732 / cccba93 / (docs))

Pose editor (assembly_app.rs): picking a placement row opens a
`POSE A{id} (mm, deg)` section — six DragValue fields prefilled from
the WRITTEN pose. Apply = the EXISTING timeline edit primitive
`Timeline::set_op` writing a `placed()` node (the same primitive
`push_pull` and `joint::solve_joints`' write-back use — one-path law;
gate: the same edit done by hand through `set_op` yields a
byte-identical canonical model) + canonical re-emit (reparse/re-emit
identity gated), then the UNCHANGED Solve verb auto re-solves riding
the gated M11c-D seam. Cancel is a model no-op (canonical bytes
identical, solver never ran, later field writes rejected, next open
re-prefills from the written pose). Non-placement operands refuse
sharply ("not a placement node — no pose to edit").

Exact numbers (mirror of m11c_gates::gate_resolve_on_edit_placements_track_with_exact_numbers):
plane-mate in-plane edit blk z 0→10 lands at bit-exact (0, 12, 10);
sphere-mate written-side flip pin y 46→−20 lands at bit-exact
(20, −4, 28) (the body never jumps through the anchor — the EDIT
selects the side); untouched LM post anchor reproduces (38, 12, 0) to
1e-8. WARN joint rows == the CLI body's verbatim lines (gated equal).
UNSOLVED never writes back: contradictory-plane model + written z
30→50 keeps exactly (0, 0, 50, 0, 0, 0) bits, rows UNSOLVED, the
status shows the CLI's honest failure line in red.

Determinism (hard rule): edited+solved pcm byte-identical across TWO
separate `physcad solve --out` CLI processes (sha256 follows from byte
identity) and equal to the in-process engine path
(m12b_determinism.rs, CARGO_BIN_EXE_physcad).

Capture stage 4 (m12a tier): blk written x 0→10 + Apply: solved blk
(10, 12, 0) exact; blue/cyan/magenta bboxes BIT-identical to stage 2
(root bbox invariant → same fit scale); green silhouette slides right
~half its own screen width (10 mm self-calibrated, ±12%), vertical
unchanged (normal coordinate still pinned). Camera law (world X →
screen horizontal) recorded by a throwaway probe test, removed before
commit. docs/m12a-assembly-gui-edited.png sha256
264b1d6d5789eeaab79c52a82a0787f5f114c399dcb5d7e52c7b14d8ac1fbc29,
byte-stable x2 across rerender processes.

Gate record: fmt rc 0; clippy -D warnings rc 0; cargo test --workspace
-j3: 241/0 in 28 suite binaries (234 baseline kept + 5 editor gates +
1 determinism gate + 1 stage-4 capture) → ~/hotline-harness/m12b-tests.txt
rc 0. Commit-message honesty: 7a92732 claimed "fmt 0" but its tree was
fmt-dirty (check output rc 1); fixed by cccba93 (fmt-only), fmt 0
re-recorded at every later checkpoint.

Not claimed: drag-to-place / snap-to / interactive move (numbers only),
expression input, joint creation/editing UI, BOM qty aggregation,
egui-chrome pixels (list + fields state-gated headless, same M8b tier),
vision self-check (endpoint not run), nested-assembly tree expand.

## M12c evidence (2026-12-06, joint creation UI; commits 9a2f93c / 551b5a0 / 4d7856a / 785cb03 / (docs))

Shared guards (model.rs): the five joint calls' ARITY refusals and
OPERAND-KIND guards were lifted VERBATIM out of the file parser into
`joint_arg_sig` (private; the parser's sig-phase arm calls it) and
pub `joint_arity_guard`/`joint_admission` (the parser's construction
arm calls it). The assembly window's offer filter runs the same pair
in the parser's order — the guards ARE the CLI's, and the refusal
strings cannot drift (gates pin several lines byte-for-byte, e.g.
`coincident_plane(): operand 3 ("plt") must name a component,
rotcomponent, or placed node (the part to move)` shape family, the
`got {n}` arity lines, and the negative-radius line).

Creation face (assembly_app.rs): two-row operand selection (`#1`/`#2`
highlights + optional mover slot + offset/radius field) over component
rows and a DATUMS section (`F{id}` caxis/cplane rows); positional
fill/cascade semantics; `New joint` / `Cancel creation`. Create =
guard (verbatim refusal on mismatch) -> `Timeline::push` of the
admitted `GeoNode::Joint` (the parser's own primitive; name `joint{N}`)
-> UNCHANGED Solve verb (M12b auto re-solve seam). UNSOLVED keeps the
written joint node (gated: node survives, rows UNSOLVED, written
placement bits survive, honest red line).

Gates: m12c_joint_creation_gates.rs 11 (offer guard parity, slot
law, cancel no-op, five kinds created == hand-authored canonical bytes
+ BIT-EXACT solved poses (plane 0/2 mm, distance, axial; axis LM 1e-8
+ byte-identity vs the hand twin), refused create touches nothing,
UNSOLVED keeps written); m12c_determinism.rs 1 (created+solved pcm
byte-identical across two CLI `solve --out` processes, == in-process).
Capture stage 5 (m12a tier, test 8): plate pixels bit-identical, green
descends ~42 px (10 mm; 30..55 band + rigid/contact laws probe-
recorded via a throwaway test, removed before commit).
docs/m12a-assembly-gui-joint-created.png sha256
dc63188dcede0b1f05484030ae2de181424c0f701087b66a53119fab48b3e03b,
byte-stable x2 across rerender processes.

Driver honesty note: adding a third GPU test to m12a_capture made the
full `-j3` suite SIGSEGV inside llvmpipe x2 (100 GiB host RAM in use,
parallel harness threads). `render_stage` now takes a process-wide
lock (one wgpu device per binary at a time); full suite green x2 after
(254/0 in 30 suites, rc 0, ~/hotline-harness/m12c-tests.txt).

Not claimed: viewport face-picking (rows only — viewport component
pick stays the M12a single-pick highlight), drag/snap, joint EDIT or
delete UI (creation only; edits stay file-side or via the pose editor),
expression input for mm, face-edge-anchor operand picking, clash
classification. M12d candidates (from the M12b list + this rung):
BOM qty table in the window; per-face clash contact rows; egui-chrome
xvfb pixel tier; joint EDIT/delete UI + joint inspector; `physcad
edit` pose/joint verbs; datum visibility toggles.

## M12d evidence (2026-12-06, face-pair clash attribution + BOM-in-window; commits 0461a2d / 7355e61 / 5ca79cd / d9f202f / (docs))

Engine (A): attribution runs on `Evaluated::tables` — the SAME
placement-transformed declaring records evaluation built (component/
rotcomponent/placed arms), so `physcad interference`, the solve ->
interference composition and the assembly window all name faces from
one table source (no second table anywhere). Overlap pairing brackets
each weld component of the AND boundary; the arithmetic is
hand-verified in the gates: m11 demo plate y -6..6, lug1 y 0..20 ->
region y 0..6 -> pair plate +y x lug -y, gap 6.0 to the bits; the
stage-6 model's 2 mm bite ANDs 200.000000 mm^3 with gap 2.0. Touch
pairing demands coplanar declaring planes (within the standing
MATCH_EPS) AND a real in-plane facet overlap (pure-f64 triangle clip
area > 1e-6 mm^2): the m11 lug twins share x/z declaring planes but
name nothing (regions disjoint), and solved coincident_plane mates
(M11c exact closed forms, e.g. blk at (0,12,0)) name the contact the
solve generated at AND +0.0 bits — "plane mates mint exact contact
faces post-solve" surfaced. Curved declaring faces (cylinder walls,
caps) participate in NAMING but not in pairing this rung: a region no
PLANE pair brackets (containment, all-curved boundaries) names nothing
rather than guessing — stated in NAMING.md M12d.

Window (B): the BOM sub-table rides `assembly::bom` + the ONE
`bom_row_line` format — the equivalence gate compares the rendered
lines to the rows extracted from `bom_text` (the verb body) byte-for-
face on both corpus demos, linked-copy qty=2 included; CLASHES rows
render `face_pair_line` verbatim; the amber collar's SceneItem name
carries the pair keys. No marker for contacts (collars stay AND-region
markers); contacts earn rows only (honest face split, recorded).

Gates (C): 6 + 2 + 3 = 12 new (m12d_gates / m12d_determinism /
m12d_window_gates). The pre-M12d interference golden was recorded
from the 9d233b4 binary BEFORE the engine change and pinned into
`cli_output_is_additive_and_old_lines_are_stable` (every old line
verbatim; strip-added-lines == old lines). Cross-process x2: two
separate `physcad interference` processes byte-identical stdout ==
the in-process report body the GUI rides (one-path, sha follows the
bytes).

Capture (D): stage 6 png promoted —
docs/m12a-assembly-gui-bom-clash.png sha256
84fca790dd79f13c17fe3a60b25ef38c6e08f907123b634d81f76d0ebdb6bcec,
byte-stable x2 (two renders inside the test + identical sha from a
rerun process). egui chrome has no headless pixels (M8b/M12a
precedent): BOM visibility and pair-named rows are state-gated; the
PIXEL claim stage 6 carries is that the pair-named collar still
brackets the bite — scanline blue|amber|green|amber|blue at y=262
through the M12d scene rebuild.

M12e candidates: curved-face pairing (wall/cap vs plane — generalize
the bracket test off plane normals); containment attribution (A-inside-
B names the containing shell honestly); `physcad interference --json`
machine-readable face-pair output; CLASHES row pick -> highlight BOTH
components + the collar in the viewport (and the named faces' region
tint); joint EDIT/delete UI + joint inspector (carried from M12c);
datum visibility toggles; xvfb egui-chrome pixel tier; a materials
system BEFORE BOM weight/cost columns (materials stay honest-missing
this rung too).
