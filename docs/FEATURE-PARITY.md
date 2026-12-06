# FEATURE-PARITY.md — the parity ledger, counted not felt

**Target spec:** PhysCAD (`https://physcad.io/features/list`), fetched 2026-12-03,
source HTML `sha256 2b522ee496148bf93f421906ee808c7512ceca56d5d347791218702df849223f` (kept out-of-repo at `~/hotline-harness/physcad-spec/list.html`).

**Law (docs/SURVEY.md row 1):** PhysCAD is *"spec to build to, not code to reuse"*.
This ledger records only their **function names** — their prose, wording and UI layout
are not copied into this repo. Feature behaviour is not protectable; their text and look are.

## Score: 222 target functions — ours **DONE 11, PARTIAL 32, MISSING 179**

33 rows are gated on a curved-surface (B-rep) kernel, flagged **K**.

| Section | target | done | partial | missing |
|---|---|---|---|---|
| Modeling | 36 | 1 | 8 | 27 |
| Sketch | 18 | 2 | 6 | 10 |
| 3D Sketch (Labs) | 5 | 0 | 0 | 5 |
| Assemblies and joints | 16 | 2 | 3 | 11 |
| Sheet metal | 9 | 0 | 0 | 9 |
| Drawings | 11 | 0 | 1 | 10 |
| CAM | 74 | 3 | 6 | 65 |
| Import and export | 10 | 0 | 3 | 7 |
| Rendering and studio | 9 | 1 | 0 | 8 |
| Parameters | 5 | 1 | 1 | 3 |
| Plugins | 4 | 0 | 0 | 4 |
| AI and MCP | 5 | 0 | 0 | 5 |
| Workspace | 15 | 0 | 3 | 12 |
| Platforms | 5 | 1 | 1 | 3 |

## What the numbers actually say

- **The MISSING count is inflated by CAM distribution, not engineering.** 74 of 222 rows are CAM,
  and ~40 of those are one row per machine post (Haas, Fanuc, ShopBot, …). Our one
  GRBL-dialect post + grammar gate scores 1 row against 40. Closing CAM rows is mostly
  post-file authoring, which is cheap; it is not where the product is thin.
- **The kernel fork buys exactly 33 rows** (fillet, chamfer, shell, loft, sweep, coil,
  thread, hole wizard, sheet metal, surfaces, mesh→solid, draft, delete-face). Until the
  Truck-vs-OCCT decision is taken, those 33 are unwritable, and so is every part that
  needs an edge break. This is the decision gate SURVEY.md called "M5+".
- **The rows that make a machined part possible need no kernel at all:** sketch depth
  (14: parallel/perpendicular/equal/concentric/on-curve/symmetric constraints, shapes,
  trim/extend/offset/fillet) — SHIPPED at M9 — and timeline UX (suppress, reorder,
  Push/Pull) — SHIPPED at M8 — and pattern + mirror + construction planes — SHIPPED
  at M10 (rect/circular lattices, plane mirror, model-level cplanes/axes; path
  pattern stays open). Assembly basics (components, placement, BOM,
  interference) are SHIPPED at M11; the joint solver reusing our 2D LM
  machinery generalizes to 3D constraints stays M11b. Remaining
  no-kernel rungs: drawings (11) and the assembly remainder.
  That is ~55 rows of real capability that
  sit in front of the hard 33; 33 of them are now closed — M11 opened the
  assembly rung (Components + BOM DONE; joints pinned as a data seam,
  placement and static interference PARTIAL; the joint SOLVER is M11b).

## Ladder read

| rung | delivers | rows closed | needs |
|---|---|---|---|
| M8 | timeline UX: suppress / reorder / edit-suppressed + direct Push/Pull | ~3 | none |
| M9 | sketch depth: 4 missing entity kinds + 7 constraints + trim/extend/offset/fillet-on-sketch | ~12 | none |
| M10 | pattern (rect/circular/path) + mirror + construction planes | ~5 | none |
| M11 | assemblies + joints + BOM (solver reuse, CSG interference) | ~16 | none |
| M12 | MCP/headless face: every engine verb reachable from an agent (PhysCAD's own AI section is 5 rows) | ~6 | none |
| M13 | kernel decision spike (Truck Apache-2.0 vs OCCT LGPL-2.1+exception), throwaway | unlocks 33 | decision |
| M14 | drawings | ~11 | after M11 |
| M15 | mesh→solid (the AI-generation bridge: generated/photogrammetry mesh becomes a real body) | ~2 | M13 for fillets |

## Row ledger

### Modeling (36)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| Timeline and direct editing | PARTIAL |  | M8 shipped: suppress/unsuppress (live-consumer guard), reorder (move_to, dependency-checked), edit-suppressed (set_op), direct Push/Pull via face keys (Timeline::push_pull; tool-wall pulls edit the tool); M12b: assembly placement POSE editing in the GUI rides the SAME set_op primitive (see Move and Align). Still missing: group, roll back. `.pcm` `!` marker + canonical re-emission (`physcad edit --out`) |
| Stable references | PARTIAL |  | naming.rs analytic FaceRecords + NAME@K pins; mesh-continuity heuristic, FM-1..FM-7 documented in NAMING.md |
| Extrude | PARTIAL |  | sweep.rs distance-only; no symmetric / two-side / up-to-face / taper / start offset |
| Revolve | PARTIAL |  | sweep.rs full + angle about an axis; no two-sided |
| Sweep | MISSING | K | - |
| Loft | MISSING | K | - |
| Coil | MISSING | K | - |
| 3D Spline | MISSING | K | - |
| Wrapped sketch | MISSING | K | - |
| Fillet | MISSING | K | - |
| Chamfer | MISSING | K | - |
| Shell | MISSING | K | - |
| Expand | MISSING | K | - |
| Thicken | MISSING | K | - |
| Draft | MISSING | K | - |
| Delete Face | MISSING | K | - |
| Move Face (Labs) | MISSING | K | - |
| Hole | MISSING | K | - |
| Thread | MISSING | K | - |
| Combine | DONE |  | csg.rs Union/Cut/Intersect gated to 1e-6 mm^3 vs analytic volumes (m3_gates) |
| Split Body | MISSING | K | - |
| Mirror | PARTIAL |  | M10: `mirror()` over a named `cplane` (point-normal, or the vertical plane through a sketch line/cline); implemented as a det(−1) mesh reflection + winding swap that must pass `closed_manifold_check()` before the kernel eats it — exact-double volumes gated (m10_gates mirror_touching_boxes_exact_double, mirror_over_sketch_cline_doubles_prism_exactly); mirrored faces keep the declaring feature's key as `#k` components (NAMING.md M10). Missing: mirror over a planar face/edge operand, GUI interactive mirror editing |
| Pattern | PARTIAL |  | M10: `rectpattern()` (NX×NY translation lattice) + `circpattern()` (N copies rotated about a named `caxis`) duplicate the feature at the DAG level — each instance reuses the operand's cached manifold and reflects/rotates its analytic FaceRecords; overlap unions are exact, not summed (m10_gates: bore lattice vs exact polyhedron rel 1e-6, 4×90° crossing bars = one cross; 8×45° disc-slot centroid rotation dev 0.000e0; suppress/reorder survive M8 guards); demo examples/m10-pattern.pcm + docs/m10-pattern.png. Missing: path/curve-driven pattern, edge/face direction references, GUI pattern editor |
| Scale Bodies | MISSING |  | - |
| Primitives | PARTIAL |  | Box, Cylinder, Sphere, Torus in the grammar; no Cone, Pyramid, Prism, Polyhedron |
| Decal | MISSING | K | - |
| Construction planes and axes | PARTIAL |  | M10-A: `cplane()`/`caxis()` are timeline citizens — pinned ids, rename, suppress with live-consumer guard — but never solids: never root, rejected by name as boolean/move operands (m10_gates construction_never_root_and_rejected_as_boolean_operand, gate_mirror_plane_operand_validation, gate_circpattern_axis_operand_validation); forms are point-normal + two-point + (SKETCH, CLINE) lifted, resolved against the SOLVED sketch (m10_gates mirror_over_sketch_cline_*). MODEL_FILE.md M10-A. Missing: offset/angle/tangent/midplane derived construction grammar, GUI placement |
| Intersect curve | MISSING | K | - |
| Surfaces from curves | MISSING | K | - |
| Patch | MISSING | K | - |
| Extend and offset | MISSING | K | - |
| Surfaces to solids | MISSING | K | - |
| Materials | MISSING |  | - |
| Material Editor | MISSING |  | - |
| Looks and finishes | MISSING |  | - |
| Part properties | MISSING |  | - |

### Sketch (18)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| Lines and arcs | PARTIAL |  | Entity{Point,Line,Circle,Arc}; no midpoint-line / tangent-arc variants |
| Shapes | PARTIAL |  | M9: rect() two-corner + polygon() N-point entities and ellipse(); no circle 3-point/tangent variants, no slot (m9_gates: exact prism volumes) |
| Splines and conics | PARTIAL |  | M9: fit-point Catmull-Rom splines (interpolate their control points, region-closed) + ellipse conic (exact 64-gon extrude gate); no handle splines, no CSV/airfoil input |
| Point | DONE |  | Entity::Point first-class |
| Text | MISSING |  | - |
| Image | MISSING |  | - |
| Editing | PARTIAL |  | M9: trim/extend/offset/fillet-at-sketch as graph-edit ops (sketch::ops: carriers preserved, mitered line chains, tangent-point corner arcs, touched-constraint report) + `physcad sketch` CLI verbs with `--out` re-emission (m9_gates gate_ops_*); interactive in-canvas editing is a later GUI rung |
| Mirror and patterns | MISSING |  | - |
| Project | MISSING |  | - |
| Project Silhouette | MISSING |  | - |
| Slice | MISSING |  | - |
| Dimensions | PARTIAL |  | Distance/Angle/Radius constraints ARE the driving dims; no driven (reference) dims, no formulas in a dimension |
| Constraints | DONE |  | all 14 target names covered: ours 10 (Coincident, Distance, Angle, Horizontal, Vertical, Radius, Tangent x3, Fix) + M9 7 (parallel, perpendicular, equal, concentric, on-curve, symmetric, equal_spacing; bonus aligned_h/aligned_v point alignment) — own LM solver, dual-number exact Jacobians; m9_gates.rs closed-form gates (max\|res\| ≤ 3.9e-13, dof as designed). Fully-constrained-green UI is a later GUI rung |
| Construction and centerlines | PARTIAL |  | M9: cline entities are excluded from region boundaries by construction and are legal revolve axes (m9_gates cline-revolve exact annulus); dashed viewer render shipped (m9_capture.rs amber scanline run-count probe, docs/m9-sketch.png); M10: clines also feed model-level cplane()/caxis() (vertical-plane lifted axis, resolved against the solved sketch); diameter dimensions pending |
| Grid Snap | MISSING |  | - |
| Sketch on any face | MISSING |  | - |
| Clean Up Vectors | MISSING |  | - |
| Import and export | MISSING |  | - |

### 3D Sketch (Labs) (5)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| 3D Sketch (Labs) | MISSING |  | - |
| Planes as you go (Labs) | MISSING |  | - |
| Every sketch tool (Labs) | MISSING |  | - |
| Corners between planes (Labs) | MISSING |  | - |
| Use it for solids (Labs) | MISSING |  | - |

### Assemblies and joints (16)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| Components | DONE |  | M11: `component(BODY,X,Y,Z)` / `rotcomponent(BODY,AXIS,DEG,X,Y,Z)` place any solid body (feature-tree body or nested assembly) with pinned ids; `assembly(...)` root = exact kernel union (overlap-corrected, never summed — gated exact); component keys `A{id}` stable under file/parts re-order (gauntlet `gate_component_keys_stable_under_reorder_and_retes`: identical keys, bit-identical body volumes, identical face keys, byte-identical BOM). M12a GUI: the assembly window lists every component in stable `A{id}` id order with the `B{id}` body key and single-pick viewport highlight (`component_rows_stable_order_and_idle_words`; list chrome state-gated headless, no egui pixels without a display). Missing: GUI assembly TREE editing; GUI joint creation shipped in M12c — operands picked from rows, the five kinds offered by the parser's own guards (see Joints); placement editing got its GUI face in M12b |
| Joints | PARTIAL |  | M11 seam + M11b SOLVER on both kinds: `fixed(a,b)` = zero-solver EXACT transform copy (bit-identity gated `gate_fixed_copy_is_bit_exact_transform_identity`; chains in id order); `coincident_axis(ax_a,ax_b,comp)` = 6-DOF LM (x,y,z,rx,ry,rz per mover) on the SHARED sketch-solver LM core (factored `LmSystem`: dual-number Jacobians, rank/DOF report) — hand-computed placements reproduced (`gate_coincident_axis_hand_exact_placement`, `gate_two_axis_fully_constrained_matches_hand_transform`), under-constrained reported HONEST (dof=2 + pinned WARN line + deterministic canonical fill re-checked ≤1e-9), contradictions UNSOLVED and never written back. M11c deepens the SOLVER to five kinds on the SAME shared LM core (heterogeneous 6/4/1/1-equation terms, one LM — no numerics fork): `coincident_plane(PLA,PLB[,C[,OFF]])` — normals aligned + coplanarity along the normal, FLIP-AWARE offset pinned by the written operand facing (`gate_flip_aware_plane_offset_bit_exact_and_bite_exact`: DOWN-facing + 3 mm -> pose (0,-3,0) bit-exact, never flipped, designed bite EXACT 5400.0; dof=3 WARN + in-plane-slide/minimum-twist fill `gate_lone_plane_joint_honest_dof3_and_warn`); `distance(A,B,C,D)` sphere over caxis ANCHOR points (dof=5 WARN, `gate_lone_sphere_joint_honest_dof5_and_warn`); `distance_axial(L,AXB,C,S)` axial station — KILLS the slide DOF next to a coincident_axis over the same line (composed rank 5/6 dof 1, LM anchor (38,12,0,0,0,0) to 1e-8, narrow shared-line minimum-twist fill, `gate_axis_plus_axial_composed_hand_anchor_1e_minus_8`). Exact where exact exists: axis-aligned single-joint movers solve at hand closed forms fed to the shared core as warm start — solved params BIT-IDENTICAL to hand anchors (`gate_exact_closed_forms_survive_at_bit_identity`), contradictions UNSOLVED never written back (new kinds included). `physcad solve` composes solve → interference on the solved placement. M12a GUI: the assembly window's Solve button rides the SAME engine path as the CLI — `joint::solve_text` body byte-identical GUI-vs-CLI + applied `canonical_pcm` byte-identical, status line carries converged/sha256 anchor + face-word counts, and FIXED/SOLVED/WARN/CARRIED/UNSOLVED mirror the readout words verbatim (`solve_uses_engine_path_and_shows_anchor_and_face_words`, `fixed_joint_reports_fixed_and_interference_draws_collar`, `carried_joint_reports_carried`). M12b GUI: a pose-editor Apply AUTO RE-SOLVES on that same seam — the gated M11c-D numbers reproduce IN the GUI (plane in-plane edit -> bit-exact (0,12,10); written-side sphere flip -> bit-exact (20,-4,28); untouched LM anchors 1e-8), WARN rows verbatim == CLI body, UNSOLVED never writes placements back (`apply_auto_resolves_and_placements_track_with_exact_numbers`, `unsolved_auto_solve_never_writes_placements_back`). M12c GUI: joint CREATION in the assembly window — two-row operand pick (component rows + DATUMS caxis/cplane rows, optional mover pick + mm field); the five kinds are offered ONLY where the CLI parser's OWN grammar guards pass — arity + operand-kind checks lifted verbatim out of the parser (model.rs `joint_arg_sig`/`joint_admission`, the parser delegates; refusals cannot drift) and shown VERBATIM on grayed kinds (`offers_gate_by_the_cli_parser_guards_verbatim`); Create pushes the admitted Joint node via the EXISTING `Timeline::push` primitive + auto re-solves (M12b seam): created+solved canonical bytes == hand-authored joint file for all five kinds, exact-path solved poses bit-exact (plane 0/2 mm, distance, axial; axis LM 1e-8), refused create touches nothing, cancel is a model no-op, UNSOLVED KEEPS the written joint (`unsolved_created_joint_stays_written_and_never_writes_placements`), created+solved pcm byte-identical across two CLI processes (m12c_determinism). Missing: gear/rack/limit/parallel/tangent mates, parent joints, GUI joint EDIT/delete (creation only), viewport face-picking for operands (rows only), select-and-place verbs + drag UX |
| Parallel and Tangent joints (Labs) | MISSING |  | - |
| Parent joints | MISSING |  | - |
| Constrain | MISSING |  | - |
| Rigid Group | MISSING |  | - |
| Motion links | MISSING |  | - |
| Limits and collisions | PARTIAL |  | M11: static pairwise interference detection — `physcad interference` ANDs every component pair through the kernel: designed overlap reports its exact volume (`2400.0` bits-level gate), face contact reports EXACTLY 0.0 (pinned zero law, `gate_interference_face_contact_is_exactly_zero`). M11b: post-SOLVE collision re-check — `physcad solve` re-runs the pairwise AND on the solved placement (solved-assembly collision gate: AND 2400.0 bits-exact + `<-- INTERFERENCE` marker). M11c re-gates the law THROUGH the new mate kinds: a solved coincident_plane pair whose faces coincide reports EXACTLY +0.0 bits (all six demo pairs, `gate_exact_closed_forms_survive_at_bit_identity`), and a designed flip-offset bite reports kernel-EXACT 5400.0. M12a GUI: the assembly window's Interference verb runs the same `assembly::interference` engine pass and draws the M11 amber AND-collar per clashing pair on the CURRENT (post-Solve) placement — collar row names the exact AND volume, status mirrors the engine line `interferences: N of M pair(s)`, pixel scanline blue|amber|green|amber|blue brackets the bite (`fixed_joint_reports_fixed_and_interference_draws_collar`, capture stage 3). M12d: clash classification one level deeper — face-PAIR attribution with NAMING keys, never mesh indices: nonzero ANDs name the declaring PLANE pairs that bracket each weld component of the overlap region (`pair   F1:face:+y x F2:face:-y  (region bracketed     6.000000 mm apart)`, exact slab gap), exact-0.0 pairs name COPLANAR declaring faces whose in-plane facet regions genuinely meet (`touch  ... (exact face contact — AND 0.0, pinned zero law)`, re-gated at the bits THROUGH attribution, incl. solved plane-mate contacts); coplanar-but-disjoint faces name NOTHING (false-positive refusal gate `coplanar_but_disjoint_faces_name_nothing`), containment overlaps stay unnamed rather than guessed; CLI output purely additive (strip-new-lines == pre-M12d golden, `cli_output_is_additive_and_old_lines_are_stable`), process-stable x2 (m12d_determinism: interference stdout byte-identical across processes == in-process body). GUI: CLASHES rows + collar scene names carry the same `face_pair_line` texts (`collar_rows_name_the_offending_face_pairs`, capture stage 6: scanline unchanged through the attribution path, promoted docs/m12a-assembly-gui-bom-clash.png sha 84fca790.. byte-stable x2). Missing: joint limits, motion-time collision, animation-time checks; curved-face (cylinder wall/cap) pairing — plane faces only this rung |
| Drive and animate | MISSING |  | - |
| Move and Align | PARTIAL |  | M11: placement transforms are .pcm data (translation; rotate-about-named-caxis then translate, contract order); re-order proof in the naming gauntlet. M11b: joint-DRIVEN placement — `physcad solve` computes placement transforms from joint constraints (exact copies + 6-DOF LM) and rewrites placement nodes in place (ids/keys survive). M11c: the RE-SOLVE-ON-EDIT seam — after a parameter edit to a solved assembly, `physcad solve` re-runs from the CURRENT placements (LM warm start): driving edits track with exact numbers (plate height 12→18 with its top-plane y 6→9 moves the mated block y 12→15 BIT-exact; sphere radius 18→30 moves the pin y 32→44 BIT-exact; `gate_resolve_on_edit_placements_track_with_exact_numbers`), re-solving a solved file is a fixed point, and solve output is byte-identical across processes (sha256 x2, verdict). M12a GUI: the assembly window's Placement column (—/T/R/T·R lifted through `joint::written_pose`, re-read after Solve so solved rewrites show) + single-pick viewport highlight locate each placement (`selection_is_single_pick_and_highlights_viewport`). M12b GUI: the pose editor — pick a placement row, six fields (x,y,z mm; rx,ry,rz deg) prefilled from the WRITTEN pose (`placed` params bit-exact, `component`/`rotcomponent` lifted through written_pose); Apply writes a `placed()` node through `Timeline::set_op` — the EXISTING edit primitive, gated equal to a hand set_op byte-for-byte (one-path law, canonical re-emit) — then auto re-solves; Cancel is a model no-op (gated). Edited poses track to exact numbers (m11c-D mirror); edited+solved pcm byte-identical across two CLI processes (m12b_determinism). Missing: interactive move/align in the viewer, snap-to, drag manipulators, expression input |
| Linked parts | MISSING |  | - |
| Linked copies | MISSING |  | - |
| McMaster-Carr | MISSING |  | - |
| Bill of Materials | DONE |  | M11: `physcad bom MODEL.pcm` — deterministic rows keyed on shared body definition (`B{id}`), quantities = linked copies, exact f64 unit/line volumes (qty x unit exact-double), id order; byte-identical across runs (in-process gates + cross-process sha256 `8d393835..`). M12a GUI: the assembly window's component rows carry the `B{id}` body key per component (read face). M12d GUI: the window gained the BOM SUB-TABLE — a `BOM` toggle rendering the bom verb's OWN rows through the single `assembly::bom_row_line` format the `physcad bom` body prints (GUI renders, never computes; gate `window_bom_rows_are_byte_identical_to_the_bom_verb`: window rows == verb rows byte-for-face on both corpus demos, linked-copy `qty=2` law included; toggle is state-only — canonical model bytes identical, `bom_toggle_is_state_only_and_untouches_the_model`; capture stage 6 state gate + promoted png). Missing: materials/cost columns (no materials system exists — honest) |
| Gears and pulleys | MISSING |  | - |
| Gridfinity | MISSING |  | - |

### Sheet metal (9)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| Sheet Metal | MISSING | K | - |
| Flange | MISSING | K | - |
| Contour Flange | MISSING | K | - |
| Corners and reliefs | MISSING |  | - |
| Fold location | MISSING | K | - |
| Unfold and Refold | MISSING | K | - |
| Flat pattern | MISSING | K | - |
| Sheet metal rules | MISSING |  | - |
| Convert to Sheet Metal (Labs) | MISSING | K | - |

### Drawings (11)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| One-click sheets | MISSING |  | - |
| Views | MISSING |  | - |
| Automatic dimensions | MISSING |  | - |
| Dimensions | PARTIAL |  | Distance/Angle/Radius constraints ARE the driving dims; no driven (reference) dims, no formulas in a dimension |
| Callouts | MISSING |  | - |
| Annotations | MISSING |  | - |
| Parts list | MISSING |  | - |
| Title block | MISSING |  | - |
| Drafting on the sheet | MISSING | K | - |
| Quality and line weights | MISSING |  | - |
| Output | MISSING |  | - |

### CAM (74)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| Setups | PARTIAL |  | cam/plan.rs single WCS; no multi-setup chaining |
| Stock | PARTIAL |  | box stock from the CSG model; no round bar / leftover-stock |
| Work offsets | MISSING |  | - |
| Several parts | MISSING |  | - |
| Workholding | MISSING |  | - |
| CAM from Sketch | MISSING |  | - |
| Use flat pattern | MISSING |  | - |
| 4th axis (Labs) | MISSING |  | - |
| Face | MISSING |  | - |
| 2D Contour | MISSING |  | - |
| 2D Pocket | DONE |  | adaptive pocket planner + examples/pocket-plate.pcm |
| Adaptive Clearing | PARTIAL |  | adaptive pocket with ring offsets; not constant-engagement roughing |
| Adaptive Flow (Labs) | MISSING |  | - |
| 2D Chamfer | MISSING | K | - |
| 3D Deburr | MISSING |  | - |
| Path | MISSING |  | - |
| V-Carve | MISSING |  | - |
| Slot Cut | MISSING |  | - |
| Drill | MISSING |  | - |
| Bore | MISSING |  | - |
| Thread | MISSING | K | - |
| Back side | MISSING |  | - |
| Probe Stock | MISSING |  | - |
| 3D Adaptive | MISSING |  | - |
| 3D finishing | MISSING |  | - |
| Rest machining | MISSING |  | - |
| Limits | MISSING |  | - |
| Tool library | PARTIAL |  | cam/feeds.rs computed feeds/speeds (Harvey Tool chart cited); no library file/format |
| Import and export | MISSING |  | - |
| Speeds and feeds | MISSING |  | - |
| Machine limits | MISSING |  | - |
| Cycle time | MISSING |  | - |
| Cut in order | MISSING |  | - |
| Stock simulation | DONE |  | cam/sim.rs simulates the POSTED path against the CSG stock |
| Checks | PARTIAL |  | gouge 0.40% < 0.5% + coverage self-cert 0.048 mm < 0.1 mm vs CSG boolean; no holder/vise/rapid/flute checks |
| Colors | MISSING |  | - |
| Plasma and laser | MISSING |  | - |
| Post options | PARTIAL |  | GRBL-dialect subset documented in CAM.md; no user-editable posts |
| Your own posts | MISSING |  | - |
| G-code checks | DONE |  | our grammar gate + independent third-party `gcode` crate parse cross-check (m7_gates) |
| PathPilot / LinuxCNC | MISSING |  | - |
| Mach3 | MISSING |  | - |
| Mach4 | MISSING |  | - |
| UCCNC | MISSING |  | - |
| MASSO and MASSO G3 | MISSING |  | - |
| Centroid (CNC12) | MISSING |  | - |
| EdingCNC | MISSING |  | - |
| Brother | MISSING |  | - |
| Haas (NGC) | MISSING |  | - |
| Fanuc | MISSING |  | - |
| Fadal (88HS, Format 2) | MISSING |  | - |
| Deckel Dialog 4 | MISSING |  | - |
| ACU-RITE MillPWR G2 | MISSING |  | - |
| Röders | MISSING |  | - |
| Makera | MISSING |  | - |
| NestWorks | MISSING |  | - |
| MillenniumOS | MISSING |  | - |
| GRBL | MISSING |  | - |
| GRBL (basic words only) | MISSING |  | - |
| grblHAL | MISSING |  | - |
| WinCNC | MISSING |  | - |
| WinPC-NC | MISSING |  | - |
| ShopBot | MISSING |  | - |
| RichAuto DSP | MISSING |  | - |
| NcStudio | MISSING |  | - |
| NCCAD | MISSING |  | - |
| Plasma and laser CAM | MISSING |  | - |
| Langmuir FireControl | MISSING |  | - |
| Plasma (LinuxCNC / Mach) | MISSING |  | - |
| MASSO plasma | MISSING |  | - |
| ShopSabre plasma (WinCNC) | MISSING |  | - |
| ArcDroid | MISSING |  | - |
| Toploong / FangLing | MISSING |  | - |
| GRBL laser | MISSING |  | - |

### Import and export (10)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| Open and import | PARTIAL |  | .pcm text model + STL; no STEP/BREP/OBJ/3MF/glTF/Blender |
| Meshes to solids | MISSING | K | - |
| Drawings into sketches | MISSING |  | - |
| Fusion files (Labs) | MISSING |  | - |
| Fusion add-in | MISSING |  | - |
| Export 3D | PARTIAL |  | STL (round-trip gated); no STEP/3MF/OBJ/FBX/GLB/Collada |
| Export 2D | MISSING |  | - |
| Send to Slicer | MISSING |  | - |
| Pictures and video | MISSING |  | - |
| Other files | PARTIAL |  | G-code out; no BOM/parameter/tool-library/settings files |

### Rendering and studio (9)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| Material and studio views | MISSING |  | - |
| Glass and clear plastics | MISSING |  | - |
| HDR lighting | MISSING |  | - |
| Render | MISSING |  | - |
| Denoise | MISSING |  | - |
| Screenshot | DONE |  | headless wgpu capture in the view tests (llvmpipe Vulkan), pixel-probed, sha256 in the commit body |
| Animation | MISSING |  | - |
| Build animation | MISSING |  | - |
| Video export | MISSING |  | - |

### Parameters (5)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| User parameters | DONE |  | expr.rs named params with f64 expressions (`param x = ...`) in .pcm |
| Formulas | PARTIAL |  | arithmetic + param references; no if()/comparisons/booleans, no units |
| Model parameters | MISSING |  | - |
| Organize | MISSING |  | - |
| See values | MISSING |  | - |

### Plugins (4)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| Built-in plugins | MISSING |  | - |
| Third-party plugins (Labs) | MISSING |  | - |
| What plugins can do (Labs) | MISSING |  | - |
| Developer mode (Labs) | MISSING |  | - |

### AI and MCP (5)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| Built-in MCP server | MISSING |  | - |
| What an AI can do | MISSING |  | - |
| Ask AI box | MISSING |  | - |
| Headless | MISSING |  | - |
| Rules | MISSING |  | - |

### Workspace (15)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| Layout | PARTIAL |  | physcad-view egui panels; no per-tab state or panel sizing |
| Your toolbars | MISSING |  | - |
| Command palette | MISSING |  | - |
| Shortcuts | MISSING |  | - |
| Navigation | MISSING |  | - |
| 3D mice | MISSING |  | - |
| Selecting | MISSING |  | - |
| Inspect | PARTIAL |  | mass / volume / center-of-mass readout + Solid.faces; no measure tool, section analysis |
| Views | MISSING |  | - |
| Units and values | PARTIAL |  | mm fixed; expressions in params, not in every field |
| Files | MISSING |  | - |
| Languages | MISSING |  | - |
| Help | MISSING |  | - |
| Updates | MISSING |  | - |
| Settings | MISSING |  | - |

### Platforms (5)

| target function | ours | K | our state / evidence |
|---|---|---|---|
| Windows | MISSING |  | - |
| macOS | MISSING |  | - |
| Linux | PARTIAL |  | builds and renders on this box; no AppImage/.deb packaging |
| Works offline | DONE |  | local-first by design; no account and no activation needed (FOSS) |
| Labs | MISSING |  | - |
