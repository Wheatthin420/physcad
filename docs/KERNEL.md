# KERNEL — M8 B-rep kernel spike: DECISION RECORD (branch m8-kernel-truck)

Spike resumed and completed 2026-12-03 night (second car on this branch, after
the 2026-12-03-afternoon pause whose salvage this file carried). Every number
below is printed by `cargo test -p kernel-spike` — **10/10 green**, bounds
stated in the rung comments before measuring. Oracle = manifold-csg 0.4.2
(Apache-2.0) plus our `Mesh64::closed_manifold_check`. Candidate = truck pinned
**by git rev** `94a20886be28286c4567a59d6c482d8bdfee8837` (crates.io releases
last touched 2024-09-20; we are ahead of them).

## Measured matrix

| rung | face | result |
|---|---|---|
| t02 | punch cut (cyl x plane), 80 mm plate, bool tol 0.05 | boolean Some; **triangulation of the result panics inside truck** (`truck-geometry/src/decorators/intersection_curve.rs:220` unwrap on a rayon worker) |
| t03 | boss union (cyl x plane), 80 mm plate, bool tol 0.01 | boolean Some; result mesh **open/cracked** at fine mesh tol |
| t06 | rotated polygon-prism cut (our pocket family), 80 mm plate | boolean None at tol <= 0.01; Some at >= 0.1; result **cracked at every tol**: 32 open edges, max span 22.5 mm (d03) |
| t07 | punch cut at 5 %-relative tol (4.0 on 80 mm) | **crash** during triangulation |
| t08 | same cut at 1:100 scale (bool 5e-4, mesh 1e-4) | **crash** inside the boolean — scale-normalisation does NOT rescue it |
| d02a | truck's canonical example face (unit cube + r=0.25 punch, bool 0.05, mesh 0.01) | CLEAN: V=0.80862 vs analytic 0.80365 (dev 0.62 %, polygonisation) |
| t04 | ruled loft (try_wire_homotopy, square -> square) | **watertight, dev 0.0000 %** vs prismatoid exact |
| t05 | STEP round-trip (truck_stepio out -> in, box) | **watertight, dev 0.0000 %** |

## Ingest laws found (durable; cost the entire first run)
1. Truck tessellates per-face vertex copies (24 positions on a box) and
   `from_mesh_f64` does NOT weld — the oracle must bit-weld or it reports
   `NotManifold`. (diag_mesh d01: raw Err -> welded Ok, exact 57600.0.) This
   was the sole cause of the "0 passed / 4 failed" state in the afternoon
   salvage note: our harness, not the kernel.
2. Truck wires need SHARED `Vertex` instances — fresh `vertex(p)` calls at
   equal points are topologically OPEN and `try_attach_plane` fails.
3. Closed-solid orientation: bottom cap `.inverse()`, top cap plain.
4. Boolean tol = intersection-curve accuracy AND feature-detection scale;
   upstream scope (lib.rs): transversal only, tangent unsupported; fillet:
   **single edge only, "Continuous edges are currently unsupported."**
5. Boolean-result mesh tol must be fine relative to bool tol; at mm scale this
   still yields open seams (t03) or in-kernel crashes (t02/t07) — see matrix.

## DECISION
**truck is REJECTED as the physcad CSG kernel.** Its boolean pipeline crashes
or produces open tessellations on mm-scale part geometry (pocket cuts, boss
unions, polygon prisms) at every tolerance tried, at both scales; only its own
unit-scale example face is clean. Per the afternoon plan, the fillet-chain
answer was already upstream's own admission (fact: single-edge only) — (b)
fails on documentation, (a) now fails on measurement. The ladder's K-rows
(curved surfaces, fillet chains, blends) are NOT servable from truck.

**Manifold (manifold-csg 0.4.2 / M3 kernel) is CONFIRMED, not merely
un-replaced**: the oracle side never once failed on a welded mesh, at exact
volumes.

**Truck stays interesting for two non-boolean jobs**: exact lofts (t04) and
STEP import (t05) — a future STEP rung can tessellate truck-imported shells
directly and feed welded meshes into manifold, no truck booleans anywhere.

## OPERATOR RULING — 2026-12-03 (M9 route: OCCT-FFI, C++ shim accepted)
Verbatim: *"Let's go with the route thats been kept more upto date."* Meaning: the B-rep path
follows the actively maintained dependency stack, not the pure-Rust one that stopped shipping.

- **Kernel route = OCCT via `occt-sys`** (crates.io: 7.8.1, updated 2026-08-22, ~206k downloads)
  vs truck's crates.io stack last touched 2024-09-20. The maintenance state is the deciding
  factor, per the ruling.
- **The thin C++ linkage shim is accepted.** The earlier bar was *"use whatever you need but
  needs to be in rust"* — that rules the product codebase (Rust, no sidecar service in another
  language), not the binding layer. `shim.cpp` is sanctioned as exactly that: a shim to reach a
  C++ API, with all model logic in Rust.
- **manifold3d stays the CSG kernel and the verification oracle** — the spike confirmed it
  (never failed a welded mesh), and OCCT is being adopted for the surfaces/fillets that manifold
  cannot express, not to replace the CSG core.
- **truck is not thrown away:** it keeps the STEP-import and loft rungs, measured at dev 0.0000%,
  with **no truck booleans anywhere**.
- Build must stay root-free on this host: `apt-get download libocct-*` + extraction sysroot
  (`~/pitbull-rs/scripts/lab/local_build_deps.sh`). Record build time, artifact size, and what a
  from-source user needs — that cost is now accepted, not avoided.

## Next rung (was open pending the ruling above; see it first)
OCCT fallback: `crates/kernel-spike/occt_probe/` (probe.rs 301 lines +
shim.cpp 203 lines, written 2026-12-03, NEVER compiled). Obtainable without
root here: `libocct-*` 7.6t64 debs resolve via `apt-get download`, extraction
sysroot pattern = `~/pitbull-rs/scripts/lab/local_build_deps.sh` (proven for
other stacks; unproven for OCCT). Honest cost to record when built: build time,
artifact size, and that "the codebase stays Rust" becomes "Rust + a thin C++
linkage shim". The K-rows' fillet chains need either this or a decision to
approximate blends in the mesh domain.

Gate discipline kept: bounds before measuring, M1–M7 untouched (spike is an
isolated crate), main stays at `a6a83c7`.

---

# M9 — OCCT route measured (branch m8-kernel-truck, 2026-12-04)

Rung order per operator ruling; every number below is printed by
`cargo test -p kernel-spike` — **18/18 green** (10 M8 truck rungs UNCHANGED
+ 8 new m9 rungs). Binding choice: hand-written extern-C shim
(`occt_probe/shim.cpp`, 7.6.3 headers) against prebuilt distro `.so`s —
NOT crates.io `occt-sys` (7.8.1), which would build OCCT from source
(hours); the debs give a 1.35 s extract+link and the same 7.6.3 API the
shim already targets. Repro: `scripts/m9-occt-sysroot.sh` (root-free:
apt-get download + dpkg -x + synthesized `occt.pc` — Ubuntu ships no .pc,
only CMake configs) then plain cargo test (build.rs wires the sysroot).

## Measured matrix (bounds were in the rung comments before measuring)

| rung | operation (all mm-scale) | OCCT B-rep result | dev vs stated bound | tessellation | verdict |
|---|---|---|---|---|---|
| m90 | diag: box 80x60x12 tessellate | — | welded V=57600.000000 dev 0.000000% | raw 36-pos REJECTED -> welded (8,18,12) Ok | weld law holds for OCCT |
| m9a | **fillet 4 vertical edges, ONE op**, 80x80x50 prism r=6 | V=318454.8668 | **0.000000 %** vs exact (a^2-(4-pi)r^2)H (bound 1e-6) | mesh 0.009002 % (bound 0.5 %), watertight (80,234,156) | **PASS** |
| m9b | **fillet CLOSED top-rim chain** (mixed direction) r=6 | V=317610.6188 | **0.000000 %** vs miter-bicylinder closed form (bound 1e-6; sphere-patch form 317487.0082 ruled out) | mesh 0.011427 %, watertight (48,138,92) | **PASS — truck's admitted gap closed by ONE op** |
| m9c | **fillet cyl x box pocket rims**: cut + 14-edge mixed convex/concave ONE op r=3 | V=86301.4886, no exception | **0.000000 %** vs Pappus closed form (bound 1e-6) | mesh 0.024338 %, watertight (1677,5025,3350), 8 degenerate tris dropped | **PASS** |
| m9d | chamfer closed top-rim chain d=5 | V=316166.6667 | **0.079010 % vs my predicted plane-miter bound — BOUND MISSED, recorded**; exact 0.000000 % vs OCCT's corner law (edge prisms L-d + corner tetra d^3/6) | mesh 0.000000 %, watertight (12,30,20) | PASS (corner form documented) |
| m9e | shell top-open, wall 2 | V=7152.0000 | **0.000000 %** vs 24000-36*26*18 | mesh 0.000000 %, watertight (16,42,28) | **PASS** |
| m9f | boolean cut cyl r12 x plate, identical operands both kernels | B1 OCCT B-rep 0.000000 % | B2 OCCT-mesh 0.028492 %; B3 manifold-csg on SAME 0.05-mesh operands 0.028492 % (V bit-equal 52186.1925); B4 manifold 200-gon analytic vs OCCT B-rep 0.001712 % (200-gon side dominates) | watertight | OCCT boolean EXACT at B-rep level; all measurable dev is polygonisation of the shared discretization |
| m9g | STEP round-trip of the m9a filleted prism, XCAF names | geometry dev **0.00000 %**; product name `m9-fillet-prism-80` SURVIVES (+8 named labels) | truck measured geometry 0.0000 %, names UNTESTED — OCCT beats it on the new axis | — | **PASS** |

## Build cost (root-free, measured /usr/bin/time -v, debs already on disk)

| item | value |
|---|---|
| extract 19 debs + g++ shim TU + rustc probe link, clean sysroot | **wall 1.35 s** (user 1.19 s) — this host; deb DOWNLOAD (19 pkgs, 25 MB) is the slow part, done once |
| sysroot `usr/` tree | **~120 MB** (203 MB incl. deb cache) |
| standalone probe binary | 5.17 MB (-O -g); shim .o 296 KB |
| runtime .so deps | 19 DT_NEEDED on the probe; **39 sysroot .so's load via legacy DT_RPATH** (`--disable-new-dtags`) — default RUNPATH is NOT transitive through the TK dependency chain and the probe DIES at load. No OCCT on system paths: packaging must ship the sysroot .so tree (~120 MB) or require distro OCCT 7.6 |
| hidden dep chain | TKXCAF -> TKV3d -> TKService -> libfreeimage -> +3 more debs (libjxr0t64, libimath-3-1-29t64, libopenexr-3-1-30); rest resolves from system |

## OCCT link + ingest laws found (durable)

1. Bit-weld law (M8) re-verified for OCCT tessellation: per-face copies, raw REJECTED, welded Ok exact.
2. OCCT `Poly_Triangulation` carries DEGENERATE zero-area triangles on curved/filleted faces (0 on a box, 8 of 3358 on the filleted pocket). Weld first, THEN drop collapsed index triples before `closed_manifold_check` — count them; a real crack still flips the gate red.
3. Mesh extraction must resolve the triangle stream through `tris[]` — per-face NODE BLOCKS are emitted; flat `3t+k` position reads are wrong (bug in old `probe.rs::analyse`, caught by m90).
4. `BRepMesh_IncrementalMesh`: 3rd arg = isDeflectionAngular; TRUE with 0.0 parametric deflection throws `initParameters: invalid parameter value` (mesh rc=-9 on every rung). Linear deflection -> Standard_False.
5. `MakeChamfer` has NO (d1,d2,edge) overload — two-distance needs a reference FACE: `Add(d1,d2,edge,face)`.
6. `MakeThickSolidBySimple(shape, offset)` takes no removal list — open-face shelling is `MakeThickSolidByJoin`.
7. `ThruSections` builds LATERAL faces only; an open shell makes GProp volumes meaningless (2/3 of a prism!). Cap + sew + MakeSolid; the lateral shell is `Shape()`, there is no `Shell()` in 7.6.3.
8. `STEPCAFControl_Reader` has no `OneShape()/ReturnDocument()`; `Transfer(doc)` into your OWN `Handle(TDocStd_Document)`, walk labels, `FindAttribute(TDataStd_Name::GetID(), ..)`. AP203 default writer carries PRODUCT names.
9. Fillet chain corner forms (closed rim, adjacent edge un-filleted): FILLET = sharp bicylinder MITER (proven 0.000000 % vs closed form); CHAMFER = edge prisms L-d + corner tetra d^3/6 (not single-plane miter; my pre-measured bound missed by 0.079 %).
10. cargo law (cost ~1 h, not OCCT-specific): build-script `-l` directives reach a package's TEST binaries only through the package rlib's `#[link]` attrs — an integration test that never references the package lib has the extern stripped and gets `undefined occt_*` at link. One `use kernel_spike as _;` pins it.

## DECISION-2 — does the OCCT route carry the fillet chains?

**YES (measured).** Every chain rung truck said it cannot do ("Continuous
edges are currently unsupported") produced in ONE op: valid B-rep, exact
volume to my analytic bounds at 0.000000 %, and watertight tessellation
under our own `Mesh64::closed_manifold_check` — no "computes but
tessellates open" case occurred on any OCCT rung (contrast: every truck
mm-scale boolean cracked). OCCT booleans are ALSO exact at B-rep level
(m9f B1), but manifold-csg on the SAME discretization matches OCCT's
tessellated result bit-for-bit, so **OCCT COMPLEMENTS the stack
(curved-surface features: fillet/chamfer/shell/STEP-names), it does not
need to REPLACE the CSG core**. Truck keeps STEP-import + loft rungs.

## K-row tally (33 rows flagged K in FEATURE-PARITY.md)

Measured-servable today (printed number on this branch): **5** — Fillet
(m9a/b/c), Chamfer (m9d; + M8 probe O3 two-distance), Shell (m9e),
Loft (M8 truck t04 0.0000 %, plus sibling's measured ThruSections cap
law), Hole (m9c proves the boolean+rivet-rim composition end to end).
One more is ONE rung away: Thicken (same measured `MakeThickSolidByJoin`
API, no removal list) — call it 5 measured + 1 same-API.
**Still speculative: 27** — Sweep, Coil, 3D Spline, Wrapped sketch,
Expand, Draft, Delete Face, Move Face, Thread x2, Split Body, Decal,
Intersect curve, Surfaces from curves, Patch, Extend and offset,
Surfaces to solids, 7 sheet-metal rows, Drafting, 2D Chamfer (sketch
domain, not B-rep at all). OCCT plausibly has APIs for most, but no
measured rung here closes them and the K-rows do NOT flip on promise.

## M1-M7 gate observation (main a6a83c7, untouched by this branch)

`git diff a6a83c7 HEAD -- crates/physcad` = EMPTY (byte-identical, per
spike rules). Suites re-run from ~/physcad 2026-12-04: lib 85, bin 0,
m3 8, m5 11, m6 12, sketch 10, doc 0 — all green — BUT **m7_gates
1 passed / 2 FAILED, deterministic (6/6 runs)**: `CamError("face
F1:face:+z is declared but has no triangles on the evaluated solid")`
in `gate_pocket_c_with_island_full_pipeline` +
`gate_toolpath_binding_survives_param_edit_and_rename`. The M7 record
claims 3 m7 gates green on 2026-11-24 — environment/toolchain drift on
this host since (rustc 1.100; `cmake` is now ABSENT, so a FRESH
manifold-csg-sys build fails and no fresh clone of main can build its
test suites here). Pre-existing, not caused by M9; flagging for the
operator: re-baseline the M7 gates and reinstall cmake-equivalents.

## Dual-writer notice

A sibling Hermes subagent (agent id `local-d9a365e3…`, surfaced by the
patch tool) ran overlapping M9 work, editing `occt_probe/{probe.rs,shim.cpp}`
in THIS tree mid-session (loft-cap law, O1b/O3b probe rungs,
`occt_last_error` plumbing — all merged and green; their `run.sh` kept;
their `op.Shell()` + angular-deflection compile/runtime bugs fixed here).
No sibling branch/worktree exists in this repo (`git branch -a`,
`git worktree list` verified); coordination was by patch-anchors, no
reverts. The "you are the only live writer" premise was false — flag to
the operator.
