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
