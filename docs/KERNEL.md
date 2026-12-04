# KERNEL — B-rep kernel question (PAUSED 2026-12-03, mid-spike)

**This is NOT a decision record.** The ladder (docs/FEATURE-PARITY.md, 33 rows flagged K) is
gated on a curved-surface/B-rep kernel. A spike car ran ~50 min on this branch and was
interrupted by the operator to refocus on another project. What follows is the salvage:
what exists, what was measured by hand afterwards, and where to pick up. **No operation-level
measurement was produced yet — do not quote any fillet/chamfer/loft number from this branch.**

## What is on this branch

- `crates/kernel-spike/` — isolated spike crate. Nothing in M1–M7 is touched; `main` stays at
  `a6a83c7` (the 222-row parity ledger).
- `crates/kernel-spike/Cargo.toml` — truck pinned **by git rev**, not by release:
  `git = https://github.com/ricosjp/truck, rev = 94a20886be28286c4567a59d6c482d8bdfee8837`,
  crates: `truck-geometry, -modeling, -shapeops, -derivers, -meshalgo, -polymesh, -stepio, -topology`.
- `crates/kernel-spike/occt_probe/` — the OCCT fallback probe, **written but never compiled**:
  `probe.rs` (301 lines) + `shim.cpp` (203 lines). Note for the operator: an OCCT path needs a
  thin **C++ shim** to reach the C++ API. The codebase stays Rust, but "Rust" here would mean
  "Rust + a small C++ linkage shim" — worth an explicit ruling before that rung is scheduled.
- `.spike/truck-src/` and `.spike/occt-sysroot/` (111 MB; OCCT 7.6.3 debs for foundation,
  modeling-data, modeling-algorithms, data-exchange, ocaf, data-exchange-dev, freetype,
  freeimage) are **gitignored** (`/.spike/`), so they are not on this branch — a resume
  re-downloads them (`apt-get download`, no root).

## Facts measured on 2026-12-03 (by hand, on this branch — reproducible)

1. **Upstream caps the fillet scope.** `truck-shapeops/src/lib.rs:13-14` (rev 94a20886):
   > Fillets can be applied to a single edge whose end vertices are each adjacent to exactly
   > three faces. Continuous edges are currently unsupported.

   That is the kernel's own admission, not our opinion. Single-edge fillets on a box are
   in scope; an edge *chain* (fillet the whole top rim of a prism) is outside it. The K-rows
   in the ledger mostly ask for chains and blends, so this line is the single most
   decision-relevant fact on the branch.
2. **Upstream freshness, from the crates.io API** (needs a real `User-Agent`; the default
   `curl` UA gets HTTP 403 — our existing SURVEY recipe silently returns nothing otherwise):
   `truck-shapeops 0.4.0` and `truck-modeling 0.6.0`, both last updated **2024-09-20**;
   `occt-sys 7.8.1`, last updated **2026-08-22**, ~206k downloads. The Rust-native kernel is
   27 months stale and we are ahead of its releases by pinning a git rev; the OCCT binding is
   current.
3. **The OCCT fallback is obtainable without root on this host.** `apt-cache search libocct`
   resolves `libocct-{foundation,modeling-data,modeling-algorithms,data-exchange,ocaf,draw}-dev`
   at `7.6t64` for this Ubuntu release, so the deb-extraction sysroot pattern
   (`~/pitbull-rs/scripts/lab/local_build_deps.sh`) applies. Unproven here — the probe was
   scaffolded, not built.
4. **Truck's STEP path exists in tree** as `truck-stepio` (in/ and out/ modules). Round-trip
   fidelity was *not* tested.

## Test state (the honest part)

`cargo test -p kernel-spike --test spike_truck` → **0 passed, 4 failed**:
`t02_boolean_box_minus_box_cross_kernel`, `t03_boolean_box_union_box_cross_kernel`,
`t04_loft_two_profiles_watertight_and_volume`, `t05_step_roundtrip_volume`.

All four died in **our harness, not the kernel**, in `manifold_of()` at
`crates/kernel-spike/tests/spike_truck.rs:56`:

    oracle input mesh rejected: ManifoldStatus(NotManifold)

`manifold3d::Manifold::from_mesh_f64` (called at spike_truck.rs:40 and :51 on truck's
tessellated output) refused the mesh **before any comparison ran** — a triangle soup from a
tessellator is most likely neither welded nor consistently oriented, which the oracle reads as
non-manifold edges — unverified, but it is the first thing to test.
The cross-kernel boolean/loft/STEP numbers therefore do not exist yet.

## Where to pick up

1. Fix the oracle's mesh ingestion (`manifold_of()`, spike_truck.rs:48-58): weld and orient
   truck's tessellated output before handing it to `from_mesh_f64`, and assert `is_manifest()`
   on every input mesh *before* using it as a reference. (The same fix likely rescues all four
   tests — they share that helper.)
2. Then the two questions that decide the ladder, in this order: (a) boolean agreement between
   truck and manifold3d on identical inputs, (b) whether a fillet **edge-chain** works at all —
   per fact 1 the expected answer is no, and that answer alone probably decides the kernel.
3. Only if (b) fails: build `.spike/occt-sysroot` and try `occt-sys`. Record the honest cost —
   build time, artifact size, what breaks for a user building from source — since "the
   codebase stays Rust" is satisfied by FFI but the build burden is not free.
4. Gate discipline unchanged: state the bound before measuring, keep M1–M7 tests green, and
   this stays a spike until a rung lands with its own gate.
