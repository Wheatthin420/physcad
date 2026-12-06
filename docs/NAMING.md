# NAMING.md — stable face/edge naming across feature recomputation (M6)

Mission context: docs/SURVEY.md §2 names topological naming as the core
risk; the mandate there is "face identity must be carried as explicit
creation-history data in the feature tree, never re-derived from
traversal order". This file records the algorithm we shipped, why it is
deterministic, and — as the milestone demands — its known failure modes.

## Decision: mesh-based continuity heuristic, no B-rep kernel

We do NOT run a B-rep kernel and we do NOT trust manifold to keep any
provenance across booleans (it promises none). Faces of the evaluated
solid are recovered by matching rebuilt mesh triangles against the
*declared* analytic surfaces of the feature timeline. A B-rep migration
(monstertruck, Apache-2.0) stays a documented decision point (MILESTONES
M5 note); this milestone deliberately proves the data model first,
because naming-by-creation-history works for any kernel that can put a
triangle on a face.

## The identity data model (timeline.rs)

- Every feature has a `FeatureId` (nonzero, monotonic, never reused).
  `GeoNode` operands (`move/union/cut/intersect`) reference features by
  `FeatureId`, never by vector position. `.pcm` statements can pin an
  id: `plate@1 = box(...)`; unpinned features take `next_id` at parse
  time. `Timeline::insert_at` / `rename` are the mid-tree edit
  primitives; both are identity-preserving by construction.
- A face key is `F{feature_id}:{structural tag}`. Tags come from the
  feature's construction semantics:
  - box: `face:±x/±y/±z` · cylinder: `wall:cyl`, `cap:±y` ·
    sphere/torus: `surface`
  - extrude: `cap:bottom`, `cap:top`, `wall:<sketch-entity-name>`
  - revolve: `cap:start`, `cap:end` (partial sweeps),
    `wall:<sketch-entity-name>`
  - CSG nodes mint no names: a cut's new wall faces lie on the TOOL's
    surfaces and inherit the tool feature's key (the bore wall belongs
    to the bore feature).
- When one logical face resolves to several mesh-connected components,
  keys get deterministic `#k` suffixes (components sorted by
  total-ordered centroid).

## The algorithm (naming.rs, run inside csg::evaluate_with)

1. Each leaf feature publishes a `FaceTable`: one `FaceRecord` per face
   = (FeatureId, tag, analytic `Surface` ∈ plane/cylinder/sphere/cone/
   torus). Surfaces are derived from the feature's typed parameters —
   for extrude/revolve walls, from the SOLVED sketch entity parameters
   (a wall named `wall:hole` lives on the exact circle cylinder,
   independent of how many segments sampled it).
2. `Move` translates the operand's surfaces. `union/cut/intersect`
   merge operand tables in order A-then-B; the merged table is the
   declaring set for the result.
3. After the kernel boolean, EVERY output triangle is classified: all
   three vertices must lie within `MATCH_EPS = 1e-7 mm` of the
   declaring surface; the first table record that matches wins (A-first
   order makes ties deterministic).
4. Triangles group by (record, mesh-connected component) via
   union-find on welded kernel vertices; each group emits a `NamedFace`
   (key, triangle count, f64 area, centroid). Unmatched triangles never
   vanish and never borrow a neighbor's name: they collect under the
   reserved key `F0:unmatched`, which CLI output warns about and the
   gates assert is empty on the model corpus.

Re-bind contract (tested in tests/m6_gates.rs): edit an earlier
parameter / rename a mid-tree feature / insert a mid-tree feature ->
rebuild -> the named-face key set is unchanged, and each face's
geometry moves exactly where the parameter says (e.g. `F1:face:+x`
centroid 30 -> 40 when `plate_w` goes 60 -> 80, while `F2:wall:cyl`
stays put down to its triangle count).

## Known failure modes (explicit; three are pinned by tests)

- **FM-1 consumed faces disappear.** If a later feature eats a face
  entirely (e.g. a cut removing the cylinder's end cap), that key is
  simply absent from the root table of faces. Any downstream reference
  to it must fail loudly — we never guess a successor. (Tested:
  `F2:cap:±y` absent from the bore-plate root, `F1:cap:*` present.)
- **FM-2 face splits change component indices.** A face whose surface
  survives but whose mesh region splits into k components changes
  `key` -> `key#0..#k-1`. The base identity (feature+tag) survives;
  component enumeration is total-ordered so it is at least
  deterministic. Consumers needing split-stable references need a
  component-content signature — deferred to the editor milestone.
- **FM-3 coincident declaring surfaces tie-break by record order.**
  Two features declaring the same plane/surface (flush union faces,
  adjacent collinear sketch edges, a construction line lying exactly
  on a wall, cap planes coinciding at a 180-degree revolve) resolve to
  the FIRST record in table order (operand A, then B; entity file
  order). Deterministic — but the "winner" may not be the name a human
  intended. Pinned executable:
  `half_turn_cap_coincidence_is_deterministic_and_visible`.
- **FM-4 unbindable slivers.** Near-tangential boolean intersections can
  create triangles whose three vertices land on NO declaring surface
  within 1e-7 mm. They collect as `F0:unmatched` (visible in CLI
  warning, fails the gates) — the heuristic reports its own misses
  rather than mislabeling. No corpus model currently triggers it.
- **FM-5 curved-surface false-positive radius.** A triangle can sit on
  two declaring surfaces at once only if it is sliver-small (a plane is
  tangent to a cylinder along a line, not an area). Table order decides;
  area-based scoring was considered and rejected as non-deterministic
  near-degenerate.
- **FM-6 unpinned ids are positional.** `NAME@K` pinning is what makes
  an inserted feature safe. If an author (or a bad editor write) lets
  ids auto-number and then inserts a feature EARLIER in the file, every
  later feature's id shifts and its face keys rename. The parser keeps
  appends safe (ids never shift backwards); the GUI timeline must always
  pin ids at feature creation. Tests pin ids for exactly this reason.
- **FM-7 sketch entity names are the wall identity.** `wall:<entity>`
  embeds the sketch ENTITY name: renaming a sketch entity renames its
  wall. Feature renames are free (ids), entity renames are not yet —
  entity ids are the direct follow-up (M7 input if CAM ops bind edges).
- **Out of scope (honest):** edge naming (faces only this milestone),
  vertex naming, assembly-level names (feature ids are per-file), and
  fillet/chamfer faces (no such features exist yet — when they do, they
  publish their own analytic surfaces: cone-sphere blend families).

## M10: patterned and mirrored features (determinism, and what stays honest)

Mirror (M10-B) and the two pattern lattices (M10-C) mint **no new name
sources**: they transform the operand's declaring records analytically
(`Surface::reflect` / `Surface::rotate` / `Surface::translate`) and
merge them. The mirror/pattern feature itself publishes no keys — every
mirrored wall and every lattice instance answers to the ORIGINAL
declaring feature (bore walls across a 2x2 grid are all `F2:wall:cyl`),
and the instance list is the existing FM-2 mechanism: one logical key,
mesh-connected components enumerated `#0..` by total-ordered centroid.
Same file + same binary => identical key set, bit-identical centroids
across rebuilds (gated by
`gate_patterned_face_records_are_bit_deterministic_across_rebuilds`).

Determinism points pinned by the M10 gates:

- Component indices follow total-ordered centroids, so lattice and
  mirror instances keep stable enumeration while they stay separable.
  Editing an offset so two instances cross SWAPS component indices —
  the base identity (feature + tag) survives, exactly the FM-2
  contract; split-stable instance references remain deferred with the
  editor milestone.
- Coincident duplicate records (a 180-deg copy of a centrosymmetric
  bar in a 4 x 90-deg circular pattern) tie-break by table order, FM-3
  as always; the lattice volume is the overlap-correct UNION, never
  the sum (`gate_circpattern_overlap_unions_exactly_not_sums`).
- Rotated/reflected records compare by DISTANCE, not struct equality:
  a 90-deg quaternion leaves a ~2e-16 residue in the "zero" component,
  and `canon_plane`'s sign rule is lexicographic, so the residue can
  survive canonicalization. `MATCH_EPS` (1e-7 mm) dwarfs it; what the
  gates pin as exact is the volume/centroid math, not field equality.
- Patterned ellipse/spline walls stay FM-1: a copy of an unbindable
  wall is still unbindable — those triangles collect under
  `F0:unmatched` (one component per instance, gated in
  `gate_patterned_ellipse_walls_stay_unmatched_not_faked`). We never
  mint fake analytic records for surface families we do not have.
- Construction planes/axes (`CPlane`/`CAxis`) are timeline features
  with ids and consumer guards, but declare no faces: naming is
  untouched by them except through mirror/pattern records.

## What is NOT heuristic

- Identity storage: ids and tags are typed data in the timeline.
- Determinism: table order (A-then-B, file order), first-match wins,
  total-ordered component indices. Same text + same binary => the face
  map is bit-identical across rebuilds (gated).
- The geometric test itself: closed-form surface distance in f64,
  tolerance 5 orders of magnitude above kernel noise and 8 below any
  feature dimension.

## M11: components, assemblies, and the face-contact zero law

Assemblies mint **two new key families**, both identity-by-`FeatureId`
exactly like face keys:

- **Component keys `A{feature id}`** — one per `component`/`rotcomponent`
  node. Placement (translate, or rotate-about-`caxis`-then-translate) is
  geometry; the key is the pinned id, so it survives file re-order,
  renames, and re-tessellation. The gauntlet
  (`gate_component_keys_stable_under_reorder_and_retes`) re-orders the
  component statements and the assembly's parts list and asserts:
  identical component-key sets, bit-identical body volumes
  (`f64::to_bits`), identical root face-key lists, byte-identical BOM
  text.
- **Body keys `B{feature id}`** — the BOM row key. Several components
  placing one body definition (linked copies) count as `qty = N`; the
  unit volume is that one body's exact kernel volume (placement is
  rigid), the line total the exact f64 product.

Face naming is untouched by assemblies: a component **transforms** the
body's declaring records (`translate`, `rotate` then `translate`) and
merges part tables in declaration order — the M10 precedent, so every
component wall answers to the ORIGINAL declaring feature (`F1:face:-x`,
not a placement-specific name). FM-3 (coincident declaring surfaces
tie-break by table order) now reads as *part order* inside an
`Assembly`: two components declaring the same plane at the same spot
resolve to the earlier-listed part's key. Deterministic, and the
gauntlet file deliberately contains no coincident cross-body
declarations so key stability is provable; when parts DO declare
coincident surfaces (e.g. flush face contact), the contact seam faces
are consumed by the union anyway (FM-1, pinned since M10).

**The face-contact zero law (pinned 2026-12-06):** the kernel AND
(`Manifold::intersection`) of two solids touching at a face returns an
empty manifold whose volume is EXACTLY +0.0 (bits `0x0000000000000000`)
— not epsilon-small — and the touching union's volume is the exact sum.
Gates: `gate_interference_face_contact_is_exactly_zero` (bits-level
assert) and `gate_interference_designed_overlap_exact` (designed
overlap `2400.0` exact, boxes are kernel-exact). A 90-deg rotated
component keeps only 1e-9-level agreement (the ~2e-16 quaternion
residue documented in the M10 section), so rotated pairs are gated with
tolerance and unrotated pairs at the bits.

Joints (`fixed`, `coincident_axis`) are reference-only features like
construction geometry: ids, `@K` pins, renames, suppression guards —
but they mint no faces, are never roots, and are never evaluated.
M11b runs the place-from-joint solver on them (`joint.rs`, CLI
`physcad solve`): `fixed(A,B)` copies A's placement node parameters
BIT-EXACTLY onto B (zero-solver path, chains in feature-id order), and
`coincident_axis(AX,AY,COMP)` LM-solves COMP's 6-DOF pose on the shared
sketch-solver core. Solve rewrites the PLACEMENT node in place
(`component`/`rotcomponent` become `placed`): the node's id, name and
body reference survive, so component keys `A{id}` and every face key
are untouched by a solve — face naming answers to the declaring
feature exactly as before (FM-2 unchanged). A solver that does not
converge is reported UNSOLVED and its placement is NOT written back
(no half-solve); an unsolvable shape (2-operand `coincident_axis`
without a mover) is CARRIED as data with the reason named. The joint
readout `[data seam, no solver yet]` became `[solver: physcad solve]`.

M11c extends the solver to five kinds (`coincident_plane`,
`distance`, `distance_axial` join `fixed`/`coincident_axis`) and the
same naming law holds for all of them: joints mint no faces, never
become roots, and a solve rewrites only the mover's PLACEMENT node in
place — `A{id}` component keys, `B{id}` body keys and every face key
survive. The new kinds' plane/anchor operands are ordinary `cplane`/
`caxis` citizens, so their ids, renames and suppression guards keep
answering to the declaring feature like everything else in NAMING.md;
a solved `coincident_plane` pair whose faces coincide consumes its
contact seam in the union (FM-1) exactly like written flush faces,
and the face-contact zero law re-gates through the solver (M11c demo:
all six solved-pair ANDs exactly +0.0 at the bits). 2-operand
`coincident_plane` without a mover is CARRIED with the reason named,
same as the axis form.

## M12d: interference face-pair attribution (keys, not indices)

`physcad interference` / the assembly window's CLASHES rows now NAME
the offending face pair per component pair, always with NAMING face
keys (`F{declaring feature}:{tag}`) resolved from the components' OWN
declaring tables — `Evaluated::tables` hands back the same transformed
records evaluation built (component/rotcomponent/placed arms), never a
second table and never a mesh index that could drift. Two laws:

- **Overlap pairing (nonzero AND):** for every weld-connected
  component of the AND boundary (same vertex-bit weld law as the `#k`
  splitting), the reported pairs are declaring PLANE faces — one from
  each side — that BRACKET that component: both facets nonempty on the
  region boundary, the planes parallel (normal agreement tolerance
  1e-9, dwarfing the ~2e-16 quaternion residue of rotated records,
  refusing any real tilt), and every triangle of the component between
  the two supporting planes. `gap_mm` is the exact f64 slab thickness.
  A containment overlap (every region facet from one side) names
  nothing — honest, no fake pair.
- **Touch pairing (exact-0.0 AND):** declaring plane faces, one per
  side, COPLANAR within `MATCH_EPS` (the standing NAMING
  classification tolerance) whose in-plane facet regions genuinely
  overlap: triangle-triangle clip (Sutherland-Hodgman, pure f64) area
  > 1e-6 mm². Coplanar declaring planes with disjoint regions (the
  m11 demo's lug twins share x/z planes) name NOTHING; shared-edge
  contact clips to a degenerate polygon and names nothing. The AND
  volume stays exactly +0.0 bits — the pinned zero law is re-gated
  THROUGH the attribution, and solved `coincident_plane` mates land
  here: the solve writes the mover so the operand faces' declaring
  planes coincide bit-exactly (M11c's exact closed forms), and the
  report names that contact pair at gap 0.0.

Determinism: attribution is pure f64 arithmetic over kernel meshes +
record tables — pair lists sort by (a_key, b_key, gap bits), so same
text + same binary gives byte-identical interference stdout across
processes (gated x2 in m12d_determinism.rs). Curved-face pairing
(cylinder walls/caps) is out of this rung: non-plane records declare
no pair and the region they bound stays unnamed rather than guessed.
