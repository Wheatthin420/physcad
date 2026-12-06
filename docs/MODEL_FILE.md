# .pcm model file format (M3)

Plain text, one statement per line, `#` starts a comment. Units: mm.
Volumes mm^3; `density` in g/cm^3 (mass readout = density x volume/1000).

    # ---- parameters (f64 expressions, may reference earlier params) ----
    param plate_w = 60
    param plate_h = plate_w / 5        # 12
    param bore_r  = plate_h / 2 - 1    # 5

    density = 7.85                     # optional; default 1.0

    # ---- geometry nodes (root = LAST node defined) ----
    plate  = box(plate_w, plate_h, 40)
    bore   = cylinder(bore_r, plate_h + 4, 96)   # around +Y, centered
    knob   = sphere(6, 48, 96)                   # UV sphere r, rings, segs
    ring   = torus(12, 2, 128, 64)               # +Y axis: ring r, tube r, segs
    knob_h = move(knob, plate_w/4, plate_h/2, 0)
    stem   = union(plate, knob_h)
    part   = cut(stem, bore)                     # part is the root

Grammar: `box(w,h,d)`, `cylinder(r,h,segs)`, `sphere(r,rings,segs)`,
`torus(ring_r,tube_r,major_segs,minor_segs)`,
`move(node,x,y,z)`, `union(a,b)`, `cut(a,b)` (= a minus b), `intersect(a,b)`.
Node operands are bare names and must be defined above (declaration order =
dependency order; the file parses to a DAG of typed nodes, never re-parsed
at draw time). Segment counts must be whole numbers (cylinder segs >= 3,
sphere rings >= 2 segs >= 3, torus major/minor segs >= 3, cap 4_000_000).

Expressions: + - * / % ^ (right-assoc), unary +/-, parentheses, identifiers
(= params, plus built-ins pi tau e), functions:
abs sqrt cbrt ln log10 exp floor ceil sin cos tan asin acos atan (1 arg),
min max pow atan2 hypot mod (2 args). Domain errors (sqrt(-1), 1/0,
unknown name) report file:line:col.

Build + readout:

    cargo build -j 3 -p physcad --bin physcad
    ./target/debug/physcad build examples/bore-plate.pcm --stl part.stl

## M8: suppression marker + canonical re-emission

A geometry statement may start with `!` to define the feature **suppressed**:

    plate    = box(60, 12, 40)
    !hidden  = box(2, 2, 2)     # present in history, skipped by evaluation
    part     = union(plate, hidden)

Suppressed features keep their id, name, face keys and references — they are
skipped by evaluation and by root selection, and a LIVE feature may not
consume one (parse stays legal, evaluation names the problem; suppression
through the engine API is refused while a consumer is live). Reorder and
Push/Pull live in the engine + `physcad edit MODEL.pcm
[--suppress NAME] [--unsuppress NAME] [--move NAME POS]
[--pushpull FACE_KEY DELTA] [--out OUT.pcm]`; `--out` writes the canonical
form: every id pinned (`name@K`), values inlined, `!` markers preserved.
Sketch-bearing files are REFUSED by canonical re-emission (M8 limit) rather
than silently losing their sketches.

M9 sketch edit ops live in the engine (`sketch::ops`) + CLI:
`physcad sketch MODEL.pcm SKETCH [--trim NAME:T0:T1]
[--extend NAME:TARGET:start|end] [--offset L1+L2+..:DIST]
[--fillet LA:LB:R] [--out EDITED.pcm]`. The sketch must fully solve first;
ops then apply in flag order as graph edits (carriers preserved, generated
helpers named `base$tag` — `$` is not a legal .pcm identifier char, so they
can never collide with user names). Constraints naming an edited entity are
kept and reported as *touched* for review, never silently trusted. `--out`
re-emits ONE sketch standalone: values inlined, points declared before the
curves that use them, internal `$`-helpers renamed `$`->`_` so the emitted
file re-parses (geometry round-trips; helper names may differ). Verified in
tests/m9_gates.rs (gate_ops_*).

Determinism contract: same file + same binary => bit-identical volume,
mesh and STL bytes (single-threaded manifold, fixed STL header, no
timestamps). Verified in tests/m3_gates.rs and cross-process in
MILESTONES.md.

### M10-A: model-level construction planes and axes

Construction geometry is named, referenceable model data — a feature in
the timeline (it takes a `FeatureId`, can be pinned `NAME@K`, renamed,
suppressed) but not a solid: it is never the root and never a boolean or
move operand; mirror and pattern ops (M10-B/C) reference it by name:

    sym   = cplane(0, 0, 0, 1, 0, 0)   # plane through point, with normal
    vp    = cplane(sk, cl)             # VERTICAL plane through a sketch
                                       # line/cline: the 3D meaning of that
                                       # centerline (normal = in-plane
                                       # perpendicular, sketch lifts to z=0)
    spin  = caxis(0, 0, 0, 0, 10, 0)   # axis through two model points
    ax    = caxis(sk, cl)              # sketch line/cline lifted to 3D

The sketch-cline forms resolve against the SOLVED sketch (same determinism
contract as revolve axes). A cplane/caxis defined after the last solid
does not change the root. Validation: cplane normals must be non-zero,
caxis points distinct; a `cplane(sk, ent)`/`caxis(sk, ent)` operand must be
a line or cline entity. Canonical re-emission round-trips all four forms
(sketch-bearing files stay refused, M8 limit). Verified in tests/m10_gates.rs
(gate A) and model.rs `construction_grammar_parses_validates_and_reemits`.

### M10-B/C: mirror and pattern lattices

    sym  = cplane(0, 0, 0, 1, 0, 0)
    lugL = mirror(lugR, sym)          # reflect a whole feature subtree
                                      # across a named cplane
    grid = rectpattern(bore, 2, 2,    # NX x NY translated copies;
                       9, 0, 0,       # instance (i,j) offset = i*u + j*v
                       0, 0, 12)      # instance (0,0) IS the original
    spin = caxis(-15, -10, 0, -15, 10, 0)
    ring = circpattern(slot, spin, 6, 60)  # 6 copies, 60 deg apart,
                                      # about a named caxis

`mirror`/`rectpattern`/`circpattern` take any SOLID node as their first
argument — construction geometry is refused at parse time ("cannot mirror
construction geometry"), as are non-cplane/non-caxis plane/axis operands
("must name a cplane node" / "must name a caxis node"). Counts must be
whole numbers >= 1; the instance budget is 4096; offsets must be finite.

Semantics: patterns duplicate the feature at the DAG level — each
instance reuses the operand's cached manifold (exact transform) and its
analytic face records, then unions. Overlapping instances union exactly
(a 4x90 deg crossing-bar lattice is one cross, never four bars of
volume); mirrored solids go through a det(-1) mesh reflection + winding
swap that must pass a closed-manifold orientation check before the
kernel eats it. Faces keep the declaring feature's name (a 4-bore
lattice names `wall:cyl#0..#3` under the bore's key — see NAMING.md).
`physcad build examples/m10-pattern.pcm` exercises all of it; the
headless render gate is tests/m10_capture.rs.

## M4 sketch statements

Same line-based grammar; sketch entities/constraints are statements of
their own (they do not enter the CSG graph; the solid root stays the
last *geometry node*):

    sk = newsketch()                 # opens a sketch; names live in the file namespace
    p  = point(sk, X, Y)             # 2 DOF each
    l  = line(sk, P1, P2)            # endpoints are point entities (shared structure, not params)
    c  = circle(sk, CENTER, R)       # center point entity + 1 own param (radius)
    a  = arc(sk, CENTER, START, END) # three point entities; CCW sweep start->end
    co = coincident(P1, P2)          # 2 eqs
    d  = distance(P1, P2, EXPR)      # mm
    an = angle(L1, L2, DEG)          # signed CCW from dir(L1) to dir(L2), degrees
    h  = horizontal(L) | v = vertical(L)
    r  = radius(C, EXPR)             # circle or arc (arc radius = |start-center|)
    t  = tangent(L, C) | tangent(L, ARC) | tangent(C1, C2)  # cc = external
    f  = fix(P, X, Y)                # anchor

Operand names must be declared above; all operands of one constraint
must belong to one sketch. Values are f64 expressions over earlier
`param`s. Solve report per sketch: eqs, params, rank, dof, max|residual|,
named redundant constraints — printed by `physcad build` (a sketch that
fails to converge is a warning, not a build error, until features need it).

Example: examples/sketch-bracket.pcm (rectangle + fillet circle tangent
to two edges + quarter arc; 17 eqs / 17 params -> dof 0, max|res| 5.7e-14).

### M9 additions: ellipse, spline, polygon/rect, construction geometry

    el = ellipse(sk, CENTER, MAJOR_PT, SEMI_MINOR)
                                     # MAJOR_PT's offset from CENTER gives
                                     # the axis direction and semi-major a;
                                     # the entity owns 1 param (semi-minor b)
    sp = spline(sk, P1, P2, ...)     # Catmull-Rom fit chain through >= 2
                                     # points (end tangents clamp); 0 own params
    pg = polygon(sk, P1, P2, ...)    # closed chain >= 3 points; self-contained
                                     # ring like a circle (no shared weld nodes)
    rq = rect(sk, P1, P2)            # axis-aligned rectangle from two opposite
                                     # corners; the other two corners are added
                                     # as internal points named `rq$c0`/`rq$c2`
                                     # ('$' is not an identifier char, so user
                                     # name collisions are impossible). The
                                     # sugar also emits hidden alignment
                                     # constraints pinning those corners to the
                                     # declared pair: fix the two diagonal
                                     # corners and the rect is fully constrained
                                     # (dof 0) — it can never stop being a rect.
    cl = cline(sk, P1, P2)           # construction line / centerline: never
                                     # part of a region boundary, drawn dashed,
                                     # and accepted as a revolve axis

Spline walls and ellipse walls have no analytic
face-name records yet (docs/NAMING.md FM-1: those walls land in the unmatched
triangle group); polygon edges name one plane wall each (`wall:NAME#k`).

### M9 additions: seven constraints (the parity ledger's missing set)

    pl = parallel(L1, L2)            # cross(dir1, dir2) = 0, 1 eq; cline OK
    pe = perpendicular(L1, L2)       # dot(dir1, dir2) = 0, 1 eq; cline OK
    eq = equal(A, B)                 # kind-dispatched like tangent():
                                     # line/line equal lengths (1 eq),
                                     # circle/circle, arc/arc, circle/arc
                                     # equal radii (1 eq); mixed families
                                     # (line vs circle) are rejected
    cn = concentric(C1, C2)          # centers coincide, 2 eqs; circle/arc/
                                     # ellipse operands
    ah = aligned_h(P1, P2)           # share a y coordinate, 1 eq (point-to-
    av = aligned_v(P1, P2)           # point); also the hidden mechanism rect()
                                     # uses to pin its '$'-named corners
    oc = oncurve(P, CURVE)           # point on line/cline/circle/arc/
                                     # ellipse, 1 eq. Arc: the carrier
                                     # circle (v1: not the angular span).
                                     # Ellipse: implicit frame equation.
    sm = symmetric(P1, P2, AXIS)     # mirror about a line/cline: midpoint
                                     # on the axis + chord perp, 2 eqs
    es = equal_spacing(P1, P2, P3)   # (b-a)-(c-b) = 0, 2 eqs

`radius()` also accepts an ellipse and then constrains its semi-minor
(the semi-major stays carried by MAJOR_PT).

## M5: extrude / revolve — sketch regions become solids

Sketch-backed geometry NODES (they enter the CSG graph, compose with
box/cylinder/… and each other; each closes the solved sketch's curves
into regions and builds a closed manifold mesh itself, which the kernel
then consumes like any primitive):

    slab = extrude(SKETCH, H)                 # solid z in [0, H]
    slab = extrude(SKETCH, H, OFF)            # solid z in [OFF, OFF+H]
    slab = extrude(SKETCH, H, OFF, SEGS)      # SEGS-gon arc sampling
    bush = revolve(SKETCH, AXIS_LINE)         # 360 deg about an in-plane line entity
    bush = revolve(SKETCH, AXIS_LINE, DEG)    # 0 < DEG <= 360
    bush = revolve(SKETCH, AX, DEG, SWEEP_SEGS[, PROFILE_SEGS])

    # bore plate straight from a solved sketch, then CSG-composed:
    part = cut(extrude(plate, 12, 0, 96), move(box(18, 14, 4), 18, 11, 10))

Semantics:
- The sketch is LM-SOLVED first (M4), then curves are welded (1e-9 mm)
  into closed loops: outer boundaries CCW, holes CW; island-in-hole
  nesting supported (every even-depth loop owns a region).
- Caps are triangulated by our own bridge+ear-clipper; walls from loop
  edges. The generated f64 mesh MUST pass closed_manifold_check (edge
  pairing + Euler) before the kernel sees it; evaluate() re-checks the
  display mesh. Multiple regions in one sketch union into one node.
- SEGS / SWEEP_SEGS: exact control of polygonization (the gates rely on
  it — the generated mesh is then the exact polyhedron). profile_segs
  omitted = chord-sagitta 0.02 mm sampling.
- Limits (honest errors, see MILESTONES "Known limits"): >2 chains at
  one vertex rejected; self-intersecting regions rejected at
  triangulation; revolve profile must lie strictly on ONE side of the
  axis (touching/crossing deferred to the timeline milestone).

Example: examples/sketch-plate.pcm (solved rectangle+bore sketch ->
extrude -> corner-pocket cut; V exact-polyhedral within 1.8e-11).

## M6: feature ids and named faces (docs/NAMING.md)

Every geometry statement carries a stable feature id. Pin it explicitly
(recommended; what the editor will always do) or take the next
monotonic id at parse time:

    plate@1 = box(plate_w, 12, 40)
    bore@2  = cylinder(5, 16, 64)
    part@3  = cut(plate, bore)      # operands by NAME, identity by ID

Pinned ids survive renames of other features and insertion of new
features anywhere in the file; unpinned ids are positional (safe for
appends, shift if you insert earlier — failure mode FM-6). `F0` is
reserved.

`physcad build` prints the named faces of the root solid:

    named_faces:  7
      F1:face:-x    ...  F1:face:+z    ...  F2:wall:cyl  ...
      F1:cap:bottom ...  F1:wall:ab   ...

Keys are `F{feature id}:{structural tag}` — never the user name, never
the triangle order. Tags: box `face:±x/±y/±z`; cylinder `wall:cyl`,
`cap:±y`; sphere/torus `surface`; extrude `cap:bottom|top` and
`wall:<sketch-entity>`; revolve `cap:start|end` and `wall:<entity>`.
CSG adds no names: a cut's wall faces inherit the TOOL feature's keys.
Unbindable triangles group visibly under `F0:unmatched` (CLI warning);
they are a naming failure reported, not hidden.

## M11: assemblies — components, placement, BOM, interference

Assembly statements are additive: every pre-M11 file parses and evaluates
byte-identically (pinned by `m11_gates::gate_old_files_still_parse_and_reemit_identically`).

    plate_body = box(60, 12, 40)
    lug_body   = box(20, 20, 20)
    pa   = component(plate_body, 0, 0, 0)     # body placed by translation
    lb1  = component(lug_body, 15, 10, 0)     # same body, second placement
    spin = caxis(0, 0, -50, 0, 0, 50)
    lb3  = rotcomponent(lug_body, spin, 90, 40, 10, 0)  # rotate, then translate
    brk  = placed(lug_body, 30, 20, 0, 25, 0, -20) # M11b full rigid pose:
                                                   # rotate about world origin
                                                   # by rotation vector
                                                   # (rx,ry,rz deg), translate
    asm  = assembly(pa, lb1, lb3)             # root: exact union of parts
    jfix = fixed(lb1, pa)                     # M11b: solver copies lb1's
                                              # placement transform onto pa
    jax  = coincident_axis(spin, spin)        # both operands must be caxis
    jm   = coincident_axis(axg, spin, brk)    # M11b 3-operand form: brk is
                                              # the solved mover; AXIS_B
                                              # (2nd) rides in the mover's
                                              # body-local space
    jpl  = coincident_plane(plg, plb, brk, 3.0)
                                              # M11c: both operands must be
                                              # cplane; 2..4 args (data form,
                                              # mover, mover+offset mm)
    jdp  = distance(pta, ptb, brk, 25)        # M11c: both anchors must be
                                              # caxis (their FIRST pinned
                                              # point is the anchor); 4 args
                                              # exactly. (A 3-argument
                                              # distance is a sketch
                                              # constraint — dispatch is by
                                              # arity, old files unaffected)
    jda  = distance_axial(axg, spin, brk, 20) # M11c: axial station of the
                                              # 2nd caxis anchor measured
                                              # along the 1st caxis line

Rules:
- `component(BODY, X, Y, Z)`: BODY is any solid feature — a feature-tree
  body, a pattern, or even another `assembly` (sub-assembly nesting).
- `rotcomponent(BODY, AXIS, DEG, X, Y, Z)`: rotate about a named
  `caxis` first, then translate (contract order).
- `placed(BODY, X, Y, Z, RX, RY, RZ)`: M11b. Rotate about the world
  origin by the rotation vector (RX, RY, RZ in degrees — direction =
  axis, norm = angle), then translate. Same contract order as
  `rotcomponent`. This is the 6-DOF form a joint solve writes back;
  `assembly()` accepts it as a part like any placement node.
- `assembly(C1, C2, ...)`: parts must be component/rotcomponent/placed
  nodes, defined above (dependency order like any operand). The
  assembly solid is the exact kernel union — designed overlaps union
  exactly, never sum (the M10 lattice law at assembly level).
- `fixed(A, B)` / `coincident_axis(AA, AB)`: M11 seam. Joints are
  reference-only features like construction geometry: identity, pins,
  suppression guards — but never the root, never a boolean operand,
  never evaluated. M11b added the SOLVER (`physcad solve MODEL.pcm
  [--out SOLVED.pcm]`): `fixed(A, B)` is a zero-solver exact copy of
  A's placement transform onto B (bit-identical parameters; processed
  in feature-id order, so chains propagate solved poses);
  `coincident_axis(AX, AY, COMP)` runs the shared sketch LM core on
  COMP's (x, y, z, rx, ry, rz) with axis-line coincidence residuals.
  Under-constrained systems (a lone axis joint: rank 4 of 6) report
  their DOF and WARN, with a deterministic canonical fill — never a
  silent arbitrary pick; contradictory systems report UNSOLVED and are
  never written back (no half-solve, ever). The 2-operand
  coincident_axis form has no mover to solve and is carried as data.
- M11c adds three mate kinds on the SAME solver seam (heterogeneous
  terms over the shared LM core — one LM, no fork):
  `coincident_plane(PLA, PLB[, C[, OFF]])` aligns the operand normals
  (`cross(n_b, n_a)`, rank 2) and makes the planes coplanar along the
  normal (`dot(p_b - p_a, n_a) = flip*OFF`); it is FLIP-AWARE — the
  operand plane's facing is pinned at admission from the WRITTEN pose
  (`flip = ±1`), so the offset is measured along the facing the model
  wrote and a solve never flips a plane mid-run. Free DOF: in-plane
  slide x2 + twist about the normal (dof=3, WARN + canonical fill:
  zero net in-plane slide from the written pose + minimum twist).
  `distance(A, B, C, D)` pins the two caxis ANCHOR points at sphere
  radius D (`|p_b - p_a| = D`; dof=5, WARN + written-orientation
  fill). `distance_axial(L, AXB, C, S)` pins the body anchor at axial
  station S along the ground line L (`dot(p_b - p_a, d_L) = S`) —
  paired with a `coincident_axis` over the same line it KILLS the
  slide DOF (dof=1 twist remains; a narrow shared-line minimum-twist
  fill applies, never a slide fill). For ALL of these, an
  axis-aligned written pose on a single-joint mover takes the hand
  closed form as the LM warm start (the core's initial check
  short-circuits, zero steps), so the solved placement is bit-identical
  to the hand anchor; everything else runs LM to 1e-8-class anchors.
  `physcad solve` after a parameter edit re-solves from the CURRENT
  placements (warm start): placements track driving edits with exact
  numbers, and re-solving an already-solved file is a fixed point.
- M12c: the joint grammar's ENFORCEMENT POINT is shared. The arity
  refusals and operand-kind guards above live in one function pair
  (`joint_arg_sig` + `joint_admission` in model.rs); the file parser
  delegates to it, and the assembly window's joint-creation offers
  run the SAME checks (refusal strings verbatim on grayed kinds).
  GUI creation writes the joint through the same `Timeline::push`
  primitive the parser uses — a GUI-created model re-emits
  byte-identically to the hand-authored joint file (gated).

Readouts (see `physcad bom` / `physcad interference`):
- component keys are `A{feature id}` — deterministic like face keys
  (docs/NAMING.md M11); BOM rows key on the shared body definition.
- interference uses pairwise kernel AND; solids touching at a face
  report volume exactly 0.0 (pinned law, `m11_gates`).
- M12d (additive output lines, old format stable): each interacting
  pair gains indented attribution lines under its pair line —
  `    pair   F1:face:+y x F2:face:-y  (region bracketed     6.000000 mm apart)`
  for nonzero overlaps (declaring PLANE faces bracketing the overlap
  region; gap = exact slab thickness) and
  `    touch  F1:face:-y x F2:face:+y  (exact face contact — AND 0.0, pinned zero law)`
  for exact face contacts (coplanar declaring faces whose regions
  genuinely meet). Keys follow docs/NAMING.md (M12d section) — never
  mesh indices; stripping these lines reproduces the pre-M12d report
  byte for byte (golden pinned in `m12d_gates`). The assembly window
  renders the same `face_pair_line` texts as CLASHES rows, and a `BOM`
  toggle renders the `physcad bom` verb's own rows (`bom_row_line`,
  one format — the GUI never computes; gate `window_bom_rows_are_byte_
  identical_to_the_bom_verb`).
