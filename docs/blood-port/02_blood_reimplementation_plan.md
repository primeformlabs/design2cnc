# First-Principles Blood Re-Implementation Plan (`02_blood_reimplementation_plan.md`)

**Deliverable:** Milestone 2 (Requirement R2)  
**Target Worktree:** `C:\Users\Rajesh\.gemini\antigravity\worktrees\design2cnc\port_design2cnc_to_blood` (branch `port_design2cnc_to_blood`, HEAD `e6ff7b9`)  
**Scope Discipline:** Documentation-only first-principles engineering blueprint. Zero `.blood` or `.rs` files are created or modified, and no SolidCore Rust function bodies are copied or translated line-by-line.  
**Reference Inputs:**
- Frozen SolidCore surface & capability inventory: `docs/blood-port/01_solidcore_surface_map.md` (`CAP-01`..`CAP-10`)
- Architecture & wave specification: `SPEC.md` (`W0`..`W6`)
- ClearNC Blood `v0.0.19` idioms: `C:\Users\Rajesh\dev\clearnc` (`origin/feat/blood-port`, commit `7bc09e5df8e4637c6bc571bb48f9c9c3b2c6685f`)

---

## 1. Blood Workspace, Capability & Purity Architecture

### 1.1 Workspace & Package Capability Boundaries (`Blood v0.0.19`)

Design2CNC's replacement for SolidCore + `sc-occ` splits strictly between **pure mathematical/topological computation (`caps: []`)** and **effectful host orchestration (`[.Fs, .Env, .Stdio, .Net, .Process]`)**, mirroring ClearNC's `blood/workspace.blood` and `blood/*/package.blood` design:

```text
// Conceptual Blood workspace layout (blood/workspace.blood)
Workspace {
    members: [
        "brep_core",   // Pure geometry, analytic/NURBS eval, B-Rep arena, booleans, sweeps (caps: [])
        "step_core",   // Pure Part-21 STEP lexer/AST, AP203/214/242 reader/PMI, STEP exporter (caps: [])
        "tess_core",   // Pure TessPlan, UV triangulation, watertight mesh & BVH3D (caps: [])
        "verify",      // Formal bounded model checking & B-Rep invariant proofs via pkg/verify (caps: [])
        "wasm",        // Pure WASM32 Studio/browser ABI (caps: [], full-3d-sim enabled)
        "cli"          // Effectful CLI, file I/O, parallel worker pool & cache shell (caps: [.Fs, .Env, .Stdio, .Net, .Process])
    ]
}
```

| Blood Package | `caps` / `test_caps` | Dependencies | Responsibilities |
|---|---|---|---|
| `d2cnc_brep_core` | `caps: []` | None (pure Blood stdlib + ClearNC-derived `robust_pred` / `exact_geom2d`) | `CAP-01`, `CAP-02`, `CAP-04`, `CAP-05`, `CAP-06`, `CAP-08`, `CAP-09`, B-Rep validation/healing (`CAP-03` kernel half) |
| `d2cnc_step_core` | `caps: []` | `d2cnc_brep_core` | `CAP-03` (Part-21 lexer/AST, `ProductStructure`, AP242 PMI text+entity-ID mapping, units), `CAP-10` (STEP AP203/214 export) |
| `d2cnc_tess_core` | `caps: []` | `d2cnc_brep_core` | `CAP-07` (`TessPlan` construction/evaluation, shared-edge welding, `Bvh3D`, `CAP-05` OBB sampling) |
| `d2cnc_verify` | `caps: []`, `test_caps: []` | `d2cnc_brep_core`, `d2cnc_step_core`, `d2cnc_tess_core`, `pkg/verify` (`v0.0.19`) | Bounded state-space checks for Euler-Poincaré invariants, linear token state machines, SSI/boolean orientation laws, and mutation gates |
| `d2cnc_wasm` | `caps: []`, `test_caps: []`, `ffi: Ffi { symbols: ["d2cnc_*"] }` | `d2cnc_brep_core`, `d2cnc_step_core`, `d2cnc_tess_core` | Pure-Blood `wasm32-unknown-unknown` `@export` buffer ABI (`full-3d-sim` feature parity — booleans, sweeps, sections, tessellation included) |
| `d2cnc_cli` | `caps: [.Fs, .Env, .Stdio, .Net, .Process]` | `d2cnc_brep_core`, `d2cnc_step_core`, `d2cnc_tess_core` | Disk STEP loading/saving, persistent B-Rep/mesh cache, host threading, CLI/HTTP integration, `MemFs` deterministic router tests |

**Key Purity Consequence:** Because `d2cnc_brep_core`, `d2cnc_step_core`, and `d2cnc_tess_core` declare `caps: []`, the Blood compiler guarantees zero hidden I/O, zero wall-clock or RNG nondeterminism, and zero process-global mutable state (eliminating OCCT-style `Interface_Static` global dictionaries in favor of explicit `StepContext` values).

### 1.2 Mapping ClearNC `origin/feat/blood-port` Foundations vs. New Curved B-Rep Modules

ClearNC's `blood/core/src/` provides battle-tested pure-Blood numerical and exact-geometry idioms that map directly onto Design2CNC's lower-level primitives, while curved analytic + NURBS B-Rep capabilities require new first-principles modules:

| ClearNC Module (`origin/feat/blood-port`) | Reusable Idioms & Code Concepts | Directly Covers in Design2CNC | Boundary Where Design2CNC Requires New Curved B-Rep Modules |
|---|---|---|---|
| `robust_pred.blood` | Shewchuk (1997) error-free transformations (`two_sum`, `fast_two_sum`, `two_diff`, `split`, `two_product`) + adaptive `orient2d`, `orient3d`, `incircle` | Exact coplanarity, collinearity, 2D triangle circumcircle tests, half-space side classification in `CAP-01`, `CAP-05`, `CAP-06`, `CAP-07`, `CAP-09` | Does not cover curved surface roots, transcendental intersections, or rational B-spline degree elevation; those require interval Newton + certified tolerances |
| `exact_geom2d.blood` | 1 µm (`i64`) integer coordinate model, `IntBBox`, `IntShape`/`IntRegion` (CCW outer + CW holes), `Bool2DOp`, `Triangulation2D`, `contour_signed_area2_um2` | 2D polygon booleans/triangulation for lathe meridian profiles (`CAP-09` `boolean2d`), UV face hole-nesting sanity checks, planar sheet-metal 2D nesting | Design2CNC UV trims live in arbitrary parametric domains `(u, v)` (radians on cylinders/cones/spheres/tori, `[0, 1]` on NURBS) where 1 µm scaling is invalid; UV triangulation needs adaptive scale-normalized `f64` + `robust_pred` |
| `cad_csg3d.blood` | Convex planar `CsgPoly` + `CsgSolid`, `BBox3`, `Mill5CadMesh` (`positions_mm`, `normals`, `indices`, `face_tags`, `crease_edges_mm`) | Pure-planar convex stock/keepout CSG prototyping, mesh export schema patterns (`CAP-07`), vector/matrix helpers (`CAP-01`) | ClearNC `cad_csg3d` is strictly planar-faceted (`CsgPoly`) without curved faces, edge curves, UV pcurves, or STEP entity identity |
| `exact_bool3d.blood` | `Aabb3i`, flat BVH spatial acceleration, triangle-plane splitting with `orient3d`, manifold checker | Structural template for `Bvh3D` (`CAP-07`), watertightness/manifold-edge pairing checks (`CAP-03`), planar-mesh fallback queries | Design2CNC booleans (`CAP-09`) must preserve exact curved analytic/NURBS faces (cylinders, cones, tori, helices, BSplines) and analytical intersection curves (`SSI`), not faceted triangle meshes |
| `ir.blood` | `pub linear struct UnverifiedPlan` -> `VerifiedGCode` linear verification token pattern | Linear validation & certification tokens (`UncheckedBrep` -> `ValidatedBrep`, `UncheckedMesh` -> `CertifiedMesh`) | Extended to multi-level topological + geometric B-Rep audit states (`Level0` topology vs. full trim/enclosure check) |
| `simulate.blood` | `@derive(Copy, Default, Eq, Show, std.SoA)` (`MillHeightCell.SoA`, `LatheAxialBin.SoA`) | Cache-friendly SoA storage pattern for B-Rep topology tables, mesh vertex/triangle buffers, and BVH nodes | Applied across vertex/edge/loop/face arena tables and face-indexed `TriangleRange` arrays |
| `certify.blood` | Always-on checked `i64` micron (`UM_PER_MM = 1000`) & millidegree arithmetic + `TravelBoundsUm` | Final CAD-to-CAM clearance bounds, sheet-metal thickness/axial keep-out envelopes, and overflow-checked geometric safety assertions | Internal B-Rep construction (`1e-7` mm CAD modeling tolerance) stays in `f64` + Shewchuk expansions, snapping to checked `i64` microns only at CAM/safety handoff gates |

### 1.3 Core Blood Data & Type Architecture

#### A. Arena-Indexed SoA Topology Tables
Instead of pointer graphs (`Rc`/`RefCell` or OCCT `Handle`), a B-Rep body is an immutable or builder-owned arena indexed by strongly typed `u32` IDs (`VertexId`, `EdgeId`, `LoopId`, `FaceId`, `ShellId`, `RegionId`, `GeomSurfId`, `GeomCurve3Id`, `GeomCurve2Id`). Hot per-entity metadata uses `@derive(std.SoA)` so traversal (`TopExp`), bounding-box sweeps, and tessellation stream contiguous cache lines:

```blood
namespace d2cnc_brep_core.topo

@derive(Copy, Default, Eq, Hash, Show, std.Json)
pub struct VertexId { pub idx: u32 = 0u32 }
@derive(Copy, Default, Eq, Hash, Show, std.Json)
pub struct EdgeId   { pub idx: u32 = 0u32 }
@derive(Copy, Default, Eq, Hash, Show, std.Json)
pub struct LoopId   { pub idx: u32 = 0u32 }
@derive(Copy, Default, Eq, Hash, Show, std.Json)
pub struct FaceId   { pub idx: u32 = 0u32 }
@derive(Copy, Default, Eq, Hash, Show, std.Json)
pub struct ShellId  { pub idx: u32 = 0u32 }

@derive(Copy, Default, Eq, Show, std.SoA)
pub struct VertexRow {
    pub px: f64 = 0.0,
    pub py: f64 = 0.0,
    pub pz: f64 = 0.0,
    pub tol_mm: f64 = 1e-7,
}

@derive(Copy, Default, Eq, Show, std.SoA)
pub struct EdgeRow {
    pub curve3_id: u32 = 0u32,
    pub t_min: f64 = 0.0,
    pub t_max: f64 = 0.0,
    pub v_start: u32 = 0u32,
    pub v_end: u32 = 0u32,
    pub tol_mm: f64 = 1e-7,
    pub degenerated: bool = false,
    pub closed: bool = false,
}

@derive(Copy, Default, Eq, Show, std.SoA)
pub struct FaceRow {
    pub surf_id: u32 = 0u32,
    pub nurbs_fallback_id: Option<u32> = .None,
    pub u_min: f64 = 0.0,
    pub u_max: f64 = 0.0,
    pub v_min: f64 = 0.0,
    pub v_max: f64 = 0.0,
    pub outer_loop: u32 = 0u32,
    pub loop_start: u32 = 0u32,
    pub loop_count: u32 = 0u32,
    pub forward: bool = true,
    pub tol_mm: f64 = 1e-7,
}
```

#### B. Tagged Analytic + NURBS Geometry Variants
Every edge and face carries an explicit algebraic tag so analytic fast paths (`Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`, `Line`, `Circle`, `Ellipse`) execute in closed form without spline overhead, while general freeform geometry uses rational B-spline (`NURBS`) payloads:

- **`Curve3Geom`**:
  - `Line { origin: Pt3, dir: Dir3 }`
  - `Circle { frame: Frame3, radius: f64 }`
  - `Ellipse { frame: Frame3, major_r: f64, minor_r: f64 }`
  - `Nurbs3 { degree: u8, rational: bool, closed: bool, knots: Vec<f64>, weights: Vec<f64>, poles: Vec<Pt3> }`
- **`Curve2Geom`** (UV pcurves on parametric surfaces):
  - `Line2 { origin: Pt2, dir: Dir2 }`
  - `Circle2 { center: Pt2, x_axis: Dir2, radius: f64, ccw: bool }`
  - `Nurbs2 { degree: u8, rational: bool, knots: Vec<f64>, weights: Vec<f64>, poles: Vec<Pt2> }`
- **`SurfaceGeom`**:
  - `Plane { frame: Frame3 }`
  - `Cylinder { frame: Frame3, radius: f64 }`
  - `Cone { frame: Frame3, semi_angle_rad: f64, ref_radius: f64 }`
  - `Sphere { frame: Frame3, radius: f64 }`
  - `Torus { frame: Frame3, major_r: f64, minor_r: f64 }`
  - `Extrusion { profile_curve3: u32, dir: Dir3 }`
  - `Revolution { profile_curve3: u32, axis: Axis3 }`
  - `NurbsSurf { u_deg: u8, v_deg: u8, u_rational: bool, v_rational: bool, u_knots: Vec<f64>, v_knots: Vec<f64>, weights: Vec<f64>, poles: Vec<Pt3>, nu: u32, nv: u32 }`

#### C. Linear Validation & Safety Tokens
Following `clearnc_core.ir.UnverifiedPlan`:
- `pub linear struct UncheckedBrep`: Returned by STEP import (`CAP-03`), primitive/sweep builders (`CAP-08`), and booleans/defeature/unify (`CAP-09`). Cannot be silently discarded or fed directly into CAM feature recognition, mass certification, or STEP export.
- `validate_brep(move raw: UncheckedBrep, level: CheckLevel, move fuel: CancelToken) -> Result<ValidatedBrep, (UncheckedBrep, CheckFailure)>`: Runs topological incidence, manifoldness, trim-gap (`<= MAX_FIT_TOLERANCE`), and outward-volume-sign verification to mint a `ValidatedBrep` token (retaining an immutable `Brep` snapshot + audit stamp).
- `pub linear struct UncheckedTessPlan`: Produced by `plan_tessellation` (`CAP-07`), consumed by `evaluate_tessellation` to mint `CertifiedMesh` (guaranteeing zero unmeshed faces and consistent face-triangle ranges).
- **CAM Safety Boundary:** Downstream CAM bounds checks convert `ValidatedBrep` bounding extents, sheet thickness, and axial clearances into checked `i64` microns (`UM_PER_MM = 1000`) matching `clearnc_core.certify`.

#### D. Explicit Error & Refusal ADTs + Fuel-Bounded Cancellation
No panics, exceptions, or null-pointer sentinel states (`IsNull()`). All fallible operations return tagged `Result<T, CadError>` values:
- `CadError` variants: `TopologyInvalid(CheckFailure)`, `NonManifoldEdge(EdgeId)`, `TrimGapExceeded { edge: EdgeId, gap_mm: f64 }`, `DegenerateGeometry(str)`, `BooleanEmptyOrDivergent(RefusalReason)`, `SweepSelfIntersection`, `StepSyntaxError { line: u64, msg: str }`, `FuelExhausted { op: str }`, `UnsupportedFeature(str)`.
- `CancelToken { remaining_fuel: u64 }`: Threaded explicitly through iterative subdivision, SSI marching, point-drop inversion, and boolean face classification so adversarial or pathological STEP faces fail deterministically with `FuelExhausted` rather than hanging (preventing hangs such as `HANG-52` noted in `d2cnc-lathe-cam`).

#### E. Threading & Determinism Model
1. **Zero shared mutable globals:** `StepContext` (length unit scale, schema, tolerance) is passed by value/reference; no process-global `Interface_Static`.
2. **Deterministic entity ordering:** Topology iteration (`TopExp`, `MapShapes`) always traverses dense arena indices `0..N` in ascending order; associative lookups use sorted B-tree maps or dense `Vec<T>` indexed by `FaceId`/`EdgeId` (never randomized `HashMap` iteration order).
3. **Pure parallel fan-out:** Because `ValidatedBrep` and `StepExchange` are `caps: []` immutable values, `d2cnc_cli` can run `parallel_map` across independent `Solid`s (STEP import) or `Face`s (tessellation, mass integration) and reassemble results in deterministic index order.

---

## 2. Per-Capability First-Principles Breakdown (`CAP-01`..`CAP-10`)

---

### `CAP-01` — Core Geometric Primitives, Frames & Transforms

- **Active Surface Covered:** `solidcore::Kernel`, `solidcore::geom::matrix::Matrix`, `solidcore::geom::step_matrix::IDENTITY`, `solidcore::topology::brep::mirror::transform_matrix`, `solidcore_ops::affine`, `solidcore_record::{Vec2, Vec3, Plane, Frame}`, `sc_occ::{gp::*, TopLoc_Location, BRepBuilderAPI_Transform}`, `CancelToken`.

#### 1. Geometric / Topological Mathematical Model
- **Euclidean Space & Rigid Frames:** $\mathbb{E}^2$ and $\mathbb{E}^3$ with right-handed orthonormal frames $F = (\mathbf{o}, \hat{\mathbf{x}}, \hat{\mathbf{y}}, \hat{\mathbf{z}})$ where $\hat{\mathbf{z}} = \hat{\mathbf{x}} \times \hat{\mathbf{y}}$ (`gp_Ax3` / `Frame`). Left-handed frames (from mirror transforms, $\det(R) = -1$) are explicitly tagged `hand: Handedness` or normalized by flipping face orientation flags so B-Rep face normals remain outward-pointing.
- **Affine & Rigid Transformations (`Mat4` / `Trsf`):** Homogeneous $4 \times 4$ matrices stored in canonical row-major form acting on column vectors $\mathbf{p}' = R\mathbf{p} + \mathbf{t}$, with explicit inverse $(R^{-1}, -R^{-1}\mathbf{t})$ for rigid transforms ($R^{-1} = R^T$) and full $3 \times 3$ adjugate inverse when uniform/non-uniform scaling is present. Transforming a B-Rep updates vertex coordinates, frame origins/axes, NURBS control poles (preserving weights), and toggles face/edge orientation bits whenever $\det(R) < 0$.
- **3x3 Symmetric Eigensolver:** For OBB (`oriented_bounding_box`) and principal moments of inertia (`PrincipalProperties`), computes eigenvalues and orthonormal eigenvectors of $3 \times 3$ real symmetric covariance/inertia matrices via cyclic Jacobi rotations (guaranteed convergence in $\le 50$ sweeps to $10^{-15}$ off-diagonal residual without requiring LAPACK).

#### 2. Inputs, Outputs & Error Modes (Blood Interface Signatures)
```blood
namespace d2cnc_brep_core.geom

@derive(Copy, Default, Eq, Show, std.Json)
pub struct Vec3 { pub x: f64 = 0.0, pub y: f64 = 0.0, pub z: f64 = 0.0 }

@derive(Copy, Default, Eq, Show, std.Json)
pub struct Frame3 {
    pub origin: Vec3,
    pub x_dir: Vec3,
    pub y_dir: Vec3,
    pub z_dir: Vec3,
}

@derive(Copy, Default, Eq, Show, std.Json)
pub struct RigidTrsf {
    pub rot: [[f64; 3]; 3],
    pub trans: Vec3,
    pub scale: f64 = 1.0,
    pub is_mirrored: bool = false,
}

pub fn Frame3.from_origin_z_x(origin: Vec3, z: Vec3, x_hint: Vec3) -> Result<Frame3, CadError>
pub fn RigidTrsf.compose(a: RigidTrsf, b: RigidTrsf) -> RigidTrsf
pub fn RigidTrsf.invert(t: RigidTrsf) -> Result<RigidTrsf, CadError>
pub fn eigen_symmetric_3x3(m: [[f64; 3]; 3]) -> ([f64; 3], [Vec3; 3])
pub fn transform_brep(brep: ValidatedBrep, trsf: RigidTrsf) -> Result<UncheckedBrep, CadError>
```
- **Error Modes:** `DegenerateGeometry("zero-length axis or collinear frame vectors")`, `DegenerateGeometry("singular transform matrix")`.

#### 3. Topological & Geometric Invariants
- Every `Frame3` satisfies $|\|\hat{\mathbf{x}}\| - 1| < 10^{-12}$, $|\|\hat{\mathbf{y}}\| - 1| < 10^{-12}$, $|\|\hat{\mathbf{z}}\| - 1| < 10^{-12}$, and pairwise dot products $|\hat{\mathbf{x}} \cdot \hat{\mathbf{y}}| < 10^{-12}$ (re-orthogonalized via modified Gram-Schmidt on construction).
- `transform_brep` preserves Euler characteristic $\chi = V - E + F$, edge-use pairing, and UV parameter bounds (only 3D geometry & orientation flags change when `is_mirrored == true`).

#### 4. Numerical & Tolerance Strategy
- Zero-vector guard threshold `1e-12` before normalization; rigid-properness check checks $\|R^T R - I\|_\infty < 10^{-9}$ and $|\det(R) - 1| < 10^{-9}$.
- Jacobi eigensolver terminates when $\max_{i<j} |A_{ij}| \le 10^{-15} \cdot \|A\|_F$, returning eigenvalues sorted ascending/descending deterministically with right-handed eigenvector triad ($\mathbf{e}_0 \times \mathbf{e}_1 = \mathbf{e}_2$).

---

### `CAP-02` — Portable B-Rep Data Model & Record/Kernel Conversion

- **Active Surface Covered:** `solidcore_record::brep::*`, `solidcore_ops::{Body, Order}`, `solidcore_convert::{surface, curve, brep::{to_kernel, to_kernel_with_bare_uses, to_record}}`, `sc_occ::{TopoDS::*, TopAbs::*, TopTools::*, BRep_Builder, BRepBuilderAPI_Copy, BRepTools::breptools::{WriteToString, ReadFromString}}`.

#### 1. Geometric / Topological Mathematical Model
- **Radial-Edge / Half-Edge Manifold-Capable B-Rep:** Represents a 3D solid (or open sheet/compound) as a stratified CW-complex:
  $$\text{Body} \supseteq \text{Region} \supseteq \text{Shell} \supseteq \text{Face} \supseteq \text{Loop} \supseteq \text{EdgeUse (co-edge)} \to \text{Edge} \to \{\text{Vertex}_{\text{start}}, \text{Vertex}_{\text{end}}\}$$
  Each `Face` carries a 3D underlying `SurfaceGeom`, a UV bounding domain $[u_0, u_1] \times [v_0, v_1]$, an orientation flag (`Forward` / `Reversed` relative to surface natural normal $\mathbf{S}_u \times \mathbf{S}_v$), one outer CCW UV `Loop`, and zero or more inner CW hole `Loop`s. Each `EdgeUse` binds an `Edge` (with 3D `Curve3Geom`, parameter interval $[t_0, t_1]$, and vertex tolerance) to a specific `Face` via an oriented 2D parametric `Curve2Geom` pcurve in that face's UV space.
- **Portable Record vs. Kernel View:** Rather than maintaining two incompatible representations (`solidcore_record` vs. `solidcore_kernel` vs. `TopoDS_Shape`), Blood uses **one** canonical SoA arena (`BrepArena`) plus a lightweight `ShapeView` handle (`Solid` / `Shell` / `Face` / `Wire` / `Edge` / `Vertex` / `Compound` referencing `(ArenaRef, EntityHandle, TopAbsOrientation, RigidTrsf)`). Record serialization (`std.Json` / binary) emits the exact `BrepArena` tables with stable `FaceId`/`EdgeId`/`VertexId` indices (`Order`), preserving `d2cnc-mfg-model/src/ids.rs` canonical indexing across imports, caches, and CAM pipelines.

#### 2. Inputs, Outputs & Error Modes
```blood
namespace d2cnc_brep_core.brep

@derive(Copy, Eq, Hash, Show, std.Json)
pub enum ShapeKind { Compound, Solid, Shell, Face, Wire, Edge, Vertex }

@derive(Copy, Eq, Hash, Show, std.Json)
pub enum Orientation { Forward, Reversed }

@derive(Eq, Show, std.Json)
pub struct BrepSnapshot {
    pub version: u32,
    pub vertices: VertexRow.SoA,
    pub edges: EdgeRow.SoA,
    pub faces: FaceRow.SoA,
    pub loops: Vec<LoopEntry>,
    pub edge_uses: Vec<EdgeUseEntry>,
    pub shells: Vec<ShellEntry>,
    pub curves3: Vec<Curve3Geom>,
    pub curves2: Vec<Curve2Geom>,
    pub surfaces: Vec<SurfaceGeom>,
}

pub fn BrepSnapshot.copy(b: ValidatedBrep) -> ValidatedBrep
pub fn BrepSnapshot.to_json(b: ValidatedBrep) -> str
pub fn BrepSnapshot.from_json(json: str) -> Result<UncheckedBrep, CadError>
pub fn ShapeRef.composed_orientation(a: Orientation, b: Orientation) -> Orientation
```
- **Error Modes:** `TopologyInvalid("dangling vertex/edge/loop index")`, `TopologyInvalid("budget exceeded: MAX_SHELLS or entity limit")`.

#### 3. Topological & Geometric Invariants
- All arena indices are bounds-checked; every `EdgeUse` references a valid `EdgeId`, `FaceId`, and `Curve2Geom` whose endpoints map into the face's UV space within `edge.tol_mm`.
- Every closed `Loop` forms a contiguous cyclic chain: for consecutive oriented uses $e_i, e_{i+1}$, the terminal vertex of $e_i$ equals the initial vertex of $e_{i+1}$ (accounting for `Forward`/`Reversed`).
- `BrepSnapshot` preserves exact `FaceId`/`EdgeId`/`VertexId` index stability across `copy` and `from_json` (replacing `solidcore_record::Order` preservation).

#### 4. Numerical & Tolerance Strategy
- Per-vertex and per-edge tolerances (`tol_mm`, default `1e-7` mm) are stored explicitly rather than hardcoding global equality; two vertices coincide only if within $\max(\text{tol}_A, \text{tol}_B)$.
- Resource budgets (`MAX_SHELLS`, max poles/knots) enforce bounded allocation during untrusted deserialization.

---

### `CAP-03` — STEP AP203/AP214/AP242 Import, Assembly Placement, AP242 PMI, Units & Validation/Healing

- **Active Surface Covered:** `solidcore_step::{p21, topology, units}`, `solidcore_ops::step_assembly::placed_bodies`, `solidcore_record::step::product`, `solidcore::topology::brep::validation::{check_brep, CheckLevel}`, `solidcore::topology::brep::p2::{create_missing_uv_trim_curves, is_manifold_solid}`, `sc_occ::{STEPControl_Reader, STEPCAFControl_Reader, XCAF*, TDF*, TDocStd*, TransferBRep, Interface_Static, BRepCheck_Analyzer, ShapeFix_Face}`.

#### 1. Geometric / Topological Mathematical Model
- **ISO 10303-21 (Part-21) Lexer, Entity Graph & Assembly DAG:** Parses ASCII Part-21 `HEADER` and `DATA` sections into an arena of `#id -> TypedEntity(keyword, params)`. Resolves product/assembly structure (`SHAPE_DEFINITION_REPRESENTATION`, `PRODUCT_DEFINITION_SHAPE`, `NEXT_ASSEMBLY_USAGE_OCCURRENCE`, `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION`, `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION`, `ITEM_DEFINED_TRANSFORMATION`, `AXIS2_PLACEMENT_3D`, `MAPPED_ITEM`) as a directed acyclic graph (bounded by `MAX_ASSEMBLY_DEPTH`) yielding flattened `(Body, RigidTrsf, ProductMeta, StepEntityId)` occurrences.
- **Unit & Tolerance Context:** Extracts `LENGTH_UNIT`, `PLANE_ANGLE_UNIT`, `SOLID_ANGLE_UNIT`, and `UNCERTAINTY_MEASURE_WITH_UNIT` from `GEOMETRIC_REPRESENTATION_CONTEXT` into an explicit `StepContext { length_scale_to_mm: f64, angle_scale_to_rad: f64, uncertainty_mm: f64 }` (no global `Interface_Static`).
- **B-Rep Extraction & Missing-PCurve Reconstruction:** Maps `MANIFOLD_SOLID_BREP` / `CLOSED_SHELL` / `ADVANCED_FACE` / `FACE_BOUND` / `EDGE_LOOP` / `ORIENTED_EDGE` / `EDGE_CURVE` / `VERTEX_POINT` into `UncheckedBrep`. When a STEP edge provides only a 3D `EDGE_CURVE` (no `PCURVE` on an `ADVANCED_FACE`), reconstructs the 2D UV trim curve by analytical surface inverse parameterization (`Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`) or sampled point-drop + B-spline fit in UV space (`create_missing_uv_trim_curves`), verifying gap $\le \text{MAX\_FIT\_TOLERANCE}$ (`1.0` mm) and recording per-edge gap as `edge.tol_mm`.
- **AP242 PMI & STEP Entity Provenance (`TransferBRep` + `StepText`):** Rather than replicating OCCT's partially-stubbed `XCAFDimTolObjects` tables, Blood directly parses AP242 `GEOMETRIC_TOLERANCE`, `DIMENSIONAL_SIZE`, `DIMENSIONAL_LOCATION`, `DATUM`, `DATUM_FEATURE`, and `DRAUGHTING_CALLOUT` entities from the Part-21 AST and indexes every B-Rep `FaceId`/`EdgeId`/`VertexId` back to its originating `#step_entity_id` (`EntityIdentLabel` / `ShapeResult` map) in one unified pass.
- **Validation & Planar Orientation Healing:**
  - *Topology/Manifoldness (`is_manifold_solid` / `BRepCheck`):* Verifies every edge in a closed shell has exactly two opposite-sense edge uses (one forward, one reversed relative to shell orientation), vertex-edge incidence matches curve endpoints, and UV loops do not self-intersect.
  - *Planar Orientation Fix (`ShapeFix_Face`):* For standalone planar faces (used in `lathe-cam` meridian replay), computes signed UV/3D loop area relative to the face plane normal and flips outer/inner loop winding so outer loop is CCW and holes are CW.

#### 2. Inputs, Outputs & Error Modes
```blood
namespace d2cnc_step_core.reader

@derive(Copy, Default, Eq, Show, std.Json)
pub struct StepContext {
    pub length_scale_to_mm: f64 = 1.0,
    pub angle_scale_to_rad: f64 = 1.0,
    pub uncertainty_mm: f64 = 1e-4,
}

@derive(Eq, Show, std.Json)
pub struct PlacedOccurrence {
    pub node_id: str,
    pub product_name: str,
    pub transform: RigidTrsf,
    pub body_index: u32,
    pub step_entity_id: u64,
}

pub fn parse_step_exchange(bytes: [u8]) -> Result<StepExchange, StepError>
pub fn extract_placed_bodies(
    ex: StepExchange,
    ctx: StepContext,
    move fuel: CancelToken,
) -> Result<(Vec<UncheckedBrep>, Vec<PlacedOccurrence>, StepEntityProvenance), StepError>
pub fn extract_ap242_pmi(ex: StepExchange, prov: StepEntityProvenance) -> Vec<PmiAnnotation>
pub fn fix_planar_face_orientation(face: FaceId, brep: UncheckedBrep) -> Result<UncheckedBrep, CadError>
pub fn validate_brep(
    move raw: UncheckedBrep,
    level: CheckLevel,
    move fuel: CancelToken,
) -> Result<ValidatedBrep, (UncheckedBrep, CheckFailure)>
```
- **Error Modes:** `StepSyntaxError`, `AssemblyDepthExceeded`, `TrimGapExceeded`, `TopologyInvalid(NotManifold | VolumeNegative | VolumeUndecided | OpenShell | SelfIntersectingLoop)`.

#### 3. Topological & Geometric Invariants
- **Euler-Poincaré / Manifoldness:** On closed shells, $\sum \text{edge\_uses}(e) = 2$ with opposite senses; $V - E + F = 2(S - G) + R$ for genus $G$ and $R$ inner rings.
- **3D-to-UV Consistency:** Along every edge $e$, at endpoints and interior stations $t_k \in [t_0, t_1]$, $\|\mathbf{C}_{3D}(t_k) - \mathbf{S}(\mathbf{C}_{2D}(t_k))\| \le \max(\text{edge.tol\_mm}, 10^{-4}\text{ mm})$, and never exceeds `MAX_FIT_TOLERANCE = 1.0` mm.
- **Round-trip Entity Provenance:** Every `FaceId` / `EdgeId` produced from STEP carries a bijective/traceable `step_entity_id` for AP242 GD&T datum/tolerance association.

#### 4. Numerical & Tolerance Strategy
- Cone/cylinder analytic fallback rule (observed in `d2cnc-cad/import.rs`): if a STEP `CONICAL_SURFACE` fails analytic validation (e.g., degenerate apex), retain the exact rational `NurbsSurf` representation while preserving the analytic classification tag for downstream feature recognition.
- Skip super-linear planar-boundary healer when `faces.len() > 512` (`PLANAR_HEAL_MAX_FACES`) if edges already carry valid completed seams.

---

### `CAP-04` — Topology Traversal, Edge Convexity & Analytical Curve/Surface Evaluation

- **Active Surface Covered:** `solidcore_ops::query::Query`, `solidcore::eval::{SurfaceEval, CurveEval}`, `solidcore_convert::{surface, curve}`, `solidcore::surface::face_surface::face_surface`, `solidcore::query::api_queries::face_normal_at_edge`, `sc_occ::{TopExp, BRep_Tool, BRepAdaptor, BRepOffset_Analyse, ChFiDS_TypeOfConcavity, Geom*, Geom2d*, GC_MakeArcOfCircle, BRepLProp_SLProps, GeomLProp_SLProps, GeomLib_IsPlanarSurface, GCPnts_QuasiUniformDeflection, ElSLib}`.

#### 1. Geometric / Topological Mathematical Model
- **Incidence Maps (`TopExp::MapShapesAndAncestors`):** Linear-time $O(|V| + |E| + |F|)$ adjacency CSR tables mapping `EdgeId -> [FaceId]` (up to 2 faces on manifold edges, $>2$ on non-manifold), `VertexId -> [EdgeId]`, and `FaceId -> [EdgeId]` in deterministic index order.
- **Differential Geometry & Cox-de Boor / de Boor Evaluation:**
  - *Analytic surfaces (`ElSLib` / `SurfaceEval`):* Exact closed-form $\mathbf{S}(u, v)$, first partials $\mathbf{S}_u, \mathbf{S}_v$, second partials $\mathbf{S}_{uu}, \mathbf{S}_{uv}, \mathbf{S}_{vv}$, and inverse parameterization $(u, v) = \mathbf{S}^{-1}(\mathbf{p})$ for planes, cylinders, cones, spheres, and tori.
  - *NURBS curves & surfaces:* Rational de Boor / homogeneous Cox-de Boor evaluation $\mathbf{C}(t) = \frac{\sum w_i N_{i,p}(t) \mathbf{P}_i}{\sum w_i N_{i,p}(t)}$ with quotient-rule derivatives $\mathbf{C}', \mathbf{C}''$ and $\mathbf{S}_u, \mathbf{S}_v, \mathbf{S}_{uu}, \mathbf{S}_{uv}, \mathbf{S}_{vv}$.
  - *Curvature (`BRepLProp_SLProps`):* First fundamental form $(E, F, G) = (\mathbf{S}_u\cdot\mathbf{S}_u, \mathbf{S}_u\cdot\mathbf{S}_v, \mathbf{S}_v\cdot\mathbf{S}_v)$, second fundamental form $(L, M, N) = (\mathbf{n}\cdot\mathbf{S}_{uu}, \mathbf{n}\cdot\mathbf{S}_{uv}, \mathbf{n}\cdot\mathbf{S}_{vv})$, Gaussian $K = (LN - M^2)/(EG - F^2)$ and mean $H = (EN - 2FM + GL) / (2(EG - F^2))$ curvatures, and principal curvatures/directions $\kappa_1, \kappa_2 = H \pm \sqrt{\max(0, H^2 - K)}$.
- **Edge Dihedral Convexity (`BRepOffset_Analyse`):** Given manifold edge $e$ shared by faces $F_1, F_2$ with oriented outward surface normals $\mathbf{n}_1, \mathbf{n}_2$ and oriented edge tangent $\hat{\mathbf{t}}_e$ (following $F_1$'s boundary sense):
  - Compute the dihedral cross-alignment $\sigma = (\mathbf{n}_1 \times \mathbf{n}_2) \cdot \hat{\mathbf{t}}_e$ and angle $\theta = \text{atan2}(\|\mathbf{n}_1 \times \mathbf{n}_2\|, \mathbf{n}_1 \cdot \mathbf{n}_2)$.
  - If $\theta \le \text{TANGENT\_ANGLE\_RAD}$ (`1e-3` rad) and $\mathbf{n}_1 \cdot \mathbf{n}_2 > 0$: `Tangential`.
  - If $\sigma > 0$: `Convex` (material lies on interior side $< 180^\circ$); if $\sigma < 0$: `Concave` (material reflex $> 180^\circ$). Sampled across interior edge parameter intervals to detect mixed-convexity edges (`ListOfInterval`).
- **Quasi-Uniform Deflection Discretization (`GCPnts`):** Recursive midpoint bisection of curve $C(t)$ on $[t_0, t_1]$ until chord sagitta $\delta = \|C(\frac{t_a+t_b}{2}) - \frac{C(t_a)+C(t_b)}{2}\| \le \delta_{\max}$ and angular turn $\le \alpha_{\max}$.
- **3-Point Circle Arc (`GC_MakeArcOfCircle`):** Exact circumcircle center/frame from three non-collinear 3D points $(\mathbf{p}_0, \mathbf{p}_1, \mathbf{p}_2)$ via perpendicular bisector intersection in the triangle plane.

#### 2. Inputs, Outputs & Error Modes
```blood
namespace d2cnc_brep_core.eval

@derive(Copy, Eq, Show, std.Json)
pub struct SurfaceProps {
    pub point: Vec3,
    pub du: Vec3,
    pub dv: Vec3,
    pub normal: Vec3,
    pub k_min: f64,
    pub k_max: f64,
    pub normal_defined: bool,
}

@derive(Copy, Eq, Hash, Show, std.Json)
pub enum EdgeConvexity { Convex, Concave, Tangential, FreeBound, Mixed }

pub fn eval_surface_d2(surf: SurfaceGeom, u: f64, v: f64) -> Result<SurfaceProps, CadError>
pub fn eval_curve_d2(curve: Curve3Geom, t: f64) -> Result<(Vec3, Vec3, Vec3), CadError>
pub fn classify_edge_convexity(brep: ValidatedBrep, edge: EdgeId, tol_rad: f64) -> Vec<(f64, f64, EdgeConvexity)>
pub fn is_planar_surface(surf: SurfaceGeom, tol_mm: f64) -> Option<Frame3>
pub fn discretize_curve_deflection(curve: Curve3Geom, t0: f64, t1: f64, deflection_mm: f64) -> Vec<(f64, Vec3)>
```

#### 3. Topological & Geometric Invariants
- Surface normals returned by `face_normal` always incorporate `FaceRow.forward` orientation flip so normals point *outward* from material solid.
- `eval_surface_d2` checks $\|\mathbf{S}_u \times \mathbf{S}_v\| > 10^{-12}$; at singular poles (e.g., sphere poles or degenerate cone apex), falls back to L'Hôpital limit or sets `normal_defined = false`.
- `classify_edge_convexity` agrees across both adjacent faces' edge-use senses (reversing $\hat{\mathbf{t}}_e$ when comparing from $F_2$).

#### 4. Numerical & Tolerance Strategy
- B-spline knot span lookup uses binary search clamped at $[u_{\min}, u_{\max}]$ with multiplicity-safe zero-denominator guard (`0.0 / 0.0 -> 0.0` in Cox-de Boor).
- `GeomLib_IsPlanarSurface` checks control-pole coplanarity (max orthogonal distance from best-fit plane $\le \text{tol\_mm}$) for NURBS surfaces and closed-form check for `Plane`/`Extrusion` of lines.
- `TANGENT_ANGLE_RAD = 1e-3` rad matches `d2cnc-classifier/src/edge_convexity.rs` verbatim.

---

### `CAP-05` — Bounding Boxes, Mass/Volume/Area Integration & Face-Pair Feature Queries

- **Active Surface Covered:** `solidcore::mass::integrator::properties::{face_area, region_material, no_unsure_region}`, `solidcore::mass::enclosure::{volume_sign, VolumeSign}`, `solidcore_ops::measure::{MassPropertiesEstimate, MembersClosest, PointClass}`, `solidcore_ops::face_pair::{facing_planes, facing_cylinders, CylinderFace, OutwardPlane}`, `sc_occ::{Bnd_Box, BRepBndLib, GProp_GProps, BRepGProp}`.

#### 1. Geometric / Topological Mathematical Model
- **Tight Bounding Boxes (`Bnd_Box` / `AddOptimal`):**
  - *Coarse (`Add`):* NURBS convex-hull property of control poles + analytic extrema.
  - *Tight (`AddOptimal`):* Evaluates trim loop extreme points + interior surface stationary points where $\partial S_i / \partial u = 0, \partial S_i / \partial v = 0$ ($i \in \{x, y, z\}$) via analytic formulas (circle/cylinder/cone/sphere/torus critical angles) or Newton/subdivision roots on NURBS faces.
- **Divergence-Theorem Mass Properties (`GProp_GProps`):** Over a closed solid $\Omega$ bounded by oriented faces $\partial \Omega = \bigcup F_k$, volume, centroid, and inertia tensor reduce to 2D surface integrals over trimmed UV domains:
  $$V = \frac{1}{3} \sum_k \iint_{F_k} (\mathbf{r} \cdot \hat{\mathbf{n}}) \, dA, \quad \bar{\mathbf{r}} V = \frac{1}{4} \sum_k \iint_{F_k} \mathbf{r}(\mathbf{r} \cdot \hat{\mathbf{n}}) \, dA, \quad I = \sum_k \iint_{F_k} \frac{1}{5}\big(\|\mathbf{r}\|^2 I_3 - \mathbf{r}\otimes\mathbf{r}\big)(\mathbf{r}\cdot\hat{\mathbf{n}})\,dA$$
  where $dA = \|\mathbf{S}_u \times \mathbf{S}_v\| \, du \, dv$ and $\mathbf{r} = \mathbf{S}(u,v) - \mathbf{p}_0$ (shifted to the bounding-box center $\mathbf{p}_0$ to prevent catastrophic cancellation far from the origin!). Each trimmed UV face is decomposed into monotone/quadrilateral or constrained-UV triangles mapped via Duffy/Gauss-Legendre quadrature (exact up to degree $2m-1$; adaptive subdivision when curvature or error estimate exceeds `eps`).
- **Thin-Solid Enclosure (`volume_sign`):** When $|V| \le 100 \cdot \epsilon \cdot V_{\text{bbox}}$, signed divergence integration can be dominated by numerical noise; `volume_sign` casts deterministic rays / computes solid angle winding $\frac{1}{4\pi}\iint_{\partial\Omega} \frac{(\mathbf{r}\cdot\hat{\mathbf{n}})}{\|\mathbf{r}\|^3} dA$ from interior witness points to decide `Positive`, `Negative`, or `Undecided`.
- **Sheet-Metal Face-Pair Feature Queries (`facing_planes`, `facing_cylinders`):**
  - `facing_planes(p_a, p_b)`: Checks anti-parallelism $\hat{\mathbf{n}}_a \cdot \hat{\mathbf{n}}_b \le -0.99$ and signed outward separation $t = (\mathbf{p}_a - \mathbf{p}_b) \cdot \hat{\mathbf{n}}_a > 0$; returns thickness $t$, mid-plane point $\frac{1}{2}(\mathbf{p}_a + \mathbf{p}_b)$ projected onto the normal ray, and `toward_first = n_a`.
  - `facing_cylinders(c_a, c_b)`: Checks coaxiality ($|\hat{\mathbf{a}}_a \cdot \hat{\mathbf{a}}_b| \ge 0.995$ and transverse axis offset $\le 0.25$ mm) and opposing material sides (`material_toward_axis` opposite: outer bend radius $R_{\text{ext}}$ vs inner bend radius $R_{\text{int}}$ with $R_{\text{ext}} > R_{\text{int}}$), returning bend thickness $R_{\text{ext}} - R_{\text{int}}$ and concentric bend axis.

#### 2. Inputs, Outputs & Error Modes
```blood
namespace d2cnc_brep_core.measure

@derive(Copy, Eq, Show, std.Json)
pub struct MassProperties {
    pub volume_mm3: f64,
    pub area_mm2: f64,
    pub centroid_mm: Vec3,
    pub inertia_tensor: [[f64; 3]; 3],
    pub principal_moments: [f64; 3],
    pub principal_axes: [Vec3; 3],
}

@derive(Copy, Eq, Hash, Show, std.Json)
pub enum VolumeSign { Positive, Negative, Undecided }

pub fn compute_bbox(brep: ValidatedBrep, tight: bool) -> Result<BBox3, CadError>
pub fn compute_mass_properties(brep: ValidatedBrep, rel_eps: f64) -> Result<MassProperties, CadError>
pub fn compute_face_area(brep: ValidatedBrep, face: FaceId) -> Result<f64, CadError>
pub fn check_volume_sign(brep: ValidatedBrep, move fuel: CancelToken) -> Result<VolumeSign, CadError>
pub fn query_facing_planes(a: OutwardPlane, b: OutwardPlane) -> Option<FacingPlanePair>
pub fn query_facing_cylinders(a: CylinderFace, b: CylinderFace) -> Option<FacingCylinderPair>
```

#### 3. Topological & Geometric Invariants
- Coordinate shift invariance: shifting $\mathbf{S}(u, v)$ by $\mathbf{p}_0$ leaves $V$ and centered inertia tensor invariant up to IEEE-754 rounding.
- Valid closed outward-facing solid: $V > 0$, $A > 0$, `VolumeSign::Positive`, and inertia tensor is positive semi-definite ($I_1, I_2, I_3 \ge 0$, triangle inequality $I_a + I_b \ge I_c$).

#### 4. Numerical & Tolerance Strategy
- Closed-form analytic formulas for full/partial boxes, cylinders, cones, spheres, and planar polygons act as $O(1)$ fast paths before general Gauss-Legendre UV integration.
- Adaptive Gauss-Legendre rule (order 7/15 Gauss-Kronrod on triangle UV domains) refines until $|\text{err}| \le \text{rel\_eps} \cdot |V|$ (supporting `VolumeProperties_eps`).
- Shewchuk summation (`two_sum` / compensated Kahan-Neumaier accumulation) across faces avoids drift on assemblies with $>10{,}000$ small facets.

---

### `CAP-06` — Point/Ray Classification, UV Trimming, Projection & Extrema

- **Active Surface Covered:** `solidcore::query::face_line_hits`, `solidcore_ops::pcurve::{TrimFace, Trims, folded_pcurve}`, `solidcore::surface::surface::p5::DropPointOptions`, `sc_occ::{IntCurvesFace_ShapeIntersector, BRepExtrema_DistShapeShape, BRepClass_FaceClassifier, BRepClass3d_SolidClassifier, BRepTopAdaptor_FClass2d, Geom2dAPI_InterCurveCurve, GeomAPI_ProjectPointOnSurf, BRepLib::{BuildPCurveForEdgeOnPlane, OrientClosedSolid}, BRepTools::{OuterWire, UVBounds}}`.

#### 1. Geometric / Topological Mathematical Model
- **2D UV Point-in-Face (`FClass2d` / `BRepClass_FaceClassifier`):** Given query $(u, v) \in \mathbb{R}^2$ (wrapped modulo $2\pi$ along periodic U/V directions for cylinders/cones/spheres/tori):
  - Evaluates minimum distance to all UV trim loops; if $d \le \text{tol}_{\text{uv}}$, classifies as `On`.
  - Otherwise casts a horizontal ray $+u$ and counts signed crossings across UV trim segments (analytic line/circle roots + Bézier/B-spline subdivision clipping) using exact `orient2d` tie-breaking at segment endpoints (perturbation by $+0^+$ in $v$ so ray hits through vertices are never double-counted or missed). Odd crossings $\implies$ `In`; even $\implies$ `Out`.
- **UV Drop-Point & Curve Projection (`DropPointOptions` / `ProjectPointOnSurf` / `folded_pcurve`):** Minimizes $f(u, v) = \frac{1}{2}\|\mathbf{S}(u, v) - \mathbf{p}\|^2$ via multi-start grid/quadtree seeding over $[u_{\min}, u_{\max}] \times [v_{\min}, v_{\max}]$ followed by damped Gauss-Newton / Levenberg-Marquardt:
  $$J^T J \, \Delta\mathbf{u} = -J^T (\mathbf{S} - \mathbf{p}), \quad J = [\mathbf{S}_u \; \mathbf{S}_v]$$
  clamped to domain bounds (with periodic seam wrapping). `folded_pcurve` lifts a 3D edge curve onto a surface by sampling stations, unwrapping periodic jumps (e.g., $\pm 2\pi$ seam crossings), and interpolating/fitting a $C^1$ `Curve2Geom::Nurbs2`.
- **Ray-Face & 3D Solid Classification (`IntCurvesFace` / `BRepClass3d`):**
  - *Ray-face:* Solves $\mathbf{S}(u, v) - (\mathbf{o} + t\hat{\mathbf{d}}) = \mathbf{0}$ by BVH culling against face AABBs, analytic ray-quadric roots (linear/quadratic for plane/cylinder/cone/sphere, quartic/Newton for torus), and subdivision-seeded 3-variable Newton for NURBS, filtering roots by $t \ge 0$ and `FClass2d(u, v) != Out`.
  - *Solid classification:* Casts 3 non-coplanar deterministic rays (or selects a ray avoiding all face boundaries/edges by margin) and takes parity of transverse crossings (or solid-angle sign), returning `Inside`, `OnBoundary`, or `Outside`.
- **Shape-Shape Extrema (`BRepExtrema_DistShapeShape`):** Dual-BVH branch-and-bound over faces/edges/vertices with lower-bound distance pruning, analytic pair solvers (point-plane, line-line, line-cylinder, circle-circle) and constrained Newton optimization on boundary-trimmed UV pairs.

#### 2. Inputs, Outputs & Error Modes
```blood
namespace d2cnc_brep_core.query

@derive(Copy, Eq, Hash, Show, std.Json)
pub enum PointClass { Inside, OnBoundary, Outside }

@derive(Copy, Eq, Show, std.Json)
pub struct RayFaceHit {
    pub face: FaceId,
    pub t: f64,
    pub uv: (f64, f64),
    pub point: Vec3,
    pub normal: Vec3,
}

@derive(Copy, Eq, Show, std.Json)
pub struct ExtremaResult {
    pub distance_mm: f64,
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub entity_a: TopoEntityRef,
    pub entity_b: TopoEntityRef,
}

pub fn classify_uv_in_face(brep: ValidatedBrep, face: FaceId, uv: (f64, f64), tol: f64) -> PointClass
pub fn drop_point_on_surface(surf: SurfaceGeom, p: Vec3, domain: UvBox, move fuel: CancelToken) -> Result<Option<(f64, f64, f64)>, CadError>
pub fn ray_intersect_faces(brep: ValidatedBrep, origin: Vec3, dir: Vec3, move fuel: CancelToken) -> Result<Vec<RayFaceHit>, CadError>
pub fn classify_point_in_solid(brep: ValidatedBrep, p: Vec3, tol: f64, move fuel: CancelToken) -> Result<PointClass, CadError>
pub fn closest_distance_shapes(a: ValidatedBrep, b: ValidatedBrep, move fuel: CancelToken) -> Result<ExtremaResult, CadError>
```

#### 3. Topological & Geometric Invariants
- Ray parity invariance: for any point $\mathbf{p}$ strictly off $\partial\Omega$, all non-grazing ray directions must agree on `Inside` vs. `Outside`.
- Periodic parameter continuity: `folded_pcurve` across a seam ($u = 0 \equiv 2\pi$) never jumps by $2\pi$ inside a single curve segment.
- Extrema symmetry: $\text{dist}(A, B) = \text{dist}(B, A)$ and $d = \|\mathbf{p}_A - \mathbf{p}_B\|$ with $\mathbf{p}_A \in A, \mathbf{p}_B \in B$.

#### 4. Numerical & Tolerance Strategy
- Boundary tolerance priority: a point within $\text{tol}$ of any vertex/edge/face is immediately classified `OnBoundary` before ray casting, avoiding singular grazing-ray pathologies.
- Multi-ray consensus (`3` orthogonal/golden-ratio directions) if a candidate ray grazes a silhouette or hits an edge within $10^{-6}$ mm.
- `CancelToken` bounds total NURBS Newton/subdivision iterations (matching `TRIM_FUEL = 500_000` in `d2cnc-cad/src/solidcore_backend/trims.rs`).

---

### `CAP-07` — Tessellation & Mesh Extraction

- **Active Surface Covered:** `solidcore_tess::{plan, Mesh, MeshTolerance, TessPlan}`, `d2cnc_mfg_model::tier0::tess_bvh`, `sc_occ::{BRepMesh_IncrementalMesh, BRep_Tool::{Triangulation, PolygonOnTriangulation}, Poly_Triangulation, breptools::Clean}`.

#### 1. Geometric / Topological Mathematical Model
- **Two-Phase Certified Tessellation (`TessPlan` -> `Mesh`):**
  1. *Edge Discretization (Watertight Boundary Contract):* Every topological `EdgeId` is sampled **once** in 3D according to `linear_deflection_mm` ($\delta$) and `angular_deflection_rad` ($\theta$). Both adjacent faces share the exact same discretized polyline node IDs along their shared boundary edges (`PolygonOnTriangulation`), guaranteeing watertight edge stitching with zero T-junctions or boundary cracks.
  2. *UV Domain Constrained Triangulation:* Each face's shared boundary polylines are mapped via `Curve2Geom` pcurves into normalized UV space, supplemented by an interior structured/adaptive grid respecting surface curvature ($\kappa_{\max}$), and triangulated via constrained Delaunay / ear-clipping using Shewchuk `robust_pred.orient2d` and `incircle`.
  3. *Adaptive 3D Sagitta Refinement:* Interior triangles whose 3D centroid or edge midpoints deviate from $\mathbf{S}(u, v)$ by more than `linear_deflection_mm` are bisected by longest-edge refinement (up to max depth), and vertices are evaluated onto $\mathbf{S}(u, v)$ with exact analytical/NURBS surface normals.
- **Face-Indexed `Bvh3D`:** Triangles are emitted contiguously grouped by `FaceId` (`face_triangle_ranges: Vec<TriangleRange>`), enabling $O(\log N)$ ray hits (`BvhHit`) and nearest-surface proximity (`ProximityQueryResult`) with exact `FaceId` attribution in `d2cnc-mfg-model`.

#### 2. Inputs, Outputs & Error Modes
```blood
namespace d2cnc_tess_core.mesh

@derive(Copy, Eq, Show, std.Json)
pub struct MeshTolerance {
    pub linear_deflection_mm: f64,
    pub angular_deflection_rad: f64,
    pub relative: bool = false,
}

@derive(Eq, Show, std.Json)
pub struct MeshOutput {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
    pub tri_face: Vec<FaceId>,
    pub face_triangle_ranges: Vec<TriangleRange>,
    pub edge_polylines: Vec<(EdgeId, Vec<u32>)>,
}

pub linear struct UncheckedTessPlan { /* planned edge & face UV grids */ }
pub struct CertifiedMesh { pub mesh: MeshOutput }

pub fn plan_tessellation(brep: ValidatedBrep, tol: MeshTolerance, body_diag_mm: f64) -> Result<UncheckedTessPlan, CadError>
pub fn evaluate_tessellation(move plan: UncheckedTessPlan, move fuel: CancelToken) -> Result<CertifiedMesh, CadError>
pub fn build_bvh3d(mesh: CertifiedMesh) -> Bvh3D
```
- **Error Modes:** `DegenerateGeometry("self-intersecting UV loop prevents triangulation")`, `TopologyInvalid("unmeshed faces remaining")`, `FuelExhausted`.

#### 3. Topological & Geometric Invariants
- **Watertightness on Closed Solids:** Every shared manifold edge's triangles along $F_1$ and $F_2$ share identical boundary vertex indices in opposite winding order; `MeshOutput` has zero unmatched boundary half-edges on closed manifold solids.
- **Triangle Orientation:** Every triangle $(v_0, v_1, v_2)$ on face $F$ satisfies $((v_1 - v_0) \times (v_2 - v_0)) \cdot \hat{\mathbf{n}}_F \ge 0$ (non-inverted winding).
- **Zero Unmeshed Faces:** `evaluate_tessellation` refuses if any non-degenerate face produces 0 triangles.

#### 4. Numerical & Tolerance Strategy
- Display vs. precision tiers: display mesh uses `max(size * 0.002, 0.01)` mm; CAM collision/BVH uses fine chord tolerances (`0.005`–`0.05` mm) clamped so minimum edge step $\ge 10^{-5}$ mm prevents runaway subdivision on tiny fillets.
- UV triangles are scaled by metric tensor diagonal $(\|\mathbf{S}_u\|, \|\mathbf{S}_v\|)$ before Delaunay `incircle` checks so high-aspect-ratio parametric domains (e.g., long thin cylinders $u \in [0, 2\pi], v \in [0, 500]$) produce well-shaped 3D triangles.

---

### `CAP-08` — 3D Primitive Construction, Sweeps, Lofts & Revolves

- **Active Surface Covered:** `solidcore_ops::{make_box, make_cone, make_cylinder, prism::extrude_planar_regions, sweep::*, trim::remove_faces}`, `sc_occ::BRepPrimAPI::{MakeBox, MakeCylinder, MakeCone, MakeRevol, MakePrism}`, `BRepBuilderAPI::{MakeVertex, MakeEdge, MakeWire, MakePolygon, MakeFace, MakeSolid, Sewing}`, `BRepOffsetAPI::{MakePipeShell, ThruSections}`.

#### 1. Geometric / Topological Mathematical Model
- **Analytic Primitives (`MakeBox`, `MakeCylinder`, `MakeCone`):** Direct exact B-Rep construction with analytical frames, closed seam edges on periodic revolution surfaces ($u = 0 \equiv 2\pi$ with two opposite `EdgeUse`s on the seam edge), and outward face orientations.
- **Planar Face (`MakeFace` from Outer + Hole Wires):** Validates wire closure and coplanarity within tolerance; constructs `SurfaceGeom::Plane` aligned so outer wire is CCW in UV and inner wires are CW.
- **Linear Prism & Revolution (`MakePrism`, `MakeRevol`):**
  - *Prism:* Sweeps a planar face along vector $\mathbf{v}$ ($|\mathbf{v}\| > 0$): translates cap face (`+v`), flips base face (`-v` normal), and extrudes each boundary edge into an analytic side surface (`Line -> Plane`, `Circle -> Cylinder`, `Spline -> Extrusion`).
  - *Revol:* Revolves planar/2D profile around axis $(\mathbf{p}_0, \hat{\mathbf{a}})$ by angle $\Delta\theta \in (0, 2\pi]$ (must not cross axis: $r \ge 0$ everywhere on profile): line segments parallel to axis $\to$ `Cylinder`; oblique $\to$ `Cone`; perpendicular $\to$ `Plane`; circular arc $\to$ `Torus`/`Sphere`; general $\to$ `Revolution` / rational NURBS. For $\Delta\theta = 2\pi$, merges start/end cap vertices into closed seam loops.
- **Helical / Rail Pipe Shell (`MakePipeShell` with `SetModeBinormal`):** Given spine curve $\mathbf{C}(s)$ (e.g., 2D helical line on `Geom_CylindricalSurface` built via `MakeEdge::from_curve2d_surface`) and closed profile wire $W_0$:
  - Sweeps profile along $\mathbf{C}(s)$ using **corrected Frenet / fixed-binormal frame** (`SetModeBinormal(&z_dir)`: $\hat{\mathbf{b}} = \hat{\mathbf{z}}$, $\hat{\mathbf{t}} = \mathbf{C}'/\|\mathbf{C}'\|$, $\hat{\mathbf{n}} = \hat{\mathbf{b}} \times \hat{\mathbf{t}}$) so the lathe/thread insert profile never twists unexpectedly around a helix!
  - Constructs ruled/NURBS tensor-product sweep surfaces $\mathbf{S}(s, v) = \mathbf{C}(s) + x(v)\hat{\mathbf{n}}(s) + y(v)\hat{\mathbf{b}}(s)$ with exact C1/G1 corner continuity and optional planar end-caps (`MakeSolid`).
- **Multi-Section Loft (`ThruSections`):** Given ordered sequence of compatible closed cross-section wires $W_0, \dots, W_k$ (e.g., rotated/translated thread-tool polygon stations in `d2cnc-lathe-cam/src/thread_sweep.rs`):
  - Aligns vertex correspondence across sections (same vertex count or knot-refinement), interpolates loft surfaces (ruled $p=1$ when `is_ruled == true`, or cubic B-spline skinning $p=3$ across sections), and caps $W_0, W_k$ with planar faces to form a watertight solid.
- **Sewing (`Sewing` / `MakeSolid`):** Merges coincident vertices and free edges within `stitch_tol_mm` across a set of open faces to close a `Shell` into a `Solid`.

#### 2. Inputs, Outputs & Error Modes
```blood
namespace d2cnc_brep_core.build

pub fn make_box(frame: Frame3, dx: f64, dy: f64, dz: f64) -> Result<UncheckedBrep, CadError>
pub fn make_cylinder(frame: Frame3, radius: f64, height: f64, angle_rad: f64) -> Result<UncheckedBrep, CadError>
pub fn make_cone(frame: Frame3, r1: f64, r2: f64, height: f64, angle_rad: f64) -> Result<UncheckedBrep, CadError>
pub fn make_planar_face(plane: Frame3, outer: WireRef, holes: [WireRef]) -> Result<UncheckedBrep, CadError>
pub fn make_prism(base: ValidatedBrep, vec: Vec3) -> Result<UncheckedBrep, CadError>
pub fn make_revol(profile: ValidatedBrep, axis_origin: Vec3, axis_dir: Vec3, angle_rad: f64) -> Result<UncheckedBrep, CadError>
pub fn make_pipe_shell(spine: WireRef, profile: WireRef, binormal: Option<Vec3>, solid: bool, tol_mm: f64) -> Result<UncheckedBrep, CadError>
pub fn make_thru_sections(wires: [WireRef], is_solid: bool, is_ruled: bool, tol_mm: f64) -> Result<UncheckedBrep, CadError>
pub fn sew_faces(faces: [ValidatedBrep], tol_mm: f64) -> Result<UncheckedBrep, CadError>
```
- **Error Modes:** `DegenerateGeometry("zero dimension / profile crosses revolution axis")`, `SweepSelfIntersection("pipe radius exceeds spine curvature radius")`, `TopologyInvalid("open shell cannot form solid")`.

#### 3. Topological & Geometric Invariants
- Every generated solid passes `validate_brep(..., Level0)` with `VolumeSign::Positive` and closed manifold seam edges.
- `MakePipeShell` enforces curvature-radius guard ($R_{\text{spine}} > \text{profile\_extent}$) or splits into non-self-intersecting segments; `MakeRevol` rejects profiles with signed radius $\le 0$ (`thread_sweep.rs` axis-crossing check).

#### 4. Numerical & Tolerance Strategy
- `ThruSections` in `thread_sweep.rs` uses `tol_mm = 1e-7`; helical `MakePipeShell` uses `tol_mm` from caller (`1e-4`–`1e-6` mm) with angular span subdivision so NURBS sweep approximation error stays below `curve_approx_tol_mm` (`0.05` mm).
- Vertex welding in `sew_faces` uses deterministic spatial grid hashing at `2 * tol_mm` with exact Euclidean distance verification.

---

### `CAP-09` — 3D/2D Booleans, Planar Sections, Defeaturing (Patch-Rim Removal) & Domain Unification

- **Active Surface Covered:** `solidcore_ops::boolean::{boolean, boolean2d, union_all, BooleanOp}`, `solidcore_ops::stitch::{self, merge_faces}`, `solidcore::topology::brep::planar_section::{create_planar_section_curves, PlanarSectionOptions, SectionOutputs}`, `solidcore::blend::feature_executive::{remove_patch_rims, FeatureExecutive, RebuildBrepType}`, `sc_occ::BRepAlgoAPI::{Fuse, Cut, Common, Section, Defeaturing}`, `sc_occ::BOPAlgo::{PaveFiller, CheckerSI}`, `sc_occ::ShapeUpgrade_UnifySameDomain`.

#### 1. Geometric / Topological Mathematical Model
- **Surface-Surface Intersection (`SSI`):** Given two candidate faces $(F_A, F_B)$ with overlapping AABBs:
  - *Analytic-Analytic Closed Form:* Plane-Plane (3D line), Plane-Cylinder (line pair, circle, or ellipse), Plane-Cone (conic section), Plane-Sphere (circle), Cylinder-Cylinder (parallel lines, circles, or degree-4 Viviani/quartic curve).
  - *General Curved / NURBS SSI:* Dual-quadtree surface subdivision + marching along tangent $\hat{\mathbf{t}} = (\hat{\mathbf{n}}_A \times \hat{\mathbf{n}}_B) / \|\hat{\mathbf{n}}_A \times \hat{\mathbf{n}}_B\|$ with corrector projection onto $\mathbf{S}_A(u_A, v_A) - \mathbf{S}_B(u_B, v_B) = \mathbf{0}$ (4-parameter Newton-Raphson constrained along arc-length step), handling tangential kiss/overlap faces explicitly.
- **3D Boolean Pipeline (`Fuse`, `Cut`, `Common`):**
  1. *Pave Filling (`PaveFiller`):* Computes vertex-vertex, vertex-edge, vertex-face, edge-edge, edge-face, and face-face intersections, splitting existing 3D edges and 2D UV pcurves at intersection parameters (`paves`) within combined tolerances.
  2. *Face Splitting:* Inserts SSI intersection curves (trimmed to both faces' UV loops) into each face's planar UV graph, decomposing every intersected face into non-overlapping sub-faces.
  3. *Inside/Outside/Coplanar Classification:* Classifies an interior witness point on each sub-face against the opposite solid (`CAP-06` `PointClass` + normal dot-product sign for coplanar `Same`/`Opposite` overlapping sub-faces).
  4. *Boolean Selection & Stitching:*
     - `Fuse` ($A \cup B$): Keep $A_{\text{out}}, B_{\text{out}}$, and one copy of coplanar `Same` faces.
     - `Cut` ($A \setminus B$): Keep $A_{\text{out}}$, flip $B_{\text{in}}$, and keep coplanar `Opposite` faces.
     - `Common` ($A \cap B$): Keep $A_{\text{in}}, B_{\text{in}}$, and coplanar `Same` faces.
     Sew surviving faces along split edges and validate Euler/manifold invariants.
- **2D Booleans (`boolean2d`):** Delegates planar/2D contour booleans directly to the `clearnc_core.exact_geom2d` 1 µm exact sweep-line / Vatti clipper algorithm (or exact rational 2D segment arrangement for sub-micron profiles).
- **Planar Sectioning (`BRepAlgoAPI_Section` / `create_planar_section_curves`):** Computes exact intersection curves between a target solid and a cutting plane $\Pi = (\mathbf{p}_0, \hat{\mathbf{n}})$, chaining curves across shared topological edges into ordered open/closed 2D polylines/curves in plane coordinates (crucial for lathe axial meridian extraction & comparison in `geometry_service.rs`).
- **Defeaturing / Patch-Rim Removal (`BRepAlgoAPI_Defeaturing` / `remove_patch_rims`):** Given a solid and a subset of faces $\mathcal{R}$ to remove (e.g., milled pockets, keyways, or chamfers on a turned part in `d2cnc-lathe-cam/src/v1_engine/part_01.rs`):
  1. Identify the boundary rim loops $\partial\mathcal{R}$ separating removed faces $\mathcal{R}$ from kept neighbor faces $\mathcal{K}$.
  2. Extend neighboring analytic/NURBS surfaces in $\mathcal{K}$ across the void, re-intersect adjacent neighbor pairs via `SSI` to recover replacement intersection edges/vertices, and re-trim $\mathcal{K}$ faces to close the gap cleanly without changing unaffected faces.
- **Domain Unification (`ShapeUpgrade_UnifySameDomain` / `merge_faces`):** Identifies adjacent faces sharing an edge that lie on the **same canonical surface** (coplanar planes with aligned normals, coaxial equal-radius cylinders/cones/spheres/tori) within `ang_tol` and `lin_tol`, removes the redundant interior seam edge, merges their outer/hole UV loops, and merges collinear/co-circular contiguous edges—recording a `ShapeHistory` (`Modified`/`Deleted`) map so downstream CAM preserves `source_face_ids` provenance.

#### 2. Inputs, Outputs & Error Modes
```blood
namespace d2cnc_brep_core.ops

@derive(Copy, Eq, Hash, Show, std.Json)
pub enum BooleanOp { Fuse, Cut, Common }

@derive(Eq, Show, std.Json)
pub struct ShapeHistory {
    pub modified: Vec<(FaceId, Vec<FaceId>)>,
    pub deleted: Vec<FaceId>,
}

pub fn boolean_3d(a: ValidatedBrep, b: ValidatedBrep, op: BooleanOp, move fuel: CancelToken) -> Result<UncheckedBrep, CadError>
pub fn section_plane(solid: ValidatedBrep, plane: Frame3, move fuel: CancelToken) -> Result<Vec<SectionLoop2D>, CadError>
pub fn defeature_faces(solid: ValidatedBrep, remove: [FaceId], move fuel: CancelToken) -> Result<(UncheckedBrep, ShapeHistory), CadError>
pub fn unify_same_domain(solid: ValidatedBrep, unify_edges: bool, unify_faces: bool, lin_tol: f64, ang_tol: f64) -> Result<(UncheckedBrep, ShapeHistory), CadError>
```
- **Error Modes:** `BooleanEmptyOrDivergent`, `TopologyInvalid("non-manifold intersection curve")`, `UnsupportedFeature("defeature neighbor surfaces do not close void")`, `FuelExhausted`.

#### 3. Topological & Geometric Invariants
- **Boolean Closure:** If $A$ and $B$ are closed manifold solids, `Fuse`, `Cut`, and `Common` produce either an empty body or closed manifold solid(s) satisfying $V(A \cup B) + V(A \cap B) = V(A) + V(B)$ within tolerance.
- **History Provenance:** Every face in the output of `unify_same_domain` and `defeature_faces` traces deterministically to its contributing input `FaceId`s via `ShapeHistory`.

#### 4. Numerical & Tolerance Strategy
- Enforces `d2cnc-lathe-cam/src/geometry_service.rs` `ACCEPTANCE_BUDGETS` during CAM verification: `boolean_residual_volume_frac <= 1e-4`, `boolean_residual_max_component_extent_mm <= 0.25`, `boolean_empty_volume_mm3 <= 1e-3`, `section_to_profile_tol_mm <= 0.05`.
- Coplanar / tangent boolean degeneracy guard: uses Shewchuk `orient3d` for vertex-plane sidedness and adaptive tolerance escalation capped at $10^{-3}$ mm before refusing.
- Small sliver cleanup: post-boolean/unify removes faces with area $< 10^{-10}\text{ mm}^2$ or edges shorter than `tol_mm` by vertex collapse when topologically safe.

---

### `CAP-10` — STEP AP203/AP214 Export & As-Made Part Serialization

- **Active Surface Covered:** `solidcore_step::write::product::{self, products, bodies, ExportBody, ExportProduct, Header, Colour}`, `sc_occ::STEPControl::{STEPControl_Writer, STEPControl_AsIs}`.

#### 1. Geometric / Topological Mathematical Model
- **Canonical Entity-Graph Serialization (ISO 10303-21):** Converts a `ValidatedBrep` (or list of `ExportBody` / `ExportProduct` with optional RGB/opacity `Colour`, layer, and `Header`) into a deterministic AP214 (`AUTOMOTIVE_DESIGN`) / AP203 Part-21 ASCII byte stream:
  - Emits shared geometric context (`GEOMETRIC_REPRESENTATION_CONTEXT` in millimeters & radians, `UNCERTAINTY_MEASURE_WITH_UNIT`).
  - Deduplicates identical `CARTESIAN_POINT` and `DIRECTION` entities by exact quantized coordinates (preserving topological sharing of vertices and edge endpoints).
  - Emits `MANIFOLD_SOLID_BREP` -> `CLOSED_SHELL` -> `ADVANCED_FACE` (with `PLANE`, `CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`, `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`, or `B_SPLINE_SURFACE_WITH_KNOTS`) -> `FACE_OUTER_BOUND`/`FACE_BOUND` -> `EDGE_LOOP` -> `ORIENTED_EDGE` -> `EDGE_CURVE` (`LINE`, `CIRCLE`, `ELLIPSE`, `B_SPLINE_CURVE_WITH_KNOTS`) -> `VERTEX_POINT`.
  - Attaches optional `STYLED_ITEM` / `COLOUR_RGB` / `PRESENTATION_LAYER_ASSIGNMENT` for CAD viewer display parity (`d2cnc-cad` export).

#### 2. Inputs, Outputs & Error Modes
```blood
namespace d2cnc_step_core.writer

@derive(Eq, Show, std.Json)
pub struct ExportHeader {
    pub file_name: str,
    pub originating_system: str,
    pub schema: StepSchema, // AP203 | AP214
}

@derive(Eq, Show, std.Json)
pub struct ExportBody {
    pub name: str,
    pub brep: ValidatedBrep,
    pub color_rgba: Option<[f64; 4]>,
    pub layer: str,
}

pub fn export_step_bytes(bodies: [ExportBody], header: ExportHeader) -> Result<Vec<u8>, StepError>
```
- **Error Modes:** `StepSyntaxError("non-finite coordinate in export")`, `TopologyInvalid("open shell exported as manifold solid without shell wrapper")`.

#### 3. Topological & Geometric Invariants
- **Input Validation Contract:** Only `ValidatedBrep` tokens can enter `export_step_bytes`, guaranteeing by construction that unvalidated or non-manifold intermediate B-Reps cannot be serialized as `MANIFOLD_SOLID_BREP`.
- **Round-Trip Equivalence:** Re-importing the emitted bytes via `CAP-03` (`parse_step_exchange` -> `validate_brep`) yields identical Euler counts $(V, E, F)$, surface types, bounding box within $10^{-6}$ mm, and mass properties within $10^{-5}$ relative error.

#### 4. Numerical & Tolerance Strategy
- Coordinates formatted with full 15-significant-digit IEEE-754 precision (`{:e}` or fixed 12 decimals) so round-trip vertex/curve tolerances stay $\le 10^{-7}$ mm.
- Deterministic monotonically increasing `#1, #2, ...` entity numbering ordered by topological traversal ensures byte-for-byte reproducible STEP outputs across runs and platforms (native vs. WASM).

---

## 3. Staged Blood Re-Implementation Sequence (`W0` through `W6`)

Every wave aligns strictly with `SPEC.md` Section 3 (`W0`..`W6`). No wave starts until its predecessor's exit criteria pass `blood check`, `blood lint`, and `blood test`.

| Wave | Scope & `CAP-*` Targets | Blood Packages & Concrete Deliverables | Dependencies | Exit Criteria & Verification Gate |
|---|---|---|---|---|
| **`W0`** | **Pure Math & Primitives** (`CAP-01`, core `CAP-02` value types) | `d2cnc_brep_core`: `Vec2/3`, `Pt2/3`, `Frame3`, `RigidTrsf`, `BBox3`, symmetric 3x3 Jacobi eigensolver, ported `robust_pred` (Shewchuk `orient2d`/`orient3d`/`incircle`), `CancelToken`, `CadError` ADTs. | None | Pure `caps: []` check + `0` lint findings; `std.Tape` property tests on rigid inverse/composition, Jacobi orthogonality ($10^{-14}$), and Shewchuk expansion exactness; `wasm32` compile check. |
| **`W1`** | **B-Rep Arena, STEP Reader, PMI & Validator** (`CAP-02`, `CAP-03`) | `d2cnc_brep_core`: SoA topology arena (`VertexRow.SoA`, `EdgeRow.SoA`, `FaceRow.SoA`, `EdgeUse`, `Loop`, `Shell`), tagged `Curve3Geom`/`Curve2Geom`/`SurfaceGeom` structs, `UncheckedBrep` -> `ValidatedBrep` linear token, `check_brep` & manifold checker, `ShapeFix_Face` planar orientation fix.<br>`d2cnc_step_core`: Part-21 lexer/AST, `StepContext`, assembly DAG (`PlacedOccurrence`), STEP B-Rep builder + missing pcurve reconstruction, AP242 PMI Part-21 parser + `#entity_id -> FaceId/EdgeId` provenance.<br>`d2cnc_verify`: `pkg/verify` bounded checks for linear token + Euler invariants. | `W0` | All Design2CNC STEP fixtures (`examples/step/*.step`, `d2cnc-classifier/tests/fixtures/machineplan/*.stp`) parse into `ValidatedBrep` with `CheckLevel::Level0`, edge trim gaps $\le \text{MAX\_FIT\_TOLERANCE}$ (`1.0` mm), exact `#entity_id` PMI lookup, and assembly occurrence placement matching `d2cnc-cad` summaries. |
| **`W2`** | **Topology Queries, Evaluators & Mass/Bounds Core** (`CAP-04`, `CAP-05` core) | `d2cnc_brep_core`: `TopExp` CSR incidence maps, analytic & rational NURBS `D0/D1/D2` + principal curvatures (`eval_surface_d2`, `eval_curve_d2`), `GCPnts` deflection sampling, `GC_MakeArcOfCircle`, `GeomLib_IsPlanarSurface`, `BRepOffset_Analyse` edge dihedral convexity (`Convex`/`Concave`/`Tangential`/`Mixed`), tight `BBox3` (`AddOptimal`), Divergence-theorem Gauss-Legendre mass/volume/centroid/inertia integration + `VolumeSign` enclosure fallback. | `W1` | Analytic + NURBS derivative checks against finite differences ($<10^{-8}$); edge convexity matches `edge_convexity.rs` (`TANGENT_ANGLE_RAD = 1e-3`); volume/area/centroid/inertia match `d2cnc-cad` and `GProp` golden targets within `1e-5` relative error. |
| **`W3`** | **Projection, Ray/Face Hit, Trim Inversion, Face-Pairs & Certified Tessellation** (`CAP-05` face-pairs, `CAP-06`, `CAP-07`) | `d2cnc_brep_core`: `FClass2d` UV trimming, `DropPointOptions` / `ProjectPointOnSurf`, `folded_pcurve`, `IntCurvesFace` ray-face intersector, `BRepClass3d` solid classifier, `BRepExtrema` shape-shape distance, `facing_planes` & `facing_cylinders` sheet-metal pairs.<br>`d2cnc_tess_core`: Two-phase `UncheckedTessPlan` -> `CertifiedMesh` shared-edge watertight tessellation, `Bvh3D` (`face_triangle_ranges`, `BvhHit`, `ProximityQueryResult`), OBB covariance sampling. | `W2` | Zero unmeshed faces and zero open boundary edges on closed solids; `Bvh3D` ray/proximity parity with `tess_bvh.rs`; sheet-metal bend/wall pairs match `d2cnc-mfg-model/src/tier1/sheet.rs`; thread/ray hit & `DistShapeShape` match SolidCore/lathe goldens. |
| **`W4`** | **Analytic & Swept Solid Construction** (`CAP-08`) | `d2cnc_brep_core`: `make_box`, `make_cylinder`, `make_cone`, `make_planar_face`, `make_prism`, `make_revol`, `make_pipe_shell` (with `SetModeBinormal` helical framing), `make_thru_sections` (ruled/smooth multi-section lofting), `sew_faces`. | `W1`, `W2`, `W3` | Every constructed primitive/revolve/helical pipe/thread loft passes `validate_brep` (`VolumeSign::Positive`), axis-crossing rejection tests, and exact analytical volume formulas ($V_{\text{box}}, V_{\text{cyl}}, V_{\text{cone}}, V_{\text{revol}}$). |
| **`W5`** | **Exact/Robust B-Rep Booleans, Planar Sectioning, Defeature & Domain Unification** (`CAP-09`) | `d2cnc_brep_core`: Analytic + marching `SSI`, `PaveFiller` edge/face splitting, `boolean_3d` (`Fuse`, `Cut`, `Common`), `boolean2d` (via ClearNC `exact_geom2d`), `section_plane` (`BRepAlgoAPI_Section`), `defeature_faces` (`remove_patch_rims`), `unify_same_domain` (`ShapeUpgrade_UnifySameDomain`) with `ShapeHistory`. | `W2`, `W3`, `W4` | Boolean volume identities & `ACCEPTANCE_BUDGETS` (`residual_vol_frac <= 1e-4`, `section_to_profile_tol_mm <= 0.05`); SolidCore boolean/planar_section/patch_rim goldens pass; `lathe-cam` meridian replay, defeaturing, and domain unification pass. |
| **`W6`** | **STEP Export, Round-Trip Parity, CLI & WASM Integration** (`CAP-10`) | `d2cnc_step_core`: AP203/AP214 Part-21 STEP writer (`export_step_bytes` with deduplication, colors, deterministic IDs).<br>`d2cnc_wasm`: Complete `@export` `d2cnc_*` JSON/binary WASM ABI.<br>`d2cnc_cli`: Native CLI, FS STEP I/O, persistent cache, `MemFs` deterministic integration tests. | `W1`..`W5` | Full STEP -> B-Rep -> Boolean/Defeature/Tessellate -> STEP export -> Re-import round-trip parity (`d2cnc-cad`, `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam` targets); clean `blood build --target wasm32-unknown-unknown` and native release binary. |

### 3.1 WASM vs. Native Feature-Tier Alignment (`minimal/wasm` vs. `full-3d-sim`)

As established in `01_solidcore_surface_map.md` Section 1.2, Design2CNC's `design2cnc` crate enables `wasm = ["d2cnc-lathe-cam/full-3d-sim"]`, meaning **even the WASM target requires full 3D booleans, sweeps, planar sections, defeaturing, and tessellation** (`W0`..`W6`). In Blood, this aligns naturally without conditional feature fragmentation:

- **Shared `caps: []` Kernel Across Native & WASM:** `d2cnc_brep_core`, `d2cnc_step_core`, and `d2cnc_tess_core` contain **zero** OS/FS/thread dependencies (`caps: []`). Therefore, the full `full-3d-sim` feature set (`W0`..`W6`) compiles identically to both native x86_64/arm64 and `wasm32-unknown-unknown` (`d2cnc_wasm`), guaranteeing 100% behavioral parity between browser WASM and native CLI runs.
- **Minimal / Geometry-Only Profile (`W0`–`W3`):** If a future lightweight browser viewer or classifier-only build wants smaller binary size without `W4`–`W6` solid-modeling ops (`CAP-08`, `CAP-09`, `CAP-10`), `d2cnc_brep_core` cleanly separates read/eval/tessellate (`W0`–`W3`) from constructive modeling (`W4`–`W6`) at module boundaries—with no `#[cfg(feature = "solid-modeling")]` stub panics or dead `sc-occ` shims.
- **Native-Only Host Layer (`d2cnc_cli`):** Filesystem STEP loading (`CAP-03` input bytes), parallel thread-pool fan-out (`parallel_map`), and on-disk B-Rep/mesh caching live exclusively in `d2cnc_cli` (`caps: [.Fs, .Env, .Stdio, .Net, .Process]`), leaving the core kernel deterministic and memory-bounded under WASM's linear allocator (`blood_alloc`/`blood_free`).
