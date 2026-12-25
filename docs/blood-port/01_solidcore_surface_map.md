# Minimum SolidCore Surface Map (`01_solidcore_surface_map.md`)

**Deliverable:** Milestone 1 (Requirement R1)  
**Target Worktree:** `C:\Users\Rajesh\.gemini\antigravity\worktrees\design2cnc\port_design2cnc_to_blood` (branch `port_design2cnc_to_blood`, HEAD `e6ff7b9`)  
**Pinned SolidCore Revision (`374713f`):** `https://github.com/tangency-labs/solidcore.git` rev `374713f0db90d910aedfb1c2a0dd08a6499b13fd` (local checkout `C:\Users\Rajesh\.cargo\git\checkouts\solidcore-a854643c1e2d477c\374713f`, 32 workspace crates)  
**Local SolidCore Repository (`1223d629`):** `C:\Users\Rajesh\dev\solidcore` (branch `main`, HEAD `1223d629725269da4295d16b1c505cc2db5b11a9`, 14 workspace crates)

---

## Executive Summary & Key Counts

An exhaustive audit of all **14 Design2CNC workspace crates**, **56 Rust source files** in `crates/sc-occ`, **141 downstream Rust files** matching `solidcore|sc_occ` (`src/**/*.rs` and `tests/**/*.rs`: **135** code/`#[cfg]`-referencing files + **6** doc-comment/string-only files), and both SolidCore revisions (`374713f` and `1223d629`) establishes the following minimum SolidCore surface:

- **Workspace dependency footprint:**
  - **8 of 14** Design2CNC crates depend on `solidcore*` / `sc-occ` (**7** direct/optional + **1** transitive-only `d2cnc-clearnc`); **6 of 14** (`sc-py`, `sc-np`, `d2cnc-clipper`, `d2cnc-shapely`, `d2cnc-toolcat`, `d2cnc-milling-math`) have **zero** SolidCore or `sc-occ` dependencies.
  - **Unconditional linkage warning:** `d2cnc-milling-cam` declares `d2cnc-cad = { workspace = true, features = ["solidcore"] }` and `solidcore-record.workspace = true` unconditionally; `design2cnc` declares `d2cnc-cad` (`features = ["solidcore"]`), `d2cnc-milling-cam` (`features = ["solidcore"]`), `sc-occ`, `solidcore-record`, and `solidcore-tess` unconditionally, plus `wasm = ["d2cnc-lathe-cam/full-3d-sim"]`. Thus all 6 core `solidcore*` workspace dependencies are linked in every `design2cnc` profile (including `--no-default-features --features wasm`).
- **Required SolidCore crates (from the 6 workspace dependencies in `Cargo.toml`):**
  - Directly imported by Design2CNC / `sc-occ`: `solidcore`, `solidcore-record`, `solidcore-convert`, `solidcore-ops`, `solidcore-tess`, `solidcore-step`.
  - Required transitively under `374713f`: `solidcore-kernel` (core B-Rep, analytic/NURBS eval, SSI, booleans, mass, query, validation), `solidcore-sweep` (extrude, revolve, loft, pipe/screw sweep, planar faces), `solidcore-nurbs`, `solidcore-numerics`, `solidcore-par`, `solidcore-failure`, `cad-values`, `cad-geom`, `cad-mesh`, `cad-refusals`, plus **only 1 module** of `solidcore-blend` (`blend::feature_executive::{FeatureExecutive, RebuildBrepType, remove_patch_rims}` for `BRepAlgoAPI_Defeaturing`).
- **Downstream call-site footprint (non-`sc-occ` crates, 141 matching files = 135 code/`#[cfg]`-ref + 6 doc-comment/string-only):**
  - `d2cnc-cad`: 8 `src` + 2 `tests` (`src/{cache,fingerprint,lib,solidcore_backend}.rs`, `src/solidcore_backend/{import,queries,topology,trims}.rs`, `tests/{occt_integration,solidcore_integration}.rs`)
  - `d2cnc-mfg-model`: 9 code-ref `src` (`src/{cache,clearnc_bridge,model,patterns,tests}.rs`, `src/tier0/{mass,tess_bvh,topology}.rs`, `src/tier1/sheet.rs`) + 4 doc-comment-only `src` (`src/{error,ids,lib,tier1/mod}.rs`) = 13 total
  - `d2cnc-classifier`: 22 code-ref `src` (`src/{assembly_split,boundary_extent,circular_sheet_slots_tests,classifier,contour_curves,contour_sources,eccentric_turning_tests,edge_convexity,edm_features,feature_register,geometry_loader,lib,mesh2d,models,recess_openings_tests,solidcore_tests,through_profile}.rs`, `src/pmi/{mod,part_01,part_02}.rs`, `src/sheet_metal/part_02.rs`, `src/sheet_unfold/part_02.rs`)
  - `d2cnc-lathe-cam`: 67 code-ref `src` (+ 1 doc-comment-only `src/jobs.rs`) + 8 `tests` = 76 total
  - `d2cnc-milling-cam`: 9 code-ref `src` (`brep_feature_extractor`, `machining_feature_recognition`, `machining_frame`, `machining_target`, `mfg_model_bridge`, `milling_corners`, `milling_program_check`, `milling_surface_extraction`, `milling_surface_finish`) + 8 `tests` = 17 total
  - `design2cnc`: 2 code-ref `src` (`cad_mesh.rs`, `session.rs`) + 1 doc/redaction-string-only `src` (`oneshot.rs`) = 3 total
- **`sc-occ` module audit (`52` OCCT-mirror modules in `crates/sc-occ/src/sc/` plus `mod.rs`, `ffi.rs`):**
  - **51 modules** are referenced by downstream Design2CNC crates (4 of which are `solid-modeling`-gated for 3D modeling/export: `BRepAlgoAPI`, `BRepOffsetAPI`, `BRepPrimAPI`, `ShapeFix`, `ShapeUpgrade`, plus `BRepBuilderAPI::MakeFace`/`MakeSolid`/`Sewing` and `STEPControl_Writer`; `XCAF*`/`TDocStd`/`TDF`/`STEPCAFControl` are downstream-called in `pmi/part_01.rs` while leaving GD&T sequence storage unpopulated in `sc-occ` so `pmi/part_01.rs` falls back to `TransferBRep` + Part-21 `StepText`).
  - **1 module (`TColStd`)** has **zero** downstream Design2CNC references and is used only internally by `sc-occ`'s `BRepAdaptor` and `Geom` modules.
- **Excluded SolidCore surface:** **11 entire kernel/subordinate crates** in `374713f` (`solidcore-deform`, `solidcore-develop`, `solidcore-faceted`, `solidcore-forms`, `solidcore-hlr`, `solidcore-local`, `solidcore-meshfit`, `solidcore-offset`, `solidcore-threads`, plus workspace-only `solidcore-cadir`, `solidcore-ssi`, `solidcore-step-export`, `diagnostics`, `goldens`, `xtask`) and **95%+ of `solidcore-blend`** (all fillet/chamfer creation solvers) are excluded from the Blood re-implementation target.

---

## 1. Crate-Level & Feature-Flag Matrix

### 1.1 SolidCore Workspace Dependencies in Root `Cargo.toml`
Root `Cargo.toml:42-48` pins all six SolidCore dependencies to the exact git revision `374713f0db90d910aedfb1c2a0dd08a6499b13fd`:
- `solidcore`, `solidcore-record`, `solidcore-convert`, `solidcore-ops`, `solidcore-tess`, `solidcore-step`

In `Cargo.lock`, Cargo resolves **26 crates** from that `374713f` checkout: `cad-geom`, `cad-mesh`, `cad-refusals`, `cad-values`, `solidcore`, `solidcore-blend`, `solidcore-convert`, `solidcore-deform`, `solidcore-develop`, `solidcore-faceted`, `solidcore-failure`, `solidcore-forms`, `solidcore-hlr`, `solidcore-kernel`, `solidcore-local`, `solidcore-meshfit`, `solidcore-numerics`, `solidcore-nurbs`, `solidcore-offset`, `solidcore-ops`, `solidcore-par`, `solidcore-record`, `solidcore-step`, `solidcore-sweep`, `solidcore-tess`, `solidcore-threads`. (The remaining 6 crates in `374713f` — `diagnostics`, `goldens`, `solidcore-cadir`, `solidcore-ssi`, `solidcore-step-export`, `xtask` — are workspace-only and not in `Cargo.lock`.)

### 1.2 All 14 Design2CNC Workspace Crates

| # | Crate | Direct `solidcore*` / `sc-occ` Dependencies | Transitive SolidCore Path | Feature Flags Gating SolidCore | Build-Profile Reality (`default` / `native` / `wasm`) |
|---|---|---|---|---|---|
| 1 | `sc-occ` (`crates/sc-occ/Cargo.toml`) | `solidcore`, `solidcore-record`, `solidcore-convert`, `solidcore-ops`, `solidcore-tess`, `solidcore-step` (all unconditional) | N/A | `default = ["solid-modeling"]`; `solid-modeling` gates 3D booleans, sweeps, primitives, defeaturing, unify, `ShapeFix_Face`, `STEPControl_Writer` | With `--no-default-features`, `solidcore*` crates remain direct dependencies (relying on LTO to strip gated code paths) |
| 2 | `d2cnc-cad` (`crates/d2cnc-cad/Cargo.toml`) | Optional: `sc-occ` (`default-features = false`), `solidcore`, `solidcore-record`, `solidcore-convert`, `solidcore-ops`, `solidcore-tess`, `solidcore-step` | Via `sc-occ` when `solidcore` enabled | `default = []`; `solidcore = ["dep:sc-occ", "dep:solidcore", "dep:solidcore-record", "dep:solidcore-convert", "dep:solidcore-ops", "dep:solidcore-tess", "dep:solidcore-step"]` | Enabled unconditionally by `d2cnc-milling-cam` and `design2cnc` |
| 3 | `d2cnc-mfg-model` (`crates/d2cnc-mfg-model/Cargo.toml`) | Unconditional: `solidcore`, `solidcore-record`, `solidcore-convert`, `solidcore-ops`, `solidcore-tess` | Also depends unconditionally on `d2cnc-cad` | None (always enabled) | Always links `solidcore`, `solidcore-record`, `solidcore-convert`, `solidcore-ops`, `solidcore-tess` |
| 4 | `d2cnc-classifier` (`crates/d2cnc-classifier/Cargo.toml`) | Unconditional: `sc-occ` (`default-features = false`), `solidcore-record` | Via `d2cnc-mfg-model` and `sc-occ` | `default = ["full-processes"]`; `full-processes = ["sc-occ/solid-modeling"]` (sheet-metal unfold/bend, wire-EDM, AP242 PMI) | `solidcore*` always linked; `full-processes` off disables `sc-occ/solid-modeling` if no sibling enables it |
| 5 | `d2cnc-lathe-cam` (`crates/d2cnc-lathe-cam/Cargo.toml`) | Unconditional: `sc-occ` (`default-features = false`), `solidcore-record`; dev-dep `d2cnc-cad` (`features = ["solidcore"]`) | Via `d2cnc-mfg-model`, `d2cnc-classifier` (`default-features = false`), `sc-occ` | `default = ["native-runtime", "evidence-render", "full-3d-sim"]`; `native-runtime` enables `d2cnc-classifier/full-processes`; `full-3d-sim = ["sc-occ/solid-modeling"]` | `solidcore*` always linked; `full-3d-sim` enables `sc-occ/solid-modeling` in both `native` and `design2cnc/wasm` |
| 6 | `d2cnc-milling-cam` (`crates/d2cnc-milling-cam/Cargo.toml`) | Optional: `sc-occ` (`default-features = false`). **Unconditional:** `solidcore-record`; dev-deps `solidcore-ops`, `solidcore-step` | **Unconditional** `d2cnc-cad` (`features = ["solidcore"]`), `d2cnc-mfg-model` | `default = ["native-fs"]`; `solidcore = ["dep:sc-occ"]`; `native-fs = ["sc-occ?/solid-modeling"]` | **Disabling `d2cnc-milling-cam/solidcore` only drops its direct `sc-occ` dep** — `solidcore*` and `sc-occ` remain unconditionally linked via `d2cnc-cad` (`features = ["solidcore"]`) and `d2cnc-mfg-model` |
| 7 | `design2cnc` (`crates/design2cnc/Cargo.toml`) | **Unconditional:** `sc-occ` (`default-features = false`), `solidcore-record`, `solidcore-tess` | **Unconditional:** `d2cnc-cad` (`features = ["solidcore"]`), `d2cnc-mfg-model`, `d2cnc-milling-cam` (`features = ["solidcore"]`), `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-clearnc` | `default = ["native", "cli", "clearnc-compile"]`; `native` enables `d2cnc-clearnc/native`, `d2cnc-classifier/full-processes`, `d2cnc-milling-cam/native-fs`, `d2cnc-lathe-cam/{native-runtime,evidence-render,full-3d-sim}`; `wasm = ["d2cnc-lathe-cam/full-3d-sim"]`; `wasm-full = ["wasm", "clearnc-compile"]` | **`solidcore*` and `sc-occ/solid-modeling` are unconditionally enabled in ALL profiles**, including `--no-default-features --features wasm` |
| 8 | `d2cnc-clearnc` (`crates/d2cnc-clearnc/Cargo.toml`) | **None** (direct) | Transitive via `d2cnc-mfg-model`, `d2cnc-milling-cam` (`default-features = false`), `d2cnc-lathe-cam` (`default-features = false`) | `default = ["native"]` (`d2cnc-milling-cam/native-fs`, `d2cnc-lathe-cam/native-runtime`, `d2cnc-lathe-cam/evidence-render`, `d2cnc-lathe-cam/full-3d-sim`) | Zero direct `solidcore*` / `sc_occ` imports in `d2cnc-clearnc/src` |
| 9 | `sc-py` (`crates/sc-py/Cargo.toml`) | **None** | **None** | N/A | Pure Rust std/serde/sha/regex utility crate |
| 10 | `sc-np` (`crates/sc-np/Cargo.toml`) | **None** | **None** | N/A | Pure Rust numeric helpers |
| 11 | `d2cnc-clipper` (`crates/d2cnc-clipper/Cargo.toml`) | **None** | **None** | N/A | Pure `clipper2-rust` 2D polygon offset/boolean wrapper |
| 12 | `d2cnc-shapely` (`crates/d2cnc-shapely/Cargo.toml`) | **None** | **None** | N/A | Pure Rust 2D computational geometry (`geo`, `rstar`, `polylabel`, `clipper2-rust`, `cavalier_contours`) |
| 13 | `d2cnc-toolcat` (`crates/d2cnc-toolcat/Cargo.toml`) | **None** | **None** | N/A | Pure Rust tooling catalog |
| 14 | `d2cnc-milling-math` (`crates/d2cnc-milling-math/Cargo.toml`) | **None** | **None** | N/A | Pure Rust 2.5D milling math (`rust_decimal`, `sc-py`) |

---

## 2. Canonical Capability Groups (`CAP-01`..`CAP-10`) & Exhaustive Call-Site Inventory

### 2.1 Capability Group Summary (`CAP-01`..`CAP-10`)

| Cap ID | Capability Group | Core `solidcore*` / `sc-occ` Entrypoints | Planned Wave |
|---|---|---|---|
| `CAP-01` | **Core Geometric Primitives, Frames & Transforms** | `solidcore::Kernel`, `solidcore::geom::matrix::Matrix`, `solidcore::geom::step_matrix::IDENTITY`, `solidcore::topology::brep::mirror::transform_matrix`, `solidcore_ops::affine`, `solidcore_record::{Vec2, Vec3, Plane, Frame}`, `sc_occ::{gp, TopLoc}`, `BRepBuilderAPI_Transform` | `W0` |
| `CAP-02` | **Portable B-Rep Data Model & Record/Kernel Conversion** | `solidcore_record::brep::{Brep, Shell, Face, Loop, OrientedFace, OrientedEdge, Edge, EdgeUseRef, Vertex, Region, Curve, Curve2, Surface, Frame, Budget, check_curve2, VERSION, MAX_SHELLS}`, `solidcore_ops::{Body, Order}`, `solidcore_convert::{surface, curve, brep::{to_kernel, to_kernel_with_bare_uses, to_record, Order}}`, `sc_occ::{TopoDS, TopAbs, TopTools}`, `BRep_Builder`, `BRepBuilderAPI_Copy` | `W0` / `W1` |
| `CAP-03` | **STEP Import, Assembly Placement, AP242 PMI/XCAF, Units & Validation/Healing** | `solidcore_step::{p21, topology, units}`, `solidcore_ops::step_assembly::{placed_bodies, PlacedBody}`, `solidcore_ops::{CheckLevel, sweep::planar_faces}`, `solidcore_record::step::product`, `solidcore::topology::brep::validation::{check_brep, CheckLevel}`, `solidcore::topology::brep::p2::{create_missing_uv_trim_curves, is_manifold_solid}`, `sc_occ::{STEPControl_Reader, STEPCAFControl, XCAFApp, XCAFDimTolObjects, XCAFDoc, TDF, TDocStd, TransferBRep, Interface_Static, IFSelect_ReturnStatus, BRepCheck, ShapeFix, ShapeUpgrade}` | `W1` |
| `CAP-04` | **Topology Traversal, Edge Convexity & Analytical Curve/Surface Evaluation** | `solidcore_ops::query::Query`, `solidcore::eval::{SurfaceEval, CurveEval}`, `solidcore_convert::{surface, curve}`, `solidcore::surface::face_surface::face_surface`, `solidcore::query::api_queries::{face_bounding_box, face_normal_at_edge}`, `solidcore::mass::integrator::properties::region_material`, `solidcore::topology::{face::p2, edge, vertex}`, `sc_occ::{TopExp, BRep_Tool, BRepAdaptor, BRepOffset::{BRepOffset_Analyse, BRepOffset_ListIteratorOfListOfInterval}, ChFiDS, GeomAbs, Geom, Geom2d, GC, BRepLProp, GeomLProp, GeomLib, GeomAPI, ElSLib, GCPnts}` | `W2` |
| `CAP-05` | **Bounding Boxes, Mass/Volume/Area Integration & Face-Pair Feature Queries** | `solidcore::mass::integrator::properties::{face_area, region_material, no_unsure_region}`, `solidcore::mass::enclosure::{volume_sign, VolumeSign}`, `solidcore_ops::measure::{MassPropertiesEstimate, MembersClosest, PointClass}`, `solidcore_ops::face_pair::{facing_planes, facing_cylinders, CylinderFace, OutwardPlane}`, `sc_occ::{Bnd, BRepBndLib, GProp, BRepGProp}` | `W2` / `W3` |
| `CAP-06` | **Point/Ray Classification, UV Trimming, Projection & Extrema** | `solidcore::query::face_line_hits`, `solidcore_ops::pcurve::{TrimFace, Trims, folded_pcurve}`, `solidcore::surface::surface::p5::DropPointOptions`, `solidcore::surface::surface::p4::NoObject`, `sc_occ::{IntCurvesFace, BRepExtrema, BRepClass, BRepClass3d, BRepTools, BRepTopAdaptor, BRepLib, Geom2dAPI}` | `W3` |
| `CAP-07` | **Tessellation & Mesh Extraction** | `solidcore_tess::{plan, Mesh, MeshTolerance, TessPlan}`, `d2cnc_mfg_model::tier0::tess_bvh`, `sc_occ::{BRepMesh, BRep_Tool::{Triangulation, PolygonOnTriangulation}, BRep::Poly_Triangulation, breptools::Clean}` | `W3` |
| `CAP-08` | **3D Primitive Construction, Sweeps, Lofts & Revolves** | `solidcore_ops::{make_box, make_cone, make_cylinder, prism::extrude_planar_regions, sweep::{self, Curve, DraftCorner, SweepFrame}, trim::remove_faces}`, `sc_occ::BRepPrimAPI::{MakeBox, MakeCylinder, MakeCone, MakeRevol, MakePrism}`, `BRepBuilderAPI::{MakeVertex, MakeEdge, MakeWire, MakePolygon, MakeFace, MakeSolid, Sewing}`, `BRepOffsetAPI::{MakePipeShell, ThruSections}` | `W4` |
| `CAP-09` | **3D/2D Booleans, Planar Sections, Defeaturing (Patch-Rim Removal) & Domain Unification** | `solidcore_ops::boolean::{boolean, boolean2d, union_all, BooleanOp}`, `solidcore_ops::stitch::{self, sew, stitch, gather, merge_faces}`, `solidcore::topology::brep::planar_section::{create_planar_section_curves, PlanarSectionOptions, SectionOutputs}`, `solidcore::blend::feature_executive::{remove_patch_rims, FeatureExecutive, RebuildBrepType}`, `sc_occ::BRepAlgoAPI::{Fuse, Cut, Common, Section, Defeaturing}`, `sc_occ::BOPAlgo::{BOPAlgo_PaveFiller, BOPAlgo_CheckerSI}`, `ShapeUpgrade_UnifySameDomain` | `W5` |
| `CAP-10` | **STEP AP203/AP214 Export & As-Made Part Serialization** | `solidcore_step::write::product::{self, products, bodies, ExportBody, ExportProduct, Header, Colour}`, `sc_occ::STEPControl::{STEPControl_Writer, STEPControl_AsIs}` | `W6` |

---

### 2.2 Direct `solidcore*` Crate Call Sites (Outside `crates/sc-occ/`)

Every file in `d2cnc-cad`, `d2cnc-mfg-model`, `d2cnc-classifier`, `d2cnc-milling-cam`, `d2cnc-lathe-cam`, and `design2cnc` that directly imports `solidcore*` crates (bypassing or feeding `sc-occ`) is recorded below with exact symbols and `file:line` references.

#### A. `d2cnc-cad` (`crates/d2cnc-cad/`)

- **`crates/d2cnc-cad/src/lib.rs`**
  - `L16`: re-export `pub use sc_occ;` (`CAP-01`..`CAP-10`)
  - `L161-179`: `solidcore_record::brep::Brep` return types (`CAP-02`)
  - `L245-249`: `sc_occ::TopoDS::TopoDS_Shape::from_solidcore_brep` (`CAP-02`)
  - `L439-444`: `sc_occ::STEPControl::{STEPControl_Writer, STEPControl_AsIs}`, `sc_occ::IFSelect::IFSelect_ReturnStatus::IFSelect_RetDone` (`CAP-10`)
- **`crates/d2cnc-cad/src/cache.rs`**
  - `L376-381`: `Arc<solidcore_record::brep::Brep>` zero-copy cached accessor `cached_solidcore_node_brep_arc` (`CAP-02`)
- **`crates/d2cnc-cad/src/solidcore_backend.rs`**
  - `L10`: `solidcore::geom::matrix::Matrix as EigenMatrix` (`from_row_major`, `compute_3x3_eigen_vectors` at `L308-309`) (`CAP-01`, `CAP-05`)
  - `L11-14`: `solidcore::mass::enclosure::{volume_sign, VolumeSign}` (`volume_sign` at `L388`; `Positive`, `Negative`, `Undecided` at `L389-391`), `solidcore::mass::integrator::properties::no_unsure_region` (`L362`) (`CAP-05`)
  - `L15-20`: `solidcore::topology::brep::{mirror::transform_matrix, p2::{create_missing_uv_trim_curves, is_manifold_solid}, validation::{check_brep, CheckLevel}, SolidTest}` (`L156, L343, L350-355, L368-371`) (`CAP-01`, `CAP-03`)
  - `L21`: `solidcore::Kernel` (`Kernel::default()`, `with_sampled_trim_raise` at `L342, L354, L387, L1151`) (`CAP-01`)
  - `L22`: `solidcore_ops::affine` (`is_rigid` at `L913`, `apply_point` at `L950`, `inverse` & `then` at `L1193-1194`) (`CAP-01`)
  - `L23`: `solidcore_ops::measure::MassPropertiesEstimate` (`L85-86, L378, L950-954`) (`CAP-05`)
  - `L24`: `solidcore_ops::{Body, Order}` (`bounds` at `L234, L865`, `copy` at `L158, L164, L339`, `mass_properties` at `L894, L917`, `area` at `L909, L921`, `to_record` at `L830`, `kernel` at `L156, L365, L388, L1120`) (`CAP-02`, `CAP-05`)
  - `L25`: `solidcore_record::brep::Brep` (`L574` `Loop`, `Shell`; `L772` `Surface`) (`CAP-02`)
  - `L26`: `solidcore_step::write::product::{self, Colour, ExportBody, Header}` (`product::bodies` at `L668`) (`CAP-10`)
  - `L27`: `solidcore_tess::{Mesh, MeshTolerance}` (`MeshTolerance::display` at `L685`, `solidcore_tess::plan` at `L983`, `plan.evaluate()` at `L985`) (`CAP-07`)
  - `L40`: `solidcore::geom::step_matrix::IDENTITY` (`CAP-01`)
  - `L281, L350`: `solidcore::Vec3`, `solidcore::Brep`, `solidcore::Result` (`CAP-01`, `CAP-02`)
  - `L1079`: `solidcore_ops::query::Query::new(brep)` (`face_uv`, `face_normal`) (`CAP-04`)
  - `L1116`: `solidcore::topology::{edge, vertex}` (`vertex::point` at `L1145`, `edge::curve` & `edge::interval` at `L1153`) (`CAP-04`)
- **`crates/d2cnc-cad/src/solidcore_backend/import.rs`**
  - `L3`: `solidcore::geom::assert_array::ObjectKey` (`assert_valid` at `L419`) (`CAP-03`)
  - `L4`: `solidcore::surface::face_surface::face_surface` (`L409`) (`CAP-04`)
  - `L5`: `solidcore_ops::step_assembly::{placed_bodies, PlacedBody}` (`CAP-03`)
  - `L6`: `solidcore_record::brep::Surface` (`Plane | PlaneThrough` at `L391`, `Cone` at `L406`) (`CAP-02`)
  - `L7-9`: `solidcore_record::step::product::{self as structure, ItemKind, ProductStructure, MAX_ASSEMBLY_DEPTH}` (`CAP-03`)
  - `L10-11`: `solidcore_step::topology::{Failure, Solid, Solids}`, `solidcore_step::{p21, topology}` (`topology::read_solid_with` at `L353, L503`, `topology::roots` at `L499`) (`CAP-03`)
  - `L347, L497`: `solidcore_step::units::{context, Context}` (`CAP-03`)
  - `L395, L397, L432`: `Body::from_record` (`L395, L432`), `solidcore_ops::Error::Unsupported` (`L397`) (`CAP-02`, `CAP-03`)
  - `L403, L411-412`: `solidcore::Kernel` (`L403`), `solidcore_convert::surface` (`L411-412`) (`CAP-01`, `CAP-04`)
- **`crates/d2cnc-cad/src/solidcore_backend/queries.rs`**
  - `L2`: `solidcore_ops::boolean::{boolean, BooleanOp}` (`boolean` at `L184`, `BooleanOp::Intersect` at `L187`) (`CAP-09`)
  - `L3`: `solidcore_ops::measure::{MembersClosest, PointClass}` (`Inside`, `OnBoundary`, `Outside` at `L77, L146, L231-236`) (`CAP-05`, `CAP-06`)
  - `L4`: `solidcore_ops::query::Query` (`Query::new` at `L265`, `ray` at `L266`, `face_uv` at `L274`, `face_normal` at `L275, L285`) (`CAP-04`, `CAP-06`)
  - `L5`: `solidcore_record::Vec3 as RecordVec` (`CAP-01`)
  - `L31, L75, L88, L98, L125, L145, L181, L230, L282`: `Body::{closest_to_point (L31), classify_points (L75), closest_faces (L88, L125), boundary_distance (L98), classify_point (L145, L230), interiors_disjoint (L181), face_hit_by_ray (L282)}` (`CAP-05`, `CAP-06`)
- **`crates/d2cnc-cad/src/solidcore_backend/topology.rs`**
  - `L2`: `solidcore::eval::SurfaceEval` (`derivs` at `L118`, `second` at `L123`, `point` at `L165, L427, L432, L440`) (`CAP-04`)
  - `L3`: `solidcore::mass::integrator::properties::{face_area, region_material}` (`region_material` at `L192`, `face_area` at `L292`) (`CAP-04`, `CAP-05`)
  - `L4`: `solidcore::query::api_queries::{face_bounding_box, face_normal_at_edge}` (`face_normal_at_edge` at `L319`, `face_bounding_box` at `L342`) (`CAP-04`)
  - `L5`: `solidcore::topology::{face::p2, Brep as KernelBrep, FaceId, FaceuseId}` (`p2::faceuses` at `L187`, `p2::face_side_regions` at `L190`, `RegionId` at `L191`) (`CAP-04`)
  - `L6`: `solidcore_ops::query::Query` (`CAP-04`)
  - `L7`: `solidcore_record::brep::{Curve, Face, Frame, Loop, Shell, Surface}` (`CAP-02`)
  - `L113`: `solidcore_convert::surface` (`CAP-02`, `CAP-04`)
  - `L277, L280, L287`: `solidcore::Kernel::default()` (`L277`), `body.adjacency(&record.order)` (`L280`), `body.copy_with_order(&record.order)` (`L287`) (`CAP-01`, `CAP-02`, `CAP-04`)
- **`crates/d2cnc-cad/src/solidcore_backend/trims.rs`**
  - `L1`: `solidcore::kernel::CancelToken` (`CancelToken::with_fuel` at `L173`) (`CAP-01`)
  - `L2-3`: `solidcore::surface::surface::{p4::NoObject, p5::DropPointOptions}` (`surface.drop_point` at `L46`, `surface.evaluate_point` at `L50`) (`CAP-06`)
  - `L4`: `solidcore::topology::{edge, EdgeId}` (`edge::evaluation_curve` at `L31`, `interval.evaluate` at `L43`, `edge::set_tolerance` at `L58`, `body.face_list`/`body.face`/`body.edge` at `L24-39`) (`CAP-04`)
  - `L5`: `solidcore::Kernel`, `solidcore::Brep` (`with_sampled_trim_raise` at `L189`) (`CAP-01`, `CAP-02`)
  - `L6`: `solidcore_convert::brep::{to_kernel_with_bare_uses, to_record}` (`L175, L189`) (`CAP-02`, `CAP-06`)
  - `L7`: `solidcore_ops::pcurve::{self, TrimFace, Trims}` (trait `Trims` at `L63`, `pcurve::folded_pcurve` at `L91`) (`CAP-06`)
  - `L8-11`: `solidcore_record::brep::{check_curve2, Brep, Budget, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace, Region, Shell, Vertex, VERSION}` (`CAP-02`)
  - `L55`: `solidcore_step::topology::MAX_FIT_TOLERANCE` (`CAP-03`)
- **`crates/d2cnc-cad/tests/occt_integration.rs`** (`L110-111`: `sc_occ::GProp::GProp_GProps`, `sc_occ::BRepGProp::brepgprop::VolumeProperties`) and **`crates/d2cnc-cad/tests/solidcore_integration.rs`** (`L154-155`: `solidcore_ops::{affine, make_box}`, `solidcore_step::write::product::{products, ExportBody, ExportProduct, Header}`).

#### B. `d2cnc-mfg-model` (`crates/d2cnc-mfg-model/`)

- **`crates/d2cnc-mfg-model/src/ids.rs`** (`L1-42`): canonical `FaceId`/`EdgeId`/`VertexId` indexing into `solidcore_record::brep::Brep::{faces, edges, vertices}` (`CAP-02`).
- **`crates/d2cnc-mfg-model/src/model.rs`** (`L6-7, L40, L47, L57`): `solidcore_ops::{Body, Order}` (`Body::from_record`, `body.to_record`), `solidcore_record::brep::Brep` (`CAP-02`).
- **`crates/d2cnc-mfg-model/src/tier0/mass.rs`** (`L5-7, L34-77, L100`): `solidcore::topology::brep::p2::is_manifold_solid`, `solidcore_ops::Body` (`bounds`, `mass_properties`, `area`, `kernel`), `solidcore_record::brep::{Brep, Shell}`, `solidcore_ops::query::Query::new` (`edge_at`) (`CAP-02`, `CAP-03`, `CAP-04`, `CAP-05`).
- **`crates/d2cnc-mfg-model/src/tier0/tess_bvh.rs`** (`L10-11, L409`): `solidcore_record::brep::Brep`, `solidcore_tess::{MeshTolerance, TessPlan, plan}` (`CAP-07`).
- **`crates/d2cnc-mfg-model/src/tier0/topology.rs`** (`L14-21, L215, L271, L312, L316, L531, L894`): `solidcore::eval::SurfaceEval`, `solidcore::mass::integrator::properties::{face_area, region_material}`, `solidcore::query::api_queries::{face_bounding_box, face_normal_at_edge}`, `solidcore::topology::{face::p2, Brep as KernelBrep, FaceId as KernelFaceId, FaceuseId, RegionId}`, `solidcore_ops::affine`, `solidcore_ops::query::Query`, `solidcore_ops::{Body, Order}`, `solidcore_record::brep::{Brep, Curve, Face, Frame, Loop, Shell, Surface}`, `solidcore::Kernel::default()`, `solidcore_convert::surface` (`CAP-01`, `CAP-02`, `CAP-04`, `CAP-05`).
- **`crates/d2cnc-mfg-model/src/tier1/sheet.rs`** (`L9, L160, L257`): `solidcore_ops::face_pair::{facing_cylinders, facing_planes, CylinderFace, OutwardPlane}` (`CAP-05`).
- **`crates/d2cnc-mfg-model/src/cache.rs`**, **`clearnc_bridge.rs`**, **`patterns.rs`**, **`tests.rs`**: `solidcore_record::brep::Brep` in production (`cache.rs:33`), plus `#[cfg(test)]` test-fixture builders `solidcore_ops::{make_box, make_cylinder, Body, boolean::{boolean, BooleanOp}, affine::{rotation, translation}}` (`CAP-01`, `CAP-08`, `CAP-09`).

#### C. `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam`, `design2cnc` (Direct `solidcore*` Refs)

- **`d2cnc-classifier`**:
  - `src/geometry_loader.rs:8,125,131`: `solidcore_record::brep::Brep`, `TopoDS_Shape::from_solidcore_brep` (`CAP-02`)
  - `src/classifier.rs:366,376,425,444,504`: `Arc<solidcore_record::brep::Brep>` zero-copy entrypoints (`CAP-02`)
  - `src/solidcore_tests.rs:38-454`, `src/circular_sheet_slots_tests.rs:9-41`, `src/contour_curves.rs:639-651`, `src/eccentric_turning_tests.rs:142-207`, `src/recess_openings_tests.rs:10-11`, `src/through_profile.rs:1210`: `#[cfg(test)]` synthetic B-Rep builders via `sc_occ::solidcore_ops::{make_box, make_cylinder, Body, boolean::{boolean, BooleanOp}, sweep::{self, Curve as SweepCurve, DraftCorner}, affine::{rotation, translation}}` and `solidcore_record::brep::*` (`CAP-01`, `CAP-02`, `CAP-08`, `CAP-09`)
- **`d2cnc-lathe-cam`**:
  - `src/feasibility.rs:1952`, `src/pipeline.rs:1855`, `src/v1_engine/part_07.rs:844`: `Arc<solidcore_record::brep::Brep>` zero-copy entrypoints (`CAP-02`)
- **`d2cnc-milling-cam`**:
  - `src/mfg_model_bridge.rs:27,45,74-75,997`: `solidcore_record::brep::Brep`, `TopoDS_Shape::from_solidcore_brep`, `shape.solidcore_brep()` (`CAP-02`)
  - `src/mfg_model_bridge.rs:887-891` (`#[cfg(test)]`): `solidcore_ops::{affine::{rotation, translation}, boolean::{boolean, BooleanOp}, sweep::{self, Curve as SweepCurve}, make_box, make_cylinder, Body}`, `solidcore_step::write::product::{self as step_product, ExportBody, Header}` (`CAP-01`, `CAP-08`, `CAP-09`, `CAP-10`)
  - `src/milling_surface_finish.rs:1682`: `rot_ref.wrapped.as_ref()?.solidcore_brep()?` (`CAP-02`)
  - `tests/reopen_milling_cam.rs:2094-2099`: `solidcore_ops::{boolean::{boolean, BooleanOp}, prism::extrude_planar_regions}`, `solidcore_record::{Loop2, Plane, Region2, Seg2, Vec2}`, `solidcore_step::write::product::{self, ExportBody, Header}` (`CAP-01`, `CAP-08`, `CAP-09`, `CAP-10`)
- **`design2cnc`**:
  - `src/cad_mesh.rs:10,164`: `solidcore_tess::{MeshTolerance, plan}` (`CAP-07`)
  - `src/session.rs:156,268,381`: `TopoDS_Shape::from_solidcore_brep(Arc::clone(self.model.brep()))` (`CAP-02`)

---

### 2.3 Exhaustive `sc_occ` Call-Site Inventory by Capability (`CAP-01`..`CAP-10`)

Every downstream file referencing `sc_occ` (or `d2cnc_cad::sc_occ` aliased as `occ` / `so`) is mapped below into `CAP-01`..`CAP-10`.

#### `CAP-01` — Core Geometric Primitives, Frames & Transforms
- **`sc_occ::gp::*`**: `gp_Pnt`, `gp_Pnt2d`, `gp_Dir`, `gp_Dir2d`, `gp_Vec`, `gp_Ax1`, `gp_Ax2`, `gp_Ax3`, `gp_Pln`, `gp_Lin`, `gp_Circ`, `gp_Cylinder`, `gp_Cone`, `gp_Sphere`, `gp_Torus`, `gp_Elips`, `gp_Trsf`
  - **Callers:** `d2cnc-classifier` (`geometry_loader.rs:10`, `pmi/part_01.rs:10`, `pmi/part_02.rs:1265`, `edm_features.rs:5170,5212`, `through_profile.rs:6`), `d2cnc-lathe-cam` (`banded_target.rs:7`, `contact_enclosure.rs:12`, `cutter_geometry.rs:4`, `general_pipeline.rs:14`, `geometry_service.rs:8`, `groove_fit.rs:10`, `helical_sweep.rs:16`, `hex_stock.rs:8`, `intended_contact.rs:11`, `intermediate.rs:8`, `knurl_features.rs:11`, `knurl_strategy.rs:5`, `material_conservation.rs:205`, `material_regions.rs:7`, `meridian_replay.rs:20,343,1584`, `meridian_section.rs:14-16`, `milling_sweep.rs:6`, `modeled_threads.rs:11`, `part_grooves.rs:14`, `preparation_replay.rs:16`, `production_threads.rs:10`, `retained_components.rs:3`, `second_setup.rs:4432`, `section_target.rs:481,559`, `setup_transition.rs:3`, `step_machining_compare.rs:4`, `thread_extraction.rs:17`, `thread_geometry.rs:12`, `thread_pose.rs:4`, `thread_sweep.rs:17`, `turning_arcs.rs:11`, `v1_engine/part_01.rs:13`, `v1_engine/part_04.rs:12`, `v1_engine/part_07.rs:9`, `view2d.rs:3`, plus all 8 `tests/*.rs`), `d2cnc-milling-cam` (`brep_feature_extractor.rs:409,503,539,586`, `machining_feature_recognition.rs:575`, `machining_frame.rs:546`, `machining_target.rs:44`, `milling_corners.rs:426`, `milling_surface_extraction.rs:957,1219,1232`, `milling_surface_finish.rs:353`, plus 7 `tests/*.rs` using `sc_occ`).
- **`sc_occ::TopLoc::TopLoc_Location`**:
  - **Callers:** `d2cnc-classifier` (`geometry_loader.rs:30`, `mesh2d.rs:14`, `pmi/mod.rs:9`, `pmi/part_01.rs:21`), `d2cnc-lathe-cam` (`contact_evidence.rs:18`), `d2cnc-milling-cam` (`milling_program_check.rs:902,980`, `milling_surface_extraction.rs:954`, `milling_surface_finish.rs:286,352`).
- **`sc_occ::BRepBuilderAPI::BRepBuilderAPI_Transform`**:
  - **Callers:** `d2cnc-classifier` (`through_profile.rs:9`), `d2cnc-lathe-cam` (`intermediate.rs:12`, `material_regions.rs:12`, `preparation_replay.rs:18`, `thread_sweep.rs:24`, `turning_arcs.rs:15`, `v1_engine/part_01.rs:20`, `v1_engine/part_04.rs:13`, `v1_engine/part_07.rs:10`), `d2cnc-milling-cam` (`machining_frame.rs:547`, `machining_target.rs:45`, `tests/cross_drill_cones_and_revolved_bspline.rs:460`).

#### `CAP-02` — Portable B-Rep Data Model & Shape Wrappers
- **`sc_occ::TopoDS::*`**: `TopoDS_Shape` (`from_solidcore_brep`, `solidcore_brep`, `IsNull`, `ShapeType`, `Orientation`, `IsSame`, `HashCode`, `Location`, `Located`, `Reversed`, `Oriented`), `TopoDS_Face`, `TopoDS_Edge`, `TopoDS_Wire`, `TopoDS_Solid`, `TopoDS_Compound`, `topods::{Face, Edge, Wire, Vertex, Solid, Shell, Compound}`
  - **Callers:** `d2cnc-cad/src/lib.rs:245`, `d2cnc-classifier` (14 files), `d2cnc-lathe-cam` (55 `src/` files + 8 `tests/` files), `d2cnc-milling-cam` (7 `src/` files + 5 `tests/` files), `design2cnc/src/session.rs:35,156,268,381,419`.
- **`sc_occ::TopAbs::*`**: `TopAbs_ShapeEnum` (`TopAbs_COMPOUND`, `TopAbs_SOLID`, `TopAbs_FACE`, `TopAbs_WIRE`, `TopAbs_EDGE`, `TopAbs_VERTEX`), `TopAbs_Orientation` (`TopAbs_FORWARD`, `TopAbs_REVERSED`), `TopAbs_State` (`TopAbs_IN`, `TopAbs_OUT`, `TopAbs_ON`)
  - **Callers:** `d2cnc-classifier` (10 files), `d2cnc-lathe-cam` (24 files), `d2cnc-milling-cam` (8 files), `design2cnc/src/session.rs:34,414`.
- **`sc_occ::TopTools::*`**: `TopTools_IndexedMapOfShape`, `TopTools_IndexedDataMapOfShapeListOfShape`, `TopTools_ListOfShape`, `TopTools_ListIteratorOfListOfShape`, `TopTools_FormatVersion_VERSION_1` (`replay_journal.rs:11,79`)
  - **Callers:** `d2cnc-classifier` (`contour_sources.rs:8`, `edm_features.rs:10`, `geometry_loader.rs:31-34`, `mesh2d.rs:15`, `pmi/mod.rs:10`, `pmi/part_01.rs:22-25`, `sheet_metal/part_02.rs:14`, `through_profile.rs:19`), `d2cnc-lathe-cam` (`banded_target.rs:18`, `gear_teeth.rs:11`, `helical_contact.rs:20`, `hex_section.rs:16`, `milling_features.rs:17`, `modeled_threads.rs:23`, `replay_journal.rs:11`, `stock_boolean.rs:9`, `tapping.rs:15`, `thread_extraction.rs:22`, `thread_geometry.rs:18`, `v1_engine/part_01.rs:31`, `volume_check.rs:19`), `d2cnc-milling-cam` (`milling_corners.rs:424,447`, `milling_surface_extraction.rs:955`).
- **`sc_occ::BRep::BRep_Builder`** (`new`, `MakeCompound`, `Add`, `UpdateFace_with_loc`, `NaturalRestriction`):
  - **Callers:** `d2cnc-classifier` (`geometry_loader.rs:11`, `sheet_metal/part_02.rs:7`), `d2cnc-lathe-cam` (`contact_enclosure.rs:13`, `groove_fit.rs:11`, `material_regions.rs:8`, `meridian_replay.rs:21`, `replay_journal.rs:8`, `thread_pose.rs:5`, `thread_sweep.rs:18`, `v1_engine/part_01.rs:14`).
- **`sc_occ::BRepBuilderAPI::BRepBuilderAPI_Copy`**:
  - **Callers:** `d2cnc-classifier/src/geometry_loader.rs:14,841`, `d2cnc-lathe-cam` (`material_conservation.rs:9`, `section_target.rs:13`, `thread_sweep.rs:22`), `d2cnc-milling-cam/src/milling_program_check.rs:948`.

#### `CAP-03` — STEP Import, AP242 PMI/XCAF, Validation & Healing
- **`sc_occ::STEPControl::STEPControl_Reader`** + **`IFSelect::IFSelect_RetDone`** + **`Interface::Interface_Static`** (`SetCVal`, `CVal`):
  - **Callers:** `d2cnc-classifier` (`assembly_split.rs:13-15`, `geometry_loader.rs:24-25,154,254`), `d2cnc-milling-cam` (`milling_corners.rs:420-421`, `milling_surface_extraction.rs:1083-1085`, plus 7 `tests/*.rs`), `d2cnc-lathe-cam` (`v1_engine/part_07.rs:14,111,113`).
- **`sc_occ::STEPCAFControl::STEPCAFControl_Reader`**, **`TDocStd::TDocStd_Document`**, **`TDF::{TDF_Label, TDF_LabelSequence}`**, **`XCAFApp::XCAFApp_Application`**, **`XCAFDoc::{XCAFDoc_DocumentTool, XCAFDoc_ShapeTool, XCAFDoc_DimTolTool, XCAFDoc_Dimension, XCAFDoc_Datum}`**, **`XCAFDimTolObjects::*`**, **`TransferBRep::transferbrep`**:
  - **Callers:** `d2cnc-classifier/src/pmi/mod.rs:7-8` and `d2cnc-classifier/src/pmi/part_01.rs:16-36,931-1540` (reads STEP via `STEPCAFControl_Reader`, indexes B-Rep shapes via `XCAFDoc_ShapeTool` and STEP entity IDs via `TransferBRep::transferbrep::{ModelNbEntities, EntityIdentLabel, ShapeResult}`, and attempts `XCAFDoc_DimTolTool`/`XCAFDimTolObjects` before falling back to `StepText` Part-21 parsing).
- **`sc_occ::BRepCheck::BRepCheck_Analyzer`**:
  - **Callers:** `d2cnc-classifier/src/geometry_loader.rs:15,891,894`, `d2cnc-lathe-cam` (`contact_enclosure.rs:17`, `geometry_service.rs:13`, `helical_sweep.rs:21`, `intended_contact.rs:14`, `intermediate.rs:13`, `meridian_replay.rs:28`, `modeled_threads.rs:13`, `preparation_replay.rs:19`, `replay_journal.rs:9`, `second_setup.rs:12`, `stock_artifacts.rs:8`, `stock_boolean.rs:8`, `tailstock.rs:10`, `teaching_replay.rs:10`, `thread_pose.rs:7`, `thread_stages.rs:7`, `thread_sweep.rs:25`, `turning_arcs.rs:17`, `v1_engine/part_01.rs:21`, `volume_check.rs:14`).
- **`sc_occ::ShapeFix::ShapeFix_Face`** (`solid-modeling`-gated orientation fix via `planar_faces`):
  - **Callers:** `d2cnc-lathe-cam` (`material_regions.rs:18,853`, `meridian_replay.rs:34,858`).

#### `CAP-04` — Topology Traversal, Edge Convexity & Curve/Surface Evaluation
- **`sc_occ::TopExp::{TopExp_Explorer, topexp}`** (`MapShapes`, `MapShapesAndAncestors`):
  - **Callers:** `d2cnc-classifier` (11 files), `d2cnc-lathe-cam` (20 files), `d2cnc-milling-cam` (5 files + 4 test files), `design2cnc/src/session.rs:414`.
- **`sc_occ::BRep::BRep_Tool`** (`Pnt`, `Tolerance`, `Degenerated`, `IsClosed`, `Surface`, `Surface_with_loc`, `CurveOnSurface`):
  - **Callers:** `d2cnc-classifier` (`feature_register.rs:6`, `geometry_loader.rs:11`, `pmi/part_01.rs:11`), `d2cnc-lathe-cam` (`banded_target.rs:8`, `helical_sweep.rs:17`, `intended_contact.rs:12`, `meridian_section.rs:17`, `section_target.rs:11`, `teaching_replay.rs:7`, `thread_sweep.rs:18`), `d2cnc-milling-cam` (`milling_surface_extraction.rs:945`, `milling_surface_finish.rs:346`).
- **`sc_occ::BRepAdaptor::{BRepAdaptor_Surface, BRepAdaptor_Curve, BRepAdaptor_Curve2d}`** + **`GeomAbs::{GeomAbs_SurfaceType, GeomAbs_CurveType}`** + **`Geom::{Geom_Curve, Geom_Plane, Geom_CylindricalSurface, Geom_BSplineSurface, Geom_BezierSurface, Geom_BSplineCurve, Geom_BezierCurve}`** + **`Geom2d::{Geom2d_Curve, Geom2d_Line, Geom2d_TrimmedCurve}`** + **`GC::GC_MakeArcOfCircle`**:
  - **Callers:** `d2cnc-classifier` (10 files), `d2cnc-lathe-cam` (23 `src/` files + 2 test files), `d2cnc-milling-cam` (6 `src/` files + 7 test files), `design2cnc/src/session.rs:33,420`.
- **`sc_occ::BRepOffset::{BRepOffset_Analyse, BRepOffset_ListIteratorOfListOfInterval}`** + **`ChFiDS::ChFiDS_TypeOfConcavity`** (edge convexity classification):
  - **Callers:** `d2cnc-classifier/src/edge_convexity.rs:7-8,39-51,136,151`.
- **`sc_occ::BRepLProp::BRepLProp_SLProps`** (`edge_convexity.rs:6,65,216`, `milling_surface_finish.rs:349,425-461`), **`GeomLProp::GeomLProp_SLProps`** (`geometry_loader.rs:22,804`), **`GeomLib::GeomLib_IsPlanarSurface`** (`geometry_loader.rs:23,795`), **`BRepGProp::BRepGProp_Face`** (`milling_surface_extraction.rs:1217,1225,1231,1235`, `milling_surface_finish.rs:348,425`), **`GCPnts::GCPnts_QuasiUniformDeflection`** (`view2d.rs:6,214,276`, `brep_feature_extractor.rs:1005`), **`ElSLib::elslib`** (`meridian_section.rs:23,1690-1701`).

#### `CAP-05` — Bounding Boxes & Mass/Volume/Area Integration
- **`sc_occ::Bnd::Bnd_Box`** + **`sc_occ::BRepBndLib::brepbndlib`** (`Add`, `Add_with`, `AddOptimal`, `AddOptimal_with`):
  - **Callers:** `d2cnc-classifier` (`assembly_split.rs:9,11`, `geometry_loader.rs:13,18`, `pmi/mod.rs:6`, `pmi/part_01.rs:12,15`), `d2cnc-lathe-cam` (`banded_target.rs:10,14`, `geometry_service.rs:11,16`, `hex_section.rs:12-13`, `intermediate.rs:11,17`, `meridian_replay.rs:24,31`, `meridian_section.rs:19,22`, `stock_backend.rs:8,10`, `turning_arcs.rs:12,18`, `v1_engine/part_01.rs:19,24`), `d2cnc-milling-cam` (`brep_feature_extractor.rs:1050-1051`, `machining_feature_recognition.rs:519-520`, `milling_corners.rs:414,417`, `milling_surface_extraction.rs:947,950`, plus 4 test files), `design2cnc/src/session.rs:160-161,388-389`.
- **`sc_occ::GProp::GProp_GProps`** + **`sc_occ::BRepGProp::brepgprop`** (`VolumeProperties`, `VolumeProperties_eps`, `SurfaceProperties`, `LinearProperties`, `PrincipalProperties`, `CentreOfMass`):
  - **Callers:** `d2cnc-cad/tests/occt_integration.rs:110-111`, `d2cnc-classifier` (`assembly_split.rs:10,12`, `feature_register.rs:8-9`, `geometry_loader.rs:16,19`, `through_profile.rs:11,14`), `d2cnc-lathe-cam` (`contact_evidence.rs:12,14`, `geometry_service.rs:14,17`, `intermediate.rs:14,18`, `job_verifier.rs:6-7`, `material_regions.rs:14,16`, `meridian_replay.rs:29,32`, `modeled_threads.rs:15,17`, `preparation_replay.rs:20-21`, `section_target.rs:14-15`, `step_machining_compare.rs:6-7`, `teaching_replay.rs:11,13`, `v1_engine/part_01.rs:22,25`, `v1_engine/part_07.rs:11-12`, `volume_check.rs:15-16`), `d2cnc-milling-cam` (`brep_feature_extractor.rs:277-278,780-781`, `machining_feature_recognition.rs:326-327`, `milling_corners.rs:415,418`, `milling_program_check.rs:994-995`, `milling_surface_finish.rs:348,350`, plus 7 test files), `design2cnc/src/session.rs:402-407,426-427`.

#### `CAP-06` — Point/Ray Classification, UV Trimming, Projection & Extrema
- **`sc_occ::IntCurvesFace::IntCurvesFace_ShapeIntersector`**: `d2cnc-lathe-cam/src/thread_extraction.rs:19,579,598`
- **`sc_occ::BRepExtrema::BRepExtrema_DistShapeShape`**: `d2cnc-classifier/src/pmi/part_01.rs:14,779`, `d2cnc-lathe-cam` (`banded_target.rs:12,303`, `helical_replay.rs:3,601`, `tapping.rs:12,2040`, `thread_sweep.rs:27,1213`)
- **`sc_occ::BRepClass::BRepClass_FaceClassifier`**: `d2cnc-classifier/src/through_profile.rs:10`, `d2cnc-lathe-cam/src/meridian_replay.rs:354,1585`
- **`sc_occ::BRepClass3d::BRepClass3d_SolidClassifier`**: `d2cnc-lathe-cam` (`modeled_threads.rs:14,1468`, `retained_components.rs:4,42`, `thread_pose.rs:8,236`, `thread_sweep.rs:26,463`), `d2cnc-milling-cam/src/machining_feature_recognition.rs:574,741`
- **`sc_occ::BRepTopAdaptor::BRepTopAdaptor_FClass2d`**: `d2cnc-lathe-cam/src/meridian_section.rs:21,249,258`
- **`sc_occ::Geom2dAPI::Geom2dAPI_InterCurveCurve`**: `d2cnc-lathe-cam/src/meridian_section.rs:25,322`
- **`sc_occ::GeomAPI::GeomAPI_ProjectPointOnSurf`**: `d2cnc-milling-cam/src/milling_surface_extraction.rs:1218,1222`
- **`sc_occ::BRepLib::breplib::BuildPCurveForEdgeOnPlane`** / **`OrientClosedSolid`**: `d2cnc-classifier/src/geometry_loader.rs:17,875`, `d2cnc-lathe-cam` (`contact_enclosure.rs:18,195`, `helical_sweep.rs:22,342`)
- **`sc_occ::BRepTools::{breptools, BRepTools_WireExplorer}`** (`OuterWire`, `UVBounds`, `WriteToString`, `ReadFromString`, `Write`, `WriteWithVersion`, `Read`): `d2cnc-classifier` (`contour_curves.rs:13`, `sheet_metal/part_02.rs:9`, `sheet_unfold/part_02.rs:6`, `through_profile.rs:13`), `d2cnc-lathe-cam` (11 files), `d2cnc-milling-cam` (`brep_feature_extractor.rs:878`, `milling_corners.rs:416`, `milling_surface_extraction.rs:949`).

#### `CAP-07` — Tessellation & Mesh Extraction
- **`sc_occ::BRepMesh::BRepMesh_IncrementalMesh`** + **`BRep_Tool::{Triangulation, PolygonOnTriangulation}`** + **`BRep::Poly_Triangulation`** + **`breptools::Clean`**:
  - **Callers:** `d2cnc-classifier/src/mesh2d.rs:10-11`, `d2cnc-lathe-cam/src/contact_evidence.rs:10,13`, `d2cnc-milling-cam` (`milling_program_check.rs:900,959,970,981`, `milling_surface_extraction.rs:945,948,949`, `milling_surface_finish.rs:313,346,399`).

#### `CAP-08` — 3D Primitives, Sweeps, Lofts & Revolves (`solid-modeling`-gated)
- **`sc_occ::BRepPrimAPI::{MakeBox, MakeCylinder, MakeCone, MakeRevol, MakePrism}`**:
  - **Callers:** `d2cnc-classifier` (`edm_features.rs:5169,5210`, `pmi/part_02.rs:1264`, `through_profile.rs:12`), `d2cnc-lathe-cam` (19 `src/` files + 8 `tests/` files), `d2cnc-milling-cam` (7 test files).
- **`sc_occ::BRepBuilderAPI::{MakeVertex, MakeEdge, MakeWire, MakePolygon, MakeFace, MakeSolid, Sewing}`**:
  - **Callers:** `d2cnc-classifier` (`edm_features.rs:5207-5209`, `pmi/part_01.rs:13`, `through_profile.rs:9`), `d2cnc-lathe-cam` (15 `src/` files + 7 `tests/` files), `d2cnc-milling-cam` (4 test files).
- **`sc_occ::BRepOffsetAPI::{MakePipeShell, ThruSections}`**:
  - **Callers:** `d2cnc-lathe-cam` (`helical_sweep.rs:23,365`, `intended_contact.rs:15,64`, `thread_pose.rs:9,104`, `thread_sweep.rs:28,771`).

#### `CAP-09` — 3D/2D Booleans, Planar Sections, Defeaturing & Domain Unification (`solid-modeling`-gated)
- **`sc_occ::BRepAlgoAPI::{Fuse, Cut, Common, Section}`**:
  - **Callers:** `d2cnc-classifier` (`edm_features.rs:5168`, `pmi/part_02.rs:1263`, `through_profile.rs:8`), `d2cnc-lathe-cam` (15 `src/` files + 5 `tests/` files), `d2cnc-milling-cam` (4 test files: `cross_drill_cones_and_revolved_bspline.rs:23`, `horizontal_open_step_fillets_2333.rs:23`, `issue_2338_milling_cones_and_holes.rs:30`, `near_standard_chamfer_and_orphan_csk.rs:277`).
- **`sc_occ::BRepAlgoAPI::BRepAlgoAPI_Defeaturing`**:
  - **Callers:** `d2cnc-lathe-cam/src/v1_engine/part_01.rs:17,1503` (calls `solidcore::blend::feature_executive::{FeatureExecutive, RebuildBrepType, remove_patch_rims}`).
- **`sc_occ::BOPAlgo::{BOPAlgo_PaveFiller, BOPAlgo_CheckerSI}`**:
  - **Callers:** `d2cnc-lathe-cam/src/stock_boolean.rs:6,38`, `d2cnc-lathe-cam/src/volume_check.rs:12,471`.
- **`sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain`** (`solidcore_ops::stitch::merge_faces` + `BRepTools_History`):
  - **Callers:** `d2cnc-classifier` (`sheet_metal/part_02.rs:11,1913`, `through_profile.rs:16,383`), `d2cnc-lathe-cam` (`axial_holes/part_01.rs:3011`, `banded_target.rs:15`, `groove_fit.rs:18`, `knurl_features.rs:16`, `meridian_replay.rs:35,1627`, `milling_features.rs:14`, `modeled_threads.rs:20`, `part_grooves.rs:18`, `second_setup.rs:13`, `tailstock.rs:13`, `turning_arcs.rs:19`, `turning_axis.rs:4`, `turning_solid_replay.rs:9`, `v1_engine/part_01.rs:28,1077`).

#### `CAP-10` — STEP Export (`solid-modeling`-gated)
- **`sc_occ::STEPControl::{STEPControl_Writer, STEPControl_AsIs}`**:
  - **Callers:** `d2cnc-cad/src/lib.rs:440-442`, `d2cnc-classifier` (`assembly_split.rs:15`, `edm_features.rs:5171,5213`, `pmi/part_02.rs:1266`), `d2cnc-lathe-cam` (`groove_fit.rs:17`, `knurl_features.rs:15`, `modeled_threads.rs:19`, `part_grooves.rs:17`, `section_target.rs:483,561`, `tailstock.rs:12`, `v1_engine/part_01.rs:27`, `v1_engine/part_07.rs:15`), `d2cnc-milling-cam` (7 test files), `design2cnc/src/session.rs:269-271`.

---

## 3. `sc-occ` Shim Audit (`crates/sc-occ/src/`)

### 3.1 Classification Key
Every module in `crates/sc-occ/src/sc/*.rs` (plus `src/lib.rs` and `src/calls_tests.rs`) is tagged with:
- **(a) Active downstream-called:** Directly imported/called by non-`sc-occ` Design2CNC crates (or returned as a live type whose methods are called downstream).
- **(b) `solid-modeling`-gated:** Contains `#[cfg(feature = "solid-modeling")]` (or `#[cfg(not(feature = "solid-modeling"))]`) gates; actively enabled in `default`, `native`, `full-processes`, `full-3d-sim`, and `design2cnc/wasm`.
- **(c) `calls_tests.rs`-only:** Symbols exercised only in `crates/sc-occ/src/calls_tests.rs` (not called by downstream crates).
- **(d) Unused / pure-stub shim:** Symbols/methods never called downstream or in `calls_tests.rs`, or shim bodies that are no-ops / empty-table placeholders.

### 3.2 Complete `crates/sc-occ/src/` Module Audit Table

| `sc-occ` File / Module | Cap | Underlying `solidcore*` (`374713f`) Calls & Types | Status Tag | Active Downstream Callers / Notes |
|---|---|---|---|---|
| `src/lib.rs` | `CAP-02` | Re-exports `pub use solidcore_ops;`, `pub use solidcore_record;`, `pub use sc::*;` | **(a)** | `d2cnc-classifier` tests (`circular_sheet_slots_tests.rs`, `contour_curves.rs`, `eccentric_turning_tests.rs`, `recess_openings_tests.rs`, `solidcore_tests.rs`, `through_profile.rs`), `d2cnc-cad` |
| `src/calls_tests.rs` | `CAP-01,04,05,06,07,08` | Unit tests covering `BRepMesh`, `Triangulation`, `PolygonOnTriangulation`, `GeomAPI_ProjectPointOnSurf`, `BRepGProp_Face`, `BRepLProp_SLProps`, `breptools::Clean`, `gp_Trsf::is_rigid_proper`, `BRepBuilderAPI_Transform` | **(c)** | Contains `calls_tests`-only assertions on `Clean_with_force`, `LowerDistance`, `NearestPoint`, `SetTransformation`, `SetRotation` |
| `src/sc/ffi.rs` | `CAP-01` | `OccError`, `OccResult`, `occt_version()` (`"solidcore-1.0.1"`) | **(a)** | `occt_version()` called by `d2cnc-classifier/geometry_loader.rs:63` and `d2cnc-lathe-cam/replay_journal.rs:7,178`; `OccError`/`OccResult` used by `d2cnc-milling-cam` (`brep_feature_extractor.rs:63`, `machining_feature_recognition.rs:312`, `machining_frame.rs:548`, `milling_surface_extraction.rs:960-961`) and `d2cnc-cad` |
| `src/sc/Bnd.rs` | `CAP-05` | Pure-Rust AABB (`Bnd_Box`); used by `BRepBndLib` | **(a)** | `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam`, `design2cnc`. Unused method: `SetGap` **(d)** |
| `src/sc/BOPAlgo.rs` | `CAP-09` | `BOPAlgo_PaveFiller` (validates `body_and_order`), `BOPAlgo_CheckerSI` (`sc_body.check(CheckLevel::Geometry)`); uses `solidcore_ops::CheckLevel` | **(a)** | `d2cnc-lathe-cam/{stock_boolean.rs, volume_check.rs}`. Note: `PaveFiller` does not perform actual boolean paving; `BRepAlgoAPI_Cut::new_with_filler` runs standard `boolean()` |
| `src/sc/BRep.rs` | `CAP-02,04,07` | `BRep_Tool`, `BRep_Builder`, `Poly_Triangulation`, `Poly_PolygonOnTriangulation`; uses `solidcore_record::brep::Loop`, `Curve2::Spline`, `solidcore_convert::curve`, `solidcore::eval::CurveEval` | **(a)** | `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam`. Unused methods: `BRep_Tool::IsClosedShape`, `BRep_Builder::UpdateFace` **(d)** |
| `src/sc/BRepAdaptor.rs` | `CAP-04` | `BRepAdaptor_Surface`, `BRepAdaptor_Curve`, `BRepAdaptor_Curve2d`; uses `solidcore_convert::{surface, curve}`, `solidcore::eval::{SurfaceEval, CurveEval}`, `solidcore_record::brep::{Curve, Frame, Surface}` | **(a)** | `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam`, `design2cnc`. Unused type/methods: `Adaptor3d_Curve` **(d)**, `BasisCurve` **(d)**, `try_IsClosed` **(d)**, `NbIntervals` **(d)** |
| `src/sc/BRepAlgoAPI.rs` | `CAP-09` | `Fuse`, `Cut`, `Common`, `Section`, `Defeaturing`; uses `solidcore_ops::boolean::{boolean, boolean2d, union_all, BooleanOp}`, `solidcore_ops::{Body, Order}`, `solidcore_record::brep::{Curve, Loop, Surface}`, `solidcore::topology::brep::planar_section::{create_planar_section_curves, PlanarSectionOptions, SectionOutputs}`, `solidcore::blend::feature_executive::{remove_patch_rims, FeatureExecutive, RebuildBrepType}`, `solidcore::curve::curve::{Curve, CurveKind}`, `solidcore::Kernel` | **(a), (b)** | `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam` tests. All `Build`/`Shape` modeling paths gated on `#[cfg(feature = "solid-modeling")]` |
| `src/sc/BRepBndLib.rs` | `CAP-05` | `brepbndlib::Add/Add_with/AddOptimal/AddOptimal_with`; uses `solidcore::query::api_queries::face_bounding_box`, `solidcore::eval::{CurveEval, SurfaceEval}`, `solidcore_convert::{curve, surface}`, `solidcore_record::brep::{Curve, Loop, Shell, Surface}`, `solidcore::Kernel` | **(a)** | `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam`, `design2cnc`. Unused: `AddClose` **(d)** |
| `src/sc/BRepBuilderAPI.rs` | `CAP-01,02,08,09` | `MakeVertex`, `MakeEdge`, `MakeWire`, `MakePolygon`, `MakeFace`, `MakeSolid`, `Transform`, `Copy`, `Sewing`; uses `solidcore_ops::sweep::{self, Curve}`, `solidcore_ops::{boolean, stitch, trim::remove_faces, Body}`, `solidcore_convert::curve`, `solidcore_record::brep::{Curve, Surface}`, `solidcore::eval::CurveEval` | **(a), (b)** | `MakeVertex`/`MakeEdge`/`MakeWire`/`MakePolygon`/`Transform`/`Copy` always active **(a)**; `MakeFace` planar body materialization, `MakeSolid`, `Sewing`, and `shape_to_solidcore_body` are **(b)** `solid-modeling`-gated. Unused: `from_circ_params`, `from_curve_params`, `AddList`, `from_pln`, `from_surface_wire` **(d)** |
| `src/sc/BRepCheck.rs` | `CAP-03` | `BRepCheck_Analyzer` (`check_brep(kernel, brep, CheckLevel::Level0)` + `solidcore::Kernel`) | **(a)** | `d2cnc-classifier`, `d2cnc-lathe-cam`. Unused: `new_with` **(d)** |
| `src/sc/BRepClass.rs` | `CAP-06` | `BRepClass_FaceClassifier`; uses `solidcore::eval::CurveEval`, `solidcore_convert::curve`, `solidcore_record::brep::{Curve, Loop, Surface}` | **(a)** | `d2cnc-classifier/through_profile.rs`, `d2cnc-lathe-cam/meridian_replay.rs`. Unused: `new_2d` **(d)** |
| `src/sc/BRepClass3d.rs` | `CAP-06` | `BRepClass3d_SolidClassifier`; uses `solidcore_ops::measure::PointClass`, `Body::{classify_point, classify_points}` | **(a)** | `d2cnc-lathe-cam` (4 files), `d2cnc-milling-cam/machining_feature_recognition.rs` |
| `src/sc/BRepExtrema.rs` | `CAP-06` | `BRepExtrema_DistShapeShape`; uses `solidcore::eval::CurveEval`, `solidcore_convert::curve`, `solidcore_ops::measure::PointClass`, `Body::{closest_faces, closest_to_point, boundary_distance}` | **(a)** | `d2cnc-classifier/pmi/part_01.rs`, `d2cnc-lathe-cam` (4 files) |
| `src/sc/BRepGProp.rs` | `CAP-04,05` | `brepgprop`, `BRepGProp_Face`; uses `solidcore::mass::integrator::properties::{face_area, region_material}`, `solidcore::eval::CurveEval`, `solidcore::Kernel`, `solidcore_convert::curve`, `solidcore_record::brep::{Curve, Loop, Surface}`, `Body::{volume, area, mass_properties}` | **(a)** | `d2cnc-cad` tests, `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam`, `design2cnc`. Unused: `VolumeProperties_with`, `new_with_span` **(d)** |
| `src/sc/BRepLib.rs` | `CAP-06` | `breplib::{BuildCurve3d, BuildCurves3d, BuildPCurveForEdgeOnPlane, OrientClosedSolid}`; uses `solidcore_record::brep::{Curve, Curve2, Surface}`, `solidcore_convert::curve`, `solidcore::eval::CurveEval`, `Body::volume` | **(a), (d)** | `BuildPCurveForEdgeOnPlane` (`geometry_loader.rs:875`), `OrientClosedSolid` (`contact_enclosure.rs:195`), `BuildCurve3d` (`helical_sweep.rs:342`, no-op stub returning `Ok(true)`). `BuildCurves3d` unused **(d)** |
| `src/sc/BRepLProp.rs` | `CAP-04` | `BRepLProp_SLProps` (wraps `BRepAdaptor_Surface::D1` + finite-difference / curvature evaluation) | **(a)** | `d2cnc-classifier/edge_convexity.rs`, `d2cnc-milling-cam/milling_surface_finish.rs` |
| `src/sc/BRepMesh.rs` | `CAP-07` | `BRepMesh_IncrementalMesh`; uses `solidcore_tess::{plan, MeshTolerance}`, `solidcore::eval::CurveEval`, `solidcore_convert::curve`, `solidcore_record::brep::*` | **(a)** | `d2cnc-classifier/mesh2d.rs`, `d2cnc-lathe-cam/contact_evidence.rs`, `d2cnc-milling-cam` (`milling_program_check.rs`, `milling_surface_extraction.rs`) |
| `src/sc/BRepOffset.rs` | `CAP-04` | `BRepOffset_Analyse`, `BRepOffset_ListOfInterval`, `BRepOffset_Interval`, `BRepOffset_ListIteratorOfListOfInterval` (edge dihedral convexity); uses `solidcore::mass::integrator::properties::region_material`, `solidcore::query::api_queries::face_normal_at_edge`, `solidcore::topology::{face::p2, Brep, FaceId, FaceuseId, RegionId}`, `solidcore_record::brep::Loop`, `solidcore::Kernel` | **(a)** | `d2cnc-classifier/edge_convexity.rs` (note: does NOT use `solidcore-offset` crate) |
| `src/sc/BRepOffsetAPI.rs` | `CAP-08` | `BRepOffsetAPI_ThruSections`, `BRepOffsetAPI_MakePipeShell`; uses `solidcore_ops::sweep::{self, Curve, SweepFrame}` (`loft`, `screw_sweep`, `sweep_placed`), `solidcore_ops::boolean::union_all`, `solidcore_convert::curve`, `solidcore::eval::CurveEval` | **(a), (b)** | `d2cnc-lathe-cam/{helical_sweep.rs, intended_contact.rs, thread_pose.rs, thread_sweep.rs}`; `Build` gated on `solid-modeling`. Unused: `SetMode`, `SetModeAx2` **(d)** |
| `src/sc/BRepPrimAPI.rs` | `CAP-08` | `MakeBox`, `MakeCylinder`, `MakeCone`, `MakeRevol`, `MakePrism`; uses `solidcore_ops::{make_box, make_cone, make_cylinder, Body}`, `solidcore_ops::sweep::{self, Curve, DraftCorner}` (`extrude`, `revolve`), `solidcore_ops::boolean::{boolean, BooleanOp}` | **(a), (b)** | `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam` tests; constructors gated on `solid-modeling`. Unused: `MakeRevol::new_full` **(d)** |
| `src/sc/BRepTools.rs` | `CAP-02,06,07` | `breptools` (`WriteToString`/`ReadFromString` via `serde_json` on `Brep`, `Write`/`Read`, `OuterWire`, `UVBounds`, `Clean`), `BRepTools_WireExplorer`, `BRepTools_History`; uses `solidcore_ops::Body` | **(a)** | `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam`. `Clean_with_force` **(c)** (`calls_tests.rs`-only); `History::IsRemoved` **(d)** |
| `src/sc/BRepTopAdaptor.rs` | `CAP-06` | `BRepTopAdaptor_FClass2d` (2D UV point-in-face classifier); uses `solidcore_record::brep::Loop` | **(a)** | `d2cnc-lathe-cam/meridian_section.rs` |
| `src/sc/ChFiDS.rs` | `CAP-04` | `ChFiDS_TypeOfConcavity` enum (`Concave`, `Convex`, `Tangential`, `FreeBound`, `Other`, `Mixed`) | **(a)** | `d2cnc-classifier/edge_convexity.rs` (`FreeBound`/`Other`/`Mixed` unused **(d)**) |
| `src/sc/ElSLib.rs` | `CAP-04` | `elslib::{PlaneParameters, CylinderParameters, ConeParameters, SphereParameters, TorusParameters}` | **(a)** | `d2cnc-lathe-cam/meridian_section.rs` |
| `src/sc/GC.rs` | `CAP-04` | `GC_MakeArcOfCircle` (`from_3pnts`, `IsDone`, `Value`); uses `solidcore_record::brep::{Curve, Frame}` | **(a)** | `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam` tests. Unused: `from_circ_params`, `from_circ_pnts` **(d)** |
| `src/sc/GCPnts.rs` | `CAP-04` | `GCPnts_QuasiUniformDeflection` (wraps `BRepAdaptor_Curve`) | **(a)** | `d2cnc-lathe-cam/view2d.rs`, `d2cnc-milling-cam/brep_feature_extractor.rs`. Unused: `try_NbPoints`, `try_Parameter` **(d)** |
| `src/sc/Geom.rs` | `CAP-04` | `Geom_Surface`, `Geom_Plane`, `Geom_CylindricalSurface`, `Geom_Curve`, `Geom_BSplineSurface`, `Geom_BezierSurface`, `Geom_BSplineCurve`, `Geom_BezierCurve`; uses `solidcore::eval::{CurveEval, SurfaceEval}`, `solidcore_convert::{surface, curve}`, `solidcore_record::brep::{Curve, Surface}` | **(a)** | `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam`. Unused: `Geom_BSplineCurve::NbKnots` **(d)**, `Geom_BSplineCurve::Knots` **(d)** |
| `src/sc/Geom2d.rs` | `CAP-04` | `Geom2d_Curve`, `Geom2d_Line`, `Geom2d_TrimmedCurve`; uses `solidcore::eval::SurfaceEval`, `solidcore_convert::surface`, `solidcore_record::brep::{Curve2, Surface}` | **(a)** | `d2cnc-lathe-cam/{helical_sweep.rs, meridian_section.rs}` |
| `src/sc/Geom2dAPI.rs` | `CAP-06` | `Geom2dAPI_InterCurveCurve` (2D curve-curve intersection) | **(a)** | `d2cnc-lathe-cam/meridian_section.rs` |
| `src/sc/GeomAbs.rs` | `CAP-04` | `GeomAbs_SurfaceType`, `GeomAbs_CurveType`, `GeomAbs_Shape` | **(a)** | `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam`, `design2cnc`. `GeomAbs_Shape` is **(d)** (internal `BRepAdaptor.rs` param only) |
| `src/sc/GeomAPI.rs` | `CAP-06` | `GeomAPI_ProjectPointOnSurf`; uses `solidcore_record::brep::Surface` + `Geom_Surface` | **(a)** | `d2cnc-milling-cam/milling_surface_extraction.rs`. `LowerDistance`/`NearestPoint` are **(c)** (`calls_tests.rs`-only) |
| `src/sc/GeomLib.rs` | `CAP-04` | `GeomLib_IsPlanarSurface`; uses `solidcore_record::brep::Surface` | **(a)** | `d2cnc-classifier/geometry_loader.rs:795` |
| `src/sc/GeomLProp.rs` | `CAP-04` | `GeomLProp_SLProps` | **(a)** | `d2cnc-classifier/geometry_loader.rs:804` |
| `src/sc/gp.rs` | `CAP-01` | `gp_Pnt`, `gp_Pnt2d`, `gp_Dir`, `gp_Dir2d`, `gp_Vec`, `gp_Ax1`, `gp_Ax2`, `gp_Ax3`, `gp_Pln`, `gp_Lin`, `gp_Circ`, `gp_Cylinder`, `gp_Cone`, `gp_Sphere`, `gp_Torus`, `gp_Elips`, `gp_Trsf`; uses `solidcore_record::brep::Frame` & SolidCore row-vector 4x4 matrix conversions | **(a)** | All geometry crates; `SetTransformation` & `SetRotation` are **(c)** (`calls_tests.rs`-only); `from_ax2`, `try_Value` are **(d)** |
| `src/sc/GProp.rs` | `CAP-05` | `GProp_GProps`, `GProp_PrincipalProps`; uses `solidcore::geom::matrix::Matrix` | **(a)** | `d2cnc-cad`, `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam`, `design2cnc` |
| `src/sc/IFSelect.rs` | `CAP-03` | `IFSelect_ReturnStatus` (`IFSelect_RetDone` active; `RetVoid`/`RetError`/`RetFail`/`RetStop` unused) | **(a)** | `d2cnc-cad`, `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam` |
| `src/sc/IntCurvesFace.rs` | `CAP-06` | `IntCurvesFace_ShapeIntersector`; uses `solidcore::query::{face_line_hits, api_queries::face_bounding_box}`, `solidcore::{Brep, FaceId, Kernel, Point3, Vec3}`, `solidcore_convert::brep::to_kernel`, `solidcore_record::brep::Surface` | **(a)** | `d2cnc-lathe-cam/thread_extraction.rs:579,598`. Unused: `try_{U,V,W}Parameter` **(d)** |
| `src/sc/Interface.rs` | `CAP-03` | `Interface_Static` (process-global STEP unit/schema string registry) | **(a)** | `d2cnc-classifier/assembly_split.rs`, `d2cnc-lathe-cam/v1_engine/part_07.rs`, `d2cnc-milling-cam/milling_surface_extraction.rs`. Unused: `SetIVal`, `IVal`, `SetRVal`, `RVal` **(d)** |
| `src/sc/ShapeFix.rs` | `CAP-03` | `ShapeFix_Face` (`FixOrientation` via `solidcore_ops::sweep::planar_faces` on standalone planar faces) | **(a), (b)** | `d2cnc-lathe-cam/{material_regions.rs, meridian_replay.rs}`; gated on `solid-modeling` |
| `src/sc/ShapeUpgrade.rs` | `CAP-09` | `ShapeUpgrade_UnifySameDomain` (`Build` via `solidcore_ops::stitch::merge_faces` + `BRepTools_History`) | **(a), (b)** | `d2cnc-classifier`, `d2cnc-lathe-cam`; gated on `solid-modeling` |
| `src/sc/STEPCAFControl.rs` | `CAP-03` | `STEPCAFControl_Reader` (delegates to `STEPControl_Reader`, copies `free_shapes` & `one_shape` into `TDocStd_Document`; `Set{GDT,Name,Color,Layer,Props}Mode` stored only, GD&T tables unpopulated) | **(a)** (partial stub) | `d2cnc-classifier/pmi/{mod.rs, part_01.rs}` (shape transfer works; GD&T extraction falls back to Part-21 `StepText`) |
| `src/sc/STEPControl.rs` | `CAP-03,10` | `STEPControl_Reader`, `STEPControl_Writer`, `STEPControl_AsIs`; uses `solidcore_step::{p21, topology, units}`, `solidcore_ops::step_assembly::placed_bodies`, `solidcore_ops::pcurve::{self, TrimFace, Trims}`, `solidcore_ops::Body`, `solidcore_record::brep::*`, `solidcore_record::step::product`, `solidcore_convert::brep::{to_kernel_with_bare_uses, to_record}`, `solidcore::surface::surface::{p4::NoObject, p5::DropPointOptions}`, `solidcore::topology::edge`, `solidcore::kernel::CancelToken`, `solidcore_step::write::product::{self, ExportBody, Header}` (`solid-modeling`-gated) | **(a), (b)** | Reader always active **(a)**; `STEPControl_Writer::Transfer` / `write_to_bytes` / `Write` gated on `#[cfg(feature = "solid-modeling")]` **(b)** |
| `src/sc/TColStd.rs` | `CAP-04` | `TColStd_Array1OfReal` | **(d)** | **Zero** downstream callers; used only internally by `BRepAdaptor::Intervals` and `Geom_BSplineCurve::Knots` |
| `src/sc/TDF.rs` | `CAP-03` | `TDF_Label`, `TDF_LabelSequence`, internal `XcafDocData` | **(a)** (partial stub) | `d2cnc-classifier/pmi/part_01.rs` (`dimensions`/`geom_tols`/`datums` remain empty) |
| `src/sc/TDocStd.rs` | `CAP-03` | `TDocStd_Document` | **(a)** | `d2cnc-classifier/pmi/{mod.rs, part_01.rs}` |
| `src/sc/TopAbs.rs` | `CAP-02` | `TopAbs_ShapeEnum`, `TopAbs_Orientation`, `TopAbs_State`, `TopAbs_Reverse`, `TopAbs_Compose` | **(a)** | Downstream crates; `TopAbs_Reverse`/`TopAbs_Compose` internal-only **(d)** |
| `src/sc/TopExp.rs` | `CAP-04` | `TopExp_Explorer`, `topexp::{MapShapes, MapShapesAndAncestors, FirstVertex, LastVertex}`; uses `solidcore_record::brep::*` | **(a)** | Downstream crates; `new_avoid`, `ReInit`, `FirstVertex`, `LastVertex` unused downstream **(d)** |
| `src/sc/TopLoc.rs` | `CAP-01` | `TopLoc_Location` (`new`, `Transformation`, `Inverted`, `Multiplied`) | **(a)** | Downstream crates; `from_trsf`, `IsIdentity`, `try_Inverted`, `try_Multiplied` unused downstream **(d)** |
| `src/sc/TopoDS.rs` | `CAP-02` | `TopoDS_Shape`, `ShapeBody`, `topods`; uses `solidcore_ops::{Body, Order, query::Query}`, `solidcore_record::brep::*`, `solidcore::geom::step_matrix::IDENTITY` | **(a)** | All geometry crates; `from_solidcore_solid`, `from_solidcore_placed_solid`, `solidcore_body`, `IsPartner`, `IsEqual`, `try_Located`, `TopoDS_Compound_new` unused downstream **(d)** |
| `src/sc/TopTools.rs` | `CAP-02` | `TopTools_IndexedMapOfShape`, `TopTools_IndexedDataMapOfShapeListOfShape`, `TopTools_ListOfShape`, `TopTools_ListIteratorOfListOfShape`, `TopTools_FormatVersion_VERSION_1` | **(a)** | `d2cnc-classifier`, `d2cnc-lathe-cam`, `d2cnc-milling-cam`; `FindFromKey` unused **(d)** |
| `src/sc/TransferBRep.rs` | `CAP-03` | `transferbrep::{ShapeResult, ModelNbEntities, EntityIdentLabel}` | **(a)** | `d2cnc-classifier/pmi/part_01.rs:1525-1536` (resolves STEP `#entity_id` to transferred B-Rep face/edge shapes) |
| `src/sc/XCAFApp.rs` | `CAP-03` | `XCAFApp_Application::{GetApplication, InitDocument}` (no-op initializer) | **(a)** (pure stub) | `d2cnc-classifier/pmi/part_01.rs:1018-1019` |
| `src/sc/XCAFDimTolObjects.rs` | `CAP-03` | `Tool`, `GeomToleranceObjectSequence`, `DatumObjectSequence`, `DataMapOfToleranceDatum`, `DimensionObject`, `GeomToleranceObject`, `DatumObject`, `xcaf_dimtol_enum_name` | **(a)** (partial stub) | `d2cnc-classifier/pmi/part_01.rs` calls enum lookup & getters; sequences are always empty because `STEPCAFControl_Reader` never populates GD&T objects |
| `src/sc/XCAFDoc.rs` | `CAP-03` | `XCAFDoc_DocumentTool`, `ShapeTool`, `DimTolTool`, `Dimension`, `Datum` | **(a)** (partial stub) | `d2cnc-classifier/pmi/part_01.rs` (`ShapeTool` active; `DimTolTool`/`Dimension`/`Datum` read empty GD&T vectors) |

---

## 4. Excluded SolidCore Surface Table (Reconciling `374713f` and `1223d629`)

### 4.1 Revision Mapping Summary
- **`374713f` (32 crates):** Modularized workspace where `solidcore` (`1` file) re-exports `solidcore-kernel` (`799` files) plus 12 domain subcrates (`solidcore-blend`, `solidcore-deform`, `solidcore-develop`, `solidcore-faceted`, `solidcore-forms`, `solidcore-hlr`, `solidcore-local`, `solidcore-meshfit`, `solidcore-numerics`, `solidcore-offset`, `solidcore-sweep`, `solidcore-threads`), alongside foundation/interchange/tooling crates.
- **`1223d629` (`C:\Users\Rajesh\dev\solidcore`, 14 crates):** Pre-split monolithic `solidcore` (`920` files) containing `blend`, `develop`, `hlr`, `mesh_reconstruction`, `mesh_reduce`, `offset`, `sweep`, `teeth`, `weld_symbol`, `cell_grid`, `profile`, etc., plus standalone `nurbs-grid-mesh`, `ssi`, `solidcore-ssi`, `step-export`, `solidcore-cadir`, `diagnostics`, `goldens`, `xtask`.

### 4.2 Excluded Crates & Modules

| Crate (`374713f`, 32 crates) | Equivalent in `1223d629` (14 crates) | Status in Design2CNC | Specific Required vs. Excluded Scope & Rationale |
|---|---|---|---|
| `solidcore-blend` (`172` src files) | `solidcore::blend` (`solidcore/src/blend/*`) | **SPLIT: 1 Module Required / Remainder Excluded** | **Required (`CAP-09`):** `solidcore::blend::feature_executive::{FeatureExecutive, RebuildBrepType, remove_patch_rims}` — used solely by `sc_occ::BRepAlgoAPI::BRepAlgoAPI_Defeaturing` (`d2cnc-lathe-cam/src/v1_engine/part_01.rs`).<br>**Excluded:** All fillet/chamfer creation solvers & modules (`fillet_executive`, `fillet_solver`, `fillet_standard_solver`, `fillet_custom_solver`, `fillet_corner`, `fillet_geom`, `fillet_intersector`, `fillet_outline`, `fillet_removal`, `fillet_tangent_rollover`, `chamfer_section`, `chamfer_side`, `blend_corner`, `blend_refusal`, `exact_round`, `band_room`, `chain_seams`, `carried_face`, `edge_support`, `fill_past_rim`, `fit_search`, `identify_fillet`, `law_corners`, `pinched_wall`, `rim_cone`, `run_out`, `seam_pieces`, `straight_wedge`, `tangent_seam`, `touching_faces`, `wall_carried_down`, `weld_bead`) and `solidcore-kernel/src/blend/*` (`blend_setback`, `definition_check`, `fillet_classification`, `fillet_cliff_overflow`, `fillet_law`, `fillet_overflow`, `fillet_section`, `foot_blend`, `hcr`, `round_room`). Zero fillet/chamfer creation calls exist in Design2CNC. |
| `solidcore-deform` (`4` src files) | *(Added post-`1223d629`)* | **Excluded** | Space deformations / surface morphing (`deform` module). Never called by Design2CNC or `sc-occ`. |
| `solidcore-develop` (`17` src files) | `solidcore::develop` | **Excluded** | Developable surface unrolling/refolding (`develop`). Design2CNC performs sheet-metal unfolding directly in `d2cnc-classifier/src/sheet_unfold/` using bend deductions and `BRepAdaptor`/`TopExp`. |
| `solidcore-faceted` (`20` src files) | `solidcore::mesh_reduce` + faceted exchange | **Excluded** | Faceted interchange repair & mesh decimation (`faceted_exchange`, `mesh_reduce`). Never called by Design2CNC (`solidcore_ops::faceted` / `reduce_mesh` unused). |
| `solidcore-forms` (`13` src files) | *(Added post-`1223d629`)* | **Excluded** | Subdivision control cages, Catmull-Clark, pipe networks, form curves (`form_cage`, `form_curves`, `form_match`, `form_pipe`, `form_subdivision`, `form_symmetry`). Never called by Design2CNC. |
| `solidcore-hlr` (`10` src files) | `solidcore::hlr` | **Excluded** | Exact orthographic hidden-line removal (`hlr`). Never called by Design2CNC. |
| `solidcore-local` (`4` src files) | *(Split from `solidcore`)* | **Excluded** | `gap_wedge`, `line_split`, `vertex_chamfer`. Never called directly by Design2CNC or `sc-occ`. |
| `solidcore-meshfit` (`12` src files) | `solidcore::mesh_reconstruction` | **Excluded** | Triangle-mesh-to-B-Rep analytic/planar reconstruction. Never called by Design2CNC. |
| `solidcore-offset` (`70` src files) | `solidcore::offset` (+ `topology`) | **Excluded** | 3D face/sheet/shell offsetting, thickening, hollowing, draft (`offset_faces`, `offset_sheet`, `offset_surface`, `shell`, `thicken`, `thicken_closed`, `draft`). Note: `sc_occ::BRepOffset::BRepOffset_Analyse` is edge dihedral convexity inspection using `solidcore_kernel::{mass, query, topology}`, NOT `solidcore-offset`. |
| `solidcore-threads` (`63` src files) | `solidcore::teeth` *(expanded)* | **Excluded** | Parametric screw-thread standard catalogue, tap-drill rules, and kernel thread modeling (`threads`). Design2CNC detects threads in `d2cnc-lathe-cam/src/{thread_extraction, thread_geometry, modeled_threads}.rs` via `IntCurvesFace`/`BRepAdaptor` and builds thread solids via `BRepOffsetAPI_MakePipeShell` (`sweep::screw_sweep`) / `ThruSections` (`sweep::loft`). |
| `solidcore-ssi` (`22` src files, workspace-only) | `ssi` (`18` files) + `solidcore-ssi` (`3` files) | **Excluded (Direct) / Internal SSI Required** | Standalone `solidcore-ssi` / `ssi` rational-patch SSI crate is workspace-only, not in `Cargo.lock`, and `solidcore-ssi/src/lib.rs:18` explicitly states nothing in `solidcore` calls it. However, `solidcore-kernel`'s internal SSI (`solidcore_kernel::intersect::*`) IS an internal prerequisite of `CAP-09` (booleans, planar sections) and `CAP-06` (ray/face hits). |
| `solidcore-step-export` (`6` src files, workspace-only) | `step-export` (`6` files) | **Excluded** | Workspace-only neutral STEP model writer (`FACETED_BREP` / `cadmpeg` model). Design2CNC uses `solidcore_step::write::product::{products, bodies}` (`CAP-10`), NOT `solidcore-step-export`. |
| `solidcore-cadir` (`6` src files, workspace-only) | `solidcore-cadir` (`6` files) | **Excluded** | CADIR schema 4 reader/writer for `cadmpeg_ir`. Never referenced by Design2CNC. |
| *(Not in `374713f`)* | `nurbs-grid-mesh` (`6` files) | **Excluded** | Dense NURBS grid mesher present in `1223d629`; absent from `374713f` and Design2CNC (`CAP-07` uses `solidcore_tess::plan`). |
| *(In `1223d629` `solidcore`)* | `solidcore::weld_symbol`, `solidcore::teeth` | **Excluded** | Weld symbol and gear-tooth primitives; never referenced by Design2CNC. |
| `diagnostics`, `goldens`, `xtask` | `diagnostics`, `goldens`, `xtask` | **Excluded (Runtime) / Reference Only (R3)** | SolidCore internal test runner, fixture diffing, and build tasks; excluded from runtime Blood port, inventoried in Milestone 3 (`03_test_and_golden_mapping.md`) for test/golden verification targets. |
| `solidcore-ops` unused modules | `solidcore-ops` (subset) | **Excluded** | Unused `solidcore-ops` modules: `bead`, `blend*`, `bspline`, `cap`, `cone_gap`, `conic_projection`, `constraint`, `continuity`, `curve_fit`, `curve_gap`, `curve_knots`, `curve_plane`, `curve_sweep`, `cylinder_circle`, `cylinder_wall`, `datum`, `develop`, `dome`, `dxf`, `edge_contacts`, `endpoint_incidence`, `eval_curve`, `eval_surface`, `extend`, `extended_levels`, `faceted*`, `facing_trough`, `file` (`.smb`), `fit_projection`, `foot_blend`, `footprint`, `form_*`, `gap_wedge`, `heal`, `hlr`, `joint_*`, `label`, `like_features`, `line_split`, `lines`, `lump`, `mesh_*`, `mid_*`, `morph`, `network`, `offset`, `ordered_solve`, `outline`, `parameter_line`, `path_plane`, `pick`, `point_identity`, `probe`, `profile`, `provenance`, `pull_side`, `rational_rim`, `round_end`, `ruled_strip`, `section_*`, `sketch_arc`, `spline*`, `split`, `swept_volume`, `symmetry`, `tangent`, `threads`, `untrim`, `vertex_*`, `wall_scan`, plus `make_sphere`/`make_torus`/`make_wedge`. |
