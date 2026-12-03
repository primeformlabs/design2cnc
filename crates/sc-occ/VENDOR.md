# sc-occ in D2O: Pure-Rust SolidCore 1.0.1

State: **100% Pure-Rust SolidCore 1.0.1** (absorbed from `step-classifier` `solidcore_migration` + D2O additions).

- Zero C++ files, zero `native/`, zero `build.rs`, zero `cc` dependency, zero OpenCASCADE links.
- Re-exports `solidcore_record` and `solidcore_ops` for zero-copy `Arc<solidcore_record::brep::Brep>` entry points.
- Includes pure-Rust SolidCore implementations of all D2O additions:
  - `BRep`: `Poly_Triangulation::{Deflection, HasUVNodes, UVNode}`, `Poly_PolygonOnTriangulation::{NbNodes, Node}`, `BRep_Tool::{PolygonOnTriangulation, IsClosedShape}`
  - `BRepGProp`: `BRepGProp_Face::{new, new_with_span, Normal}`
  - `BRepLProp`: `BRepLProp_SLProps::{IsCurvatureDefined, MinCurvature, MaxCurvature}`
  - `BRepTools`: `breptools::{Clean, Clean_with_force}`
  - `GeomAPI`: `GeomAPI_ProjectPointOnSurf::{new, IsDone, NbPoints, LowerDistance, LowerDistanceParameters, NearestPoint}`
  - `gp`: `gp_Dir::Transformed`, `gp_Vec::Transformed`
  - `calls_tests.rs`: box mesh/projection/normal/curvature/Clean test
