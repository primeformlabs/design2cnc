# Design2CNC Pure-Blood CAD Kernel (`blood/`)

First-principles implementation of the Design2CNC B-Rep, STEP AP214/AP242, watertight tessellation, WebAssembly ABI, and native CLI stack in Blood (`v0.0.22`).

## Workspace Packages

| Package | Path | Capabilities | Responsibility |
| --- | --- | --- | --- |
| `d2cnc_brep_core` | `brep_core/` | `caps: []` | Exact/robust geometry & predicates, SoA B-Rep topology store, linear validation tokens (`UncheckedBrep -> ValidatedBrep`), CSR adjacency, curve/surface evaluation & edge convexity, Gauss-Kronrod quadrature, tight bboxes & mass properties, facing plane/cylinder pairs, point/ray/extrema queries, primitives/extrusions/revolutions/sewing, sweeps & lofts, 2D booleans & planar sectioning, SSI curves, 3D solid booleans, and defeaturing/same-domain unification. |
| `d2cnc_step_core` | `step_core/` | `caps: []` | Pure ISO 10303-21 (Part 21) parser, SI/imperial unit & uncertainty context, assembly occurrence transforms, AP242 PMI & provenance linking, STEP-to-B-Rep solid builder, and (in Wave 6A) STEP writer/export. |
| `d2cnc_tess_core` | `tess_core/` | `caps: []` | Two-phase linear tessellation planner (`UncheckedTessPlan -> CertifiedMesh`) with shared seam edge polylines, watertightness/orientation auditing, flat BVH3D acceleration, raycast/closest-point/drop-cutter queries, and covariance/Jacobi OBB computation. |
| `d2cnc_wasm` | `wasm/` | `caps: []`, `test_caps: []` | Pure-Blood `@export` WebAssembly/C-ABI JSON bridge (`d2cnc_version`, `d2cnc_inspect_step`, `d2cnc_tessellate_step`, `d2cnc_section_step`, `d2cnc_boolean_demo`) with deterministic caller-sized output buffers. |
| `d2cnc_cli` | `cli/` | `[.Fs, .Env, .Stdio, .Net, .Process]` | Thin `Host` CLI shell (`version`, `inspect`, `mesh`, `section`, `demo-boolean`, `help`) delegating all CAD logic to a pure `dispatch_pure` function. |

## Purity & Safety Boundaries

- **Core kernel, STEP, tessellation, and WASM ABI are strictly pure (`caps: []`).** No filesystem, network, environment, unsafe blocks, or global mutable state exist inside `d2cnc_brep_core`, `d2cnc_step_core`, `d2cnc_tess_core`, or `d2cnc_wasm`.
- **Linear safety tokens** enforce invariant checks at API boundaries (`UncheckedBrep -> ValidatedBrep`, `UncheckedTessPlan -> CertifiedMesh`).
- **Fuel-bounded solvers** thread explicit `CancelToken` budgets through iterative geometric, STEP, boolean, and tessellation algorithms.
- **WASM buffer protocol** writes UTF-8 JSON into `out[0..written]` and returns `written >= 0`, or writes nothing and returns `-(needed as i32)` when `out.len() < needed`.

## Common Commands

Run inside `blood/` (using WSL2 `Ubuntu-22.04` on Windows):

```sh
# Typecheck and ownership-check all packages
/home/rajesh/.local/blood/blood --db /tmp/blood_w6b check

# Lint all packages
/home/rajesh/.local/blood/blood --db /tmp/blood_w6b lint

# Run pure VM tests per package
/home/rajesh/.local/blood/blood --db /tmp/blood_w6b test -k d2cnc_brep_core --engine vm
/home/rajesh/.local/blood/blood --db /tmp/blood_w6b test -k d2cnc_step_core --engine vm
/home/rajesh/.local/blood/blood --db /tmp/blood_w6b test -k d2cnc_tess_core --engine vm
/home/rajesh/.local/blood/blood --db /tmp/blood_w6b test -k d2cnc_wasm --engine vm
/home/rajesh/.local/blood/blood --db /tmp/blood_w6b test -k d2cnc_cli --engine vm

# Build native CLI binary
/home/rajesh/.local/blood/blood --db /tmp/blood_w6b build cli/
```

## Wave 0–6 Architecture & Verification Summary

- **Wave 0–1 (Foundations):** Error/fuel ADT, 2D/3D geometry & rigid transforms, robust predicates, SoA B-Rep topology store, linear `ValidatedBrep` gate, CSR adjacency, analytic curves/surfaces, and Part 21 STEP parser + units + assemblies + AP242 PMI.
- **Wave 2 (Evaluation & STEP Import):** Curve/surface `D2` evaluation, edge convexity classification, Gauss-Kronrod quadrature, tight bboxes & divergence-theorem mass properties, opposing plane/cylinder face pairs, and full STEP-to-B-Rep builder with provenance.
- **Wave 3 (Queries & Tessellation):** UV/solid point classification, ray-face intersection, shape extrema, two-phase certified watertight tessellation, BVH3D, drop-cutter queries, and Jacobi OBB.
- **Wave 4 (Constructive Solid Modeling):** Analytic primitives, planar faces, prisms, revolutions, sewing, sweeps/lofts, 2D polygon booleans, and arbitrary planar sectioning.
- **Wave 5 (SSI, 3D Booleans & Defeaturing):** Surface-surface intersection curves, 3D `Fuse`/`Cut`/`Common` solid booleans (`union_all`), same-domain unification, and patch-rim face defeaturing with `ShapeHistory`.
- **Wave 6 (Packaging & Interfaces):** STEP writer/roundtrip (6A), pure WebAssembly JSON ABI `d2cnc_wasm` (`caps: []`), native CLI shell `d2cnc_cli`, and workspace documentation (6B).
