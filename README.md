# Design2CNC

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

**Open-source automated STEP-to-CNC CAM engine by [Design2Order](https://design2order.in), powered by [ClearNC](https://github.com/primeformlabs/clearnc) and written in 100% Pure-Blood.**

Design2CNC takes a raw 3D **STEP** file, material, machine profile, and tool crib and automatically produces:
1. **Manufacturing process classification** (3-axis milling, 3+2/5-axis milling, 2-axis CNC turning, turn-mill, sheet metal, laser cutting, wire/sinker EDM)
2. **Multi-setup CAM plans & manufacturability verdicts** (workholding, reach, corner radii, tool selection, feeds & speeds, zero-gouge collision guards)
3. **Human-readable, deterministic [ClearNC](https://github.com/primeformlabs/clearnc) programs** ready for verification and controller-specific G-Code generation

All from a **100% Pure-Blood codebase** with zero OpenCASCADE, zero Rust, zero GEOS, zero Python, and zero database dependencies — shipping as:
- **Browser WebAssembly module (`design2cnc.wasm`)** — zero-import client-side execution inside [ClearNC Studio](https://primeformlabs.github.io/clearnc/studio.html)
- **Standalone Native Linux CLI (`design2cnc`)** — pre-built Linux x86_64 binaries via GitHub Releases (or build from source with `blood`)

---

## Quickstart (CLI)

Download a pre-built Linux binary from [GitHub Releases](https://github.com/primeformlabs/design2cnc/releases) or build from source with the [Blood toolchain](https://blood-lang.org):

```bash
cd blood
blood build d2cnc_cli.main.main --release -o ../design2cnc
```

### 1. Inspect or classify a STEP file
```bash
design2cnc inspect examples/step/hard_jaw_pocket_plate.step
design2cnc classify examples/step/hard_jaw_pocket_plate.step
```

### 2. Compile a STEP file into ClearNC
```bash
# 3-axis CNC milling
design2cnc compile examples/step/hard_jaw_pocket_plate.step \
  --material aluminum \
  --controller mitsubishi_m80 \
  --cnc-only > plate.cnc

# 2-axis CNC turning
design2cnc compile examples/step/stepped_shaft_20_14.step \
  --material steel \
  --controller syntec_22ta \
  --cnc-only > shaft.cnc
```

---

## Browser WebAssembly Build (for ClearNC Studio)

```bash
cd blood
blood build d2cnc_wasm --release --opt z --emit cdylib \
  --target wasm32-unknown-unknown -o ../design2cnc.wasm
```

Load the resulting zero-import `design2cnc.wasm` directly in [ClearNC Studio](https://primeformlabs.github.io/clearnc/studio.html) (Tools → STEP Provider → Select Local `.wasm` File, or via HTTPS URL). Everything executes strictly inside an isolated browser Web Worker — CAD files never leave your machine.

---

## Workspace Architecture (`blood/`)

| Package | Responsibility |
|---|---|
| `d2cnc_brep_core` | Pure SoA B-Rep kernel, robust predicates, analytic & NURBS evaluators, SSI, 3D booleans, defeaturing |
| `d2cnc_step_core` | Pure ISO 10303-21 STEP parser, units, assemblies, AP242 PMI, STEP-to-B-Rep builder, STEP exporter |
| `d2cnc_tess_core` | Watertight certified tessellation, BVH3D acceleration, raycast/drop-cutter queries, Jacobi OBB |
| `d2cnc_mfg_model` | Unified manufacturing part model, feature extraction (holes, pockets, slots, sheet bends, corners) |
| `d2cnc_classifier` | STEP solid feature extraction & manufacturing process classification |
| `d2cnc_toolcat` | Standard ISO/metric milling & turning tool geometry catalog |
| `d2cnc_milling_math` | Cutting-data solver, tool life, hole methods, roughing, and cycle-time formulas |
| `d2cnc_milling_cam` | Automated 3-axis & 6-sided milling planner, workholding, datums, and manufacturability |
| `d2cnc_lathe_cam` | Automated 2-axis turning & turn-mill planner, meridian profiles, chuck/soft-jaw safety |
| `d2cnc_defeature_cam` | Reverse-order & closed-loop 3+2/5-axis CAM, residual surfacing, pattern folding, STEP comparator |
| `d2cnc_clearnc` | Milling, Lathe, Turn-Mill, and 3+2/5-axis → ClearNC v1 DSL pipeline |
| `d2cnc_wasm` | Zero-import `wasm32-unknown-unknown` C-ABI provider for ClearNC Studio |
| `d2cnc_cli` | Native CLI shell (`inspect`, `classify`, `mesh`, `section`, `compile`, `defeature-cam`, `residual-cam`) |

> **Note:** The archived legacy Rust implementation is preserved on the `legacy/rust-freeze` branch.

---

## Built & Used in Production by Design2Order

Design2CNC is the core automated CNC CAM engine powering **[Design2Order (`design2order.in`)](https://design2order.in)** — an instant-quote, design-to-order CNC & sheet-metal manufacturing platform.

Need parts machined without setting up a machine yourself? Upload your STEP file at **[design2order.in](https://design2order.in)**.

---

## Contributing & License

See [CONTRIBUTING.md](CONTRIBUTING.md) for guidelines on submitting STEP edge cases, controller fixes, and CAM improvements.

Licensed under the [MIT License](LICENSE).
