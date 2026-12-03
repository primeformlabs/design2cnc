# Design2CNC

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

**Open-source automated STEP-to-G-Code CAM engine by [Design2Order](https://design2order.in), powered by [ClearNC](https://github.com/primeformlabs/clearnc) and [SolidCore](https://github.com/tangency-labs/solidcore).**

Design2CNC takes a raw 3D **STEP** file, material, machine profile, and tool crib and automatically produces:
1. **Manufacturing process classification** (3-axis milling, 2-axis CNC turning, turn-mill)
2. **Multi-setup CAM plans & manufacturability verdicts** (workholding, reach, corner radii, tool selection, feeds & speeds)
3. **Human-readable, deterministic [ClearNC](https://github.com/primeformlabs/clearnc) programs**
4. **Verified controller-specific G-Code** across 55 built-in machine profiles — with independent post-G-code replay, crash/workholding collision checks, and geometric verification

All from a **100% pure-Rust codebase** with zero OpenCASCADE, zero GEOS, zero Python, and zero database dependencies — shipping as:
- **Browser WebAssembly module (`design2cnc.wasm`)** — zero-install client-side execution inside [ClearNC Studio](https://primeformlabs.github.io/clearnc/studio.html)
- **Standalone CLI (`design2cnc`)** — pre-built binaries for Linux and Windows (macOS builds from source via Cargo)
- **Embedded Rust library (`design2cnc`)** — zero-overhead in-process integration

---

## Quickstart (CLI)

Download a pre-built binary from [GitHub Releases](https://github.com/primeformlabs/design2cnc/releases) or build from source:

```bash
cargo build --release -p design2cnc --bin design2cnc --features cli
```

### 1. List all 55 supported controllers & machines
```bash
design2cnc machines
design2cnc machines --flavor mill_3axis
design2cnc machines --flavor lathe
```

### 2. Export an editable starter shop & tool-crib template
```bash
design2cnc init-shop --process mill3axis --material-family aluminum --out my_shop.json
design2cnc init-shop --process lathe --material-family steel --out my_lathe.json
```

### 3. Convert a STEP file into ClearNC + Verified G-Code
```bash
# 3-axis CNC milling
design2cnc compile examples/step/hard_jaw_pocket_plate.step \
  --material-family aluminum \
  --controller mitsubishi_m80 \
  --out-clearnc plate.cnc \
  --out-nc plate.nc

# 2-axis CNC turning
design2cnc compile examples/step/stepped_shaft_20_14.step \
  --material-family steel \
  --controller syntec_22ta \
  --out-clearnc shaft.cnc \
  --out-nc shaft.nc

# Use your own shop machine & tool crib, and open 3D simulation directly in ClearNC Studio
design2cnc compile part.step --request-json my_shop.json --out-nc part.nc --studio
```

---

## Browser WebAssembly Build (for ClearNC Studio)

```bash
cargo build --profile release-wasm --target wasm32-unknown-unknown \
  -p design2cnc --no-default-features --features wasm
```

Load the resulting `design2cnc.wasm` directly in [ClearNC Studio](https://primeformlabs.github.io/clearnc/studio.html) (Tools → STEP Provider → Select Local `.wasm` File, or via HTTPS URL). Everything executes strictly inside an isolated browser Web Worker — CAD files never leave your machine.

---

## Workspace Architecture

| Crate | Responsibility |
|---|---|
| `design2cnc` | Top-level one-shot & staged API, standalone `design2cnc` CLI, and `wasm32` C-ABI |
| `d2cnc-clearnc` | Milling & Lathe → ClearNC translator, compiler bridge, G-code & geometric verification |
| `d2cnc-milling-cam` | Automated 3-axis milling planner, feature recognition, workholding, datums, manufacturability, NC post/replay |
| `d2cnc-lathe-cam` | Automated 2-axis turning planner, meridian & 3D stock replay, chuck/tailstock safety, NC equivalence |
| `d2cnc-classifier` | STEP solid feature extraction & manufacturing process classification |
| `d2cnc-milling-math` | Cutting-data solver, tool life, hole methods, roughing, and cycle-time formulas |
| `d2cnc-toolcat` | Standard ISO/metric milling & turning tool geometry catalog |
| `d2cnc-mfg-model` | Unified Layer-2 manufacturing part model & ClearNC bridge |
| `d2cnc-cad` | Pure-Rust SolidCore STEP ingestion, B-Rep caching & tessellation |
| `d2cnc-shapely` / `d2cnc-clipper` | Pure-Rust 2D polygon booleans & offsetting |
| `sc-occ` / `sc-np` / `sc-py` | SolidCore B-Rep bridge and numeric/geometry utilities |

---

## Built & Used in Production by Design2Order

Design2CNC is the core automated CNC CAM engine powering **[Design2Order (`design2order.in`)](https://design2order.in)** — an instant-quote, design-to-order CNC & sheet-metal manufacturing platform.

Need parts machined without setting up a machine yourself? Upload your STEP file at **[design2order.in](https://design2order.in)**.

---

## Contributing & License

See [CONTRIBUTING.md](CONTRIBUTING.md) for guidelines on submitting STEP edge cases, controller fixes, and CAM improvements.

Licensed under the [MIT License](LICENSE).
