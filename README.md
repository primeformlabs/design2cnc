# Design2CNC

**Open-source automated STEP-to-G-Code CAM engine by [Design2Order](https://design2order.in), powered by [ClearNC](https://github.com/primeformlabs/clearnc) and [SolidCore](https://github.com/tangency-labs/solidcore).**

Design2CNC takes a raw 3D **STEP** file, material, machine profile, and tool crib and automatically produces:
1. **Manufacturing process classification** (3-axis milling, 2-axis CNC turning, turn-mill)
2. **Multi-setup CAM plans & manufacturability verdicts** (workholding, reach, corner radii, tool selection, feeds & speeds)
3. **Human-readable, deterministic [ClearNC](https://github.com/primeformlabs/clearnc) programs**
4. **Verified controller-specific G-Code** across 55 built-in machine profiles — with independent post-G-code replay, crash/workholding collision checks, and geometric verification

All from a **100% pure-Rust codebase** with zero OpenCASCADE, zero GEOS, zero Python, and zero database dependencies — shipping as:
- **Embedded Rust library (`design2cnc`)** — zero-overhead in-process integration
- **Standalone CLI (`design2cnc`)** — offline batch & CI STEP-to-NC compilation
- **WebAssembly module (`wasm32-unknown-unknown`)** — zero-install browser execution

---

## Why Design2CNC?

Traditional CAM suites require hours of manual programming per part. Commercial AI CAM tools act like closed-source black boxes. Existing open-source CAM tools require manual operation setup and have limited production turning or closed-loop verification.

**Design2CNC** bridges that gap:
- **Zero-click STEP → ClearNC → G-Code** for real 3-axis prismatic milling and 2-axis CNC turning
- **Auditable intermediate language:** Inspect, diff, version-control, and tune ClearNC between CAD and machine G-Code
- **Built-in physical verification:** Independent G-code replay, collision/keep-out checks, cutting-load & deflection checks, and STEP-vs-machined deviation verification
- **Shop-agnostic & extensible:** Ships with clean generic BT40 3-axis VMC and 2-axis slant-bed lathe presets, accepts any custom shop machine/tool crib at runtime, and provides host extension hooks for multi-process factories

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

## Quickstart

```bash
# Check the full workspace
cargo check --workspace

# Build the standalone CLI
cargo build --release -p design2cnc --features cli

# Convert a STEP file to ClearNC + verified G-Code
./target/release/design2cnc examples/step/stepped_shaft_20_14.step \
  --material-family steel --controller syntec_22ta \
  --out-clearnc shaft.cnc --out-nc shaft.nc

# Build the zero-dependency WebAssembly module (browser / Node.js)
cargo build --profile release-wasm --target wasm32-unknown-unknown \
  -p design2cnc --no-default-features --features wasm
```

---

## Built & Used in Production by Design2Order

Design2CNC is the core automated CNC CAM engine powering **[Design2Order (`design2order.in`)](https://design2order.in)** — an instant-quote, design-to-order CNC & sheet-metal manufacturing platform.

Need parts machined without setting up a machine yourself? Upload your STEP file at **[design2order.in](https://design2order.in)**.

---

## Contributing

Contributions are welcome — especially:
- Real-world STEP edge cases & manufacturability bug reports
- Machine/controller post-processor testing across the 55 built-in profiles
- High-speed/adaptive roughing strategies, 3D surfacing, and multi-axis extensions
- Standard ISO tool & workholding presets

## License

Licensed under the [MIT License](LICENSE).
