# De-Feature Studio & 5-Axis Milling Architecture Handoff

**Branch:** `feat/5axis-and-defeature-studio`  
**Repository:** `design2cnc` (`git@github.com:primeformlabs/design2cnc.git`)  
**Benchmark Part:** `The Part - @emm0sh.step` (2,595 B-Rep faces, 676.6 cm³ finished solid vs. Ø204.1 × 189.0 mm / 6,184.2 cm³ billet — 9.14:1 buy-to-fly ratio)

---

## Vision & Core Thesis: Inverse Feature Suppression (De-Feature-to-Stock)

Traditional rule-based CAM recognizers attempt to detect isolated holes, pockets, and sculpted patches forward from a complex B-Rep and hope nothing was missed. On high-complexity 5-axis parts (e.g., impellers, blisks, structural aerospace housings, and `@emm0sh`), forward recognition inevitably leaves unmachined islands, misses compound transitions, and duplicates identical toolpaths across repeated symmetric features.

**Core Thesis — De-Feature-to-Stock (Inverse Feature Suppression):**

1. Start with the **finished STEP solid** ($V_{\text{part}}$) enclosed inside a **raw stock envelope** ($V_{\text{stock}}$, cylinder or block).
2. Repeatedly **recognize, symmetry-group, and suppress** geometric features in *reverse* manufacturing order — fine blends and engraved details first, then cross/angled/axial holes, tilted pockets & bosses, sculpted/helical freeform vanes, main bores/cavities, and finally outer envelope shoulders.
3. Each suppression step $k$ restores a concrete volumetric delta $\Delta V_k$ back onto the intermediate workpiece until **stock closure reaches exactly 100.0%** ($V_{\text{part}} + \sum_{k=1}^{K} \Delta V_k = V_{\text{stock}}$).
4. **Reversing the ordered suppression sequence ($K \to 1$)** yields a **mathematically complete machining plan**: every single cubic millimetre between raw billet and finished CAD is accounted for, ordered coarse-to-fine, and tagged with its exact symmetry group ($N\times$ polar, mirror, or linear) so CAM only plans the **canonical $1\times$ prototype** and instances it $N$ times.

This branch delivers two tightly aligned pillars toward that vision:
1. **Standalone De-Feature Studio** — a pure-Rust analysis server + interactive Three.js 3D CAD workspace to inspect, verify, and scrub the De-Feature-to-Stock decomposition on arbitrary STEP files.
2. **End-to-End 5-Axis Detection, Planning & ClearNC Compilation** — fast Tier-0 5-axis classification, pure-Rust WASM-clean 5-axis CAM (`d2cnc-5axis-cam`), ClearNC v0.29.0 `flavor: mill_5axis` translation/verification, and full CLI/API/WASM integration.

---

## 1. Standalone De-Feature Studio

### 1.1 Architecture & Data Pipeline

| Layer | Location | Responsibility |
|---|---|---|
| Pure-Rust Analysis & HTTP Server | `crates/design2cnc/examples/defeature_server.rs` | STEP loading via `StepSession`, Tier-0 `MfgPartModel` + `detect_five_axis_from_mfg_model`, symmetry clustering, 3-axis rasterized voxelization, 6-directional volumetric feature assignment, Taubin-smoothed stock-snapped delta-fill meshing, CAD crease edge extraction, in-memory `(sha256, stock_form)` caching, static asset hosting. |
| Interactive 3D Web UI | `tools/defeature-studio/index.html`, `style.css`, `app.js` | Zero-build ES-module Three.js PBR workspace (procedural `RoomEnvironment` lighting, floor grid, graceful offline fallback banner if CDN unreachable). |

- **Coordinate Frame:** `part_centered_z_up_mm` — Z-up, principal/rotational axis aligned to `+Z`, part centered at the origin in millimetres.
- **HTTP / JSON API Contract:**
  - `GET /` — serves `tools/defeature-studio/` static UI with CORS and `Expect: 100-continue` support.
  - `GET /api/samples` — returns `{ default_sample_id, samples[] }` auto-discovering `The Part - @emm0sh.step` (default when present) plus bundled `examples/step/*.step` models.
  - `POST /api/analyze` — accepts either JSON `{ "sample_id": "...", "stock_form": "auto"|"cylinder"|"block" }` or raw `application/octet-stream` STEP upload (`?stock_form=...&filename=...`).
- **Binary Mesh & Volumetric Delta-Fill Payload:**
  - `part_mesh`: base64 little-endian IEEE-754 `Float32Array` (`positions_f32_b64`, `normals_f32_b64`, `edges_f32_b64`) and `Uint32Array` (`indices_u32_b64`, `tri_face_ids_u32_b64`) enabling seam-free per-B-Rep-face selection, highlighting, and coloring in Three.js.
  - `features[]`: ordered De-Feature groups carrying category, process hint, ordering rationale, symmetry descriptor (`polar` / `mirror` / `linear` / `unique`, instance count, pitch angle, prototype face IDs vs. all-instance face IDs), cumulative stock closure %, and an explicit 3D volumetric `fill_mesh` (delta-fill solid snapped cleanly to the stock boundary).

### 1.2 UI Capabilities

- **Dual Direction Modes:** Instant toggle between **`De-Feature (Part → Stock)`** and inverse **`Machine (Stock → Part)`**, with timeline scrubber, step ticks, `Prev / Play-Pause / Next`, and playback speed control.
- **Symmetry Inspection:**
  - Header **Stock Closure Progress Meter** (`Part % → Restored % / 100.0%`) and **Symmetry Compression Ratio** badge (`Instances → Prototypes`).
  - Dynamic SVG polar/mirror/linear symmetry ring diagram per group.
  - **`1× Prototype` vs. `All N× Instances`** highlight toggle on the 3D CAD mesh.
  - **Isolate & Pulse 3D Fill**, **Jump to Step**, and **Focus 3D** camera animation.
- **Viewport & Stock Controls:**
  - `Auto / Cylinder / Block` raw stock form switcher with abort-safe request sequencing and elapsed timer.
  - Drag-and-drop `.step`/`.stp` upload and **Open STEP** file picker.
  - Brushed aluminum part shader, translucent pulsing amber (De-Feature) / cyan (Machine) active fill, solid raw-billet steel accumulated fill, and wireframe stock ghost + rotational axis.
  - Toggles: `Stock Ghost` (`G`), `CAD Edges` (`E`), `Color by Feature` (`C`), `X-Ray Part` (`X`), `Prototype vs. Instances` (`P`), `Mode` (`M`), `Play/Pause` (`Space`), `Step` (`←`/`→`), `Reset View` (`R`), `Clear Selection` (`Esc`), plus click-to-pick 3D faces and `Iso / Top / Front / Side` camera presets.
- Verified live via headless Edge / Playwright on `http://127.0.0.1:8780/` (`0` console errors, `0` uncaught page errors, `node --check tools/defeature-studio/app.js` passed).

### 1.3 Benchmark Results on `The Part - @emm0sh.step`

- **Raw Stock (Auto Cylinder):** Ø204.1 × 189.0 mm (`6,184.2 cm³`)
- **Finished Part Volume:** `676.6 cm³` (`10.9%` of stock; `9.14:1` buy-to-fly ratio; `5,507.6 cm³` removable material)
- **Detected Regime:** `Hybrid 3+2 + 5-Axis Simultaneous`
- **Symmetry Compression:** `2,595` B-Rep faces → **14 ordered feature groups** (`62` repeated instances → `14` canonical prototypes = **`4.43×` symmetry compression**; detected polar counts: `15×`, `8×`, `7×`, `6×`, `3×`, `2×`)
- **Ordered De-Feature Stack (`10.9% → 100.0%` Solid Stock):**

| Step(s) | Category | Group Summary | Cumulative Stock Closure |
|---|---|---|---|
| #1 | `edge_breaks_blends` | 2× Edge Fillets & Corner Blends (`141.5 cm³`) | `13.2%` |
| #2 | `cross_holes` | 6× Radial Cross-Holes Ø4.0 mm (`60°` pitch) | `13.3%` |
| #3 | `cross_holes` | 8× Radial Cross-Holes Ø4.5 mm (`45°` pitch) | `13.4%` |
| #4 | `angled_holes` | 6× Angled 3+2 Holes (`60°` pitch) | `13.6%` |
| #5 | `axial_holes` | 15× Axial Drilled Holes Ø4.0 mm (`24°` pitch) | `13.7%` |
| #6 | `axial_holes` | 6× Axial Drilled Holes Ø4.0 mm (`60°` pitch) | `14.0%` |
| #7–#10 | `tilted_pockets_bosses` | 4 radial / indexed pocket & boss groups (`2×`, `3×`, unique) | `25.0%` |
| #11–#12 | `sculpted_vanes_freeform` | 7× Sculpted Vanes Tier 2 (`51.4°` pitch) + 2× Tier 1 (`780.0 cm³`) | `39.7%` |
| #13 | `main_bores_cavities` | Main Coaxial Bore & Cavities Ø170.0 mm (`1,090.3 cm³`) | `57.4%` |
| #14 | `outer_envelope_shoulders` | Outer OD Shoulders & Solid Bar Stock Ø204.1 × 189.0 mm (`2,637.4 cm³`) | **`100.0%`** |

- **Timings (unoptimized debug profile on `@emm0sh`):** `recognize = 77 ms`, `voxelize = 317 ms`, `mesh = 1,212 ms` (`STEP load = ~66 s` in debug; significantly faster in `--release`; instant on cached reloads).

### 1.4 Local Run Commands

```powershell
# Fast debug build & start server (http://127.0.0.1:8780/)
cargo run -p design2cnc --example defeature_server -- --port 8780

# Release build (strongly recommended for large 10–30 MB STEP files)
cargo run --release -p design2cnc --example defeature_server -- --port 8780

# Headless CLI diagnostic mode (prints decomposition summary & closure stats)
cargo run --release -p design2cnc --example defeature_server -- --analyze-file "C:\Users\Rajesh\Downloads\The Part - @emm0sh.step" --stock auto
# --stock accepts: auto | cylinder | block
```

**Environment / CLI Overrides:**
- `DEFEATURE_HOST` (default `127.0.0.1`), `DEFEATURE_PORT` (default `8780`)
- `--static-dir <path>` (default `tools/defeature-studio/`)

---

## 2. Early 5-Axis Detection & Full 5-Axis ClearNC Support

### 2.1 Tier-0 Early 5-Axis Classifier & 3-Axis Milling Hardening

- **Early Tier-0 5-Axis Detection (`crates/d2cnc-classifier/src/five_axis.rs`, `classifier.rs`, `models.rs`, `manufacturing.rs`, `process_routes.rs`, `tolerance_questions.rs`):**
  - Introduces `ProcessFamily::MILL_5AXIS`, `FiveAxisMode` (`None`, `Indexed3Plus2`, `Simultaneous5Axis`, `Hybrid`), and `FiveAxisAssessment`.
  - Runs directly on `MfgPartModel` in **`< 2 ms`** on the 2,595-face `@emm0sh` solid (no Tier-1 `FeatureGraph` or heavy tessellation triggered).
  - Strictly preserves existing process families: sheet-metal bent flanges, constant-extrusion sections, 2.5D prismatic parts, pure turning / simple turn-mill, and 6-sided orthogonal 3-axis parts (including rotated STEP frames, chamfers, fillets, mold drafts `<= 7°`, and single-direction sculpted tops).
  - **Tests:** `cargo test -p d2cnc-classifier` → **67 passed, 0 failed, 1 ignored** (zero regressions).
- **Forced `--process mill3axis` Fast-Fail (`crates/design2cnc/src/oneshot.rs`):**
  - When a user explicitly forces `--process mill3axis` on a true 5-axis solid, `design2cnc` rejects it in **`~40 ms`** with a clear structured `mill3axis_unsupported_5axis_geometry` error instead of hanging inside 3-axis feature recognition.
- **3 Targeted $O(N^2)$ Bottleneck Fixes in `d2cnc-milling-cam`:**
  1. `milling_program_check.rs`: Adaptive deflection guard for high-face-count / freeform solids (`> 500` faces or `> 50` freeform faces) so fine tessellation never explodes into millions of triangles while standard 3-axis parts retain exact tolerance.
  2. `milling_step_document.rs`: Pre-indexed horizontal floor-fillet and below-floor edge-extension candidates per axis with cheap 2D AABB overlap gates (`bounds_2d_overlap`) before any GEOS polygon construction or boolean calls in `_find_tops` and `_level_prisms`.
  3. `sheet_feature_classification.rs`: Stack-allocated `floats_3_of` / `sorted_axial_pair` readers (eliminating repeated map clones) + quantized `(radius_mm, |axis_dir|)` cylinder bucketing with `±1` neighbor lookup in `closed_cylinder_faces` and `absorb_coaxial_cross_hole_stubs` (eliminating $O(F \cdot H^2)$ scans).
  - **Tests:** `cargo test -p d2cnc-milling-cam` (compiling integration suites) → **52 passed, 0 failed**.

### 2.2 Pure-Rust WASM-Clean 5-Axis CAM Crate (`crates/d2cnc-5axis-cam/`)

- Enforces `#![forbid(unsafe_code)]` (`0` occurrences of `unsafe`), decoupled from `clearnc` and `sc-occ`, compiles cleanly to `wasm32-unknown-unknown`.
- **Exact Kinematics & Dual-Branch IK (`src/kinematics.rs`):**
  - Matches `clearnc::compiler_mill5::work_plane_basis` 1:1 (`R = Rz(C) * Ry(B) * Rx(A)`).
  - Evaluates both `(+tilt, C)` and `(-tilt, C + 180°)` branches with continuous C-axis unwrapping inside machine rotary limits, zeroing the inactive rotary axis (`B=0` for `trunnion_ac`, `A=0` for `trunnion_bc` / `head_table_bc`).
  - Covers **all 15 built-in ClearNC v0.29.0 `mill_5axis` machine profiles** (including asymmetric tilt limits such as Fanuc `A: -120..30`, DMG DMU50 `A: -35..110`, Haas UMC `B: -35..120`, Makino D200Z `B: 0..180`).
  - Pole-safe RTCP move subdivision: caps rotary delta per move at `<= 30°` (ClearNC certifier ceiling `45°`) and near-pole (`<= 6°` tilt) C-axis step at `<= 10°` (certifier ceiling `15°`).
- **3+2 Indexed & Per-Patch Simultaneous RTCP (`src/indexed_3plus2.rs`, `src/simultaneous_5x.rs`, `src/frame_stock.rs`, `src/tooling.rs`):**
  - Automatic stock selection (`cylinder` / `block` / `dovetail_block`), 5-axis workholding (`zero_point_chuck`, `dovetail_vise`, `five_axis_vise`, `riser`), `stock_center` + `stock_top` datum (`CNC-M15`), and clearance-sphere safety (`CNC-5X02`).
  - **Per-patch standalone `Sampled5Axis` ops:** Every contiguous swarf flank or freeform ball patch emits its own `Sampled5Axis` operation (`Rapid` to high-Z `>= clearance_sphere_rad + 5 mm` → `Rapid` to local clearance outside stock with modal rotary pose → short `Line` lead-in `<= 40 mm` + contiguous cut + short `Line` lead-out → `Rapid` retract to high-Z). This guarantees `ROTARY_INSIDE_CLEARANCE_SPHERE` compliance and prevents ClearNC CSG cross-rapid chord bridging.
  - Strict unique ATC `pocket` / `h_offset` / `d_offset` register allocation across crib + catalog tools (regression-tested after catching a `ch6` collision during verification).
- **Tests:** `cargo test -p d2cnc-5axis-cam` → **6 passed, 0 failed, 0 warnings** (including all 15 machine profiles, pole-safe subdivision, synthetic 3+2 & simultaneous dome, unique offset tests, and `@emm0sh` planning benchmark in `47–263 ms`).

### 2.3 ClearNC Translator, Verifier & `design2cnc` Facade / CLI / WASM

- **`crates/d2cnc-clearnc/`:**
  - `clearnc_mill5.rs`: Translates `Mill5ProgramPlan` → validated `Mill5ClearncPlan` → deterministic ClearNC v1 `flavor: mill_5axis` DSL. Emits only referenced tools, contours, and point sets; hoists any `Sampled5Axis` op out of 3+2 `work_plane` blocks so TWP and RTCP are never simultaneously active; emits strictly kinematics-matched rotary words.
  - `clearnc_verify.rs`, `clearnc_pipeline.rs`, `clearnc_geom_verify.rs`: Full dialect validation, ClearNC compilation + simulation replay + formal certification, and geometric verification for `mill_5axis`.
  - **Tests:** `cargo test -p d2cnc-clearnc` → **144 passed, 0 failed** (including `tests/mill5_bridge.rs` across all 15 controllers).
- **`crates/design2cnc/`:**
  - `presets.rs`: `build_mill5_setup` with 1:1 parity across all 15 ClearNC `mill_5axis` profiles (`init-shop --process mill5axis --material-family aluminum`).
  - `oneshot.rs`, `session.rs`, `lib.rs`, `src/bin/design2cnc.rs`: Full `--process auto|mill5axis`, `--controller`, `--certify`, `--geom-verify`, `--simulate`, `--setup-card`, `--health` support.
  - **Tests & WASM:**
    - `cargo test -p design2cnc --lib --test mill5_e2e` → **23 passed, 0 failed** (`lib`: 19, `mill5_e2e`: 4 covering all 15 profiles, forced-3x fast-fail, 5-controller synthetic 3+2 E2E, and `@emm0sh` full E2E).
    - `cargo check -p design2cnc --target wasm32-unknown-unknown --no-default-features --features wasm` → **PASSED (0 errors, 0 warnings)**.
    - `cargo check -p design2cnc --target wasm32-unknown-unknown --no-default-features --features wasm-full` → **PASSED (0 errors, 0 warnings)**.

### 2.4 Verified `@emm0sh` ClearNC Baseline & Honest Scope Note

```powershell
cargo run --release -p design2cnc --bin design2cnc -- compile `
  "C:\Users\Rajesh\Downloads\The Part - @emm0sh.step" `
  --process auto --material-family aluminum --controller fanuc_5axis `
  --certify --geom-verify --simulate --setup-card --health
```

- **Verified Baseline Metrics (`fanuc_5axis`, `AL6061-T6`, `cylinder` Ø205 × 198 mm, `zero_point_chuck`):**
  - **ClearNC DSL:** `713` lines (`flavor: mill_5axis`)
  - **Compiled NC:** `140,333` bytes
  - **Structure:** **24 steps** — `S1 - Top (+Z)` (`face_mill`, `pocket`, `edge_break`) + **23 standalone per-patch `sampled_5axis` RTCP ops** (`S2..S10` Swarf Flank Patches 1–9 + `S11..S24` Freeform Ball Patches 1–14, **320 RTCP moves** total)
  - **Tooling Registers:** Strictly unique — `fm50` (T1/H1/D1), `ch6` (T2/H2/D2), `em12` (T3/H3/D3), `bm6` (T10/H10/D10)
  - **Formal Certification & Simulation:** **`certified` (13/13 formal safety invariants passed, 0 failures, 0 crashes)**, `geom_verify = ok`, `replay = ok`, `errors = 0`, estimated cycle time **`778.4 s`** (down from `1,706.4 s` after switching clearance-height approach/retract moves to `rapid`).

> **Honest Coverage Note (Current Baseline vs. Full-Part Manufacturing):**  
> The current `d2cnc-5axis-cam` planner proves the complete end-to-end 5-axis pipeline — fast detection, safe kinematics/IK, formal ClearNC certification, collision-free RTCP simulation, and multi-controller post-processing — on an industrial 2,595-face solid. However, it is **not yet full-part stock-to-finished-geometry coverage** on `@emm0sh`: it currently plans the primary Top (+Z) facing/gear-pocket/edge-break plus 23 sampled swarf/freeform patches, whereas full machining of `@emm0sh` requires bulk OD/bore roughing (turn-mill or multi-axis adaptive roughing), all 10× helical vanes, 10× outer lobes, 6× radial bosses, indexed cross/angled/axial hole patterns, internal lattice windows, and engraved text. That full-part closure gap is precisely what the De-Feature-to-Stock architecture is designed to close next.

---

## 3. Roadmap & Open Engineering Priorities for the Next Session

### Priority 1 — Evolve De-Feature-to-Stock from Voxel-Delta Fill to Exact B-Rep / SolidCore Suppression

Today, `defeature_server.rs` computes delta-fill volumes using a fast 3-axis voxel rasterizer + 6-directional face assignment + Taubin-smoothed stock-snapped meshes. That gives immediate 100.0% volumetric closure and fast visual prototyping, but voxel assignment blurs adjacent fine features and merges some distinct structural groups.

**Next-session upgrades:**
1. **Exact B-Rep / SolidCore Feature Suppression & Analytical Delta Solids:**
   - Replace voxel-based delta fills with exact SolidCore B-Rep face-removal / neighbor-extension healing (`SolidCore` boolean difference against previous state) so every $\Delta V_k$ is an exact analytical B-Rep solid with true CAD edges, exact depths, draft angles, and floor/wall semantics.
   - Keep the voxel delta fallback only for pathological/non-healable freeform blends so 100.0% closure remains guaranteed.
2. **Fine Feature Separation & Exact Symmetry Recovery on `@emm0sh`:**
   - Separate currently bundled or under-segmented groups into their true mechanical features:
     - **Engraved text / micro-embosses** (separate from edge fillets/blends via planar-inset + narrow-stroke aspect ratio).
     - **Exact 10× helical vanes** (currently split into 7× + 2× due to local face-normal clustering — recover full rotational axis + helical pitch symmetry).
     - **Exact 10× outer lobes** & **6× radial bosses**.
     - **Internal gear teeth** (parametric involute/cyclic tooth cluster).
     - **Internal lattice windows / thru-cutouts** (separate from main coaxial bore).

### Priority 2 — Direct Bridge: De-Feature Tree → Reversed Machining Plan → Symmetry-Compressed ClearNC

Once the De-Feature Tree produces exact analytical delta solids with verified symmetry transforms:

1. **Reverse Tree into Process-Aware CAM Stages (`K → 1`):**
   - Outer OD shoulders & main coaxial bore → **Lathe / Turn-Mill roughing** (or 3+2 adaptive stock roughing when on a pure 5-axis VMC).
   - Helical vanes, outer lobes, radial bosses, lattice windows → **5-Axis multi-pass rough + semi-finish + finish** directly targeting each analytical $\Delta V_k$ against the exact in-process stock $S_{k+1}$.
   - Axial / angled / cross holes → **3+2 indexed drilling/boring** grouped by work plane.
   - Edge breaks & engraved text → **5-axis chamfer / engraving pass**.
2. **Symmetry-Compressed ClearNC Generation:**
   - **Today in ClearNC (3+2 indexed):** Repeated 3+2 holes/pockets/bosses can already be compressed using ClearNC indexed `work_plane` loops/macros (`rotate_c` step by $360^\circ / N$).
   - **Proposed ClearNC DSL Extensions (Simultaneous 5-Axis):** Propose and implement native **`polar_pattern_3d`** (count $N$, angular pitch $\Delta C$, axis) and **`mirror_3d`** constructs in ClearNC so a single canonical $1\times$ simultaneous 5-axis vane/lobe/boss toolpath expands cleanly into $N$ symmetry-transformed RTCP passes without bloating `.cnc` files by $10\times$.

### Priority 3 — Upstream ClearNC Bugs & Polish Notes (in `C:\Users\Rajesh\dev\clearnc`)

Investigation during this session identified concrete upstream ClearNC issues (we worked around the first two cleanly in `d2cnc-5axis-cam`, but they should be fixed upstream in `clearnc` for all users):

1. **Cross-Rapid Chord Bridging in `src/cad_csg3d.rs` (`Cad5FeatureEvent::Sampled5Axis`, L2619–2642):**
   - `compiler_mill5.rs` collects all `line` moves (skipping `rapid`) into a single flat `cut_segments[]` array without gap markers, and `cad_csg3d.rs` strides `p0 = segments[idx].from` to `p1 = segments[end_idx].to`. When a single `sampled_5axis` op contains disconnected patches separated by `rapid` moves, `cad_csg3d` bridges a straight cutting chord right through the center of the billet.
   - **Fix:** Split `segments` into contiguous chains wherever `|segments[k].from - segments[k-1].to| > tol` before striding.
2. **Unbounded Vertical Slab Extrusion in `src/cad_csg3d.rs` (`sampled_5axis_chord_solid`, L2233–2281):**
   - `h_top = flute_len.clamp(4.0, 22.0) + ax_dz.abs()` inflates any steep `line` move into a massive vertical stadium slab that slices through the CAD preview mesh (and `src/exact_session.rs` L4494–4537 exhibits a related local-XY capsule inflation on steep tilted-axis `line` plunges).
   - **Fix:** Clamp `h_top` or sweep sloped chords with a true tilted frustum/swept solid rather than a vertical-slab extrusion.
3. **Minor ClearNC Setup-Card / Profile Polish (Non-Blocking):**
   - `setup_card` currently computes `bm6.min_required_stickout_mm` (`~399 mm`) from the total Z span including high-Z clearance-sphere retracts (`z: 216` to `-178.2`) rather than the in-stock cutting engagement depth.
   - ClearNC's `fanuc_5axis` profile emits `b_limits: -30deg..30deg` metadata even on `trunnion_ac` machines (though zero `B` moves are emitted).
   - In ClearNC Studio (`web/clearnc-visualizer.js` `_renderMill5D`), playback shows voxel carving mid-cut and snaps to `M5.cad.final_mesh` at step boundaries while WASM `Solid3DSetupState::build` runs asynchronously.

---

## 4. Verification Summary on This Branch

| Check / Suite | Result |
|---|---|
| `cargo test -p d2cnc-classifier` | **67 passed, 0 failed, 1 ignored** |
| `cargo test -p d2cnc-5axis-cam` | **6 passed, 0 failed** (`0` warnings, `#![forbid(unsafe_code)]`) |
| `cargo test -p d2cnc-clearnc` | **144 passed, 0 failed** (all 15 5-axis controllers verified) |
| `cargo test -p design2cnc --lib --test mill5_e2e` | **23 passed, 0 failed** (`@emm0sh` E2E + forced-3x fast-fail + 15 profiles) |
| `cargo test -p d2cnc-milling-cam` (compiling integration suites) | **52 passed, 0 failed** |
| `cargo check -p design2cnc --target wasm32-unknown-unknown --no-default-features --features wasm` | **PASSED** (`0` errors, `0` warnings) |
| `cargo check -p design2cnc --target wasm32-unknown-unknown --no-default-features --features wasm-full` | **PASSED** (`0` errors, `0` warnings) |
| `cargo build -p design2cnc --example defeature_server` | **PASSED** (`0` errors, `0` warnings) |
| De-Feature Studio live UI verification (Playwright / headless Edge) | **PASSED** (`0` console errors, `0` page errors, `100.0%` closure verified) |
