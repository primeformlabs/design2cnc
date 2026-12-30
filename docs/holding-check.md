# Holding check: do the clamps hold the part for every feature?

`design2cnc check-holding <program.cnc>` takes a ClearNC milling program (or ClearNC compile
JSON with `--compiled`). For every feature, at every stage, it checks that the clamps on the part
at that moment hold it against the cutting forces. It runs at the command line only.

```
design2cnc check-holding examples/mocha01_bedplate_multistage_mill3.cnc
design2cnc check-holding part.cnc --strap-kn 17.8 --friction 0.2 --safety-factor 2 --json holding.json
design2cnc check-holding compile.json --compiled
```

The exit code is 0 when every feature is held, 2 when any feature moves or has no clamp, and 1
on an error.

## 1. What design2cnc and ClearNC already do (checked 30 Dec 2026, design2cnc 913886a, ClearNC d2769fc)

| Where | What it does | What it does not do |
|---|---|---|
| design2cnc `blood/milling_cam/src/workholding.blood` | Picks hard jaws, soft jaws or strap clamps. It compares stock to vise opening (150 jaw, 200 opening) and requires grip ≥ 3 mm. Writes the ClearNC `workholding` block. | No forces. |
| design2cnc `crates/d2cnc-milling-cam/src/milling_holding_force.rs` | Force per cut: `edge_force`, with Kienzle-like side, tangential and lift (helix 30°) components and a power cap. Holding checks `vise_checks`, `strap_checks`, `edge_checks` and `free_checks` cover sliding, tipping, pull-out and jaw stick-out deflection. Defaults: SF 2.5, μ 0.15, strap 10 kN, vise 0.3 kN per N·m of handle torque. Used by `milling_placement.rs` when it places clamps. | Lumped: one side force per setup, assumed to act anywhere. Strap checks ignore where the clamps are (`base = min(L, W)`, all straps added together). No turning moment about Z. No clamp stages. Never runs on a finished ClearNC program, so hand-written or edited programs (like the bedplate) are not checked. |
| ClearNC `src/workholding_stages.rs` | Clamp geometry: bite (CNC-M22), clamp not reaching an edge (M21), clamp over unsupported air (M23), overhang and plate deflection under a cutting-force estimate (M24), clamps over machined cavities, stage splitting and blend overlaps (M19, M20), tool vs clamp collision (SIM02). | No clamp force, friction, sliding, twisting, lift or tipping check. `clamp_swap` without new clamp positions leaves the part with no clamps in the data. |

The gap: nothing checks a ClearNC program's actual clamps, stage by stage, against the forces of
each feature at the place where the feature is cut.

## 2. What `check-holding` does

The code is in `crates/d2cnc-clearnc/src/clearnc_holding.rs`, and the CLI is in `crates/design2cnc/src/bin/design2cnc.rs`.

1. **Compile.** It compiles with the linked ClearNC, or reads the compile JSON. It uses:
   - `simulation.setups[].segments`: resolved moves and arcs with op kind, tool and source line
   - `mill.initial_z_b64`: the stock height field
   - `mill.clamps` and `mill.toe_clamps`: footprint, `installed_at_segment` and `released_at_segment`
   - `tools`: diameter and flutes
   - `process_health.ops`: rpm and fz for each source line, and the material
2. **Remove material.** It carves the height field move by move, so each position sees the stock that is really left.
3. **Force at each position.** At every position along the path (spacing ¼ D), it steps one tooth pitch. For each edge in the half facing the feed, it probes the stock just inside the cutting circle:
   - `ap` = stock top − tool tip
   - `h = fz·sin φ·sin κ`
   - `Ft = kc1.1 · ap/sin κ · h^(1−mc)`
   - `Fr = 0.4 Ft`
   - Axial force: 0.3 Ft. End mills pull the part up (right-hand helix); face mills push it down.
   - Torque on the part: Ft·r, clockwise for M03.
   - Drills use thrust ≈ 0.6 Fc.
4. **Holding.** At each position, only the clamps active at that segment count. Each pad force acts where the clamp sits on the part. The checks are:
   - **sliding**: SF·|Fxy| ≤ μ·ΣN + μ·(ΣN + W + Fdown − Fup)
   - **twisting**: SF·√((F/Fmax)² + (Mz/Mmax)²) ≤ 1. Mz is taken about the centre of the active clamps and includes the spindle torque. Mmax = Σ 2μ·N·rᵢ + table friction. This is the elliptic limit surface for planar sliding with friction (Goyal; Howe & Cutkosky).
   - **tipping**: SF·Fxy·h about the bottom edge the force pushes toward ≤ Σ N·armᵢ + W·arm_g
   - **lift**: SF·Fup ≤ ΣN + W
   - For each check it also gives the clamp force each clamp needs to pass.
5. **Report.** It reports per feature and per stage: peak side, down and lift force, torque, the four utilisations (1.00 = at the limit with the safety factor), the kN needed per clamp, and the worst position and segment. It also lists ClearNC's own workholding findings (M19–M24, SIM02).

**Not modelled yet:**
- Dowel-pin subplates are reported as "pins, not checked".
- Vises use 2 jaws at the middle of the long faces with `--vise-kn`.
- Clamp-induced bending, chatter and the bending between clamps are ClearNC M24's job.

## 3. Bedplate result (mocha01_bedplate_multistage_mill3, SUS304, 10 kN per strap, μ 0.15, SF 2.5)

- 76 feature-stage rows. 6 rows do not hold, all of them `profile_outside` with rough_12 in the end-clamp-only stages (1A and 2A, 2 clamps):
  - Line 187, stage 1A: twisting 1.70 and sliding 1.30. Peak side force is 3.0 kN at X±320 Y±36 Z−11.5. It needs 16.9 kN per clamp.
  - Lines 362–366, stage 2A: twisting 1.01–1.46.
- **Why line 187 is so high:** the finish pass (step 11.5 mm) reaches stock next to the end clamps that the face mill and the rough passes could not get to, because of the clamp keep-out. The finish pass then cuts 14 mm deep there (unfaced +2.5 down to −11.5) at the finish feed. This is worth confirming in ClearNC Studio: it is a CAM problem as well as a holding problem.
- **With Carr Lane's M16 strap rating (4000 lbf ≈ 17.8 kN at the part):** worst utilisation is 0.95, so everything holds. So the result depends on how tight the shop really tightens its straps. ClearNC has no clamp force field.
- **The other 9 ClearNC milling examples:**
  - 8 hold, with worst utilisation 0.25–0.77. Toe clamps are now read from `mill.toe_clamps`.
  - In `curved_link_dowel_pins`, the vise setup holds (0.39), and the dowel-pin setup is reported as "pins, not checked".
  - `clamp_swap_plate`: after the `clamp_swap` the program gives no new clamp positions, so the edge holes are flagged NO CLAMP.

## 4. Research: what is out there

**Papers and standards**
- **Carr Lane:** "Guide to calculating clamping force" (2-D free body, μ ≈ 0.19, SF 2:1; warns that too much force distorts the part) and "Clamp strap" tables (M16 at 84 ft·lb gives ≈ 4000 lbf at the part with a 2:1 lever, and 2× that in the stud). These give the defaults the shop can use in place of 10 kN. https://www.carrlane.com/engineering-resources/fixture-design-priciples/clamping-force , https://www.carrlane.com/engineering-resources/technical-design-information/clamp-strap
- **Kang, Rong, Yang:** "Computer-aided fixture design verification", parts 1–3 (Assembly Automation 2002; IJAMT 2003). Verification framework: geometry, accessibility, stability (fixture stiffness matrix), clamping force. Our check follows the same split. https://www.doi.org/10.1108/01445150210446229
- **Screw theory and LP/QP stability models** for minimum clamping force with friction cones: Chou 1989, Wu 1995, Trappey & Liu 1992, Xiong 1998, and "Quantitative optimization of workpiece–fixture system's clamping forces" (BIT). These are the next step if we want true minimum-norm clamp forces in place of the lumped capacity. https://pure.bit.edu.cn:443/en/publications/quantitative-optimization-of-workpiecefixture-systems-clamping-fo
- **Static friction of workpiece–fixture pairs** (IJMTM 40(4), 2000). Friction depends on fixture element geometry, surface finish, clamp force and coolant, not on material alone, so μ should be an input per setup (0.15 dry steel, lower with coolant). https://pure.psu.edu/en/publications/experimental-evaluation-of-coefficients-of-static-friction-of-com/
- **Thin-plate clamping layout and deflection** (Stuttgart, open access): https://elib.uni-stuttgart.de/bitstream/11682/12933/1/s11740-021-01073-z.pdf , and face-milling clamping prediction (Gdańsk): https://mostwiedzy.pl/pl/publication/download/1/experimentally-aided-operational-virtual-prototyping-to-predict-best-clamping-conditions-for-face-mi_97110.pdf

**Patents**
- **"Machining fixture force balancing"** (US, priority US 63/170,459, Apr 2021). It computes the reaction at every contact point from the part and fixture model (least-norm matrix). If any reaction goes negative (the part lifts off a pad), it changes clamp force, clamp position, contact points or the machining move. This is the same idea as our lift and tipping check, done per contact point. https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12717301

**Datasets.** No public dataset of clamp force against part movement was found. The usable ones are cutting-force datasets for calibrating kc1.1, mc and the force ratios:
- **NIST "Cutting Force Monitoring Experiment 01/02":** table dynamometer and accelerometers, several mills, NIST open licence. https://data.nist.gov/od/id/mds2-3023
- **Mendeley "Inconel 718 end milling cutting forces":** Kistler 9257B, 10 mm 4-flute, 27-run Box–Behnken, raw CSV, CC BY 4.0. https://data.mendeley.com/datasets/3k79zyvysr/1
- **ETH "Dry cutting experiments database Ti6Al4V and Ck45":** 520 orthogonal tests with Kienzle coefficients fitted. https://arxiv.org/pdf/2209.04197
- **KIT multimodal CNC milling dataset** (process monitoring, anomalies). https://publikationen.bibliothek.kit.edu/en/1000182633

## 5. Proposed improvements to design2cnc (in order)

1. **Run `check-holding` after every `design2cnc compile`.** Put its result in the compile report, so generated programs are checked against their own clamps. If any feature moves, either lower that feature's feed (reuse `milling_holding_force::limit_paths` and `lighter_paths`) or add a clamp.
2. **Give clamps a force in the program.** Add `force:` and `stud: M16` / `torque:` to ClearNC `clamp(...)` and `vise { force: }` (this is ClearNC syntax, so it needs a ClearNC change). design2cnc should write the shop's real clamp ratings into the program. Until then, use `--strap-kn`.
3. **Make `strap_checks` use the clamp positions.** Use the turning moment and the stage set, as `check-holding` does, in place of `base = min(L, W)` and the sum of all straps. Use a per-position force in place of one setup-wide side force.
4. **Finish passes next to clamp keep-outs.** When roughing is cut short by a keep-out, check that the finish pass does not meet unroughed stock (bedplate line 187). Either rough that corner in the next stage, or split the finish pass.
5. **`clamp_swap` must give the new clamp positions** (`install_clamps`), otherwise the rest of the setup cannot be checked.
6. **Calibrate against the datasets above.** Fit kc1.1, mc, the radial and axial ratios and the peak factor against the NIST and Mendeley dynamometer data, and keep one material table shared by design2cnc and ClearNC. Today there are three: design2cnc, ClearNC `material_mechanics`, and the one in this check.
7. **Next physics steps:**
   - Contact-point reactions with friction cones (LP), as in the patent and in Wu 1995. This gives the minimum clamp force for each clamp.
   - Dowel-pin and vise models.
   - Dynamic check: natural frequency of the span or overhang against tooth-pass frequency.
