# Holding check: do the clamps hold the part for every feature?

`design2cnc check-holding <program.cnc>` takes a ClearNC milling program (or ClearNC compile
JSON with `--compiled`). For every feature, at every stage, it checks that the clamps on the part
at that moment hold it against the cutting forces. `design2cnc compile` runs the same check on
every milling program it makes.

```
design2cnc check-holding examples/mocha01_bedplate_multistage_mill3.cnc
design2cnc check-holding part.cnc --strap-kn 17.8 --friction 0.2 --safety-factor 2 --json holding.json
design2cnc check-holding compile.json --compiled
design2cnc check-holding part.cnc --fix part_held.cnc     # lower the feed of features that move the part
```

The exit code is 0 when every feature is held, 2 when any feature moves or has no clamp, and 1
on an error. Bending or vibration of the part is reported but does not change the exit code.

**Clamp forces.** They come from the program, in kN:

```
workholding {
  type: strap_clamps
  clamp_force_kn: 17.8                                  # every clamp of the setup (or the vise)
  keep_out: [ clamp(name: "end", force_kn: 12, ...) ]   # this clamp only
}
```

`--strap-kn` (10) and `--vise-kn` (20) are used only where the program gives none. design2cnc
writes the rating its plan used. Without shop data that is 15 kN per strap and 25 kN for the vise:
set `strap_force_kn` / `clamp_force_kn` in `workholding` of `--request-json` to the real ones.

**In `design2cnc compile`.** When a feature would move the part, its feed is lowered (down to
0.02 mm per tooth) and the program is compiled and checked again. If that is not enough, a warning
gives the force per clamp, or the number of clamps, that is needed. Where the program leaves the feed to
ClearNC, the lower feed is written into the operation. The result has a
`holding_check` report with `feed_changes` and `not_held`. `"holding_check": false` in the request
switches it off.

## 1. What design2cnc and ClearNC did before this branch (checked 30 Dec 2026, design2cnc 913886a, ClearNC d2769fc)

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
   - `Fr = 0.5 Ft` (0.4 until 31 Dec 2026; see the measurements below)
   - Axial force: 0.3 Ft. End mills pull the part up (right-hand helix); face mills push it down.
   - Torque on the part: Ft·r, clockwise for M03.
   - Drills use thrust ≈ 0.6 Fc.
4. **Holding.** At each position, only the clamps active at that segment count. Each pad force acts where the clamp sits on the part. The checks are:
   - **sliding**: SF·|Fxy| ≤ μ·ΣN + μ·(ΣN + W + Fdown − Fup)
   - **twisting**: SF·√((F/Fmax)² + (Mz/Mmax)²) ≤ 1. Mz is taken about the centre of the active clamps and includes the spindle torque. Mmax = Σ 2μ·N·rᵢ + table friction. This is the elliptic limit surface for planar sliding with friction (Goyal; Howe & Cutkosky).
   - **tipping**: SF·Fxy·h about the bottom edge the force pushes toward ≤ Σ N·armᵢ + W·arm_g
   - **lift**: SF·Fup ≤ ΣN + W
   - **contacts**: the four checks above treat the clamps together. This one treats each clamp pad and the
     part's corners on the table as separate contacts, each with its own friction limit, and asks whether any set of
     contact forces balances the cut (a linear program, `clearnc_contacts.rs`; 16-sided friction cones). It uses the
     largest cut for each of 8 directions in each of 9 areas of the part, and the one with the most
     tipping. It is often the strictest check.
     - *Vise:* the contacts are the corners of both jaw faces and of the parallels. The moving jaw presses with the vise force and no
       more; the fixed jaw presses back as hard as needed. The program does not say which jaw is fixed, so both ways are checked and
       the worse one counts.
     - *Dowel pins:* the pins take all side force and turning, each up to its limit; only hold-down clamps and weight act against lift
       and tipping. Friction is not counted, because the pin fit has play before the pins carry.
     - The part is taken as rigid, and the parallels as one support as long as the jaws.
   - For each check it also gives the clamp force each clamp needs to pass.
   The same calculation also gives the **least force of each single clamp**, or of the vise. For strap setups: for a feature that does not
   hold, it tries up to 3 more clamps at free places along the part edge (clear of the tool path and the other clamps)
   and prints ready `clamp(...)` lines. A test compiles a program with the proposed clamps and checks that it holds.
5. **Report.** It reports per feature and per stage: peak side, down and lift force, torque, the four utilisations (1.00 = at the limit with the safety factor), the kN needed per clamp, and the worst position and segment. It also lists ClearNC's own workholding findings (M19–M24, SIM02).

   - **Vise:** the jaws close along Y. Along X friction holds (2 μ N); along Y the jaws themselves do. Tipping and lift use the grip height (`jaw_top_z`) and the jaw width (`--jaw-width`, 150 mm).
   - **Dowel pins:** the pins carry all side force and twisting. A pin's limit is the smaller of its shear strength (250 MPa) and the bearing of the hole wall at yield. Pins do not resist lift or tipping: only hold-down clamps and weight do.
   - **Studs and under-supports** in ClearNC's clamp list are not counted as clamps.
6. **Bending and vibration.** Where the cut is over an unsupported span or overhang (between parallels, beyond the vise jaws, between under-supports) it computes the bending under the cut, the first natural frequency of that plate strip, and how much the tooth-pass frequency (and its 2nd and 3rd harmonic) raises the bending. Limit `--vibration-limit`, 0.05 mm; damping ratio 0.03. A part flat on the table counts as supported. Stock
   outside the finished part (scrap) is ignored.

**Material numbers** are in one table, `crates/d2cnc-milling-math/src/cutting_forces.rs`, used by the
planner and by this check. A test compares it with ClearNC's own values. The planner uses one fixed
kc per material, which corresponds to a thick chip; at the 0.02-0.1 mm chips of small end mills
the real value is 1.5 to 2 times higher. The planner's own numbers were left as they are, because
changing them changes every program; the holding check after the compile uses the full curve.

**Aluminium compared with measured cuts.** 34 dynamometer cuts in 6061-T6 (NIST mds2-3023: 12.7 mm end mill and
76 mm shell mill, 0.025-0.15 mm per tooth, 2500 and 5000 rpm) against the table's kc1 700, mc 0.25:

| | End mill (22 cuts) | Shell mill (12 cuts) |
|---|---|---|
| Table mean force / measured | 1.21 (1.03-1.40) | 1.32 (1.24-1.48) |
| Table peak force / measured | 0.83-1.51 | 0.84-0.91 |
| Radial / tangential, fitted (check uses 0.5) | 0.59 | 0.48 |
| Axial / tangential (check uses 0.3) | 0.07-0.23 up | 0.39-0.55 down |

The two force rows of the table above were computed with a radial ratio of 0.4; with 0.5 they are about 4 % higher.
The values were kept. The averages are on the safe side, and a lower table would put the measured peaks (which include
runout) further above the calculated ones. The safety factor of 2.5 covers the 0.83. Three cuts were left out: two
where the steady part of the record was not found cleanly, and one (setup 1, pass 13) whose force is half of what its
listed depth and width give. 

**Stainless steel 304 compared with one published test.** Side milling of 304 with an 8 mm, 4-flute HSS end mill (0.04 mm per
tooth, 3 mm deep, 0.5 mm wide) gave measured cutting coefficients of 5532 N/mm² tangential and 2851 N/mm² radial
(Machines 13(1), 72: https://pdfs.semanticscholar.org/c6f9/1a27f676100198875d468ba6637912ee9254.pdf). At that mean chip of about
0.01 mm the table (kc1 2000, mc 0.21) gives about 5300 N/mm², 5 % lower. The measured radial ratio is 0.52, the check uses 0.5.
This is one cutting condition with thin chips, so it supports the row but does not prove it for thick chips.
**AISI 304 and close relatives, turning.** No open table of measured SS304 milling forces was found beyond the test above, so these are
turning tests, with the chip thickness worked out from nose radius and edge angle:

| Steel, source | Cuts | Chip mm | Speed m/min | Table force / measured |
|---|---|---|---|---|
| AISI 304, coated, [IJIEC 6 (2015) 539-552](https://www.growingscience.com/ijiec/Vol6/IJIEC_2015_15.pdf) | 16 | 0.03-0.14 | 60 / 90 / 120 / 150 | 0.88-1.13 / 1.17-1.33 / 1.27-1.44 / 1.41-1.57 |
| 1.4541 (321), uncoated cermet, [SV-JME](https://www.sv-jme.eu/?ns_articles_pdf=%2Fns_articles%2Ffiles%2Fojs%2F4430%2Fpublic%2F4430-24710-1-PB.pdf&id=3374) | 21 | 0.02-0.11 | 210 | 0.87-1.24, mean 1.04 |
| 316, TiCN, -6° rake, [IASJ](https://iasj.rdd.edu.iq/journals/uploads/2025/01/13/eeba9da6a8ee0cffcec9392280088941.pdf) | 15 conditions | 0.05-0.26 | 20-100 | 0.70-0.96, mean 0.82 |

The stainless row was kept. For 304 at the 60-70 m/min used on the bedplate it fits; at higher speed it is on the safe side. For 316 it
can be 30 % low, which the safety factor of 2.5 covers but which uses part of it (the 316 paper calls its steel 304 in the title). A
fourth 304 turning table (Manufacturing Review 2021) was left out: its force hardly changes with the depth of cut.

**Carbon steel Ck45 and titanium Ti-6Al-4V compared with measured cuts.** ETH Zurich, 519 dry orthogonal turning tests, forces per mm
width in tables B.14 and B.15 of arXiv 2209.04197 (only the 368 tests marked "ok" with a force are used; uncoated carbide, 0° rake,
edge radius about 40 µm). Chips of 0.01-0.2 mm, table kc / mean measured kc:

| | up to 75 m/min | above 75 m/min |
|---|---|---|
| Ck45 (kc1 1700, mc 0.25) | 0.81-1.26 | 0.94-1.19 |
| Ti-6Al-4V (kc1 1400, mc 0.23) | 0.78 at 0.01 mm, else 0.99-1.16 | 1.01-1.24 |

Both rows were kept: they are inside the +/-25 % assumed, and the safety factor covers the low points (thick chips in Ck45,
very thin chips in titanium). The feed force is 0.6-0.9 of the cutting force in Ck45 and 0.5-1.8 in titanium. With the 0.48-0.59
of the milling tests above, this is why the radial ratio went from 0.4 to 0.5. Side forces rise by about 4 %.

**Inconel 718 milling (Mendeley 3k79zyvysr, 24 usable runs).** Inconel was treated as carbon steel; it now has its own row (kc1 2900,
mc 0.25, handbook-level from memory, no source checked). For 22 runs the model gives 1.4-3.9 times the measured mean side force
(2.6 on average, 1.9 if runout makes one tooth do all the cutting). The set cannot calibrate the row: the cut is only 0.2 mm wide with
chips of about 0.005 mm, one force channel is clipped in the 12 mm deep runs, and two runs the authors call abnormal are 2-3 times
higher and match the model (0.94). It says nothing about SUS304.

**Assumed, not measured:** the rest of the force table is handbook-level (about +/-25 %), as are friction, pin
strength and damping. The bending model is a simple beam strip, not a finite-element plate.

**The planner's strap check** (`strap_plan_checks`) now uses the pad positions of every clamp
stage: twisting from the furthest cut corner, and tipping over each edge with each clamp's own
distance. If a stage does not hold, it tries more clamps, and then the existing feed limit applies.

## 3. Results (branch `feat/holding-check` of both repositories)

**Bedplate** (mocha01_bedplate_multistage_mill3, SUS304, 10 kN per strap, μ 0.15, SF 2.5):

- 88 feature-stage rows. 4 do not hold: `profile_outside` with rough_12, lines 362-365, stage 2A, worst 1.43. The four
  combined checks alone give 1.11; the contact check shows that the two end clamps carry most of the load.
- Least force of each clamp: setup 1 end clamps 9.7 kN, edge clamps 1.9 kN; setup 2 end clamps 14.3 kN, edge clamps 2.4 kN.
- With 14.4 kN on each strap everything holds (0.99). At Carr Lane's M16 rating (4000 lbf, about 17.8 kN) the worst is 0.80.
- `--fix` lowers those four feeds from 440 to 272, 298, 296 and 310 mm/min, and everything holds at 10 kN (0.98).
- There is no free place at the part edge for one more clamp in stage 2A.
- **Line 187**, the worst row before (1.70), was a fault in ClearNC. Where a finish pass is split at a clamp keep-out,
  its 4 mm lead-in arc swung out of the roughed corridor into 14 mm of uncut stock at about X323 Y-36. A separate
  carve in Python showed the same. ClearNC now enters such an uncut wall end straight, and the row holds.

**The other 9 ClearNC milling examples:** 8 hold (0.01-0.57). `curved_link_dowel_pins` setup 2 is reported
NOT HELD DOWN: its pins take the side force easily (0.08 or less), but the program has no clamp or screw
that holds the part down. The contact check now says the same.

With the shop's U3510 vise (39.2 kN) `intent_only_manifold` is at 0.29 and `l_bracket_complex` at 0.18; they need at least 11.4 and
6.9 kN from the vise.

**`design2cnc compile`** on `examples/step/hard_jaw_pocket_plate.step` in SS304:

| Vise force | Feed changes | Worst after |
|---|---|---|
| 25 kN (default) | none | 0.35 |
| 7 kN | second-side profile 260 to 189 mm/min | 0.97 |
| 5 kN | profiles 260 to 187 and 260 to 123 mm/min | 1.00 |

Without lowering any feed the vise needs at least 8.7 kN (second side).

When the shop asks for straps but the planner finds no strap positions that hold, the program is written for a vise.
That was silent before; now it is a warning.

## 4. Research: what is out there

**Papers and standards**
- **Carr Lane:** "Guide to calculating clamping force" (2-D free body, μ ≈ 0.19, SF 2:1; warns that too much force distorts the part) and "Clamp strap" tables (M16 at 84 ft·lb gives ≈ 4000 lbf at the part with a 2:1 lever, and 2× that in the stud). These give the defaults the shop can use in place of 10 kN. https://www.carrlane.com/engineering-resources/fixture-design-priciples/clamping-force , https://www.carrlane.com/engineering-resources/technical-design-information/clamp-strap
- **Kang, Rong, Yang:** "Computer-aided fixture design verification", parts 1–3 (Assembly Automation 2002; IJAMT 2003). Verification framework: geometry, accessibility, stability (fixture stiffness matrix), clamping force. Our check follows the same split. https://www.doi.org/10.1108/01445150210446229
- **Screw theory and LP/QP stability models** for minimum clamping force with friction cones: Chou 1989, Wu 1995, Trappey & Liu 1992, Xiong 1998, and "Quantitative optimization of workpiece–fixture system's clamping forces" (BIT). The contacts check in section 2 follows this idea. https://pure.bit.edu.cn:443/en/publications/quantitative-optimization-of-workpiecefixture-systems-clamping-fo
- **Static friction of workpiece–fixture pairs** (IJMTM 40(4), 2000). Friction depends on fixture element geometry, surface finish, clamp force and coolant, not on material alone, so μ should be an input per setup (0.15 dry steel, lower with coolant). https://pure.psu.edu/en/publications/experimental-evaluation-of-coefficients-of-static-friction-of-com/
- **Thin-plate clamping layout and deflection** (Stuttgart, open access): https://elib.uni-stuttgart.de/bitstream/11682/12933/1/s11740-021-01073-z.pdf , and face-milling clamping prediction (Gdańsk): https://mostwiedzy.pl/pl/publication/download/1/experimentally-aided-operational-virtual-prototyping-to-predict-best-clamping-conditions-for-face-mi_97110.pdf

**Patents**
- **"Machining fixture force balancing"** (US, priority US 63/170,459, Apr 2021). It computes the reaction at every contact point from the part and fixture model (least-norm matrix). If any reaction goes negative (the part lifts off a pad), it changes clamp force, clamp position, contact points or the machining move. This is the same idea as our lift and tipping check, done per contact point. https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12717301

**Datasets.** No public dataset of clamp force against part movement was found. The usable ones are cutting-force datasets for calibrating kc1.1, mc and the force ratios:
- **NIST "Cutting Force Monitoring Experiment 01/02":** table dynamometer and accelerometers, several mills, NIST open licence. https://data.nist.gov/od/id/mds2-3023
- **Mendeley "Inconel 718 end milling cutting forces":** Kistler 9257B, 10 mm 4-flute, 27-run Box–Behnken, raw CSV, CC BY 4.0. https://data.mendeley.com/datasets/3k79zyvysr/1
- **ETH "Dry cutting experiments database Ti6Al4V and Ck45":** 520 orthogonal tests, forces tabulated in the paper (used above). https://arxiv.org/pdf/2209.04197
  Raw force records: https://e1.pcloud.link/publink/show?code=kZqCC4ZnPc3kxsujyVIFiCN1bma05xPpv9V
- **KIT multimodal CNC milling dataset** (process monitoring, anomalies). https://publikationen.bibliothek.kit.edu/en/1000182633

## 5. Still open

1. **Measured milling in stainless steel with thicker chips.** SUS304 now rests on one milling and 16 turning cuts.
2. **Measured damping and stiffness** (a tap test on the machine) for the vibration check.
3. **Real strap force of the shop** (or the tightening torque), in place of the assumed 10 kN.
   M16 stud, nut factor 0.2: force at the pad (kN) = torque (N·m) / 3.2 x (heel to stud) / (heel to pad). Stud halfway: 92 N·m
   gives 14.4 kN. Thread friction changes this by 25-30 %.
4. **Proposed clamps are printed, not written into the program.** Someone must check that the T-slots allow the place.

## 6. Tests

`staged_and_oneshot` reads part files from `test_files` of the d2o repository, in the folder around design2cnc or in `d2o` next to it.

Three `d2cnc-milling-cam` library tests fail, on main (913886a) as well: `config_key_changes_when_feature_intents_toggle...` and
two `finish_envelope_...` tests. Seven milling-cam test files need the `sc_occ` crate, which is not in this repository.
