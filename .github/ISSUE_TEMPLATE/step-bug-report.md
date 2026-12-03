---
name: STEP Manufacturability / CAM Bug Report
about: Report a STEP part that failed to classify, plan, translate to ClearNC, or post-process cleanly
title: "[STEP] "
labels: ["bug", "step-case"]
---

### Part & Process Details
- **Expected process:** (3-axis milling / 2-axis CNC lathe / turn-mill)
- **Material family / grade:** (e.g. aluminum AL6061-T6, steel EN8, stainless SS304)
- **Target controller:** (e.g. `mitsubishi_m80`, `syntec_22ta`, `fanuc_0i`, `haas_ngc`)
- **Design2CNC version or commit:**

### What Happened?
Describe what Design2CNC produced (wrong process, missing feature, tool reach error, ClearNC collision/load diagnostic, or G-code controller issue).

### Expected Behavior
What should the planned operations / toolpaths / G-code have done?

### Reproducible Inputs
- Attach a **minimal `.step` / `.stp` file** (non-confidential geometry) if possible.
- If using custom shop tools or machine profile, attach the `--request-json` file or paste the relevant snippet.
- Paste the CLI summary output or ClearNC diagnostic messages.
