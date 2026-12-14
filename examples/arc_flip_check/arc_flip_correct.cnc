clearnc v1
// Flipped-side arc check: 80 x 60 plate, R10 corners, finished from the back (-Z).
program "ARC_FLIP_CHECK" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 80mm, 20mm) }
tools {
  tool em_10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 32mm, center_cutting: true, comp_mode: cam, material: coated_carbide }
}
contour outer { rect center: (0mm, 0mm), size: (80mm, 60mm), corner_rad: 10mm }

setup "Op 1 - Face" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Outline top side" {
    profile_outside { tool: em_10, contour: outer, z_top: 0mm, z_bottom: -4mm, step_down: 2mm, comp_mode: cam, lead_in: arc(rad: 3mm), speed: 6000 rpm, feed: 800 mm/min, coolant: flood }
  }
}

setup "Op 2 - Flipped" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "180deg_about_x", grip_z: 8mm, jaw_top_z: -12mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 3mm, cut_direction: climb }
  step "Outline back side" {
    profile_outside { tool: em_10, contour: outer, z_top: 0mm, z_bottom: -4mm, step_down: 2mm, comp_mode: cam, lead_in: arc(rad: 3mm), speed: 6000 rpm, feed: 800 mm/min, coolant: flood }
  }
}
