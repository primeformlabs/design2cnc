//! 1:1 Rust port of `backend/app/services/milling_end_mill_rule.py`: one rule for the end mill of a milling step
//! (#878): the price, the machining review, the plan and the release agree.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
#![allow(non_snake_case, dead_code)]

use crate::shared::prelude::*;

pub const POCKET_WIDTH_RATIO: f64 = 0.8;
pub const TOLERANCE_MM: f64 = 0.05;
pub const INSERT_KINDS: &[&str] = &["indexable_end_mill", "shoulder_mill", "high_feed_mill", "face_mill"];
/// A neck or a reduced shank goes down a wall that the flutes cut only when it is narrower than the cutter by this
/// much on the diameter.
pub const NECK_RELIEF_MM: f64 = 0.1;

// py: backend/app/services/milling_end_mill_rule.py::_number @ 0684344d95ea
pub fn _number(value: &Value) -> Option<f64> {
    let number = py_float(value).ok()?;
    if number == number && number.abs() != f64::INFINITY && number > 0.0 {
        Some(number)
    } else {
        None
    }
}

// py: backend/app/services/milling_end_mill_rule.py::flute @ bacd973d9b2c
pub fn flute(cutter: &Value) -> Option<f64> {
    or_num(_number(get(cutter, "flute_mm")), _number(get(cutter, "reach_mm")))
}

// py: backend/app/services/milling_end_mill_rule.py::reach @ 3e04fcfd90af
pub fn reach(cutter: &Value) -> Option<f64> {
    or_num(_number(get(cutter, "reach_mm")), flute(cutter))
}

// py: backend/app/services/milling_end_mill_rule.py::wall_reach @ d744300f2df7
pub fn wall_reach(cutter: &Value) -> f64 {
    if str_in(get(cutter, "category"), INSERT_KINDS) {
        return reach(cutter).unwrap_or(0.0);
    }
    let reach_val = or_num(reach(cutter), Some(0.0)).unwrap();
    let mut length = py_min2(or_num(flute(cutter), Some(0.0)).unwrap(), reach_val);
    let diameter = or_num(_number(get(cutter, "diameter_mm")), Some(0.0)).unwrap();
    if diameter > 0.0 && reach_val > length + 1e-6 {
        let narrow = diameter - NECK_RELIEF_MM + 1e-9;
        let neck = _number(get(cutter, "neck_diameter_mm")).or_else(|| _number(get(cutter, "neck_dia_mm")));
        let neck_length = _number(get(cutter, "neck_length_mm")).or_else(|| _number(get(cutter, "neck_len_mm")));
        if let Some(neck) = neck {
            if neck <= narrow {
                let nl = neck_length.unwrap_or(reach_val);
                length = py_max2(length, py_min2(nl, reach_val));
                if nl < reach_val - 1e-6 {
                    return length;
                }
            }
        }
        if let Some(shank) = _number(get(cutter, "shank_diameter_mm")) {
            if shank <= narrow {
                length = py_max2(length, reach_val);
            }
        }
    }
    length
}

// py: backend/app/services/milling_end_mill_rule.py::hole_reach @ 668e09e067de
pub fn hole_reach(cutter: &Value) -> f64 {
    let diameter = or_num(_number(get(cutter, "diameter_mm")), Some(0.0)).unwrap();
    let projection = or_num(or_num(_number(get(cutter, "stickout_mm")), reach(cutter)), Some(0.0)).unwrap();
    if str_in(get(cutter, "category"), INSERT_KINDS) {
        return or_num(reach(cutter), Some(0.0)).unwrap();
    }
    let flutes = or_num(
        or_num(or_num(_number(get(cutter, "flute_mm")), _number(get(cutter, "flute_length_mm"))), flute(cutter)),
        Some(0.0),
    )
    .unwrap();
    let mut length = py_min2(flutes, if projection != 0.0 { projection } else { f64::INFINITY });
    let narrow = diameter - NECK_RELIEF_MM + 1e-9;
    let neck = _number(get(cutter, "neck_diameter_mm")).or_else(|| _number(get(cutter, "neck_dia_mm")));
    let neck_length = _number(get(cutter, "neck_length_mm")).or_else(|| _number(get(cutter, "neck_len_mm")));
    if let Some(neck) = neck {
        if neck <= narrow {
            let nl = neck_length.unwrap_or(if projection != 0.0 { projection } else { length });
            length = py_max2(length, py_min2(nl, if projection != 0.0 { projection } else { nl }));
            if projection != 0.0 && nl < projection - 1e-6 {
                return length; // the shank above the neck
            }
        }
    }
    if let Some(shank) = _number(get(cutter, "shank_diameter_mm")) {
        if shank <= narrow {
            length = py_max2(length, projection);
        }
    }
    length
}

// py: backend/app/services/milling_end_mill_rule.py::hole_floor_fits @ 825e64917bbf
pub fn hole_floor_fits(cutter: &Value, hole_diameter: f64, depth: Option<f64>) -> bool {
    match _number(get(cutter, "diameter_mm")) {
        Some(diameter) if diameter <= hole_diameter + 1e-6 => {}
        _ => return false,
    }
    !num_truthy(depth) || hole_reach(cutter) + TOLERANCE_MM >= depth.unwrap()
}

// py: backend/app/services/milling_end_mill_rule.py::pocket_width @ 7d30f526a22f
pub fn pocket_width(narrow: Option<f64>, slot: bool) -> Option<f64> {
    let narrow = narrow?;
    Some(if slot { narrow } else { POCKET_WIDTH_RATIO * narrow })
}

// py: backend/app/services/milling_end_mill_rule.py::fits @ 0b1369521caf
/// Python defaults: `wall=0.0`, `depth=None`, `width=None`.
pub fn fits(cutter: &Value, wall: f64, depth: Option<f64>, width: Option<f64>) -> bool {
    let diameter = match _number(get(cutter, "diameter_mm")) {
        Some(d) => d,
        None => return false,
    };
    if let Some(width) = width {
        if diameter > width + 1e-6 {
            return false;
        }
    }
    if wall > 0.0 && wall_reach(cutter) + TOLERANCE_MM < wall {
        return false;
    }
    let deepest = py_max2(or_num(depth, Some(0.0)).unwrap(), wall);
    deepest <= 0.0 || or_num(reach(cutter), Some(0.0)).unwrap() + TOLERANCE_MM >= deepest
}

// py: backend/app/services/milling_end_mill_rule.py::reason @ 6d05a57680b3
/// Python defaults: `narrow=None`, `limit=None`, `slot=False`.
pub fn reason(wall: f64, narrow: Option<f64>, limit: Option<f64>, slot: bool) -> String {
    let width_limit = pocket_width(narrow, slot);
    if let Some(limit) = limit {
        if width_limit.map_or(true, |w| limit < w - 1e-6) {
            return format!(
                "No end mill of Ø{} mm or less that we have or can buy cuts a {} mm deep wall.",
                fmt_g(py_round(limit, 3)),
                fmt_g(wall)
            );
        }
    }
    if let Some(narrow) = narrow {
        return format!(
            "No end mill that we have or can buy fits the {} mm width and cuts a {} mm deep wall.",
            fmt_g(narrow),
            fmt_g(wall)
        );
    }
    format!("No end mill that we have or can buy cuts a {} mm deep wall.", fmt_g(wall))
}

// py: backend/app/services/milling_end_mill_rule.py::reach_reason @ 7ce6021c6223
pub fn reach_reason(diameter: f64, depth: f64) -> String {
    format!(
        "No end mill of Ø{} mm or less that we have or can buy reaches the floor {} mm below the material next to it.",
        fmt_g(diameter),
        fmt_g(depth)
    )
}

// py: backend/app/services/milling_end_mill_rule.py::two_sided_depth @ 89616f58559f
/// Python defaults: `width=None`, `overlap=0.5`.
pub fn two_sided_depth(depth: f64, cutters: Option<&[Value]>, width: Option<f64>, overlap: f64) -> f64 {
    let mills: Vec<&Value> =
        cutters.unwrap_or(&[]).iter().filter(|c| get_str(c, "category") == Some("end_mill")).collect();
    if mills.is_empty() || mills.iter().any(|c| fits(c, depth, None, width)) {
        return depth;
    }
    let half = depth / 2.0 + overlap;
    if mills.iter().any(|c| fits(c, half, None, width)) {
        py_round(half, 4)
    } else {
        depth
    }
}

// py: backend/app/services/milling_end_mill_rule.py::pocket_fits @ 8ea44263bfa9
/// Python defaults: `limit=None`, `slot=False`, `depth=None`.
pub fn pocket_fits(
    cutter: &Value,
    narrow: Option<f64>,
    wall: f64,
    limit: Option<f64>,
    slot: bool,
    depth: Option<f64>,
) -> bool {
    let mut width = pocket_width(narrow, slot);
    if let Some(limit) = limit {
        width = Some(match width {
            None => limit,
            Some(w) => py_min2(w, limit),
        });
    }
    if fits(cutter, wall, depth, width) {
        return true;
    }
    let diameter = _number(get(cutter, "diameter_mm"));
    match (narrow, diameter) {
        (Some(narrow), Some(diameter)) => {
            (diameter - narrow).abs() <= TOLERANCE_MM
                && wall <= diameter + 1e-6
                && limit.map_or(true, |l| diameter <= l + 1e-6)
                && fits(cutter, wall, depth, None)
        }
        _ => false,
    }
}
