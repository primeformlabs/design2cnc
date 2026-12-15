//! One end mill rule for the price, the review, the plan, and SubCAD (`milling_end_mill_rule.py`).

use serde_json::Value;

use crate::util::{fmt_g, pos_num, round_dp};

pub const POCKET_WIDTH_RATIO: f64 = 0.8;
pub const TOLERANCE_MM: f64 = 0.05;
pub const NECK_RELIEF_MM: f64 = 0.1;

pub fn is_insert_kind(category: Option<&str>) -> bool {
    matches!(
        category,
        Some("indexable_end_mill" | "shoulder_mill" | "high_feed_mill" | "face_mill")
    )
}

/// The material height that the flutes cut (an old record keeps its flute length as its reach).
pub fn flute(cutter: &Value) -> Option<f64> {
    pos_num(cutter.get("flute_mm")).or_else(|| pos_num(cutter.get("reach_mm")))
}

/// How deep the tip goes below the highest material near the step: the recorded reach, else the flute length.
pub fn reach(cutter: &Value) -> Option<f64> {
    pos_num(cutter.get("reach_mm")).or_else(|| flute(cutter))
}

/// The deepest wall that one cutter cuts: its flute length (a solid straight-shank end mill),
/// its relieved neck/reduced-shank reach when `neck_diameter_mm` or `shank_diameter_mm` is
/// narrower than `diameter_mm - NECK_RELIEF_MM`, or its reach (an insert cutter).
pub fn wall_reach(cutter: &Value) -> f64 {
    let cat = cutter.get("category").and_then(Value::as_str);
    if is_insert_kind(cat) {
        return reach(cutter).unwrap_or(0.0);
    }
    let reach_val = reach(cutter).unwrap_or(0.0);
    let mut length = flute(cutter).unwrap_or(0.0).min(reach_val);
    let diameter = pos_num(cutter.get("diameter_mm")).unwrap_or(0.0);
    if diameter > 0.0 && reach_val > length + 1e-6 {
        let narrow = diameter - NECK_RELIEF_MM + 1e-9;
        if let (Some(n), Some(nl)) = (
            pos_num(cutter.get("neck_diameter_mm")),
            pos_num(cutter.get("neck_length_mm")),
        ) {
            if n <= narrow {
                length = length.max(nl.min(reach_val));
                if nl < reach_val - 1e-6 {
                    return length;
                }
            }
        }
        if let Some(s) = pos_num(cutter.get("shank_diameter_mm")) {
            if s <= narrow {
                length = length.max(reach_val);
            }
        }
    }
    length
}

/// How deep the tool goes down a hole whose wall its own flutes cut (`milling_end_mill_rule.hole_reach`).
pub fn hole_reach(cutter: &Value) -> f64 {
    let diameter = pos_num(cutter.get("diameter_mm")).unwrap_or(0.0);
    let projection = pos_num(cutter.get("stickout_mm"))
        .or_else(|| reach(cutter))
        .unwrap_or(0.0);
    if is_insert_kind(cutter.get("category").and_then(Value::as_str)) {
        return reach(cutter).unwrap_or(0.0);
    }
    let flute_len = pos_num(cutter.get("flute_mm"))
        .or_else(|| pos_num(cutter.get("flute_length_mm")))
        .or_else(|| flute(cutter))
        .unwrap_or(0.0);
    let proj_cap = if projection > 0.0 {
        projection
    } else {
        f64::INFINITY
    };
    let mut length = flute_len.min(proj_cap);
    let narrow = diameter - NECK_RELIEF_MM + 1e-9;
    let neck = pos_num(cutter.get("neck_diameter_mm"));
    let neck_length = pos_num(cutter.get("neck_length_mm"));
    if let (Some(n), Some(nl)) = (neck, neck_length) {
        if n <= narrow {
            let cap = if projection > 0.0 { projection } else { nl };
            length = length.max(nl.min(cap));
            if nl < projection - 1e-6 {
                return length;
            }
        }
    }
    if let Some(shank) = pos_num(cutter.get("shank_diameter_mm")) {
        if shank <= narrow {
            length = length.max(projection);
        }
    }
    length
}

/// The end mill that flattens the floor of a drilled hole fits the hole (`milling_end_mill_rule.hole_floor_fits`).
pub fn hole_floor_fits(cutter: &Value, hole_diameter: f64, depth: Option<f64>) -> bool {
    let Some(diameter) = pos_num(cutter.get("diameter_mm")) else {
        return false;
    };
    if diameter > hole_diameter + 1e-6 {
        return false;
    }
    match depth {
        None => true,
        Some(d) if d <= 0.0 => true,
        Some(d) => hole_reach(cutter) + TOLERANCE_MM >= d,
    }
}

/// The largest cutter diameter for a pocket or a slot whose narrow side is `narrow`.
pub fn pocket_width(narrow: Option<f64>, slot: bool) -> Option<f64> {
    let n = narrow?;
    Some(if slot { n } else { POCKET_WIDTH_RATIO * n })
}

/// The cutter cuts a wall `wall` high, `depth` deep (None: the wall) and is at most `width` wide.
pub fn fits(cutter: &Value, wall: f64, depth: Option<f64>, width: Option<f64>) -> bool {
    let Some(diameter) = pos_num(cutter.get("diameter_mm")) else {
        return false;
    };
    if let Some(w) = width {
        if diameter > w + 1e-6 {
            return false;
        }
    }
    if wall > 0.0 && wall_reach(cutter) + TOLERANCE_MM < wall {
        return false;
    }
    let deepest = depth.unwrap_or(0.0).max(wall);
    deepest <= 0.0 || reach(cutter).unwrap_or(0.0) + TOLERANCE_MM >= deepest
}

/// The customer's words when no cutter fits.
pub fn reason(wall: f64, narrow: Option<f64>, limit: Option<f64>, slot: bool) -> String {
    let width_limit = pocket_width(narrow, slot);
    if let Some(lim) = limit {
        if width_limit.is_none() || lim < width_limit.unwrap() - 1e-6 {
            return format!(
                "No end mill of Ø{} mm or less that we have or can buy cuts a {} mm deep wall.",
                fmt_g(round_dp(lim, 3)),
                fmt_g(wall)
            );
        }
    }
    if let Some(n) = narrow {
        return format!(
            "No end mill that we have or can buy fits the {} mm width and cuts a {} mm deep wall.",
            fmt_g(n),
            fmt_g(wall)
        );
    }
    format!(
        "No end mill that we have or can buy cuts a {} mm deep wall.",
        fmt_g(wall)
    )
}

/// The customer's words when end mills fit the width and the wall, but none reaches the floor.
pub fn reach_reason(diameter: f64, depth: f64) -> String {
    format!(
        "No end mill of Ø{} mm or less that we have or can buy reaches the floor {} mm below the material next to it.",
        fmt_g(diameter),
        fmt_g(depth)
    )
}

/// The depth that one side cuts of a wall open at both ends.
pub fn two_sided_depth(depth: f64, cutters: &[Value], width: Option<f64>, overlap: f64) -> f64 {
    let mills: Vec<&Value> = cutters
        .iter()
        .filter(|c| c.get("category").and_then(Value::as_str) == Some("end_mill"))
        .collect();
    if mills.is_empty() || mills.iter().any(|c| fits(c, depth, None, width)) {
        return depth;
    }
    let half = depth / 2.0 + overlap;
    if mills.iter().any(|c| fits(c, half, None, width)) {
        round_dp(half, 4)
    } else {
        depth
    }
}

/// The cutter cuts a pocket or a slot whose narrow side is `narrow` and whose wall is `wall` high.
pub fn pocket_fits(
    cutter: &Value,
    narrow: Option<f64>,
    wall: f64,
    limit: Option<f64>,
    slot: bool,
    depth: Option<f64>,
) -> bool {
    let mut width = pocket_width(narrow, slot);
    if let Some(lim) = limit {
        width = Some(match width {
            None => lim,
            Some(w) => w.min(lim),
        });
    }
    if fits(cutter, wall, depth, width) {
        return true;
    }
    let Some(diameter) = pos_num(cutter.get("diameter_mm")) else {
        return false;
    };
    if let Some(n) = narrow {
        (diameter - n).abs() <= TOLERANCE_MM
            && wall <= diameter + 1e-6
            && limit.map_or(true, |lim| diameter <= lim + 1e-6)
            && fits(cutter, wall, depth, None)
    } else {
        false
    }
}
