//! Time the roughing and finishing passes of a designer relief.

use std::f64::consts::PI;

use serde::Serialize;
use serde_json::{json, Value};

use crate::util::{fin_num, pos_num, round_dp};

const RELIEF_AXIAL_STEP_RATIO: f64 = 0.5;
const MAX_RADIAL_STEP_RATIO: f64 = 0.4;

struct Cutter {
    diameter: f64,
    rpm: f64,
    feed: f64,
    passes: u32,
    area: f64,
    ring: f64,
    pockets: i64,
}

#[derive(Clone, Serialize)]
struct Passes {
    cutter_mm: f64,
    rpm: f64,
    feed_mm_min: f64,
    passes: u32,
    area_mm2: f64,
    path_mm: f64,
    cutting_seconds: f64,
    seconds: f64,
}

impl Cutter {
    // py: backend/app/services/cost_pricing.py::relief_milling_time.work
    fn work(&self, area: f64, ring: f64, position: f64) -> Passes {
        let area = area.max(0.0);
        let ring = ring.max(0.0);
        let rows = (area - ring * self.diameter).max(0.0) / (MAX_RADIAL_STEP_RATIO * self.diameter);
        let path = (ring + rows) * f64::from(self.passes);
        let cutting_seconds = path / self.feed * 60.0;
        Passes {
            cutter_mm: self.diameter,
            rpm: round_dp(self.rpm, 0),
            feed_mm_min: round_dp(self.feed, 1),
            passes: self.passes,
            area_mm2: round_dp(area, 1),
            path_mm: round_dp(path, 1),
            cutting_seconds,
            seconds: cutting_seconds + self.pockets as f64 * f64::from(self.passes) * position,
        }
    }
}

// py: backend/app/services/cost_pricing.py::relief_milling_time
pub fn relief_milling_time(
    relief: &Value,
    cutting: &Value,
    rates: &Value,
    fixed_chain: bool,
) -> Value {
    let unavailable = |reason| json!({"seconds": null, "reason": reason});
    let finish = pos_num(relief.get("cutter_mm"));
    let depth = pos_num(relief.get("depth_mm"));
    let area = pos_num(relief.get("milled_area_mm2"));
    let (Some(finish), Some(depth), Some(area)) = (finish, depth, area) else {
        return unavailable("The relief has no recorded cutter, depth or area.");
    };
    let speed = pos_num(cutting.pointer("/end_mill/vc_m_min"));
    let feed_ratio = pos_num(cutting.pointer("/end_mill/feed_per_tooth_ratio"));
    let (Some(speed), Some(feed_ratio)) = (speed, feed_ratio) else {
        return unavailable("The material has no end mill cutting data.");
    };
    let top = pos_num(relief.get("max_spindle_rpm"));
    let change = fin_num(relief.get("tool_change_seconds"))
        .unwrap_or_default()
        .max(0.0);
    let position = fin_num(rates.get("hole_position_seconds"))
        .unwrap_or_default()
        .max(0.0);
    let legacy_tool = json!({
        "cutter_mm": finish, "flutes": relief["flutes"], "area_mm2": area,
        "ring_mm": relief["milled_perimeter_mm"], "pockets": relief["pocket_count"],
    });
    let mut tools: Vec<_> = relief["tools"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|tool| tool.is_object())
        .collect();
    if tools.is_empty() {
        tools.push(&legacy_tool);
    }
    let mut usable = Vec::new();
    for tool in tools {
        let Some(diameter) =
            pos_num(tool.get("cutter_mm")).filter(|diameter| *diameter >= finish - 1e-6)
        else {
            continue;
        };
        let Some(flutes) = pos_num(tool.get("flutes")) else {
            if (diameter - finish).abs() < 1e-6 {
                return unavailable("The end mill has no recorded number of flutes.");
            }
            continue;
        };
        let rpm = 1000.0 * speed / (PI * diameter);
        let rpm = top.map_or(rpm, |top| rpm.min(top));
        usable.push(Cutter {
            diameter,
            rpm,
            feed: feed_ratio * diameter * flutes * rpm,
            passes: (depth / (RELIEF_AXIAL_STEP_RATIO * diameter) - 1e-9)
                .ceil()
                .max(1.0) as u32,
            area: fin_num(tool.get("area_mm2")).unwrap_or_default(),
            ring: fin_num(tool.get("ring_mm")).unwrap_or_default(),
            pockets: fin_num(tool.get("pockets")).unwrap_or_default() as i64,
        });
    }
    usable.sort_by(|a, b| b.diameter.total_cmp(&a.diameter));
    if usable
        .last()
        .is_none_or(|tool| (tool.diameter - finish).abs() > 1e-6)
    {
        return unavailable("The relief has no record of its finishing end mill.");
    }

    let mut best: Vec<(f64, Vec<Passes>)> = Vec::with_capacity(usable.len());
    for (index, tool) in usable.iter().enumerate() {
        let alone = tool.work(tool.area, tool.ring, position);
        let first = (!fixed_chain || index == 0).then(|| (alone.seconds, vec![alone]));
        let start = if fixed_chain {
            index.saturating_sub(1)
        } else {
            0
        };
        let previous = (start..index).map(|before| {
            let (seconds, chain) = &best[before];
            let previous = &usable[before];
            let rest = tool.work(
                tool.area - previous.area,
                tool.ring - previous.ring,
                position,
            );
            let seconds = seconds + change + rest.seconds;
            let mut chain = chain.clone();
            chain.push(rest);
            (seconds, chain)
        });
        best.push(
            first
                .into_iter()
                .chain(previous)
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .unwrap(),
        );
    }

    let (seconds, mut chain) = best.pop().unwrap();
    let cutting_seconds = chain.iter().map(|pass| pass.cutting_seconds).sum();
    let path_mm = chain.iter().map(|pass| pass.path_mm).sum();
    for pass in &mut chain {
        pass.cutting_seconds = round_dp(pass.cutting_seconds, 1);
        pass.seconds = round_dp(pass.seconds, 1);
    }
    let last = chain.last().unwrap();
    json!({
        "seconds": round_dp(seconds, 1), "cutting_seconds": round_dp(cutting_seconds, 1),
        "rpm": last.rpm, "feed_mm_min": last.feed_mm_min, "passes": last.passes,
        "path_mm": round_dp(path_mm, 1), "tool_changes": chain.len() - 1, "tools": chain,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixed_relief_chain_matches_python() {
        let relief = json!({
            "cutter_mm": 2, "depth_mm": 1.8, "milled_area_mm2": 900,
            "max_spindle_rpm": 6000, "tool_change_seconds": 12,
            "tools": [
                {"cutter_mm": 5, "flutes": 3, "area_mm2": 750, "ring_mm": 68, "pockets": 1},
                {"cutter_mm": 2, "flutes": 2, "area_mm2": 900, "ring_mm": 102, "pockets": 2},
            ],
        });
        let cutting = json!({"end_mill": {"vc_m_min": 80, "feed_per_tooth_ratio": 0.01}});
        let rates = json!({"hole_position_seconds": 2});
        let time = relief_milling_time(&relief, &cutting, &rates, true);

        assert_eq!(time["seconds"].as_f64(), Some(111.7));
        assert_eq!(time["cutting_seconds"].as_f64(), Some(89.7));
        assert_eq!(time["path_mm"].as_f64(), Some(546.0));
        assert_eq!(time["tools"][1]["area_mm2"].as_f64(), Some(150.0));
        assert_eq!(time["tools"][1]["passes"], 2);
    }
}
