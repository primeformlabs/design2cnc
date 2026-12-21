//! Standard ISO/metric lathe and 3-axis VMC cutting tool catalogue.
//!
//! Pure geometry and tooling definitions with zero vendor-specific pricing.
//! Downstream shop systems can attach live supplier pricing or custom catalog overlays via
//! [`register_row_overlay`].

#![forbid(unsafe_code)]
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

pub mod d2o;
pub mod data;
pub mod families;
pub mod planner;

use sc_py::{py_json_dumps_canonical, py_sha256_hex, BTreeSet, JsonMap, Value};
use std::sync::OnceLock;

pub const SCHEMA_VERSION: &str = "tool-catalogue/v1";
pub const CATALOGUE_DATE: &str = "2026.10.25";

/// Optional row-overlay hook (e.g. for shop-specific supplier pricing) registered before first [`catalogue`] call.
pub type RowOverlayFn = fn(Vec<Value>) -> Vec<Value>;

static ROW_OVERLAY: OnceLock<RowOverlayFn> = OnceLock::new();

/// Register an optional row overlay applied to standard catalogue rows before caching.
/// Must be called before the first [`catalogue`] call; subsequent calls are ignored.
pub fn register_row_overlay(overlay: RowOverlayFn) -> bool {
    ROW_OVERLAY.set(overlay).is_ok()
}

/// Build (and cache) the full tool catalogue.
pub fn catalogue() -> &'static Value {
    static CACHE: OnceLock<Value> = OnceLock::new();
    CACHE.get_or_init(|| {
        let raw_rows = data::all_rows().expect("catalogue data::all_rows failed");
        let mut rows = match ROW_OVERLAY.get() {
            Some(overlay) => overlay(raw_rows),
            None => raw_rows
                .into_iter()
                .map(|mut r| {
                    if let Some(obj) = r.as_object_mut() {
                        obj.remove("price_inr");
                        obj.remove("price_basis");
                    }
                    r
                })
                .collect(),
        };
        for row in &mut rows {
            let family = row
                .get("family")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let cat = d2o::category(&family);
            let sp = d2o::specs(row);
            if let Some(obj) = row.as_object_mut() {
                obj.insert("category".to_string(), Value::String(cat.to_string()));
                obj.insert("specs".to_string(), Value::Object(sp));
                if !obj.contains_key("dimension_basis") {
                    obj.insert(
                        "dimension_basis".to_string(),
                        Value::String("standard-derived".to_string()),
                    );
                }
                let is_maker =
                    obj.get("dimension_basis").and_then(Value::as_str) == Some("maker catalogue");
                obj.insert("maker_data".to_string(), Value::Bool(is_maker));
            }
        }
        let rows_val = Value::Array(rows);
        let rows_json = py_json_dumps_canonical(&rows_val);
        let Value::Array(mut rows) = rows_val else {
            unreachable!()
        };
        let digest = &py_sha256_hex(rows_json.as_bytes())[..8];
        let version = format!("{CATALOGUE_DATE}.{digest}");
        for row in &mut rows {
            if let Some(obj) = row.as_object_mut() {
                obj.insert("version".to_string(), Value::String(version.clone()));
            }
        }
        let mut fam_list: Vec<Value> = Vec::new();
        for (name, spec) in families::families() {
            let mut m = JsonMap::new();
            m.insert("family".to_string(), Value::String(name.clone()));
            m.insert(
                "item_kind".to_string(),
                spec.get("item_kind").cloned().unwrap_or(Value::Null),
            );
            m.insert(
                "machines".to_string(),
                spec.get("machines")
                    .cloned()
                    .unwrap_or(Value::Array(vec![])),
            );
            m.insert(
                "standard".to_string(),
                spec.get("standard").cloned().unwrap_or(Value::Null),
            );
            m.insert(
                "params".to_string(),
                spec.get("params")
                    .cloned()
                    .unwrap_or(Value::Object(JsonMap::new())),
            );
            m.insert(
                "category".to_string(),
                Value::String(d2o::category(name).to_string()),
            );
            fam_list.push(Value::Object(m));
        }
        let mut out = JsonMap::new();
        out.insert(
            "schema_version".to_string(),
            Value::String(SCHEMA_VERSION.to_string()),
        );
        out.insert("version".to_string(), Value::String(version));
        out.insert("families".to_string(), Value::Array(fam_list));
        out.insert("rows".to_string(), Value::Array(rows));
        Value::Object(out)
    })
}

/// Filter the cached tool catalogue by machine type and/or family names.
pub fn select(machines: Option<&str>, families_filter: Option<&[String]>) -> Value {
    let full = catalogue();
    let all_rows = full
        .get("rows")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let has_fam_filter = families_filter.map_or(false, |f| !f.is_empty());
    let rows: Vec<Value> = all_rows
        .iter()
        .filter(|r| {
            let machine_ok = match machines {
                None => true,
                Some(m) => r
                    .get("machines")
                    .and_then(Value::as_array)
                    .map_or(false, |arr| arr.iter().any(|x| x.as_str() == Some(m))),
            };
            let fam_ok = if !has_fam_filter {
                true
            } else {
                let rf = r.get("family").and_then(Value::as_str).unwrap_or("");
                families_filter.unwrap().iter().any(|f| f == rf)
            };
            machine_ok && fam_ok
        })
        .cloned()
        .collect();
    let used_fams: BTreeSet<String> = rows
        .iter()
        .filter_map(|r| r.get("family").and_then(Value::as_str).map(String::from))
        .collect();
    let fams: Vec<Value> = full
        .get("families")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter(|f| {
                    f.get("family")
                        .and_then(Value::as_str)
                        .map_or(false, |name| used_fams.contains(name))
                })
                .cloned()
                .collect()
        })
        .unwrap_or_default();
    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        full.get("schema_version").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "version".to_string(),
        full.get("version").cloned().unwrap_or(Value::Null),
    );
    out.insert("families".to_string(), Value::Array(fams));
    out.insert("rows".to_string(), Value::Array(rows));
    Value::Object(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ball_end_mill_catalog_includes_standard_and_long_neck_4d_6d() {
        let rows = data::all_rows().expect("all_rows");
        let balls: Vec<&Value> = rows
            .iter()
            .filter(|r| r.get("family").and_then(Value::as_str) == Some("ball_end_mill"))
            .collect();

        // 11 standard 2D stub rows (D1..D20) + 8 diameters (D2..D12) * 2 long-neck reaches (4D, 6D) = 27
        assert_eq!(balls.len(), 27, "expected 11 standard + 16 long-neck ball end mills");

        for d in [1_i64, 2, 3, 4, 5, 6, 8, 10, 12, 16, 20] {
            let std_id = format!("ball_end_mill:2f-{d}");
            let std_row = balls
                .iter()
                .find(|r| r.get("id").and_then(Value::as_str) == Some(std_id.as_str()))
                .unwrap_or_else(|| panic!("missing standard row {std_id}"));
            let sp = &std_row["params"];
            assert_eq!(sp["diameter_mm"].as_i64(), Some(d));
            assert_eq!(sp["reach_mm"].as_i64(), Some(2 * d));
            assert!(
                std_row["material_groups"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .any(|g| g.as_str() == Some("N")),
                "{std_id} must support non-ferrous ISO group N (aluminum)"
            );
        }

        for d in [2_i64, 3, 4, 5, 6, 8, 10, 12] {
            let std_price = balls
                .iter()
                .find(|r| r["id"] == format!("ball_end_mill:2f-{d}"))
                .unwrap()["price_inr"]
                .as_f64()
                .unwrap();
            let mut prev_price = std_price;
            for mult in [4_i64, 6] {
                let id = format!("ball_end_mill:long-neck-{d}-{mult}d");
                let row = balls
                    .iter()
                    .find(|r| r.get("id").and_then(Value::as_str) == Some(id.as_str()))
                    .unwrap_or_else(|| panic!("missing long-neck row {id}"));
                let p = &row["params"];
                assert_eq!(p["diameter_mm"].as_i64(), Some(d));
                assert_eq!(p["flutes"].as_i64(), Some(2));
                assert_eq!(p["reach_mm"].as_i64(), Some(mult * d));
                assert_eq!(p["overall_length_mm"].as_i64(), Some(mult * d + 50));
                assert!(
                    p["neck_diameter_mm"].as_f64().unwrap() < d as f64,
                    "{id} must have a relieved neck smaller than diameter"
                );
                assert!(
                    row["material_groups"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .any(|g| g.as_str() == Some("N")),
                    "{id} must include ISO group N for aluminium mould cavities"
                );
                let price = row["price_inr"].as_f64().unwrap();
                assert!(
                    price > prev_price,
                    "{id} price ({price}) must exceed shorter reach price ({prev_price})"
                );
                prev_price = price;
            }
        }
    }

    #[test]
    fn din338_hss_co_118_twist_drill_catalog_supports_stainless() {
        let rows = data::all_rows().expect("all_rows");
        let row = rows
            .iter()
            .find(|r| r.get("id").and_then(Value::as_str) == Some("twist_drill:din338-hss-co-118-6-3"))
            .expect("missing DIN 338 HSS-Co 118-deg 6.3 mm drill");
        assert_eq!(row["family"].as_str(), Some("twist_drill"));
        assert_eq!(row["params"]["point_angle_deg"].as_i64(), Some(118));
        assert_eq!(row["params"]["diameter_mm"].as_f64(), Some(6.3));
        assert!(
            row["material_groups"]
                .as_array()
                .unwrap()
                .iter()
                .any(|g| g.as_str() == Some("M")),
            "DIN 338 HSS-Co 118-deg drill must support ISO M stainless"
        );
        // Ensure planner emits the lathe-cam assembly row with stainless support.
        let planner_rows = planner::twist_drill_rows(&[]);
        let planned = planner_rows
            .iter()
            .find(|r| {
                r.get("assembly_id").and_then(Value::as_str)
                    == Some("drill_cat_din338_hss-co_118_6p3")
            })
            .expect("missing planned drill_cat_din338_hss-co_118_6p3 row");
        assert_eq!(planned["point_angle_deg"].as_i64(), Some(118));
        assert!(
            planned["materials"]
                .as_array()
                .unwrap()
                .iter()
                .any(|m| m.as_str() == Some("stainless")),
            "planned DIN 338 HSS-Co 118-deg drill must support stainless"
        );
    }

    #[test]
    fn heavy_plate_deep_hole_drills_and_long_neck_end_mills_present() {
        let rows = data::all_rows().expect("all_rows");
        let din1869 = rows
            .iter()
            .find(|r| r.get("id").and_then(Value::as_str) == Some("twist_drill:din1869-s1-hss-co-5-8"))
            .expect("missing DIN 1869 S1 extra-long Ø5.8 mm drill");
        assert_eq!(din1869["params"]["flute_length_mm"].as_i64(), Some(140));
        assert_eq!(din1869["params"]["shank"].as_str(), Some("straight"));

        let ln20 = rows
            .iter()
            .find(|r| r.get("id").and_then(Value::as_str) == Some("end_mill:long-neck-20-8d"))
            .expect("missing long-neck Ø20 8D end mill");
        assert_eq!(ln20["params"]["reach_mm"].as_i64(), Some(160));
        assert!(ln20["params"]["neck_diameter_mm"].as_f64().unwrap() < 19.0);
    }

    #[test]
    fn small_diameter_relieved_long_neck_end_mills_cover_4d_to_10d_monotonically() {
        let rows = data::all_rows().expect("all_rows");
        for d in [3_i64, 4, 5, 6, 8, 10, 12] {
            let mut prev_price = 0.0_f64;
            for mult in [3_i64, 4, 6, 8, 10] {
                let id = format!("end_mill:long-neck-{d}-{mult}d");
                let row = rows
                    .iter()
                    .find(|r| r.get("id").and_then(Value::as_str) == Some(id.as_str()))
                    .unwrap_or_else(|| panic!("missing relieved long-neck row {id}"));
                let p = &row["params"];
                assert_eq!(p["diameter_mm"].as_i64(), Some(d));
                assert_eq!(p["reach_mm"].as_i64(), Some(mult * d));
                assert!(
                    p["neck_diameter_mm"].as_f64().unwrap() < d as f64 - 0.1,
                    "{id} must have a relieved neck strictly narrower than cutting diameter"
                );
                assert_eq!(p["centre_cutting"].as_bool(), Some(true));
                let price = row["price_inr"].as_f64().unwrap();
                assert!(
                    price > prev_price,
                    "{id} price ({price}) must strictly exceed shorter reach price ({prev_price})"
                );
                prev_price = price;
            }
        }
        // Micro diameters D1..D2.5 include 4D intermediate neck length as well (slug replaces '.' with '-').
        for dg in ["1", "1-5", "2", "2-5"] {
            let id = format!("end_mill:long-neck-{dg}-4d");
            assert!(
                rows.iter().any(|r| r.get("id").and_then(Value::as_str) == Some(id.as_str())),
                "missing micro 4D long-neck row {id}"
            );
        }
    }
}
