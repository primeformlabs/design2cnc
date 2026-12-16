use std::f64::consts::PI;

use serde_json::{json, Value};

use d2cnc_milling_math::{
    cutting_data::{
        over_limit_warning, resolve, tightest_tolerance_mm, ResolveOptions,
        ASSUMED_MAX_FEED_MM_MIN,
    },
    end_mill_rule::{fits, pocket_fits, two_sided_depth},
    hole_finishing::{apply_hole_finishing, bind_hole_geometry},
    hole_methods::{
        assumed_holder_diameter, cheaper_hole_method, cutter_record, floor_cone_mm, floor_method,
        hole_method, local_reach_region, milling_hole_seconds, missing_tool_summary, ReachInput,
        DRILL, INTERPOLATION, MISSING,
    },
    roughing::{choose, is_solid_end_mill, kind, power_limit, Cutters},
    tapping::{
        assumed_words, blind_thread_depth, blind_tip_refusal, bsp_thread, imperial_thread,
        made_thread, metric_thread, minor_band, npt_thread, parse_thread_spec, pilot_refusal,
        standard_pilot, tap_cutting, tap_refusal, tap_stroke, tap_values, tapping_seconds,
        thread_size,
    },
    time_formula::{
        formula_program, pocket_row, scallop_step, FormulaFeeds, FormulaInput, FACING_STEP_RATIO,
    },
};

fn approx(a: f64, b: f64, tol: f64) {
    assert!(
        (a - b).abs() <= tol,
        "expected {a} ≈ {b} (diff {}, tol {tol})",
        (a - b).abs()
    );
}

fn std_cutting() -> Value {
    json!({
        "end_mill": {"vc_m_min": 120.0, "feed_per_tooth_ratio": 0.005, "helix_pitch_ratio": 0.1},
        "drill": {"vc_m_min": 30.0, "feed_per_rev_ratio": 0.02}
    })
}

fn std_rates() -> Value {
    json!({"roughing_depth_ratio": 1.0, "roughing_width_ratio": 0.5})
}

fn std_mill() -> Value {
    json!({"maximum_spindle_speed_rpm": 10000.0})
}

fn hss_em10() -> Value {
    json!({
        "category": "end_mill", "diameter_mm": 10.0, "flutes": 4, "flute_mm": 20.0,
        "reach_mm": 30.0, "shank_mm": 10.0, "source": "owned",
        "name": "HSS end mill", "tool_material": "hss", "assembly_id": "A-HSS"
    })
}

fn carbide_em10() -> Value {
    json!({
        "category": "end_mill", "diameter_mm": 10.0, "flutes": 4, "flute_mm": 20.0,
        "reach_mm": 30.0, "shank_mm": 10.0, "source": "owned",
        "name": "Carbide end mill", "tool_material": "carbide", "assembly_id": "A-CARB"
    })
}

// ── 1. Cutting data: RPM, tool speed, chip thinning, power, deflection ───────────────────────────

#[test]
fn hss_vs_carbide_speed_and_rpm_limits() {
    let cutting = std_cutting();
    let mill = std_mill();
    let hss = hss_em10();
    let carbide = carbide_em10();

    let f_hss = resolve(
        Some(&hss),
        Some(&cutting),
        &ResolveOptions {
            machine: Some(&mill),
            ..ResolveOptions::mill()
        },
    )
    .unwrap();
    let f_carb = resolve(
        Some(&carbide),
        Some(&cutting),
        &ResolveOptions {
            machine: Some(&mill),
            ..ResolveOptions::mill()
        },
    )
    .unwrap();
    let expected_hss = 1000.0 * 40.0 / (PI * 10.0) * 0.05 * 4.0;
    approx(f_hss.feed_mm_min, expected_hss, 1e-6);
    approx(f_carb.feed_mm_min, 3.0 * f_hss.feed_mm_min, 1e-6);

    // Machine RPM cap
    let slow_mill = json!({"maximum_spindle_speed_rpm": 2000.0});
    let capped = resolve(
        Some(&carbide),
        Some(&cutting),
        &ResolveOptions {
            machine: Some(&slow_mill),
            ..ResolveOptions::mill()
        },
    )
    .unwrap();
    approx(capped.rpm, 2000.0, 1e-9);
    assert_eq!(capped.limits, vec!["machine_rpm"]);

    // Tool RPM cap
    let mut limited_tool = carbide.clone();
    limited_tool["maximum_spindle_speed_rpm"] = json!(1000.0);
    let tool_capped = resolve(
        Some(&limited_tool),
        Some(&cutting),
        &ResolveOptions {
            machine: Some(&mill),
            ..ResolveOptions::mill()
        },
    )
    .unwrap();
    approx(tool_capped.rpm, 1000.0, 1e-9);
    assert_eq!(tool_capped.limits, vec!["tool_rpm"]);
}

#[test]
fn radial_chip_thinning_and_assumed_max_feed() {
    let cutting = std_cutting();
    let mill = std_mill();
    let carbide = carbide_em10();

    let base = resolve(
        Some(&carbide),
        Some(&cutting),
        &ResolveOptions {
            machine: Some(&mill),
            ..ResolveOptions::mill()
        },
    )
    .unwrap();
    let half = resolve(
        Some(&carbide),
        Some(&cutting),
        &ResolveOptions {
            machine: Some(&mill),
            ae_mm: Some(5.0),
            ..ResolveOptions::mill()
        },
    )
    .unwrap();
    approx(half.feed_mm_min, base.feed_mm_min, 1e-9);

    let narrow = resolve(
        Some(&carbide),
        Some(&cutting),
        &ResolveOptions {
            machine: Some(&mill),
            ae_mm: Some(1.0),
            ..ResolveOptions::mill()
        },
    )
    .unwrap();
    let expected_thin = 1.0 / (2.0 * (0.1_f64 * 0.9_f64).sqrt());
    approx(narrow.thinning, expected_thin, 1e-9);
    approx(narrow.feed_mm_min, base.feed_mm_min * expected_thin, 1e-6);

    // Assumed max feed when machine has no max_cutting_feed_mm_min
    let fast_cut = json!({"end_mill": {"vc_m_min": 900.0, "feed_per_tooth_ratio": 0.02}});
    let fast = resolve(
        Some(&carbide),
        Some(&fast_cut),
        &ResolveOptions {
            machine: Some(&json!({})),
            ae_mm: Some(0.5),
            ..ResolveOptions::mill()
        },
    )
    .unwrap();
    approx(fast.feed_mm_min, ASSUMED_MAX_FEED_MM_MIN, 1e-9);
    assert_eq!(fast.assumed, vec!["max_cutting_feed_mm_min"]);
}

#[test]
fn spindle_power_lowers_feed_then_depth() {
    let cutting = std_cutting();
    let mill = json!({"maximum_spindle_speed_rpm": 10000.0, "spindle_power_kw": 0.5});
    let carbide = carbide_em10();

    let found = resolve(
        Some(&carbide),
        Some(&cutting),
        &ResolveOptions {
            machine: Some(&mill),
            group: Some("CN-ST"),
            ae_mm: Some(5.0),
            ap_mm: Some(10.0),
            ..ResolveOptions::mill()
        },
    )
    .unwrap();
    let (cap, assumed) = power_limit(Some(&mill), Some("CN-ST"));
    assert!(!assumed);
    assert!(found.limits.contains(&"spindle_power".to_string()));
    approx(5.0 * found.ap_mm.unwrap() * found.feed_mm_min, cap.unwrap(), 1e-3);
    assert!(found.ap_mm.unwrap() < 10.0);
}

#[test]
fn cutter_deflection_stickout_monotonicity_and_relaxation() {
    let cutting = std_cutting();
    let rates = std_rates();
    let mill = json!({"maximum_spindle_speed_rpm": 10000.0, "spindle_power_kw": 7.5});
    let six = json!({
        "category": "end_mill", "diameter_mm": 6.0, "flutes": 4, "flute_mm": 18.0,
        "tool_material": "carbide", "source": "owned", "assembly_id": "A-6"
    });
    let pocket = json!({"length": 40.0, "width": 30.0, "depth": 6.0});

    let mut prev = 0.0;
    for stickout in [18.0, 24.0, 40.0, 60.0, 80.0] {
        let mut tool = six.clone();
        tool["stickout_mm"] = json!(stickout);
        let found = resolve(
            Some(&tool),
            Some(&cutting),
            &ResolveOptions {
                machine: Some(&mill),
                group: Some("CN-ST"),
                ae_mm: Some(3.0),
                ap_mm: Some(6.0),
                ..ResolveOptions::mill()
            },
        )
        .unwrap();
        assert!(found.held);
        assert!(found.deflection_mm.unwrap() <= found.deflection_limit_mm.unwrap() + 1e-9);

        let mut feeds = FormulaFeeds::new(Some(&cutting), rates.clone(), Some(&mill), Some("CN-ST"), None);
        let (sec, _, _, reason) = pocket_row(&pocket, &[tool], &mut feeds);
        assert!(reason.is_none());
        assert!(sec >= prev - 1e-9);
        prev = sec;
    }

    // Over-limit relaxation emits deflection_over_limit warning instead of failing
    let long = json!({
        "category": "end_mill", "diameter_mm": 2.0, "flutes": 4, "flute_mm": 6.0,
        "stickout_mm": 60.0, "tool_material": "carbide", "source": "owned", "assembly_id": "A-2-long"
    });
    let tight_rates = json!({"roughing_depth_ratio": 1.0, "roughing_width_ratio": 0.5, "deflection_limit_mm": 0.001});
    let mut feeds = FormulaFeeds::new(Some(&cutting), tight_rates, Some(&mill), Some("CN-ST"), None);
    let (sec, _, tool, reason) = pocket_row(&json!({"length": 6.0, "width": 5.0, "depth": 3.0}), &[long], &mut feeds);
    assert!(reason.is_none());
    assert!(sec > 0.0);
    assert_eq!(tool.unwrap()["assembly_id"], "A-2-long");
    assert_eq!(feeds.warnings.len(), 1);
    assert_eq!(feeds.warnings[0]["code"], "deflection_over_limit");

    // Verify warning formatting directly
    let f = resolve(
        Some(&six),
        Some(&cutting),
        &ResolveOptions {
            machine: Some(&mill),
            group: Some("CN-ST"),
            ae_mm: Some(3.0),
            ap_mm: Some(6.0),
            reach_mm: Some(45.0),
            ..ResolveOptions::mill()
        },
    )
    .unwrap();
    approx(f.stickout_mm.unwrap(), 45.0, 1e-9);
    let warn = over_limit_warning(&f);
    assert_eq!(warn["code"], "deflection_over_limit");
}

#[test]
fn tightest_tolerance_ignores_holes_threads_angles_and_stale() {
    let cfg = json!({
        "feature_tolerances": {
            "q:hole:1:diameter": {"feature_kind": "hole_through", "aspect": "diameter", "spec": {"type": "plus_minus", "upper": 0.01, "lower": 0.0}},
            "stale:q:wall:2": {"feature_kind": "wall", "aspect": "length", "stale": true, "spec": {"type": "plus_minus", "upper": 0.005, "lower": -0.005}},
            "q:wall:3:length": {"feature_kind": "pocket", "aspect": "length", "spec": {"type": "plus_minus", "upper": 0.02, "lower": -0.02}},
            "q:face:4:flatness": {"feature_kind": "planar_face", "aspect": "flatness", "spec": {"type": "geometric", "value": 0.03}}
        }
    });
    approx(tightest_tolerance_mm(Some(&cfg)).unwrap(), 0.03, 1e-9);
}

// ── 2. End mill rule & Roughing selection ───────────────────────────────────────────────────────

#[test]
fn end_mill_rule_and_roughing_selection() {
    let em12 = json!({"category": "end_mill", "diameter_mm": 12.0, "flute_mm": 30.0, "reach_mm": 120.0});
    let idx32 = json!({"category": "indexable_end_mill", "diameter_mm": 32.0, "flute_mm": 15.0, "reach_mm": 100.0});
    let key6 = json!({"category": "end_mill", "diameter_mm": 6.0, "flute_mm": 15.0});

    assert!(!fits(&em12, 102.0, None, None));
    assert!(fits(&em12, 25.0, Some(110.0), None));
    assert!(fits(&idx32, 75.0, None, None));
    assert!(!fits(&idx32, 101.0, None, None));
    assert!(pocket_fits(&em12, Some(15.0), 10.0, None, false, None));
    assert!(!pocket_fits(&em12, Some(14.0), 10.0, None, false, None));
    assert!(pocket_fits(&key6, Some(6.0), 3.5, None, false, None));
    assert!(!pocket_fits(&key6, Some(6.0), 8.0, None, false, None));

    let em20_long = json!({"category": "end_mill", "diameter_mm": 20.0, "flute_mm": 80.0});
    approx(two_sided_depth(102.0, &[em12.clone(), em20_long], Some(32.0), 0.5), 51.5, 1e-9);

    let owned_idx = json!({"category": "end_mill", "name": "Indexable end mill Ø32, APMT1604", "diameter_mm": 32.0});
    assert_eq!(kind(&owned_idx).as_deref(), Some("indexable_end_mill"));
    assert!(!is_solid_end_mill(&owned_idx));
    assert!(is_solid_end_mill(&em12));

    let (cap, assumed) = power_limit(Some(&json!({"spindle_power_kw": 10.0})), Some("CN-SS"));
    approx(cap.unwrap(), 10.0 * 0.8 * 60_000_000.0 / 2300.0, 1e-6);
    assert!(!assumed);
    assert!(power_limit(Some(&json!({})), Some("CN-SS")).1);

    // Cutters class rate & purchase rule
    let owned = json!({"id": "o1", "category": "end_mill", "diameter_mm": 16.0, "flutes": 4, "flute_mm": 30.0, "price_inr": 3000.0, "pack_qty": 1});
    let bought = json!({"id": "b1", "category": "indexable_end_mill", "source": "catalogue", "diameter_mm": 50.0, "flutes": 5, "pockets": 5, "max_depth_mm": 15.0, "price_inr": 1000.0, "pack_qty": 1});
    let ctx_lowest = json!({"purchase_rule": "lowest_price", "rates": {"rate_per_hour": 600.0, "labor_rate_per_hour": 300.0}, "life": {"minutes": {"end_mill:N": 240.0, "milling_insert:N": 30.0}}});
    let ctx_when = json!({"purchase_rule": "when_needed", "rates": {"rate_per_hour": 600.0, "labor_rate_per_hour": 300.0}});
    let picked_low = choose(&[(owned.clone(), 120.0), (bought.clone(), 30.0)], Some(&ctx_lowest), Some("N"), 1).unwrap();
    assert_eq!(picked_low.0["id"], "b1");
    let picked_when = choose(&[(owned.clone(), 120.0), (bought.clone(), 30.0)], Some(&ctx_when), Some("N"), 1).unwrap();
    assert_eq!(picked_when.0["id"], "o1");

    let mut cutters_obj = Cutters::new(Some(&[owned.clone()]), std_cutting(), std_rates(), Some(&std_mill()), Some("CN-ST"));
    let (rate, ap) = cutters_obj.rate(&owned, Some(10.0), false, None);
    assert!(rate.unwrap() > 0.0);
    approx(ap, 10.0, 1e-6);
}

// ── 3. Tapping: Metric, Imperial, NPT, BSP, pilot band, depth rules, cycle seconds ─────────────

#[test]
fn tapping_metric_imperial_npt_bsp_and_cycle_time() {
    assert_eq!(metric_thread("M8", Some(1.25)).unwrap(), (8.0, 1.25));
    assert_eq!(metric_thread("M8 x 1.25", Some(1.25)).unwrap(), (8.0, 1.25));
    assert!(metric_thread("M8 x 1.0", Some(1.25)).is_err());

    // Imperial, NPT, BSP parsing
    let unc = imperial_thread("1/4-20 UNC").unwrap();
    assert_eq!(unc.standard, "imperial");
    approx(unc.major_mm, 6.35, 1e-3);
    approx(unc.pitch_mm, 1.27, 1e-3);
    approx(unc.tap_drill_mm, 5.10, 1e-3);

    let npt = npt_thread("1/4 NPT").unwrap();
    assert_eq!(npt.standard, "npt");
    assert!(npt.tapered);
    approx(npt.tap_drill_mm, 11.10, 1e-3);

    let bsp = bsp_thread("G1/2").unwrap();
    assert_eq!(bsp.standard, "bspp");
    assert!(!bsp.tapered);
    approx(bsp.tap_drill_mm, 19.00, 1e-3);

    let parsed_m = parse_thread_spec("M10", None).unwrap();
    assert_eq!(parsed_m.standard, "metric");
    approx(parsed_m.tap_drill_mm, 8.5, 1e-6);

    // Minor diameter band M8 x 1.25 6H: 6.647 - 6.912 mm
    let (lo, hi) = minor_band(8.0, 1.25, Some("6H"));
    approx(lo, 6.6468, 1e-3);
    approx(hi, 6.9118, 1e-3);
    approx(standard_pilot(8.0, 1.25, None), 6.8, 1e-6);
    approx(standard_pilot(8.0, 1.25, Some("forming")), 7.44, 1e-2);

    // tap_values & pilot_refusal
    let tv = tap_values(Some(&json!({"thread": "M8", "tap_type": "spiral flute"}))).unwrap();
    assert_eq!(tv["tap_type"], "spiral_flute");
    assert_eq!(tv["tap_drill_mm"], 6.8);
    assert!(pilot_refusal(&tv, Some(6.75), None).is_none());
    assert!(pilot_refusal(&tv, Some(6.8), None).is_none());
    assert!(pilot_refusal(&tv, Some(6.0), None).is_some());

    // Blind thread depth & made_thread
    let btd = blind_thread_depth(Some(15.0), Some(1.25), Some(8.0), None).unwrap();
    approx(btd, 15.0 - 2.5 * 1.25 - 1.25, 1e-3);
    let mt = made_thread(&json!({"size": "M8", "hole_depth": 15.0, "depth": 15.0, "through": false}), None);
    assert_eq!(mt["depth_assumed"], true);
    approx(mt["depth"].as_f64().unwrap(), btd, 1e-3);

    // Tap refusal for spiral point on blind hole
    let sp_tap = tap_values(Some(&json!({"thread": "M8", "tap_type": "spiral point"}))).unwrap();
    let ref_msg = tap_refusal(&sp_tap, &mt, Some("P"), true).unwrap();
    assert!(ref_msg.contains("spiral point"));

    // Blind tip refusal when hole is too short for requested depth
    let short_ref = blind_tip_refusal(&json!({"size": "M8", "hole_depth": 10.0, "depth": 9.0, "through": false}), Some(3.125));
    assert!(short_ref.is_some());

    // Open-bore cross-hole (through_wall=true, far_clearance_mm=21.876): spiral-point allowed & no blind refusal
    let open_bore_m4 = json!({
        "size": "M4", "hole_depth": 11.03, "depth": 11.0625,
        "through": false, "through_wall": true, "far_end_open": true, "far_clearance_mm": 21.876
    });
    let sp_m4 = tap_values(Some(&json!({"thread": "M4", "tap_type": "spiral point"}))).unwrap();
    let made_m4 = made_thread(&open_bore_m4, Some(&sp_m4));
    assert!(tap_refusal(&sp_m4, &made_m4, Some("P"), true).is_none());
    assert!(blind_tip_refusal(&made_m4, Some(3.15)).is_none());
    // Tight cavity clearance (only 0.5 mm) refuses excessive tap tip protrusion
    let tight_bore = json!({
        "size": "M4", "hole_depth": 10.0, "depth": 9.0,
        "through": false, "through_wall": true, "far_clearance_mm": 0.5
    });
    assert!(blind_tip_refusal(&tight_bore, Some(3.15)).is_some());

    // Tapping seconds (with and without peck)
    let stroke = tap_stroke(8.0, 12.0, Some(2.0));
    approx(stroke, 4.0 + 12.0 + 2.0, 1e-9);
    let ts_single = tapping_seconds(8.0, 1.25, stroke, 12.0, Some(8000.0), Some(500.0), None);
    assert_eq!(ts_single.rpm, 400); // 500 / 1.25 = 400 < 1000*12/(pi*8) = 477.46
    approx(ts_single.feed_mm_min, 500.0, 1e-9);
    approx(ts_single.seconds, 2.0 * stroke / 500.0 * 60.0, 1e-6);

    let ts_peck = tapping_seconds(8.0, 1.25, stroke, 12.0, Some(8000.0), Some(500.0), Some(4.0));
    assert!(ts_peck.seconds > ts_single.seconds);

    let (tcut, tassumed) = tap_cutting(Some(&json!({})), &["HSS"], Some("CN-ST"));
    approx(tcut["vc_m_min"].as_f64().unwrap(), 10.0, 1e-9);
    assert_eq!(tassumed, vec!["vc_m_min"]);
    assert_eq!(assumed_words(&["hand".to_string()]), vec!["right hand (assumed)"]);
    assert_eq!(thread_size(&json!({"size": "M10"})), (Some(10.0), Some(1.5)));
}

// ── 4. Hole methods, floor flattening, hole seconds, hole finishing ─────────────────────────────

#[test]
fn hole_methods_floor_and_hole_seconds() {
    approx(assumed_holder_diameter(6.0), 19.0, 1e-9);
    approx(assumed_holder_diameter(12.0), 34.0, 1e-9);
    approx(assumed_holder_diameter(25.0), 63.0, 1e-9);

    let rec = cutter_record("d1", "drill_bit", Some("6.8mm jobber"), &json!({"diameter_mm": 6.8, "max_depth_mm": 40.0}), None).unwrap();
    assert_eq!(rec["category"], "drill_bit");
    approx(rec["flute_mm"].as_f64().unwrap(), 40.0, 1e-6);
    assert!(cutter_record("s1", "drill_bit", Some("Spot drill"), &json!({"diameter_mm": 8.0}), None).is_none());

    let em8 = json!({"id": "em8", "category": "end_mill", "diameter_mm": 8.0, "flutes": 4, "flute_mm": 25.0, "reach_mm": 35.0});
    let dr10 = json!({"id": "dr10", "category": "drill_bit", "diameter_mm": 10.0, "flute_mm": 50.0, "reach_mm": 60.0, "tip_angle_deg": 118.0});
    assert!(local_reach_region(&em8, 12.0) > 0.0);

    // Exact drill match wins over circular interpolation
    let m1 = hole_method(10.0, Some(20.0), &[em8.clone(), dr10.clone()], None, &[], &ReachInput::None, false);
    assert_eq!(m1["method"], DRILL);
    assert_eq!(m1["tool"]["id"], "dr10");

    // No drill of 12mm -> circular interpolation with 8mm end mill (8 <= 12 * 0.8)
    let m2 = hole_method(12.0, Some(20.0), &[em8.clone(), dr10.clone()], None, &[], &ReachInput::None, false);
    assert_eq!(m2["method"], INTERPOLATION);
    assert_eq!(m2["tool"]["id"], "em8");

    // Missing tool when hole is too deep
    let m3 = hole_method(10.0, Some(80.0), &[em8.clone(), dr10.clone()], None, &[], &ReachInput::None, false);
    assert_eq!(m3["method"], MISSING);
    assert_eq!(m3["reach"], "short");
    let summary = missing_tool_summary(&[json!({"hole_id": "H1", "method": MISSING, "needed_tool": m3["needed_tool"], "reason": m3["reason"]})]);
    assert_eq!(summary.len(), 1);
    assert_eq!(summary[0]["hole_ids"], json!(["H1"]));

    // Floor cone and floor method
    let cone = floor_cone_mm(10.0, Some(&dr10));
    approx(cone, 5.0 / (59.0_f64).to_radians().tan(), 1e-6);
    let fm = floor_method(10.0, Some(20.0), Some(&dr10), &[em8.clone()], None, &[], &ReachInput::None).unwrap();
    assert_eq!(fm["method"], INTERPOLATION);
    assert!(fm["floor_mm"].as_f64().unwrap() > cone);

    // Cheaper hole method picks drill or circular with cost breakdown
    let ctx = json!({
        "purchase_rule": "lowest_price",
        "materials": [{"engine_material_key": "steel_ms", "family": "steel"}],
        "rates": {"rate_per_hour": 600.0, "labor_rate_per_hour": 300.0, "cutting_data": {"groups": {"CN-ST": std_cutting()}}},
        "life": {"minutes": {"twist_drill:P": 60.0, "end_mill:P": 60.0}},
        "machine": std_mill(),
    });
    let cheaper = cheaper_hole_method(
        10.0,
        Some(20.0),
        &[em8.clone(), dr10.clone()],
        Some(&ctx),
        &[],
        &ReachInput::None,
        false,
        None,
        true,
        Some("steel_ms"),
    );
    assert!(cheaper.get("costs").is_some());

    // Hole seconds: drill with pecks, circular interpolation, countersink
    let hs_drill = milling_hole_seconds(
        &json!({"method": "drill", "diameter": 5.0, "depth": 20.0, "tool": {"diameter_mm": 5.0, "tool_material": "hss"}}),
        Some(&std_cutting()),
        &json!({"hole_position_seconds": 3.0, "peck_retract_seconds": 1.0}),
        Some(&std_mill()),
        Some("CN-ST"),
    );
    assert_eq!(hs_drill["pecks"], 4);
    assert!(hs_drill["seconds"].as_f64().unwrap() > hs_drill["cutting_seconds"].as_f64().unwrap() + 6.0);

    let hs_circ = milling_hole_seconds(
        &json!({"method": "circular_interpolation", "diameter": 20.0, "depth": 10.0, "through": true, "tool": em8}),
        Some(&std_cutting()),
        &json!({"hole_position_seconds": 2.0}),
        Some(&std_mill()),
        Some("CN-ST"),
    );
    assert!(hs_circ["passes"].as_i64().unwrap() >= 1);
    assert!(hs_circ["turns"].as_i64().unwrap() >= 2);

    // Oversized end mill (mill >= diameter) must return distinct refusal reason (d2o#2326).
    let hs_oversized = milling_hole_seconds(
        &json!({"method": "circular_interpolation", "diameter": 5.808, "depth": 9.5, "through": false, "tool": {"diameter_mm": 6.0, "flutes": 4, "tool_material": "carbide"}}),
        Some(&std_cutting()),
        &json!({}),
        Some(&std_mill()),
        Some("CN-ST"),
    );
    assert!(hs_oversized["seconds"].is_null());
    assert_eq!(
        hs_oversized["reason"],
        json!("The end mill diameter is not smaller than the hole diameter.")
    );

    let hs_cs = milling_hole_seconds(
        &json!({"method": "countersink", "diameter": 16.0, "depth": 3.0, "hole_diameter": 10.0, "tool": {"diameter_mm": 20.0, "flutes": 3, "tip_angle_deg": 90.0}}),
        Some(&std_cutting()),
        &json!({}),
        Some(&std_mill()),
        Some("CN-ST"),
    );
    assert!(hs_cs["seconds"].as_f64().unwrap() > 0.0);
}

#[test]
fn hole_finishing_binding_and_replacement() {
    let feature = json!({
        "id": "hole:1",
        "kind": "hole_through",
        "nominal": {"diameter_mm": 10.0},
        "signature": {"centroid": [10.0, 20.0, 0.0], "axis_direction": [0.0, 0.0, 1.0]}
    });
    let holes = vec![json!({
        "id": "hole:1",
        "diameter": 10.0,
        "through": true,
        "center": {"x": 10.0, "y": 20.0, "z": 0.0},
        "axis": {"x": 0.0, "y": 0.0, "z": 1.0}
    })];
    let dims = json!({"x_center": 0.0, "y_center": 0.0, "z_center": 0.0});
    let (params, hk) = bind_hole_geometry(&feature, &holes, &dims).unwrap();
    assert_eq!(hk, "hole:1");
    approx(params["cx"].as_f64().unwrap(), 10.0, 1e-9);
    approx(params["cy"].as_f64().unwrap(), 20.0, 1e-9);

    let ops = vec![json!({
        "id": "op_drill",
        "operation_type": "drill",
        "label": "Drill 1 hole",
        "description": "Drill",
        "params": {"holes": [{"id": "hole:1", "diameter": 10.0}]},
        "feature_ids": ["hole:1"]
    })];
    let active = vec![json!({
        "question_id": "q:hole:1:diameter",
        "entry": {
            "feature_id": "hole:1",
            "aspect": "diameter",
            "signature_key": "sig1",
            "spec": {"type": "fit", "fit": "H7"},
            "capability": {"method": "ream", "process": "cnc_milling", "status": "supported"}
        },
        "feature": feature,
        "expected_signature_key": "sig1",
        "after_coating": false
    })];
    let updated = apply_hole_finishing(&ops, &holes, &dims, &active);
    // Original drill op had only hole:1 so it is removed and replaced by ream_hole
    assert_eq!(updated.len(), 1);
    assert_eq!(updated[0]["operation_type"], "ream_hole");
    assert_eq!(updated[0]["status"], "ready");
}

// ── 5. Full formula_program timing & program_evidence parity ────────────────────────────────────

#[test]
fn formula_program_facing_level_rough_keyway_and_payback() {
    let mill16 = json!({"id": "em16", "assembly_id": "ASM-EM16", "category": "end_mill", "diameter_mm": 16.0, "flutes": 4, "flute_mm": 30.0, "price_inr": 3000.0, "pack_qty": 1});
    let small6 = json!({"id": "em6", "assembly_id": "ASM-EM6", "category": "end_mill", "diameter_mm": 6.0, "flutes": 3, "flute_mm": 15.0});
    let cutting = json!({"end_mill": {"vc_m_min": 120.0, "feed_per_tooth_ratio": 0.005}, "drill": {"vc_m_min": 25.0, "feed_per_rev_ratio": 0.015}});
    let rates = json!({"roughing_width_ratio": 0.5, "roughing_depth_ratio": 1.0, "hole_position_seconds": 3.0, "finishing_multiplier": 1.0});
    let machine = json!({"code": "VM", "values": {"rapid_rate_mm_min": 24000.0, "tool_change_seconds": 4.0, "maximum_spindle_speed_rpm": 8000.0}});

    // 1. Facing test (matches test_milling_time_pricing.py)
    let plan = json!({
        "operations": [{"id": "f", "operation_type": "face_mill", "label": "face_mill", "status": "ready", "params": {"depth": 2.0, "face_selector": ">Z"}}],
        "stock": {"length": 100.0, "width": 80.0, "height": 10.0},
        "coverage": {}
    });
    let res = formula_program(&FormulaInput {
        plan: &plan,
        part: &json!({}),
        cutters: Some(&[mill16.clone()]),
        context: None,
        cutting: Some(&cutting),
        rates: &rates,
        machine: Some(&machine),
        removal_mm3: Some(0.0),
        face_rows: None,
        group: None,
        iso: None,
        quantity: 1,
        tolerance_mm: None,
        level_walls: None,
    });
    let feed16 = 0.005 * 16.0 * 4.0 * (1000.0 * 120.0 / (PI * 16.0));
    let expected_path = 100.0 * 80.0 / (FACING_STEP_RATIO * 16.0) + 16.0;
    assert_eq!(res["status"], "complete");
    approx(res["cutting_seconds"].as_f64().unwrap(), expected_path / feed16 * 60.0, 1e-3);
    approx(res["rapid_seconds"].as_f64().unwrap(), 2.0 * (50.0 + 10.0) / 24000.0 * 60.0, 1e-3);
    assert_eq!(res["tools"][0]["assembly_id"], "ASM-EM16");

    // 2. Closed slot level roughing + tool change count
    let part_walls = json!({
        "faces": [
            {"id": "W1", "type": "plane", "axis": "x", "coordinate": -4.0, "outward_side": "+X"},
            {"id": "W2", "type": "plane", "axis": "x", "coordinate": 4.0, "outward_side": "-X"}
        ]
    });
    let plan_slot = json!({
        "operations": [
            {"id": "f", "operation_type": "face_mill", "label": "face", "status": "ready", "params": {"depth": 1.0, "face_selector": ">Z"}},
            {"id": "l", "operation_type": "level_rough", "label": "level", "status": "ready", "params": {"depth": 5.0, "face_selector": ">Z", "levels": [{"corners": [[-4.0, -40.0], [4.0, 40.0]], "depth": 5.0}]}}
        ],
        "stock": {"length": 100.0, "width": 80.0, "height": 10.0},
        "coverage": {}
    });
    let res_slot = formula_program(&FormulaInput {
        plan: &plan_slot,
        part: &part_walls,
        cutters: Some(&[mill16.clone(), small6.clone()]),
        context: None,
        cutting: Some(&cutting),
        rates: &rates,
        machine: Some(&machine),
        removal_mm3: Some(100.0 * 80.0 * 1.0 + 8.0 * 80.0 * 5.0),
        face_rows: None,
        group: None,
        iso: None,
        quantity: 1,
        tolerance_mm: None,
        level_walls: None,
    });
    let feed6 = 0.005 * 6.0 * 3.0 * (1000.0 * 120.0 / (PI * 6.0));
    let rough_op = res_slot["operations"].as_array().unwrap().iter().find(|o| o["id"] == "l").unwrap();
    approx(rough_op["volume_mm3"].as_f64().unwrap(), 8.0 * 80.0 * 5.0, 1e-3);
    approx(rough_op["cutting_seconds"].as_f64().unwrap(), 8.0 * 80.0 * 5.0 / (3.0 * 5.0 * feed6) * 60.0, 1e-3);
    assert_eq!(res_slot["tool_changes"], 1);
    approx(res_slot["tool_change_seconds"].as_f64().unwrap(), 4.0, 1e-6);

    // 3. Payback vs lowest_price vs when_needed for facing shoulder mill
    let shoulder = json!({
        "id": "sm50", "assembly_id": "CAT-SM50", "category": "indexable_end_mill", "source": "catalogue",
        "diameter_mm": 50.0, "flutes": 5, "pockets": 5, "max_depth_mm": 15.0, "flute_mm": 15.0, "reach_mm": 100.0,
        "price_inr": 1000.0, "pack_qty": 1, "insert_seat": "AP16",
        "purchase_tools": [{"catalogue_id": "sm50", "price_inr": 1000.0, "pack_qty": 1, "quantity": 1}],
        "inserts": {"N": {"catalogue_id": "ap16", "price_inr": 1000.0, "pack_qty": 10, "cutting_edges": 2,
                          "purchase": {"catalogue_id": "ap16", "price_inr": 1000.0, "pack_qty": 10, "quantity": 1}}}
    });
    let big_plan = json!({
        "operations": [{"id": "f", "operation_type": "face_mill", "label": "face", "status": "ready", "params": {"depth": 2.0, "face_selector": ">Z"}}],
        "stock": {"length": 600.0, "width": 400.0, "height": 50.0},
        "coverage": {}
    });
    let run_rule = |rule: &str, qty: i64| {
        let ctx = json!({
            "purchase_rule": rule,
            "rates": {"rate_per_hour": 600.0, "labor_rate_per_hour": 300.0},
            "life": {"minutes": {"end_mill:N": 240.0, "milling_insert:N": 30.0}}
        });
        formula_program(&FormulaInput {
            plan: &big_plan,
            part: &json!({}),
            cutters: Some(&[mill16.clone(), shoulder.clone()]),
            context: Some(&ctx),
            cutting: Some(&cutting),
            rates: &rates,
            machine: Some(&machine),
            removal_mm3: Some(0.0),
            face_rows: None,
            group: Some("CN-AL"),
            iso: Some("N"),
            quantity: qty,
            tolerance_mm: None,
            level_walls: None,
        })
    };
    let r_when = run_rule("when_needed", 1);
    let r_low = run_rule("lowest_price", 1);
    let r_pay1 = run_rule("payback", 1);
    let r_pay200 = run_rule("payback", 200);
    assert_eq!(r_when["tools"][0]["assembly_id"], "ASM-EM16");
    assert_eq!(r_low["tools"][0]["assembly_id"], "CAT-SM50");
    assert!(r_low["cutting_seconds"].as_f64().unwrap() < r_when["cutting_seconds"].as_f64().unwrap() / 2.0);
    assert_eq!(r_pay1["tools"][0]["assembly_id"], "ASM-EM16");
    assert_eq!(r_pay200["tools"][0]["assembly_id"], "CAT-SM50");

    // 4. Edge break & 3D surface finish scallop step
    approx(scallop_step(5.0, 0.0125), 2.0 * (0.0125_f64 * (10.0 - 0.0125)).sqrt(), 1e-9);
    let ball = json!({"id": "b10", "assembly_id": "ASM-B10", "category": "ball_end_mill", "diameter_mm": 10.0, "flutes": 2});
    let ch = json!({"id": "c10", "assembly_id": "ASM-C10", "category": "chamfer_mill", "diameter_mm": 10.0, "flutes": 2});
    let plan_3d = json!({
        "operations": [
            {"id": "eb", "operation_type": "edge_break", "label": "edge", "status": "ready", "params": {"tool": ch, "length_mm": 200.0, "passes": 2}},
            {"id": "sf", "operation_type": "surface_finish", "label": "3d", "status": "ready", "params": {"tool": ball, "area_mm2": 500.0}}
        ],
        "stock": {"length": 100.0, "width": 80.0, "height": 10.0},
        "coverage": {}
    });
    let res_3d = formula_program(&FormulaInput {
        plan: &plan_3d,
        part: &json!({}),
        cutters: Some(&[mill16]),
        context: None,
        cutting: Some(&cutting),
        rates: &rates,
        machine: Some(&machine),
        removal_mm3: Some(0.0),
        face_rows: None,
        group: None,
        iso: None,
        quantity: 1,
        tolerance_mm: None,
        level_walls: None,
    });
    assert_eq!(res_3d["status"], "complete");
    assert!(res_3d["assumed"].as_array().unwrap().contains(&json!("surface_scallop_mm")));
}

#[test]
fn formula_program_all_operation_types_and_finishing_pass() {
    let mill16 = json!({"id": "em16", "assembly_id": "ASM-EM16", "category": "end_mill", "diameter_mm": 16.0, "flutes": 4, "flute_mm": 60.0, "reach_mm": 70.0});
    let small6 = json!({"id": "em6", "assembly_id": "ASM-EM6", "category": "end_mill", "diameter_mm": 6.0, "flutes": 3, "flute_mm": 20.0, "reach_mm": 30.0});
    let dr8 = json!({"id": "dr8", "assembly_id": "ASM-DR8", "category": "drill_bit", "diameter_mm": 8.0, "flute_mm": 40.0, "reach_mm": 50.0});
    let ch12 = json!({"id": "ch12", "assembly_id": "ASM-CH12", "category": "chamfer_mill", "diameter_mm": 12.0, "flutes": 3, "tip_angle_deg": 90.0, "tip_diameter_mm": 1.0});
    let cutting = json!({"end_mill": {"vc_m_min": 120.0, "feed_per_tooth_ratio": 0.005, "helix_pitch_ratio": 0.1}, "drill": {"vc_m_min": 25.0, "feed_per_rev_ratio": 0.015}});
    let rates = json!({"roughing_width_ratio": 0.5, "roughing_depth_ratio": 1.0, "hole_position_seconds": 2.0, "finishing_multiplier": 1.0});
    let machine = json!({"code": "VM", "values": {"rapid_rate_mm_min": 24000.0, "tool_change_seconds": 4.0, "maximum_spindle_speed_rpm": 8000.0}});

    // Two-sided profile vs full profile
    let points = json!([[-50.0, -40.0], [50.0, -40.0], [50.0, 40.0], [-50.0, 40.0]]);
    let stock50 = json!({"length": 110.0, "width": 90.0, "height": 50.0});
    let res_half = formula_program(&FormulaInput {
        plan: &json!({"operations": [{"id": "p", "operation_type": "finish_envelope", "label": "env", "status": "ready", "params": {"face_selector": ">Z", "two_sided": true, "depth": 26.0, "profile": {"points": points}}}], "stock": stock50, "coverage": {}}),
        part: &json!({}),
        cutters: Some(&[mill16.clone()]),
        context: None,
        cutting: Some(&cutting),
        rates: &rates,
        machine: Some(&machine),
        removal_mm3: Some(0.0),
        face_rows: None,
        group: None,
        iso: None,
        quantity: 1,
        tolerance_mm: None,
        level_walls: None,
    });
    let res_full = formula_program(&FormulaInput {
        plan: &json!({"operations": [{"id": "q", "operation_type": "finish_envelope", "label": "env", "status": "ready", "params": {"face_selector": ">Z", "profile": {"points": points}}}], "stock": stock50, "coverage": {}}),
        part: &json!({}),
        cutters: Some(&[mill16.clone()]),
        context: None,
        cutting: Some(&cutting),
        rates: &rates,
        machine: Some(&machine),
        removal_mm3: Some(0.0),
        face_rows: None,
        group: None,
        iso: None,
        quantity: 1,
        tolerance_mm: None,
        level_walls: None,
    });
    approx(res_half["cutting_seconds"].as_f64().unwrap(), res_full["cutting_seconds"].as_f64().unwrap() / 2.0, 1e-2);

    // Mixed operations: keyway pocket, rest pocket, level pockets, drill, groove, countersink, turned_profile, axial_cone, threading, inside face finish
    let part = json!({
        "bounding_box": {"x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": 0.0, "z_max": 20.0},
        "faces": [
            {"id": "F_TOP", "type": "plane", "axis": "z", "coordinate": 20.0, "area": 8000.0},
            {"id": "F_IN", "type": "plane", "axis": "z", "coordinate": 10.0, "area": 1200.0}
        ]
    });
    let face_rows = vec![
        json!({"id": "F_TOP", "by": "milling", "status": "made"}),
        json!({"id": "F_IN", "by": "milling", "status": "made"}),
    ];
    let mixed_plan = json!({
        "stock": {"length": 100.0, "width": 80.0, "height": 20.0},
        "coverage": {},
        "operations": [
            {"id": "pk", "operation_type": "profile_pocket_exact", "label": "keyway", "status": "ready", "params": {"face_selector": ">Z", "length": 6.0, "width": 28.0, "depth": 3.5}},
            {"id": "pr", "operation_type": "profile_pocket_exact", "label": "rest", "status": "ready", "params": {"face_selector": ">Z", "length": 30.0, "width": 20.0, "depth": 5.0, "rest_from_diameter": 16.0, "max_tool_diameter": 6.0}},
            {"id": "pl", "operation_type": "profile_pocket", "label": "3d rough", "status": "ready", "params": {"face_selector": ">Z", "pockets": [{"length": 20.0, "width": 20.0, "depth": 4.0, "band_mm": 2.0}, {"length": 16.0, "width": 16.0, "depth": 6.0, "band_mm": 2.0}]}},
            {"id": "dr", "operation_type": "drill", "label": "drill", "status": "ready", "params": {"face_selector": ">Z", "holes": [{"id": "H1", "diameter": 8.0, "depth": 15.0, "method": "drill", "tool": dr8}]}},
            {"id": "gr", "operation_type": "semi_cylindrical_groove", "label": "groove", "status": "ready", "params": {"face_selector": ">Z", "diameter": 12.0, "depth": 10.0, "angular_span_deg": 180.0, "method": "circular_interpolation", "tool": small6}},
            {"id": "cs", "operation_type": "countersink", "label": "csink", "status": "ready", "params": {"face_selector": ">Z", "tool": ch12, "countersinks": [{"countersink_diameter": 10.0, "diameter": 8.0, "countersink_angle": 90.0}, {"countersink_diameter": 4.0, "diameter": 0.0, "countersink_angle": 90.0, "spot": true}]}},
            {"id": "tp", "operation_type": "turned_profile", "label": "flat", "status": "ready", "params": {"face_selector": ">X", "volume_mm3": 5000.0, "outline_mm": 80.0, "depth": 10.0, "length": 20.0}},
            {"id": "ac", "operation_type": "axial_cone", "label": "cone", "status": "ready", "params": {"face_selector": ">Z", "tool": small6, "volume_mm3": 2000.0, "outline_mm": 40.0, "length": 5.0}},
            {"id": "th", "operation_type": "threading", "label": "tap", "status": "ready", "params": {"face_selector": ">Z", "threads": []}}
        ]
    });
    let res = formula_program(&FormulaInput {
        plan: &mixed_plan,
        part: &part,
        cutters: Some(&[mill16, small6]),
        context: None,
        cutting: Some(&cutting),
        rates: &rates,
        machine: Some(&machine),
        removal_mm3: Some(50000.0),
        face_rows: Some(&face_rows),
        group: Some("CN-ST"),
        iso: Some("P"),
        quantity: 1,
        tolerance_mm: Some(0.05),
        level_walls: None,
    });
    assert_eq!(res["status"], "complete");
    let ops = res["operations"].as_array().unwrap();
    // 9 operations + 1 finish_faces row
    assert_eq!(ops.len(), 10);
    assert_eq!(ops.last().unwrap()["id"], "finish_faces");
    assert!(res["total_seconds"].as_f64().unwrap() > res["cutting_seconds"].as_f64().unwrap());
    // Threading row has 0 rapid_seconds
    let th_op = ops.iter().find(|o| o["id"] == "th").unwrap();
    approx(th_op["rapid_seconds"].as_f64().unwrap(), 0.0, 1e-9);
}

#[test]
fn tap_cutter_selection_and_reduced_shank_depth() {
    use d2cnc_milling_math::tapping::tap_cutter;
    // DIN 376 reduced-shank tap reaches overall_length - holder_grip_mm
    let red = tap_values(Some(&json!({"thread": "M8", "tap_type": "spiral_flute", "overall_length_mm": 90.0, "shank_diameter_mm": 6.0}))).unwrap();
    approx(red["depth_mm"].as_f64().unwrap(), 65.0, 1e-6);
    assert!(red["assumed"].as_array().unwrap().contains(&json!("holder_grip_mm")));

    let sp = json!({"id": "t_sp", "category": "tap", "source": "owned", "diameter_mm": 8.0, "pitch_mm": 1.25, "tap_type": "spiral_point", "hand": "right", "lead_length_mm": 5.625, "flute_mm": 24.0, "reach_mm": 30.0, "tolerance": "6H"});
    let sf = json!({"id": "t_sf", "category": "tap", "source": "owned", "diameter_mm": 8.0, "pitch_mm": 1.25, "tap_type": "spiral_flute", "hand": "right", "lead_length_mm": 3.125, "flute_mm": 24.0, "reach_mm": 30.0, "tolerance": "6H"});

    // Through hole picks spiral_point over spiral_flute
    let (chosen_thru, err_thru) = tap_cutter(
        &[json!({"size": "M8", "thread_pitch": 1.25, "through": true, "hole_depth": 12.0, "depth": 12.0, "drill_mm": 6.8})],
        &[sf.clone(), sp.clone()],
        None,
        None,
    );
    assert!(err_thru.is_none());
    assert_eq!(chosen_thru.unwrap()["id"], "t_sp");

    // Blind hole picks spiral_flute and rejects spiral_point
    let (chosen_blind, err_blind) = tap_cutter(
        &[json!({"size": "M8", "thread_pitch": 1.25, "through": false, "hole_depth": 16.0, "depth": 10.0, "drill_mm": 6.8})],
        &[sp.clone(), sf.clone()],
        None,
        None,
    );
    assert!(err_blind.is_none());
    assert_eq!(chosen_blind.unwrap()["id"], "t_sf");
}

#[test]
fn hole_method_per_cutter_reach_and_holes_time_with_floor() {
    use d2cnc_milling_math::hole_methods::milling_holes_time;
    let dr8_short = json!({"id": "d1", "assembly_id": "A1", "category": "drill_bit", "diameter_mm": 8.0, "flute_mm": 20.0, "reach_mm": 25.0});
    let dr8_long = json!({"id": "d2", "assembly_id": "A2", "category": "drill_bit", "diameter_mm": 8.0, "flute_mm": 20.0, "reach_mm": 45.0});
    let reach = ReachInput::PerCutter {
        by_cutter_key: vec![
            ("d1".to_string(), "A1".to_string(), Some(35.0)),
            ("d2".to_string(), "A2".to_string(), Some(35.0)),
        ],
        drill_probe: Some(35.0),
    };
    let chosen = hole_method(8.0, Some(15.0), &[dr8_short, dr8_long], None, &[], &reach, false);
    assert_eq!(chosen["method"], DRILL);
    assert_eq!(chosen["tool"]["id"], "d2");
    approx(chosen["cut"]["reach_mm"].as_f64().unwrap(), 35.0, 1e-6);

    let rates = json!({"cutting_data": {"groups": {"CN-ST": std_cutting()}}, "hole_position_seconds": 2.0});
    let holes = vec![json!({
        "id": "H1", "diameter": 10.0, "depth": 20.0, "method": "drill",
        "tool": {"id": "d10", "category": "drill_bit", "diameter_mm": 10.0},
        "floor_tool": {"id": "e6", "category": "end_mill", "diameter_mm": 6.0, "flutes": 4},
        "floor_mm": 3.2
    })];
    let ht = milling_holes_time(&holes, &rates, Some("CN-ST"), Some(&std_mill())).unwrap();
    assert_eq!(ht["timed"].as_array().unwrap().len(), 1);
    assert!(ht["timed"][0]["floor_seconds"].as_f64().unwrap() > 0.0);
}

#[test]
fn milling_roughing_rate_keeps_first_maximum_on_equal_diameter() {
    let first_10 = json!({"id": "em10_first", "category": "end_mill", "diameter_mm": 10.0, "flutes": 2, "flute_mm": 25.0});
    let second_10 = json!({"id": "em10_second", "category": "end_mill", "diameter_mm": 10.0, "flutes": 4, "flute_mm": 25.0});
    let res = d2cnc_milling_math::roughing::milling_roughing_rate(
        Some(&[first_10, second_10]),
        Some(&std_cutting()),
        &json!({}),
        Some(&std_mill()),
        Some("CN-ST"),
    )
    .expect("roughing rate");
    assert_eq!(res["tool_id"], "em10_first");
    assert_eq!(res["flutes"], 2);
}
