use d2cnc_milling_cam::milling_catalogue::best_cutter;
use d2cnc_milling_cam::milling_hole_methods::{
    cheaper_hole_method, hole_method, OwnedCutters, Reach, DRILL, INTERPOLATION,
};
use serde_json::json;

#[test]
fn fractional_deep_hole_falls_back_to_stiff_helical_interpolation() {
    let cutters = OwnedCutters::__init__(
        vec![
            json!({
                "id": "em10_owned", "category": "end_mill", "name": "10mm Flat End Mill",
                "diameter_mm": 10.0, "flute_mm": 28.0, "reach_mm": 50.0,
                "neck_diameter_mm": 9.4, "neck_length_mm": 50.0, "shank_diameter_mm": 10.0,
                "flutes": 3, "source": "owned", "owned": true
            }),
            json!({
                "id": "em12_owned", "category": "end_mill", "name": "12mm Flat End Mill",
                "diameter_mm": 12.0, "flute_mm": 32.0, "reach_mm": 55.0,
                "neck_diameter_mm": 11.4, "neck_length_mm": 55.0, "shank_diameter_mm": 12.0,
                "flutes": 3, "source": "owned", "owned": true
            }),
            json!({
                "id": "cat_drill_14_5", "category": "drill_bit", "name": "DIN340 HSS-Co 14.5",
                "diameter_mm": 14.5, "flute_mm": 144.0, "reach_mm": 192.0, "max_depth_mm": 129.5,
                "flutes": 2, "tip_angle_deg": 135.0, "source": "catalogue", "owned": false, "price_inr": 600.0
            }),
            json!({
                "id": "cat_ln_10_8d", "category": "end_mill", "name": "Long-neck end mill D10 reach 8D",
                "diameter_mm": 10.0, "flute_mm": 15.0, "reach_mm": 80.0,
                "neck_diameter_mm": 9.2, "neck_length_mm": 80.0, "shank_diameter_mm": 10.0,
                "flutes": 2, "source": "catalogue", "owned": false, "price_inr": 3400.0
            }),
            json!({
                "id": "cat_ln_10_10d", "category": "end_mill", "name": "Long-neck end mill D10 reach 10D",
                "diameter_mm": 10.0, "flute_mm": 15.0, "reach_mm": 100.0,
                "neck_diameter_mm": 9.2, "neck_length_mm": 100.0, "shank_diameter_mm": 10.0,
                "flutes": 2, "source": "catalogue", "owned": false, "price_inr": 4100.0
            }),
            json!({
                "id": "cat_ln_12_8d", "category": "end_mill", "name": "Long-neck end mill D12 reach 8D",
                "diameter_mm": 12.0, "flute_mm": 18.0, "reach_mm": 96.0,
                "neck_diameter_mm": 11.04, "neck_length_mm": 96.0, "shank_diameter_mm": 12.0,
                "flutes": 2, "source": "catalogue", "owned": false, "price_inr": 4600.0
            }),
        ],
        None,
        None,
    );

    for (dia, depth) in [(14.8, 89.6), (14.3, 87.3), (14.7, 88.0), (14.4, 86.0)] {
        let res = cheaper_hole_method(
            dia,
            Some(depth),
            &cutters,
            Reach::Num(Some(depth)),
            false,
            None,
            false,
            None,
        )
        .expect("cheaper_hole_method");
        assert_eq!(res["method"].as_str(), Some(INTERPOLATION));
        assert_eq!(res["tool"]["id"].as_str(), Some("cat_ln_12_8d"));
    }
}

#[test]
fn stub_first_selection_prevents_long_neck_on_shallow_cuts_and_picks_lowest_ld_on_deep() {
    // 1. Owned drill & end mill stub-first tie-breaking.
    let owned_cutters = OwnedCutters::__init__(
        vec![
            json!({
                "id": "drill_8_long", "category": "drill_bit", "name": "8mm Long Drill",
                "diameter_mm": 8.0, "flute_mm": 100.0, "reach_mm": 120.0, "flutes": 2,
                "tip_angle_deg": 118.0, "source": "owned", "owned": true
            }),
            json!({
                "id": "drill_8_stub", "category": "drill_bit", "name": "8mm Stub Drill",
                "diameter_mm": 8.0, "flute_mm": 35.0, "reach_mm": 45.0, "flutes": 2,
                "tip_angle_deg": 118.0, "source": "owned", "owned": true
            }),
            json!({
                "id": "em_10_long", "category": "end_mill", "name": "10mm Long-Neck",
                "diameter_mm": 10.0, "flute_mm": 15.0, "reach_mm": 60.0,
                "neck_diameter_mm": 9.2, "neck_length_mm": 60.0, "shank_diameter_mm": 10.0,
                "flutes": 3, "source": "owned", "owned": true
            }),
            json!({
                "id": "em_10_std", "category": "end_mill", "name": "10mm Standard",
                "diameter_mm": 10.0, "flute_mm": 25.0, "reach_mm": 30.0,
                "shank_diameter_mm": 10.0, "flutes": 3, "source": "owned", "owned": true
            }),
        ],
        None,
        None,
    );
    let drill_res = hole_method(8.0, Some(20.0), &owned_cutters, Reach::Num(Some(20.0)), false).unwrap();
    assert_eq!(drill_res["method"].as_str(), Some(DRILL));
    assert_eq!(drill_res["tool"]["id"].as_str(), Some("drill_8_stub"));

    let bore_res = hole_method(14.0, Some(18.0), &owned_cutters, Reach::Num(Some(18.0)), true).unwrap();
    assert_eq!(bore_res["method"].as_str(), Some(INTERPOLATION));
    assert_eq!(bore_res["tool"]["id"].as_str(), Some("em_10_std"));

    // 2. Catalogue shallow cut: standard D12 beats cheaper slender D4 6D and D12 6D.
    let shallow_pool = vec![
        json!({
            "id": "cat_ln_4_6d", "category": "end_mill", "diameter_mm": 4.0,
            "flute_mm": 6.0, "reach_mm": 24.0, "neck_diameter_mm": 3.68, "neck_length_mm": 24.0,
            "source": "catalogue", "owned": false, "price_inr": 400.0
        }),
        json!({
            "id": "cat_ln_12_6d", "category": "end_mill", "diameter_mm": 12.0,
            "flute_mm": 18.0, "reach_mm": 72.0, "neck_diameter_mm": 11.04, "neck_length_mm": 72.0,
            "source": "catalogue", "owned": false, "price_inr": 3500.0
        }),
        json!({
            "id": "cat_std_12", "category": "end_mill", "diameter_mm": 12.0,
            "flute_mm": 30.0, "reach_mm": 30.0,
            "source": "catalogue", "owned": false, "price_inr": 1600.0
        }),
    ];
    let shallow_pick = best_cutter(&shallow_pool, None, 15.0, None, true, 1.0, None).unwrap().unwrap();
    assert_eq!(shallow_pick["id"].as_str(), Some("cat_std_12"));

    // 3. Catalogue deep cut: stiffer D12 6D (L/D=6) beats cheaper slender D8 8D (L/D=8).
    let deep_pool = vec![
        json!({
            "id": "cat_ln_8_8d", "category": "end_mill", "diameter_mm": 8.0,
            "flute_mm": 12.0, "reach_mm": 64.0, "neck_diameter_mm": 7.36, "neck_length_mm": 64.0,
            "source": "catalogue", "owned": false, "price_inr": 2400.0
        }),
        json!({
            "id": "cat_ln_12_6d", "category": "end_mill", "diameter_mm": 12.0,
            "flute_mm": 18.0, "reach_mm": 72.0, "neck_diameter_mm": 11.04, "neck_length_mm": 72.0,
            "source": "catalogue", "owned": false, "price_inr": 3800.0
        }),
    ];
    let deep_pick = best_cutter(&deep_pool, None, 60.0, None, true, 1.0, None).unwrap().unwrap();
    assert_eq!(deep_pick["id"].as_str(), Some("cat_ln_12_6d"));
}
