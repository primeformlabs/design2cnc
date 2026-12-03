//! Simple half-section silhouette SVG and minimal ASCII DXF for lathe profiles.
//! Ported 1:1 from `lathe_cam/drawing.py`.

use sc_py::{py_format, JsonMap, Value};

use crate::models::TurningProfile;

fn fmt(spec: &str, value: f64) -> String {
    py_format(spec, value).unwrap_or_else(|_| format!("{value}"))
}

// py: lathe_cam/drawing.py::profile_to_svg @ d965dd0ce00c
pub fn profile_to_svg(profile: &TurningProfile, width: i64, height: i64) -> String {
    let pad = 40.0_f64;
    let w_f = width as f64;
    let h_f = height as f64;
    let length = profile.overall_length_mm.max(1e-6);
    let max_r = (profile.max_od_mm / 2.0)
        .max(profile.max_id_mm / 2.0)
        .max(1e-6);
    let scale_x = ((w_f - 2.0 * pad) / length).min((h_f - 2.0 * pad) / (2.0 * max_r));
    let scale_y = scale_x;
    let left = (w_f - length * scale_x) / 2.0;

    let tx = |z: f64| left + (z - profile.z_min_mm) * scale_x;
    let ty = |radius: f64| h_f / 2.0 - radius * scale_y;
    let ty_neg = |radius: f64| h_f / 2.0 + radius * scale_y;

    let od = &profile.od_polyline;
    let mut path_parts: Vec<String> = Vec::new();
    if !od.is_empty() {
        path_parts.push(format!(
            "M {} {}",
            fmt(".2f", tx(od[0].z_mm)),
            fmt(".2f", ty(od[0].radius_mm))
        ));
        for point in &od[1..] {
            path_parts.push(format!(
                "L {} {}",
                fmt(".2f", tx(point.z_mm)),
                fmt(".2f", ty(point.radius_mm))
            ));
        }
        for point in od.iter().rev() {
            path_parts.push(format!(
                "L {} {}",
                fmt(".2f", tx(point.z_mm)),
                fmt(".2f", ty_neg(point.radius_mm))
            ));
        }
        path_parts.push("Z".to_string());
    }

    let id_path = if !profile.id_polyline.is_empty() {
        let idp = &profile.id_polyline;
        let mut id_parts = vec![format!(
            "M {} {}",
            fmt(".2f", tx(idp[0].z_mm)),
            fmt(".2f", ty(idp[0].radius_mm))
        )];
        for point in &idp[1..] {
            id_parts.push(format!(
                "L {} {}",
                fmt(".2f", tx(point.z_mm)),
                fmt(".2f", ty(point.radius_mm))
            ));
        }
        for point in idp.iter().rev() {
            id_parts.push(format!(
                "L {} {}",
                fmt(".2f", tx(point.z_mm)),
                fmt(".2f", ty_neg(point.radius_mm))
            ));
        }
        id_parts.push("Z".to_string());
        format!(
            "<path d=\"{}\" fill=\"#f5f5f5\" stroke=\"#666\" stroke-width=\"1\" fill-opacity=\"0.9\"/>",
            id_parts.join(" ")
        )
    } else {
        String::new()
    };

    let id_dim = if profile.has_bore && profile.max_id_mm > 0.0 {
        format!(" \u{00d7} ID {}", fmt(".1f", profile.max_id_mm))
    } else {
        String::new()
    };
    let dims = format!(
        "<text x=\"{}\" y=\"18\" font-size=\"12\" fill=\"#222\">OD {}{} \u{00d7} L {} mm</text>",
        fmt(".0f", pad),
        fmt(".1f", profile.max_od_mm),
        id_dim,
        fmt(".1f", profile.overall_length_mm),
    );
    let axis = format!(
        "<line x1=\"{}\" y1=\"{}\" x2=\"{}\" y2=\"{}\" stroke=\"#999\" stroke-dasharray=\"4 3\"/>",
        fmt(".1f", pad),
        fmt(".1f", h_f / 2.0),
        fmt(".1f", w_f - pad),
        fmt(".1f", h_f / 2.0),
    );
    let body = if !path_parts.is_empty() {
        format!(
            "<path d=\"{}\" fill=\"#dbeafe\" stroke=\"#1d4ed8\" stroke-width=\"1.5\"/>",
            path_parts.join(" ")
        )
    } else {
        String::new()
    };
    let right = left + length * scale_x;
    let top = ty(max_r);
    let bottom = ty_neg(max_r);
    let dimensions = format!(
        "<g stroke=\"#555\" stroke-width=\"0.8\" fill=\"none\"><path d=\"M {} {} v 12 M {} {} v 12 M {} {} H {}\"/><path d=\"M {} {} h 12 M {} {} h 12 M {} {} V {}\"/></g><text x=\"{}\" y=\"{}\" text-anchor=\"middle\" font-size=\"11\" transform=\"rotate(-90 {} {})\">\u{00d8}{} mm</text>",
        fmt(".2f", left),
        fmt(".2f", bottom + 12.0),
        fmt(".2f", right),
        fmt(".2f", bottom + 12.0),
        fmt(".2f", left),
        fmt(".2f", bottom + 18.0),
        fmt(".2f", right),
        fmt(".2f", left - 24.0),
        fmt(".2f", top),
        fmt(".2f", left - 24.0),
        fmt(".2f", bottom),
        fmt(".2f", left - 18.0),
        fmt(".2f", top),
        fmt(".2f", bottom),
        fmt(".2f", left - 23.0),
        fmt(".2f", h_f / 2.0),
        fmt(".2f", left - 23.0),
        fmt(".2f", h_f / 2.0),
        fmt("g", profile.max_od_mm),
    );
    format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{width}\" height=\"{height}\" style=\"max-width:100%;height:auto\" role=\"img\" aria-label=\"Finished turning profile with equal axis scales\" viewBox=\"0 0 {width} {height}\"><rect width=\"100%\" height=\"100%\" fill=\"#fff\"/>{dims}{body}{id_path}{axis}{dimensions}<text x=\"{}\" y=\"{}\" text-anchor=\"middle\" font-size=\"12\">L {} mm</text></svg>",
        fmt(".1f", w_f / 2.0),
        fmt(".1f", bottom + 32.0),
        fmt("g", profile.overall_length_mm),
    )
}

// py: lathe_cam/drawing.py::profile_to_dxf_ascii @ 2d0d5f922361
pub fn profile_to_dxf_ascii(profile: &TurningProfile) -> String {
    let mut entities: Vec<String> = Vec::new();
    let mut add_line = |x1: f64, y1: f64, x2: f64, y2: f64| {
        entities.extend([
            "0".to_string(),
            "LINE".to_string(),
            "8".to_string(),
            "PROFILE".to_string(),
            "10".to_string(),
            fmt(".4f", x1),
            "20".to_string(),
            fmt(".4f", y1),
            "30".to_string(),
            "0.0".to_string(),
            "11".to_string(),
            fmt(".4f", x2),
            "21".to_string(),
            fmt(".4f", y2),
            "31".to_string(),
            "0.0".to_string(),
        ]);
    };

    for pair in profile.od_polyline.windows(2) {
        let (first, second) = (&pair[0], &pair[1]);
        add_line(first.z_mm, first.radius_mm, second.z_mm, second.radius_mm);
        add_line(first.z_mm, -first.radius_mm, second.z_mm, -second.radius_mm);
    }
    for pair in profile.id_polyline.windows(2) {
        let (first, second) = (&pair[0], &pair[1]);
        add_line(first.z_mm, first.radius_mm, second.z_mm, second.radius_mm);
        add_line(first.z_mm, -first.radius_mm, second.z_mm, -second.radius_mm);
    }

    let mut lines: Vec<String> = vec![
        "0", "SECTION", "2", "HEADER", "0", "ENDSEC", "0", "SECTION", "2", "TABLES", "0", "ENDSEC",
        "0", "SECTION", "2", "BLOCKS", "0", "ENDSEC", "0", "SECTION", "2", "ENTITIES",
    ]
    .into_iter()
    .map(ToString::to_string)
    .collect();
    lines.extend(entities);
    lines.extend(
        ["0", "ENDSEC", "0", "EOF"]
            .into_iter()
            .map(ToString::to_string),
    );
    format!("{}\n", lines.join("\n"))
}

// py: lathe_cam/drawing.py::drawing_payload @ 76cc03d81ddf
pub fn drawing_payload(profile: &TurningProfile) -> JsonMap<String, Value> {
    let svg = profile_to_svg(profile, 640, 320);
    let dxf = profile_to_dxf_ascii(profile);
    let mut dims = JsonMap::new();
    dims.insert("max_od_mm".to_string(), Value::from(profile.max_od_mm));
    dims.insert("min_od_mm".to_string(), Value::from(profile.min_od_mm));
    dims.insert(
        "overall_length_mm".to_string(),
        Value::from(profile.overall_length_mm),
    );
    dims.insert("max_id_mm".to_string(), Value::from(profile.max_id_mm));
    dims.insert("has_bore".to_string(), Value::Bool(profile.has_bore));

    let mut out = JsonMap::new();
    out.insert("svg".to_string(), Value::String(svg));
    out.insert("dxf_ascii".to_string(), Value::String(dxf));
    out.insert("dimensions".to_string(), Value::Object(dims));
    out
}
