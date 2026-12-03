//! Pure-Rust STEP AP203/AP214/AP242 ASCII header, unit, product, and coordinate parser.
//!
//! Runs with zero native dependencies so non-OCCT builds can still inspect STEP metadata,
//! declared units, leaf product names, and fallback point bounding boxes.

use std::collections::{HashMap, HashSet};

use crate::types::{BoundingBox, StepHeaderMetadata};

pub const INCH_MM: f64 = 25.4;

/// Parse STEP ASCII header, units, product hierarchy, and `CARTESIAN_POINT` bounds.
pub fn parse_step_header(bytes: &[u8]) -> StepHeaderMetadata {
    let text = String::from_utf8_lossy(bytes);
    let mut meta = StepHeaderMetadata {
        unit_scale_to_mm: 1.0,
        ..Default::default()
    };

    // Parse HEADER section entities
    if let Some(header_block) = extract_section(&text, "HEADER;", "ENDSEC;") {
        if let Some(desc) = extract_header_call(&header_block, "FILE_DESCRIPTION") {
            meta.file_description = extract_quoted_strings(&desc);
        }
        if let Some(fname) = extract_header_call(&header_block, "FILE_NAME") {
            meta.file_name = extract_quoted_strings(&fname).into_iter().next();
        }
        if let Some(schema) = extract_header_call(&header_block, "FILE_SCHEMA") {
            meta.schema = extract_quoted_strings(&schema).into_iter().next();
        }
    }

    // Parse DATA section entities
    let data_text = extract_section(&text, "DATA;", "ENDSEC;").unwrap_or(&text);
    let entities = parse_entities(data_text);
    meta.entity_count = entities.len();

    // Units from GLOBAL_UNIT_ASSIGNED_CONTEXT
    let declared = detect_declared_length_unit(&entities);
    meta.unit_scale_to_mm = unit_scale_to_mm(declared.as_deref());
    meta.declared_unit = declared;

    // Product names & assembly parent filtering (matching step_parser.py::detect_parts)
    let (all_products, leaf_parts) = detect_products(&entities);
    meta.product_names = all_products;
    meta.leaf_part_names = leaf_parts;

    // Approximate bounding box from CARTESIAN_POINT entities scaled to mm
    meta.cartesian_point_bbox_mm =
        extract_cartesian_point_bbox(&entities, meta.unit_scale_to_mm);

    meta
}

/// Convert a declared STEP length unit name to its millimetre multiplier.
pub fn unit_scale_to_mm(unit: Option<&str>) -> f64 {
    match unit.map(|s| s.to_ascii_lowercase()).as_deref() {
        Some("mm") | Some("millimetre") | Some("millimeter") => 1.0,
        Some("cm") | Some("centimetre") | Some("centimeter") => 10.0,
        Some("m") | Some("metre") | Some("meter") => 1000.0,
        Some("in") | Some("inch") | Some("inches") => INCH_MM,
        Some("ft") | Some("foot") | Some("feet") => 304.8,
        Some("um") | Some("micrometre") | Some("micrometer") => 0.001,
        _ => 1.0,
    }
}

fn extract_section<'a>(text: &'a str, start_marker: &str, end_marker: &str) -> Option<&'a str> {
    let upper = text.to_ascii_uppercase();
    let start_idx = upper.find(start_marker)?;
    let after_start = start_idx + start_marker.len();
    let end_rel = upper[after_start..].find(end_marker)?;
    Some(&text[after_start..after_start + end_rel])
}

fn extract_header_call(header: &str, keyword: &str) -> Option<String> {
    let upper = header.to_ascii_uppercase();
    let pos = upper.find(keyword)?;
    let tail = &header[pos + keyword.len()..];
    let end = find_statement_end(tail);
    Some(tail[..end].to_string())
}

fn find_statement_end(s: &str) -> usize {
    let mut in_quote = false;
    let bytes = s.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'\'' => {
                if in_quote && i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                    i += 2;
                    continue;
                }
                in_quote = !in_quote;
            }
            b';' if !in_quote => return i,
            _ => {}
        }
        i += 1;
    }
    s.len()
}

fn extract_quoted_strings(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    let chars: Vec<char> = s.chars().collect();
    let mut i = 0;
    while i < chars.len() {
        if chars[i] == '\'' {
            i += 1;
            let mut buf = String::new();
            while i < chars.len() {
                if chars[i] == '\'' {
                    if i + 1 < chars.len() && chars[i + 1] == '\'' {
                        buf.push('\'');
                        i += 2;
                        continue;
                    }
                    i += 1;
                    break;
                }
                buf.push(chars[i]);
                i += 1;
            }
            out.push(buf);
        } else {
            i += 1;
        }
    }
    out
}

/// Map `#id` -> trimmed entity body (without trailing `;`).
fn parse_entities(data: &str) -> Vec<(u64, String)> {
    let mut entities = Vec::new();
    let bytes = data.as_bytes();
    let len = bytes.len();
    let mut i = 0;

    while i < len {
        // Skip whitespace and comments /* ... */
        while i < len {
            if bytes[i].is_ascii_whitespace() {
                i += 1;
            } else if i + 1 < len && bytes[i] == b'/' && bytes[i + 1] == b'*' {
                i += 2;
                while i + 1 < len && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                    i += 1;
                }
                i = (i + 2).min(len);
            } else {
                break;
            }
        }
        if i >= len {
            break;
        }
        if bytes[i] != b'#' {
            i += 1;
            continue;
        }
        i += 1;
        let id_start = i;
        while i < len && bytes[i].is_ascii_digit() {
            i += 1;
        }
        if i == id_start {
            continue;
        }
        let id: u64 = match data[id_start..i].parse() {
            Ok(v) => v,
            Err(_) => continue,
        };
        while i < len && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= len || bytes[i] != b'=' {
            continue;
        }
        i += 1;
        let body_start = i;
        let mut in_quote = false;
        while i < len {
            if bytes[i] == b'\'' {
                if in_quote && i + 1 < len && bytes[i + 1] == b'\'' {
                    i += 2;
                    continue;
                }
                in_quote = !in_quote;
            } else if bytes[i] == b';' && !in_quote {
                break;
            }
            i += 1;
        }
        let body = data[body_start..i].trim().to_string();
        entities.push((id, body));
        if i < len && bytes[i] == b';' {
            i += 1;
        }
    }
    entities
}

fn extract_refs(s: &str) -> Vec<u64> {
    let mut refs = Vec::new();
    let bytes = s.as_bytes();
    let mut i = 0;
    let mut in_quote = false;
    while i < bytes.len() {
        if bytes[i] == b'\'' {
            in_quote = !in_quote;
            i += 1;
            continue;
        }
        if !in_quote && bytes[i] == b'#' {
            i += 1;
            let start = i;
            while i < bytes.len() && bytes[i].is_ascii_digit() {
                i += 1;
            }
            if i > start {
                if let Ok(v) = s[start..i].parse::<u64>() {
                    refs.push(v);
                }
            }
            continue;
        }
        i += 1;
    }
    refs
}

fn length_unit_of(body: &str) -> Option<String> {
    let compact: String = body
        .chars()
        .filter(|c| !c.is_whitespace())
        .map(|c| c.to_ascii_uppercase())
        .collect();
    if !compact.contains("LENGTH_UNIT()") {
        return None;
    }
    if let Some(pos) = compact.find("CONVERSION_BASED_UNIT('") {
        let rest = &compact[pos + "CONVERSION_BASED_UNIT('".len()..];
        if let Some(end) = rest.find('\'') {
            let name = rest[..end].to_ascii_lowercase();
            return Some(if name == "in" || name == "inch" || name == "inches" {
                "inch".to_string()
            } else if name.is_empty() {
                "other".to_string()
            } else {
                name
            });
        }
    }
    if let Some(pos) = compact.find("SI_UNIT(") {
        let rest = &compact[pos + "SI_UNIT(".len()..];
        if let Some(end) = rest.find(')') {
            let args = &rest[..end];
            if args.contains(".METRE.") {
                let prefix_part = args.split(',').next().unwrap_or("").trim_matches('.');
                let unit = match prefix_part {
                    "MILLI" => "mm".to_string(),
                    "CENTI" => "cm".to_string(),
                    "MICRO" => "um".to_string(),
                    "" | "$" => "m".to_string(),
                    other => format!("{}metre", other.to_ascii_lowercase()),
                };
                return Some(unit);
            }
        }
    }
    Some("other".to_string())
}

fn detect_declared_length_unit(entities: &[(u64, String)]) -> Option<String> {
    let by_id: HashMap<u64, &str> = entities.iter().map(|(id, b)| (*id, b.as_str())).collect();
    let mut found = HashSet::new();

    for (_, body) in entities {
        let upper = body.to_ascii_uppercase();
        if let Some(pos) = upper.find("GLOBAL_UNIT_ASSIGNED_CONTEXT") {
            let tail = &body[pos..];
            if let Some(open) = tail.find("((") {
                let after = &tail[open + 2..];
                if let Some(close) = after.find(')') {
                    for r in extract_refs(&after[..close]) {
                        if let Some(target) = by_id.get(&r) {
                            if let Some(unit) = length_unit_of(target) {
                                found.insert(unit);
                            }
                        }
                    }
                }
            } else {
                for r in extract_refs(tail) {
                    if let Some(target) = by_id.get(&r) {
                        if let Some(unit) = length_unit_of(target) {
                            found.insert(unit);
                        }
                    }
                }
            }
        }
    }

    if found.is_empty() {
        // Fallback: scan any standalone LENGTH_UNIT entity
        for (_, body) in entities {
            if let Some(unit) = length_unit_of(body) {
                found.insert(unit);
            }
        }
    }

    match found.len() {
        0 => None,
        1 => found.into_iter().next(),
        _ => Some("mixed".to_string()),
    }
}

fn detect_products(entities: &[(u64, String)]) -> (Vec<String>, Vec<String>) {
    let mut product_order: Vec<(u64, String)> = Vec::new();
    let mut pdf_to_product: HashMap<u64, u64> = HashMap::new();
    let mut pd_to_pdf: HashMap<u64, u64> = HashMap::new();
    let mut parent_pds: HashSet<u64> = HashSet::new();

    for (id, body) in entities {
        let upper = body.to_ascii_uppercase();
        if upper.starts_with("PRODUCT(") || upper.starts_with("PRODUCT (") {
            if let Some(name) = extract_quoted_strings(body).into_iter().next() {
                let trimmed = name.trim().to_string();
                if !trimmed.is_empty() {
                    product_order.push((*id, trimmed));
                }
            }
        } else if upper.starts_with("PRODUCT_DEFINITION_FORMATION") {
            if let Some(prod_ref) = extract_refs(body).into_iter().next() {
                pdf_to_product.insert(*id, prod_ref);
            }
        } else if upper.starts_with("PRODUCT_DEFINITION(") || upper.starts_with("PRODUCT_DEFINITION (")
        {
            if let Some(pdf_ref) = extract_refs(body).into_iter().next() {
                pd_to_pdf.insert(*id, pdf_ref);
            }
        } else if upper.starts_with("NEXT_ASSEMBLY_USAGE_OCCURRENCE") {
            let refs = extract_refs(body);
            if let Some(parent_pd) = refs.first() {
                parent_pds.insert(*parent_pd);
            }
        }
    }

    let mut parent_product_ids = HashSet::new();
    for parent_pd in parent_pds {
        if let Some(pdf_id) = pd_to_pdf.get(&parent_pd) {
            if let Some(prod_id) = pdf_to_product.get(pdf_id) {
                parent_product_ids.insert(*prod_id);
            }
        }
    }

    let all_names: Vec<String> = product_order.iter().map(|(_, n)| n.clone()).collect();
    let mut seen = HashSet::new();
    let mut leaves = Vec::new();
    for (id, name) in &product_order {
        if !parent_product_ids.contains(id) && seen.insert(name.clone()) {
            leaves.push(name.clone());
        }
    }
    if leaves.is_empty() {
        for (_, name) in &product_order {
            if seen.insert(name.clone()) {
                leaves.push(name.clone());
            }
        }
    }

    (all_names, leaves)
}

fn extract_cartesian_point_bbox(entities: &[(u64, String)], scale: f64) -> Option<BoundingBox> {
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    let mut count = 0usize;

    for (_, body) in entities {
        let upper = body.to_ascii_uppercase();
        if !upper.starts_with("CARTESIAN_POINT") {
            continue;
        }
        // Format: CARTESIAN_POINT('name',(x,y,z))
        if let Some(open) = body.rfind('(') {
            if let Some(close_rel) = body[open + 1..].find(')') {
                let coords = &body[open + 1..open + 1 + close_rel];
                let mut parts = coords.split(',');
                let x = parts.next().and_then(|s| s.trim().parse::<f64>().ok());
                let y = parts.next().and_then(|s| s.trim().parse::<f64>().ok());
                let z = parts.next().and_then(|s| s.trim().parse::<f64>().ok());
                if let (Some(x), Some(y), Some(z)) = (x, y, z) {
                    if x.is_finite() && y.is_finite() && z.is_finite() {
                        let p = [x * scale, y * scale, z * scale];
                        for axis in 0..3 {
                            if p[axis] < min[axis] {
                                min[axis] = p[axis];
                            }
                            if p[axis] > max[axis] {
                                max[axis] = p[axis];
                            }
                        }
                        count += 1;
                    }
                }
            }
        }
    }

    if count > 0 {
        Some(BoundingBox { min, max })
    } else {
        None
    }
}
