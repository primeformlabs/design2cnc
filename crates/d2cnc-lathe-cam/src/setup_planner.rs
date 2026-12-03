//! Bounded declared axial setup search; stock stays in the original part frame.
//! Ported 1:1 from `lathe_cam/setup_planner.py`.

use sc_py::{JsonMap, Value};
use serde::{Deserialize, Serialize};

use crate::cam_contracts::{SetupRef, StockRef};
use crate::cam_resources::{finite, identity, FrameContract};
use crate::frame_contracts::rigid_matrix_valid;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SetupCandidate {
    pub setup: SetupRef,
    pub frame: FrameContract,
    pub approach_sign: i64,
    pub accessible_z: (f64, f64),
    pub grip_z: (f64, f64),
    pub minimum_grip_mm: f64,
    pub fixture_ref: String,
    pub retention_basis: String,
}

#[derive(Debug, Clone)]
pub struct SetupDeclaration {
    pub setup_id: Option<String>,
    pub frame: FrameContract,
    pub approach_sign: Option<i64>,
    pub accessible_z: Vec<Value>,
    pub grip_z: Vec<Value>,
    pub minimum_grip_mm: Option<Value>,
    pub fixture_ref: Option<String>,
    pub retention_basis: Option<String>,
    pub raw_fields: JsonMap<String, Value>,
}

#[derive(Debug, Clone)]
pub struct EnumeratedSetups {
    pub candidates: Vec<SetupCandidate>,
    pub issues: Vec<JsonMap<String, Value>>,
}

// py: lathe_cam/setup_planner.py::enumerate_axial_setups @ 24898b904efb
pub fn enumerate_axial_setups(declarations: &[SetupDeclaration]) -> EnumeratedSetups {
    let mut candidates: Vec<SetupCandidate> = Vec::new();
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    for row in declarations {
        let frame = &row.frame;
        let mut bounds: Vec<&Value> = Vec::new();
        bounds.extend(row.accessible_z.iter());
        bounds.extend(row.grip_z.iter());
        let bounds_valid = bounds.len() == 4
            && bounds.iter().all(|x| finite(x))
            && bounds[0].as_f64().unwrap() < bounds[1].as_f64().unwrap()
            && bounds[2].as_f64().unwrap() < bounds[3].as_f64().unwrap();
        let min_grip_valid = row
            .minimum_grip_mm
            .as_ref()
            .filter(|v| finite(v))
            .and_then(Value::as_f64)
            .is_some_and(|g| g > 0.0);
        let approach_ok = matches!(row.approach_sign, Some(-1 | 1));
        let fixture_ok = row.fixture_ref.as_deref().is_some_and(|s| !s.is_empty());
        let retention_ok = row
            .retention_basis
            .as_deref()
            .is_some_and(|s| !s.is_empty());
        let frame_ok = frame.coordinate_system == "cartesian"
            && frame.to_parent.as_ref().is_some_and(|tp| {
                tp.state == "declared" && rigid_matrix_valid(tp.matrix.as_deref())
            });
        if !(approach_ok
            && bounds_valid
            && min_grip_valid
            && fixture_ok
            && retention_ok
            && frame_ok)
        {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("setup_definition_incomplete".to_string()),
            );
            issue.insert(
                "setup_id".to_string(),
                row.setup_id
                    .as_ref()
                    .map(|s| Value::String(s.clone()))
                    .unwrap_or(Value::Null),
            );
            issues.push(issue);
            continue;
        }
        let setup_id = row.setup_id.clone().unwrap_or_default();
        let mut payload = row.raw_fields.clone();
        if let Ok(frame_val) = serde_json::to_value(frame) {
            payload.insert("frame".to_string(), frame_val);
        }
        let def_sha = identity(&Value::Object(payload));
        let setup_ref = SetupRef {
            setup_id,
            frame_id: frame.frame_id.clone(),
            definition_sha256: def_sha,
            source_path: "declared_setups".to_string(),
            basis: "declared_fixture_and_pose".to_string(),
        };
        let acc = (bounds[0].as_f64().unwrap(), bounds[1].as_f64().unwrap());
        let grip = (bounds[2].as_f64().unwrap(), bounds[3].as_f64().unwrap());
        candidates.push(SetupCandidate {
            setup: setup_ref,
            frame: frame.clone(),
            approach_sign: row.approach_sign.unwrap(),
            accessible_z: acc,
            grip_z: grip,
            minimum_grip_mm: row.minimum_grip_mm.as_ref().unwrap().as_f64().unwrap(),
            fixture_ref: row.fixture_ref.clone().unwrap(),
            retention_basis: row.retention_basis.clone().unwrap(),
        });
    }
    EnumeratedSetups { candidates, issues }
}

// py: lathe_cam/setup_planner.py::evaluate_access @ db95fa50988d
pub fn evaluate_access(
    feature: &JsonMap<String, Value>,
    setup: &SetupCandidate,
) -> JsonMap<String, Value> {
    let mut lo = feature.get("z0_mm").and_then(Value::as_f64);
    let mut hi = feature.get("z1_mm").and_then(Value::as_f64);
    if lo.is_none() || hi.is_none() {
        let points = feature.get("points_zr").and_then(Value::as_array);
        let Some(pts) = points.filter(|p| !p.is_empty()) else {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("feature_extent_unknown".to_string()),
            );
            let mut out = JsonMap::new();
            out.insert("ok".to_string(), Value::Bool(false));
            out.insert(
                "issues".to_string(),
                Value::Array(vec![Value::Object(issue)]),
            );
            return out;
        };
        let mut min_z = f64::INFINITY;
        let mut max_z = f64::NEG_INFINITY;
        for p in pts {
            if let Some(z) = p.as_array().and_then(|a| a.first()).and_then(Value::as_f64) {
                if z < min_z {
                    min_z = z;
                }
                if z > max_z {
                    max_z = z;
                }
            }
        }
        lo = Some(min_z);
        hi = Some(max_z);
    }
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    if lo.unwrap() < setup.accessible_z.0 || hi.unwrap() > setup.accessible_z.1 {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("feature_outside_setup_access".to_string()),
        );
        issues.push(issue);
    }
    if let Some(openings) = feature.get("openings").filter(|v| !v.is_null()) {
        let allowed = openings
            .as_array()
            .is_some_and(|arr| arr.iter().any(|x| x.as_i64() == Some(setup.approach_sign)));
        if !allowed {
            let mut issue = JsonMap::new();
            issue.insert(
                "code".to_string(),
                Value::String("bore_not_open_from_setup".to_string()),
            );
            issues.push(issue);
        }
    }
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(issues.is_empty()));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out
}

// py: lathe_cam/setup_planner.py::validate_regrip @ ab6bd569ddfa
pub fn validate_regrip<FG, FF>(
    stock: &StockRef,
    before: &SetupCandidate,
    after: &SetupCandidate,
    mut check_grip: FG,
    mut check_fixture: FF,
) -> JsonMap<String, Value>
where
    FG: FnMut(&StockRef, &SetupCandidate) -> JsonMap<String, Value>,
    FF: FnMut(&StockRef, &SetupCandidate) -> JsonMap<String, Value>,
{
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    if !stock.committed
        || stock.identity_sha256.as_deref().is_none_or(str::is_empty)
        || stock.retained_component == "unresolved"
    {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("regrip_stock_identity_unresolved".to_string()),
        );
        issues.push(issue);
    }
    if before.setup.setup_id == after.setup.setup_id {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("regrip_requires_distinct_setup".to_string()),
        );
        issues.push(issue);
    }
    let grip = check_grip(stock, after);
    let fixture = check_fixture(stock, after);
    if grip.get("ok") != Some(&Value::Bool(true))
        || grip.get("stock_sha256").and_then(Value::as_str) != stock.identity_sha256.as_deref()
    {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("actual_stock_grip_unverified".to_string()),
        );
        issues.push(issue);
    }
    if fixture.get("ok") != Some(&Value::Bool(true))
        || fixture.get("stock_sha256").and_then(Value::as_str) != stock.identity_sha256.as_deref()
    {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("regrip_fixture_unverified".to_string()),
        );
        issues.push(issue);
    }

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(issues.is_empty()));
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "stock_id".to_string(),
        Value::String(stock.stock_id.clone()),
    );
    out.insert(
        "stock_sha256".to_string(),
        stock
            .identity_sha256
            .as_ref()
            .map(|s| Value::String(s.clone()))
            .unwrap_or(Value::Null),
    );
    out.insert(
        "from_setup".to_string(),
        Value::String(before.setup.setup_id.clone()),
    );
    out.insert(
        "to_setup".to_string(),
        Value::String(after.setup.setup_id.clone()),
    );
    out.insert("grip".to_string(), Value::Object(grip));
    out.insert("fixture".to_string(), Value::Object(fixture));
    out.insert("physical_machine_ready".to_string(), Value::Bool(false));
    out
}
