//! Timeout is incomplete verification, never collision or clearance.
//! Ported 1:1 from `lathe_cam/verification_timeout.py`.

use std::fmt;
use std::fs;
use std::path::Path;
use std::sync::OnceLock;

use regex::Regex;
use sc_py::{py_strip, JsonMap, ScError, Value};

pub const TIMEOUT_CODES: [&str; 4] = [
    "native_operation_timeout",
    "native_stage_timeout",
    "analysis_timeout",
    "verification_timeout",
];

fn motion_regex() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| {
        Regex::new(
            r"(?i)(?P<side>external|internal) helical verification: start (?P<start>\d+), pass (?P<pass>\d+), segment (?P<segment>\d+)/(?P<segments>\d+)",
        )
        .expect("valid motion regex")
    })
}

pub const _STAGE_CHECKS: [(&str, &str); 12] = [
    ("original_distance", "Distance to original geometry"),
    ("original_common", "Common volume with original geometry"),
    ("original_window", "Axial window of original geometry"),
    ("intended_contact", "Intended-contact certificate"),
    ("contact_refinement", "Contact-step refinement"),
    (
        "continuous_contact_enclosure",
        "Continuous-contact enclosure",
    ),
    (
        "contact_model_original_common",
        "Associated original common volume",
    ),
    ("fixture_distance", "Distance to fixture"),
    ("helical_loft", "Helical interpolant occupancy"),
    (
        "contact_removal_occupancy",
        "Helical occupancy for stock removal",
    ),
    ("holder_stock_common", "Holder and stock common volume"),
    ("stock_cut", "Stock Boolean cut"),
];

pub const _COLLISION_CHECKS: [&str; 3] = [
    "original_STEP_gouge",
    "holder_original_STEP_collision",
    "holder_stock_collision",
];

pub const _UNRESOLVED_CHECKS: [&str; 3] = [
    "continuous_cut_clearance",
    "continuous_fixture_clearance",
    "associated_gouge_unresolved",
];

pub const REMOVAL_ACCEPTED_HEADLINE: &str =
    "Clearance and stock removal accepted for this segment.";
pub const REMOVAL_ACCEPTED_EXPLANATION: &str = "This segment's clearance and stock Boolean were accepted. Remaining segments, the operation and finished thread geometry stay unverified. Intended contact is reported separately and is not implied by clearance.";

pub fn verdict_headline(verdict: &str) -> Option<&'static str> {
    match verdict {
        "timeout" => Some("Analysis incomplete \u{2014} verification timed out."),
        "contact_unresolved" => Some("Contact unresolved."),
        "collision_established" => Some("Collision established."),
        "segment_verified" => Some("Clearance verified \u{2014} stock removal pending"),
        _ => None,
    }
}

pub fn verdict_explanation(verdict: &str) -> Option<&'static str> {
    match verdict {
        "timeout" => Some(
            "The verification worker reached its time limit. This does not establish a collision or a successful cut.",
        ),
        "contact_unresolved" => Some(
            "Clearance is inside the sweep-error bound, or association could not justify a result. This is not a collision and not a successful cut.",
        ),
        "collision_established" => Some(
            "Associated cutter occupancy of protected original geometry exceeds the volume limit. Remaining cuts stay unverified.",
        ),
        "segment_verified" => Some(
            "Clearance of this segment was established within the declared diagnostic model. Intended contact was not established. Stock removal is pending a valid preceding stock state. Remaining segments, the operation and finished thread geometry stay unverified.",
        ),
        _ => None,
    }
}

fn value_is_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn value_to_py_str(v: Option<&Value>) -> String {
    match v {
        None | Some(Value::Null) => String::new(),
        Some(Value::String(s)) => s.clone(),
        Some(Value::Bool(b)) => {
            if *b {
                "True".to_string()
            } else {
                String::new()
            }
        }
        Some(Value::Number(n)) => {
            if n.as_f64().is_some_and(|x| x == 0.0) {
                String::new()
            } else {
                n.to_string()
            }
        }
        Some(other) => {
            if value_is_truthy(other) {
                other.to_string()
            } else {
                String::new()
            }
        }
    }
}

fn truthy_str(v: Option<&Value>) -> Option<String> {
    let val = v?;
    if !value_is_truthy(val) {
        return None;
    }
    match val {
        Value::String(s) => Some(s.clone()),
        other => Some(other.to_string()),
    }
}

fn get_obj<'a>(v: Option<&'a Value>) -> Option<&'a JsonMap<String, Value>> {
    v.and_then(Value::as_object)
}

#[derive(Debug, Clone, PartialEq)]
pub struct VerificationTimeout {
    pub message: String,
    pub details: JsonMap<String, Value>,
}

impl fmt::Display for VerificationTimeout {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.message)
    }
}

impl std::error::Error for VerificationTimeout {}

impl From<VerificationTimeout> for ScError {
    fn from(value: VerificationTimeout) -> Self {
        ScError::custom("VerificationTimeout", value.message)
    }
}

impl VerificationTimeout {
    // py: lathe_cam/verification_timeout.py::VerificationTimeout.__init__ @ 10d5cf1a4b13
    pub fn __init__(message: impl Into<String>, details: Option<JsonMap<String, Value>>) -> Self {
        Self {
            message: message.into(),
            details: details.unwrap_or_default(),
        }
    }
}

// py: lathe_cam/verification_timeout.py::is_verification_timeout @ b2ec36d5bf02
pub fn is_verification_timeout(error: Option<&Value>) -> bool {
    let Some(val) = error else {
        return false;
    };
    if !value_is_truthy(val) {
        return false;
    }
    val.as_object()
        .and_then(|m| m.get("code"))
        .and_then(Value::as_str)
        .is_some_and(|code| TIMEOUT_CODES.contains(&code))
}

// py: lathe_cam/verification_timeout.py::operation_label @ 3617c5600ed9
pub fn operation_label(operation: Option<&Value>) -> String {
    let raw = value_to_py_str(operation);
    let text = py_strip(&raw, None);
    if text.is_empty() {
        return "Unknown operation".to_string();
    }
    let (side, rest) = match text.split_once(' ') {
        Some((s, r)) => (s, r),
        None => (text, ""),
    };
    if (side == "external" || side == "internal") && rest.contains("rough") {
        let mut chars = side.chars();
        let cap = match chars.next() {
            Some(c) => c.to_uppercase().to_string() + chars.as_str(),
            None => String::new(),
        };
        return format!("{cap} roughing");
    }
    if (side == "external" || side == "internal") && rest.contains("finish") {
        let mut chars = side.chars();
        let cap = match chars.next() {
            Some(c) => c.to_uppercase().to_string() + chars.as_str(),
            None => String::new(),
        };
        return format!("{cap} finishing");
    }
    let mut chars = text.chars();
    match chars.next() {
        Some(first) => first.to_uppercase().to_string() + chars.as_str(),
        None => String::new(),
    }
}

// py: lathe_cam/verification_timeout.py::last_check_label @ 4f41637ca784
pub fn last_check_label(stage: Option<&Value>) -> String {
    let text = value_to_py_str(stage);
    for (token, label) in _STAGE_CHECKS {
        if text.contains(token) {
            return label.to_string();
        }
    }
    if text.to_lowercase().contains("distance to target face") {
        return "Distance to original geometry".to_string();
    }
    if text.is_empty() {
        "Unknown check".to_string()
    } else {
        text
    }
}

// py: lathe_cam/verification_timeout.py::parse_progress @ 419d29c1cf5d
pub fn parse_progress(evidence: Option<&Value>) -> Value {
    let empty = JsonMap::new();
    let ev = get_obj(evidence).unwrap_or(&empty);
    let motion = value_to_py_str(ev.get("motion"));
    let mut location = Value::Null;
    if let Some(caps) = motion_regex().captures(&motion) {
        let side = caps["side"].to_lowercase();
        let start: i64 = caps["start"].parse().unwrap_or(0);
        let pass: i64 = caps["pass"].parse().unwrap_or(0);
        let segment: i64 = caps["segment"].parse().unwrap_or(0);
        let segments: i64 = caps["segments"].parse().unwrap_or(0);
        let mut loc = JsonMap::new();
        loc.insert("side".to_string(), Value::String(side));
        loc.insert("start".to_string(), Value::from(start));
        loc.insert("pass".to_string(), Value::from(pass));
        loc.insert("segment".to_string(), Value::from(segment));
        loc.insert("segments".to_string(), Value::from(segments));
        loc.insert(
            "label".to_string(),
            Value::String(format!(
                "Start {start}, pass {pass}, segment {segment} of {segments}."
            )),
        );
        location = Value::Object(loc);
    }
    let stage_for_check = ev
        .get("native_call")
        .filter(|v| value_is_truthy(v))
        .or_else(|| ev.get("stage"));
    let mut out = JsonMap::new();
    out.insert(
        "operation".to_string(),
        ev.get("operation").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "operation_label".to_string(),
        Value::String(operation_label(ev.get("operation"))),
    );
    out.insert("motion".to_string(), Value::String(motion));
    out.insert(
        "stage".to_string(),
        ev.get("stage").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "last_check".to_string(),
        Value::String(last_check_label(stage_for_check)),
    );
    out.insert("location".to_string(), location);
    out.insert(
        "elapsed_seconds".to_string(),
        ev.get("elapsed_seconds").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "native_call".to_string(),
        ev.get("native_call").cloned().unwrap_or(Value::Null),
    );
    Value::Object(out)
}

// py: lathe_cam/verification_timeout.py::preserved_checkpoint @ 2014ee9cb90a
pub fn preserved_checkpoint(journal_path: Option<&Path>) -> Option<Value> {
    let journal = journal_path?;
    if journal.as_os_str().is_empty() {
        return None;
    }
    let raw = fs::read_to_string(journal.join("checkpoint.json")).ok()?;
    let data: Value = serde_json::from_str(&raw).ok()?;
    let payload = data.get("payload")?.as_object()?;
    let phase_val = payload.get("phase").cloned().unwrap_or(Value::Null);
    let phase_str = phase_val.as_str();
    if !matches!(phase_str, Some("cut" | "return" | "next")) {
        let mut out = JsonMap::new();
        out.insert("valid_for_resume".to_string(), Value::Bool(false));
        out.insert("phase".to_string(), phase_val);
        out.insert(
            "scope".to_string(),
            Value::String("Checkpoint is not an unfinished verified prefix.".to_string()),
        );
        return Some(Value::Object(out));
    }
    let prefix = payload
        .get("result")
        .and_then(Value::as_object)
        .and_then(|r| r.get("verified_prefix"))
        .cloned()
        .unwrap_or(Value::Null);
    let mut out = JsonMap::new();
    out.insert("valid_for_resume".to_string(), Value::Bool(true));
    out.insert("phase".to_string(), phase_val);
    out.insert(
        "cursor".to_string(),
        payload.get("cursor").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "segment".to_string(),
        payload.get("segment").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "feed_leg".to_string(),
        payload.get("feed_leg").cloned().unwrap_or(Value::Null),
    );
    out.insert("verified_prefix".to_string(), prefix);
    out.insert(
        "identity".to_string(),
        data.get("identity").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "scope".to_string(),
        Value::String(
            "Verified cut prefix only; remaining motion is unverified. Resume requires matching source, setup, tool, path, tolerances and verifier."
                .to_string(),
        ),
    );
    Some(Value::Object(out))
}

// py: lathe_cam/verification_timeout.py::enrich_timeout_error @ 947009479c11
pub fn enrich_timeout_error(
    error: &mut JsonMap<String, Value>,
    evidence: Option<&Value>,
    budget: f64,
    journal_path: Option<&Path>,
) -> Value {
    let parsed = parse_progress(evidence);
    let ev_journal = get_obj(evidence)
        .and_then(|e| e.get("journal_path"))
        .and_then(Value::as_str)
        .map(Path::new);
    let checkpoint = preserved_checkpoint(journal_path.or(ev_journal));
    error.insert(
        "last_progress".to_string(),
        evidence.cloned().unwrap_or(Value::Null),
    );
    error.insert(
        "timeout_means".to_string(),
        Value::String("incomplete".to_string()),
    );
    let mut timeout_context = match parsed {
        Value::Object(map) => map,
        _ => JsonMap::new(),
    };
    timeout_context.insert("worker_budget_seconds".to_string(), Value::from(budget));
    timeout_context.insert(
        "remaining_cuts".to_string(),
        Value::String("Unverified".to_string()),
    );
    timeout_context.insert(
        "explanation".to_string(),
        Value::String(
            "The verification worker reached its time limit. This does not establish a collision or a successful cut."
                .to_string(),
        ),
    );
    error.insert(
        "timeout_context".to_string(),
        Value::Object(timeout_context),
    );
    if let Some(cp) = checkpoint {
        error.insert("preserved_checkpoint".to_string(), cp);
    }
    Value::Object(error.clone())
}

// py: lathe_cam/verification_timeout.py::timeout_display @ 8493632dc109
pub fn timeout_display(error: &Value, budget: f64) -> Value {
    let empty = JsonMap::new();
    let err_map = error.as_object().unwrap_or(&empty);
    let context_val = match err_map
        .get("timeout_context")
        .filter(|v| value_is_truthy(v))
    {
        Some(ctx) => ctx.clone(),
        None => parse_progress(err_map.get("last_progress")),
    };
    let context = context_val.as_object().unwrap_or(&empty);
    let location = context
        .get("location")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let checkpoint = err_map
        .get("preserved_checkpoint")
        .and_then(Value::as_object)
        .unwrap_or(&empty);

    let op_str = truthy_str(context.get("operation_label"))
        .unwrap_or_else(|| operation_label(context.get("operation")));
    let loc_label = truthy_str(location.get("label"));
    let last_check = truthy_str(context.get("last_check"))
        .unwrap_or_else(|| last_check_label(err_map.get("stage")));
    let worker_budget = context
        .get("worker_budget_seconds")
        .filter(|v| value_is_truthy(v))
        .cloned()
        .unwrap_or_else(|| Value::from(budget));
    let explanation = truthy_str(context.get("explanation"))
        .unwrap_or_else(|| verdict_explanation("timeout").unwrap_or("").to_string());
    let resume_available = checkpoint
        .get("valid_for_resume")
        .is_some_and(value_is_truthy);
    let preserved_scope = checkpoint.get("scope").cloned().unwrap_or(Value::Null);
    let blocking_operation = format!(
        "{op_str} at {}",
        loc_label.as_deref().unwrap_or("an unreported location")
    );

    let mut out = JsonMap::new();
    out.insert("verdict".to_string(), Value::String("timeout".to_string()));
    out.insert(
        "headline".to_string(),
        Value::String(verdict_headline("timeout").unwrap_or("").to_string()),
    );
    out.insert("operation".to_string(), Value::String(op_str));
    out.insert(
        "location".to_string(),
        Value::String(loc_label.unwrap_or_else(|| "Location was not reported.".to_string())),
    );
    out.insert("last_check".to_string(), Value::String(last_check));
    out.insert("worker_budget_seconds".to_string(), worker_budget);
    out.insert(
        "remaining_cuts".to_string(),
        Value::String("Unverified".to_string()),
    );
    out.insert("explanation".to_string(), Value::String(explanation));
    out.insert(
        "resume_available".to_string(),
        Value::Bool(resume_available),
    );
    out.insert("preserved_scope".to_string(), preserved_scope);
    out.insert(
        "finished_thread_geometry_verified".to_string(),
        Value::Bool(false),
    );
    out.insert("whole_operation_verified".to_string(), Value::Bool(false));
    out.insert(
        "blocking_operation".to_string(),
        Value::String(blocking_operation),
    );
    out.insert(
        "blocking_reason".to_string(),
        Value::String(
            "Verification timed out. This is incomplete; it is not a collision or a successful cut."
                .to_string(),
        ),
    );
    Value::Object(out)
}

// py: lathe_cam/verification_timeout.py::classify_verdict @ 9bc9f3839dfe
pub fn classify_verdict(
    source: Option<&Value>,
    fields: Option<&JsonMap<String, Value>>,
) -> Option<String> {
    let mut data = source
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    if let Some(extra) = fields {
        for (k, v) in extra {
            if !v.is_null() {
                data.insert(k.clone(), v.clone());
            }
        }
    }
    let data_val = Value::Object(data.clone());
    let error = data
        .get("analysis_error")
        .filter(|v| value_is_truthy(v))
        .unwrap_or(&data_val);
    if is_verification_timeout(Some(error))
        || data
            .get("verification_timeout")
            .is_some_and(value_is_truthy)
        || data.get("verdict").and_then(Value::as_str) == Some("timeout")
    {
        return Some("timeout".to_string());
    }
    if let Some(v) = data.get("verdict").and_then(Value::as_str) {
        if verdict_headline(v).is_some() {
            return Some(v.to_string());
        }
    }
    let check = data
        .get("failed_check")
        .and_then(Value::as_object)
        .and_then(|fc| fc.get("check"))
        .filter(|v| value_is_truthy(v))
        .or_else(|| data.get("check"))
        .and_then(Value::as_str);
    if let Some(c) = check {
        if _COLLISION_CHECKS.contains(&c) {
            return Some("collision_established".to_string());
        }
    }
    if data.get("volume_unresolved").is_some_and(value_is_truthy)
        || check.is_some_and(|c| _UNRESOLVED_CHECKS.contains(&c))
    {
        return Some("contact_unresolved".to_string());
    }
    if data.get("contact_accepted").is_some_and(value_is_truthy)
        || data.get("segment_ok").is_some_and(value_is_truthy)
    {
        return Some("segment_verified".to_string());
    }
    None
}

// py: lathe_cam/verification_timeout.py::verdict_display @ b0f4c3a823f5
pub fn verdict_display(
    source: Option<&Value>,
    budget: f64,
    fields: Option<&JsonMap<String, Value>>,
) -> Value {
    let mut data = source
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    if let Some(extra) = fields {
        for (k, v) in extra {
            if !v.is_null() {
                data.insert(k.clone(), v.clone());
            }
        }
    }
    let data_val = Value::Object(data.clone());
    let error = data
        .get("analysis_error")
        .filter(|v| value_is_truthy(v))
        .unwrap_or(&data_val);
    if is_verification_timeout(Some(error))
        || data
            .get("verification_timeout")
            .is_some_and(value_is_truthy)
    {
        let target_error = if is_verification_timeout(Some(error)) {
            error.clone()
        } else {
            let mut merged = error.as_object().cloned().unwrap_or_default();
            let ctx = data
                .get("timeout_context")
                .filter(|v| value_is_truthy(v))
                .cloned()
                .unwrap_or_else(|| parse_progress(Some(&data_val)));
            merged.insert("timeout_context".to_string(), ctx);
            Value::Object(merged)
        };
        let mut view = timeout_display(&target_error, budget);
        if let Some(obj) = view.as_object_mut() {
            obj.insert("verdict".to_string(), Value::String("timeout".to_string()));
        }
        return view;
    }

    let verdict = classify_verdict(Some(&data_val), None);
    if verdict.as_deref() == Some("timeout") {
        return timeout_display(error, budget);
    }

    let location_text = match data.get("location") {
        Some(Value::Object(loc)) => truthy_str(loc.get("label")).or_else(|| {
            let start = loc.get("start").filter(|v| value_is_truthy(v))?;
            let segments = loc.get("segments").filter(|v| value_is_truthy(v))?;
            let pass = loc.get("pass")?;
            let segment = loc.get("segment")?;
            Some(format!(
                "Start {}, pass {}, segment {} of {}.",
                value_to_py_str(Some(start)),
                value_to_py_str(Some(pass)),
                value_to_py_str(Some(segment)),
                value_to_py_str(Some(segments)),
            ))
        }),
        other => truthy_str(other),
    };

    let empty = JsonMap::new();
    let failed = data
        .get("failed_check")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let last_check_src = data
        .get("native_call")
        .filter(|v| value_is_truthy(v))
        .or_else(|| data.get("stage").filter(|v| value_is_truthy(v)))
        .or_else(|| failed.get("check"));
    let last_check =
        truthy_str(data.get("last_check")).unwrap_or_else(|| last_check_label(last_check_src));

    let removal = match data.get("stock_removal") {
        Some(v) if !v.is_null() => Some(v.clone()),
        _ => data
            .get("last_segment_decision")
            .and_then(Value::as_object)
            .and_then(|d| d.get("stock_removal"))
            .cloned(),
    };

    let mut headline = verdict
        .as_deref()
        .and_then(verdict_headline)
        .unwrap_or("Verification result.")
        .to_string();
    let mut explanation = truthy_str(data.get("explanation")).unwrap_or_else(|| {
        verdict
            .as_deref()
            .and_then(verdict_explanation)
            .unwrap_or("")
            .to_string()
    });
    if verdict.as_deref() == Some("segment_verified")
        && removal.as_ref().and_then(Value::as_str) == Some("accepted")
    {
        headline = REMOVAL_ACCEPTED_HEADLINE.to_string();
        explanation = truthy_str(data.get("explanation"))
            .unwrap_or_else(|| REMOVAL_ACCEPTED_EXPLANATION.to_string());
    }

    let blocking = data
        .get("blocking_operation")
        .cloned()
        .unwrap_or(Value::Null);
    let mut resume = data.get("resume_available").is_some_and(value_is_truthy);
    if !resume {
        let checkpoint = data
            .get("preserved_checkpoint")
            .and_then(Value::as_object)
            .unwrap_or(&empty);
        resume = checkpoint
            .get("valid_for_resume")
            .is_some_and(value_is_truthy);
    }

    let preserved_scope = data
        .get("preserved_scope")
        .filter(|v| value_is_truthy(v))
        .or_else(|| data.get("scope"))
        .cloned()
        .unwrap_or(Value::Null);

    let mut out = JsonMap::new();
    out.insert(
        "verdict".to_string(),
        verdict.map(Value::String).unwrap_or(Value::Null),
    );
    out.insert("headline".to_string(), Value::String(headline));
    out.insert(
        "operation".to_string(),
        Value::String(
            truthy_str(data.get("operation_label"))
                .unwrap_or_else(|| operation_label(data.get("operation"))),
        ),
    );
    out.insert(
        "location".to_string(),
        Value::String(location_text.unwrap_or_else(|| "Location was not reported.".to_string())),
    );
    out.insert(
        "last_check".to_string(),
        Value::String(if last_check.is_empty() {
            "Unknown check".to_string()
        } else {
            last_check
        }),
    );
    out.insert(
        "worker_budget_seconds".to_string(),
        data.get("worker_budget_seconds")
            .filter(|v| value_is_truthy(v))
            .cloned()
            .unwrap_or_else(|| Value::from(budget)),
    );
    out.insert(
        "remaining_cuts".to_string(),
        Value::String("Unverified".to_string()),
    );
    out.insert("explanation".to_string(), Value::String(explanation));
    out.insert("resume_available".to_string(), Value::Bool(resume));
    out.insert("preserved_scope".to_string(), preserved_scope);
    out.insert(
        "finished_thread_geometry_verified".to_string(),
        Value::Bool(false),
    );
    out.insert("whole_operation_verified".to_string(), Value::Bool(false));
    out.insert(
        "installed_tool_evidence".to_string(),
        Value::String(
            truthy_str(data.get("installed_tool_evidence"))
                .unwrap_or_else(|| "unknown".to_string()),
        ),
    );
    out.insert("stock_removal".to_string(), removal.unwrap_or(Value::Null));
    out.insert(
        "intended_contact_established".to_string(),
        Value::Bool(
            data.get("intended_contact_established")
                .is_some_and(value_is_truthy),
        ),
    );
    out.insert("blocking_operation".to_string(), blocking);
    out.insert(
        "blocking_reason".to_string(),
        data.get("blocking_reason").cloned().unwrap_or(Value::Null),
    );
    Value::Object(out)
}
