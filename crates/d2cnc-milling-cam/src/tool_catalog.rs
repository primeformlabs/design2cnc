//! B1 partial 1:1 Rust port of `backend/app/services/tool_catalog.py`: only the functions that the milling engine
//! calls (`plain_tool_name`). Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! `TOOL_CATEGORY_LABELS`: the `label` of each `TOOL_CATEGORIES` item, in its order (`plain_tool_name` reads only the
//! labels). A new category in Python adds its label here too.
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use std::sync::LazyLock;

/// `str(item.get("label") or "") for item in TOOL_CATEGORIES`
pub const TOOL_CATEGORY_LABELS: &[&str] = &[
    "Laser lens",
    "Ceramic ring (nozzle holder)",
    "Press-brake punch",
    "Press-brake die",
    "Drill bit",
    "End mill",
    "Face mill / shell mill",
    "Milling insert",
    "Turning insert",
    "Tap",
    "Reamer",
    "Countersink / chamfer tool",
    "Centre drill (DIN 333)",
    "Spot / NC centre drill",
    "Step drill",
    "Thread mill",
    "Chamfer mill / spot-chamfer",
    "Corner-rounding mill",
    "T-slot cutter",
    "Dovetail cutter",
    "Boring head (VMC)",
    "Grooving / parting insert",
    "Threading insert",
    "Turning tool holder",
    "Grooving / parting holder",
    "Threading holder",
    "Knurling tool",
    "Boring bar",
    "Lathe drill / U-drill",
    "Lathe reducing socket / accessory",
    "Tool holder (VMC)",
    "Collet",
    "Milling arbor",
    "Pull stud",
    "Indexable end mill",
    "U-drill insert",
    "Setup block (1-2-3 block)",
    "Parallels (pair)",
    "Vise work stop",
    "Edge finder",
    "Z setter",
    "Caliper",
    "Micrometer",
    "Dial / test indicator",
    "Height gauge",
    "Protractor / angle gauge",
    "Gauges (thread, radius, feeler, pin, go/no-go)",
    "Steel rule / measuring tape / square",
    "Machine vise",
    "Clamp / clamping kit",
    "Angle plate",
    "Fixture / jig",
    "Welding torch / gun",
    "Power tool",
    "Hand tool",
    "Other",
];

static ASSEMBLED: LazyLock<regex::Regex> = LazyLock::new(|| regex::Regex::new(r"\s*\(assembled for the job\)\s*$").unwrap());
static TAP: LazyLock<regex::Regex> = LazyLock::new(|| {
    regex::Regex::new(r"^Tap (?:DIN|ISO) \d+ (\S+)(?: \d+[A-Za-z])? (spiral_point|spiral_flute|forming|machine)$").unwrap()
});
static WORD: LazyLock<regex::Regex> = LazyLock::new(|| regex::Regex::new(r"[a-z]+").unwrap());
static NOT_LETTER: LazyLock<regex::Regex> = LazyLock::new(|| regex::Regex::new(r"[^a-z]").unwrap());

/// `re.sub(r"(?<=[A-Za-z])_(?=[A-Za-z])", " ", text)` (the Rust regex has no look-around).
fn letter_underscores(text: &str) -> String {
    let chars: Vec<char> = text.chars().collect();
    let mut out = String::with_capacity(text.len());
    for (index, ch) in chars.iter().enumerate() {
        let between = *ch == '_'
            && index > 0
            && chars[index - 1].is_ascii_alphabetic()
            && chars.get(index + 1).is_some_and(|next| next.is_ascii_alphabetic());
        out.push(if between { ' ' } else { *ch });
    }
    out
}

// py: backend/app/services/tool_catalog.py::plain_tool_name @ 65e9b84a52cf
/// A tool name as the operator reads it: no type word in front of a name that already says the type
/// ("Spot / NC centre drill NC spot drill 16 x 90" -> "NC spot drill 16 x 90"), no old "(assembled for the job)".
/// Display only; the stored name stays (route C VMC tablet run, 2026-11-06). Null is None.
pub fn plain_tool_name(name: &Value) -> String {
    let raw = if truthy(name) { py_str(name) } else { String::new() };
    let text = ASSEMBLED.replace(raw.trim(), "").to_string();
    // A catalogue tap ("Tap DIN 371 M6 6H spiral_point"): the thread size and the tap type in plain words, "M6 tap,
    // spiral point" (route C, 261116023). Other names: no internal key words with an underscore ("form_tool").
    if let Some(tap) = TAP.captures(&text) {
        return format!("{} tap, {}", &tap[1], tap[2].replace('_', " "));
    }
    let text = letter_underscores(&text);
    let mut labels: Vec<&str> = TOOL_CATEGORY_LABELS.to_vec();
    labels.sort_by(|a, b| b.chars().count().cmp(&a.chars().count()));
    for label in labels {
        if !label.is_empty() && text.to_lowercase().starts_with(&(label.to_lowercase() + " ")) {
            let rest: String = text.chars().skip(label.chars().count()).collect::<String>().trim().to_string();
            let last = label.to_lowercase().split_whitespace().last().unwrap_or("").to_string();
            let noun = NOT_LETTER.replace_all(&last, "").to_string();
            let words: Vec<String> = WORD.find_iter(&rest.to_lowercase()).map(|m| m.as_str().to_string()).collect();
            return if !noun.is_empty() && words.contains(&noun) { rest } else { text };
        }
    }
    text
}
