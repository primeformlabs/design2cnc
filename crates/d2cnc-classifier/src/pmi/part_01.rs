//! Part 01 of `classifier/pmi.py` (51 functions).

use std::cell::{Cell, RefCell};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::Path;
use std::sync::OnceLock;

use regex::bytes::Regex as BytesRegex;
use regex::Regex;
use sc_occ::gp::gp_Pnt;
use sc_occ::BRep::BRep_Tool;
use sc_occ::BRepBndLib::brepbndlib;
use sc_occ::BRepBuilderAPI::BRepBuilderAPI_MakeVertex;
use sc_occ::BRepExtrema::BRepExtrema_DistShapeShape;
use sc_occ::Bnd::Bnd_Box;
use sc_occ::IFSelect::IFSelect_RetDone;
use sc_occ::STEPCAFControl::STEPCAFControl_Reader;
use sc_occ::TDocStd::TDocStd_Document;
use sc_occ::TopAbs::{TopAbs_EDGE, TopAbs_FACE, TopAbs_ShapeEnum, TopAbs_VERTEX};
use sc_occ::TopExp::{topexp, TopExp_Explorer};
use sc_occ::TopLoc::TopLoc_Location;
use sc_occ::TopTools::{
    TopTools_IndexedDataMapOfShapeListOfShape, TopTools_IndexedMapOfShape,
    TopTools_ListIteratorOfListOfShape,
};
use sc_occ::TopoDS::{topods, TopoDS_Shape};
use sc_occ::TransferBRep::transferbrep;
use sc_occ::XCAFApp::XCAFApp_Application;
use sc_occ::XCAFDimTolObjects::{
    xcaf_dimtol_enum_name, XCAFDimTolObjects_DataMapOfToleranceDatum,
    XCAFDimTolObjects_DatumObject, XCAFDimTolObjects_DatumObjectSequence,
    XCAFDimTolObjects_DimensionObject, XCAFDimTolObjects_GeomToleranceObject,
    XCAFDimTolObjects_GeomToleranceObjectSequence, XCAFDimTolObjects_Tool,
};
use sc_occ::XCAFDoc::{XCAFDoc_Datum, XCAFDoc_Dimension, XCAFDoc_DocumentTool};
use sc_occ::TDF::{TDF_Label, TDF_LabelSequence};
use sc_py::{py_round, JsonMap, Value};

use crate::geometry_loader::part_shape;

use super::*;

fn record_re() -> &'static BytesRegex {
    static RE: OnceLock<BytesRegex> = OnceLock::new();
    RE.get_or_init(|| BytesRegex::new(r"#(\d+)\s*=\s*((?:[^;']+|'(?:[^']|'')*')*);").unwrap())
}

fn name_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*").unwrap())
}

fn number_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?").unwrap())
}

fn leading_name_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^\s*([A-Z_][A-Z0-9_]*)\s*\(").unwrap())
}

fn snake_words_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"[^a-z0-9]+").unwrap())
}

fn contains_bytes(haystack: &[u8], needle: &[u8]) -> bool {
    if needle.is_empty() {
        return true;
    }
    haystack.windows(needle.len()).any(|w| w == needle)
}

fn find_bytes(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    if needle.is_empty() {
        return Some(0);
    }
    haystack.windows(needle.len()).position(|w| w == needle)
}

// py: classifier/pmi.py::detect_schema @ 956b8340f134
pub fn detect_schema(data: &[u8]) -> String {
    let limit = data.len().min(200_000);
    let end = find_bytes(&data[..limit], b"ENDSEC");
    let slice_end = match end {
        Some(pos) if pos > 0 => pos,
        _ => data.len().min(20_000),
    };
    let header: Vec<u8> = data[..slice_end]
        .iter()
        .map(|b| b.to_ascii_uppercase())
        .collect();
    let text: &[u8] = match find_bytes(&header, b"FILE_SCHEMA") {
        Some(start) => &header[start..],
        None => b"",
    };
    if contains_bytes(text, b"AP242") || contains_bytes(text, b"MANAGED_MODEL_BASED_3D_ENGINEERING")
    {
        return "AP242".to_string();
    }
    if contains_bytes(text, b"AUTOMOTIVE_DESIGN") || contains_bytes(text, b"AP214") {
        return "AP214".to_string();
    }
    if contains_bytes(text, b"CONFIG_CONTROL_DESIGN") || contains_bytes(text, b"AP203") {
        return "AP203".to_string();
    }
    "unknown".to_string()
}

// py: classifier/pmi.py::has_pmi_tokens @ 87dba104f266
pub fn has_pmi_tokens(data: &[u8]) -> (bool, bool) {
    (
        _SEMANTIC_TOKENS.iter().any(|t| contains_bytes(data, t)),
        _GRAPHIC_TOKENS.iter().any(|t| contains_bytes(data, t)),
    )
}

impl _Parser {
    // py: classifier/pmi.py::_Parser.__init__ @ f327ecee3107
    pub fn __init__(text: String) -> Self {
        Self { text, pos: 0 }
    }

    // py: classifier/pmi.py::_Parser._skip @ 782b5fd8d6f1
    pub fn _skip(&mut self) {
        let bytes = self.text.as_bytes();
        let mut pos = self.pos;
        while pos < bytes.len() && matches!(bytes[pos], b' ' | b'\t' | b'\r' | b'\n') {
            pos += 1;
        }
        self.pos = pos;
    }

    // py: classifier/pmi.py::_Parser._peek @ b55a5af01794
    pub fn _peek(&mut self) -> Option<char> {
        self._skip();
        self.text[self.pos..].chars().next()
    }

    // py: classifier/pmi.py::_Parser._expect @ 5bf812155d2d
    pub fn _expect(&mut self, ch: char) -> Result<(), String> {
        if self._peek() != Some(ch) {
            return Err(format!("expected {ch:?} at {}", self.pos));
        }
        self.pos += ch.len_utf8();
        Ok(())
    }

    // py: classifier/pmi.py::_Parser.record @ 72a63bf4b121
    pub fn record(&mut self) -> Result<Vec<RecordPart>, String> {
        if self._peek() == Some('(') {
            self.pos += 1;
            let mut parts = Vec::new();
            while self._peek() != Some(')') {
                parts.push(self._instance()?);
            }
            self.pos += 1;
            return Ok(parts);
        }
        Ok(vec![self._instance()?])
    }

    // py: classifier/pmi.py::_Parser._instance @ 4edcad46b143
    pub fn _instance(&mut self) -> Result<RecordPart, String> {
        let rest = &self.text[self.pos..];
        let Some(caps) = name_re().captures(rest) else {
            return Err(format!("entity name expected at {}", self.pos));
        };
        let full = caps.get(0).unwrap();
        let name = caps.get(1).unwrap().as_str().to_uppercase();
        self.pos += full.end();
        let list = self._list()?;
        Ok((name, list))
    }

    // py: classifier/pmi.py::_Parser._list @ dcd0f323dab8
    pub fn _list(&mut self) -> Result<Vec<StepVal>, String> {
        self._expect('(')?;
        let mut values: Vec<StepVal> = Vec::new();
        if self._peek() == Some(')') {
            self.pos += 1;
            return Ok(values);
        }
        loop {
            values.push(self._value()?);
            let ch = self._peek();
            if let Some(c) = ch {
                self.pos += c.len_utf8();
            }
            if ch == Some(')') {
                return Ok(values);
            }
            if ch != Some(',') {
                return Err(format!(
                    "',' or ')' expected at {}",
                    self.pos.saturating_sub(1)
                ));
            }
        }
    }

    // py: classifier/pmi.py::_Parser._value @ dcc105847986
    pub fn _value(&mut self) -> Result<StepVal, String> {
        let ch = self._peek();
        let bytes = self.text.as_bytes();
        match ch {
            Some('#') => {
                let mut end = self.pos + 1;
                while end < bytes.len() && bytes[end].is_ascii_digit() {
                    end += 1;
                }
                let id = self.text[self.pos + 1..end]
                    .parse::<i64>()
                    .map_err(|e| e.to_string())?;
                self.pos = end;
                Ok(StepVal::Ref(id))
            }
            Some('\'') => {
                let mut end = self.pos + 1;
                let mut chunks = String::new();
                loop {
                    let rel = self.text[end..]
                        .find('\'')
                        .ok_or_else(|| "unterminated string".to_string())?;
                    let quote = end + rel;
                    chunks.push_str(&self.text[end..quote]);
                    if quote + 1 < bytes.len() && bytes[quote + 1] == b'\'' {
                        chunks.push('\'');
                        end = quote + 2;
                        continue;
                    }
                    self.pos = quote + 1;
                    return Ok(StepVal::Str(chunks));
                }
            }
            Some('.') => {
                if self.pos + 1 < bytes.len() && bytes[self.pos + 1].is_ascii_digit() {
                    return self._number();
                }
                let rel = self.text[self.pos + 1..]
                    .find('.')
                    .ok_or_else(|| "unterminated enum".to_string())?;
                let end = self.pos + 1 + rel;
                let value = self.text[self.pos + 1..end].to_uppercase();
                self.pos = end + 1;
                Ok(StepVal::Enum(value))
            }
            Some('$') => {
                self.pos += 1;
                Ok(StepVal::Null)
            }
            Some('*') => {
                self.pos += 1;
                Ok(StepVal::Star)
            }
            Some('(') => Ok(StepVal::List(self._list()?)),
            Some('"') => {
                let rel = self.text[self.pos + 1..]
                    .find('"')
                    .ok_or_else(|| "unterminated double-quoted string".to_string())?;
                let end = self.pos + 1 + rel;
                let value = self.text[self.pos + 1..end].to_string();
                self.pos = end + 1;
                Ok(StepVal::Str(value))
            }
            Some(c) if c.is_ascii_digit() || c == '+' || c == '-' => self._number(),
            _ => {
                let (name, params) = self._instance()?;
                Ok(StepVal::Typed(name, params))
            }
        }
    }

    // py: classifier/pmi.py::_Parser._number @ fe36f8234d28
    pub fn _number(&mut self) -> Result<StepVal, String> {
        let rest = &self.text[self.pos..];
        let Some(m) = number_re().find(rest) else {
            return Err(format!("number expected at {}", self.pos));
        };
        let token = m.as_str();
        self.pos += m.end();
        if token.contains('.') || token.contains('e') || token.contains('E') {
            let f = token.parse::<f64>().map_err(|e| e.to_string())?;
            Ok(StepVal::Float(f))
        } else {
            let i = token.parse::<i64>().map_err(|e| e.to_string())?;
            Ok(StepVal::Int(i))
        }
    }
}

// py: classifier/pmi.py::parse_record @ 6b31197db6bf
pub fn parse_record(body: &str) -> Result<Vec<RecordPart>, String> {
    let mut parser = _Parser::__init__(body.to_string());
    parser.record()
}

impl StepText {
    // py: classifier/pmi.py::StepText.__init__ @ c28727919818
    pub fn __init__(data: &[u8]) -> Self {
        let section = match find_bytes(data, b"DATA;") {
            Some(start) => &data[start + 5..],
            None => data,
        };
        let mut bodies: BTreeMap<i64, String> = BTreeMap::new();
        let mut types: BTreeMap<i64, Vec<String>> = BTreeMap::new();
        let parsed: RefCell<HashMap<i64, Vec<RecordPart>>> = RefCell::new(HashMap::new());
        let reverse: RefCell<HashMap<(String, usize), HashMap<i64, Vec<i64>>>> =
            RefCell::new(HashMap::new());

        let mut complex_ids: Vec<i64> = Vec::new();
        for caps in record_re().captures_iter(section) {
            let id_bytes = caps.get(1).unwrap().as_bytes();
            let body_bytes = caps.get(2).unwrap().as_bytes();
            let Ok(id_str) = std::str::from_utf8(id_bytes) else {
                continue;
            };
            let Ok(entity_id) = id_str.parse::<i64>() else {
                continue;
            };
            // Latin-1 decode (byte -> char)
            let body: String = body_bytes.iter().map(|&b| b as char).collect();
            if let Some(lead) = leading_name_re().captures(&body) {
                types.insert(entity_id, vec![lead.get(1).unwrap().as_str().to_string()]);
            } else {
                complex_ids.push(entity_id);
            }
            bodies.insert(entity_id, body);
        }
        let step = Self {
            _bodies: bodies,
            types,
            _parsed: parsed,
            _reverse: reverse,
        };
        let mut complex_types: Vec<(i64, Vec<String>)> = Vec::new();
        for entity_id in complex_ids {
            let tlist = match step.parts(entity_id) {
                Ok(p) => p.into_iter().map(|(n, _)| n).collect(),
                Err(_) => Vec::new(),
            };
            complex_types.push((entity_id, tlist));
        }
        let mut step = step;
        for (eid, tlist) in complex_types {
            step.types.insert(eid, tlist);
        }
        step
    }

    // py: classifier/pmi.py::StepText.parts @ f3ad29d1e2b4
    pub fn parts(&self, entity_id: i64) -> Result<Vec<RecordPart>, String> {
        if let Some(existing) = self._parsed.borrow().get(&entity_id) {
            return Ok(existing.clone());
        }
        let parsed = match self._bodies.get(&entity_id) {
            Some(body) => parse_record(body)?,
            None => Vec::new(),
        };
        self._parsed.borrow_mut().insert(entity_id, parsed.clone());
        Ok(parsed)
    }

    // py: classifier/pmi.py::StepText.has_type @ 8e4750cb8247
    pub fn has_type(&self, entity_id: i64, names: &[&str]) -> bool {
        self.types
            .get(&entity_id)
            .map(|ts| names.iter().any(|n| ts.iter().any(|t| t == n)))
            .unwrap_or(false)
    }

    // py: classifier/pmi.py::StepText.ids_of @ e97abcd8fd8c
    pub fn ids_of(&self, names: &BTreeSet<&str>) -> Vec<i64> {
        self.types
            .iter()
            .filter(|(_, ts)| ts.iter().any(|t| names.contains(t.as_str())))
            .map(|(&eid, _)| eid)
            .collect()
    }

    // py: classifier/pmi.py::StepText.params @ a13eccfbe6e5
    pub fn params(&self, entity_id: i64, name: Option<&str>) -> Vec<StepVal> {
        let Ok(parts) = self.parts(entity_id) else {
            return Vec::new();
        };
        if let Some(target) = name {
            for (part_name, params) in &parts {
                if part_name == target {
                    return params.clone();
                }
            }
        }
        if parts.len() == 1 {
            parts[0].1.clone()
        } else {
            Vec::new()
        }
    }

    // py: classifier/pmi.py::StepText.referrers @ 16af49b33fdd
    pub fn referrers(&self, type_names: &[&str], position: usize, target: i64) -> Vec<i64> {
        let key = (type_names.join(","), position);
        if !self._reverse.borrow().contains_key(&key) {
            let name_set: BTreeSet<&str> = type_names.iter().copied().collect();
            let mut index: HashMap<i64, Vec<i64>> = HashMap::new();
            for entity_id in self.ids_of(&name_set) {
                let Ok(parts) = self.parts(entity_id) else {
                    continue;
                };
                let params = if parts.len() == 1 {
                    parts[0].1.clone()
                } else {
                    parts
                        .iter()
                        .find(|(n, _)| name_set.contains(n.as_str()))
                        .map(|(_, p)| p.clone())
                        .unwrap_or_default()
                };
                if params.len() <= position {
                    continue;
                }
                let value = &params[position];
                match value {
                    StepVal::List(items) => {
                        for r in items {
                            if let StepVal::Ref(rid) = r {
                                index.entry(*rid).or_default().push(entity_id);
                            }
                        }
                    }
                    StepVal::Ref(rid) => {
                        index.entry(*rid).or_default().push(entity_id);
                    }
                    _ => {}
                }
            }
            self._reverse.borrow_mut().insert(key.clone(), index);
        }
        self._reverse
            .borrow()
            .get(&key)
            .and_then(|idx| idx.get(&target))
            .cloned()
            .unwrap_or_default()
    }
}

fn si_prefix_factor(prefix: Option<&str>) -> f64 {
    match prefix {
        None => 1.0,
        Some("EXA") => 1e18,
        Some("PETA") => 1e15,
        Some("TERA") => 1e12,
        Some("GIGA") => 1e9,
        Some("MEGA") => 1e6,
        Some("KILO") => 1e3,
        Some("HECTO") => 1e2,
        Some("DECA") => 1e1,
        Some("DECI") => 1e-1,
        Some("CENTI") => 1e-2,
        Some("MILLI") => 1e-3,
        Some("MICRO") => 1e-6,
        Some("NANO") => 1e-9,
        Some("PICO") => 1e-12,
        _ => 1.0,
    }
}

// py: classifier/pmi.py::_unit @ 292893da301f
pub fn _unit(step: &StepText, val: &StepVal) -> Option<(&'static str, f64)> {
    let ref_id = val.as_ref_id()?;
    let types = step.types.get(&ref_id)?;
    let has_si = types.iter().any(|t| t == "SI_UNIT");
    if has_si {
        let si = step.params(ref_id, Some("SI_UNIT"));
        if si.len() >= 2 {
            let prefix = match &si[0] {
                StepVal::Enum(e) => Some(e.as_str()),
                _ => None,
            };
            let name = match &si[1] {
                StepVal::Enum(e) => e.as_str(),
                StepVal::Str(s) => s.as_str(),
                _ => "",
            };
            if name == "METRE" {
                return Some(("length", si_prefix_factor(prefix) * 1000.0));
            }
            if name == "RADIAN" {
                return Some(("angle", si_prefix_factor(prefix) * 57.29577951308232));
            }
            return None;
        }
    }
    if types.iter().any(|t| t == "CONVERSION_BASED_UNIT") {
        let params = step.params(ref_id, Some("CONVERSION_BASED_UNIT"));
        if params.len() >= 2 && params[1].as_ref_id().is_some() {
            if let Some(measure) = _measure(step, &params[1]) {
                let kind = measure.get("kind").and_then(Value::as_str).unwrap_or("");
                if kind == "length" {
                    return Some(("length", measure.get("value").and_then(Value::as_f64)?));
                }
                if kind == "angle" {
                    return Some(("angle", measure.get("value").and_then(Value::as_f64)?));
                }
            }
        }
    }
    None
}

// py: classifier/pmi.py::_measure @ bf144f280191
pub fn _measure(step: &StepText, val: &StepVal) -> Option<JsonMap<String, Value>> {
    let ref_id = val.as_ref_id()?;
    let parts = step.parts(ref_id).ok()?;
    if parts.is_empty() {
        return None;
    }
    let mut value_component: Option<StepVal> = None;
    let mut unit_ref: Option<StepVal> = None;
    let mut name: Option<String> = None;
    for (part_name, params) in parts {
        if part_name.ends_with("MEASURE_WITH_UNIT") && params.len() >= 2 {
            value_component = Some(params[0].clone());
            unit_ref = Some(params[1].clone());
        } else if part_name == "REPRESENTATION_ITEM" && !params.is_empty() {
            name = params[0].as_str().map(str::to_string);
        } else if part_name == "MEASURE_REPRESENTATION_ITEM" && params.len() >= 3 {
            name = params[0].as_str().map(str::to_string);
            value_component = Some(params[1].clone());
            unit_ref = Some(params[2].clone());
        }
    }
    let vc = value_component?;
    let (typed_name, raw) = match &vc {
        StepVal::Typed(tn, ps) => (tn.as_str(), ps.first().and_then(StepVal::as_f64)?),
        other => ("", other.as_f64()?),
    };
    let unit = unit_ref.as_ref().and_then(|ur| _unit(step, ur));
    let (kind, factor) = match unit {
        Some((k, f)) => (k, f),
        None => {
            let k = if typed_name.contains("ANGLE") {
                "angle"
            } else if typed_name.contains("LENGTH") {
                "length"
            } else {
                "other"
            };
            (k, 1.0)
        }
    };
    let mut out = JsonMap::new();
    out.insert("value".to_string(), Value::from(raw * factor));
    out.insert("kind".to_string(), Value::String(kind.to_string()));
    out.insert(
        "name".to_string(),
        name.map(Value::String).unwrap_or(Value::Null),
    );
    out.insert("unit_known".to_string(), Value::Bool(unit.is_some()));
    Some(out)
}

// py: classifier/pmi.py::_unit_name @ 01c5e11531c2
pub fn _unit_name(kind: &str) -> &'static str {
    match kind {
        "length" => "mm",
        "angle" => "deg",
        _ => "unknown",
    }
}

impl _TopologyIndex {
    // py: classifier/pmi.py::_TopologyIndex.__init__ @ 28befa67995b
    pub fn __init__(shape: TopoDS_Shape, whole: Option<&TopoDS_Shape>) -> Self {
        let identity = TopLoc_Location::new();
        let mut face_map = TopTools_IndexedMapOfShape::new();
        let mut plain_face_map = TopTools_IndexedMapOfShape::new();
        let mut face_ids: HashMap<i32, i64> = HashMap::new();
        let mut plain_face_ids: HashMap<i32, i64> = HashMap::new();
        let mut position: i64 = 0;
        if let Ok(mut explorer) = TopExp_Explorer::new(&shape, TopAbs_FACE) {
            while explorer.More() {
                if let Ok(face) = explorer.Current() {
                    if let Ok(idx) = face_map.Add(&face) {
                        face_ids.entry(idx).or_insert(position);
                    }
                    let plain = face.Located(&identity);
                    if let Ok(pidx) = plain_face_map.Add(&plain) {
                        plain_face_ids.entry(pidx).or_insert(position);
                    }
                }
                position += 1;
                explorer.Next();
            }
        }
        let face_count = position;
        let mut edge_faces = TopTools_IndexedDataMapOfShapeListOfShape::new();
        let _ = topexp::MapShapesAndAncestors(&shape, TopAbs_EDGE, TopAbs_FACE, &mut edge_faces);
        let mut plain_edge_map = TopTools_IndexedMapOfShape::new();
        let mut plain_edge_ids: HashMap<i32, i64> = HashMap::new();
        for index in 1..=edge_faces.Size() {
            if let Ok(edge) = edge_faces.FindKey(index) {
                let plain = edge.Located(&identity);
                if let Ok(pidx) = plain_edge_map.Add(&plain) {
                    plain_edge_ids.entry(pidx).or_insert((index - 1) as i64);
                }
            }
        }
        let mut loose = TopTools_IndexedMapOfShape::new();
        if let Some(w) = whole {
            if !w.IsSame(&shape) {
                for (kind, plain_map) in [
                    (TopAbs_FACE, &plain_face_map),
                    (TopAbs_EDGE, &plain_edge_map),
                ] {
                    if let Ok(mut explorer) = TopExp_Explorer::new(w, kind) {
                        while explorer.More() {
                            if let Ok(cur) = explorer.Current() {
                                let plain = cur.Located(&identity);
                                if !plain_map.Contains(&plain) {
                                    let _ = loose.Add(&plain);
                                }
                            }
                            explorer.Next();
                        }
                    }
                }
            }
        }
        Self {
            _identity: identity,
            _shape: shape,
            loose_hits: Cell::new(0),
            _vertex_faces: RefCell::new(None),
            _face_boxes: RefCell::new(None),
            face_map,
            plain_face_map,
            face_ids,
            plain_face_ids,
            face_count,
            edge_map: edge_faces,
            plain_edge_map,
            plain_edge_ids,
            _loose: loose,
        }
    }

    // py: classifier/pmi.py::_TopologyIndex._count_loose @ f41b37b35de0
    pub fn _count_loose(&self, shape: &TopoDS_Shape) {
        if self._loose.Size() > 0 && self._loose.Contains(&shape.Located(&self._identity)) {
            self.loose_hits.set(self.loose_hits.get() + 1);
        }
    }

    // py: classifier/pmi.py::_TopologyIndex.face @ c7aeb6c8b69b
    pub fn face(&self, face: &TopoDS_Shape) -> Option<i64> {
        let index = self.face_map.FindIndex(face);
        if index != 0 {
            return self.face_ids.get(&index).copied();
        }
        let pindex = self
            .plain_face_map
            .FindIndex(&face.Located(&self._identity));
        if pindex != 0 {
            return self.plain_face_ids.get(&pindex).copied();
        }
        self._count_loose(face);
        None
    }

    // py: classifier/pmi.py::_TopologyIndex.edge @ 9ca1ce4ab18d
    pub fn edge(&self, edge: &TopoDS_Shape) -> Option<i64> {
        let index = self.edge_map.FindIndex(edge);
        if index != 0 {
            return Some((index - 1) as i64);
        }
        let pindex = self
            .plain_edge_map
            .FindIndex(&edge.Located(&self._identity));
        if pindex != 0 {
            return self.plain_edge_ids.get(&pindex).copied();
        }
        self._count_loose(edge);
        None
    }

    // py: classifier/pmi.py::_TopologyIndex.faces_at_point @ 55e7cf207627
    pub fn faces_at_point(&self, xyz: (f64, f64, f64), tolerance_mm: f64) -> Vec<i64> {
        let pnt = gp_Pnt::new(xyz.0, xyz.1, xyz.2);
        let Ok(mut mk) = BRepBuilderAPI_MakeVertex::new(&pnt) else {
            return Vec::new();
        };
        let Ok(vtx) = mk.Vertex() else {
            return Vec::new();
        };
        self.faces_at_vertex(&vtx, tolerance_mm)
    }

    // py: classifier/pmi.py::_TopologyIndex.faces_of_model_vertex @ 4326a6a73a2c
    pub fn faces_of_model_vertex(&self, vertex: &TopoDS_Shape) -> Option<Vec<i64>> {
        if self._vertex_faces.borrow().is_none() {
            let mut ancestors = TopTools_IndexedDataMapOfShapeListOfShape::new();
            let _ = topexp::MapShapesAndAncestors(
                &self._shape,
                TopAbs_VERTEX,
                TopAbs_FACE,
                &mut ancestors,
            );
            let mut plain = TopTools_IndexedMapOfShape::new();
            let mut plain_index: HashMap<i32, i32> = HashMap::new();
            for index in 1..=ancestors.Size() {
                if let Ok(key) = ancestors.FindKey(index) {
                    if let Ok(pidx) = plain.Add(&key.Located(&self._identity)) {
                        plain_index.entry(pidx).or_insert(index);
                    }
                }
            }
            *self._vertex_faces.borrow_mut() = Some((ancestors, plain, plain_index));
        }
        let borrow = self._vertex_faces.borrow();
        let (ancestors, plain, plain_index) = borrow.as_ref()?;
        let mut index = ancestors.FindIndex(vertex);
        if index == 0 {
            let pidx = plain.FindIndex(&vertex.Located(&self._identity));
            index = plain_index.get(&pidx).copied().unwrap_or(0);
        }
        if index == 0 {
            return None;
        }
        let Ok(list) = ancestors.FindFromIndex(index) else {
            return None;
        };
        let mut faces: BTreeSet<i64> = BTreeSet::new();
        let mut walk = TopTools_ListIteratorOfListOfShape::new(&list);
        while walk.More() {
            if let Ok(val) = walk.Value() {
                if let Some(fid) = self.face(&val) {
                    faces.insert(fid);
                }
            }
            walk.Next();
        }
        if faces.is_empty() {
            None
        } else {
            Some(faces.into_iter().collect())
        }
    }

    // py: classifier/pmi.py::_TopologyIndex.faces_at_vertex @ c2c764f232e0
    pub fn faces_at_vertex(&self, vertex: &TopoDS_Shape, tolerance_mm: f64) -> Vec<i64> {
        if self._face_boxes.borrow().is_none() {
            let mut boxes: Vec<(i32, Bnd_Box)> = Vec::new();
            for index in 1..=self.face_map.Size() {
                if let Ok(face) = self.face_map.FindKey(index) {
                    let mut b = Bnd_Box::new();
                    let _ = brepbndlib::Add(&face, &mut b);
                    b.Enlarge(tolerance_mm);
                    boxes.push((index, b));
                }
            }
            *self._face_boxes.borrow_mut() = Some(boxes);
        }
        let Ok(v) = topods::Vertex(vertex) else {
            return Vec::new();
        };
        let Ok(point) = BRep_Tool::Pnt(&v) else {
            return Vec::new();
        };
        let mut found: BTreeSet<i64> = BTreeSet::new();
        if let Some(boxes) = self._face_boxes.borrow().as_ref() {
            for (index, b) in boxes {
                if b.IsOutPoint(&point) {
                    continue;
                }
                if let Ok(face) = self.face_map.FindKey(*index) {
                    if let Ok(dist) = BRepExtrema_DistShapeShape::new(vertex, &face) {
                        if dist.IsDone() {
                            if let Ok(val) = dist.Value() {
                                if val <= tolerance_mm {
                                    if let Some(&fid) = self.face_ids.get(index) {
                                        found.insert(fid);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        found.into_iter().collect()
    }

    // py: classifier/pmi.py::_TopologyIndex.refs @ eba7afd73814
    pub fn refs(&self, shape: Option<&TopoDS_Shape>) -> (Vec<String>, i64) {
        let Some(shape) = shape else {
            return (Vec::new(), 1);
        };
        if shape.IsNull() {
            return (Vec::new(), 1);
        }
        let kind = shape.ShapeType();
        if kind == TopAbs_ShapeEnum::TopAbs_FACE {
            return match self.face(shape) {
                Some(index) => (vec![format!("face:{index}")], 0),
                None => (Vec::new(), 1),
            };
        }
        if kind == TopAbs_ShapeEnum::TopAbs_EDGE {
            return match self.edge(shape) {
                Some(index) => (vec![format!("edge:{index}")], 0),
                None => (Vec::new(), 1),
            };
        }
        if kind == TopAbs_ShapeEnum::TopAbs_VERTEX {
            let faces = self
                .faces_of_model_vertex(shape)
                .unwrap_or_else(|| self.faces_at_vertex(shape, POINT_ON_FACE_TOLERANCE_MM));
            return if !faces.is_empty() {
                (faces.into_iter().map(|i| format!("face:{i}")).collect(), 0)
            } else {
                (Vec::new(), 1)
            };
        }
        let mut refs: Vec<String> = Vec::new();
        let mut missing: i64 = 0;
        for (sub_kind, is_face, prefix) in
            [(TopAbs_FACE, true, "face"), (TopAbs_EDGE, false, "edge")]
        {
            let mut found = false;
            if let Ok(mut explorer) = TopExp_Explorer::new(shape, sub_kind) {
                while explorer.More() {
                    found = true;
                    if let Ok(cur) = explorer.Current() {
                        let idx = if is_face {
                            self.face(&cur)
                        } else {
                            self.edge(&cur)
                        };
                        match idx {
                            Some(i) => refs.push(format!("{prefix}:{i}")),
                            None => missing += 1,
                        }
                    }
                    explorer.Next();
                }
            }
            if found {
                break;
            }
        }
        let sorted = _sorted_refs(&refs);
        let miss = if !sorted.is_empty() || missing > 0 {
            missing
        } else {
            1
        };
        (sorted, miss)
    }
}

// py: classifier/pmi.py::_sorted_refs @ f505265b5f75
pub fn _sorted_refs(refs: &[String]) -> Vec<String> {
    let mut unique: Vec<String> = refs
        .iter()
        .cloned()
        .collect::<BTreeSet<String>>()
        .into_iter()
        .collect();
    unique.sort_by_key(|ref_str| {
        let mut parts = ref_str.split(':');
        let kind = parts.next().unwrap_or("");
        let num = parts
            .next()
            .and_then(|s| s.parse::<i64>().ok())
            .unwrap_or(0);
        (kind != "face", num)
    });
    unique
}

// py: classifier/pmi.py::_with_ids @ cbc47eaac3fb
pub fn _with_ids(item: &mut JsonMap<String, Value>, refs: &[String]) {
    let sorted = _sorted_refs(refs);
    let face_ids: Vec<i64> = sorted
        .iter()
        .filter_map(|r| r.strip_prefix("face:")?.parse::<i64>().ok())
        .collect();
    let edge_ids: Vec<i64> = sorted
        .iter()
        .filter_map(|r| r.strip_prefix("edge:")?.parse::<i64>().ok())
        .collect();
    item.insert("refs".to_string(), serde_json::json!(sorted));
    item.insert("face_ids".to_string(), serde_json::json!(face_ids));
    item.insert("edge_ids".to_string(), serde_json::json!(edge_ids));
}

// py: classifier/pmi.py::_snake @ 6b30112d4490
pub fn _snake(name: &str) -> String {
    let mut out = String::with_capacity(name.len() + 8);
    let chars: Vec<char> = name.chars().collect();
    for (i, &c) in chars.iter().enumerate() {
        if i > 0
            && c.is_ascii_uppercase()
            && (chars[i - 1].is_ascii_lowercase() || chars[i - 1].is_ascii_digit())
        {
            out.push('_');
        }
        out.push(c.to_ascii_lowercase());
    }
    let mut collapsed = String::with_capacity(out.len());
    let mut prev_us = false;
    for c in out.chars() {
        if c == '_' {
            if !prev_us {
                collapsed.push('_');
            }
            prev_us = true;
        } else {
            collapsed.push(c);
            prev_us = false;
        }
    }
    collapsed
}

// py: classifier/pmi.py::_enum @ f1991a08d3a3
pub fn _enum(prefix: &str, value: i32, raw: bool) -> Option<String> {
    let name = xcaf_dimtol_enum_name(prefix, value)?;
    if name == "None" {
        return None;
    }
    if raw {
        Some(name.to_string())
    } else {
        Some(_snake(name))
    }
}

// py: classifier/pmi.py::_sequence @ 30b0b3230344
pub fn _sequence(seq: &TDF_LabelSequence) -> Vec<TDF_Label> {
    let mut out = Vec::new();
    for index in 1..=seq.Length() {
        if let Ok(lbl) = seq.Value(index) {
            out.push(lbl);
        }
    }
    out
}

// py: classifier/pmi.py::_hstring @ 72beea192845
pub fn _hstring(value: Option<String>) -> Option<String> {
    let raw = match value {
        Some(v) => v,
        None => return None,
    };
    let text: String = raw;
    Some(text)
}

// py: classifier/pmi.py::_rounded @ ea6c18010ff4
pub fn _rounded(value: Option<f64>) -> Option<f64> {
    value.map(|v| py_round(v, 9) + 0.0)
}

fn gt_enum_name(raw: Option<&str>) -> Option<&'static str> {
    match raw? {
        "Angularity" => Some("angularity"),
        "CircularRunout" => Some("circular_runout"),
        "CircularityOrRoundness" => Some("circularity"),
        "Coaxiality" => Some("coaxiality"),
        "Concentricity" => Some("concentricity"),
        "Cylindricity" => Some("cylindricity"),
        "Flatness" => Some("flatness"),
        "Parallelism" => Some("parallelism"),
        "Perpendicularity" => Some("perpendicularity"),
        "Position" => Some("position"),
        "ProfileOfLine" => Some("profile_of_line"),
        "ProfileOfSurface" => Some("profile_of_surface"),
        "Straightness" => Some("straightness"),
        "Symmetry" => Some("symmetry"),
        "TotalRunout" => Some("total_runout"),
        _ => None,
    }
}

// py: classifier/pmi.py::_read_xcaf @ 38339d0d10e4
pub fn _read_xcaf(path: &Path, gdt: bool) -> Result<_XcafRead, String> {
    _read_xcaf_with_bytes(path, None, gdt)
}

/// Pure-Rust STEP/XCAF topology & entity-ID reader backed by `solidcore-step` (`face_origin` +
/// `edge_origin`). Reads directly from in-memory `data` when provided so virtual/in-memory STEP
/// uploads resolve AP242 PMI onto exact B-Rep `face:<idx>` / `edge:<idx>` refs without disk I/O.
pub fn _read_xcaf_with_bytes(
    path: &Path,
    data: Option<&[u8]>,
    gdt: bool,
) -> Result<_XcafRead, String> {
    let mut reader = STEPCAFControl_Reader::new();
    reader.SetGDTMode(gdt);
    reader.SetNameMode(false);
    reader.SetColorMode(false);
    reader.SetLayerMode(false);
    reader.SetPropsMode(false);
    let read_status = match data.filter(|b| !b.is_empty()) {
        Some(bytes) => reader.ReadBytes(bytes).map_err(|e| e.to_string())?,
        None => reader
            .ReadFile(&path.to_string_lossy())
            .map_err(|e| e.to_string())?,
    };
    if read_status != IFSelect_RetDone {
        return Err("STEPCAFControl_Reader could not read the file".to_string());
    }
    let mut document = TDocStd_Document::new("XmlXCAF").map_err(|e| e.to_string())?;
    let mut app = XCAFApp_Application::GetApplication().map_err(|e| e.to_string())?;
    app.InitDocument(&mut document).map_err(|e| e.to_string())?;
    let ok = reader.Transfer(&mut document).map_err(|e| e.to_string())?;
    if !ok {
        return Err("STEPCAFControl_Reader could not transfer the file".to_string());
    }
    let main_lbl = document.Main().map_err(|e| e.to_string())?;
    let shape_tool = XCAFDoc_DocumentTool::ShapeTool(&main_lbl).map_err(|e| e.to_string())?;
    let dimtol_tool = XCAFDoc_DocumentTool::DimTolTool(&main_lbl).map_err(|e| e.to_string())?;
    let whole = shape_tool.GetOneShape().map_err(|e| e.to_string())?;
    let (shape, ignored) = part_shape(whole.clone());
    let topology =
        _TopologyIndex::__init__(shape.clone(), if ignored > 0 { Some(&whole) } else { None });

    if !gdt {
        return Ok(_XcafRead {
            topology,
            dimensions: Vec::new(),
            geometric_tolerances: Vec::new(),
            datums: Vec::new(),
            reader: RefCell::new(reader),
            _document: document,
            _shape: shape,
            entity_by_label: RefCell::new(HashMap::new()),
            warnings: Vec::new(),
        });
    }

    let ref_shapes = |label: &TDF_Label| -> (Vec<String>, Vec<String>, i64) {
        let mut first = TDF_LabelSequence::new();
        let mut second = TDF_LabelSequence::new();
        let _ = dimtol_tool.GetRefShapeLabel_pair(label, &mut first, &mut second);
        let mut refs_first: Vec<String> = Vec::new();
        let mut refs_second: Vec<String> = Vec::new();
        let mut missing: i64 = 0;
        for sl in _sequence(&first) {
            let sh = shape_tool.GetShape(&sl).ok();
            let (refs, lost) = topology.refs(sh.as_ref());
            refs_first.extend(refs);
            missing += lost;
        }
        for sl in _sequence(&second) {
            let sh = shape_tool.GetShape(&sl).ok();
            let (refs, lost) = topology.refs(sh.as_ref());
            refs_second.extend(refs);
            missing += lost;
        }
        (
            _sorted_refs(&refs_first),
            _sorted_refs(&refs_second),
            missing,
        )
    };

    let loose_detail = |item: &mut JsonMap<String, Value>, hits_before: usize| {
        if topology.loose_hits.get() > hits_before {
            item.insert(
                "_detail".to_string(),
                Value::String(LOOSE_GEOMETRY.to_string()),
            );
        }
    };

    let mut dimensions: Vec<JsonMap<String, Value>> = Vec::new();
    let mut labels = TDF_LabelSequence::new();
    let _ = dimtol_tool.GetDimensionLabels(&mut labels);
    let mut number: usize = 0;
    for label in _sequence(&labels) {
        let Ok(Some(dimension)) = XCAFDoc_Dimension::Set_GetObject(&label) else {
            continue;
        };
        if let Some(dt) = _enum("DimensionType", dimension.GetType(), false) {
            if _PRESENTATION_DIMENSION_TYPES.contains(&dt.as_str()) {
                continue;
            }
        }
        let hits = topology.loose_hits.get();
        let (first, second, missing) = ref_shapes(&label);
        let mut item = _semantic_dimension(&dimension);
        loose_detail(&mut item, hits);
        number += 1;
        item.insert("id".to_string(), Value::String(format!("dim:{number}")));
        if !second.is_empty() {
            item.insert("first_refs".to_string(), serde_json::json!(first));
            item.insert("second_refs".to_string(), serde_json::json!(second));
        }
        item.insert("unmapped_ref_count".to_string(), Value::from(missing));
        let mut combined = first;
        combined.extend(second);
        _with_ids(&mut item, &combined);
        dimensions.push(item);
    }

    let mut warnings: Vec<String> = Vec::new();
    let mut geometric_tolerances: Vec<JsonMap<String, Value>> = Vec::new();
    let mut tolerance_labels = TDF_LabelSequence::new();
    let _ = dimtol_tool.GetGeomToleranceLabels(&mut tolerance_labels);
    let mut objects = XCAFDimTolObjects_GeomToleranceObjectSequence::new();
    let mut d_seq = XCAFDimTolObjects_DatumObjectSequence::new();
    let mut td_map = XCAFDimTolObjects_DataMapOfToleranceDatum::new();
    if let Ok(tool) = XCAFDimTolObjects_Tool::new(&document) {
        let _ = tool.GetGeomTolerances(&mut objects, &mut d_seq, &mut td_map);
    }
    let tolerance_label_list = _sequence(&tolerance_labels);
    let mut tolerance_objects: Vec<Option<XCAFDimTolObjects_GeomToleranceObject>> = Vec::new();
    for idx in 1..=objects.Length() {
        tolerance_objects.push(objects.Value(idx).ok());
    }
    if tolerance_objects.len() != tolerance_label_list.len() {
        warnings.push("geometric_tolerance_objects_do_not_match_labels".to_string());
        tolerance_objects.clear();
        for _ in 0..tolerance_label_list.len() {
            tolerance_objects.push(None);
        }
    }
    for (offset, (label, tol_opt)) in tolerance_label_list
        .iter()
        .zip(tolerance_objects.iter())
        .enumerate()
    {
        let number = offset + 1;
        let hits = topology.loose_hits.get();
        let (first, second, missing) = ref_shapes(label);
        let mut item = match tol_opt {
            Some(tol) => _semantic_tolerance(tol),
            None => {
                let mut m = JsonMap::new();
                m.insert("type".to_string(), Value::Null);
                m.insert("value".to_string(), Value::Null);
                m
            }
        };
        loose_detail(&mut item, hits);
        item.insert("id".to_string(), Value::String(format!("gt:{number}")));
        let mut datums: Vec<JsonMap<String, Value>> = Vec::new();
        let mut datum_labels = TDF_LabelSequence::new();
        let _ = dimtol_tool.GetDatumWithObjectOfTolerLabels(label, &mut datum_labels);
        for datum_label in _sequence(&datum_labels) {
            let dobj = XCAFDoc_Datum::Set_GetObject(&datum_label).ok().flatten();
            datums.push(_semantic_datum_ref(dobj.as_ref()));
        }
        datums.sort_by(|a, b| {
            let pa = a.get("position").and_then(Value::as_i64).unwrap_or(99);
            let pb = b.get("position").and_then(Value::as_i64).unwrap_or(99);
            let na = a.get("name").and_then(Value::as_str).unwrap_or("");
            let nb = b.get("name").and_then(Value::as_str).unwrap_or("");
            (pa, na).cmp(&(pb, nb))
        });
        item.insert(
            "datums".to_string(),
            Value::Array(datums.into_iter().map(Value::Object).collect()),
        );
        item.insert("unmapped_ref_count".to_string(), Value::from(missing));
        let mut combined = first;
        combined.extend(second);
        _with_ids(&mut item, &combined);
        geometric_tolerances.push(item);
    }

    let mut datums_out: Vec<JsonMap<String, Value>> = Vec::new();
    let mut datum_labels = TDF_LabelSequence::new();
    let _ = dimtol_tool.GetDatumLabels(&mut datum_labels);
    let mut seen: BTreeSet<(Option<String>, Vec<String>)> = BTreeSet::new();
    let mut by_name: HashMap<String, usize> = HashMap::new();
    for label in _sequence(&datum_labels) {
        let datum = XCAFDoc_Datum::Set_GetObject(&label).ok().flatten();
        let hits = topology.loose_hits.get();
        let (first, second, missing) = ref_shapes(&label);
        let mut combined = first;
        combined.extend(second);
        let refs = _sorted_refs(&combined);
        let name = datum
            .as_ref()
            .and_then(|d| _hstring(d.GetName().ok().flatten()));
        let key = (name.clone(), refs.clone());
        if !seen.insert(key) {
            continue;
        }
        if let Some(ref n) = name {
            if !n.is_empty() {
                if let Some(&idx) = by_name.get(n) {
                    let known = &mut datums_out[idx];
                    let prev_miss = known
                        .get("unmapped_ref_count")
                        .and_then(Value::as_i64)
                        .unwrap_or(0);
                    known.insert(
                        "unmapped_ref_count".to_string(),
                        Value::from(prev_miss + missing),
                    );
                    let mut merged: Vec<String> = known
                        .get("refs")
                        .and_then(Value::as_array)
                        .map(|a| {
                            a.iter()
                                .filter_map(|v| v.as_str().map(str::to_string))
                                .collect()
                        })
                        .unwrap_or_default();
                    merged.extend(refs);
                    _with_ids(known, &merged);
                    continue;
                }
            }
        }
        let mut item = JsonMap::new();
        item.insert(
            "name".to_string(),
            name.clone().map(Value::String).unwrap_or(Value::Null),
        );
        item.insert(
            "modifiers".to_string(),
            serde_json::json!(_datum_modifiers(datum.as_ref())),
        );
        item.insert("source".to_string(), Value::String("semantic".to_string()));
        item.insert("unmapped_ref_count".to_string(), Value::from(missing));
        loose_detail(&mut item, hits);
        _with_ids(&mut item, &refs);
        let idx = datums_out.len();
        datums_out.push(item);
        if let Some(n) = name.filter(|s| !s.is_empty()) {
            by_name.insert(n, idx);
        }
    }
    for (offset, item) in datums_out.iter_mut().enumerate() {
        let number = offset + 1;
        item.insert("id".to_string(), Value::String(format!("datum:{number}")));
    }

    Ok(_XcafRead {
        topology,
        dimensions,
        geometric_tolerances,
        datums: datums_out,
        reader: RefCell::new(reader),
        _document: document,
        _shape: shape,
        entity_by_label: RefCell::new(HashMap::new()),
        warnings,
    })
}

// py: classifier/pmi.py::_semantic_dimension @ 8421a132b4e4
pub fn _semantic_dimension(
    dimension: &XCAFDimTolObjects_DimensionObject,
) -> JsonMap<String, Value> {
    let type_name = _enum("DimensionType", dimension.GetType(), false);
    let kind = match type_name.as_deref() {
        Some(t) if t.starts_with("size") => "size",
        Some(t) if t.starts_with("location") => "location",
        _ => "other",
    };
    let angular = matches!(
        type_name.as_deref(),
        Some("size_angular" | "location_angular")
    );
    let has_value = dimension.HasValues();
    let qualifier = if dimension.HasQualifier() {
        _enum("DimensionQualifier", dimension.GetQualifier(), false)
    } else {
        None
    };
    let modifiers: Vec<Value> = dimension
        .GetModifiers()
        .into_iter()
        .map(|v| {
            _enum("DimensionModif", v, false)
                .map(Value::String)
                .unwrap_or(Value::Null)
        })
        .collect();
    let mut item = JsonMap::new();
    item.insert("source".to_string(), Value::String("semantic".to_string()));
    item.insert(
        "type".to_string(),
        type_name.map(Value::String).unwrap_or(Value::Null),
    );
    item.insert("kind".to_string(), Value::String(kind.to_string()));
    item.insert(
        "value".to_string(),
        if has_value {
            _rounded(Some(dimension.GetValue()))
                .map(Value::from)
                .unwrap_or(Value::Null)
        } else {
            Value::Null
        },
    );
    item.insert(
        "unit".to_string(),
        Value::String(if angular { "deg" } else { "mm" }.to_string()),
    );
    item.insert("upper_deviation".to_string(), Value::Null);
    item.insert("lower_deviation".to_string(), Value::Null);
    item.insert("limits".to_string(), Value::Null);
    item.insert("fit".to_string(), Value::Null);
    item.insert(
        "qualifier".to_string(),
        qualifier.map(Value::String).unwrap_or(Value::Null),
    );
    item.insert("modifiers".to_string(), Value::Array(modifiers));
    if dimension.IsDimWithPlusMinusTolerance() {
        item.insert(
            "upper_deviation".to_string(),
            _rounded(Some(dimension.GetUpperTolValue()))
                .map(Value::from)
                .unwrap_or(Value::Null),
        );
        item.insert(
            "lower_deviation".to_string(),
            _rounded(Some(-dimension.GetLowerTolValue().abs()))
                .map(Value::from)
                .unwrap_or(Value::Null),
        );
    }
    if dimension.IsDimWithRange() {
        item.insert(
            "limits".to_string(),
            serde_json::json!({
                "lower": _rounded(Some(dimension.GetLowerBound())),
                "upper": _rounded(Some(dimension.GetUpperBound())),
            }),
        );
    }
    if dimension.IsDimWithClassOfTolerance() {
        let (ok, is_hole, variance, grade) = dimension.GetClassOfTolerance();
        if ok {
            let var_s = _enum("DimensionFormVariance", variance, true);
            let gr_s = _enum("DimensionGrade", grade, true);
            item.insert(
                "fit".to_string(),
                Value::Object(_fit(is_hole, var_s.as_deref(), gr_s.as_deref())),
            );
        }
    }
    item
}

// py: classifier/pmi.py::_fit @ ac1fde04a62b
pub fn _fit(is_hole: bool, variance: Option<&str>, grade: Option<&str>) -> JsonMap<String, Value> {
    let letters_raw = variance.unwrap_or("");
    let letters = if is_hole {
        letters_raw.to_uppercase()
    } else {
        letters_raw.to_lowercase()
    };
    let number = grade
        .unwrap_or("")
        .strip_prefix("IT")
        .unwrap_or(grade.unwrap_or(""));
    let code = if !letters.is_empty() && !number.is_empty() {
        Some(format!("{letters}{number}"))
    } else {
        None
    };
    let mut out = JsonMap::new();
    out.insert("hole".to_string(), Value::Bool(is_hole));
    out.insert(
        "deviation".to_string(),
        if letters.is_empty() {
            Value::Null
        } else {
            Value::String(letters)
        },
    );
    out.insert(
        "grade".to_string(),
        grade
            .map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    out.insert(
        "code".to_string(),
        code.map(Value::String).unwrap_or(Value::Null),
    );
    out
}

// py: classifier/pmi.py::_semantic_tolerance @ 57b05ba05b6a
pub fn _semantic_tolerance(
    tolerance: &XCAFDimTolObjects_GeomToleranceObject,
) -> JsonMap<String, Value> {
    let zone_value = tolerance.GetValueOfZoneModifier();
    let max_value = tolerance.GetMaxValueModifier();
    let raw_gt = _enum("GeomToleranceType", tolerance.GetType(), true);
    let gt_type = gt_enum_name(raw_gt.as_deref());
    let modifiers: Vec<Value> = tolerance
        .GetModifiers()
        .into_iter()
        .map(|v| {
            _enum("GeomToleranceModif", v, false)
                .map(Value::String)
                .unwrap_or(Value::Null)
        })
        .collect();
    let mut out = JsonMap::new();
    out.insert("source".to_string(), Value::String("semantic".to_string()));
    out.insert(
        "type".to_string(),
        gt_type
            .map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    out.insert(
        "value".to_string(),
        _rounded(Some(tolerance.GetValue()))
            .map(Value::from)
            .unwrap_or(Value::Null),
    );
    out.insert("unit".to_string(), Value::String("mm".to_string()));
    out.insert(
        "zone_shape".to_string(),
        _enum("GeomToleranceTypeValue", tolerance.GetTypeOfValue(), false)
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    out.insert(
        "material_modifier".to_string(),
        _enum(
            "GeomToleranceMatReqModif",
            tolerance.GetMaterialRequirementModifier(),
            true,
        )
        .map(Value::String)
        .unwrap_or(Value::Null),
    );
    out.insert(
        "zone_modifier".to_string(),
        _enum("GeomToleranceZoneModif", tolerance.GetZoneModifier(), false)
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    out.insert(
        "zone_modifier_value".to_string(),
        if zone_value > 0.0 {
            _rounded(Some(zone_value))
                .map(Value::from)
                .unwrap_or(Value::Null)
        } else {
            Value::Null
        },
    );
    out.insert(
        "max_value".to_string(),
        if max_value > 0.0 {
            _rounded(Some(max_value))
                .map(Value::from)
                .unwrap_or(Value::Null)
        } else {
            Value::Null
        },
    );
    out.insert("modifiers".to_string(), Value::Array(modifiers));
    out
}

// py: classifier/pmi.py::_datum_modifiers @ bb5c57934cd3
pub fn _datum_modifiers(datum: Option<&XCAFDimTolObjects_DatumObject>) -> Vec<Option<String>> {
    let Some(datum) = datum else {
        return Vec::new();
    };
    datum
        .GetModifiers()
        .into_iter()
        .map(|v| _enum("DatumSingleModif", v, false))
        .collect()
}

// py: classifier/pmi.py::_semantic_datum_ref @ 5aaf1f01688a
pub fn _semantic_datum_ref(
    datum: Option<&XCAFDimTolObjects_DatumObject>,
) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    let Some(datum) = datum else {
        out.insert("name".to_string(), Value::Null);
        out.insert("position".to_string(), Value::Null);
        out.insert("modifiers".to_string(), Value::Array(Vec::new()));
        return out;
    };
    let position = datum.GetPosition();
    let name = _hstring(datum.GetName().ok().flatten());
    out.insert(
        "name".to_string(),
        name.map(Value::String).unwrap_or(Value::Null),
    );
    out.insert(
        "position".to_string(),
        if position != 0 {
            Value::from(position)
        } else {
            Value::Null
        },
    );
    out.insert(
        "modifiers".to_string(),
        serde_json::json!(_datum_modifiers(Some(datum))),
    );
    out
}

// py: classifier/pmi.py::_entity_ref_lookup @ cd6a322b4c49
pub fn _entity_ref_lookup(xcaf: &_XcafRead, entity_id: i64) -> (Vec<String>, i64) {
    let mut reader_ref = xcaf.reader.borrow_mut();
    let step_reader = reader_ref.Reader();
    {
        let mut by_label = xcaf.entity_by_label.borrow_mut();
        if by_label.is_empty() {
            let nb = transferbrep::ModelNbEntities(&step_reader);
            for number in 1..=nb {
                let ident = transferbrep::EntityIdentLabel(&step_reader, number);
                by_label.insert(ident as i64, number);
            }
        }
    }
    let entity_num = xcaf.entity_by_label.borrow().get(&entity_id).copied();
    let Some(num) = entity_num else {
        return (Vec::new(), 1);
    };
    let shape = transferbrep::ShapeResult(&step_reader, num).ok().flatten();
    xcaf.topology.refs(shape.as_ref())
}

// py: classifier/pmi.py::_refs_in @ 6879af18f712
pub fn _refs_in(value: &StepVal) -> Vec<i64> {
    match value {
        StepVal::Ref(r) => vec![*r],
        StepVal::Typed(_, params) => params.iter().flat_map(_refs_in).collect(),
        StepVal::List(items) => items.iter().flat_map(_refs_in).collect(),
        _ => Vec::new(),
    }
}

// py: classifier/pmi.py::_is_own_aspect @ b94f71a05dce
pub fn _is_own_aspect(step: &StepText, entity_id: i64) -> bool {
    step.types
        .get(&entity_id)
        .map(|ts| ts.iter().any(|t| _WITH_DATUM_FEATURE.contains(&t.as_str())))
        .unwrap_or(false)
}

// py: classifier/pmi.py::_dimension_attributes @ 6d386fd11e03
pub fn _dimension_attributes(step: &StepText, entity_id: i64) -> (String, Vec<StepVal>) {
    let types = step.types.get(&entity_id).cloned().unwrap_or_default();
    if let Ok(parts) = step.parts(entity_id) {
        for (part_name, params) in parts {
            if _DIMENSION_TYPES.contains(&part_name.as_str())
                && !_WITH_DATUM_FEATURE.contains(&part_name.as_str())
                && !params.is_empty()
            {
                return (part_name, params);
            }
        }
    }
    let type_name = types
        .iter()
        .find(|n| _DIMENSION_TYPES.contains(&n.as_str()))
        .cloned()
        .unwrap_or_default();
    let params = step.params(entity_id, Some(&type_name));
    if _WITH_DATUM_FEATURE.contains(&type_name.as_str()) {
        let base = if type_name.contains("SIZE") {
            "DIMENSIONAL_SIZE"
        } else {
            "DIMENSIONAL_LOCATION"
        };
        let sliced = if params.len() > _SHAPE_ASPECT_ATTRIBUTES {
            params[_SHAPE_ASPECT_ATTRIBUTES..].to_vec()
        } else {
            Vec::new()
        };
        return (base.to_string(), sliced);
    }
    (type_name, params)
}

// py: classifier/pmi.py::_derived_from @ 5598eb01e717
pub fn _derived_from(step: &StepText, aspect: i64) -> Vec<i64> {
    let mut sources: Vec<i64> = Vec::new();
    for relation in step.referrers(&["SHAPE_ASPECT_DERIVING_RELATIONSHIP"], 2, aspect) {
        let params = step.params(relation, None);
        if let Some(rid) = params.get(3).and_then(StepVal::as_ref_id) {
            sources.push(rid);
        }
    }
    sources
}

// py: classifier/pmi.py::_aspect_items @ 205bb2e8c1f6
pub fn _aspect_items(step: &StepText, aspect: i64, seen: &mut BTreeSet<i64>) -> Vec<i64> {
    if !seen.insert(aspect) {
        return Vec::new();
    }
    let mut items: Vec<i64> = Vec::new();
    let dimension_type = step
        .types
        .get(&aspect)
        .and_then(|ts| ts.iter().find(|n| _DIMENSION_TYPES.contains(&n.as_str())))
        .cloned();
    if let Some(dim_type) = dimension_type {
        if !_is_own_aspect(step, aspect) {
            let (_, params) = _dimension_attributes(step, aspect);
            let targets: &[StepVal] = if dim_type.contains("SIZE") {
                &params[..params.len().min(1)]
            } else if params.len() > 2 {
                &params[2..params.len().min(4)]
            } else {
                &[]
            };
            for target in targets {
                if let Some(rid) = target.as_ref_id() {
                    items.extend(_aspect_items(step, rid, seen));
                }
            }
            return items;
        }
    }
    for source in _derived_from(step, aspect) {
        items.extend(_aspect_items(step, source, seen));
    }
    if !items.is_empty() {
        return items;
    }
    for usage in step.referrers(_GISU, 2, aspect) {
        let params = step.params(usage, None);
        if let Some(p4) = params.get(4) {
            items.extend(_refs_in(p4));
        }
    }
    if !items.is_empty() {
        return items;
    }
    if step
        .types
        .get(&aspect)
        .map(|ts| ts.iter().any(|t| t == "PLACED_DATUM_TARGET_FEATURE"))
        .unwrap_or(false)
    {
        items = _datum_target_point(step, aspect);
        if !items.is_empty() {
            return items;
        }
    }
    for relation in step.referrers(_ASPECT_RELATIONSHIPS, 2, aspect) {
        let params = step.params(relation, None);
        if let Some(rid) = params.get(3).and_then(StepVal::as_ref_id) {
            items.extend(_aspect_items(step, rid, seen));
        }
    }
    if !items.is_empty() {
        return items;
    }
    for relation in step.referrers(_ASPECT_RELATIONSHIPS, 3, aspect) {
        let params = step.params(relation, None);
        if let Some(rid) = params.get(2).and_then(StepVal::as_ref_id) {
            items.extend(_aspect_items(step, rid, seen));
        }
    }
    items
}

// py: classifier/pmi.py::_text_pass @ 7bceb38e95b3
pub fn _text_pass(step: &StepText, surface_texture_only: bool) -> _TextItems {
    let mut items = _TextItems::default();
    if !surface_texture_only {
        let dim_set: BTreeSet<&str> = _DIMENSION_TYPES.iter().copied().collect();
        for entity_id in step.ids_of(&dim_set) {
            items.dimensions.push(_text_dimension(step, entity_id));
        }
        let mut gt_set: BTreeSet<&str> = _GT_TYPES.iter().map(|&(k, _)| k).collect();
        gt_set.insert("GEOMETRIC_TOLERANCE");
        for entity_id in step.ids_of(&gt_set) {
            items
                .geometric_tolerances
                .push(_text_tolerance(step, entity_id));
        }
        let datum_set: BTreeSet<&str> = _DATUM_TYPES.iter().copied().collect();
        for entity_id in step.ids_of(&datum_set) {
            items.datums.push(_text_datum(step, entity_id));
        }
    }
    let sf_set: BTreeSet<&str> = _SURFACE_TEXTURE_TYPES.iter().copied().collect();
    for entity_id in step.ids_of(&sf_set) {
        items
            .surface_finish
            .push(_text_surface_texture(step, entity_id));
    }
    items
}

// py: classifier/pmi.py::_text_dimension @ 7da4f76f120c
pub fn _text_dimension(step: &StepText, entity_id: i64) -> JsonMap<String, Value> {
    let (type_name, params) = _dimension_attributes(step, entity_id);
    let mut aspects_first: Vec<i64> = Vec::new();
    let mut aspects_second: Vec<i64> = Vec::new();
    let (kind, dimension_type) = if type_name.contains("SIZE") {
        let name = params.get(1).and_then(StepVal::as_str).unwrap_or("");
        let dt = if type_name == "ANGULAR_SIZE" {
            "size_angular".to_string()
        } else {
            format!("size_{}", _snake_words(name))
        };
        if let Some(rid) = params.first().and_then(StepVal::as_ref_id) {
            aspects_first.push(rid);
        }
        ("size", dt)
    } else {
        let name = params.first().and_then(StepVal::as_str).unwrap_or("");
        let dt = if type_name == "ANGULAR_LOCATION" {
            "location_angular".to_string()
        } else {
            format!("location_{}", _snake_words(name))
        };
        if params.len() > 3 {
            if let Some(rid) = params[2].as_ref_id() {
                aspects_first.push(rid);
            }
            if let Some(rid) = params[3].as_ref_id() {
                aspects_second.push(rid);
            }
        }
        ("location", dt)
    };
    let mut item = JsonMap::new();
    item.insert(
        "source".to_string(),
        Value::String("text_fallback".to_string()),
    );
    item.insert("entity".to_string(), Value::String(format!("#{entity_id}")));
    item.insert(
        "unit".to_string(),
        Value::String(
            if dimension_type.contains("angular") {
                "deg"
            } else {
                "mm"
            }
            .to_string(),
        ),
    );
    item.insert("type".to_string(), Value::String(dimension_type));
    item.insert("kind".to_string(), Value::String(kind.to_string()));
    item.insert("value".to_string(), Value::Null);
    item.insert("upper_deviation".to_string(), Value::Null);
    item.insert("lower_deviation".to_string(), Value::Null);
    item.insert("limits".to_string(), Value::Null);
    item.insert("fit".to_string(), Value::Null);
    item.insert("qualifier".to_string(), Value::Null);
    item.insert("modifiers".to_string(), Value::Array(Vec::new()));

    for representation in
        step.referrers(&["DIMENSIONAL_CHARACTERISTIC_REPRESENTATION"], 0, entity_id)
    {
        let rep_params = step.params(representation, None);
        if let Some(rid) = rep_params.get(1).and_then(StepVal::as_ref_id) {
            _text_dimension_values(step, rid, &mut item);
        }
    }
    for tolerance in step.referrers(&["PLUS_MINUS_TOLERANCE"], 1, entity_id) {
        let tol_params = step.params(tolerance, None);
        if let Some(rid) = tol_params.first().and_then(StepVal::as_ref_id) {
            _text_tolerance_range(step, rid, &mut item);
        }
    }
    item.insert(
        "_aspects".to_string(),
        serde_json::json!([aspects_first, aspects_second]),
    );
    item
}

// py: classifier/pmi.py::_snake_words @ 127d4983c25f
pub fn _snake_words(text: &str) -> String {
    let lowered = text.trim().to_lowercase();
    let replaced = snake_words_re().replace_all(&lowered, "_");
    let stripped = replaced.trim_matches('_');
    if stripped.is_empty() {
        "unnamed".to_string()
    } else {
        stripped.to_string()
    }
}
