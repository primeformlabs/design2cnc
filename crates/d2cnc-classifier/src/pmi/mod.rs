//! Read product manufacturing information (PMI) from a STEP file.

use std::cell::{Cell, RefCell};
use std::collections::{BTreeMap, HashMap};

use sc_occ::Bnd::Bnd_Box;
use sc_occ::STEPCAFControl::STEPCAFControl_Reader;
use sc_occ::TDocStd::TDocStd_Document;
use sc_occ::TopLoc::TopLoc_Location;
use sc_occ::TopTools::{TopTools_IndexedDataMapOfShapeListOfShape, TopTools_IndexedMapOfShape};
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{JsonMap, Value};

pub const PMI_VERSION: i64 = 1;
pub const LOOSE_GEOMETRY: &str = "loose_geometry";
pub const _GEOMETRY_DETAILS: [&str; 2] = ["supplemental_geometry", LOOSE_GEOMETRY];
pub const PMI_ALGORITHM: &str = "xcaf_gdt_semantic_with_part21_text_fallback/v2";
pub const POINT_ON_FACE_TOLERANCE_MM: f64 = 0.01;

pub const _SEMANTIC_TOKENS: &[&[u8]] = &[
    b"TOLERANCE",
    b"DIMENSIONAL_",
    b"ANGULAR_SIZE",
    b"ANGULAR_LOCATION",
    b"DATUM",
    b"LIMITS_AND_FITS",
    b"SURFACE_TEXTURE",
];
pub const _GRAPHIC_TOKENS: &[&[u8]] = &[b"ANNOTATION_", b"DRAUGHTING_CALLOUT", b"DRAUGHTING_MODEL"];

pub const _GT_TYPES: &[(&str, &str)] = &[
    ("FLATNESS_TOLERANCE", "flatness"),
    ("STRAIGHTNESS_TOLERANCE", "straightness"),
    ("ROUNDNESS_TOLERANCE", "circularity"),
    ("CYLINDRICITY_TOLERANCE", "cylindricity"),
    ("PERPENDICULARITY_TOLERANCE", "perpendicularity"),
    ("PARALLELISM_TOLERANCE", "parallelism"),
    ("ANGULARITY_TOLERANCE", "angularity"),
    ("POSITION_TOLERANCE", "position"),
    ("CONCENTRICITY_TOLERANCE", "concentricity"),
    ("COAXIALITY_TOLERANCE", "coaxiality"),
    ("SYMMETRY_TOLERANCE", "symmetry"),
    ("CIRCULAR_RUNOUT_TOLERANCE", "circular_runout"),
    ("TOTAL_RUNOUT_TOLERANCE", "total_runout"),
    ("LINE_PROFILE_TOLERANCE", "profile_of_line"),
    ("SURFACE_PROFILE_TOLERANCE", "profile_of_surface"),
];

pub const _DIMENSION_TYPES: &[&str] = &[
    "DIMENSIONAL_SIZE",
    "DIMENSIONAL_SIZE_WITH_PATH",
    "DIMENSIONAL_SIZE_WITH_DATUM_FEATURE",
    "ANGULAR_SIZE",
    "DIMENSIONAL_LOCATION",
    "DIMENSIONAL_LOCATION_WITH_PATH",
    "DIMENSIONAL_LOCATION_WITH_DATUM_FEATURE",
    "ANGULAR_LOCATION",
    "DIRECTED_DIMENSIONAL_LOCATION",
];

pub const _DATUM_TYPES: &[&str] = &["DATUM"];
pub const _SURFACE_TEXTURE_TYPES: &[&str] = &["SURFACE_TEXTURE_REPRESENTATION"];
pub const _GRAPHIC_TYPES: &[&str] = &[
    "DRAUGHTING_CALLOUT",
    "ANNOTATION_CURVE_OCCURRENCE",
    "ANNOTATION_OCCURRENCE",
    "ANNOTATION_FILL_AREA_OCCURRENCE",
    "ANNOTATION_TEXT_OCCURRENCE",
    "ANNOTATION_SYMBOL_OCCURRENCE",
    "TESSELLATED_ANNOTATION_OCCURRENCE",
    "ANNOTATION_PLANE",
    "DRAUGHTING_MODEL",
    "ANNOTATION_PLACEHOLDER_OCCURRENCE",
];

pub const _PRESENTATION_DIMENSION_TYPES: &[&str] = &["dimension_presentation", "common_label"];
pub const _WITH_DATUM_FEATURE: &[&str] = &[
    "DIMENSIONAL_SIZE_WITH_DATUM_FEATURE",
    "DIMENSIONAL_LOCATION_WITH_DATUM_FEATURE",
];
pub const _SHAPE_ASPECT_ATTRIBUTES: usize = 4;

pub const _GISU: &[&str] = &[
    "GEOMETRIC_ITEM_SPECIFIC_USAGE",
    "ITEM_IDENTIFIED_REPRESENTATION_USAGE",
];
pub const _ASPECT_RELATIONSHIPS: &[&str] = &[
    "SHAPE_ASPECT_RELATIONSHIP",
    "SHAPE_ASPECT_DERIVING_RELATIONSHIP",
    "SHAPE_ASPECT_ASSOCIATIVITY",
    "FEATURE_FOR_DATUM_TARGET_RELATIONSHIP",
];

pub fn gt_type_lookup(name: &str) -> Option<&'static str> {
    _GT_TYPES.iter().find(|&&(k, _)| k == name).map(|&(_, v)| v)
}

#[derive(Debug, Clone, PartialEq)]
pub enum StepVal {
    Null,
    Star,
    Ref(i64),
    Enum(String),
    Int(i64),
    Float(f64),
    Str(String),
    List(Vec<StepVal>),
    Typed(String, Vec<StepVal>),
}

impl StepVal {
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            StepVal::Float(f) => Some(*f),
            StepVal::Int(i) => Some(*i as f64),
            _ => None,
        }
    }
    pub fn as_ref_id(&self) -> Option<i64> {
        match self {
            StepVal::Ref(r) => Some(*r),
            _ => None,
        }
    }
    pub fn as_str(&self) -> Option<&str> {
        match self {
            StepVal::Str(s) => Some(s.as_str()),
            _ => None,
        }
    }
    pub fn as_list(&self) -> Option<&[StepVal]> {
        match self {
            StepVal::List(v) => Some(v.as_slice()),
            _ => None,
        }
    }
}

pub type RecordPart = (String, Vec<StepVal>);

pub struct _Parser {
    pub text: String,
    pub pos: usize,
}

pub struct StepText {
    pub(crate) _bodies: BTreeMap<i64, String>,
    pub types: BTreeMap<i64, Vec<String>>,
    pub(crate) _parsed: RefCell<HashMap<i64, Vec<RecordPart>>>,
    pub(crate) _reverse: RefCell<HashMap<(String, usize), HashMap<i64, Vec<i64>>>>,
}

pub struct _TopologyIndex {
    pub(crate) _identity: TopLoc_Location,
    pub(crate) _shape: TopoDS_Shape,
    pub loose_hits: Cell<usize>,
    pub(crate) _vertex_faces: RefCell<
        Option<(
            TopTools_IndexedDataMapOfShapeListOfShape,
            TopTools_IndexedMapOfShape,
            HashMap<i32, i32>,
        )>,
    >,
    pub(crate) _face_boxes: RefCell<Option<Vec<(i32, Bnd_Box)>>>,
    pub face_map: TopTools_IndexedMapOfShape,
    pub plain_face_map: TopTools_IndexedMapOfShape,
    pub face_ids: HashMap<i32, i64>,
    pub plain_face_ids: HashMap<i32, i64>,
    pub face_count: i64,
    pub edge_map: TopTools_IndexedDataMapOfShapeListOfShape,
    pub plain_edge_map: TopTools_IndexedMapOfShape,
    pub plain_edge_ids: HashMap<i32, i64>,
    pub(crate) _loose: TopTools_IndexedMapOfShape,
}

pub struct _XcafRead {
    pub topology: _TopologyIndex,
    pub dimensions: Vec<JsonMap<String, Value>>,
    pub geometric_tolerances: Vec<JsonMap<String, Value>>,
    pub datums: Vec<JsonMap<String, Value>>,
    pub reader: RefCell<STEPCAFControl_Reader>,
    pub _document: TDocStd_Document,
    pub _shape: TopoDS_Shape,
    pub entity_by_label: RefCell<HashMap<i64, i32>>,
    pub warnings: Vec<String>,
}

#[derive(Debug, Default)]
pub struct _TextItems {
    pub dimensions: Vec<JsonMap<String, Value>>,
    pub geometric_tolerances: Vec<JsonMap<String, Value>>,
    pub datums: Vec<JsonMap<String, Value>>,
    pub surface_finish: Vec<JsonMap<String, Value>>,
}

pub mod part_01;
pub mod part_02;

pub use part_01::*;
pub use part_02::*;
