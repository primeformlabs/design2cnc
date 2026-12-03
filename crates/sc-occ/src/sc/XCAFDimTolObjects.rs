//! Pure-Rust `OCC.Core.XCAFDimTolObjects` (`Tool`, `GeomToleranceObjectSequence`,
//! `DatumObjectSequence`, `DataMapOfToleranceDatum`, `DimensionObject`,
//! `GeomToleranceObject`, `DatumObject`, `xcaf_dimtol_enum_name`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::TDF::XcafDocData;
use crate::sc::TDocStd::TDocStd_Document;
use std::sync::{Arc, Mutex};

pub struct XCAFDimTolObjects_Tool {
    data: Arc<Mutex<XcafDocData>>,
}

impl XCAFDimTolObjects_Tool {
    pub fn new(doc: &TDocStd_Document) -> OccResult<Self> {
        Ok(Self {
            data: Arc::clone(&doc.data),
        })
    }

    pub fn GetGeomTolerances(
        &self,
        gt_seq: &mut XCAFDimTolObjects_GeomToleranceObjectSequence,
        d_seq: &mut XCAFDimTolObjects_DatumObjectSequence,
        _map: &mut XCAFDimTolObjects_DataMapOfToleranceDatum,
    ) -> OccResult<()> {
        let guard = self.data.lock().unwrap_or_else(|e| e.into_inner());
        gt_seq.items = guard.geom_tols.iter().map(|g| g.obj.clone()).collect();
        d_seq.items = guard.datums.iter().map(|d| d.obj.clone()).collect();
        Ok(())
    }
}

#[derive(Debug, Clone, Default)]
pub struct XCAFDimTolObjects_GeomToleranceObjectSequence {
    pub(crate) items: Vec<XCAFDimTolObjects_GeomToleranceObject>,
}

impl XCAFDimTolObjects_GeomToleranceObjectSequence {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn Length(&self) -> i32 {
        self.items.len() as i32
    }

    pub fn Value(&self, idx: i32) -> OccResult<XCAFDimTolObjects_GeomToleranceObject> {
        let i = usize::try_from(idx - 1).map_err(|_| {
            OccError::Runtime(format!(
                "XCAFDimTolObjects_GeomToleranceObjectSequence::Value invalid idx {idx}"
            ))
        })?;
        self.items.get(i).cloned().ok_or_else(|| {
            OccError::Runtime(format!(
                "XCAFDimTolObjects_GeomToleranceObjectSequence::Value {idx} out of range"
            ))
        })
    }
}

#[derive(Debug, Clone, Default)]
pub struct XCAFDimTolObjects_DatumObjectSequence {
    pub(crate) items: Vec<XCAFDimTolObjects_DatumObject>,
}

impl XCAFDimTolObjects_DatumObjectSequence {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn Length(&self) -> i32 {
        self.items.len() as i32
    }
}

#[derive(Debug, Clone, Default)]
pub struct XCAFDimTolObjects_DataMapOfToleranceDatum;

impl XCAFDimTolObjects_DataMapOfToleranceDatum {
    pub fn new() -> Self {
        Self
    }
}

#[derive(Debug, Clone, Default)]
pub struct XCAFDimTolObjects_DimensionObject {
    pub(crate) value: f64,
    pub(crate) dim_type: i32,
    pub(crate) has_values: bool,
    pub(crate) has_qualifier: bool,
    pub(crate) qualifier: i32,
    pub(crate) is_pm: bool,
    pub(crate) upper_tol: f64,
    pub(crate) lower_tol: f64,
    pub(crate) is_range: bool,
    pub(crate) lower_bound: f64,
    pub(crate) upper_bound: f64,
    pub(crate) is_class: bool,
    pub(crate) class_is_hole: bool,
    pub(crate) class_var: i32,
    pub(crate) class_grade: i32,
    pub(crate) modifiers: Vec<i32>,
}

impl XCAFDimTolObjects_DimensionObject {
    pub fn GetValue(&self) -> f64 {
        self.value
    }
    pub fn GetType(&self) -> i32 {
        self.dim_type
    }
    pub fn HasValues(&self) -> bool {
        self.has_values
    }
    pub fn HasQualifier(&self) -> bool {
        self.has_qualifier
    }
    pub fn GetQualifier(&self) -> i32 {
        self.qualifier
    }
    pub fn IsDimWithPlusMinusTolerance(&self) -> bool {
        self.is_pm
    }
    pub fn GetUpperTolValue(&self) -> f64 {
        self.upper_tol
    }
    pub fn GetLowerTolValue(&self) -> f64 {
        self.lower_tol
    }
    pub fn IsDimWithRange(&self) -> bool {
        self.is_range
    }
    pub fn GetLowerBound(&self) -> f64 {
        self.lower_bound
    }
    pub fn GetUpperBound(&self) -> f64 {
        self.upper_bound
    }
    pub fn IsDimWithClassOfTolerance(&self) -> bool {
        self.is_class
    }
    pub fn GetClassOfTolerance(&self) -> (bool, bool, i32, i32) {
        (
            self.is_class,
            self.class_is_hole,
            self.class_var,
            self.class_grade,
        )
    }
    pub fn GetModifiers(&self) -> Vec<i32> {
        self.modifiers.clone()
    }
    pub fn try_GetModifiers(&self) -> OccResult<Vec<i32>> {
        Ok(self.modifiers.clone())
    }
}

#[derive(Debug, Clone, Default)]
pub struct XCAFDimTolObjects_GeomToleranceObject {
    pub(crate) value: f64,
    pub(crate) tol_type: i32,
    pub(crate) type_of_value: i32,
    pub(crate) mat_req: i32,
    pub(crate) zone_modif: i32,
    pub(crate) zone_val: f64,
    pub(crate) max_val: f64,
    pub(crate) modifiers: Vec<i32>,
}

impl XCAFDimTolObjects_GeomToleranceObject {
    pub fn GetValue(&self) -> f64 {
        self.value
    }
    pub fn GetType(&self) -> i32 {
        self.tol_type
    }
    pub fn GetTypeOfValue(&self) -> i32 {
        self.type_of_value
    }
    pub fn GetMaterialRequirementModifier(&self) -> i32 {
        self.mat_req
    }
    pub fn GetZoneModifier(&self) -> i32 {
        self.zone_modif
    }
    pub fn GetValueOfZoneModifier(&self) -> f64 {
        self.zone_val
    }
    pub fn GetMaxValueModifier(&self) -> f64 {
        self.max_val
    }
    pub fn GetModifiers(&self) -> Vec<i32> {
        self.modifiers.clone()
    }
    pub fn try_GetModifiers(&self) -> OccResult<Vec<i32>> {
        Ok(self.modifiers.clone())
    }
}

#[derive(Debug, Clone, Default)]
pub struct XCAFDimTolObjects_DatumObject {
    pub(crate) name: Option<String>,
    pub(crate) position: i32,
    pub(crate) modifiers: Vec<i32>,
}

impl XCAFDimTolObjects_DatumObject {
    pub fn GetName(&self) -> OccResult<Option<String>> {
        Ok(self.name.clone())
    }
    pub fn GetPosition(&self) -> i32 {
        self.position
    }
    pub fn GetModifiers(&self) -> Vec<i32> {
        self.modifiers.clone()
    }
    pub fn try_GetModifiers(&self) -> OccResult<Vec<i32>> {
        Ok(self.modifiers.clone())
    }
}

/// OCCT 7.7.2 `XCAFDimTolObjects_<prefix>_*` enum name lookup.
pub fn xcaf_dimtol_enum_name(prefix: &str, value: i32) -> Option<&'static str> {
    let idx = usize::try_from(value).ok()?;
    let table: &[&str] = match prefix {
        "DimensionType" => &[
            "Location_None",
            "Location_CurvedDistance",
            "Location_LinearDistance",
            "Location_LinearDistance_FromCenterToOuter",
            "Location_LinearDistance_FromCenterToInner",
            "Location_LinearDistance_FromOuterToCenter",
            "Location_LinearDistance_FromOuterToOuter",
            "Location_LinearDistance_FromOuterToInner",
            "Location_LinearDistance_FromInnerToCenter",
            "Location_LinearDistance_FromInnerToOuter",
            "Location_LinearDistance_FromInnerToInner",
            "Location_Angular",
            "Location_Oriented",
            "Location_WithPath",
            "Size_CurveLength",
            "Size_Diameter",
            "Size_SphericalDiameter",
            "Size_Radius",
            "Size_SphericalRadius",
            "Size_ToroidalMinorDiameter",
            "Size_ToroidalMajorDiameter",
            "Size_ToroidalMinorRadius",
            "Size_ToroidalMajorRadius",
            "Size_ToroidalHighMajorDiameter",
            "Size_ToroidalLowMajorDiameter",
            "Size_ToroidalHighMajorRadius",
            "Size_ToroidalLowMajorRadius",
            "Size_Thickness",
            "Size_Angular",
            "Size_WithPath",
            "CommonLabel",
            "DimensionPresentation",
        ],
        "DimensionQualifier" => &["None", "Min", "Max", "Avg"],
        "DimensionModif" => &[
            "ControlledRadius",
            "Square",
            "StatisticalTolerance",
            "ContinuousFeature",
            "TwoPointSize",
            "LocalSizeDefinedBySphere",
            "LeastSquaresAssociationCriterion",
            "MaximumInscribedAssociation",
            "MinimumCircumscribedAssociation",
            "CircumferenceDiameter",
            "AreaDiameter",
            "VolumeDiameter",
            "MaximumSize",
            "MinimumSize",
            "AverageSize",
            "MedianSize",
            "MidRangeSize",
            "RangeOfSizes",
            "AnyRestrictedPortionOfFeature",
            "AnyCrossSection",
            "SpecificFixedCrossSection",
            "CommonTolerance",
            "FreeStateCondition",
            "Between",
        ],
        "DimensionFormVariance" => &[
            "None", "A", "B", "C", "CD", "D", "E", "EF", "F", "FG", "G", "H", "JS", "J", "K", "M",
            "N", "P", "R", "S", "T", "U", "V", "X", "Y", "Z", "ZA", "ZB", "ZC",
        ],
        "DimensionGrade" => &[
            "IT01", "IT0", "IT1", "IT2", "IT3", "IT4", "IT5", "IT6", "IT7", "IT8", "IT9", "IT10",
            "IT11", "IT12", "IT13", "IT14", "IT15", "IT16", "IT17", "IT18",
        ],
        "GeomToleranceType" => &[
            "None",
            "Angularity",
            "CircularRunout",
            "CircularityOrRoundness",
            "Coaxiality",
            "Concentricity",
            "Cylindricity",
            "Flatness",
            "Parallelism",
            "Perpendicularity",
            "Position",
            "ProfileOfLine",
            "ProfileOfSurface",
            "Straightness",
            "Symmetry",
            "TotalRunout",
        ],
        "GeomToleranceTypeValue" => &["None", "Diameter", "SphericalDiameter"],
        "GeomToleranceMatReqModif" => &["None", "M", "L"],
        "GeomToleranceZoneModif" => &["None", "Projected", "Runout", "NonUniform"],
        "GeomToleranceModif" => &[
            "Any_Cross_Section",
            "Common_Zone",
            "Each_Radial_Element",
            "Free_State",
            "Least_Material_Requirement",
            "Line_Element",
            "Major_Diameter",
            "Maximum_Material_Requirement",
            "Minor_Diameter",
            "Not_Convex",
            "Pitch_Diameter",
            "Reciprocity_Requirement",
            "Separate_Requirement",
            "Statistical_Tolerance",
            "Tangent_Plane",
            "All_Around",
            "All_Over",
        ],
        "DatumSingleModif" => &[
            "AnyCrossSection",
            "Any_LongitudinalSection",
            "Basic",
            "ContactingFeature",
            "DegreeOfFreedomConstraintU",
            "DegreeOfFreedomConstraintV",
            "DegreeOfFreedomConstraintW",
            "DegreeOfFreedomConstraintX",
            "DegreeOfFreedomConstraintY",
            "DegreeOfFreedomConstraintZ",
            "DistanceVariable",
            "FreeState",
            "LeastMaterialRequirement",
            "Line",
            "MajorDiameter",
            "MaximumMaterialRequirement",
            "MinorDiameter",
            "Orientation",
            "PitchDiameter",
            "Plane",
            "Point",
            "Translation",
        ],
        _ => return None,
    };
    table.get(idx).copied()
}
