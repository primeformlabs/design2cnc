//! Finite cutters and noncutting bodies from the common geometry contract.
//! Ported 1:1 from `lathe_cam/cutter_geometry.py`.

use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};
use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Fuse;
use sc_occ::BRepPrimAPI::{BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder};
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{finite, GeometryDescription, ToolContract};
use crate::tooling::known;

// py: lathe_cam/cutter_geometry.py::dimensions @ e58b02fcb31b
pub fn dimensions(description: &GeometryDescription) -> JsonMap<String, Value> {
    let mut result = JsonMap::new();
    for (name, value) in &description.parameters {
        if known(Some(value)) {
            result.insert(name.clone(), value.value.clone());
        }
    }
    result
}

// py: lathe_cam/cutter_geometry.py::build_cutting_body @ b4611f76ca99
pub fn build_cutting_body(
    tool: &ToolContract,
    point: [f64; 3],
    axis: [f64; 3],
) -> ScResult<TopoDS_Shape> {
    let d = dimensions(&tool.cutting);
    let radius_val = d.get("radius_mm");
    let length_val = d.get("length_mm");
    if !radius_val.is_some_and(finite)
        || radius_val.and_then(Value::as_f64).is_none_or(|r| r <= 0.0)
        || !length_val.is_some_and(finite)
        || length_val.and_then(Value::as_f64).is_none_or(|l| l <= 0.0)
    {
        return Err(ScError::ValueError(
            "finite positive cutter radius and length required".to_string(),
        ));
    }
    let radius = radius_val.unwrap().as_f64().unwrap();
    let length = length_val.unwrap().as_f64().unwrap();
    let pnt = gp_Pnt::new(point[0], point[1], point[2]);
    let dir = gp_Dir::new(axis[0], axis[1], axis[2])
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let pose = gp_Ax2::new(&pnt, &dir).map_err(|e| ScError::custom("OccError", e.to_string()))?;
    if matches!(
        tool.cutting.representation.as_str(),
        "cylinder" | "flat_end_mill"
    ) {
        let mut maker = BRepPrimAPI_MakeCylinder::new(&pose, radius, length)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        return maker
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()));
    }
    if tool.cutting.representation == "drill" {
        let angle_val = d.get("point_angle_deg");
        let angle = match angle_val.filter(|v| finite(v)).and_then(Value::as_f64) {
            Some(a) if a > 0.0 && a < 180.0 => a,
            _ => return Err(ScError::ValueError("drill point angle unknown".to_string())),
        };
        let tip = radius / (angle / 2.0).to_radians().tan();
        if tip >= length {
            return Err(ScError::ValueError(
                "drill flute length below point length".to_string(),
            ));
        }
        let mut cone_maker = BRepPrimAPI_MakeCone::new(&pose, 0.0, radius, tip)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let cone = cone_maker
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let base_pnt = gp_Pnt::new(
            point[0] + axis[0] * tip,
            point[1] + axis[1] * tip,
            point[2] + axis[2] * tip,
        );
        let base_pose =
            gp_Ax2::new(&base_pnt, &dir).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut body_maker = BRepPrimAPI_MakeCylinder::new(&base_pose, radius, length - tip)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let body = body_maker
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let fuse = BRepAlgoAPI_Fuse::new(&cone, &body)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        return fuse
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()));
    }
    Err(ScError::ValueError(
        "unsupported finite cutter representation".to_string(),
    ))
}

// py: lathe_cam/cutter_geometry.py::build_noncutting_bodies @ c3c09ab48e25
pub fn build_noncutting_bodies(tool: &ToolContract) -> ScResult<Vec<JsonMap<String, Value>>> {
    let dims = dimensions(&tool.noncutting);
    let Some(bodies_arr) = dims.get("bodies").and_then(Value::as_array) else {
        return Err(ScError::ValueError("noncutting bodies unknown".to_string()));
    };
    if bodies_arr.is_empty() {
        return Err(ScError::ValueError(
            "empty holder declaration does not establish clearance".to_string(),
        ));
    }
    let mut out = Vec::with_capacity(bodies_arr.len());
    for b_val in bodies_arr {
        let Some(b) = b_val.as_object() else {
            return Err(ScError::ValueError(
                "unsupported or invalid noncutting body".to_string(),
            ));
        };
        if b.get("kind").and_then(Value::as_str) != Some("cylinder")
            || ["radius_mm", "length_mm", "offset_mm"]
                .iter()
                .any(|k| !b.get(*k).is_some_and(finite))
        {
            return Err(ScError::ValueError(
                "unsupported or invalid noncutting body".to_string(),
            ));
        }
        let r = b["radius_mm"].as_f64().unwrap();
        let l = b["length_mm"].as_f64().unwrap();
        if r.min(l) <= 0.0 {
            return Err(ScError::ValueError(
                "unsupported or invalid noncutting body".to_string(),
            ));
        }
        out.push(b.clone());
    }
    Ok(out)
}
