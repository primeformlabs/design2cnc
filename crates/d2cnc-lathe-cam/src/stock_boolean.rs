//! Optional stock-first intersection backend. Benchmark before selecting it.
//! Ported 1:1 from `lathe_cam/stock_boolean.py`.

use std::sync::OnceLock;

use sc_occ::BOPAlgo::BOPAlgo_PaveFiller;
use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Cut;
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::TopTools::TopTools_ListOfShape;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_sha256_hex, ScError, ScResult};

pub fn boolean_digest() -> &'static str {
    "42c39d73193fcb8f115e24fb3b3a1055a1d36dcb025a4dd36e3350075c26d1c5"
}

pub enum DifferencesResult {
    RightOnly(TopoDS_Shape),
    Both(TopoDS_Shape, TopoDS_Shape),
}

// py: lathe_cam/stock_boolean.py::differences @ 25964d14d073
pub fn differences<M>(
    left: &TopoDS_Shape,
    right: &TopoDS_Shape,
    mut measure: Option<M>,
    right_only: bool,
) -> ScResult<DifferencesResult>
where
    M: FnMut(&str, &mut dyn FnMut() -> ScResult<()>) -> ScResult<()>,
{
    let mut args = TopTools_ListOfShape::new();
    args.Append(left)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    args.Append(right)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;

    let mut filler = BOPAlgo_PaveFiller::new();
    filler.SetArguments(&args);
    filler.SetNonDestructive(true);
    filler.SetRunParallel(true);
    {
        let mut run_perform = || {
            filler
                .Perform()
                .map_err(|e| ScError::custom("OccError", e.to_string()))
        };
        if let Some(ref mut m) = measure {
            m("shared_intersections", &mut run_perform)?;
        } else {
            run_perform()?;
        }
    }
    if filler.HasErrors() {
        return Err(ScError::ValueError(
            "Shared stock intersection computation failed".to_string(),
        ));
    }

    let build = |a: &TopoDS_Shape, b: &TopoDS_Shape| -> ScResult<TopoDS_Shape> {
        let op = BRepAlgoAPI_Cut::new_with_filler(a, b, &filler)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        if !op.IsDone() {
            return Err(ScError::ValueError(
                "Shared stock difference returned invalid geometry".to_string(),
            ));
        }
        let shape = op
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        if shape.IsNull()
            || !BRepCheck_Analyzer::new(&shape)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .IsValid()
        {
            return Err(ScError::ValueError(
                "Shared stock difference returned invalid geometry".to_string(),
            ));
        }
        Ok(shape)
    };

    if right_only {
        let mut out: Option<TopoDS_Shape> = None;
        let mut run_right = || {
            out = Some(build(right, left)?);
            Ok(())
        };
        if let Some(ref mut m) = measure {
            m("right_difference_build", &mut run_right)?;
        } else {
            run_right()?;
        }
        return Ok(DifferencesResult::RightOnly(out.unwrap()));
    }

    let mut left_out: Option<TopoDS_Shape> = None;
    {
        let mut run_left = || {
            left_out = Some(build(left, right)?);
            Ok(())
        };
        if let Some(ref mut m) = measure {
            m("left_difference_build", &mut run_left)?;
        } else {
            run_left()?;
        }
    }
    let mut right_out: Option<TopoDS_Shape> = None;
    {
        let mut run_right = || {
            right_out = Some(build(right, left)?);
            Ok(())
        };
        if let Some(ref mut m) = measure {
            m("right_difference_build", &mut run_right)?;
        } else {
            run_right()?;
        }
    }
    Ok(DifferencesResult::Both(
        left_out.unwrap(),
        right_out.unwrap(),
    ))
}
