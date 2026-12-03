//! Pure-Rust SolidCore implementation of `OCC.Core.BOPAlgo`
//! (`BOPAlgo_PaveFiller`, `BOPAlgo_CheckerSI`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::OccResult;
use crate::sc::TopTools::TopTools_ListOfShape;
use crate::sc::TopoDS::TopoDS_Shape;
use solidcore_ops::CheckLevel;

pub struct BOPAlgo_PaveFiller {
    args: Vec<TopoDS_Shape>,
    non_destructive: bool,
    run_parallel: bool,
    errors: Vec<String>,
}

impl Default for BOPAlgo_PaveFiller {
    fn default() -> Self {
        Self::new()
    }
}

impl BOPAlgo_PaveFiller {
    pub fn new() -> Self {
        Self {
            args: Vec::new(),
            non_destructive: true,
            run_parallel: false,
            errors: Vec::new(),
        }
    }

    pub fn SetArguments(&mut self, list: &TopTools_ListOfShape) {
        self.args = list.as_slice().to_vec();
    }

    pub fn SetNonDestructive(&mut self, v: bool) {
        self.non_destructive = v;
    }

    pub fn SetRunParallel(&mut self, v: bool) {
        self.run_parallel = v;
    }

    pub fn Perform(&mut self) -> OccResult<()> {
        self.errors.clear();
        for s in &self.args {
            if s.IsNull() {
                self.errors.push("BOPAlgo_AlertNullInputShapes".into());
            } else if let Some(sb) = s.materialized_body()? {
                if let Err(e) = sb.body_and_order() {
                    self.errors.push(e.to_string());
                }
            }
        }
        Ok(())
    }

    pub fn HasErrors(&self) -> bool {
        !self.errors.is_empty()
    }

    pub fn GetReport(&self) -> OccResult<Vec<String>> {
        Ok(self.errors.clone())
    }
}

pub struct BOPAlgo_CheckerSI {
    args: Vec<TopoDS_Shape>,
    run_parallel: bool,
    alerts: Vec<String>,
}

impl Default for BOPAlgo_CheckerSI {
    fn default() -> Self {
        Self::new()
    }
}

impl BOPAlgo_CheckerSI {
    pub fn new() -> Self {
        Self {
            args: Vec::new(),
            run_parallel: false,
            alerts: Vec::new(),
        }
    }

    pub fn SetArguments(&mut self, list: &TopTools_ListOfShape) {
        self.args = list.as_slice().to_vec();
    }

    pub fn SetRunParallel(&mut self, v: bool) {
        self.run_parallel = v;
    }

    pub fn Perform(&mut self) -> OccResult<()> {
        self.alerts.clear();
        for s in &self.args {
            let mut bodies = Vec::new();
            s.collect_bodies(&mut bodies);
            for (body, _loc) in bodies {
                let Ok((sc_body, _)) = body.body_and_order() else {
                    self.alerts.push("BOPAlgo_AlertNullInputShapes".into());
                    continue;
                };
                match sc_body.check(CheckLevel::Geometry) {
                    Ok(report) if report.is_valid() => {}
                    Ok(report) => {
                        for line in report.text.lines() {
                            let trimmed = line.trim();
                            if trimmed.is_empty() {
                                continue;
                            }
                            let lower = trimmed.to_ascii_lowercase();
                            if lower.contains("self-intersect")
                                || lower.contains("self intersect")
                                || lower.contains("interfer")
                            {
                                self.alerts
                                    .push(format!("BOPAlgo_AlertSelfInterferingShape: {trimmed}"));
                            } else {
                                self.alerts.push(trimmed.to_string());
                            }
                        }
                    }
                    Err(e) => {
                        self.alerts.push(format!("BOPAlgo_CheckerSI: {e}"));
                    }
                }
            }
        }
        Ok(())
    }

    pub fn GetReport(&self) -> OccResult<Vec<String>> {
        Ok(self.alerts.clone())
    }
}
