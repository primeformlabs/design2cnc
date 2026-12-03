//! Pure-Rust SolidCore 1.0.1 backend for `sc-occ`.
//!
//! Mirrors the `OCC.Core.*` module tree so `sc-edm`, `sc-classifier`, `sc-bend`, and `sc-lathe`
//! compile and run without OpenCASCADE or any C++ dependency.

#![allow(non_snake_case, non_camel_case_types, dead_code)]

pub mod ffi;
pub use ffi::{occt_version, OccError, OccResult};

// Core enums & config
pub mod ChFiDS;
pub mod GeomAbs;
pub mod IFSelect;
pub mod Interface;
pub mod TColStd;
pub mod TopAbs;

// Core math & geometry
pub mod Bnd;
pub mod ElSLib;
pub mod GC;
pub mod GCPnts;
pub mod GProp;
pub mod Geom;
pub mod Geom2d;
pub mod Geom2dAPI;
pub mod GeomAPI;
pub mod GeomLProp;
pub mod GeomLib;
pub mod TopLoc;
pub mod gp;

// Core topology & B-Rep inspection
pub mod BRep;
pub mod BRepAdaptor;
pub mod BRepCheck;
pub mod BRepLProp;
pub mod BRepLib;
pub mod BRepMesh;
pub mod BRepTools;
pub mod TopExp;
pub mod TopTools;
pub mod TopoDS;

// STEP & XCAF I/O
pub mod STEPCAFControl;
pub mod STEPControl;
pub mod TDF;
pub mod TDocStd;
pub mod TransferBRep;
pub mod XCAFApp;
pub mod XCAFDimTolObjects;
pub mod XCAFDoc;

// Queries & measurements (owned by sc-solidcore-ops)
pub mod BRepBndLib;
pub mod BRepClass;
pub mod BRepClass3d;
pub mod BRepExtrema;
pub mod BRepGProp;
pub mod BRepTopAdaptor;
pub mod IntCurvesFace;

// Builders, primitives, booleans, offsets & healing (owned by sc-solidcore-ops)
pub mod BOPAlgo;
pub mod BRepAlgoAPI;
pub mod BRepBuilderAPI;
pub mod BRepOffset;
pub mod BRepOffsetAPI;
pub mod BRepPrimAPI;
pub mod ShapeFix;
pub mod ShapeUpgrade;
