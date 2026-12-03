# sc-py: vendor copy

This crate is a copy of `rust/crates/sc-py` of the Step Classifier (repository step-classifier, branch rust-release).

State: **sc-py d1b0538 + geos.rs**.

- `src/numbers.rs` is the text of step-classifier d1b0538 exactly. Update it only by a copy of a newer SC commit.
- `src/lib.rs` has the SC export line of d1b0538. D2O does not have the SC `py_repr` module.
- `src/geos.rs` is D2O only (a12, 7f15563b7: the GEOS 3.13 orientation, ray crossing, envelope and segment distance
  checks for the nesting and designers ports). The SC release does not use GEOS and does not take it (SC session,
  2026-11-26). Keep it out of a vendor update.
