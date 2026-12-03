//! Pure-Rust NumPy compatibility helpers (arrays, linear algebra, FFT, elementwise ops).
//!
//! Zero BLAS/LAPACK dependencies and strictly safe Rust (`unsafe` is forbidden in `sc-np`).

#![forbid(unsafe_code)]
#![allow(dead_code)]

pub mod array2d;
pub mod fft;
pub mod linalg;
pub mod ops;

pub use array2d::{Array2, Array2i};
pub use fft::{rfft, rfft_abs, Complex64};
pub use linalg::{det, inv, norm, norm_axis1, polyfit as np_polyfit, solve, svd};
pub use ops::{
    np_abs, np_all, np_allclose, np_allclose_default, np_any, np_arange, np_arange_i64, np_arctan2,
    np_argmax, np_argmin, np_argsort, np_argsort_i64, np_array, np_asarray, np_cbrt, np_ceil,
    np_clip, np_clip_scalar, np_column_stack, np_concatenate, np_cos, np_count_nonzero, np_cross,
    np_cross2, np_cross_rows, np_cumsum, np_cumsum_i64, np_diff, np_dot, np_einsum_ij_ij_i,
    np_einsum_nmj_mj_nm, np_empty, np_errstate_ignore, np_eye, np_flatnonzero, np_full, np_full_2d,
    np_hypot, np_hypot_scalar, np_interp, np_isfinite, np_lexsort, np_linspace, np_logical_and,
    np_max, np_maximum, np_mean, np_median, np_meshgrid_ij, np_meshgrid_ij_i64, np_meshgrid_xy,
    np_min, np_minimum, np_mod, np_mod_scalar, np_nonzero, np_ones, np_ones_2d, np_polyval,
    np_polyval_scalar, np_prod, np_prod_i64, np_ptp, np_ptp_axis0, np_ptp_axis1, np_r_, np_repeat,
    np_roll, np_roll_rows, np_round, np_round_slice, np_searchsorted, np_searchsorted_i64, np_sign,
    np_sin, np_sort, np_sqrt, np_stack, np_subtract, np_sum, np_take_along_axis1, np_unique,
    np_unique_i64, np_unravel_index, np_unwrap, np_vstack, np_where, np_zeros, np_zeros_2d, INF,
    PI,
};

/// `np.int64` alias.
pub type Int64 = i64;
