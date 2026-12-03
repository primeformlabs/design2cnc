//! Exact Python numeric semantics (see rust/PLAN.md section 8):
//! `round`, `//`, `%`, `divmod`, `int`, `math.floor`, `math.ceil`, `math.isclose`, `sum`.

use crate::error::{ScError, ScResult};

/// Python `round(x, ndigits)` using exact decimal half-to-even rounding.
///
/// Mirrors CPython's `double_round`: formats to decimal digits (`{:.n$}` in Rust uses
/// round-half-to-even via Dragonbox/Grisu) and parses back to `f64`, handling positive,
/// zero, and negative `ndigits` as well as NaN / Inf / -0.0.
pub fn py_round(x: f64, ndigits: i32) -> f64 {
    if !x.is_finite() {
        return x;
    }
    if ndigits == 0 {
        return x.round_ties_even();
    }
    if ndigits > 0 {
        // Above 325 fractional digits, f64 subnormals cannot change.
        if ndigits > 325 {
            return x;
        }
        let prec = ndigits as usize;
        let formatted = format!("{x:.prec$}");
        formatted.parse::<f64>().unwrap_or(x)
    } else {
        // Negative ndigits: round to 10^(-ndigits).
        let shift = (-ndigits) as i32;
        if shift > 308 {
            return if x.is_sign_negative() { -0.0 } else { 0.0 };
        }
        // CPython (_Py_dg_dtoa mode 3) rounds the exact binary value, not its shortest repr: use the exact
        // decimal expansion (an f64 has at most 767 significant digits), e.g. round(4.45e22, -21) == 4.5e22.
        let s = format!("{:.800e}", x.abs());
        let (mant, exp_str) = match s.split_once('e') {
            Some(pair) => pair,
            None => return x,
        };
        let exp: i32 = match exp_str.parse() {
            Ok(e) => e,
            Err(_) => return x,
        };
        if exp < shift - 1 {
            return if x.is_sign_negative() { -0.0 } else { 0.0 };
        }
        let sig_digits = (exp - shift + 1).max(0) as usize;
        let raw_digits: String = mant.chars().filter(|c| c.is_ascii_digit()).collect();
        let rounded_digits = round_decimal_digits_even(&raw_digits, sig_digits);
        let (digits_str, exp_adj) = rounded_digits;
        let new_exp = exp + exp_adj;
        if digits_str.chars().all(|c| c == '0') {
            return if x.is_sign_negative() { -0.0 } else { 0.0 };
        }
        let mut chars = digits_str.chars();
        let first = chars.next().unwrap_or('0');
        let rest: String = chars.collect();
        let sci = if rest.is_empty() {
            format!("{first}e{new_exp}")
        } else {
            format!("{first}.{rest}e{new_exp}")
        };
        let mag = sci.parse::<f64>().unwrap_or(x.abs());
        if x.is_sign_negative() {
            -mag
        } else {
            mag
        }
    }
}

/// Round a decimal digit string to `keep` significant digits using half-to-even.
/// Returns `(rounded_digits, exponent_delta)` where `exponent_delta` is 0 or 1.
fn round_decimal_digits_even(digits: &str, keep: usize) -> (String, i32) {
    let bytes = digits.as_bytes();
    if keep == 0 {
        // Check if value > 0.5 (first digit > '5', or '5' followed by any nonzero)
        if bytes.is_empty() {
            return ("0".to_string(), 0);
        }
        let first = bytes[0];
        let gt_half = first > b'5' || (first == b'5' && bytes[1..].iter().any(|&b| b != b'0'));
        // Even target digit before first is 0 (even), so exact tie rounds down to 0.
        if gt_half {
            return ("1".to_string(), 1);
        }
        return ("0".to_string(), 0);
    }
    if keep >= bytes.len() {
        return (digits.to_string(), 0);
    }
    let mut head: Vec<u8> = bytes[..keep].to_vec();
    let next_digit = bytes[keep];
    let rest_nonzero = bytes[keep + 1..].iter().any(|&b| b != b'0');
    let round_up = if next_digit > b'5' {
        true
    } else if next_digit < b'5' {
        false
    } else if rest_nonzero {
        true
    } else {
        // Exact tie: round to even
        (head[keep - 1] - b'0') % 2 == 1
    };

    if round_up {
        let mut carry = true;
        for d in head.iter_mut().rev() {
            if *d < b'9' {
                *d += 1;
                carry = false;
                break;
            } else {
                *d = b'0';
            }
        }
        if carry {
            let mut out = Vec::with_capacity(keep + 1);
            out.push(b'1');
            out.extend_from_slice(&head);
            return (String::from_utf8(out).unwrap_or_default(), 1);
        }
    }
    (String::from_utf8(head).unwrap_or_default(), 0)
}

/// Python 1-argument `round(x)` -> integer using round-half-to-even (`f64::round_ties_even`).
pub fn py_round0(x: f64) -> ScResult<i64> {
    if x.is_nan() {
        return Err(ScError::ValueError(
            "cannot convert float NaN to integer".into(),
        ));
    }
    if x.is_infinite() {
        return Err(ScError::OverflowError(
            "cannot convert float infinity to integer".into(),
        ));
    }
    let r = x.round_ties_even();
    if r < (i64::MIN as f64) || r >= 9223372036854775808.0_f64 {
        return Err(ScError::OverflowError(format!(
            "rounded float out of i64 range: {x}"
        )));
    }
    Ok(r as i64)
}

/// Python `int(x)` on a float (truncates toward zero; errors on NaN/Inf).
pub fn py_int(x: f64) -> ScResult<i64> {
    if x.is_nan() {
        return Err(ScError::ValueError(
            "cannot convert float NaN to integer".into(),
        ));
    }
    if x.is_infinite() {
        return Err(ScError::OverflowError(
            "cannot convert float infinity to integer".into(),
        ));
    }
    let t = x.trunc();
    if t < (i64::MIN as f64) || t >= 9223372036854775808.0_f64 {
        return Err(ScError::OverflowError(format!(
            "float out of i64 range: {x}"
        )));
    }
    Ok(t as i64)
}

/// Python `math.floor(x)` -> `i64`.
pub fn py_floor(x: f64) -> ScResult<i64> {
    py_int(x.floor())
}

/// Python `math.ceil(x)` -> `i64`.
pub fn py_ceil(x: f64) -> ScResult<i64> {
    py_int(x.ceil())
}

/// Python integer floor division `a // b` (rounds toward `-inf`).
pub fn py_floordiv_i64(a: i64, b: i64) -> ScResult<i64> {
    if b == 0 {
        return Err(ScError::ZeroDivisionError(
            "integer division or modulo by zero".into(),
        ));
    }
    if a == i64::MIN && b == -1 {
        return Err(ScError::OverflowError("i64 floor division overflow".into()));
    }
    Ok(a.div_euclid(b) - if b < 0 && a.rem_euclid(b) != 0 { 1 } else { 0 })
}

/// Python integer modulo `a % b` (result has same sign as `b`, or 0).
pub fn py_mod_i64(a: i64, b: i64) -> ScResult<i64> {
    if b == 0 {
        return Err(ScError::ZeroDivisionError("integer modulo by zero".into()));
    }
    let r = a % b;
    if r != 0 && ((r < 0) != (b < 0)) {
        Ok(r + b)
    } else {
        Ok(r)
    }
}

/// Python `divmod(a, b)` for `i64`.
pub fn py_divmod_i64(a: i64, b: i64) -> ScResult<(i64, i64)> {
    let q = py_floordiv_i64(a, b)?;
    let r = py_mod_i64(a, b)?;
    Ok((q, r))
}

/// Python `divmod(a, b)` for `f64`, matching CPython `float_divmod`.
pub fn py_divmod_f64(a: f64, b: f64) -> ScResult<(f64, f64)> {
    if b == 0.0 {
        return Err(ScError::ZeroDivisionError("float divmod()".into()));
    }
    let mut mod_val = a % b;
    let mut div = (a - mod_val) / b;
    if mod_val != 0.0 {
        if (b < 0.0) != (mod_val < 0.0) {
            mod_val += b;
            div -= 1.0;
        }
    } else {
        mod_val = (0.0_f64).copysign(b);
    }
    let floordiv = if div != 0.0 {
        let mut f = div.floor();
        if div - f > 0.5 {
            f += 1.0;
        }
        f
    } else {
        (0.0_f64).copysign(a / b)
    };
    Ok((floordiv, mod_val))
}

/// Python float floor division `a // b`.
pub fn py_floordiv_f64(a: f64, b: f64) -> ScResult<f64> {
    Ok(py_divmod_f64(a, b)?.0)
}

/// Python float modulo `a % b` (matching CPython `float_rem`).
pub fn py_mod_f64(a: f64, b: f64) -> ScResult<f64> {
    if b == 0.0 {
        return Err(ScError::ZeroDivisionError("float modulo".into()));
    }
    let mut r = a % b;
    if r != 0.0 {
        if (b < 0.0) != (r < 0.0) {
            r += b;
        }
    } else {
        r = (0.0_f64).copysign(b);
    }
    Ok(r)
}

/// `ldexp(1.0, k)` for k in -1074..=1023 (exact; subnormal results included).
fn pow2(k: i32) -> f64 {
    if k >= -1022 {
        f64::from_bits(((k + 1023) as u64) << 52)
    } else {
        f64::from_bits(1u64 << ((k + 1074) as u32))
    }
}

/// The exponent of C `frexp(x)` for a finite x > 0.
fn frexp_exp(x: f64) -> i32 {
    let raw = ((x.to_bits() >> 52) & 0x7ff) as i32;
    if raw == 0 {
        let y = x * pow2(54);
        (((y.to_bits() >> 52) & 0x7ff) as i32) - 1022 - 54
    } else {
        raw - 1022
    }
}

/// Dekker split / product (CPython 3.11 `dl_split`, `dl_mul`).
fn dl_mul(x: f64, y: f64) -> (f64, f64) {
    let split = |v: f64| {
        let t = v * 134217729.0;
        let hi = t - (t - v);
        (hi, v - hi)
    };
    let (xh, xl) = split(x);
    let (yh, yl) = split(y);
    let p = xh * yh;
    let q = xh * yl + xl * yh;
    let z = p + q;
    let zz = p - z + q + xl * yl;
    (z, zz)
}

fn dl_fast_sum(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    (x, (a - x) + b)
}

// CPython 3.11 Modules/mathmodule.c::vector_norm (n = 2).
fn vector_norm2(vec: [f64; 2], max: f64) -> f64 {
    if max == 0.0 {
        return max;
    }
    let max_e = frexp_exp(max);
    if max_e < -1023 {
        let m = f64::MIN_POSITIVE;
        return m * vector_norm2([vec[0] / m, vec[1] / m], max / m);
    }
    let scale = pow2(-max_e);
    let (mut csum, mut frac1, mut frac2) = (1.0_f64, 0.0_f64, 0.0_f64);
    for x in vec {
        let x = x * scale;
        let (ph, pl) = dl_mul(x, x);
        let (sh, sl) = dl_fast_sum(csum, ph);
        csum = sh;
        frac1 += pl;
        frac2 += sl;
    }
    let mut h = (csum - 1.0 + (frac1 + frac2)).sqrt();
    let (ph, pl) = dl_mul(-h, h);
    let (sh, sl) = dl_fast_sum(csum, ph);
    csum = sh;
    frac1 += pl;
    frac2 += sl;
    let x = csum - 1.0 + (frac1 + frac2);
    h += x / (2.0 * h);
    h / scale
}

/// Python `math.hypot(x, y)` (CPython 3.11 algorithm, not the libm `hypot`; the two can differ in the last bit).
pub fn py_hypot(x: f64, y: f64) -> f64 {
    let (a, b) = (x.abs(), y.abs());
    let mut max = 0.0_f64;
    let mut found_nan = false;
    for v in [a, b] {
        found_nan |= v.is_nan();
        if v > max {
            max = v;
        }
    }
    if max.is_infinite() {
        return max;
    }
    if found_nan {
        return f64::NAN;
    }
    vector_norm2([a, b], max)
}

// CPython 3.11 Modules/mathmodule.c::vector_norm (any n; `vec` holds absolute values).
fn vector_norm_n(vec: &mut [f64], max: f64, found_nan: bool) -> f64 {
    if max.is_infinite() {
        return max;
    }
    if found_nan {
        return f64::NAN;
    }
    if max == 0.0 || vec.len() <= 1 {
        return max;
    }
    let max_e = frexp_exp(max);
    if max_e < -1023 {
        let m = f64::MIN_POSITIVE;
        for v in vec.iter_mut() {
            *v /= m;
        }
        return m * vector_norm_n(vec, max / m, found_nan);
    }
    let scale = pow2(-max_e);
    let (mut csum, mut frac1, mut frac2) = (1.0_f64, 0.0_f64, 0.0_f64);
    for &v in vec.iter() {
        let x = v * scale;
        let (ph, pl) = dl_mul(x, x);
        let (sh, sl) = dl_fast_sum(csum, ph);
        csum = sh;
        frac1 += pl;
        frac2 += sl;
    }
    let mut h = (csum - 1.0 + (frac1 + frac2)).sqrt();
    let (ph, pl) = dl_mul(-h, h);
    let (sh, sl) = dl_fast_sum(csum, ph);
    csum = sh;
    frac1 += pl;
    frac2 += sl;
    let x = csum - 1.0 + (frac1 + frac2);
    h += x / (2.0 * h);
    h / scale
}

/// Python `math.hypot(*coords)` for any number of coordinates (CPython 3.11 `math_hypot`).
/// Note: `math.hypot(a, b, c)` is not `hypot(hypot(a, b), c)`; use this for 3 or more arguments.
pub fn py_hypot_n(coords: &[f64]) -> f64 {
    let mut vec: Vec<f64> = Vec::with_capacity(coords.len());
    let mut max = 0.0_f64;
    let mut found_nan = false;
    for &c in coords {
        let x = c.abs();
        found_nan |= x.is_nan();
        if x > max {
            max = x;
        }
        vec.push(x);
    }
    vector_norm_n(&mut vec, max, found_nan)
}

/// Python `math.dist(p, q)` (CPython 3.11 `math_dist_impl`).
/// A length mismatch (Python ValueError) is a caller bug: `debug_assert_eq!` here; release builds use the shorter length.
pub fn py_dist(p: &[f64], q: &[f64]) -> f64 {
    debug_assert_eq!(
        p.len(),
        q.len(),
        "both points must have the same number of dimensions"
    );
    let mut vec: Vec<f64> = Vec::with_capacity(p.len());
    let mut max = 0.0_f64;
    let mut found_nan = false;
    for (&px, &qx) in p.iter().zip(q.iter()) {
        let x = (px - qx).abs();
        found_nan |= x.is_nan();
        if x > max {
            max = x;
        }
        vec.push(x);
    }
    vector_norm_n(&mut vec, max, found_nan)
}

/// Generic `py_floordiv` / `py_mod` aliases for convenience.
pub trait PyDivMod: Sized {
    fn py_floordiv(self, rhs: Self) -> ScResult<Self>;
    fn py_mod(self, rhs: Self) -> ScResult<Self>;
}

impl PyDivMod for i64 {
    fn py_floordiv(self, rhs: Self) -> ScResult<Self> {
        py_floordiv_i64(self, rhs)
    }
    fn py_mod(self, rhs: Self) -> ScResult<Self> {
        py_mod_i64(self, rhs)
    }
}

impl PyDivMod for f64 {
    fn py_floordiv(self, rhs: Self) -> ScResult<Self> {
        py_floordiv_f64(self, rhs)
    }
    fn py_mod(self, rhs: Self) -> ScResult<Self> {
        py_mod_f64(self, rhs)
    }
}

pub fn py_floordiv<T: PyDivMod>(a: T, b: T) -> ScResult<T> {
    a.py_floordiv(b)
}

pub fn py_mod<T: PyDivMod>(a: T, b: T) -> ScResult<T> {
    a.py_mod(b)
}

/// Python `math.isclose(a, b, rel_tol=1e-9, abs_tol=0.0)`.
pub fn py_isclose(a: f64, b: f64, rel_tol: f64, abs_tol: f64) -> ScResult<bool> {
    if rel_tol < 0.0 || abs_tol < 0.0 {
        return Err(ScError::ValueError(
            "tolerances must be non-negative".into(),
        ));
    }
    if a == b {
        return Ok(true);
    }
    if a.is_infinite() || b.is_infinite() {
        return Ok(false);
    }
    let diff = (b - a).abs();
    Ok(diff <= (rel_tol * b.abs()).max(rel_tol * a.abs()) || diff <= abs_tol)
}

/// Python `math.isclose(a, b)` with default tolerances (`rel_tol = 1e-9`, `abs_tol = 0.0`).
#[inline]
pub fn py_isclose_default(a: f64, b: f64) -> bool {
    if a == b {
        return true;
    }
    if a.is_infinite() || b.is_infinite() {
        return false;
    }
    let diff = (b - a).abs();
    diff <= (1e-9 * b.abs()).max(1e-9 * a.abs())
}

/// Python `sum(iterable, start=0.0)` — strict left-to-right addition in Python 3.11 order.
pub fn py_sum_f64<I: IntoIterator<Item = f64>>(iter: I, start: f64) -> f64 {
    let mut acc = start;
    for v in iter {
        acc += v;
    }
    acc
}

/// Python `math.fsum(iterable)` (CPython 3.11 `math_fsum`: Shewchuk partials, half-even fix-up).
/// Errors as CPython: OverflowError "intermediate overflow in fsum", ValueError "-inf + inf in fsum".
pub fn py_fsum<I: IntoIterator<Item = f64>>(iter: I) -> ScResult<f64> {
    let mut p: Vec<f64> = Vec::new();
    let (mut special_sum, mut inf_sum) = (0.0_f64, 0.0_f64);
    for item in iter {
        let mut x = item;
        let xsave = x;
        let mut i = 0usize;
        for j in 0..p.len() {
            let mut y = p[j];
            if x.abs() < y.abs() {
                std::mem::swap(&mut x, &mut y);
            }
            let hi = x + y;
            let yr = hi - x;
            let lo = y - yr;
            if lo != 0.0 {
                p[i] = lo;
                i += 1;
            }
            x = hi;
        }
        p.truncate(i);
        if x != 0.0 {
            if !x.is_finite() {
                if xsave.is_finite() {
                    return Err(ScError::OverflowError(
                        "intermediate overflow in fsum".into(),
                    ));
                }
                if xsave.is_infinite() {
                    inf_sum += xsave;
                }
                special_sum += xsave;
                p.clear();
            } else {
                p.push(x);
            }
        }
    }
    if special_sum != 0.0 {
        if inf_sum.is_nan() {
            return Err(ScError::ValueError("-inf + inf in fsum".into()));
        }
        return Ok(special_sum);
    }
    let mut n = p.len();
    let mut hi = 0.0_f64;
    if n > 0 {
        n -= 1;
        hi = p[n];
        let mut lo = 0.0_f64;
        while n > 0 {
            let x = hi;
            n -= 1;
            let y = p[n];
            hi = x + y;
            let yr = hi - x;
            lo = y - yr;
            if lo != 0.0 {
                break;
            }
        }
        if n > 0 && ((lo < 0.0 && p[n - 1] < 0.0) || (lo > 0.0 && p[n - 1] > 0.0)) {
            let y = lo * 2.0;
            let x = hi + y;
            let yr = x - hi;
            if y == yr {
                hi = x;
            }
        }
    }
    Ok(hi)
}

/// Python `sum(iterable, start=0)` for `i64`.
pub fn py_sum_i64<I: IntoIterator<Item = i64>>(iter: I, start: i64) -> i64 {
    let mut acc = start;
    for v in iter {
        acc += v;
    }
    acc
}

#[cfg(test)]
mod hypot_n_tests {
    use super::{py_dist, py_hypot, py_hypot_n};

    // Expected values: CPython 3.11.4 math.hypot / math.dist (repr).
    #[test]
    fn hypot_n_matches_cpython() {
        assert_eq!(py_hypot_n(&[1.0, 2.0, 2.0]), 3.0);
        assert_eq!(py_hypot_n(&[3.0, 4.0, 12.0]), 13.0);
        assert_eq!(py_hypot_n(&[0.1, 0.2, 0.3]), 0.3741657386773941);
        assert_eq!(py_hypot_n(&[1e-310, 2e-310, 3e-310]), 3.74165738677395e-310);
        assert_eq!(py_hypot_n(&[1e300, 1e300, 1e300]), 1.7320508075688774e300);
        assert_eq!(py_hypot_n(&[1.5, -2.25, 7.125, 0.001]), 7.620900602947135);
        assert_eq!(py_hypot_n(&[0.1, 0.2, 0.0]), 0.223606797749979);
        assert_eq!(py_hypot_n(&[]), 0.0);
        assert_eq!(py_hypot_n(&[-5.0]), 5.0);
    }

    #[test]
    fn hypot_n_inf_wins_over_nan() {
        assert_eq!(py_hypot_n(&[f64::NAN, f64::INFINITY, 1.0]), f64::INFINITY);
        assert_eq!(py_hypot_n(&[f64::NAN, f64::NEG_INFINITY]), f64::INFINITY);
        assert!(py_hypot_n(&[f64::NAN, 1.0]).is_nan());
    }

    #[test]
    fn hypot_n_equals_hypot_for_two_values() {
        let vals = [
            0.0, 1e-320, 0.1, 0.2, 0.3, 1.0, 3.0, 4.0, 7.3, 1e154, 1e300, -2.5, 123.456,
        ];
        for &x in &vals {
            for &y in &vals {
                assert_eq!(
                    py_hypot(x, y).to_bits(),
                    py_hypot_n(&[x, y]).to_bits(),
                    "{x} {y}"
                );
            }
        }
    }

    #[test]
    fn fsum_matches_cpython() {
        use super::py_fsum;
        assert_eq!(py_fsum([0.1; 10]).unwrap(), 1.0);
        assert_eq!(py_fsum([1e-16, 1.0, 1e16]).unwrap(), 10000000000000002.0);
        assert_eq!(py_fsum([1e300, 1e300, -1e300, 3.5]).unwrap(), 1e300);
        assert_eq!(py_fsum(Vec::<f64>::new()).unwrap(), 0.0);
        assert!(py_fsum([f64::INFINITY, f64::NEG_INFINITY]).is_err());
        assert!(py_fsum([1.7e308, 1.7e308]).is_err());
    }

    #[test]
    fn dist_matches_cpython() {
        assert_eq!(py_dist(&[1.0, 2.0, 3.0], &[4.0, -2.0, 15.0]), 13.0);
        assert_eq!(
            py_dist(&[0.1, 0.2, 0.3], &[0.7, -0.4, 1.9]),
            1.8110770276274832
        );
    }
}

#[cfg(test)]
mod py_round_negative_ndigits_tests {
    use super::py_round;

    #[test]
    fn exact_binary_value_not_shortest_repr() {
        // CPython 3.11: round(4.45e22, -21) == 4.5e22 (exact 4.4500000000000000524288e22).
        assert_eq!(py_round(4.45e22, -21), 4.5e22);
        assert_eq!(py_round(3.95e22, -21), 3.9e22);
        assert_eq!(py_round(9.95e22, -21), 9.9e22);
        assert_eq!(py_round(1250.0, -2), 1200.0);
        assert_eq!(py_round(1350.0, -2), 1400.0);
    }

    #[test]
    fn signed_zero_is_kept() {
        assert!(py_round(-0.4, 0).is_sign_negative());
        assert!(py_round(-0.0, 2).is_sign_negative());
        assert!(py_round(-0.001, 2).is_sign_negative());
        assert!(py_round(-4.0, -1).is_sign_negative());
    }
}
