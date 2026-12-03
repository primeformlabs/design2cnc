//! Pure-Rust real FFT (`np.fft.rfft`) matching `numpy.fft.rfft` (see rust/PLAN.md section 8).

use std::f64::consts::PI;

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct Complex64 {
    pub re: f64,
    pub im: f64,
}

impl Complex64 {
    #[inline]
    pub fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }

    #[inline]
    #[allow(clippy::disallowed_methods)] // np.abs of a complex: numpy uses the C library hypot
    pub fn abs(self) -> f64 {
        self.re.hypot(self.im)
    }
}

/// `np.fft.rfft(a)` — 1-D discrete Fourier transform for real input.
///
/// Returns `n / 2 + 1` complex frequency bins (`k = 0..=n/2`).
pub fn rfft(a: &[f64]) -> Vec<Complex64> {
    let n = a.len();
    if n == 0 {
        return Vec::new();
    }
    let out_len = n / 2 + 1;
    let two_pi_over_n = 2.0 * PI / (n as f64);
    let mut out = Vec::with_capacity(out_len);
    for k in 0..out_len {
        let mut re = 0.0;
        let mut im = 0.0;
        let angle_step = two_pi_over_n * (k as f64);
        for (j, &x) in a.iter().enumerate() {
            let theta = angle_step * (j as f64);
            re += x * theta.cos();
            im -= x * theta.sin();
        }
        out.push(Complex64::new(re, im));
    }
    out
}

/// Convenience helper for `np.abs(np.fft.rfft(a))`.
pub fn rfft_abs(a: &[f64]) -> Vec<f64> {
    rfft(a).into_iter().map(Complex64::abs).collect()
}
