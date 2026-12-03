use sc_py::PyFloat;

pub const RADIAL_ALLOWANCE_MM: f64 = 2.0;
pub const DEFAULT_BAR_DIAMETERS_MM: &[f64] = &[20.0, 25.0, 32.0, 40.0, 50.0, 63.0];

// py: lathe_cam/bar_stock.py::required_bar_diameter @ f97515256898
pub fn required_bar_diameter(part_diameter_mm: f64, radial_allowance_mm: f64) -> f64 {
    part_diameter_mm + 2.0 * radial_allowance_mm
}

// py: lathe_cam/bar_stock.py::listed_bar_diameters @ 9555f17750e5
pub fn listed_bar_diameters(available: Option<&[f64]>) -> Vec<f64> {
    let values = available.unwrap_or(DEFAULT_BAR_DIAMETERS_MM);
    let mut out: Vec<f64> = values
        .iter()
        .copied()
        .filter(|d| d.is_finite() && *d > 0.0)
        .collect();
    out.sort_by_key(|&d| PyFloat(d));
    out
}

// py: lathe_cam/bar_stock.py::select_bar_diameter @ a7024a9a85c5
pub fn select_bar_diameter(required_mm: f64, available: Option<&[f64]>) -> Option<f64> {
    listed_bar_diameters(available)
        .into_iter()
        .find(|&d| d + 1e-6 >= required_mm)
}
