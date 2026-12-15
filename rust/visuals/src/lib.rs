//! Small display and read-only web kernels. No device, bus, or vehicle access.
use pyo3::prelude::*;

mod cluster;
mod ui;
mod web;

#[pymodule]
fn _carrot_visuals(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("ABI", 5)?;
    m.add_function(wrap_pyfunction!(ui::sample_path, m)?)?;
    m.add_function(wrap_pyfunction!(ui::lane_dashes, m)?)?;
    m.add_function(wrap_pyfunction!(web::json_bytes, m)?)?;
    cluster::register(m)
}
