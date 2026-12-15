//! Compact UTF-8 JSON for plain read-only HTTP response objects.
//! Unsupported types defer to the endpoint's original normalizer/encoder.
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyBytes, PyDict, PyFloat, PyInt, PyList, PyString, PyTuple};
use serde_json::to_writer;

fn write(out: &mut Vec<u8>, item: &Bound<'_, PyAny>, depth: u8) -> Option<()> {
    if depth > 48 {
        return None;
    }
    if item.is_none() {
        out.extend_from_slice(b"null");
    } else if item.is_exact_instance_of::<PyString>() {
        to_writer(out, item.downcast::<PyString>().ok()?.to_str().ok()?).ok()?;
    } else if item.is_exact_instance_of::<PyBool>() {
        to_writer(out, &item.extract::<bool>().ok()?).ok()?;
    } else if item.is_exact_instance_of::<PyInt>() {
        to_writer(out, &item.extract::<i64>().ok()?).ok()?;
    } else if item.is_exact_instance_of::<PyFloat>() {
        let v = item.extract::<f64>().ok()?;
        if !v.is_finite() {
            return None;
        }
        to_writer(out, &v).ok()?;
    } else if let Ok(dict) = item.downcast_exact::<PyDict>() {
        out.push(b'{');
        for (i, (key, value)) in dict.iter().enumerate() {
            if i != 0 {
                out.push(b',');
            }
            to_writer(
                &mut *out,
                key.downcast_exact::<PyString>().ok()?.to_str().ok()?,
            )
            .ok()?;
            out.push(b':');
            write(out, &value, depth + 1)?;
        }
        out.push(b'}');
    } else if item.is_exact_instance_of::<PyList>() || item.is_exact_instance_of::<PyTuple>() {
        out.push(b'[');
        for (i, value) in item.try_iter().ok()?.enumerate() {
            if i != 0 {
                out.push(b',');
            }
            write(out, &value.ok()?, depth + 1)?;
        }
        out.push(b']');
    } else {
        return None;
    }
    Some(())
}

#[pyfunction]
pub fn json_bytes<'py>(py: Python<'py>, value: &Bound<'py, PyAny>) -> Option<Bound<'py, PyBytes>> {
    let mut out = Vec::with_capacity(4096);
    write(&mut out, value, 0)?;
    Some(PyBytes::new(py, &out))
}
