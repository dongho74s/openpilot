//! Interpolate lane dashes once per line, keeping all original interior samples.
use pyo3::prelude::*;
use pyo3::types::PyBytes;

type Row = [f64; 3];

fn interpolate(slope: f64, delta: f64, origin: f64, fused: bool) -> f64 {
    if fused {
        slope.mul_add(delta, origin)
    } else {
        slope * delta + origin
    }
}

fn sample(line: &[Row], x: f64, fused: bool) -> Row {
    let i = line.partition_point(|p| p[0] <= x);
    let a = line[i.saturating_sub(1)];
    if i == line.len() || x == a[0] {
        return [x, a[1], a[2]];
    }
    let b = line[i];
    let interp = |k: usize| interpolate((b[k] - a[k]) / (b[0] - a[0]), x - a[0], a[k], fused);
    [x, interp(1), interp(2)]
}

type Packed<'py> = (Bound<'py, PyBytes>, Vec<usize>);

#[pyfunction]
pub fn lane_dashes<'py>(
    py: Python<'py>,
    data: &[u8],
    limit: f64,
    length: f64,
    gap: f64,
    fused: bool,
    half_width: Option<f32>,
) -> PyResult<Option<Packed<'py>>> {
    // Only the regular, finite float32 model path comes here. Fall back to
    // numpy.interp on malformed, repeated or descending abscissas.
    if !data.len().is_multiple_of(12)
        || !(24..=12 * 512).contains(&data.len())
        || !(0.0..=500.).contains(&limit)
        || !(0.1..=100.).contains(&length)
        || !(0.1..=100.).contains(&gap)
    {
        return Ok(None);
    }
    let line = decode(data);
    if line.iter().flatten().any(|v| !v.is_finite()) || line.windows(2).any(|w| w[0][0] >= w[1][0])
    {
        return Ok(None);
    }
    let start = line[0][0].max(0.);
    let end = limit.min(line[line.len() - 1][0]);
    let period = length + gap;
    let mut cursor = (start / period).floor() * period;
    let mut result = Vec::with_capacity(data.len() + 480);
    let mut offsets = Vec::new();
    let push = |bytes: &mut Vec<u8>, row: Row| {
        for v in row {
            bytes.extend_from_slice(&(v as f32).to_ne_bytes());
        }
    };
    while cursor < end {
        let a = cursor.max(start);
        let b = (cursor + length).min(end);
        if a < b {
            push(&mut result, sample(&line, a, fused));
            let lo = line.partition_point(|p| p[0] <= a);
            let hi = line.partition_point(|p| p[0] < b);
            result.extend_from_slice(&data[lo * 12..hi * 12]);
            push(&mut result, sample(&line, b, fused));
            offsets.push(result.len() / 12);
        }
        cursor += period;
    }
    if let Some(width) = half_width {
        // C4 projects each dash as a separate 3 x (2*n) matrix. Changing the
        // matrix size can change BLAS rounding at screen clip boundaries.
        let mut sides = Vec::with_capacity(result.len() * 2);
        let mut first = 0;
        for &end in &offsets {
            for dy in [-width, width] {
                for row in result[first * 12..end * 12].as_chunks::<12>().0 {
                    let y = f32::from_ne_bytes(row[4..8].try_into().unwrap()) + dy;
                    sides.extend_from_slice(&row[..4]);
                    sides.extend_from_slice(&y.to_ne_bytes());
                    sides.extend_from_slice(&row[8..]);
                }
            }
            first = end;
        }
        result = sides;
    }
    Ok(Some((PyBytes::new(py, &result), offsets)))
}

fn decode(data: &[u8]) -> Vec<Row> {
    data.as_chunks::<12>()
        .0
        .iter()
        .map(|row| {
            std::array::from_fn(|i| {
                f32::from_ne_bytes(row[i * 4..i * 4 + 4].try_into().unwrap()) as f64
            })
        })
        .collect()
}

// Preserve the two NumPy interpolation steps, including the rounding of
// fractional indices. Repeated nodes and non-finite paths use NumPy itself.
#[pyfunction]
pub fn sample_path<'py>(
    py: Python<'py>,
    data: &[u8],
    distances: Vec<f64>,
    fused: bool,
) -> Option<Bound<'py, PyBytes>> {
    if !data.len().is_multiple_of(12)
        || !(24..=12 * 512).contains(&data.len())
        || distances.len() > 2048
        || distances.iter().any(|v| !v.is_finite())
    {
        return None;
    }
    let line = decode(data);
    if line.iter().flatten().any(|v| !v.is_finite()) || line.windows(2).any(|w| w[0][0] >= w[1][0])
    {
        return None;
    }
    let mut out = Vec::with_capacity(distances.len() * 24);
    for x in distances {
        let hi = line.partition_point(|p| p[0] <= x);
        let (y, z) = if hi == 0 {
            (line[0][1], line[0][2])
        } else if hi == line.len() {
            (line[hi - 1][1], line[hi - 1][2])
        } else {
            let lo = hi - 1;
            let (a, b) = (line[lo], line[hi]);
            let idx = interpolate(1. / (b[0] - a[0]), x - a[0], lo as f64, fused);
            let t = idx - lo as f64;
            if t == 1. {
                (b[1], b[2])
            } else {
                (
                    interpolate(b[1] - a[1], t, a[1], fused),
                    interpolate(b[2] - a[2], t, a[2], fused),
                )
            }
        };
        for v in [x, y, z] {
            out.extend_from_slice(&v.to_ne_bytes());
        }
    }
    Some(PyBytes::new(py, &out))
}
