//! TURZX layout 2/3 road mesh. Build in design coordinates, in the same
//! painter's order as cluster_layout2_draw. Collect before touching rlgl so
//! an unsupported input can fall back without painting a partial layer.
use pyo3::prelude::*;

type Color = [u8; 4];
type Point = (f64, f64);
type Line = Vec<Point>;
type Lane = (Line, bool, f64);

// Keep the near plane below the bottom of layout 3, in sync with cluster_layout2.ROAD_NEAR_M.
const NEAR: f64 = -6.2;
const FAR: f64 = 92.;
const LEFT: f64 = 520.;
const WIDTH: f64 = 880.;
const EDGE: f64 = 0.16;

#[derive(Clone, Copy)]
struct Vertex {
    x: f64,
    y: f64,
    color: Color,
}

fn point(lateral: f64, f: f64) -> Point {
    let depth = 6.2 + f * 0.3;
    (960. + 520. * lateral / depth, 74. + 520. * 3.9 / depth)
}

fn vertex((x, y): Point, mut color: Color, opacity: f64) -> Vertex {
    let t = (x - LEFT) / WIDTH;
    let side = (t.min(1. - t) / EDGE).clamp(0., 1.);
    color[3] = (f64::from(color[3]) * (opacity * side)).round_ties_even() as u8;
    Vertex { x, y, color }
}

fn fade(f: f64, far: f64) -> f64 {
    let t = ((f - 40.) / (far - 40.)).clamp(0., 1.);
    1. - t * t * (3. - 2. * t)
}

fn lateral(line: &[Point], x: f64) -> Option<f64> {
    let &(start, first) = line.first()?;
    if x <= start {
        return Some(first);
    }
    // First point at or past x; interpolate the window ending there.
    // Same result as scanning windows in order, without the linear walk
    // on every sample of every ribbon.
    let idx = line.partition_point(|p| p.0 < x);
    if idx == 0 {
        return Some(first);
    }
    if idx >= line.len() {
        return line.last().map(|p| p.1);
    }
    let (a, y) = line[idx - 1];
    let (b, z) = line[idx];
    let t = if b - a <= 1e-6 { 0. } else { (x - a) / (b - a) };
    Some(y + (z - y) * t)
}

fn samples(start: f64, end: f64, dashed: bool) -> Vec<f64> {
    let (floor, scale): (f64, f64) = if dashed { (0.3, 0.03) } else { (0.5, 0.04) };
    let mut fs = Vec::with_capacity(if dashed { 16 } else { 96 });
    let mut x = start;
    while x <= end + 1e-6 {
        fs.push(x);
        x += floor.max((x + 2.) * scale);
    }
    if fs.last().is_some_and(|&x| x < end) {
        fs.push(end);
    }
    fs
}

/// The full road sample grid is constant; compute it once instead of
/// rebuilding the same Vec in road_surface and road_lines every frame.
fn full_samples() -> &'static [f64] {
    static FULL: std::sync::OnceLock<Vec<f64>> = std::sync::OnceLock::new();
    FULL.get_or_init(|| samples(NEAR, FAR, false))
}

/// The path ribbon sample grid is constant too.
fn path_samples() -> &'static [f64] {
    static PATH: std::sync::OnceLock<Vec<f64>> = std::sync::OnceLock::new();
    PATH.get_or_init(|| {
        let mut fs = Vec::with_capacity(96);
        let mut f = 1.5;
        while f <= 70. + 1e-6 {
            fs.push(f);
            f += 0.3_f64.max(f * 0.04);
        }
        fs
    })
}

#[derive(Default)]
#[pyclass(frozen)]
struct Mesh {
    vertices: Vec<Vertex>,
    // (reservation, end): preserve rlgl's original per-strip batch limits.
    strips: Vec<(i32, usize)>,
}

impl Mesh {
    fn with_capacity(vertices: usize, strips: usize) -> Self {
        Mesh {
            vertices: Vec::with_capacity(vertices),
            strips: Vec::with_capacity(strips),
        }
    }
}

impl Mesh {
    fn triangle(&mut self, a: Vertex, b: Vertex, c: Vertex) {
        let cross = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        if cross > 0. {
            self.vertices.extend([a, c, b]);
        } else if cross < 0. {
            self.vertices.extend([a, b, c]);
        }
    }

    fn strip(&mut self, rows: impl Iterator<Item = [Vertex; 2]>) {
        let mut previous: Option<[Vertex; 2]> = None;
        let mut count = 0;
        for pair in rows {
            if let Some([left, right]) = previous {
                self.triangle(left, right, pair[1]);
                self.triangle(left, pair[1], pair[0]);
                count += 6;
            }
            previous = Some(pair);
        }
        if count > 0 {
            self.strips.push((count, self.vertices.len()));
        }
    }

    fn ribbon(
        &mut self,
        line: &[Point],
        fs: &[f64],
        half_width: f64,
        color: Color,
        opacity: f64,
        path: bool,
    ) {
        self.ribbon_colored(line, fs, half_width, opacity, |f| {
            let alpha = if path {
                let t = ((f - 1.5) / (70. - 1.5)).clamp(0., 1.);
                if t < 0.7 {
                    0.55 + (0.14 - 0.55) * t / 0.7
                } else {
                    0.14 * (1. - (t - 0.7) / 0.3)
                }
            } else {
                fade(f, 95.)
            };
            (color, opacity * alpha)
        });
    }

    fn ribbon_colored(
        &mut self,
        line: &[Point],
        fs: &[f64],
        half_width: f64,
        _opacity: f64,
        color_at: impl Fn(f64) -> (Color, f64),
    ) {
        if line.is_empty() {
            return;
        }
        self.strip(fs.iter().map(|&f| {
            let center = lateral(line, f.max(0.)).unwrap_or_default();
            let (color, alpha) = color_at(f);
            [center - half_width, center + half_width]
                .map(|l| vertex(point(l, f), color, alpha))
        }));
    }
}

#[pyfunction]
fn road_surface(left: Line, right: Line, center: Line, color: Color) -> Mesh {
    let rows: Vec<_> = full_samples()
        .iter()
        .copied()
        .map(|f| {
            let x = f.max(0.);
            let (l, r) = match (lateral(&left, x), lateral(&right, x)) {
                (Some(a), Some(b)) if b - a >= 2. => (a, b),
                _ => {
                    let mid = lateral(&center, x).unwrap_or_default();
                    (mid - 5.4, mid + 5.4)
                }
            };
            let (first, y) = point(l - 0.3, f);
            let last = point(r + 0.3, f).0;
            let alpha = fade(f, FAR);
            [
                first,
                LEFT,
                LEFT + WIDTH * EDGE,
                LEFT + WIDTH - WIDTH * EDGE,
                LEFT + WIDTH,
                last,
            ]
            .map(|v| vertex((v.max(first).min(last), y), color, alpha))
        })
        .collect();
    let mut mesh = Mesh::with_capacity(rows.len() * 30, 5);
    for i in 0..5 {
        if rows.iter().any(|row| row[i + 1].x - row[i].x > 0.01) {
            mesh.strip(rows.iter().map(|row| [row[i], row[i + 1]]));
        }
    }
    mesh
}

fn lerp_color(a: Color, b: Color, t: f64) -> Color {
    let t = t.clamp(0., 1.);
    std::array::from_fn(|i| {
        (f64::from(a[i]) + (f64::from(b[i]) - f64::from(a[i])) * t).round_ties_even() as u8
    })
}

/// Planned-acceleration path colour, in step with cluster_layout2.path_accel_color: accelerating
/// keeps the accent teal, braking blends through amber (-1 m/s^2) to red (-1.7 m/s^2 and beyond).
fn path_color(accent: Color, warn: Color, red: Color, accel: Option<f64>) -> Color {
    match accel {
        None => accent,
        Some(a) if a >= 0. => accent,
        Some(a) if a >= -1. => lerp_color(accent, warn, a / -1.),
        Some(a) => lerp_color(warn, red, (a + 1.) / -0.7),
    }
}

#[pyfunction]
#[allow(clippy::too_many_arguments)]
fn road_lines(
    lanes: Vec<Lane>,
    edges: Vec<(Line, f64)>,
    path: Line,
    travel: f64,
    opacity: f64,
    lane_color: Color,
    accent: Color,
    path_accel: Line,
    warn: Color,
    red: Color,
) -> Mesh {
    let full = full_samples();
    let ribbons = lanes.len() + edges.len() + 1;
    let mut mesh = Mesh::with_capacity(ribbons * full.len() * 6, ribbons * 9);
    let phase = travel.rem_euclid(12.);
    let mut dashes = Vec::new();
    let mut start = ((NEAR + phase - 4.) / 12.).floor() * 12. - phase;
    while start < FAR {
        let (a, b) = (start.max(NEAR), (start + 4.).min(FAR));
        if b - a > 0.05 && fade(a, 95.) > 0. {
            dashes.push(samples(a, b, true));
        }
        start += 12.;
    }
    for (line, dashed, alpha) in lanes {
        if dashed {
            for fs in &dashes {
                mesh.ribbon(&line, fs, 0.15 * 0.5, lane_color, alpha, false);
            }
        } else {
            mesh.ribbon(&line, full, 0.16 * 0.5, lane_color, alpha, false);
        }
    }
    for (line, alpha) in edges {
        mesh.ribbon(&line, full, 0.12 * 0.5, lane_color, alpha * 0.45, false);
    }
    if opacity > 0. && path.len() >= 2 {
        mesh.ribbon_colored(&path, path_samples(), 0.85, opacity, |f| {
            let t = ((f - 1.5) / (70. - 1.5)).clamp(0., 1.);
            let alpha = if t < 0.7 {
                0.55 + (0.14 - 0.55) * t / 0.7
            } else {
                0.14 * (1. - (t - 0.7) / 0.3)
            };
            let accel = if path_accel.len() >= 2 {
                lateral(&path_accel, f)
            } else {
                None
            };
            // Braking opacity boost, in step with cluster_layout2.path_accel_alpha_scale: up to +90 %
            // at full red, so the distance fade does not wash the braking zone out.
            let boost = match accel {
                Some(a) if a < 0. => 1. + 0.9 * (a / -1.7).min(1.),
                _ => 1.,
            };
            (path_color(accent, warn, red, accel), opacity * alpha * boost)
        });
    }
    mesh
}

// A Python caller cannot construct this from integers. Resolve the exports
// of the imported binding itself and keep that library alive for every call.
#[pyclass(frozen, unsendable)]
struct Rlgl {
    _owner: Py<PyAny>,
    addresses: [usize; 5],
}

#[pyfunction]
fn bind_rlgl(py: Python<'_>) -> PyResult<Option<Rlgl>> {
    let ray = py.import("pyray")?;
    if ray.getattr("RL_TRIANGLES")?.extract::<i32>()? != 4 {
        return Ok(None);
    }
    let ffi = ray.getattr("ffi")?;
    let lib = ray.getattr("rl")?;
    let mut addresses = [0usize; 5];
    for (address, (name, signature)) in addresses.iter_mut().zip([
        ("rlCheckRenderBatchLimit", "_Bool(*)(int)"),
        ("rlBegin", "void(*)(int)"),
        (
            "rlColor4ub",
            "void(*)(unsigned char, unsigned char, unsigned char, unsigned char)",
        ),
        ("rlVertex2f", "void(*)(float, float)"),
        ("rlEnd", "void(*)()"),
    ]) {
        let ptr = ffi.call_method1("addressof", (&lib, name))?;
        let actual = ffi.call_method1("typeof", (&ptr,))?.getattr("cname")?;
        if !actual.eq(signature)? {
            return Ok(None);
        }
        let number = ffi.call_method1("cast", ("uintptr_t", ptr))?;
        *address = number.call_method0("__int__")?.extract()?;
        if *address == 0 {
            return Ok(None);
        }
    }
    Ok(Some(Rlgl {
        _owner: lib.unbind(),
        addresses,
    }))
}

#[pymethods]
impl Mesh {
    fn snapshot(&self) -> Vec<(f32, f32, Color)> {
        self.vertices
            .iter()
            .map(|v| (v.x as f32, v.y as f32, v.color))
            .collect()
    }

    /// Called synchronously on the renderer thread with an active context.
    fn draw(&self, gl: &Rlgl) {
        let functions = gl.addresses;
        // SAFETY: bind_rlgl checks every non-null C export and its CFFI
        // signature. Rlgl owns the library and is bound to this thread.
        unsafe {
            use std::mem::transmute;
            let check = transmute::<usize, unsafe extern "C" fn(i32) -> bool>(functions[0]);
            let begin = transmute::<usize, unsafe extern "C" fn(i32)>(functions[1]);
            let color = transmute::<usize, unsafe extern "C" fn(u8, u8, u8, u8)>(functions[2]);
            let vertex = transmute::<usize, unsafe extern "C" fn(f32, f32)>(functions[3]);
            let end = transmute::<usize, unsafe extern "C" fn()>(functions[4]);
            let mut first = 0;
            for &(count, last) in &self.strips {
                check(count);
                begin(4); // RL_TRIANGLES
                for v in &self.vertices[first..last] {
                    let [r, g, b, a] = v.color;
                    color(r, g, b, a);
                    vertex(v.x as f32, v.y as f32);
                }
                end();
                first = last;
            }
        }
    }
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(bind_rlgl, m)?)?;
    m.add_function(wrap_pyfunction!(road_surface, m)?)?;
    m.add_function(wrap_pyfunction!(road_lines, m)?)?;
    m.add_function(wrap_pyfunction!(headlights, m)?)?;
    m.add_function(wrap_pyfunction!(pack_atlas, m)?)?;
    Ok(())
}

// The headlight mesh goes between the background and lane strips. Keep its
// soft edges clipped to the current road, not the previous frame's geometry.
#[pyfunction]
fn headlights(left: Line, right: Line, beam: (f64, f64, f64), color: Color) -> Option<Mesh> {
    let (reach, spread, peak) = beam;
    if !reach.is_finite() || reach <= 5. {
        return None;
    }
    let start = 1.5;
    let mut rows = [[Vertex {
        x: 0.,
        y: 0.,
        color,
    }; 18]; 13];
    for k in 0..18 {
        let f = start + (reach - start) * (k as f64 / 17.).powf(1.3);
        let u = ((f - start) / (0.32 * reach - start)).clamp(0., 1.);
        let t = ((f - 0.32 * reach) / (0.68 * reach)).clamp(0., 1.);
        let brightness = peak * u * u * (3. - 2. * u) * (1. - t).powf(1.3) * fade(f, FAR);
        let width = 1. + (spread - 1.) * (f - start) / (reach - start);
        let road = lateral(&left, f)
            .zip(lateral(&right, f))
            .filter(|(a, b)| b - a >= 2.);
        for (i, row) in rows.iter_mut().enumerate() {
            let fraction = -1. + 2. * i as f64 / 12.;
            let across = if fraction.abs() <= 0.33 {
                1.
            } else {
                0.5 + 0.5 * (std::f64::consts::PI * (fraction.abs() - 0.33) / 0.67).cos()
            };
            let lat = fraction * width;
            let inside = road.map_or(1., |(l, r)| ((lat - l).min(r - lat) / 0.8).clamp(0., 1.));
            let (x, y) = point(lat, f);
            let mut rgba = color;
            rgba[3] =
                (f64::from(color[3]) * (brightness * across * inside)).round_ties_even() as u8;
            row[k] = Vertex { x, y, color: rgba };
        }
    }
    let mut mesh = Mesh::with_capacity(12 * 17 * 6, 12);
    for pair in rows.windows(2) {
        mesh.strip((0..18).map(|i| [pair[0][i], pair[1][i]]));
    }
    Some(mesh)
}

type Layout = (usize, usize, Vec<(usize, usize)>);

// Same shelf search and first-minimum tie break as sprite_atlas_layout.
// Store positions only when a width improves on the current minimum.
#[pyfunction]
fn pack_atlas(sizes: Vec<(usize, usize)>, align: usize, limit: usize) -> Option<Layout> {
    if sizes.is_empty()
        || sizes.len() > 1024
        || !(1..=limit).contains(&align)
        || limit > 4096
        || sizes.iter().any(|&(w, h)| w > limit || h > limit)
    {
        return None;
    }
    let up = |v: usize| v.div_ceil(align) * align + align;
    let cells: Vec<_> = sizes.iter().map(|&(w, h)| (up(w), up(h))).collect();
    let mut order: Vec<_> = (0..cells.len()).collect();
    order.sort_by_key(|&i| std::cmp::Reverse((cells[i].1, cells[i].0)));
    let mut best = None;
    let mut area = usize::MAX;
    let mut positions = vec![(0, 0); cells.len()];
    for width in (cells.iter().map(|c| c.0).max()?..=limit).step_by(align) {
        let (mut x, mut y, mut shelf) = (0, 0, 0);
        for &i in &order {
            let (w, h) = cells[i];
            if x + w > width {
                y += shelf;
                x = 0;
                shelf = 0;
            }
            positions[i] = (x, y);
            x += w;
            shelf = shelf.max(h);
        }
        let height = y + shelf;
        if height <= limit && width * height < area {
            best = Some((width, height, positions.clone()));
            area = width * height;
        }
    }
    best
}
