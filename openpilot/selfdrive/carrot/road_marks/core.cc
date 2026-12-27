// The pixel work of roadmarksd.py: the road camera picture laid flat on the road, what looks painted in it, and a map of
// that paint which follows the car. Plain C++ without other libraries; built by the SConscript next to it.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace {
constexpr int N = 768;                       // map cells per side, a ring in both directions
inline int md(long i) { int k = int(i % N); return k < 0 ? k + N : k; }
using Row = std::vector<float>;

float smooth(float v, float lo, float hi) { float t = std::clamp((v - lo) / (hi - lo), 0.f, 1.f); return t * t * (3 - 2 * t); }

// sliding maximum over 2 * r + 1 cells each way, in place; edges repeated. Doubled windows, whole rows at a time.
void widest(Row &a, int rows, int cols, int r) {
  static thread_local Row t; const int w = 2 * r + 1;
  t.resize(cols + 2 * r);
  for (int i = 0; i < rows; i++) {
    float *p = &a[size_t(i) * cols], *q = t.data(); std::fill(q, q + r, p[0]); std::copy(p, p + cols, q + r); std::fill(q + r + cols, q + cols + 2 * r, p[cols - 1]);
    int have = 1; for (; 2 * have <= w; have *= 2) for (int j = 0, n = cols + 2 * r - have; j < n; j++) q[j] = std::max(q[j], q[j + have]);
    for (int j = 0; j < cols; j++) p[j] = std::max(q[j], q[j + w - have]);
  }
  const int m = rows + 2 * r; t.resize(size_t(m) * cols); for (int i = 0; i < m; i++) std::copy_n(&a[size_t(std::clamp(i - r, 0, rows - 1)) * cols], cols, &t[size_t(i) * cols]);
  int have = 1; for (; 2 * have <= w; have *= 2) for (int i = 0; i + have < m; i++) { float *p = &t[size_t(i) * cols]; const float *q = p + size_t(have) * cols; for (int j = 0; j < cols; j++) p[j] = std::max(p[j], q[j]); }
  for (int i = 0; i < rows; i++) { const float *p = &t[size_t(i) * cols], *q = &t[size_t(i + w - have) * cols]; float *o = &a[size_t(i) * cols]; for (int j = 0; j < cols; j++) o[j] = std::max(p[j], q[j]); }
}
void narrowest(Row &a, int rows, int cols, int r) { for (float &v : a) v = -v; widest(a, rows, cols, r); for (float &v : a) v = -v; }
void box(const Row &a, Row &out, int rows, int cols, int r) {      // mean of (2 r + 1)^2, edges repeated
  Row t(a.size()); out.resize(a.size()); const float k = 1.f / (2 * r + 1);
  for (int i = 0; i < rows; i++) {
    const float *p = &a[i * cols]; float s = 0; for (int j = -r; j <= r; j++) s += p[std::clamp(j, 0, cols - 1)];
    for (int j = 0; j < cols; j++) { t[i * cols + j] = s * k; s += p[std::min(j + r + 1, cols - 1)] - p[std::max(j - r, 0)]; }
  }
  Row s(cols, 0.f);
  for (int i = -r; i <= r; i++) for (int j = 0; j < cols; j++) s[j] += t[std::clamp(i, 0, rows - 1) * cols + j];
  for (int i = 0; i < rows; i++) for (int j = 0; j < cols; j++) {
    out[i * cols + j] = s[j] * k; s[j] += t[std::min(i + r + 1, rows - 1) * cols + j] - t[std::max(i - r, 0) * cols + j];
  }
}

struct Core {
  int rows, cols; float cell, x0, side;
  std::vector<int32_t> at;            // four pixels per cell in the bright plane, one in the color plane; -1 not seen
  Row weight, luma, cb, cr, paint, yel, blu, seen;
  Row p, y, b, n, o, no;              // map: paint, its yellow and blue share; best look, every look, their weights
  long oi = 0, oj = 0; bool fresh = true;
  std::vector<int32_t> label;         // for parts()
  Core(int rows_, int cols_, float cell_, float x0_, float side_) : rows(rows_), cols(cols_), cell(cell_), x0(x0_), side(side_) {
    size_t k = size_t(rows) * cols; at.assign(k * 5, -1);
    for (Row *a : {&weight, &luma, &cb, &cr, &paint, &yel, &blu, &seen}) a->assign(k, 0.f);
    for (Row *a : {&p, &y, &b, &n, &o, &no}) a->assign(size_t(N) * N, 0.f);
  }
  void clear(size_t k) { p[k] = y[k] = b[k] = n[k] = o[k] = no[k] = 0.f; }
  void follow(float px, float py) {   // move the ring: cells that come in are empty
    long i0 = std::lround(px / cell) - N / 2, j0 = std::lround(py / cell) - N / 2;
    if (fresh || std::labs(i0 - oi) >= N || std::labs(j0 - oj) >= N) { for (size_t k = 0; k < p.size(); k++) clear(k); }
    else {
      for (long i = i0 > oi ? oi + N : i0; i < (i0 > oi ? i0 + N : oi); i++) for (int j = 0; j < N; j++) clear(size_t(md(i)) * N + j);
      for (long j = j0 > oj ? oj + N : j0; j < (j0 > oj ? j0 + N : oj); j++) for (int i = 0; i < N; i++) clear(size_t(i) * N + md(j));
    }
    oi = i0; oj = j0; fresh = false;
  }
};
int find(std::vector<int> &f, int a) { while (f[a] != a) a = f[a] = f[f[a]]; return a; }
}  // namespace

#ifdef RM_TIME
#include <chrono>
static double clk[8]; static auto tick = std::chrono::steady_clock::now();
static void lap(int i) { auto t = std::chrono::steady_clock::now(); if (i >= 0) clk[i] += std::chrono::duration<double, std::milli>(t - tick).count(); tick = t; }
extern "C" double *rm_clock() { return clk; }
#else
#define lap(i)
#endif
extern "C" {
void *rm_new(int rows, int cols, float cell, float x0, float side) { return new Core(rows, cols, cell, x0, side); }
void rm_free(void *h) { delete static_cast<Core *>(h); }
int rm_ring() { return N; }

// where each road cell lies in the picture: four places u, v (px) inside the cell, and how much to trust it (0: not seen)
void rm_place(void *h, const float *uv, const float *weight, int width, int height, int stride, int uv_stride) {
  Core &c = *static_cast<Core *>(h); const size_t k = c.weight.size();
  for (size_t i = 0; i < k; i++) {
    bool in = weight[i] > 0;
    for (int q = 0; q < 4 && in; q++) in = uv[8 * i + 2 * q] >= 0 && uv[8 * i + 2 * q] < width && uv[8 * i + 2 * q + 1] >= 0 && uv[8 * i + 2 * q + 1] < height;
    c.weight[i] = in ? weight[i] : 0.f; c.at[5 * i] = -1; if (!in) continue;
    for (int q = 0; q < 4; q++) c.at[5 * i + q] = int(uv[8 * i + 2 * q + 1]) * stride + int(uv[8 * i + 2 * q]);
    c.at[5 * i + 4] = int(uv[8 * i + 1]) / 2 * uv_stride + int(uv[8 * i]) / 2 * 2;
  }
}

// one picture. pose: x, y (m), heading (rad, left positive) on the ground; edge: per row the left and right limit (m, left
// positive) of what to look at, and those of the road itself; cars: x, y pairs whose place and shadow behind say nothing about the road; ref: usual color of this road
// (cb, cr over brightness). now: brightness, cb, cr of the road in this picture; then how far (m) ahead of where it is seen now the
// map has the paint, times the next number: how much paint says so.
void rm_see(void *h, const uint8_t *y, const uint8_t *uv, const float *pose, const float *edge, const float *cars, int ncars, const float *ref, float *now) {
  Core &c = *static_cast<Core *>(h); const int R = c.rows, C = c.cols; const size_t k = c.weight.size(); static thread_local Row a, soft, near_; lap(-1);
  std::vector<float> my, mb, mr; c.seen = c.weight;
  for (size_t i = 0; i < k; i++) {
    const int32_t *p = &c.at[5 * i];
    if (p[0] < 0) { c.luma[i] = -1; continue; }
    c.luma[i] = .25f * (y[p[0]] + y[p[1]] + y[p[2]] + y[p[3]]) - 16; float s = 1.f / (std::max(c.luma[i], 0.f) + 8); c.cb[i] = (uv[p[4]] - 128.f) * s; c.cr[i] = (uv[p[4] + 1] - 128.f) * s;
  }
  lap(0);
  for (int i = 0; i < R; i++) {       // cells out of the picture take the last one seen in their row, so nothing stands out there
    int mid = C / 2; float l = c.luma[i * C + mid] < 0 ? 0 : c.luma[i * C + mid], q = l;
    for (int j = mid; j < C; j++) { float &v = c.luma[i * C + j]; if (v < 0) { v = l; c.cb[i * C + j] = c.cr[i * C + j] = 0; } else l = v; }
    for (int j = mid; j >= 0; j--) { float &v = c.luma[i * C + j]; if (v < 0) { v = q; c.cb[i * C + j] = c.cr[i * C + j] = 0; } else q = v; }
    float x = c.x0 + (i + .5f) * c.cell;
    if (x < 22 && i % 3 == 0) for (int j = int((c.side - 2.5f) / c.cell); j < int((c.side + 2.5f) / c.cell); j += 3) if (c.weight[i * C + j] > 0) { my.push_back(c.luma[i * C + j]); mb.push_back(c.cb[i * C + j]); mr.push_back(c.cr[i * C + j]); }
  }
  auto part = [](std::vector<float> &v, float f) { if (v.empty()) return 0.f; size_t q = std::min(v.size() - 1, size_t(f * v.size())); std::nth_element(v.begin(), v.begin() + q, v.end()); return v[q]; };
  now[0] = part(my, .5f); now[1] = part(mb, .5f); now[2] = part(mr, .5f);
  const float base = std::max(now[0], 6.f), gray_b = std::clamp(now[1], ref[0] - .015f, ref[0] + .04f);
  lap(1); box(c.luma, soft, R, C, 1); box(c.cb, a, R, C, 1); c.cb.swap(a);
  for (size_t i = 0; i < k; i++) soft[i] += 60.f * std::abs(c.cb[i] - gray_b) * std::min(1.f, base / 40);      // yellow and blue paint stand out by color too
  a = soft; const int r = std::max(2, int(std::lround(.5f / c.cell))); narrowest(a, R, C, r); widest(a, R, C, r);      // what is left without anything narrower than 1 m
  lap(2); box(soft, near_, R, C, int(std::lround(1.5f / c.cell)));
  for (size_t i = 0; i < k; i++) {
    c.paint[i] = std::clamp(((soft[i] - a[i]) / (std::max(near_[i], .7f * base) + 7) - .05f) / .33f, 0.f, 1.f); float s = c.cb[i] - gray_b;
    c.yel[i] = smooth(-s, .05f, .11f); c.blu[i] = smooth(s, .10f, .22f);
  }
  lap(3);
  for (int i = 0; i < R; i++) {
    float x = c.x0 + (i + .5f) * c.cell;
    for (int j = 0; j < C; j++) { float l = (j + .5f) * c.cell - c.side; c.seen[i * C + j] *= std::clamp((edge[2 * i] - l) / .3f, 0.f, 1.f) * std::clamp((l - edge[2 * i + 1]) / .3f, 0.f, 1.f); }
    for (int q = 0; q < ncars; q++) {
      float cx = cars[2 * q], cy = cars[2 * q + 1]; if (x < cx - 1.2f) continue;
      float s = std::max(x / std::max(cx, 2.f), 1.f), lo = (cy - 1.4f) * (cy - 1.4f < 0 ? s : 1.f), hi = (cy + 1.4f) * (cy + 1.4f > 0 ? s : 1.f); int j0 = std::max(0, int((lo + c.side) / c.cell)), j1 = std::min(C, int((hi + c.side) / c.cell) + 1);
      for (int j = j0; j < j1; j++) c.seen[i * C + j] = 0;
    }
  }
  lap(4);
  // onto the map: the nearest look counts most
  const float px = pose[0], py = pose[1], co = std::cos(pose[2]), si = std::sin(pose[2]); c.follow(px + 14 * co, py + 14 * si); const float x1 = c.x0 + R * c.cell; float lo[2] = {1e9f, 1e9f}, hi[2] = {-1e9f, -1e9f};
  for (float x : {c.x0, x1}) for (float l : {-c.side, c.side}) { float q[2] = {px + co * x - si * l, py + si * x + co * l}; for (int d = 0; d < 2; d++) { lo[d] = std::min(lo[d], q[d]); hi[d] = std::max(hi[d], q[d]); } }
  float shift = 0, strong = 0; const int close = int((22 - c.x0) / c.cell);
  long i0 = std::max(c.oi, long(std::floor(lo[0] / c.cell))), i1 = std::min(c.oi + N, long(std::ceil(hi[0] / c.cell))), j0 = std::max(c.oj, long(std::floor(lo[1] / c.cell))), j1 = std::min(c.oj + N, long(std::ceil(hi[1] / c.cell)));
  for (long i = i0; i < i1; i++) {
    const float dx = (i + .5f) * c.cell - px; const size_t line = size_t(md(i)) * N; int jj = md(j0);
    for (long j = j0; j < j1; j++, jj = jj + 1 == N ? 0 : jj + 1) {
      const float dy = (j + .5f) * c.cell - py, u = (co * dx + si * dy - c.x0) / c.cell - .5f, v = (co * dy - si * dx + c.side) / c.cell - .5f; if (u < 0 || v < 0 || u >= R - 1 || v >= C - 1) continue;
      const int a0 = int(u), b0 = int(v); const size_t z = size_t(a0) * C + b0; const float fu = u - a0, fv = v - b0, w00 = (1 - fu) * (1 - fv), w01 = (1 - fu) * fv, w10 = fu * (1 - fv), w11 = fu * fv, w = w00 * c.seen[z] + w01 * c.seen[z + 1] + w10 * c.seen[z + C] + w11 * c.seen[z + C + 1]; if (w <= 1e-6f) continue;
      const float g = w00 * c.paint[z] + w01 * c.paint[z + 1] + w10 * c.paint[z + C] + w11 * c.paint[z + C + 1]; const size_t near = z + (fu > .5f ? C : 0) + (fv > .5f ? 1 : 0), m = line + jj;
      if (a0 < close && c.n[m] > 1e-5f) { const float t = ((1 - fv) * (c.paint[z + C] - c.paint[z]) + fv * (c.paint[z + C + 1] - c.paint[z + 1])) / c.cell; shift += (g - c.p[m]) * t; strong += t * t; }
      const float e = std::sqrt(w), k2 = w * w, f = e / (c.no[m] + e), q = k2 / (c.n[m] + k2); c.o[m] += (g - c.o[m]) * f; c.no[m] += e; c.p[m] += (g - c.p[m]) * q; c.y[m] += (g * c.yel[near] - c.y[m]) * q; c.b[m] += (g * c.blu[near] - c.b[m]) * q; c.n[m] = std::min(c.n[m] * .97f + k2, 40.f);
    }
  }
  now[3] = shift; now[4] = strong; lap(5);
}

// map values along places x, y (m): out gets 4 numbers each: paint, yellow, blue, seen (0 or 1)
void rm_read(void *h, const float *xy, int count, float *out) {
  Core &c = *static_cast<Core *>(h);
  for (int i = 0; i < count; i++) {
    const float u = xy[2 * i] / c.cell - .5f, v = xy[2 * i + 1] / c.cell - .5f; const long a = long(std::floor(u)), b = long(std::floor(v)); float s[4] = {0, 0, 0, 0};
    if (!c.fresh && a >= c.oi && b >= c.oj && a + 1 < c.oi + N && b + 1 < c.oj + N) for (int q = 0; q < 4; q++) {
      const size_t m = size_t(md(a + (q >> 1))) * N + md(b + (q & 1)); if (c.n[m] < 2e-6f) continue;
      const float w = ((q >> 1) ? u - a : 1 - (u - a)) * ((q & 1) ? v - b : 1 - (v - b)); s[0] += w * c.p[m]; s[1] += w * c.y[m]; s[2] += w * c.b[m]; s[3] += w;
    }
    for (int q = 0; q < 4; q++) out[4 * i + q] = s[q];
  }
}

// separate painted things in the box lo..hi (m). lines: x, y points along lane lines (m, heading) whose paint is left out.
// out, 16 numbers each: x, y, area (m2), sxx, sxy, syy (m2), yellow, blue, looks, trust, share on a lane line, number, box
int rm_parts(void *h, const float *lo, const float *hi, const float *lines, int nlines, float *out, int most) {
  Core &c = *static_cast<Core *>(h); if (c.fresh) return 0;
  const float cell = c.cell;
  const long i0 = std::max(c.oi, long(std::floor(lo[0] / cell))), i1 = std::min(c.oi + N, long(std::ceil(hi[0] / cell))), j0 = std::max(c.oj, long(std::floor(lo[1] / cell))), j1 = std::min(c.oj + N, long(std::ceil(hi[1] / cell)));
  const int R = int(i1 - i0), C = int(j1 - j0); if (R < 8 || C < 8) return 0;
  Row p(size_t(R) * C), b, top; for (int i = 0; i < R; i++) for (int j = 0; j < C; j++) {
    const size_t m = size_t(md(i0 + i)) * N + md(j0 + j); p[size_t(i) * C + j] = c.n[m] > 2e-6f ? c.p[m] : 0.f;
  }
  box(p, b, R, C, 1);
  auto val = [&](float x, float y) { int i = int(std::floor(x / cell - i0)), j = int(std::floor(y / cell - j0)); return i < 0 || j < 0 || i >= R || j >= C ? 0.f : b[size_t(i) * C + j]; };
  std::vector<uint8_t> thin(p.size(), 0);
  for (int k = 0; k < nlines; k++) {   // paint of the lane line itself: a narrow stripe across it
    const float *l = lines + 3 * k, nx = -std::sin(l[2]), ny = std::cos(l[2]); float peak = 0; int at = 0; for (int s = -6; s <= 6; s++) { float v = val(l[0] + nx * s * .04f, l[1] + ny * s * .04f); if (v > peak) { peak = v; at = s; } }
    if (peak < .15f) continue; int a = at, z = at; while (a > -20 && val(l[0] + nx * (a - 1) * .04f, l[1] + ny * (a - 1) * .04f) > .5f * peak) a--; while (z < 20 && val(l[0] + nx * (z + 1) * .04f, l[1] + ny * (z + 1) * .04f) > .5f * peak) z++;
    if ((z - a + 1) * .04f > .34f) continue;
    for (int s = a - 2; s <= z + 2; s++) { int i = int(std::floor((l[0] + nx * s * .04f) / cell - i0)), j = int(std::floor((l[1] + ny * s * .04f) / cell - j0)); if (i > 0 && j > 0 && i < R - 1 && j < C - 1) thin[size_t(i) * C + j] = 1; }
  }
  top = b; widest(top, R, C, std::max(2, int(std::lround(.6f / cell))));
  c.label.assign(p.size(), 0); std::vector<int> f(1, 0);
  for (int i = 0; i < R; i++) for (int j = 0; j < C; j++) {
    const size_t k = size_t(i) * C + j; if (b[k] < .22f || b[k] < .5f * top[k] || thin[k]) continue;
    int u = i ? c.label[k - C] : 0, l = j ? c.label[k - 1] : 0;
    if (!u && !l) { f.push_back(int(f.size())); c.label[k] = int(f.size()) - 1; } else if (u && l) { u = find(f, u); l = find(f, l); f[std::max(u, l)] = std::min(u, l); c.label[k] = std::min(u, l); } else c.label[k] = u ? u : l;
  }
  struct S { double x = 0, y = 0, xx = 0, xy = 0, yy = 0, ye = 0, bl = 0, pa = 0, lk = 0, tr = 0; int n = 0, side = 0, a = 1 << 30, b = -1, c = 1 << 30, d = -1; }; std::vector<S> st(f.size());
  for (int i = 0; i < R; i++) for (int j = 0; j < C; j++) {
    const size_t k = size_t(i) * C + j; if (!c.label[k]) continue; int l = c.label[k] = find(f, c.label[k]); S &s = st[l]; size_t m = size_t(md(i0 + i)) * N + md(j0 + j);
    s.n++; s.x += i; s.y += j; s.xx += double(i) * i; s.xy += double(i) * j; s.yy += double(j) * j; s.pa += c.p[m]; s.ye += c.y[m]; s.bl += c.b[m]; s.lk += c.o[m]; s.tr += c.n[m]; s.a = std::min(s.a, i); s.b = std::max(s.b, i); s.c = std::min(s.c, j); s.d = std::max(s.d, j);
    if (i && j && i < R - 1 && j < C - 1 && (thin[k - 1] || thin[k + 1] || thin[k - C] || thin[k + C])) s.side++;
  }
  int count = 0;
  for (size_t l = 1; l < st.size() && count < most; l++) {
    const S &s = st[l]; if (s.n * cell * cell < .12f) continue; const double x = s.x / s.n, y = s.y / s.n, e = cell * cell; float *o = out + 16 * count++;
    const float v[16] = {float((x + i0 + .5) * cell), float((y + j0 + .5) * cell), float(s.n * e), float((s.xx / s.n - x * x + 1 / 12.) * e), float((s.xy / s.n - x * y) * e), float((s.yy / s.n - y * y + 1 / 12.) * e), float(s.ye / std::max(s.pa, 1e-6)), float(s.bl / std::max(s.pa, 1e-6)), float(s.lk / s.n), float(s.tr / s.n), float(s.side) / s.n, float(l), float(s.a), float(s.b), float(s.c), float(s.d)}; std::memcpy(o, v, sizeof v);
  }
  return count;
}
}

// Posts: narrow upright things that stand on the road. rows: one line of floats per place of the foot: 12 picture rows (in
// halves) from just under the foot up in steps of 13 cm, how far the picture leans over one step, half pixels per metre there,
// first and last column to look at. out: column, row number, steps high, how clear, share of red. Returns how many.
extern "C" int rm_posts(const uint8_t *y, const uint8_t *uv, int width, int height, int stride, int uv_stride, const float *rows, int nrows, float *out, int most) {
  constexpr int B = 11, L = B + 6;         // one step under the foot, ten above it
  const int W = width / 2; int top = height, low = 0;
  for (int i = 0; i < nrows; i++) for (int k = 0; k <= B; k++) { int v = int(rows[L * i + k]); top = std::min(top, v); low = std::max(low, v); }
  top = std::max(top, 0); low = std::min(low, height / 2 - 1); if (low <= top) return 0;
  const int H = low - top; static thread_local std::vector<int32_t> a, r; a.assign(size_t(H + 1) * W, 0); r.assign(size_t(H + 1) * W, 0);
  for (int i = 0; i < H; i++) {            // sums down the columns
    const uint8_t *p = y + size_t(2 * (i + top)) * stride, *q = p + stride, *c = uv + size_t(i + top) * uv_stride;
    int32_t *o = &a[size_t(i + 1) * W], *e = &r[size_t(i + 1) * W]; const int32_t *n = o - W, *m = e - W;
    for (int j = 0; j < W; j++) { o[j] = n[j] + p[2 * j] + p[2 * j + 1] + q[2 * j] + q[2 * j + 1]; e[j] = m[j] + 2 * (c[2 * j + 1] - 128) + c[2 * j] - 128; }      // red, not yellow
  }
  static thread_local Row A, R, S; static thread_local std::vector<int32_t> on, red; int count = 0;
  A.resize(W); R.resize(W); S.resize(W); on.resize(W); red.resize(W);
  for (int i = 0; i < nrows; i++) {
    const float *f = rows + L * i, size = f[B + 2]; const int w = std::max(1, int(std::lround(.2f * size))), z = std::max(1, int(std::lround(.12f * size))), t = int(std::lround(.03f * size));
    const int lo = std::max(int(f[B + 3]), w + t + 1), hi = std::min(int(f[B + 4]), W - w - t - 2); if (hi <= lo) continue;
    std::fill(on.begin(), on.end(), 0); std::fill(red.begin(), red.end(), 0); std::fill(S.begin(), S.end(), 0.f);
    for (int k = 0; k < B; k++) {
      int v1 = std::clamp(int(std::lround(f[k])) - top, 0, H), v0 = std::clamp(int(std::lround(f[k + 1])) - top, 0, H); if (v1 <= v0) v0 = std::max(v1 - 1, 0);
      if (v1 <= v0) continue;
      const int32_t *p1 = &a[size_t(v1) * W], *p0 = &a[size_t(v0) * W], *q1 = &r[size_t(v1) * W], *q0 = &r[size_t(v0) * W]; const float n = 1.f / (v1 - v0);
      const int lean = int(std::lround(f[B + 1] * (k - .5f)));
      const float *P = A.data(), *Q = R.data(); const int from = std::max(lo, w + t + 1 - lean), to = std::min(hi, W - w - t - 2 - lean);
      float *__restrict aa = A.data(), *__restrict rr = R.data(), *__restrict ss = S.data(); int32_t *__restrict oo = on.data(), *__restrict ee = red.data();
      for (int j = from + lean - w - t; j < to + lean + w + t; j++) { aa[j] = float(p1[j] - p0[j]) * (n * .25f) - 16.f; rr[j] = float(q1[j] - q0[j]) * (n * .5f); }
      const int32_t bit = 1 << k;      // written so that the compiler does several places at once
      for (int j = from; j < to; j++) {
        const int g = j + lean;
        const float c = (P[g - t] + P[g] + P[g + t]) * (1 / 3.f), side = std::max(P[g - w], P[g + w]), e = std::max(Q[g - z], Q[g + z]), d = (Q[g - t] + Q[g] + Q[g + t]) * (1 / 3.f);
        const float bright = (c - side) / (side + 9.f), color = (d - e) / (std::max(c, 0.f) + 12.f), s = std::max(bright, 2.2f * color);
        oo[j] |= s > .2f ? bit : 0; ee[j] |= color > .08f ? bit : 0; ss[j] += std::min(s, 1.f);
      }
    }
    for (int j = lo; j < hi; j++) {
      const int m = on[j] >> 1; if ((m & 3) != 3 || (red[j] >> 1 & 3) % 3) continue;                    // from the foot, all red or not at all
      int high = 0, gaps = 0; for (int k = 0, off = 0; k < B - 1 && off < 2; k++) { if (m >> k & 1) { high = k + 1; gaps += off; off = 0; } else off++; }
      const bool striped = 3 * __builtin_popcount(red[j] >> 1 & ((1 << high) - 1)) >= high;       // its white bands may be lost before a white line
      if (high < 4 || high > 8 || gaps > (striped ? 2 : 0) || ((striped ? red[j] : on[j]) & 1)) continue;      // .5 .. 1 m, and nothing under or over it
      const float clear = S[j] / high; if (clear < S[j - 1] / high || clear < S[j + 1] / high) continue;
      if (count >= most) return count;
      float *o = out + 5 * count++; o[0] = float(j); o[1] = float(i); o[2] = float(high); o[3] = clear; o[4] = float(__builtin_popcount(red[j] >> 1 & ((1 << high) - 1))) / high;
    }
  }
  return count;
}

// The whole road at once: rows of the picture, each crossing the road, sampled at the same distances from the car's way.
// rows: u and v where the way is, how both change per metre to the left, a metre's width in pixels. at: metres left of the way.
// out, 3 per place: how much paint stands out there, how often a row could see it, its blue share against the road (-: yellow)
extern "C" void rm_comb(const uint8_t *y, const uint8_t *uv, int width, int low, int stride, int uv_stride, const float *rows, int nrows, const float *at, int nat, float base, float gray, float *out) {
  std::fill(out, out + 3 * size_t(nat), 0.f); const float tone = 60.f * std::min(1.f, base / 40);
  for (int i = 0; i < nrows; i++) {
    const float *r = rows + 5 * i, side = std::max(.3f, 3.f / std::max(r[4], 1.f));
    struct Spot { float l, cb, cr; };
    auto pick = [&](float d, Spot &c) {
      const float u = r[0] + r[2] * d, v = r[1] + r[3] * d; if (!(u >= 2 && v >= 2 && u < width - 3 && v < low - 2)) return -1e3f;
      const int a = int(u), b = int(v); const float f = u - a; const uint8_t *q = y + size_t(b) * stride + a, *z = uv + size_t(b / 2) * uv_stride + a / 2 * 2;
      const float l = q[0] + (q[1] - q[0]) * f - 16; c = {l, z[0] - 128.f, z[1] - 128.f}; return l + tone * std::abs(c.cb / (std::max(l, 0.f) + 8) - gray);
    };
    for (int j = 0; j < nat; j++) {
      Spot c{}, e1{}, e2{}, c1{}, c2{}; const float d = at[j], l = pick(d - side, e1), g = pick(d + side, e2); if (l < -500 || g < -500) continue;
      float m = pick(d, c); m = (2 * m + pick(d - .05f, c1) + pick(d + .05f, c2)) / 4;
      auto dark = [](const Spot &s) { return s.cb / (std::max(s.l, 0.f) + 8); };
      const float bright = (m - std::max(l, g)) / (std::max({l, g, .7f * base}) + 7), color = base > 30 ? 1.6f * (std::min(dark(e1), dark(e2)) - (2 * dark(c) + dark(c1) + dark(c2)) / 4) : 0.f;      // yellow beside a pale curb
      const float s = std::clamp((std::max(bright, color) - .05f) / .25f, 0.f, 1.f);
      out[3 * j] += s; out[3 * j + 1] += 1; out[3 * j + 2] += s * std::clamp((c.cr - c.cb - (e1.cr - e1.cb + e2.cr - e2.cb) / 2) / (std::max(c.l - (e1.l + e2.l) / 2, 0.f) + 8), -1.f, 1.f);
    }
  }
}

#ifdef RM_SOURCE
extern "C" const char *rm_source() { return RM_SOURCE; }      // the sum of this file, see build.sh
#endif
