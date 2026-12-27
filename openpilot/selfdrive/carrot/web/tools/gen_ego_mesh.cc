// The heavy part of gen_ego_mesh.py: gen_ego_mesh <in> <out> <gap m> <tolerance m>
// in: int32 corners, triangles; float32 xyz; int32 a, b, c. out: int32 corners, triangles; float32 xyz; int32 a, b, c; int32 nearest triangle of `in` per corner.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <queue>
#include <set>
#include <thread>
#include <vector>

struct V { double x, y, z; };
static V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static V operator*(V a, double k) { return {a.x * k, a.y * k, a.z * k}; }
static double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
static double len(V a) { return std::sqrt(dot(a, a)); }
struct T { int a, b, c; };
static const V MIDDLE = {0, 0, .9};
static const int THREADS = 6;
static const double EDGE = 6;     // how much more an open edge counts (there are none in a closed shell)

template <class F> static void parallel(int n, F work) {
  std::atomic<int> next{0};
  std::vector<std::thread> threads;
  for (int k = 0; k < THREADS; k++)
    threads.emplace_back([&] { for (int i; (i = next++) < n;) work(i); });
  for (auto &t : threads) t.join();
}

// The point of a triangle nearest to p (Ericson, Real-Time Collision Detection 5.1.5).
static V nearest(V p, V a, V b, V c) {
  V ab = b - a, ac = c - a, ap = p - a;
  double d1 = dot(ab, ap), d2 = dot(ac, ap);
  if (d1 <= 0 && d2 <= 0) return a;
  V bp = p - b;
  double d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 >= 0 && d4 <= d3) return b;
  double vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + ab * (d1 / (d1 - d3));
  V cp = p - c;
  double d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 >= 0 && d5 <= d6) return c;
  double vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + ac * (d2 / (d2 - d6));
  double va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
  double k = va + vb + vc;
  return std::fabs(k) < 1e-30 ? a : a + ab * (vb / k) + ac * (vc / k);
}

// The car seen from far away in one direction: the depth and the triangle of every pixel.
struct View {
  int n;
  double scale;
  V right, up, ahead;
  std::vector<float> depth;
  std::vector<int> triangle;

  View(const std::vector<V> &v, const std::vector<T> &t, int size, V direction) : n(size), scale(size / 6.6), ahead(direction), depth(size * size, 1e9f), triangle(size * size, -1) {
    right = cross(ahead, std::fabs(ahead.z) > .99 ? V{1, 0, 0} : V{0, 0, 1});
    right = right * (1 / len(right));
    up = cross(right, ahead);
    for (size_t i = 0; i < t.size(); i++) {
      double x[3], y[3], z[3];
      int k = 0;
      for (int q : {t[i].a, t[i].b, t[i].c}) { V p = place(v[q]); x[k] = p.x; y[k] = p.y; z[k++] = p.z; }
      double area = (x[1] - x[0]) * (y[2] - y[0]) - (x[2] - x[0]) * (y[1] - y[0]);
      if (std::fabs(area) < 1e-9) continue;
      int x0 = std::max(0, (int)std::floor(std::min({x[0], x[1], x[2]}))), x1 = std::min(n - 1, (int)std::ceil(std::max({x[0], x[1], x[2]})));
      int y0 = std::max(0, (int)std::floor(std::min({y[0], y[1], y[2]}))), y1 = std::min(n - 1, (int)std::ceil(std::max({y[0], y[1], y[2]})));
      for (int py = y0; py <= y1; py++) for (int px = x0; px <= x1; px++) {
        double cx = px + .5, cy = py + .5;
        double b = ((cx - x[0]) * (y[2] - y[0]) - (x[2] - x[0]) * (cy - y[0])) / area, c = ((x[1] - x[0]) * (cy - y[0]) - (cx - x[0]) * (y[1] - y[0])) / area;
        if (b < -1e-6 || c < -1e-6 || b + c > 1 + 1e-6) continue;
        float d = z[0] + b * (z[1] - z[0]) + c * (z[2] - z[0]);
        if (d < depth[py * n + px]) { depth[py * n + px] = d; triangle[py * n + px] = i; }
      }
    }
  }
  V place(V p) const { p = p - MIDDLE; return {dot(p, right) * scale + n / 2., dot(p, up) * scale + n / 2., dot(p, ahead)}; }
};

// Directions from all around, down to `low` (the z of the direction to the eye).
static std::vector<V> directions(int n, double low) {
  std::vector<V> out;
  for (int i = 0; i < n; i++) {
    double z = 1 - (i + .5) / n * (1 - low), a = i * 2.399963229728653, r = std::sqrt(std::max(0., 1 - z * z));
    out.push_back({-r * std::cos(a), -r * std::sin(a), -z});
  }
  return out;
}

// Garland and Heckbert: the squared distances to the planes around a corner.
struct Quadric {
  double a[10] = {}, weight = 0;
  void plane(V n, double d, double k) {
    double p[4] = {n.x, n.y, n.z, d};
    int q = 0;
    for (int i = 0; i < 4; i++) for (int j = i; j < 4; j++) a[q++] += k * p[i] * p[j];
    weight += k;
  }
  void add(const Quadric &o) { for (int i = 0; i < 10; i++) a[i] += o.a[i]; weight += o.weight; }
  double at(V p) const {
    return std::max(0., a[0] * p.x * p.x + 2 * a[1] * p.x * p.y + 2 * a[2] * p.x * p.z + 2 * a[3] * p.x + a[4] * p.y * p.y + 2 * a[5] * p.y * p.z + 2 * a[6] * p.y +
                        a[7] * p.z * p.z + 2 * a[8] * p.z + a[9]);
  }
  bool best(V &p) const {
    const V c0 = {a[0], a[1], a[2]}, c1 = {a[1], a[4], a[5]}, c2 = {a[2], a[5], a[7]}, b = {-a[3], -a[6], -a[8]};
    double d = dot(c0, cross(c1, c2));
    if (std::fabs(d) < 1e-4 * weight * weight * weight) return false;
    p = {dot(b, cross(c1, c2)) / d, dot(c0, cross(b, c2)) / d, dot(c0, cross(c1, b)) / d};
    return true;
  }
};
struct Merge { double cost; int a, b, stamp_a, stamp_b; V place; bool operator<(const Merge &o) const { return cost > o.cost; } };

static void simplify(std::vector<V> &v, std::vector<T> &t, double error) {
  std::vector<Quadric> quadric(v.size());
  std::vector<std::vector<int>> at(v.size());
  std::vector<char> dead(t.size(), 0);
  std::vector<int> stamp(v.size(), 0);
  std::vector<V> faced(t.size());
  std::map<std::pair<int, int>, int> edges;
  for (size_t i = 0; i < t.size(); i++) {
    int k[3] = {t[i].a, t[i].b, t[i].c};
    V n = cross(v[k[1]] - v[k[0]], v[k[2]] - v[k[0]]);
    double area = len(n);
    if (area < 1e-12) {                                    // flat, but there would be a hole without it
      for (int e = 0; e < 3; e++) { at[k[e]].push_back(i); if (k[e] != k[(e + 1) % 3]) edges[std::minmax(k[e], k[(e + 1) % 3])]++; }
      continue;
    }
    n = faced[i] = n * (1 / area);
    for (int e = 0; e < 3; e++) {
      quadric[k[e]].plane(n, -dot(n, v[k[0]]), area / 6);
      at[k[e]].push_back(i);
      edges[std::minmax(k[e], k[(e + 1) % 3])]++;
    }
  }
  for (size_t i = 0; i < t.size(); i++) if (!dead[i]) {    // open edges stay where they are
    int k[3] = {t[i].a, t[i].b, t[i].c};
    V n = cross(v[k[1]] - v[k[0]], v[k[2]] - v[k[0]]);
    if (len(n) < 1e-12) continue;
    n = n * (1 / len(n));
    for (int e = 0; e < 3; e++) {
      int a = k[e], b = k[(e + 1) % 3];
      V s = v[b] - v[a];
      double l = len(s);
      if (edges[std::minmax(a, b)] != 1 || l < 1e-9) continue;
      V m = cross(s * (1 / l), n);
      for (int q : {a, b}) {
        quadric[q].plane(m, -dot(m, v[a]), l * l * .5 * EDGE);
        quadric[q].weight -= l * l * .5 * (EDGE - 1);
      }
    }
  }
  std::priority_queue<Merge> queue;
  auto push = [&](int a, int b) {
    Quadric sum = quadric[a];
    sum.add(quadric[b]);
    V places[4] = {v[a], v[b], (v[a] + v[b]) * .5}, place = v[a], p;
    int n = 3;
    if (sum.best(p) && len(p - places[2]) < len(v[a] - v[b])) places[n++] = p;
    double cost = 1e30;
    for (int i = 0; i < n; i++) if (double e = sum.at(places[i]) / std::max(sum.weight, 1e-12); e < cost) { cost = e; place = places[i]; }
    queue.push({cost + 1e-9 * len(v[a] - v[b]), a, b, stamp[a], stamp[b], place});
  };
  for (auto &e : edges) push(e.first.first, e.first.second);
  while (!queue.empty()) {
    Merge m = queue.top();
    queue.pop();
    if (stamp[m.a] != m.stamp_a || stamp[m.b] != m.stamp_b) continue;
    if (m.cost > error * error) break;
    bool folds = false;
    std::set<int> near_a, near_b;
    for (int s : {m.a, m.b}) for (int i : at[s]) {
      if (dead[i]) continue;
      int k[3] = {t[i].a, t[i].b, t[i].c};
      for (int x : k) (s == m.a ? near_a : near_b).insert(x);
      auto has = [&](int q) { return k[0] == q || k[1] == q || k[2] == q; };
      if (folds || (has(m.a) && has(m.b))) continue;
      V now[3], then[3];
      for (int x = 0; x < 3; x++) { now[x] = v[k[x]]; then[x] = k[x] == m.a || k[x] == m.b ? m.place : now[x]; }
      V n = cross(now[1] - now[0], now[2] - now[0]), o = cross(then[1] - then[0], then[2] - then[0]);
      if (len(faced[i]) < .5) continue;
      double most = std::max({len(then[1] - then[0]), len(then[2] - then[1]), len(then[0] - then[2])}), was = std::max({len(now[1] - now[0]), len(now[2] - now[1]), len(now[0] - now[2])});
      folds = dot(n, o) < .5 * len(n) * len(o) || dot(faced[i], o) < .3 * len(o) || len(o) < 1e-10 ||
              (len(o) < .03 * most * most && len(o) * was * was < len(n) * most * most);      // nor into a splinter
    }
    int shared = 0;
    for (int x : near_a) shared += x != m.a && x != m.b && near_b.count(x);
    if (folds || shared > 2) continue;
    v[m.a] = m.place;
    quadric[m.a].add(quadric[m.b]);
    stamp[m.a]++;
    stamp[m.b] = -1000000000;
    for (int i : at[m.b]) {
      if (dead[i]) continue;
      if (t[i].a == m.a || t[i].b == m.a || t[i].c == m.a) { dead[i] = 1; continue; }
      for (int *x : {&t[i].a, &t[i].b, &t[i].c}) if (*x == m.b) *x = m.a;
      at[m.a].push_back(i);
    }
    at[m.b].clear();
    std::set<int> around;
    std::vector<int> left;
    for (int i : at[m.a]) if (!dead[i]) {
      left.push_back(i);
      for (int x : {t[i].a, t[i].b, t[i].c}) if (x != m.a) around.insert(x);
    }
    at[m.a] = left;
    for (int x : around) push(std::min(x, m.a), std::max(x, m.a));
  }
  std::vector<T> out;
  for (size_t i = 0; i < t.size(); i++) if (!dead[i]) out.push_back(t[i]);
  t = out;
}

// The distance to the car around it, and which triangle that is.
struct Grid {
  static constexpr double H = .012;
  static constexpr int NX = 462, NY = 212, NZ = 168;
  V from = {-2.77, -1.27, -.1};
  std::vector<float> d = std::vector<float>((size_t)NX * NY * NZ, 1e9f);
  std::vector<int> who = std::vector<int>((size_t)NX * NY * NZ, -1);
  size_t at(int x, int y, int z) const { return ((size_t)x * NY + y) * NZ + z; }
  V place(int x, int y, int z) const { return from + V{x * H, y * H, z * H}; }

  Grid(const std::vector<V> &v, const std::vector<T> &t, double reach) {
    const int slab = 14;
    parallel((NX + slab - 1) / slab, [&](int s) {
      const int lo = s * slab, hi = std::min(NX, lo + slab) - 1;
      for (size_t i = 0; i < t.size(); i++) {
        const V a = v[t[i].a], b = v[t[i].b], c = v[t[i].c];
        auto range = [&](double p, double q, double r, double o, int n, int &x0, int &x1) {
          x0 = std::max(0, (int)std::ceil((std::min({p, q, r}) - reach - o) / H));
          x1 = std::min(n - 1, (int)std::floor((std::max({p, q, r}) + reach - o) / H));
        };
        int x0, x1, y0, y1, z0, z1;
        range(a.x, b.x, c.x, from.x, NX, x0, x1);
        x0 = std::max(x0, lo);
        x1 = std::min(x1, hi);
        if (x0 > x1) continue;
        range(a.y, b.y, c.y, from.y, NY, y0, y1);
        range(a.z, b.z, c.z, from.z, NZ, z0, z1);
        for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) for (int z = z0; z <= z1; z++) {
          V p = place(x, y, z);
          float l = len(p - nearest(p, a, b, c));
          if (size_t k = at(x, y, z); l < d[k]) { d[k] = l; who[k] = i; }
        }
      }
    });
  }
};

int main(int argc, char **argv) {
  FILE *file = argc == 5 ? std::fopen(argv[1], "rb") : nullptr;
  int head[2];
  if (!file || std::fread(head, 4, 2, file) != 2) return 1;
  std::vector<float> raw(head[0] * 3);
  std::vector<T> t(head[1]);
  if (std::fread(raw.data(), 4, raw.size(), file) != raw.size() || std::fread(t.data(), 12, t.size(), file) != t.size()) return 1;
  std::fclose(file);
  std::vector<V> v(head[0]);
  for (size_t i = 0; i < v.size(); i++) v[i] = {raw[3 * i], raw[3 * i + 1], raw[3 * i + 2]};
  const double gap = std::atof(argv[3]) / 2;

  Grid grid(v, t, gap + 3 * Grid::H);
  const int NX = grid.NX, NY = grid.NY, NZ = grid.NZ;
  // Outside is where a ball of the size of the gaps gets to: panel gaps, the grille and the inside are closed by that.
  std::vector<char> out(grid.d.size(), 0);
  std::vector<int> todo = {0};
  out[0] = 1;
  const int step[3] = {NY * NZ, NZ, 1};
  while (!todo.empty()) {
    int k = todo.back(), x = k / step[0], y = k / NZ % NY, z = k % NZ;
    todo.pop_back();
    auto go = [&](int q) { if (!out[q] && grid.d[q] > gap) { out[q] = 1; todo.push_back(q); } };
    if (x > 0) go(k - step[0]);
    if (x < NX - 1) go(k + step[0]);
    if (y > 0) go(k - step[1]);
    if (y < NY - 1) go(k + step[1]);
    if (z > 0) go(k - 1);
    if (z < NZ - 1) go(k + 1);
  }
  // Surface nets on the ball's surface.
  auto value = [&](int k) { return out[k] ? (double)grid.d[k] - gap : std::min((double)grid.d[k] - gap, -1e-4); };
  std::vector<int> name(grid.d.size(), -1);
  std::vector<V> w;
  std::vector<int> cell;
  for (int x = 0; x < NX - 1; x++) for (int y = 0; y < NY - 1; y++) for (int z = 0; z < NZ - 1; z++) {
    const int k = grid.at(x, y, z);
    double g[8];
    int sign = 0;
    for (int c = 0; c < 8; c++) sign += (g[c] = value(k + (c & 1 ? step[0] : 0) + (c & 2 ? step[1] : 0) + (c & 4 ? 1 : 0))) > 0;
    if (!sign || sign == 8) continue;
    V sum = {0, 0, 0};
    int n = 0;
    for (int c = 0; c < 8; c++) for (int bit : {1, 2, 4}) if (!(c & bit) && (g[c] > 0) != (g[c | bit] > 0)) {
      double s = g[c] / (g[c] - g[c | bit]);
      sum = sum + V{(c & 1) + (bit == 1 ? s : 0), ((c >> 1) & 1) + (bit == 2 ? s : 0), ((c >> 2) & 1) + (bit == 4 ? s : 0)};
      n++;
    }
    name[k] = w.size();
    w.push_back(grid.place(x, y, z) + sum * (Grid::H / n));
    cell.push_back(k);
  }
  std::vector<T> f;
  for (int x = 1; x < NX - 1; x++) for (int y = 1; y < NY - 1; y++) for (int z = 1; z < NZ - 1; z++) {
    const int k = grid.at(x, y, z);
    for (int a = 0; a < 3; a++) {
      const int u = step[(a + 1) % 3], s = step[(a + 2) % 3];
      const bool here = value(k) > 0, there = value(k + step[a]) > 0;
      if (here == there) continue;
      int q[4] = {name[k], name[k - u], name[k - u - s], name[k - s]};
      if (here) std::swap(q[1], q[3]);
      f.push_back({q[0], q[1], q[2]});
      f.push_back({q[0], q[2], q[3]});
    }
  }
  // Back in by the size of the ball: every corner to the nearest place of the car.
  std::vector<int> who(w.size(), -1);
  std::vector<std::set<int>> next(w.size());
  for (T x : f) for (auto [a, b] : {std::pair{x.a, x.b}, {x.b, x.c}, {x.c, x.a}}) { next[a].insert(b); next[b].insert(a); }
  auto pull = [&](double most) {
    parallel((w.size() + 999) / 1000, [&](int s) {
      for (size_t i = s * 1000; i < std::min(w.size(), (size_t)(s + 1) * 1000); i++) {
        V r = (w[i] - grid.from) * (1 / Grid::H), best = w[i];
        double least = 1e9;
        const int x = std::clamp((int)r.x, 1, NX - 3), y = std::clamp((int)r.y, 1, NY - 3), z = std::clamp((int)r.z, 1, NZ - 3);
        for (int a = -1; a < 3; a++) for (int b = -1; b < 3; b++) for (int c = -1; c < 3; c++) {
          int k = grid.who[grid.at(x + a, y + b, z + c)];
          if (k < 0) continue;
          V q = nearest(w[i], v[t[k].a], v[t[k].b], v[t[k].c]);
          if (double l = len(q - w[i]); l < least) { least = l; best = q; who[i] = k; }
        }
        if (least < most) w[i] = best;
      }
    });
  };
  auto even = [&](double k) {
    std::vector<V> now = w;
    for (size_t i = 0; i < w.size(); i++) {
      V sum = {0, 0, 0};
      for (int q : next[i]) sum = sum + w[q];
      now[i] = w[i] + (sum * (1. / next[i].size()) - w[i]) * k;
    }
    w = now;
  };
  pull(1);
  for (int i = 0; i < 6; i++) { even(.5); pull(.004); }
  even(.5);
  even(-.52);
  even(.5);
  std::printf("shell: %zu corners, %zu triangles\n", w.size(), f.size());
  simplify(w, f, std::atof(argv[4]));

  // Nobody sees the rest: from below, behind the wheels.
  std::vector<std::atomic<int>> seen(f.size());
  for (auto &s : seen) s = 0;
  const auto all = directions(200, .03);
  parallel(all.size(), [&](int i) {
    std::vector<T> facing;                                 // both sides of a sheet lie in one place: only that towards us
    std::vector<int> which;
    for (size_t k = 0; k < f.size(); k++) if (dot(cross(w[f[k].b] - w[f[k].a], w[f[k].c] - w[f[k].a]), all[i]) < 0) { facing.push_back(f[k]); which.push_back(k); }
    View view(w, facing, 1400, all[i]);
    for (int k : view.triangle) if (k >= 0) seen[which[k]]++;
  });
  std::vector<T> shown;
  for (size_t i = 0; i < f.size(); i++) if (seen[i] > 4) shown.push_back(f[i]);
  std::printf("seen: %zu of %zu\n", shown.size(), f.size());
  f = shown;

  std::vector<int> place(w.size(), -1), from;
  std::vector<float> xyz;
  for (T &x : f) for (int *q : {&x.a, &x.b, &x.c}) {
    if (place[*q] < 0) {
      place[*q] = from.size();
      from.push_back(who[*q]);
      for (double c : {w[*q].x, w[*q].y, w[*q].z}) xyz.push_back(c);
    }
    *q = place[*q];
  }
  std::printf("light: %zu corners, %zu triangles\n", from.size(), f.size());
  file = std::fopen(argv[2], "wb");
  if (!file) return 1;
  int sizes[2] = {(int)from.size(), (int)f.size()};
  std::fwrite(sizes, 4, 2, file);
  std::fwrite(xyz.data(), 4, xyz.size(), file);
  std::fwrite(f.data(), 12, f.size(), file);
  std::fwrite(from.data(), 4, from.size(), file);
  return std::fclose(file) ? 1 : 0;
}
