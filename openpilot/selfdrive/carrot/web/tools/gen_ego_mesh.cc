// The heavy part of gen_ego_mesh.py: gen_ego_mesh <in> <out> <tolerance mm>
// in: int32 corners, triangles, objects; float32 xyz; int32 a, b, c, object; float32 tolerance factor per object.
// out: int32 corners, triangles; float32 xyz; int32 a, b, c, object; float32 sky per corner of each triangle (0..1).
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <queue>
#include <set>
#include <thread>
#include <tuple>
#include <vector>

struct V { double x, y, z; };
static V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static V operator*(V a, double k) { return {a.x * k, a.y * k, a.z * k}; }
static double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
static double len(V a) { return std::sqrt(dot(a, a)); }
struct T { int a, b, c, object; };
static const V MIDDLE = {0, 0, .9};
static const int THREADS = 6;

template <class F> static void parallel(int n, F work) {
  std::atomic<int> next{0};
  std::vector<std::thread> threads;
  for (int k = 0; k < THREADS; k++)
    threads.emplace_back([&, k] { for (int i; (i = next++) < n;) work(i, k); });
  for (auto &t : threads) t.join();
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
  std::map<std::pair<int, int>, int> edges;
  for (size_t i = 0; i < t.size(); i++) {
    int k[3] = {t[i].a, t[i].b, t[i].c};
    V n = cross(v[k[1]] - v[k[0]], v[k[2]] - v[k[0]]);
    double area = len(n);
    if (area < 1e-12) { dead[i] = 1; continue; }
    n = n * (1 / area);
    for (int e = 0; e < 3; e++) {
      quadric[k[e]].plane(n, -dot(n, v[k[0]]), area / 6);
      at[k[e]].push_back(i);
      edges[std::minmax(k[e], k[(e + 1) % 3])]++;
    }
  }
  for (size_t i = 0; i < t.size(); i++) if (!dead[i]) {    // open edges stay where they are
    int k[3] = {t[i].a, t[i].b, t[i].c};
    V n = cross(v[k[1]] - v[k[0]], v[k[2]] - v[k[0]]);
    n = n * (1 / len(n));
    for (int e = 0; e < 3; e++) {
      int a = k[e], b = k[(e + 1) % 3];
      V s = v[b] - v[a];
      double l = len(s);
      if (edges[std::minmax(a, b)] != 1 || l < 1e-9) continue;
      V m = cross(s * (1 / l), n);
      quadric[a].plane(m, -dot(m, v[a]), l * l * .5);
      quadric[b].plane(m, -dot(m, v[a]), l * l * .5);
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
      folds = dot(n, o) < .5 * len(n) * len(o) || len(o) < 1e-10;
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

int main(int argc, char **argv) {
  FILE *file = argc == 4 ? std::fopen(argv[1], "rb") : nullptr;
  int head[3];
  if (!file || std::fread(head, 4, 3, file) != 3) return 1;
  std::vector<float> raw(head[0] * 3), factor(head[2]);
  std::vector<T> t(head[1]);
  if (std::fread(raw.data(), 4, raw.size(), file) != raw.size() || std::fread(t.data(), 16, t.size(), file) != t.size() ||
      std::fread(factor.data(), 4, factor.size(), file) != factor.size()) return 1;
  std::fclose(file);
  std::vector<V> v(head[0]);
  for (size_t i = 0; i < v.size(); i++) v[i] = {raw[3 * i], raw[3 * i + 1], raw[3 * i + 2]};

  // What can be seen from outside.
  std::vector<std::atomic<int>> seen(t.size());
  for (auto &s : seen) s = 0;
  const auto all = directions(140, -.12);
  parallel(all.size(), [&](int i, int) {
    View view(v, t, 1500, all[i]);
    for (int k : view.triangle) if (k >= 0) seen[k]++;
  });
  std::vector<std::vector<T>> objects(head[2]);
  for (size_t i = 0; i < t.size(); i++) if (seen[i] >= 2) objects[t[i].object].push_back(t[i]);

  std::vector<std::vector<V>> corners(head[2]);
  parallel(head[2], [&](int o, int) {
    std::map<std::tuple<long, long, long>, int> known;
    auto &w = corners[o];
    auto same = [&](int i) {    // corners in one place are one corner
      auto [it, fresh] = known.try_emplace({std::lround(v[i].x * 2e4), std::lround(v[i].y * 2e4), std::lround(v[i].z * 2e4)}, (int)w.size());
      if (fresh) w.push_back(v[i]);
      return it->second;
    };
    std::vector<T> s;
    for (T &x : objects[o]) {
      T y = {same(x.a), same(x.b), same(x.c), o};
      if (y.a != y.b && y.b != y.c && y.a != y.c) s.push_back(y);
    }
    simplify(w, s, std::atof(argv[3]) * 1e-3 * factor[o]);
    objects[o] = s;
  });
  std::vector<V> out;
  std::vector<T> triangles;
  for (int o = 0; o < head[2]; o++) {
    std::vector<int> place(corners[o].size(), -1);
    for (T x : objects[o]) {
      for (int *q : {&x.a, &x.b, &x.c}) {
        if (place[*q] < 0) { place[*q] = out.size(); out.push_back(corners[o][*q]); }
        *q = place[*q];
      }
      triangles.push_back(x);
    }
  }

  // How much of the sky each corner sees.
  const auto sky = directions(180, .02);
  std::vector<std::vector<float>> open(THREADS, std::vector<float>(triangles.size() * 3, 0));
  parallel(sky.size(), [&](int i, int thread) {
    View view(out, triangles, 900, sky[i]);
    for (size_t q = 0; q < triangles.size(); q++) {
      int k[3] = {triangles[q].a, triangles[q].b, triangles[q].c};
      V n = cross(out[k[1]] - out[k[0]], out[k[2]] - out[k[0]]), middle = (out[k[0]] + out[k[1]] + out[k[2]]) * (1 / 3.);
      if (len(n) < 1e-14) continue;
      n = n * (1 / len(n));
      double facing = -dot(n, view.ahead);
      if (facing <= .02) continue;
      for (int j = 0; j < 3; j++) {
        V p = view.place(out[k[j]] * .8 + middle * .2 + n * .012);
        int x = p.x, y = p.y;
        if (x < 0 || y < 0 || x >= view.n || y >= view.n || view.depth[y * view.n + x] > p.z - .012) open[thread][3 * q + j] += facing;
      }
    }
  });
  std::vector<float> light(triangles.size() * 3, 0), place;
  for (auto &part : open) for (size_t i = 0; i < light.size(); i++) light[i] += part[i] * 2 / sky.size();
  for (V p : out) { place.push_back(p.x); place.push_back(p.y); place.push_back(p.z); }

  file = std::fopen(argv[2], "wb");
  if (!file) return 1;
  int sizes[2] = {(int)out.size(), (int)triangles.size()};
  std::fwrite(sizes, 4, 2, file);
  std::fwrite(place.data(), 4, place.size(), file);
  std::fwrite(triangles.data(), 16, triangles.size(), file);
  std::fwrite(light.data(), 4, light.size(), file);
  return std::fclose(file) ? 1 : 0;
}
