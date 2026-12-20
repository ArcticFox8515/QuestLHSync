// Manual tracker-to-controller calibration, as OpenVR-SpaceCalibrator does it, but with the base stations as the result.
//
// A lighthouse tracker is held on (or worn with) a headset-native controller and moved about. Every sample pairs the
// tracker's pose in SteamVR's lighthouse space with the controller's pose in the headset's space. The yaw and shift
// that put the tracker closest to its fixed place on the controller (scale 1, tilt untouched) is the ideal alignment,
// and each station keeps its offset from the automatic rigid fit while all light assignments hold.
//
// Pure functions and plain data, so tests can run them without the driver.
#pragma once
#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "lightmap.h"

namespace manualcal {

constexpr int kSamples = 300;                      // accepted samples to finish with (SpaceCalibrator: 100 to 500)
constexpr int kRetryDrop = 50;                     // when the yaw isn't pinned: the least useful this many go, as many more come
constexpr double kNovelPos = 0.02, kNovelDeg = 5;  // m, deg: a controller pose this close to an accepted one adds nothing
constexpr double kMaxP95 = 0.06;                   // m: the tracker off its place on the controller, 95th percentile
constexpr double kYawSpread = 0.01;                // m: the rms error must rise this much with the yaw 5 deg off

struct Sample {
  V3 pt;  // tracker, lighthouse space
  V3 pc;  // controller, headset space
  M3 Rc;
};

// a controller pose that none accepted so far is within kNovelPos and kNovelDeg of
inline bool Novel(const std::vector<Sample> &have, const Sample &s) {
  for (const Sample &h : have)
    if (norm(h.pc - s.pc) < kNovelPos && RotDeg(h.Rc * T(s.Rc)) < kNovelDeg) return false;
  return true;
}

// the n samples that say least about the yaw go: the yaw comes from how far the controller travelled about the room,
// so those nearest the middle of where it was (the horizontal middle) matter least
inline void DropLeastUseful(std::vector<Sample> &v, size_t n) {
  if (v.empty() || n == 0) return;
  V3 m{0, 0, 0};
  for (const Sample &s : v) m = m + s.pc;
  m = m * (1.0 / v.size());
  std::vector<std::pair<double, size_t>> dist;
  for (size_t i = 0; i < v.size(); i++) dist.push_back({std::hypot(v[i].pc.x - m.x, v[i].pc.z - m.z), i});
  std::sort(dist.begin(), dist.end());
  std::vector<char> gone(v.size(), 0);
  for (size_t i = 0; i < std::min(n, v.size()); i++) gone[dist[i].second] = 1;
  std::vector<Sample> keep;
  for (size_t i = 0; i < v.size(); i++)
    if (!gone[i]) keep.push_back(v[i]);
  v.swap(keep);
}

struct Fit {
  bool ok = false;
  std::string why;
  double yaw = 0;
  V3 b, m;  // p_headset = Ry(yaw) p_lighthouse + b; m: the tracker's place in the controller's frame
  double median = 0, p95 = 0, max = 0;  // m
  int n = 0;
  bool more = false;  // rejected for want of spread: more, different samples could pin the yaw
};

namespace detail {
inline V3 RyV(double th, V3 p) {
  double c = std::cos(th), s = std::sin(th);
  return {c * p.x + s * p.z, p.y, -s * p.x + c * p.z};
}

struct Lin { V3 b, m; double cost; };

// for one yaw: the shift b and the place m by weighted least squares (W per residual component), and the cost
inline Lin SolveYaw(const std::vector<Sample> &S, const std::vector<double> &W, double th) {
  double N[6][6] = {}, r[6] = {}, yy = 0;
  for (size_t i = 0; i < S.size(); i++) {
    V3 q = RyV(th, S[i].pt);
    for (int k = 0; k < 3; k++) {
      double w = W[i * 3 + k], y = S[i].pc[k] - q[k], a[6] = {};
      a[k] = 1;
      for (int c = 0; c < 3; c++) a[3 + c] = -S[i].Rc.m[k][c];
      for (int u = 0; u < 6; u++) {
        if (!a[u]) continue;
        r[u] += w * a[u] * y;
        for (int v = 0; v < 6; v++) N[u][v] += w * a[u] * a[v];
      }
      yy += w * y * y;
    }
  }
  double M[6][6], x[6];
  for (int u = 0; u < 6; u++) {
    for (int v = 0; v < 6; v++) M[u][v] = N[u][v];
    M[u][u] += 1e-9;
    x[u] = r[u];
  }
  for (int u = 0; u < 6; u++) {  // Gaussian elimination with pivoting
    int p = u;
    for (int v = u + 1; v < 6; v++)
      if (std::fabs(M[v][u]) > std::fabs(M[p][u])) p = v;
    for (int c = 0; c < 6; c++) std::swap(M[u][c], M[p][c]);
    std::swap(x[u], x[p]);
    for (int v = u + 1; v < 6; v++) {
      double f = M[v][u] / M[u][u];
      for (int c = u; c < 6; c++) M[v][c] -= f * M[u][c];
      x[v] -= f * x[u];
    }
  }
  for (int u = 5; u >= 0; u--) {
    for (int c = u + 1; c < 6; c++) x[u] -= M[u][c] * x[c];
    x[u] /= M[u][u];
  }
  double cost = yy;
  for (int u = 0; u < 6; u++) cost -= x[u] * r[u];
  return {{x[0], x[1], x[2]}, {x[3], x[4], x[5]}, cost};
}

inline double Residual(const Sample &s, double th, const Lin &l) {  // m
  V3 e = RyV(th, s.pt) + l.b - s.pc - s.Rc * l.m;
  return norm(e);
}
}  // namespace detail

// The ideal alignment over the samples: yaw search, then iteratively reweighted least squares with a soft-L1 loss
// (1 cm scale), the weights per residual component. Rejected when the tracker isn't kept near its place (p95 over
// kMaxP95), or the yaw isn't pinned (the error doesn't rise with the yaw 5 deg off: too little movement), or the
// place on the controller is further than a metre (not the same hand).
inline Fit Calibrate(const std::vector<Sample> &all) {
  using namespace detail;
  Fit f;
  f.n = (int)all.size();
  if (all.size() < 30) { f.why = "too few samples"; return f; }
  size_t step = std::max<size_t>(1, (all.size() + 1499) / 1500);
  std::vector<Sample> S;
  for (size_t i = 0; i < all.size(); i += step) S.push_back(all[i]);
  std::vector<double> W(S.size() * 3, 1.0);
  double th = 0, best = 1e300;
  for (int d = -180; d < 180; d++) {
    double c = SolveYaw(S, W, d * kPi / 180).cost;
    if (c < best) { best = c; th = d * kPi / 180; }
  }
  Lin sol{};
  for (int iter = 0; iter < 12; iter++) {
    double lo = th - kPi / 60, hi = th + kPi / 60, g = (std::sqrt(5.0) - 1) / 2;
    double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo), f1 = SolveYaw(S, W, x1).cost, f2 = SolveYaw(S, W, x2).cost;
    for (int k = 0; k < 40; k++) {
      if (f1 < f2) { hi = x2; x2 = x1; f2 = f1; x1 = hi - g * (hi - lo); f1 = SolveYaw(S, W, x1).cost; }
      else { lo = x1; x1 = x2; f1 = f2; x2 = lo + g * (hi - lo); f2 = SolveYaw(S, W, x2).cost; }
    }
    th = (lo + hi) / 2;
    sol = SolveYaw(S, W, th);
    for (size_t i = 0; i < S.size(); i++) {
      V3 e = RyV(th, S[i].pt) + sol.b - S[i].pc - S[i].Rc * sol.m;
      for (int k = 0; k < 3; k++) W[i * 3 + k] = 1 / std::sqrt(1 + (e[k] * 100) * (e[k] * 100));
    }
  }
  std::vector<double> e;
  for (const Sample &s : all) e.push_back(Residual(s, th, sol));
  std::vector<double> sorted = e;
  std::sort(sorted.begin(), sorted.end());
  f.yaw = th; f.b = sol.b; f.m = sol.m;
  f.median = sorted[sorted.size() / 2];
  f.p95 = sorted[std::min(sorted.size() - 1, (size_t)(0.95 * sorted.size()))];
  f.max = sorted.back();
  auto rms = [&](double t) {  // the error at another yaw, shift and place refitted
    Lin l = SolveYaw(S, W, t);
    double s2 = 0;
    for (const Sample &s : S) { double r = Residual(s, t, l); s2 += r * r; }
    return std::sqrt(s2 / S.size());
  };
  double r0 = rms(th), rise = std::min(rms(th + 5 * kPi / 180), rms(th - 5 * kPi / 180)) - r0;
  if (!(f.p95 <= kMaxP95)) f.why = "the tracker doesn't stay in one place on the controller (p95 " + std::to_string(f.p95 * 100).substr(0, 4) + " cm)";
  else if (!(rise >= kYawSpread)) { f.why = "the yaw isn't pinned down: move the controller about more, and turn it"; f.more = true; }
  else if (norm(f.m) > 1.0) f.why = "the tracker is over a metre from the controller: not on the same hand?";
  else f.ok = true;
  return f;
}

// ---------------------------------------------------------------- the stations
struct Station {
  V3 ideal, offset;  // manual position and fixed correction in headset coordinates
  int light = 0;  // only meaningful within this reconstruction session
  bool recovering = false;  // offset is valid, but the old headset coordinates aren't
  bool hasTarget = true;  // a cold start has no in-session target to hold during recovery
};

class Lock {
 public:
  std::map<std::string, Station> st;
  unsigned generation = 0;

  bool active() const { return !st.empty(); }
  void Clear() { st.clear(); generation = 0; }

  void Begin(double yaw, V3 b, const std::map<std::string, V3> &raw, const LightMap &map) {
    st.clear();
    generation = map.generation;
    for (const auto &kv : raw) {
      Station s;
      s.ideal = detail::RyV(yaw, kv.second) + b;
      st[kv.first] = s;
    }
    Update(map);
  }

  // All stations share one rigid fit. Check every assignment before moving any pin.
  bool Update(const LightMap &map) {
    bool changed = false;
    if (generation != map.generation) {
      generation = map.generation;
      for (auto &[key,s] : st) if (s.light) {
        s.recovering = true;
        s.light = 0;
        changed = true;
      }
    }
    // After a pose break all IDs are new. A two-station fit may be mirrored;
    // wait for a third correspondence if we had one before the break.
    int pending = 0, matched = 0;
    bool resumed = false, assignmentsChanged = false;
    for (const auto &[key,s] : st) {
      if (s.light) resumed = true;
      V3 estimate;
      const int id = map.MatchedStation(key, estimate);
      if (s.light != id) assignmentsChanged = true;
      if (s.recovering) {
        ++pending;
        if (id) ++matched;
      }
    }
    if (!resumed && matched < std::min(3, pending)) return changed;
    for (auto &[key, s] : st) {
      V3 estimate;
      int id = map.MatchedStation(key, estimate);
      if (s.recovering) {
        if (!id) continue;
        s.ideal = estimate + s.offset;
        s.hasTarget = true;
        s.light = id;
        s.recovering = false;
        changed = true;
      } else if (assignmentsChanged) {
        s.light = id;
        if (id) s.offset = s.ideal - estimate;
        changed = true;
      } else if (id) s.ideal = estimate + s.offset;
    }
    return changed;
  }

  // The yaw and shift that put the raw places of the valid stations (at least two, SteamVR's now) on their ideal places
  bool Output(const std::map<std::string, V3> &raw, double &yaw, V3 &b, int *used = nullptr) const {
    std::vector<V3> p, q;
    // Once the new space is in use, don't mix in an unrecovered fourth pin.
    bool resumed = std::any_of(st.begin(), st.end(), [](const auto &kv) { return kv.second.light != 0; });
    for (const auto &kv : st) {
      if (!kv.second.hasTarget || (resumed && kv.second.recovering)) continue;
      auto r = raw.find(kv.first);
      if (r != raw.end()) { p.push_back(r->second); q.push_back(kv.second.ideal); }
    }
    if (used) *used = (int)p.size();
    if (p.size() < 2) return false;
    V3 ca, cb;
    for (size_t i = 0; i < p.size(); i++) { ca += p[i]; cb += q[i]; }
    ca = ca * (1.0 / p.size());
    cb = cb * (1.0 / p.size());
    double sn = 0, cs = 0;
    for (size_t i = 0; i < p.size(); i++) {
      V3 a = p[i] - ca, c = q[i] - cb;
      sn += c.x * a.z - c.z * a.x;
      cs += c.x * a.x + c.z * a.z;
    }
    if (std::hypot(sn, cs) < 0.01) return false;  // stations in a vertical line: no yaw
    yaw = std::atan2(sn, cs);
    b = cb - detail::RyV(yaw, ca);
    return true;
  }
};

}  // namespace manualcal
