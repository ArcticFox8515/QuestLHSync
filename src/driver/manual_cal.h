// Manual tracker-to-controller calibration, as OpenVR-SpaceCalibrator does it, but with the base stations as the result.
//
// A lighthouse tracker is held on (or worn with) a headset-native controller and moved about. Every sample pairs the
// tracker's pose in SteamVR's lighthouse space with the controller's pose in the headset's space. The yaw and shift
// that put the tracker closest to its fixed place on the controller (scale 1, tilt untouched) is the ideal alignment,
// and the base stations in it are the ideal base stations: each keeps its ideal place (Lock) however the optical
// estimate of the stations wanders about, and the transform lighthouse devices get comes from them.
//
// Pure functions and plain data, so tests can run them without the driver.
#pragma once
#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "mathx.h"

namespace manualcal {

constexpr int kSamples = 300;                      // accepted samples to finish with (SpaceCalibrator: 100 to 500)
constexpr int kRetryDrop = 50;                     // when the yaw isn't pinned: the least useful this many go, as many more come
constexpr double kNovelPos = 0.02, kNovelDeg = 5;  // m, deg: a controller pose this close to an accepted one adds nothing
constexpr double kMaxP95 = 0.06;                   // m: the tracker off its place on the controller, 95th percentile
constexpr double kYawSpread = 0.01;                // m: the rms error must rise this much with the yaw 5 deg off
constexpr double kHold = 0.10;                     // m: a found station this near its ideal place or its first-found place stays put
constexpr double kRawTol = 0.03;                   // m: SteamVR's station-to-station distances against the calibration's
constexpr int kFoundSupport = 10;                  // sightings that fit a station for its optical place to count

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
  V3 raw0;           // SteamVR's pose at the calibration
  V3 ideal;          // where it is in the headset's space: the ideal alignment's, followed through jumps
  V3 f0;             // its optical place when last pinned, once found
  bool has_f0 = false;
  bool valid = true;
};

// What each station is held at. A found station within kHold of its ideal place (it circles about it) or of f0 (it
// jitters about where it was first found) stays; further, the headset's space moved and the ideal place moves with
// it by as much as the station did. A station SteamVR itself moves (its distances to the others change) is dropped.
class Lock {
 public:
  using Log = std::function<void(const std::string &)>;
  std::map<std::string, Station> st;

  bool active() const { return !st.empty(); }
  void Clear() { st.clear(); }

  // yaw, b: the ideal alignment; raw: the stations SteamVR has now; found: those with an optical place now
  void Begin(double yaw, V3 b, const std::map<std::string, V3> &raw, const std::map<std::string, V3> &found) {
    st.clear();
    for (const auto &kv : raw) {
      Station s;
      s.raw0 = kv.second;
      s.ideal = detail::RyV(yaw, kv.second) + b;
      auto f = found.find(kv.first);
      if (f != found.end()) { s.f0 = f->second; s.has_f0 = true; }
      st[kv.first] = s;
    }
  }

  // Once a second. raw: SteamVR's stations now; found: the optical places of those with support now.
  // info(serial, text): what was done, for the recording.
  // follow: the headset's space may have moved (a pose break, a jump in the Quest's tracking). Without it the ideal
  // places stay as calibrated, whatever the optical places do: they wander by 0.2 m or more along the line of sight to
  // a station when the head has hardly moved, and that is no reason to touch a calibration.
  void Update(const std::map<std::string, V3> &raw, const std::map<std::string, V3> &found, const Log &log,
              const std::function<void(const std::string &, const char *, V3, double, double)> &info = {},
              bool follow = true) {
    std::vector<std::string> bad;  // by SteamVR's own distances, all at once
    for (auto &a : st) {
      if (!a.second.valid || !raw.count(a.first)) continue;
      int pairs = 0, off = 0;
      for (auto &b : st) {
        if (&a == &b || !b.second.valid || !raw.count(b.first)) continue;
        pairs++;
        double now = norm(raw.at(a.first) - raw.at(b.first)), was = norm(a.second.raw0 - b.second.raw0);
        off += std::fabs(now - was) > kRawTol;
      }
      if (pairs && off == pairs) bad.push_back(a.first);
    }
    for (const std::string &s : bad) {
      st[s].valid = false;
      log("manual calibration: base station " + s + " moved in SteamVR: its pinned place is dropped");
    }
    for (auto &kv : st) {
      Station &s = kv.second;
      auto f = found.find(kv.first);
      if (!s.valid || f == found.end()) continue;
      V3 p = f->second;
      double di = norm(p - s.ideal), d0 = s.has_f0 ? norm(p - s.f0) : 0;
      const char *what = "hold";
      if (!follow) {  // nothing moves the ideal places; f0 follows the optical place, so a later move is measured from here
        s.f0 = p;
        s.has_f0 = true;
      } else if (!s.has_f0) {  // found for the first time since the calibration
        if (di < kHold) { s.f0 = p; s.has_f0 = true; what = "first"; }
        else { s.valid = false; what = "dropped"; log("manual calibration: base station " + kv.first + " was found far from its pinned place: dropped"); }
      } else if (std::min(di, d0) >= kHold) {
        s.ideal = s.ideal + (p - s.f0);
        s.f0 = p;
        what = "moved";
      }
      if (info) info(kv.first, what, p, di, d0);
    }
  }

  // The yaw and shift that put the raw places of the valid stations (at least two, SteamVR's now) on their ideal places
  bool Output(const std::map<std::string, V3> &raw, double &yaw, V3 &b, int *used = nullptr) const {
    std::vector<V3> p, q;
    for (const auto &kv : st) {
      auto r = raw.find(kv.first);
      if (kv.second.valid && r != raw.end()) { p.push_back(r->second); q.push_back(kv.second.ideal); }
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
