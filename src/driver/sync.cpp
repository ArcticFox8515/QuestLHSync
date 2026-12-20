#include "sync.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdarg>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

#include "json.h"

static const double kInf = std::numeric_limits<double>::infinity();

static std::string Fmt(const char *fmt, ...) {
  char buf[1024];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  return buf;
}

static double Median(std::vector<double> v) {
  if (v.empty()) return 0;
  size_t n = v.size(), h = n / 2;
  std::nth_element(v.begin(), v.begin() + h, v.end());
  double hi = v[h];
  if (n & 1) return hi;
  double lo = *std::max_element(v.begin(), v.begin() + h);
  return (lo + hi) / 2;
}

static bool ReadFile(const std::string &path, std::string &out) {
  std::ifstream f(path, std::ios::binary);
  if (!f) return false;
  std::stringstream ss;
  ss << f.rdbuf();
  out = ss.str();
  return true;
}

static bool WriteFileAtomic(const std::string &path, const std::string &text) {
  std::string tmp = path + ".tmp";
  {
    std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
    if (!f) return false;
    f << text;
    if (!f) return false;
  }
  std::remove(path.c_str());
  return std::rename(tmp.c_str(), path.c_str()) == 0;
}

static std::string Now() {
  time_t t = time(nullptr);
  struct tm tm;
#ifdef _WIN32
  localtime_s(&tm, &t);
#else
  localtime_r(&t, &tm);
#endif
  char b[32];
  strftime(b, sizeof b, "%Y-%m-%d %H:%M:%S", &tm);
  return b;
}

// ================================================================ optics
void CamCal::Dist(double a, double b, double &u, double &v) const {
  double r = std::hypot(a, b), th = std::atan(r), th2 = th * th;
  double thd = th * (1 + th2 * (k[0] + th2 * (k[1] + th2 * (k[2] + th2 * (k[3] + th2 * (k[4] + th2 * k[5]))))));
  double s = r > 1e-12 ? thd / r : 1.0;
  double uu = a * s, vv = b * s, r2 = uu * uu + vv * vv, d = 2 * (uu * p[0] + vv * p[1]);
  u = uu + d * uu + r2 * p[0];
  v = vv + d * vv + r2 * p[1];
}

// Newton on the forward model
bool CamCal::Unproject(double px, double py, V3 &d) const {
  double tu = (px - cx) / f, tv = (py - cy) / fy;
  double rd = std::hypot(tu, tv), th = std::min(std::max(rd, 0.0), 1.5);
  double s = rd > 1e-12 ? std::tan(th) / rd : 1.0, a = tu * s, b = tv * s;
  const double h = 1e-6;
  for (int i = 0; i < 30; i++) {
    double u, v, ua, va, ub, vb;
    Dist(a, b, u, v);
    Dist(a + h, b, ua, va);
    Dist(a, b + h, ub, vb);
    double eu = u - tu, ev = v - tv;
    double J11 = (ua - u) / h, J21 = (va - v) / h, J12 = (ub - u) / h, J22 = (vb - v) / h;
    double det = J11 * J22 - J12 * J21;
    a -= (J22 * eu - J12 * ev) / det;
    b -= (-J21 * eu + J11 * ev) / det;
  }
  double n = std::sqrt(a * a + b * b + 1);
  if (!std::isfinite(n) || n <= 0) return false;
  d = {a / n, b / n, 1 / n};
  return true;
}

bool Optics::Load(const std::string &json, std::string *err) {
  JVal root;
  if (!JParse(json, root)) { if (err) *err = "calibration isn't JSON"; return false; }
  const JVal *kind = root.get("kind");
  if (kind && kind->t == JVal::Str && kind->s == "steam_frame") return LoadFrame(root, err);
  // A separate root key makes older PC drivers reject Galaxy XR profiles
  // instead of silently interpreting [fx,fy,cx,cy] as Meta's [f,cx,cy].
  bool gxr_sensor = kind && kind->t == JVal::Str && kind->s == "galaxy_xr_sensor";
  bool gxr = gxr_sensor || (kind && kind->t == JVal::Str && kind->s == "galaxy_xr");
  const JVal *cams = root.get(gxr ? "GxrCameraCalibration" : "CameraCalibration");
  if (!cams || cams->t != JVal::Arr) { if (err) *err = "no CameraCalibration"; return false; }
  CamCal out[kMaxCam];
  int n = 0;
  for (auto &c : cams->a) {
    const JVal *id = c.get("Id"), *size = c.get("ImageSize"), *dfc = c.get("DeviceFromCamera");
    const JVal *proj = c.get("Projection"), *dist = c.get("Distortion"), *shutter = c.get("Shutter");
    const JVal *sensor = c.get("SensorType");
    if (!id || !size || !dfc || !proj || !dist) continue;
    int i = id->t == JVal::Str ? atoi(id->s.c_str()) : (int)id->num(-1);  // "Id": "2" in Meta's files
    if (i < 0 || i >= kMaxCam) continue;
    const JVal *type = shutter ? shutter->get("Type") : nullptr;
    if (type && type->t == JVal::Str && type->s == "Rolling") continue;  // the colour cameras: not tracking ones
    auto sz = size->nums(), T = dfc->nums();
    auto pc = proj->get("Coefficients") ? proj->get("Coefficients")->nums() : std::vector<double>();
    auto dc = dist->get("Coefficients") ? dist->get("Coefficients")->nums() : std::vector<double>();
    if (sz.size() < 2 || T.size() < 16 || pc.size() < 3 || dc.size() < 8) continue;
    CamCal &k = out[i];
    k.w = (int)sz[0]; k.h = (int)sz[1];
    for (int r = 0; r < 3; r++)
      for (int q = 0; q < 3; q++) k.R.m[r][q] = T[r * 4 + q];
    k.t = {T[3], T[7], T[11]};
    k.f = k.fy = pc[0]; k.cx = pc[1]; k.cy = pc[2];
    // Measured Galaxy XR intrinsics retain separate horizontal/vertical focal
    // lengths. Keep Meta's existing three-coefficient Pinhole layout unchanged.
    const JVal *projection_model = proj->get("Model");
    if (projection_model && projection_model->t == JVal::Str && projection_model->s == "PinholeXY") {
      if (pc.size() != 4 || !std::isfinite(pc[0]) || !std::isfinite(pc[1]) ||
          !std::isfinite(pc[2]) || !std::isfinite(pc[3]) || pc[0] <= 0 || pc[1] <= 0) {
        if (err) *err = "PinholeXY requires finite [fx, fy, cx, cy] with positive focal lengths";
        return false;
      }
      k.f = pc[0]; k.fy = pc[1]; k.cx = pc[2]; k.cy = pc[3];
    }
    for (int j = 0; j < 6; j++) k.k[j] = dc[j];
    k.p[0] = dc[6]; k.p[1] = dc[7];
    k.ir = sensor && sensor->t == JVal::Str && sensor->s == "OV7251" ? kIR : 1.0;
    k.valid = true;
    n++;
  }
  if (!n) { if (err) *err = "no tracking camera calibration"; return false; }
  for (int i = 0; i < kMaxCam; i++) cams_[i] = out[i];
  const JVal *dev = root.get("Device"), *type = dev ? dev->get("DeviceType") : nullptr;
  device_ = type && type->t == JVal::Str ? type->s : "";
  headset_ = gxr ? kGalaxyXR : kQuest;
  exact_time_ = gxr_sensor;  // Backend converted QVR sensor BOOTTIME to daemon MONOTONIC.
  return true;
}

// a pose in the Frame's calibration files: the child frame's axes and origin, in its parent
static bool FramePose(const JVal *j, double scale, M3 &R, V3 &t) {
  if (!j) return false;
  const JVal *px = j->get("plus_x"), *pz = j->get("plus_z"), *pos = j->get("position");
  if (!px || !pz || !pos) return false;
  auto x = px->nums(), z = pz->nums(), p = pos->nums();
  if (x.size() != 3 || z.size() != 3 || p.size() != 3) return false;
  V3 X{x[0], x[1], x[2]}, Z{z[0], z[1], z[2]}, Y = cross(Z, X);
  for (int r = 0; r < 3; r++) { R.m[r][0] = X[r]; R.m[r][1] = Y[r]; R.m[r][2] = Z[r]; }
  t = V3{p[0], p[1], p[2]} * scale;
  return true;
}

// The Steam Frame's lhsyncd sends {"kind": "steam_frame", "xrservice": /persist/xrservice.json, "device_config":
// /persist/device_config.json}. xrservice.json: each tracking camera's KB4 intrinsics (Kannala-Brandt: Fisheye62 with
// only the 4 radial terms) and its pose against camera 0 (mm). device_config.json: camera 0's pose in the CAD frame
// (cv.cad_from_cal) and the head's (head), the frame SteamVR's HMD pose is of (m). Camera i's ray:
// head <- cad <- camera 0 <- camera i.
bool Optics::LoadFrame(const JVal &root, std::string *err) {
  const JVal *xr = root.get("xrservice"), *dc = root.get("device_config");
  const JVal *cams = xr ? xr->get("cameras") : nullptr, *cv = dc ? dc->get("cv") : nullptr;
  M3 Rcc, Rch;
  V3 tcc, tch;
  if (!cams || cams->t != JVal::Arr || !cv || !FramePose(cv->get("cad_from_cal"), 1.0, Rcc, tcc) ||
      !FramePose(dc->get("head"), 1.0, Rch, tch)) {
    if (err) *err = "not a Steam Frame calibration (xrservice.json cameras, device_config.json cv.cad_from_cal, head)";
    return false;
  }
  M3 Rhc = T(Rch) * Rcc;  // head <- camera 0
  V3 thc = T(Rch) * (tcc - tch);
  CamCal out[kMaxCam];
  int n = 0;
  for (size_t i = 0; i < cams->a.size() && i < (size_t)kMaxCam; i++) {
    const JVal &c = cams->a[i];
    const JVal *ex = c.get("extrinsics"), *in = c.get("intrinsics");
    const JVal *units = ex ? ex->get("__units") : nullptr;
    double scale = units && units->t == JVal::Str && units->s == "mm" ? 1e-3 : 1.0;
    M3 Rk;
    V3 tk;
    if (!FramePose(ex, scale, Rk, tk) || !in || in->t != JVal::Arr) continue;
    const JVal *kb = nullptr;
    for (auto &m : in->a)
      if (m.get("cameraModel") && m.get("cameraModel")->s == "kb") kb = &m;
    if (!kb || !c.get("width") || !c.get("height")) continue;
    auto num = [&](const char *k) { return kb->get(k) ? kb->get(k)->num(NAN) : NAN; };
    CamCal &k = out[i];
    k.w = (int)c.get("width")->num(); k.h = (int)c.get("height")->num();
    k.f = num("fx"); k.fy = num("fy"); k.cx = num("cx"); k.cy = num("cy");
    k.k[0] = num("k1"); k.k[1] = num("k2"); k.k[2] = num("k3"); k.k[3] = num("k4");
    bool finite = std::isfinite(k.f + k.fy + k.cx + k.cy + k.k[0] + k.k[1] + k.k[2] + k.k[3]) && k.f > 0 && k.fy > 0;
    if (!finite || k.w <= 0 || k.h <= 0) { k = CamCal(); continue; }
    k.R = Rhc * Rk;
    k.t = Rhc * tk + thc;
    k.valid = true;
    n++;
  }
  if (!n) {
    if (err) *err = "no usable camera in xrservice.json (KB4 intrinsics, extrinsics)";
    return false;
  }
  // The lower pair looks down and forward, at the floor and the hands; the base stations hang above. In two Frame
  // recordings only the two looking up ever matched a station, while the others sent most of the bright spots (lamps,
  // glints). They're left out, whatever their index
  int up = 0;
  for (int i = 0; i < kMaxCam; i++) up += out[i].valid && out[i].R.m[1][2] > kUpward;
  if (up)
    for (int i = 0; i < kMaxCam; i++) out[i].use = out[i].valid && out[i].R.m[1][2] > kUpward;
  for (int i = 0; i < kMaxCam; i++) cams_[i] = out[i];
  const JVal *model = dc->get("model_number");
  device_ = model && model->t == JVal::Str ? model->s : "Steam Frame";
  headset_ = kFrame;
  exact_time_ = true;
  return true;
}

std::string Optics::Unused() const {
  std::string s;
  for (int i = 0; i < kMaxCam; i++)
    if (cams_[i].valid && !cams_[i].use) s += (s.empty() ? "" : ", ") + std::to_string(i);
  return s;
}

bool Optics::Ray(int cam, double x, double y, V3 &o, V3 &d) const {
  if (cam < 0 || cam >= kMaxCam || !cams_[cam].valid) return false;
  const CamCal &c = cams_[cam];
  double k = c.ir;
  V3 dc;
  if (!c.Unproject(c.cx + (x - c.cx) * k, c.cy + (y - c.cy) * k, dc)) return false;
  d = c.R * dc;
  double n = norm(d);
  if (!std::isfinite(n) || n <= 0) return false;
  d = d * (1 / n);
  o = c.t;
  return true;
}

bool Optics::Pose(int cam, M3 &R, V3 &t) const {
  if (cam < 0 || cam >= kMaxCam || !cams_[cam].valid) return false;
  R = cams_[cam].R;
  t = cams_[cam].t;
  return true;
}

bool Optics::InImage(int cam, V3 dc, double margin) const {
  if (cam < 0 || cam >= kMaxCam || !cams_[cam].valid || !(dc.z > 0.05)) return false;
  const CamCal &c = cams_[cam];
  double u, v;
  c.Dist(dc.x / dc.z, dc.y / dc.z, u, v);
  double x = c.cx + c.f * u / c.ir, y = c.cy + c.fy * v / c.ir;
  return x >= margin && y >= margin && x <= c.w - margin && y <= c.h - margin;
}

void Optics::Trace(double now, const TraceFn &trace) const {
  for (int i = 0; i < kMaxCam; i++) {
    const CamCal &c = cams_[i];
    if (!c.valid) continue;
    V3 x = c.R.col(0), y = c.R.col(1), z = c.R.col(2);
    trace(now, Fmt("D camera_calibration cam=%d use=%d w=%d h=%d f=%.9f fy=%.9f cx=%.9f cy=%.9f ir=%.9f t=%.9f,%.9f,%.9f axis_norm=%.9f,%.9f,%.9f determinant=%.9f exact_time=%d",
                   i, c.use, c.w, c.h, c.f, c.fy, c.cx, c.cy, c.ir, c.t.x, c.t.y, c.t.z, norm(x), norm(y), norm(z),
                   dot(x, cross(y, z)), exact_time_));
  }
}
// ================================================================ frame grid, clock
static double PyMod(double a, double m) {
  double r = std::fmod(a, m);
  return r < 0 ? r + m : r;
}

// the widest empty stretch of the detection times folded at P: the poll lags fill the rest, so it ends at the grid
static double FoldGap(const std::deque<double> &h, double P, double *grid) {
  std::vector<double> ph;
  ph.reserve(h.size());
  for (double v : h) ph.push_back(PyMod(v, P));
  std::sort(ph.begin(), ph.end());
  size_t n = ph.size(), best = 0;
  double bg = -1;
  for (size_t i = 0; i < n; i++) {
    double g = (i + 1 < n ? ph[i + 1] : ph[0] + P) - ph[i];
    if (g > bg) { bg = g; best = i; }
  }
  if (grid) *grid = ph[(best + 1) % n];
  return bg;
}

// how tightly the detection times fold at P: the narrowest phase band holding 90% of them (stragglers, a log flush
// tens of ms late, don't count)
static double FoldSpread(const std::deque<double> &h, double P) {
  std::vector<double> ph;
  ph.reserve(h.size() * 2);
  for (double v : h) ph.push_back(PyMod(v, P));
  std::sort(ph.begin(), ph.end());
  size_t n = ph.size(), m = (n * 9 + 9) / 10;
  for (size_t i = 0; i < n; i++) ph.push_back(ph[i] + P);
  double w = P;
  for (size_t i = 0; i < n; i++) w = std::min(w, ph[i + m - 1] - ph[i]);
  return w;
}

// the short frames' period from their detection times (each a few ms after its frame): near the median gap (or the
// period found before), the one they fold at most tightly. 0 if none folds cleanly (frame times too irregular to use)
double FrameGrid::Learn(const std::deque<double> &h, double prev) {
  std::vector<double> d;
  for (size_t i = 1; i < h.size(); i++)
    if (h[i] - h[i - 1] > 0.005 && h[i] - h[i - 1] < 0.5) d.push_back(h[i] - h[i - 1]);
  if (d.size() < 20) return 0;
  double p0 = Median(d), span = h.back() - h.front();
  if (span < 20 * p0) return 0;
  // a step of the period moves the window's far end span/P times as much: steps of 2 ms there, then of 0.05 ms
  double best = p0, bw = kInf, coarse = 0.002 * p0 / span, fine = 0.00005 * p0 / span;
  auto check = [&](double p) {
    double w = FoldSpread(h, p);
    if (w < bw) { bw = w; best = p; }
  };
  double lo = prev > 0 ? 0.995 * prev : 0.9 * p0, hi = prev > 0 ? 1.005 * prev : 1.1 * p0;
  for (double p = lo; p <= hi; p += coarse) check(p);
  double c = best;
  for (double p = c - coarse; p <= c + coarse; p += fine) check(p);
  return bw <= 0.5 * best ? best : 0;
}

double FrameGrid::period(int cam) const {
  auto it = c_.find(cam);
  return it == c_.end() ? 0 : it->second.p;
}

bool FrameGrid::Lag(int cam, double t, double &lag) {
  auto &c = c_[cam];
  auto &h = c.h;
  h.push_back(t);
  while (!h.empty() && h.front() < t - WIN) h.pop_front();
  auto &lh = c.longer;
  lh.push_back(t);
  while (!lh.empty() && lh.front() < t - LEARN_WIN) lh.pop_front();
  if (h.size() < 40) return false;
  // a Quest: whichever of its two periods the frames fold at, if either folds cleanly (otherwise it's learned)
  if (quest_ && !c.p && !c.learn) {
    double a = FoldSpread(h, kQuest50), b = FoldSpread(h, kQuest60), p = b < a ? kQuest60 : kQuest50;
    if (std::min(a, b) <= 0.5 * p) c.p = p;
    else c.learn = true;
  }
  // learned: from the frames so far once the grid's window is full, then refined every WIN over up to LEARN_WIN (a
  // longer stretch pins the period closer). A stretch too messy to fold (frames misread as short ones) keeps the period
  // found before, unless the camera's rate changed: the Frame's flicker mode (automatic by default) can switch between
  // 50 and 60 Hz mid-session. Then the last WIN alone no longer folds at the old period, but does at a new one, found
  // afresh, and the frames from before the switch go
  if (!quest_ || c.learn) {
    if (t >= c.next && h.back() - h.front() >= 0.9 * WIN) {
      double p = Learn(lh, c.p);
      if (p > 0) c.p = p;
      else if (c.p > 0 && FoldSpread(h, c.p) > 0.5 * c.p) {
        double q = Learn(h, 0);
        if (q > 0 && std::fabs(q - c.p) > 0.005 * c.p) {
          c.p = q;
          lh = h;
        }
      }
      c.next = t + WIN;
    }
  }
  double P = c.p;
  if (P <= 0) return false;
  double grid;
  FoldGap(h, P, &grid);
  double l = PyMod(t - grid, P);
  lag = l > P - std::min(0.01, P / 8) ? l - P : l;
  return true;
}

void Clock::AddArrival(double pc, double hs) {
  double d = pc - hs;
  long long k = (long long)std::floor(hs / 10);
  auto it = env_.find(k);
  if (it == env_.end() || d < it->second.d) { env_[k] = {hs, d, 0}; dirty_ = true; }
}

void Clock::AddPing(double pc_send, double pc_recv, double hs) {
  double rtt = pc_recv - pc_send, d = (pc_send + pc_recv) / 2 - hs;
  if (rtt < 0 || rtt > 1.0) return;
  long long k = (long long)std::floor(hs / 10);
  auto it = env_.find(k);
  if (it == env_.end() || rtt < it->second.rtt) { env_[k] = {hs, d, rtt}; dirty_ = true; }
  rtt_ = rtt_ <= 0 ? rtt : 0.9 * rtt_ + 0.1 * rtt;
}

void Clock::Fit() {
  dirty_ = false;
  while (env_.size() > 30) env_.erase(env_.begin());
  if (env_.empty()) return;
  std::vector<double> x, y;
  for (auto &kv : env_) { x.push_back(kv.second.hs); y.push_back(kv.second.d); }
  x0_ = x.back();
  if (x.size() >= 3) {
    double n = (double)x.size(), sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (size_t i = 0; i < x.size(); i++) {
      double u = x[i] - x0_;
      sx += u; sy += y[i]; sxx += u * u; sxy += u * y[i];
    }
    double den = n * sxx - sx * sx;
    a_ = den != 0 ? (n * sxy - sx * sy) / den : 0;
    b_ = (sy - a_ * sx) / n;
  } else {
    a_ = 0;
    b_ = *std::min_element(y.begin(), y.end());
  }
  has_ = true;
}

bool Clock::Map(double hs, double &pc) {
  if (dirty_) Fit();
  if (!has_) return false;
  pc = hs + a_ * (hs - x0_) + b_;
  return true;
}

void Clock::Trace(double now, const TraceFn &trace) const {
  trace(now, Fmt("D clock has=%d dirty=%d slope=%.12g offset_s=%.12g reference_hs=%.9f rtt_s=%.9f bins=%zu", has_, dirty_, a_, b_, x0_, rtt_, env_.size()));
  for (const auto &kv : env_)
    trace(now, Fmt("D clock_bin bin=%lld hs=%.9f offset_s=%.12g rtt_s=%.9f", kv.first, kv.second.hs, kv.second.d, kv.second.rtt));
}
// ================================================================ poses
// Faster than this from a to b, the head didn't get there: the pose stream jumped
static bool PoseJump(const PoseS &a, const PoseS &b, bool *rot = nullptr, bool *pos = nullptr) {
  double dt = b.t - a.t;
  bool r = QuatDeg(a.q, b.q) > 5.0 + 500.0 * dt, p = norm(b.p - a.p) > 0.05 + 3.0 * dt;
  if (rot) *rot = r;
  if (pos) *pos = p;
  return r || p;
}

// A jump waits kBrkSettle s for the poses after it, since streamed poses come late, early and stale. One that comes
// back near the poses just before it made it a glitch; the head's own motion either side (with kBrkSlack s of
// timestamp slack) or a stall just before it (the jump catches up with the head) explain it too. Only the rest is a
// break: the Quest may have moved its space under the older sightings.
static constexpr double kBrkSettle = 0.2, kBrkSpan = 0.12, kBrkSlack = 0.05, kBrkStall = 0.05, kBrkBefore = 0.15;

void PoseHist::Add(double t, const Quat &q, V3 p) {
  std::lock_guard<std::mutex> g(m_);
  PoseS s{t, q, p};
  if (i_) {
    const PoseS &l = ring_[(i_ - 1) % N];
    if (t - l.t <= 0) return;  // poses must move forward in time
    if (t - l.t > 1.0) {  // a stall this long is a break, whatever the poses
      pend_ = 0;
      Break(l, s);
    } else if (pend_) {
      if (Back(s)) { i_ = pend_; pend_ = 0; }  // a glitch: its poses go
    } else if (PoseJump(l, s)) {
      pend_ = i_;
    }
  }
  ring_[i_ % N] = s;
  i_++;
  if (pend_ && t - ring_[pend_ % N].t >= kBrkSettle) Settle();
}

void PoseHist::Break(const PoseS &a, const PoseS &b) {
  brk_t_ = b.t;
  brk_what_ = Fmt("%.2f s, %.0f cm, %.1f deg", b.t - a.t, norm(b.p - a.p) * 100, QuatDeg(a.q, b.q));
  brk_gap_ = b.t - a.t;
  brk_dy_ = b.p.y - a.p.y;
  brk_id_++;
}

// s back near the poses just before the pending jump, and well off where the jump went?
bool PoseHist::Back(const PoseS &s) const {
  const PoseS &a = ring_[(pend_ - 1) % N], &c = ring_[pend_ % N];
  bool jr, jp;
  PoseJump(a, c, &jr, &jp);
  double da = QuatDeg(a.q, c.q), dp = norm(c.p - a.p);
  uint64_t lo = i_ > (uint64_t)N ? i_ - N : 0;
  for (uint64_t k = pend_; k-- > lo;) {
    const PoseS &b = ring_[k % N];
    if (b.t < a.t - kBrkSlack) break;
    if (!PoseJump(b, s) && (!jr || QuatDeg(b.q, s.q) < 0.5 * da) && (!jp || norm(s.p - b.p) < 0.5 * dp)) return true;
  }
  return false;
}

void PoseHist::Settle() {
  uint64_t lo = i_ > (uint64_t)N ? i_ - N : 0, ia = pend_ - 1, ic = pend_;
  pend_ = 0;
  const PoseS &a = ring_[ia % N], &c = ring_[ic % N];
  double dt = c.t - a.t, da = QuatDeg(a.q, c.q), dp = norm(c.p - a.p);
  // the head's speed over kBrkSpan before the jump and after it
  double w = 0, v = 0;
  auto speed = [&](uint64_t i, uint64_t j) {
    const PoseS &x = ring_[i % N], &y = ring_[j % N];
    double d = std::max(1e-3, y.t - x.t);
    w = std::max(w, QuatDeg(x.q, y.q) / d);
    v = std::max(v, norm(y.p - x.p) / d);
  };
  uint64_t ib, id;
  ib = Find(a.t - kBrkSpan, ib) ? ib + 1 : lo;
  if (ib < ia) speed(ib, ia);
  else if (ia > lo) speed(ia - 1, ia);
  id = Find(c.t + kBrkSpan, id) ? std::min(id + 1, i_ - 1) : i_ - 1;
  speed(ic, std::max(id, ic + 1));
  bool moving = da <= 5.0 + w * (dt + kBrkSlack) && dp <= 0.05 + v * (dt + kBrkSlack);
  double span = 0;  // from the pose before the oldest stall within kBrkBefore
  for (uint64_t k = ic; k > lo && ring_[k % N].t >= c.t - kBrkBefore; k--) {
    const PoseS &y = ring_[k % N], &x = ring_[(k - 1) % N];
    if (y.t - x.t > kBrkStall) span = c.t - x.t;
  }
  bool stale = span > 0 && da <= 5.0 + 800.0 * span && dp <= 0.05 + 2.0 * span;
  if (!moving && !stale) Break(a, c);
}

bool PoseHist::Find(double t, uint64_t &idx) const {
  if (!i_) return false;
  uint64_t lo = i_ > (uint64_t)N ? i_ - N : 0, hi = i_;  // valid [lo, hi)
  if (ring_[lo % N].t > t) return false;
  while (hi - lo > 1) {  // newest index with time <= t
    uint64_t mid = lo + (hi - lo) / 2;
    if (ring_[mid % N].t <= t) lo = mid; else hi = mid;
  }
  idx = lo;
  return true;
}

bool PoseHist::AtQ(double t, Quat &q, V3 &p) const {
  std::lock_guard<std::mutex> g(m_);
  uint64_t i;
  if (!Find(t, i) || i == i_ - 1) return false;  // no extrapolation past the newest pose
  const PoseS &a = ring_[i % N], &b = ring_[(i + 1) % N];
  if (b.t - a.t > 0.05) return false;
  double s = (t - a.t) / (b.t - a.t);
  q = Slerp(a.q, b.q, s);
  p = a.p + (b.p - a.p) * s;
  return true;
}

bool PoseHist::At(double t, M3 &R, V3 &p) const {
  Quat q;
  if (!AtQ(t, q, p)) return false;
  R = ToM3(q);
  return true;
}

bool PoseHist::Still(double t, double span, double rot, double pos) const {
  std::lock_guard<std::mutex> g(m_);
  uint64_t hi;
  if (!Find(t, hi)) return true;
  uint64_t lo;
  if (!Find(t - span, lo)) lo = i_ > (uint64_t)N ? i_ - N : 0;
  else if (ring_[lo % N].t < t - span) lo++;
  if (hi < lo || hi - lo + 1 < 10 || ring_[lo % N].t > t - 0.9 * span) return true;  // too little history to tell
  const PoseS &l = ring_[hi % N];
  uint64_t stride = std::max<uint64_t>(1, (hi - lo + 1) / 512);
  for (uint64_t i = lo; i <= hi; i += stride) {
    const PoseS &s = ring_[i % N];
    if (QuatDeg(s.q, l.q) >= rot || norm(s.p - l.p) >= pos) return false;
  }
  return true;
}

bool PoseHist::Speed(double t, double &w, double span) const {
  Quat a, b;
  V3 pa, pb;
  if (!AtQ(t - span, a, pa) || !AtQ(t, b, pb)) return false;
  w = QuatDeg(a, b) / span;
  return true;
}

bool PoseHist::Latest(V3 &p, double *t, M3 *R) const {
  std::lock_guard<std::mutex> g(m_);
  if (!i_) return false;
  p = ring_[(i_ - 1) % N].p;
  if (R) *R = ToM3(ring_[(i_ - 1) % N].q);
  if (t) *t = ring_[(i_ - 1) % N].t;
  return true;
}

// the poses either side of t and the newest, for a recording (NaN: none)
void PoseHist::TraceBracket(double t, double &before, double &after, double &latest) const {
  std::lock_guard<std::mutex> g(m_);
  before = after = latest = NAN;
  if (!i_) return;
  latest = ring_[(i_ - 1) % N].t;
  uint64_t i;
  if (!Find(t, i)) return;
  before = ring_[i % N].t;
  if (i + 1 < i_) after = ring_[(i + 1) % N].t;
}

// the newest kRecPoses s of poses: a recording starts from these (the pose stream is ~250 Hz)
void PoseHist::TraceHistory(double now, const TraceFn &trace) const {
  std::lock_guard<std::mutex> g(m_);
  if (!i_) return;
  double from = ring_[(i_ - 1) % N].t - kRecPoses;
  for (uint64_t i = i_ > (uint64_t)N ? i_ - N : 0; i < i_; i++) {
    const PoseS &s = ring_[i % N];
    if (s.t >= from)
      trace(now, Fmt("D history_pose t=%.9f q=%.9f,%.9f,%.9f,%.9f p=%.9f,%.9f,%.9f", s.t, s.q.w, s.q.x, s.q.y, s.q.z,
                     s.p.x, s.p.y, s.p.z));
  }
}
// ================================================================ reference frame
static Quat QuatFromJ(const JVal *v) {
  auto q = v ? v->nums() : std::vector<double>();
  if (q.size() < 4) return {};
  return {q[0], q[1], q[2], q[3]};  // w x y z
}

bool StationsFile::Load(const std::string &path) {
  *this = StationsFile();
  std::string text;
  JVal d;
  if (!ReadFile(path, text) || !JParse(text, d)) return false;
  const JVal *a = d.get("anchor"), *ap = d.get("anchor_p"), *aq = d.get("anchor_q");
  if (!a || a->t != JVal::Str || !ap || !aq) return false;
  auto p = ap->nums();
  if (p.size() < 3) return false;
  anchor = a->s;
  anchor_p = {p[0], p[1], p[2]};
  anchor_R = ToM3(QuatFromJ(aq));
  if (const JVal *lq = d.get("level")) level = ToM3(QuatFromJ(lq));
  // a level kept before it was a mean: one reading's worth
  if (const JVal *ln = d.get("level_n")) level_n = (int)ln->num();
  else level_n = RotDeg(level) > 0 ? 1 : 0;
  if (const JVal *st = d.get("stations"))
    for (auto &kv : st->o) {
      if (const JVal *pos = kv.second.get("pos")) {
        auto v = pos->nums();
        if (v.size() >= 3) fix[kv.first] = {v[0], v[1], v[2]};
      }
      if (const JVal *rp = kv.second.get("ref")) {
        auto v = rp->nums();
        if (v.size() >= 3) ref[kv.first] = {V3{v[0], v[1], v[2]}, ToM3(QuatFromJ(kv.second.get("ref_q")))};
      }
      const JVal *pl = kv.second.get("place"), *ps = kv.second.get("place_sd");
      if (pl && ps) {
        auto v = pl->nums(), s = ps->nums();
        if (v.size() >= 2 && s.size() >= 2 && s[0] > 0 && s[1] > 0) place[kv.first] = {v[0], v[1], s[0], s[1]};
      }
    }
  const JVal *ag = d.get("auto");
  autogen = ag && ag->t == JVal::Bool && ag->b;
  loaded = true;
  return true;
}

bool StationsFile::SaveAuto(const std::string &path) const {
  Quat q = ToQuat(anchor_R), l = ToQuat(level);
  std::string st;
  std::set<std::string> keys;
  for (auto &kv : ref) keys.insert(kv.first);
  for (auto &kv : place) keys.insert(kv.first);
  for (const std::string &k : keys) {
    std::string e;
    auto r = ref.find(k);
    if (r != ref.end()) {
      Quat rq = ToQuat(r->second.second);
      const V3 &p = r->second.first;
      e = Fmt("\"ref\": [%.6f, %.6f, %.6f], \"ref_q\": [%.6f, %.6f, %.6f, %.6f]", p.x, p.y, p.z, rq.w, rq.x, rq.y, rq.z);
    }
    auto pl = place.find(k);
    if (pl != place.end())
      e += Fmt("%s\"place\": [%.4f, %.4f], \"place_sd\": [%.4f, %.4f]", e.empty() ? "" : ", ", pl->second.d,
               pl->second.h, pl->second.sd_d, pl->second.sd_h);
    st += Fmt("%s\n  \"%s\": {%s}", st.empty() ? "" : ",", k.c_str(), e.c_str());
  }
  if (!st.empty()) st += "\n ";
  std::string s = Fmt(
      "{\n \"auto\": true,\n \"note\": \"QuestLHSync's reference frame: %s's pose when it was first seen. SteamVR re-tilts "
      "its lighthouse universe at every start; this pins it. stations: each base station's pose in it; with three or "
      "more, the frame follows the best fit of them all. place: with two, the other's distance and height from the "
      "anchor (m) as the headset's cameras measured them. level: the turn that levels it with the headset's gravity, "
      "the mean of level_n readings of the base stations' sightings. Delete to start over.\",\n", anchor.c_str());
  s += Fmt(" \"anchor\": \"%s\",\n \"anchor_p\": [%.6f, %.6f, %.6f],\n \"anchor_q\": [%.6f, %.6f, %.6f, %.6f],\n"
           " \"level\": [%.8f, %.8f, %.8f, %.8f],\n \"level_n\": %d,\n \"stations\": {", anchor.c_str(),
           anchor_p.x, anchor_p.y, anchor_p.z, q.w, q.x, q.y, q.z, l.w, l.x, l.y, l.z, level_n);
  s += st + Fmt("},\n \"saved\": \"%s\"\n}\n", Now().c_str());
  return WriteFileAtomic(path, s);
}

// symmetric 4 x 4: the eigenvector of the largest eigenvalue (Jacobi)
static void MaxEigVec4(double A[4][4], double v[4]) {
  double a[4][4], V[4][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
  memcpy(a, A, sizeof a);
  for (int sweep = 0; sweep < 50; sweep++) {
    double off = 0;
    for (int i = 0; i < 4; i++)
      for (int j = i + 1; j < 4; j++) off += a[i][j] * a[i][j];
    if (off < 1e-30) break;
    for (int p = 0; p < 4; p++)
      for (int q = p + 1; q < 4; q++) {
        if (std::fabs(a[p][q]) < 1e-300) continue;
        double th = (a[q][q] - a[p][p]) / (2 * a[p][q]);
        double t = (th >= 0 ? 1 : -1) / (std::fabs(th) + std::sqrt(th * th + 1));
        double c = 1 / std::sqrt(t * t + 1), s = t * c;
        for (int k = 0; k < 4; k++) {
          double akp = a[k][p], akq = a[k][q];
          a[k][p] = c * akp - s * akq;
          a[k][q] = s * akp + c * akq;
          double vkp = V[k][p], vkq = V[k][q];
          V[k][p] = c * vkp - s * vkq;
          V[k][q] = s * vkp + c * vkq;
        }
        for (int k = 0; k < 4; k++) {
          double apk = a[p][k], aqk = a[q][k];
          a[p][k] = c * apk - s * aqk;
          a[q][k] = s * apk + c * aqk;
        }
      }
  }
  int b = 0;
  for (int i = 1; i < 4; i++)
    if (a[i][i] > a[b][b]) b = i;
  for (int k = 0; k < 4; k++) v[k] = V[k][b];
}

// the turn R that puts points a best on points b about their centres: R (a - ca) ~ b - cb. Three or more off one line:
// Horn's quaternion method; fewer: a turn about the vertical alone, keeping `prev`'s tilt (one: `prev` itself). With
// `flat` (shared up) always a turn about the vertical alone, no tilt. Returns the worst miss.
static double FitTurn(const std::vector<V3> &a, const std::vector<V3> &b, const std::vector<char> &use, const M3 &prev,
                      M3 &R, V3 &ca, V3 &cb, bool flat) {
  std::vector<size_t> u;
  for (size_t i = 0; i < a.size(); i++)
    if (use[i]) u.push_back(i);
  ca = cb = {};
  for (size_t i : u) { ca += a[i]; cb += b[i]; }
  ca = ca * (1.0 / u.size());
  cb = cb * (1.0 / u.size());
  double line = 0;  // how far the stations reach off the line through the two furthest apart
  if (u.size() >= 3) {
    size_t i0 = u[0], i1 = u[1];
    for (size_t i : u)
      for (size_t j : u)
        if (norm(a[i] - a[j]) > norm(a[i0] - a[i1])) { i0 = i; i1 = j; }
    V3 d = a[i1] - a[i0];
    d = d * (1.0 / norm(d));
    for (size_t i : u) line = std::max(line, norm(cross(a[i] - a[i0], d)));
  }
  if (line >= kLine && !flat) {
    double S[3][3] = {};
    for (size_t i : u) {
      V3 p = a[i] - ca, q = b[i] - cb;
      for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) S[r][c] += p[r] * q[c];
    }
    double N[4][4] = {
        {S[0][0] + S[1][1] + S[2][2], S[1][2] - S[2][1], S[2][0] - S[0][2], S[0][1] - S[1][0]},
        {S[1][2] - S[2][1], S[0][0] - S[1][1] - S[2][2], S[0][1] + S[1][0], S[2][0] + S[0][2]},
        {S[2][0] - S[0][2], S[0][1] + S[1][0], -S[0][0] + S[1][1] - S[2][2], S[1][2] + S[2][1]},
        {S[0][1] - S[1][0], S[2][0] + S[0][2], S[1][2] + S[2][1], -S[0][0] - S[1][1] + S[2][2]}};
    double v[4];
    MaxEigVec4(N, v);
    R = ToM3(Quat{v[0], v[1], v[2], v[3]});
  } else {
    const auto &m = prev.m;
    M3 tilt = flat ? M3() : Ry(-std::atan2(m[0][2] - m[2][0], m[0][0] + m[2][2])) * prev;
    double sn = 0, cs = 0;
    for (size_t i : u) {
      V3 p = tilt * (a[i] - ca), q = b[i] - cb;
      sn += p.z * q.x - p.x * q.z;
      cs += p.x * q.x + p.z * q.z;
    }
    R = u.size() >= 2 ? Ry(std::atan2(sn, cs)) * tilt : flat ? YawOnly(prev) : prev;
  }
  double worst = 0;
  for (size_t i : u) worst = std::max(worst, norm(R * (a[i] - ca) - (b[i] - cb)));
  return worst;
}

// An automatic frame of three or more stations: SteamVR's frame -> the reference frame is the best fit of all the
// stations' places, not one station's pose. SteamVR re-solves the stations now and then, each a few cm and a degree or
// so its own way; one station's pose then turns the frame, and the level with it, while the fit of them all hardly
// moves. A station kMoved off when the rest fit within it is left out (`left`, `off`: how far); `miss`: the worst miss
// of the stations kept.
bool Frame::Layout(const std::map<std::string, std::pair<V3, M3>> &raw, M3 &Cs, V3 &o, std::string &left,
                   double &off, double &miss) const {
  std::vector<std::string> keys;
  std::vector<V3> a, b;
  M3 prev = Cs_;
  for (auto &kv : raw) {
    auto r = f_.ref.find(kv.first);
    if (r == f_.ref.end()) continue;
    if (keys.empty() && ok_ != 1) prev = r->second.second * T(kv.second.second);  // no fit yet: a station's own turn
    keys.push_back(kv.first);
    a.push_back(kv.second.first);
    b.push_back(r->second.first);
  }
  if (keys.empty()) return false;
  std::vector<char> use(keys.size(), 1);
  V3 ca, cb;
  double worst = FitTurn(a, b, use, prev, Cs, ca, cb, shared_up_);
  left.clear();
  off = 0;
  if (keys.size() >= 3 && worst > kMoved) {  // one station moved: the fit of the rest that misses least
    double best = kMoved;
    M3 R;
    V3 pa, pb;
    for (size_t i = 0; i < keys.size(); i++) {
      use.assign(keys.size(), 1);
      use[i] = 0;
      double w = FitTurn(a, b, use, prev, R, pa, pb, shared_up_);
      if (w < best) {
        best = w;
        left = keys[i];
        off = norm(R * (a[i] - pa) - (b[i] - pb));
        Cs = R; ca = pa; cb = pb;
      }
    }
    if (!left.empty()) worst = best;
  }
  miss = worst;
  o = ca + T(Cs) * (f_.anchor_p - cb);  // about the anchor's place, as the level turns it
  return true;
}

void Frame::Update(const std::map<std::string, std::pair<V3, M3>> &raw) {
  if (!f_.loaded) return;
  M3 Cs;
  V3 o;
  bool lay = layout();
  if (lay) {
    std::string left;
    double off;
    if (!Layout(raw, Cs, o, left, off, miss_)) return;
    if (left != left_ && !left.empty())
      log_(Fmt("lighthouse frame: base station %s is %.0f cm off against the others: left out of the fit", left.c_str(),
               off * 100));
    left_ = left;
  } else {
    auto it = raw.find(f_.anchor);
    if (it == raw.end()) return;
    Cs = f_.anchor_R * T(it->second.second);
    o = it->second.first;
  }
  double ang = RotDeg(Cs);
  if (shared_up_) Cs = YawOnly(Cs);
  int ok = lay || ang < kMaxRot;
  if (ok != ok_ || (ok && RotDeg(Cs * T(Cs_)) > 0.01))
    log_(Fmt("lighthouse frame: SteamVR's is %.2f deg from the reference%s", ang,
             ok ? "" : " (over 3 deg: the anchor moved or a new universe; SteamVR's frame as it is)"));
  ok_ = ok;
  deg_ = ang;
  if (ok) {
    Cs_ = Cs;
    GC_ = !shared_up_ && grav_ ? G_ : M3();
    C_ = shared_up_ ? Cs : GC_ * f_.level * Cs;
    o_ = o;
    oref_ = f_.anchor_p;
  } else {
    Cs_ = C_ = GC_ = M3();
    o_ = {};
    oref_ = {};
  }
}

void Frame::Reset() {
  Cs_ = C_ = GC_ = M3();
  o_ = oref_ = V3{};
  ok_ = -1;
  deg_ = miss_ = 0;
  left_.clear();
}

// Pose timing still compares fast-turn rays with the mapped stations.
static void Predict(const X4 &x, const std::vector<V3> &S, const std::vector<V3> &Z, std::vector<V3> &P, std::vector<V3> &Zq) {
  double c = std::cos(x[0]), s = std::sin(x[0]);
  V3 t{x[1], x[2], x[3]};
  P.resize(S.size()); Zq.resize(S.size());
  for (size_t k = 0; k < S.size(); k++) { P[k] = RyMul(c, s, S[k]) + t; Zq[k] = RyMul(c, s, Z[k]); }
}

// nearest station to a ray by angle (deg); inf where the head is behind every station
static void Nearest(const std::vector<V3> &P, const std::vector<V3> &Zq, V3 o, V3 d, int &k, double &a) {
  k = 0; a = kInf;
  for (size_t j = 0; j < P.size(); j++) {
    V3 U = P[j] - o;
    double n = norm(U);
    double ang = kInf;
    if (dot(U, Zq[j]) >= 0.2 * n) {
      double c = dot(U, d) / n;
      ang = std::acos(c < -1 ? -1 : c > 1 ? 1 : c) * kDeg;
    }
    if (ang < a) { a = ang; k = (int)j; }
  }
}

static X4 YawFit(const std::vector<V3> &S, const std::vector<V3> &Q) {
  V3 ms, mq;
  for (size_t i = 0; i < S.size(); i++) { ms += S[i]; mq += Q[i]; }
  ms = ms * (1.0 / S.size()); mq = mq * (1.0 / S.size());
  double sn = 0, cs = 0;
  for (size_t i = 0; i < S.size(); i++) {
    V3 a = S[i] - ms, b = Q[i] - mq;
    sn += a.z * b.x - a.x * b.z;
    cs += a.z * b.z + a.x * b.x;
  }
  double yaw = std::atan2(sn, cs);
  V3 t = mq - Ry(yaw) * ms;
  return {yaw, t.x, t.y, t.z};
}
// ================================================================ timing
void Timing::Record(double tg, V3 od, V3 dd, double hg, int cam, bool bright) {
  rec_.push_back({tg, od, dd, hg, cam, bright});
  while (!rec_.empty() && (rec_.front().tg < tg - 120 || rec_.size() > 20000)) rec_.pop_front();
}

// The alignment to test timings against, refit from slow-head sightings only (a timing error moves those < 0.1 deg):
// the solver's own alignment was shaped by the old timing, or was just seeded from the last session, and holding it
// pulled estimates toward it (3 ms instead of ~18 right after a seed). IRLS Gauss-Newton, Cauchy 0.3 deg, a weak pull
// toward the start for directions the sightings don't pin. False unless both stations have slow sightings.
static bool RefitSlow(X4 &x, const std::vector<V3> &S, const std::vector<V3> &Z, const std::vector<V3> &O,
                      const std::vector<V3> &D) {
  if (S.size() < 2 || O.size() < 30) return false;
  const X4 x0 = x;
  std::vector<V3> P, Zq;
  Predict(x, S, Z, P, Zq);
  std::vector<int> ks;
  std::vector<size_t> use;
  std::vector<int> per(S.size(), 0);
  for (size_t i = 0; i < O.size(); i++) {
    int k;
    double a;
    Nearest(P, Zq, O[i], D[i], k, a);
    if (!(a < 1.0)) continue;
    use.push_back(i);
    ks.push_back(k);
    per[k]++;
  }
  for (int c : per)
    if (c < 10) return false;
  const double r0 = 0.3 / kDeg, c2 = r0 * r0;
  const double sig[4] = {0.5 / kDeg, 0.05, 0.05, 0.05};  // the pull toward the start: one sighting's worth at this far
  auto res = [&](const X4 &y, std::vector<V3> &E) {
    std::vector<V3> Py, Zy;
    Predict(y, S, Z, Py, Zy);
    E.resize(use.size());
    for (size_t j = 0; j < use.size(); j++) {
      V3 U = Py[ks[j]] - O[use[j]];
      E[j] = cross(U * (1 / norm(U)), D[use[j]]);
    }
  };
  std::vector<V3> E, Ep, Em;
  for (int it = 0; it < 10; it++) {
    res(x, E);
    double H[4][4] = {}, g[4] = {};
    std::vector<double> w(E.size());
    for (size_t j = 0; j < E.size(); j++) w[j] = 1 / (1 + dot(E[j], E[j]) / c2);
    std::vector<std::array<V3, 4>> J(E.size());
    for (int q = 0; q < 4; q++) {
      const double h = q == 0 ? 1e-6 : 1e-5;
      X4 xp = x, xm = x;
      xp[q] += h;
      xm[q] -= h;
      res(xp, Ep);
      res(xm, Em);
      for (size_t j = 0; j < E.size(); j++) J[j][q] = (Ep[j] - Em[j]) * (1 / (2 * h));
    }
    for (size_t j = 0; j < E.size(); j++)
      for (int a = 0; a < 4; a++) {
        g[a] += w[j] * dot(J[j][a], E[j]);
        for (int b = 0; b < 4; b++) H[a][b] += w[j] * dot(J[j][a], J[j][b]);
      }
    for (int a = 0; a < 4; a++) {
      double pw = c2 / (sig[a] * sig[a]);
      H[a][a] += pw;
      g[a] += pw * (a == 0 ? Wrap(x[0] - x0[0]) : x[a] - x0[a]);
    }
    double dx[4];  // solve H dx = -g (Gaussian elimination, partial pivoting)
    for (int a = 0; a < 4; a++) {
      int p = a;
      for (int b = a + 1; b < 4; b++)
        if (std::fabs(H[b][a]) > std::fabs(H[p][a])) p = b;
      if (std::fabs(H[p][a]) < 1e-18) return false;
      if (p != a) {
        for (int c = 0; c < 4; c++) std::swap(H[a][c], H[p][c]);
        std::swap(g[a], g[p]);
      }
      for (int b = a + 1; b < 4; b++) {
        double f = H[b][a] / H[a][a];
        for (int c = a; c < 4; c++) H[b][c] -= f * H[a][c];
        g[b] -= f * g[a];
      }
    }
    for (int a = 3; a >= 0; a--) {
      double s = -g[a];
      for (int c = a + 1; c < 4; c++) s -= H[a][c] * dx[c];
      dx[a] = s / H[a][a];
    }
    for (int a = 0; a < 4; a++) x[a] += dx[a];
    if (std::fabs(dx[0]) < 1e-7 && std::fabs(dx[1]) + std::fabs(dx[2]) + std::fabs(dx[3]) < 1e-5) break;
  }
  return std::isfinite(x[0] + x[1] + x[2] + x[3]);
}

// The time a sighting's HMD pose is looked up at is (frame grid point - offset). The offset is the camera's own
// delay plus how the streamer times the poses it hands SteamVR (some predict ahead). A wrong offset shows only while
// the head turns: grid search the robust error of fast-head sightings against an alignment from the slow ones. A
// later estimate searches near the current timing, and the whole range when its minimum lies at that search's edge:
// a timing saved far off (a Frame's at -6.2 ms) could otherwise never move
bool Timing::Estimate(const PoseHist &poses, const X4 &x, const std::vector<V3> &S, const std::vector<V3> &Z, double cur,
                      bool wide, double &best, int &n, Split &sp) {
  bool edge = false;
  if (Search(poses, x, S, Z, cur, wide, best, n, sp, edge)) return true;
  return !wide && edge && Search(poses, x, S, Z, cur, true, best, n, sp, edge);
}

bool Timing::Search(const PoseHist &poses, const X4 &x, const std::vector<V3> &S, const std::vector<V3> &Z, double cur,
                    bool wide, double &best, int &n, Split &sp, bool &edge) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  sp = {nan, nan, 0, 0, nan};
  edge = false;
  n = 0;
  if (rec_.empty() || S.size() < 2) return false;
  double lo = wide ? -0.04 : cur - 0.015, hi = wide ? 0.10 : cur + 0.015, step = wide ? 0.0025 : 0.001;
  std::vector<const Rec *> fast;
  std::vector<V3> so, sd;
  double newest = rec_.back().tg;
  for (auto &r : rec_) {
    if (r.tg < newest - 120) continue;
    double w;
    M3 R; V3 p;
    if (!poses.Speed(r.tg - cur, w)) continue;
    if (w < 10) {
      if (!poses.Still(r.tg - cur) && poses.At(r.tg - cur, R, p)) { so.push_back(p + R * r.od); sd.push_back(R * r.dd); }
      continue;
    }
    if (w < 15 || w > 150) continue;
    if (!poses.At(r.tg - lo, R, p) || !poses.At(r.tg - hi, R, p)) continue;
    fast.push_back(&r);
  }
  X4 xs = x;
  if (!RefitSlow(xs, S, Z, so, sd)) return false;
  std::vector<V3> P, Zq;
  Predict(xs, S, Z, P, Zq);
  // only sightings of a base station count: other lights would pad n and flatten the error curve. kNearDeg is wide
  // enough for any timing in the search at 150 deg/s
  std::vector<const Rec *> near;
  for (const Rec *r : fast) {
    M3 R; V3 p;
    if (!poses.At(r->tg - cur, R, p)) continue;
    int k; double a;
    Nearest(P, Zq, p + R * r->od, R * r->dd, k, a);
    if (std::isfinite(a) && a < kNearDeg) near.push_back(r);
  }
  fast.swap(near);
  n = (int)fast.size();
  // the first (wide) estimate wants plenty of turning
  if (n < (wide ? kTimingFirstN : kTimingNextN)) return false;
  // each sighting's error at every timing tried, and which way the head turned about the vertical then
  std::vector<double> es;
  for (double e = lo; e <= hi + 1e-9; e += step) es.push_back(e);
  const size_t m = es.size();
  const double s2 = 0.3 * 0.3;
  std::vector<double> cost(fast.size() * m);
  std::vector<int> way(fast.size(), 0);
  for (size_t i = 0; i < fast.size(); i++) {
    const Rec *r = fast[i];
    Quat qa, qb;
    V3 pa, pb;
    if (poses.AtQ(r->tg - cur - 0.02, qa, pa) && poses.AtQ(r->tg - cur + 0.02, qb, pb)) {
      Quat d = qb * Quat{qa.w, -qa.x, -qa.y, -qa.z};  // the turn between, in the room
      double yaw = 2 * std::asin(std::max(-1.0, std::min(1.0, d.w < 0 ? -d.y : d.y))) * kDeg / 0.04;  // deg/s
      way[i] = yaw > kTimingTurn ? 1 : yaw < -kTimingTurn ? -1 : 0;
    }
    for (size_t j = 0; j < m; j++) {
      M3 R; V3 p;
      double &c = cost[i * m + j];
      if (!poses.At(r->tg - es[j], R, p)) { c = 1; continue; }
      int k; double a;
      Nearest(P, Zq, p + R * r->od, R * r->dd, k, a);
      c = std::isfinite(a) ? a * a / (a * a + s2) : 1;
    }
  }
  // the error curve's minimum on the sightings turning one way (1 left, -1 right, 0 all): none at the edge of the
  // search, or when it doesn't stand out of the error floor (a flat curve: no fast sightings of stations)
  auto at = [&](const std::vector<double> &cs, size_t &i) {  // the curve's lowest point, between grid steps
    i = std::min_element(cs.begin(), cs.end()) - cs.begin();
    if (i == 0 || i + 1 == m) return es[i];
    double c0 = cs[i - 1], c1 = cs[i], c2 = cs[i + 1], den = c0 - 2 * c1 + c2;
    double sh = den > 0 ? 0.5 * (c0 - c2) / den : 0;
    return es[i] + std::max(-1.0, std::min(1.0, sh)) * step;
  };
  auto minimum = [&](int w, double &b, int &k) {
    std::vector<double> cs(m, 0.0);
    k = 0;
    for (size_t i = 0; i < fast.size(); i++)
      if (!w || way[i] == w) {
        k++;
        for (size_t j = 0; j < m; j++) cs[j] += cost[i * m + j];
      }
    if (k < (wide ? kTimingFirstN : kTimingNextN) / (w ? 4 : 1)) return false;
    size_t i;
    b = at(cs, i);
    if (i == 0 || i + 1 == m) { edge = true; return false; }
    double mx = *std::max_element(cs.begin(), cs.end());
    return mx - cs[i] > 0.05 * mx;
  };
  // a camera a little off its calibration looks like a timing error one way while the head turns left and the other
  // way turning right: the timing is the two turns' mean (a Frame recording with another Frame's calibration: -1 and
  // 20 ms, 9.6 ms, where all of it put 17.9; Quest recordings' turns lie 0.6-5.5 ms apart)
  int k0;
  bool all = minimum(0, best, k0), l = minimum(1, sp.left, sp.nl), r = minimum(-1, sp.right, sp.nr);
  if (!all || !l || !r) {
    sp.left = sp.right = nan;
    return false;
  }
  if (std::fabs(sp.left - sp.right) > kTimingSplit) return false;
  best = (sp.left + sp.right) / 2;
  // how well the sightings pin it: the mean again on resampled sightings, each way's drawn with replacement
  std::vector<size_t> L, Rt;
  for (size_t i = 0; i < fast.size(); i++)
    if (way[i]) (way[i] > 0 ? L : Rt).push_back(i);
  std::mt19937 rng(1);
  std::vector<double> bs;
  for (int b = 0; b < kTimingBoot; b++) {
    double side[2];
    for (int s = 0; s < 2; s++) {
      const std::vector<size_t> &I = s ? Rt : L;
      std::uniform_int_distribution<size_t> u(0, I.size() - 1);
      std::vector<double> cs(m, 0.0);
      for (size_t k = 0; k < I.size(); k++) {
        const double *c = &cost[I[u(rng)] * m];
        for (size_t j = 0; j < m; j++) cs[j] += c[j];
      }
      size_t i;
      side[s] = at(cs, i);
    }
    bs.push_back((side[0] + side[1]) / 2);
  }
  std::sort(bs.begin(), bs.end());
  sp.ci = bs[bs.size() * 95 / 100] - bs[bs.size() * 5 / 100];
  return sp.ci <= kTimingCI;
}
static std::string Join(const std::string &dir, const char *name) {
  if (dir.empty()) return name;
  char e = dir.back();
  return dir + ((e == '\\' || e == '/') ? "" : "\\") + name;
}

static StationsFile LoadStations(const std::string &dir) {
  StationsFile f;
  f.Load(Join(dir, "stations.json"));
  return f;
}

Sync::Sync(SyncConfig cfg, LogFn log)
    : cfg_(std::move(cfg)), log_(std::move(log)), sfile_(LoadStations(cfg_.dir)), frame_(sfile_, log_, cfg_.shared_up) {
  if (cfg_.arrival_clock) expo_ = kExpoArrival;
  if (cfg_.shared_up) log_("Matching the raw SteamVR layout by yaw and translation");
  else if (sfile_.loaded)
    log_(Fmt("reference frame: anchor %s%s, %d measured station(s)%s", sfile_.anchor.c_str(),
             sfile_.autogen ? " (automatic)" : "", (int)sfile_.fix.size(),
             frame_.layout() ? Fmt(", the fit of %d stations", (int)sfile_.ref.size()).c_str() : ""));
  else
    log_("no stations.json yet: the reference frame is set the first time base stations show up");
  if (cfg_.per_headset) {
    seeded_ = true;  // this headset's state.json is read once it's known (ApplyHeadset)
  } else {
    state_path_ = Join(cfg_.dir, "state.json");
    LoadState();
  }
}

Sync::~Sync() { SetRecord(nullptr); }

void Sync::LoadState() {
  saved_manual_.clear();
  quest_.clear();
  {
    std::lock_guard<std::mutex> g(st_m_);
    timings_.clear();
  }
  saved_cs_.clear();
  saved_timings_.clear();
  has_saved_ = false;
  seeded_ = true;
  std::string text;
  JVal d;
  if (state_path_.empty()) return;
  if (ReadFile(state_path_ + ".manual.json", text) && JParse(text, d)) {
    for (auto &[key, row] : d.o) {
      auto v = row.nums();
      // The last field marks a usable station-relative offset. An unbound
      // pin only has coordinates in the previous session's tracking space.
      if (v.size() == 7 && v[6] == 1 && std::all_of(v.begin(), v.end(), [](double x) { return std::isfinite(x); }))
        cal_lock_.st[key] = {{}, {v[3], v[4], v[5]}, 0, true, false};
    }
  }
  d = JVal{};
  if (!ReadFile(state_path_, text) || !JParse(text, d)) return;
  if (const JVal *q = d.get("quest_stations"))
    for (auto &kv : q->o) {
      auto v = kv.second.nums();
      if (v.size() >= 3) quest_[kv.first] = {v[0], v[1], v[2]};
    }
  // timings checked as Timing::Estimate does since 1.13 ("timing", before, could be a camera's error or noise: one sat
  // at -6.2 ms for a Frame and kept it from ever finding the base stations)
  if (const JVal *t = d.get("pose_timing")) {
    std::lock_guard<std::mutex> g(st_m_);
    for (auto &kv : t->o)
      if (kv.second.t == JVal::Num) timings_[kv.first] = kv.second.n;
  }
  seeded_ = quest_.empty();
}

void Sync::SaveManual() {
  if (state_path_.empty()) return;
  std::string text = "{";
  for (const auto &[key, s] : cal_lock_.st) {
    if (text.size() > 1) text += ",";
    text += "\n  " + JsonString(key) +
            Fmt(": [%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%d]", s.ideal.x, s.ideal.y, s.ideal.z, s.offset.x, s.offset.y, s.offset.z,
                s.light != 0 || s.recovering);
  }
  if (text == saved_manual_) return;
  if (WriteFileAtomic(state_path_ + ".manual.json", text + "\n}\n")) saved_manual_ = text;
  else log_("Could not save manual station offsets");
}

void Sync::SaveState(const X4 &x, const std::map<std::string, V3> &cs, bool force) {
  if (state_path_.empty()) return;  // the headset isn't known yet
  bool moved = force || !has_saved_ || std::fabs(x[0] - saved_x_[0]) * kDeg > 0.01 || cs.size() != saved_cs_.size() ||
               timings_.size() != saved_timings_.size();
  for (int i = 1; i < 4; i++) moved = moved || std::fabs(x[i] - saved_x_[i]) > 0.001;
  for (auto &kv : cs) {
    auto it = saved_cs_.find(kv.first);
    moved = moved || it == saved_cs_.end() || norm(kv.second - it->second) > 0.001;
  }
  for (auto &kv : timings_) {
    auto it = saved_timings_.find(kv.first);
    moved = moved || it == saved_timings_.end() || std::fabs(kv.second - it->second) > 0.0001;
  }
  if (!moved) return;  // under 0.01 deg / 1 mm / 0.1 ms: the file already has it
  saved_x_ = x;
  saved_cs_ = cs;
  saved_timings_ = timings_;
  has_saved_ = true;
  std::string s = "{\n \"quest_stations\": {";
  bool first = true;
  M3 R = Ry(x[0]);
  for (auto &kv : cs) {
    V3 q = R * kv.second + V3{x[1], x[2], x[3]};
    s += Fmt("%s\n  \"%s\": [%.5f, %.5f, %.5f]", first ? "" : ",", kv.first.c_str(), q.x, q.y, q.z);
    first = false;
  }
  s += Fmt("%s},\n \"x\": [%.9f, %.9f, %.9f, %.9f],\n \"pose_timing\": {", cs.empty() ? "" : "\n ", x[0], x[1], x[2], x[3]);
  first = true;
  for (auto &kv : timings_) { s += Fmt("%s\n  \"%s\": %.5f", first ? "" : ",", kv.first.c_str(), kv.second); first = false; }
  s += Fmt("%s},\n \"saved\": \"%s\"\n}\n", timings_.empty() ? "" : "\n ", Now().c_str());
  WriteFileAtomic(state_path_, s);
}

// 4-DOF fit raw -> Quest from the stations both know
bool Sync::Seed(const std::map<std::string, V3> &raw, X4 &x, double &miss) {
  std::vector<V3> S, Q;
  for (auto &kv : raw) {
    auto it = quest_.find(kv.first);
    if (it != quest_.end()) { S.push_back(kv.second); Q.push_back(it->second); }
  }
  if (S.size() < 2) return false;
  x = YawFit(S, Q);
  V3 t{x[1], x[2], x[3]};
  miss = 0;
  for (size_t i = 0; i < S.size(); i++) miss = std::max(miss, norm(Ry(x[0]) * S[i] + t - Q[i]));
  return true;
}

bool Sync::SetCalibration(const std::string &json, std::string *err, double pc) {
  std::lock_guard<std::mutex> g(net_);
  if (!optics_.Load(json, err)) return false;
  calibration_ = json;
  Rec(pc, "J calibration %s", JsonString(json).c_str());
  have_optics_ = true;
  std::string left_out = optics_.Unused();
  if (!left_out.empty()) log_("cameras " + left_out + " left out: they look down, the base stations hang above");
  // a Quest's frame period is one of two, the other headsets' are learned from their frames
  grid_quest_ = optics_.headset() == Optics::kQuest && !cfg_.learn_grid;
  grid_ = FrameGrid(grid_quest_);
  grid_logged_.clear();
  return true;
}

void Sync::HeadsetReset() {
  std::lock_guard<std::mutex> g(net_);
  clock_.Clear();
  grid_ = FrameGrid(grid_quest_);
  grid_logged_.clear();
  waiting_.clear();
  exposures_.clear();
}

void Sync::SetStreamer(const std::string &system) {
  std::lock_guard<std::mutex> g(st_m_);
  if (system == streamer_) return;
  streamer_ = system;
  auto it = timings_.find(system);
  if (it != timings_.end() && cfg_.learn_timing) {
    expo_ = it->second;
    timing_learned_ = true;
    log_(Fmt("timing for %s: %.1f ms (learned before)", system.c_str(), it->second * 1000));
  }
}

std::string HeadsetId(const std::string &serial) {
  if (serial.empty() || serial == "unknown") return "";
  uint32_t h = 2166136261u;  // FNV-1a
  for (unsigned char c : serial) { h ^= c; h *= 16777619u; }
  return Fmt("%08x", h);
}

// "Steam-Frame-1a2b3c4d": the model for the eye, a hash of the serial to tell two of a kind apart
void Sync::SetHeadset(const std::string &serial, const std::string &model) {
  std::string name;
  for (char c : model.substr(0, 32)) {
    if (std::isalnum((unsigned char)c)) name += c;
    else if (!name.empty() && name.back() != '-') name += '-';
  }
  while (!name.empty() && name.back() == '-') name.pop_back();
  if (name.empty()) name = "headset";
  std::string id = HeadsetId(serial), key = id.empty() ? name : name + "-" + id;
  std::lock_guard<std::mutex> g(hs_m_);
  hs_pending_ = key;
  hs_new_ = true;
}

// A headset other than the one before has its own state.json (headsets/<key>/): what the last one's cameras saw says
// nothing of this one's tracking space, or of how its streamer times its poses. The single state.json of earlier
// versions goes to the first headset that connects.
void Sync::ApplyHeadset() {
  if (!hs_new_.exchange(false)) return;
  std::string key;
  {
    std::lock_guard<std::mutex> g(hs_m_);
    key = hs_pending_;
  }
  if (key == hs_key_) return;  // the same headset again: it reconnected
  namespace fs = std::filesystem;
  const bool first = hs_key_.empty();
  hs_key_ = key;
  std::error_code ec;
  fs::path dir = fs::path(cfg_.dir) / "headsets" / key, legacy = fs::path(cfg_.dir) / "state.json";
  fs::create_directories(dir, ec);
  const std::string path = (dir / "state.json").string();
  bool adopted = false;
  if (first && !fs::exists(path, ec) && fs::exists(legacy, ec)) {
    fs::rename(legacy, path, ec);
    adopted = !ec;
  }
  state_path_ = path;
  if (!first) { CalReset(); ClearAlignment(); }
  LoadState();
  {
    std::lock_guard<std::mutex> g(st_m_);
    ApplyTiming();
  }
  log_(Fmt("state for %s: headsets\\%s\\state.json%s", key.c_str(), key.c_str(),
           adopted ? " (the state.json of earlier versions, moved there)"
                   : quest_.empty() ? " (nothing saved yet)" : Fmt(" (%d base stations saved)", (int)quest_.size()).c_str()));
}

// expo_ for the current streamer from timings_ (st_m_ held); the default when it has none
void Sync::ApplyTiming() {
  auto it = timings_.find(streamer_);
  if (!streamer_.empty() && it != timings_.end() && cfg_.learn_timing) {
    expo_ = it->second;
    timing_learned_ = true;
    log_(Fmt("timing for %s: %.1f ms (learned before)", streamer_.c_str(), it->second * 1000));
  } else {
    expo_ = cfg_.arrival_clock ? kExpoArrival : kExpoDefault;
    timing_learned_ = false;
  }
}

// the sightings, the fit and what hung on them: gone, the lighthouse devices uncorrected until the next acquisition
void Sync::ClearAlignment() {
  map_ = LightMap{};
  layout_.clear();
  have_optical_ = locked_ = false;
  optical_ = {};
  {
    std::lock_guard<std::mutex> g(net_);
    exposures_.clear(); waiting_.clear(); timing_ = Timing{};
  }
  {
    std::lock_guard<std::mutex> g(st_m_);
    last_st_ = StepStat();
  }
  have_applied_ = false;
  applied_ = X4{};
  lock_time_ = -1;
  sum_t_ = -1;
  sum_n_ = 0;
}

void Sync::ForceRecalibrate() {
  ClearAlignment();
  CalReset();  // the pinned stations go with the rest
  SaveManual();
  quest_.clear();
  seeded_ = true;
  {
    std::lock_guard<std::mutex> g(st_m_);
    timings_.clear();
    ApplyTiming();
  }
  // an automatic reference frame is pinned again from SteamVR's stations as they are now (and its level found again);
  // a measured one is the user's own and stays
  if (sfile_.autogen || !sfile_.loaded) {
    sfile_ = StationsFile();
    frame_.Reset();
    std::remove(Join(cfg_.dir, "stations.json").c_str());
  }
  SaveState(X4{}, {}, true);  // the saved alignment goes too, or a restart would seed from it
  Rec(last_step_, "I recalibrate");
  log_("force recalibrate: everything learned about the alignment is dropped, starting over");
}

void Sync::OnHmdPose(double t, const Quat &q, V3 p) {
  poses_.Add(t, q, p);
  if (recording_ && t - last_prec_ >= 0.004) {  // recordings: the HMD at ~250 Hz like the old poller, 3x4 row-major
    last_prec_ = t;
    M3 R = ToM3(q);
    Rec(t, "P 0 %.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f", R.m[0][0], R.m[0][1], R.m[0][2], p.x,
        R.m[1][0], R.m[1][1], R.m[1][2], p.y, R.m[2][0], R.m[2][1], R.m[2][2], p.z);
  }
}

void Sync::OnBodyPose(int dev, double t, V3 raw) {
  std::lock_guard<std::mutex> g(body_m_);
  double &last = body_last_[dev];
  if (t - last < 0.1) return;  // 10 Hz is plenty
  last = t;
  body_.push_back({t, dev, raw});
  if (recording_) body_new_.push_back({t, dev, raw});
  while (!body_.empty() && body_.front().t < t - 45) body_.pop_front();
}

void Sync::SetRecord(FILE *f) {
  recording_ = false;
  { std::lock_guard<std::mutex> g(rec_m_); rec_stopping_ = true; }
  rec_cv_.notify_one();
  if (rec_writer_.joinable()) rec_writer_.join();  // writes what is queued
  if (rec_) fclose(rec_);
  rec_ = f;
  if (!f) return;
  {
    std::lock_guard<std::mutex> g(rec_m_);
    rec_stopping_ = false;
    rec_dropped_ = 0;
    rec_bytes_ = 0;
    rec_queue_.clear();
  }
  rec_writer_ = std::thread([this, f] {
    for (;;) {
      std::deque<std::string> batch;
      {
        std::unique_lock<std::mutex> g(rec_m_);
        rec_cv_.wait(g, [&] { return rec_stopping_ || !rec_queue_.empty(); });
        if (rec_queue_.empty() && rec_stopping_) break;
        batch.swap(rec_queue_);
        rec_bytes_ = 0;
      }
      for (const auto &line : batch) fwrite(line.data(), 1, line.size(), f);
    }
    if (rec_dropped_) fprintf(f, "%lld D record_loss dropped=%llu\n", rec_last_ns_, (unsigned long long)rec_dropped_);
    fflush(f);
  });
  recording_ = true;
}

// A record is queued for the writer thread; one over the queue limit is dropped and counted. Any length: a camera
// calibration is tens of KB.
void Sync::Rec(double t, const char *fmt, ...) {
  if (!recording_) return;
  va_list ap;
  va_start(ap, fmt);
  va_list measure;
  va_copy(measure, ap);
  int length = vsnprintf(nullptr, 0, fmt, measure);
  va_end(measure);
  if (length < 0) { va_end(ap); return; }
  std::vector<char> body((size_t)length + 1);
  vsnprintf(body.data(), body.size(), fmt, ap);
  va_end(ap);
  long long ns = (long long)std::llround(t * 1e9);
  std::string line = std::to_string(ns) + " " + body.data() + "\n";
  for (;;) {
    {
      std::lock_guard<std::mutex> g(rec_m_);
      if (!recording_ || rec_stopping_) return;
      rec_last_ns_ = ns;
      bool full = rec_bytes_ + line.size() > kRecQueue && rec_bytes_ > 0;
      if (full && !cfg_.lossless_record) { rec_dropped_++; return; }
      if (!full) {
        rec_bytes_ += line.size();
        rec_queue_.push_back(std::move(line));
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));  // a tool replaying faster than the disk writes: wait
  }
  rec_cv_.notify_one();
}

// the driver's facts about this session (settings, headset, devices): kept for Snapshot too, as a recording can start
// after them
void Sync::Metadata(double now, const std::string &key, const std::string &value) {
  { std::lock_guard<std::mutex> g(meta_m_); metadata_[key] = value; }
  Rec(now, "J %s %s", key.c_str(), JsonString(value).c_str());
}

// What a recording starts from, so that it can be read (and replayed) without the machine it came from: the camera
// calibration, the saved files, the clock, the poses and sightings kept, the frame and the alignment so far.
void Sync::SnapshotLights(double now) {
  Rec(now, "D light_map count=%zu next=%d", map_.lights.size(), map_.nextId);
  {
    std::lock_guard<std::mutex> g(raw_m_);
    for (auto &[key, st] : raw_) {
      auto q = ToQuat(st.second);
      Rec(now, "D light_raw serial=%s p=%.12g,%.12g,%.12g q=%.12g,%.12g,%.12g,%.12g", key.c_str(), st.first.x, st.first.y,
          st.first.z, q.w, q.x, q.y, q.z);
    }
  }
  for (const auto &l : map_.lights) {
    Rec(now,
        "D light_source id=%d p=%.12g,%.12g,%.12g normal=%.12g,%.12g,%.12g radius=%.12g sigma=%.12g rms=%.12g "
        "confidence=%.12g absence=0 hits=%d misses=%d last=%.9f refit=%.9f dirty=%d hit_score=%.17g first=%.9f",
        l.id, l.p.x, l.p.y, l.p.z, l.normal.x, l.normal.y, l.normal.z, l.radius, l.sigma, l.rms, l.confidence,
        l.hits, l.misses, l.last, l.refit, l.dirty, l.hitScore, l.first);
    for (auto &r : l.samples)
      Rec(now, "D light_ray id=%d t=%.9f o=%.12g,%.12g,%.12g d=%.12g,%.12g,%.12g radius=%.12g", l.id, r->time, r->o.x,
          r->o.y, r->o.z, r->d.x, r->d.y, r->d.z, r->radius);
    for (auto &[cam, v] : l.views)
      Rec(now, "D light_view id=%d cam=%d bearing=%.12g,%.12g,%.12g offset=%.12g,%.12g,%.12g margin=%.12g", l.id, cam,
          v.bearing.x, v.bearing.y, v.bearing.z, v.offset.x, v.offset.y, v.offset.z, v.margin);
    for (int other : l.distinct) Rec(now, "D light_distinct id=%d other=%d", l.id, other);
  }
  auto &m = map_.best;
  for (auto &[key, s] : m.layout) {
    Rec(now, "D light_station serial=%s id=%d p=%.12g,%.12g,%.12g axis=%.12g,%.12g,%.12g", key.c_str(),
        m.ids.count(key) ? m.ids.at(key) : 0, s.p.x, s.p.y, s.p.z, s.axis.x, s.axis.y, s.axis.z);
  }
  if (m.score)
    Rec(now, "D light_fit score=%.12g a=%d b=%d yaw=%.12g offset=%.12g,%.12g,%.12g", m.score, m.a, m.b, m.pose.yaw,
        m.pose.offset.x, m.pose.offset.y, m.pose.offset.z);
  for (auto &[key, s] : cal_lock_.st)
    Rec(now, "D light_pin serial=%s ideal=%.12g,%.12g,%.12g offset=%.12g,%.12g,%.12g anchored=%d light=%d ref=station recovering=%d has_target=%d", key.c_str(), s.ideal.x,
        s.ideal.y, s.ideal.z, s.offset.x, s.offset.y, s.offset.z, s.light != 0, s.light, s.recovering, s.hasTarget);
}

bool Sync::RestoreLight(const std::string &r) {
  if (r.compare(0, 8, "D light_") != 0) return false;
  const char *s = r.c_str() + 8;
  int id, flag;
  char key[128];
  auto &m = map_.best;
  if (sscanf(s, "map count=%*d next=%d", &id) == 1 && id > 0 && id < 10000000) {
    map_ = LightMap{};
    map_.nextId = id;
    cal_lock_.Clear();
    return true;
  }
  V3 p, n;
  Quat q;
  if (sscanf(s, "raw serial=%127s p=%lf,%lf,%lf q=%lf,%lf,%lf,%lf", key, &p.x, &p.y, &p.z, &q.w, &q.x, &q.y, &q.z) == 8) {
    std::lock_guard<std::mutex> g(raw_m_);
    raw_[key] = {p, ToM3(q)};
    return true;
  }
  if (sscanf(s, "station serial=%127s id=%d p=%lf,%lf,%lf axis=%lf,%lf,%lf", key, &id, &p.x, &p.y, &p.z, &n.x, &n.y, &n.z) ==
      8) {
    m.layout[key] = {p, n};
    if (id && map_.Find(id)) m.ids[key] = id;
    return true;
  }
  id = 0;
  if (sscanf(s, "pin serial=%127s ideal=%lf,%lf,%lf offset=%lf,%lf,%lf anchored=%d light=%d", key, &p.x, &p.y, &p.z, &n.x, &n.y, &n.z,
             &flag, &id) >= 8) {
    // Older snapshots may use a light-relative offset. Keep the manual target
    // and establish a station-relative correction on the first match.
    cal_lock_.st[key] = {p, n, flag && strstr(s, " ref=station") && map_.Find(id) ? id : 0,
                         strstr(s, " recovering=1") != nullptr, !strstr(s, " has_target=0")};
    return true;
  }
  double score;
  if (sscanf(s, "fit score=%lf a=%d b=%d yaw=%lf offset=%lf,%lf,%lf", &score, &m.a, &m.b, &m.pose.yaw, &p.x, &p.y, &p.z) ==
          7 &&
      m.ids.size() >= 2) {
    m.score = score;
    m.pose.offset = p;
    return true;
  }
  LightMap::Light l;
  if (sscanf(s,
             "source id=%d p=%lf,%lf,%lf normal=%lf,%lf,%lf radius=%lf sigma=%lf rms=%lf confidence=%lf absence=%*lf hits=%d "
             "misses=%d last=%lf refit=%lf dirty=%d",
             &l.id, &l.p.x, &l.p.y, &l.p.z, &l.normal.x, &l.normal.y, &l.normal.z, &l.radius, &l.sigma, &l.rms,
             &l.confidence, &l.hits, &l.misses, &l.last, &l.refit, &flag) == 16 &&
      l.id > 0 && l.id < map_.nextId && map_.lights.size() < 128) {
    l.dirty = flag != 0;
    // Older snapshots have counts but only the most recent fit confidence.
    l.hitScore = l.confidence * l.hits;
    if (auto field = strstr(s, " hit_score=")) sscanf(field, " hit_score=%lf", &l.hitScore);
    l.first = l.last - 5;  // legacy snapshots contain already published lights
    if (auto field = strstr(s, " first=")) sscanf(field, " first=%lf", &l.first);
    map_.lights.push_back(std::move(l));
    return true;
  }
  if (map_.lights.empty()) return false;
  auto &last = map_.lights.back();
  double t, radius;
  if (sscanf(s, "ray id=%d t=%lf o=%lf,%lf,%lf d=%lf,%lf,%lf radius=%lf", &id, &t, &p.x, &p.y, &p.z, &n.x, &n.y, &n.z,
             &radius) == 9 &&
      id == last.id && last.samples.size() < 128) {
    last.samples.push_back(std::make_shared<LightMap::Ray>(LightMap::Ray{p, n, radius, 0, false, t, 0, id}));
    return true;
  }
  if (sscanf(s, "view id=%d cam=%d bearing=%lf,%lf,%lf offset=%lf,%lf,%lf margin=%lf", &id, &flag, &p.x, &p.y, &p.z, &n.x,
             &n.y, &n.z, &radius) == 9 &&
      id == last.id) {
    last.views[flag] = {p, n, radius};
    return true;
  }
  if (sscanf(s, "distinct id=%d other=%d", &id, &flag) == 2 && id == last.id) {
    last.distinct.insert(flag);
    return true;
  }
  return false;
}

void Sync::Snapshot(double now) {
  if (!recording_) return;
  Rec(now, "I recording_schema 1");
  TraceFn trace = [this](double t, const std::string &s) { Rec(t, "%s", s.c_str()); };
  {
    std::lock_guard<std::mutex> g(net_);
    Rec(now, "J calibration %s", JsonString(calibration_).c_str());
    clock_.Trace(now, trace);
    optics_.Trace(now, trace);
    Rec(now, "D initial timing_s=%.9f timing_learned=%d applied=%d paused=%d applied_x=%.9f,%.9f,%.9f,%.9f", expo_.load(),
        timing_learned_.load(), have_applied_, paused_, applied_[0], applied_[1], applied_[2], applied_[3]);
  }
  {
    std::lock_guard<std::mutex> g(meta_m_);
    for (const auto &kv : metadata_) Rec(now, "J %s %s", kv.first.c_str(), JsonString(kv.second).c_str());
  }
  {
    std::lock_guard<std::mutex> g(st_m_);
    Rec(now, "J streamer %s", JsonString(streamer_).c_str());
  }
  std::vector<std::pair<std::string, std::string>> files{{"stations.json", Join(cfg_.dir, "stations.json")},
                                                         {"state.json", state_path_},
                                                         {"gravity.json", Join(cfg_.dir, "gravity.json")},
                                                         {"relations.json", Join(cfg_.dir, "relations.json")}};
  for (const auto &f : files) {
    std::string text;
    bool exists = !f.second.empty() && ReadFile(f.second, text);
    Rec(now, "J %s %s", f.first.c_str(), JsonString(text).c_str());
    Rec(now, "D state_snapshot file=%s exists=%d", f.first.c_str(), exists);
  }
  Rec(now, "D config arrival_clock=%d learn_timing=%d learn_grid=%d shared_up=%d wmax_deg_s=%.3f pose_wait_s=%.3f lightmap=1",
      cfg_.arrival_clock, cfg_.learn_timing, cfg_.learn_grid, cfg_.shared_up, kWmax, kPoseWait);
  Rec(now, "D sync_timers seeded=%d last_step=%.9f last_timing=%.9f last_level=%.9f lock_time=%.9f", seeded_, last_step_,
      last_timing_, last_level_, lock_time_);
  M3 C;
  V3 t;
  frame_.Rotation(C, t);
  Quat q = ToQuat(C), l = ToQuat(sfile_.level), g = ToQuat(frame_.gravity());
  Rec(now, "D reference_initial layout=%d ok=%d q=%.9f,%.9f,%.9f,%.9f t=%.9f,%.9f,%.9f level_q=%.9f,%.9f,%.9f,%.9f gravity_q=%.9f,%.9f,%.9f,%.9f",
      frame_.layout(), frame_.ok(), q.w, q.x, q.y, q.z, t.x, t.y, t.z, l.w, l.x, l.y, l.z, g.w, g.x, g.y, g.z);
  poses_.TraceHistory(now, trace);
  SnapshotLights(now);
  {
    std::lock_guard<std::mutex> g2(body_m_);
    for (const auto &b : body_) Rec(now, "D history_body t=%.9f dev=%d raw=%.9f,%.9f,%.9f", b.t, b.dev, b.p.x, b.p.y, b.p.z);
  }
  last_s_ = 0;  // the stations go into the recording at the first Tick, not up to 10 s on
}

// Snapshot's records back in (qlhs_replay, so that a replay starts from the state the recording did): the clock, the
// timing, the timers, the head poses, the worn devices, the solver's sightings and fit
int Sync::RestoreStart(const std::vector<std::string> &records) {
  int n = 0;
  for (const std::string &r : records) {
    if (RestoreLight(r)) { n++; continue; }
    if (r.compare(0, 2, "D ") != 0) continue;
    const char *s = r.c_str() + 2;
    if (!strncmp(s, "clock ", 6)) {
      int has, dirty;
      double a, b, x0, rtt;
      if (sscanf(s + 6, "has=%d dirty=%d slope=%lf offset_s=%lf reference_hs=%lf rtt_s=%lf", &has, &dirty, &a, &b, &x0, &rtt) == 6) {
        std::lock_guard<std::mutex> g(net_);
        clock_.Restore(has != 0, dirty != 0, a, b, x0, rtt);
        n++;
      }
    } else if (!strncmp(s, "clock_bin ", 10)) {
      long long bin;
      double hs, d, rtt;
      if (sscanf(s + 10, "bin=%lld hs=%lf offset_s=%lf rtt_s=%lf", &bin, &hs, &d, &rtt) == 4) {
        std::lock_guard<std::mutex> g(net_);
        clock_.RestoreBin(bin, hs, d, rtt);
        n++;
      }
    } else if (!strncmp(s, "initial ", 8)) {
      double e, a[4];
      int learned, applied, paused;
      if (sscanf(s + 8, "timing_s=%lf timing_learned=%d applied=%d paused=%d applied_x=%lf,%lf,%lf,%lf", &e, &learned, &applied,
                 &paused, &a[0], &a[1], &a[2], &a[3]) == 8) {
        expo_ = e;
        timing_learned_ = learned != 0;
        have_applied_ = applied != 0;
        paused_ = paused != 0;
        for (int i = 0; i < 4; i++) applied_[i] = a[i];
        applied_rotation_=ToQuat(Ry(applied_[0]));
        n++;
      }
    } else if (!strncmp(s, "sync_timers ", 12)) {
      int seeded;
      if (sscanf(s + 12, "seeded=%d last_step=%lf last_timing=%lf last_level=%lf lock_time=%lf", &seeded, &last_step_, &last_timing_,
                 &last_level_, &lock_time_) == 5) {
        seeded_ = seeded != 0;
        n++;
      }
    } else if (!strncmp(s, "history_pose ", 13)) {
      double t, q[4], p[3];
      if (sscanf(s + 13, "t=%lf q=%lf,%lf,%lf,%lf p=%lf,%lf,%lf", &t, &q[0], &q[1], &q[2], &q[3], &p[0], &p[1], &p[2]) == 8) {
        poses_.Add(t, Quat{q[0], q[1], q[2], q[3]}, V3{p[0], p[1], p[2]});
        n++;
      }
    } else if (!strncmp(s, "history_body ", 13)) {
      double t, p[3];
      int dev;
      if (sscanf(s + 13, "t=%lf dev=%d raw=%lf,%lf,%lf", &t, &dev, &p[0], &p[1], &p[2]) == 5) {
        std::lock_guard<std::mutex> g(body_m_);
        body_.push_back({t, dev, V3{p[0], p[1], p[2]}});
        body_last_[dev] = std::max(body_last_[dev], t);
        n++;
      }
    }
  }
  brk_seen_ = poses_.brk_id();  // the breaks in the poses restored are not news
  return n;
}

FILE *g_ray_dump = nullptr;

// one lhsight line: "F cam k t_us mean nblobs [x y npx peak]..." (x, y in pixels * 10)
void Sync::OnLine(double pc, const char *line) {
  if (line[0] != 'F' || line[1] != ' ') return;
  Rec(pc, "%s", line);
  int cam, nb;
  unsigned k;
  long long tus;
  int mean, off = 0;
  if (sscanf(line, "F %d %u %lld %d %d%n", &cam, &k, &tus, &mean, &nb, &off) < 5) return;
  std::lock_guard<std::mutex> g(net_);
  processing_pc_ = pc;
  if (have_optics_ && !optics_.Used(cam)) return;  // a camera that can't see the base stations: not worth a frame grid
  nframes_++;
  double hs = tus / 1e6;
  if (cfg_.arrival_clock) clock_.AddArrival(pc, hs);
  double lag = 0;
  // the Frame stamps its frames itself, and so does a Galaxy XR with sensor stamps; the Quest's are when lhsight found
  // them, the grid takes the poll lag off. With exact times the grid still learns the frame period, for the channel check
  bool grid_lag = nb >= 0 && grid_.Lag(cam, hs, lag);
  if (optics_.exact_time()) lag = 0;
  bool have_lag = nb >= 0 && (optics_.exact_time() || grid_lag);
  if (nb >= 0) {  // the frame period: log it when it's found or moves
    double p = grid_.period(cam), &was = grid_logged_[cam];
    if (p > 0 && std::fabs(p - was) > 0.0001) {
      log_(Fmt("camera %d: short frames every %.3f ms", cam, p * 1000));
      was = p;
    }
  }
  if (nb < 0) return;
  std::vector<Spot> bl;
  {
    const char *s = line + off;
    for (int i = 0; i < nb; i++) {
      int x10, y10, npx, peak, used = 0;
      if (sscanf(s, " %d %d %d %d%n", &x10, &y10, &npx, &peak, &used) < 4) break;
      s += used;
      bl.push_back({x10, y10, npx, peak});
    }
  }
  nb = (int)bl.size();
  spots_.frames++;
  spots_.seen += nb;
  if (!have_optics_) { spots_.other += nb; TraceSpots({pc, NAN, NAN, NAN, cam, have_lag, bl, k}, "missing_calibration", NAN); return; }
  double hg = have_lag ? hs - lag : std::numeric_limits<double>::quiet_NaN();  // frame time, headset clock
  double grid_pc;
  if (!clock_.Map(hs - (have_lag ? lag : 0.0), grid_pc)) {
    spots_.other += nb;
    TraceSpots({pc, NAN, hg, NAN, cam, have_lag, bl, k}, "unmapped_clock", NAN);
    return;
  }
  double expo = expo_;
  double t = grid_pc - expo - (have_lag ? 0.0 : kLagFallback);
  Rec(pc, "D frame cam=%d seq=%u hs=%.9f grid_pc=%.9f pose_t=%.9f lag_s=%.9f exact_time=%d have_lag=%d period_s=%.9f rtt_s=%.9f waiting=%zu blobs=%d",
      cam, k, hs, grid_pc, t, lag, optics_.exact_time(), have_lag, grid_.period(cam), clock_.rtt(), waiting_.size(), nb);
  waiting_.push_back({pc, t, hg, grid_pc, cam, have_lag, std::move(bl), k});
  // the frames whose head pose is in (one after their pose time), or that waited long enough, oldest first
  while (!waiting_.empty()) {
    V3 lp;
    double lt;
    const Shot &f = waiting_.front();
    if (!(pc - f.pc >= kPoseWait || (poses_.Latest(lp, &lt) && lt > f.t))) break;
    processing_pc_ = pc;
    Use(f);
    waiting_.pop_front();
  }
}

void Sync::Use(const Shot &f) {
  const double t = f.t, hg = f.hg, grid_pc = f.grid_pc;
  const int cam = f.cam, nb = (int)f.bl.size();
  const bool have_lag = f.have_lag;
  const std::vector<Spot> &bl = f.bl;
  M3 R;
  V3 p;
  double w;
  if (!poses_.At(t, R, p) || !poses_.Speed(t, w)) {
    spots_.other += nb;
    TraceSpots(f, "missing_pose", NAN);
    return;
  }
  bool still = poses_.Still(t);
  {  // while SteamVR's headset stands still, do the lamps and windows the cameras see stand still too?
    std::vector<std::pair<double, double>> big;
    for (const Spot &b : bl)
      if (b.npx >= kLampPx) big.push_back({b.x10 / 10.0, b.y10 / 10.0});
    auto &prev = prev_big_[cam];
    if (!still)
      img_moved_ = img_still_ = 0;
    else if (!prev.empty())
      for (auto &q : big) {
        double d = 1e9;
        for (auto &o : prev) d = std::min(d, std::hypot(q.first - o.first, q.second - o.second));
        img_still_ += d <= 3;
        img_moved_ += d > 10;
      }
    prev = big;
  }
  const CamCal &c = optics_.Camera(cam);
  const double focal = std::sqrt(c.f * c.fy);
  LightMap::Exposure e{t, cam, p, R, w <= kWmax};
  for (const Spot &b : bl) {
    V3 o, d;
    double x = b.x10 / 10., y = b.y10 / 10.;
    if (!optics_.Ray(cam, x - .5, y - .5, o, d) || !(focal > 0) || b.npx < 0) {
      ++spots_.other;
      e.valid = false;
      continue;
    }
    if (have_lag && cfg_.learn_timing && !still && b.npx <= kMaxPx)
      timing_.Record(grid_pc, o, d, hg, cam, b.peak >= kBright);
    V3 O = p + R * o, D = R * d;
    if (g_ray_dump) {
      fprintf(g_ray_dump, "R %.6f %d %.6f %.6f %.6f %.7f %.7f %.7f %.6f %.6f %.6f %.1f %d\n", t, cam, O.x, O.y, O.z, D.x,
              D.y, D.z, p.x, p.y, p.z, w, b.peak);
    }
    if (w > kWmax) {
      ++spots_.fast;
      continue;
    }
    double pixels = std::sqrt(b.npx / kPi), edge = std::min({x, y, c.w - x, c.h - y});
    e.rays.push_back(std::make_shared<LightMap::Ray>(
        LightMap::Ray{O, D, pixels / focal, std::clamp((edge - 6) * .65 / focal, 0., .25), edge <= pixels + 1}));
    ++spots_.used;
  }
  // Keep triangulation off both the network and SteamVR pose callbacks.
  if (exposures_.size() >= 256) exposures_.pop_front();
  exposures_.push_back(std::move(e));
  TraceSpots(f, nullptr, w, &R, &p);
}

void Sync::TraceSpots(const Shot &f, const char *reason, double speed, const M3 *R, const V3 *p) {
  if (!recording_) return;
  double before, after, latest;
  poses_.TraceBracket(f.t, before, after, latest);
  for (size_t i = 0; i < f.bl.size(); i++) {
    const Spot &b = f.bl[i];
    V3 o{NAN, NAN, NAN}, d{NAN, NAN, NAN};
    bool ray = have_optics_ && optics_.Ray(f.cam, b.x10 / 10.0 - 0.5, b.y10 / 10.0 - 0.5, o, d);
    if (ray && R && p) { o = *p + *R * o; d = *R * d; }
    const char *why = reason ? reason : !ray ? "invalid_unprojection" : speed > kWmax ? "fast_head" : "solver_added";
    Rec(processing_pc_, "D observation id=%llu cam=%d seq=%u blob=%zu x10=%d y10=%d npx=%d peak=%d arrival=%.9f pose_t=%.9f processed=%.9f wait_s=%.9f pose_before=%.9f pose_after=%.9f pose_latest=%.9f speed_deg_s=%.6f reason=%s ray_valid=%d world=%d O=%.9f,%.9f,%.9f D=%.9f,%.9f,%.9f",
        (unsigned long long)ObservationId(f.cam, f.seq, (int)i), f.cam, f.seq, i, b.x10, b.y10, b.npx, b.peak, f.pc, f.t,
        processing_pc_, processing_pc_ - f.pc, before, after, latest, speed, why, ray, R && p, o.x, o.y, o.z, d.x, d.y, d.z);
  }
}

std::string Sync::Describe(const Spots &a, const Spots &b) {
  long n = b.seen - a.seen;
  if (!n) return Fmt("no bright spots on %ld camera frames", b.frames - a.frames);
  std::string why;
  auto part = [&](long k, const char *what) { if (k > 0) why += Fmt("%s%ld %s", why.empty() ? "" : ", ", k, what); };
  part(b.still - a.still, "while the headset was still");
  part(b.fast - a.fast, "while it turned fast");
  part(b.big - a.big, "lamps or windows");
  part(b.other - a.other, "without a headset pose");
  part(b.dim - a.dim, "steady or large lights, kept for a room with nothing else");
  return Fmt("%ld bright spots, %ld used", n, b.used - a.used) + (why.empty() ? "" : " (" + why + ")");
}

void Sync::SetStationsRaw(const std::map<std::string, std::pair<V3, M3>> &raw) {
  std::map<std::string, std::pair<V3, M3>> ok;  // a rotation, finite: anything else would turn the frame to NaN
  for (auto &kv : raw) {
    const M3 &R = kv.second.second;
    V3 p = kv.second.first;
    bool good = std::isfinite(p.x + p.y + p.z);
    for (int c = 0; c < 3 && good; c++) {
      double n = R.m[0][c] * R.m[0][c] + R.m[1][c] * R.m[1][c] + R.m[2][c] * R.m[2][c];
      good = std::isfinite(n) && std::fabs(n - 1) < 0.01;
    }
    if (good) ok.insert(kv);
  }
  std::lock_guard<std::mutex> g(raw_m_);
  raw_ = ok;
}

void Sync::SetChannels(const std::map<std::string, int> &ch) {
  std::lock_guard<std::mutex> g(raw_m_);
  channels_ = ch;
}

// Optional gravity levelling is independent of the optical match.
bool Sync::GravityFrame(M3 &C, M3 &turn, std::string &key) {
  if (cfg_.shared_up || !sfile_.loaded || frame_.ok() != 1) return false;
  C = frame_.Anchored();
  V3 t;
  frame_.Rotation(turn, t);
  turn = turn * T(C);
  Quat q = ToQuat(sfile_.anchor_R);
  key = Fmt("%s %.5f %.5f %.5f %.5f", sfile_.anchor.c_str(), q.w, q.x, q.y, q.z);
  return true;
}

// ================================================================ manual calibration (manual_cal.h)
void Sync::CalReset() {
  cal_lock_.Clear();
  cal_state_ = 0;
  cal_msg_.clear();
  cal_ref_ = cal_tgt_ = -1;
  cal_out_ok_ = false;
  cal_samples_.clear();
  std::lock_guard<std::mutex> g(cal_m_);
  cal_ref_buf_.clear();
  cal_tgt_buf_.clear();
}

void Sync::CalStart(int ref_dev, int tgt_dev) {
  {
    std::lock_guard<std::mutex> g(cal_m_);
    cal_ref_buf_.clear();
    cal_tgt_buf_.clear();
  }
  cal_samples_.clear();
  cal_ref_ = ref_dev;
  cal_tgt_ = tgt_dev;
  cal_state_ = 1;
  cal_started_ = last_step_;
  cal_msg_ = "Move the tracker and the controller held together about the room, turning them";
  log_(Fmt("manual calibration: started with devices %d (headset) and %d (lighthouse)", ref_dev, tgt_dev));
  Rec(last_step_, "D manual_cal_start ref=%d tgt=%d samples=%d", ref_dev, tgt_dev, manualcal::kSamples);
}

void Sync::CalCancel() {
  if (cal_state_ != 1) return;
  cal_state_ = 0;
  cal_ref_ = cal_tgt_ = -1;
  cal_samples_.clear();
  cal_msg_ = "Cancelled";
  log_("manual calibration: cancelled");
}

void Sync::CalClear() {
  if (!cal_lock_.active() && cal_state_ == 0) return;
  CalReset();
  SaveManual();
  log_("manual calibration: cleared, back to the optical alignment");
}

// from the pose hooks, for the two devices only
void Sync::OnCalPose(int dev, double t, V3 raw, const Quat &q) {
  bool ref = dev == cal_ref_, tgt = dev == cal_tgt_;
  if (!ref && !tgt) return;
  std::lock_guard<std::mutex> g(cal_m_);
  auto &b = ref ? cal_ref_buf_ : cal_tgt_buf_;
  b.push_back({t, raw, q});
  if (b.size() > 4000) b.pop_front();
}

// Every tick while collecting: each lighthouse pose gets the headset-native device's pose at its moment (between its
// two neighbours), and is kept when the device is somewhere (or turned some way) no kept sample has it
void Sync::CalCollect(double now) {
  if (cal_state_ != 1) return;
  bool done = false;
  {
    std::lock_guard<std::mutex> g(cal_m_);
    auto &R = cal_ref_buf_;
    auto &Q = cal_tgt_buf_;
    while (!Q.empty() && (int)cal_samples_.size() < manualcal::kSamples) {
      const CalPose s = Q.front();
      if (R.size() < 2 || s.t > R.back().t) break;  // its device pose isn't in yet
      Q.pop_front();
      auto j = std::lower_bound(R.begin(), R.end(), s.t, [](const CalPose &a, double t) { return a.t < t; });
      if (j == R.begin()) j++;
      if (j == R.end()) continue;
      const CalPose &a = *(j - 1), &b = *j;
      double gap = b.t - a.t;
      if (gap > 0.05 || gap <= 0) continue;
      double f = (s.t - a.t) / gap;
      manualcal::Sample m;
      m.pt = s.p;
      m.pc = a.p * (1 - f) + b.p * f;
      m.Rc = ToM3(Slerp(a.q, b.q, f));
      if (!manualcal::Novel(cal_samples_, m)) continue;
      cal_samples_.push_back(m);
      Rec(now, "D manual_cal_sample n=%zu t=%.9f pt=%.6f,%.6f,%.6f pc=%.6f,%.6f,%.6f qc=%.6f,%.6f,%.6f,%.6f", cal_samples_.size(), s.t,
          m.pt.x, m.pt.y, m.pt.z, m.pc.x, m.pc.y, m.pc.z, a.q.w, a.q.x, a.q.y, a.q.z);
    }
    double cut = Q.empty() ? (R.empty() ? 0 : R.back().t - 1) : std::min(Q.front().t, R.empty() ? 1e300 : R.back().t) - 0.1;
    while (R.size() > 2 && R[1].t < cut) R.pop_front();
    done = (int)cal_samples_.size() >= manualcal::kSamples;
  }
  if (done) { CalFinish(now); return; }
  if (cal_samples_.empty() && now - cal_started_ > 8) {
    cal_state_ = 3;
    cal_msg_ = "Failed: no poses from the chosen devices. Are both tracking?";
    cal_ref_ = cal_tgt_ = -1;
    log_("manual calibration: " + cal_msg_);
  } else if (now - cal_started_ > 300) {
    cal_state_ = 3;
    cal_msg_ = Fmt("Failed: gave up after 5 minutes with %d of %d samples. Move the devices about more", (int)cal_samples_.size(), manualcal::kSamples);
    cal_ref_ = cal_tgt_ = -1;
    log_("manual calibration: " + cal_msg_);
  }
}

void Sync::CalFinish(double now) {
  manualcal::Fit f = manualcal::Calibrate(cal_samples_);
  Rec(now, "D manual_cal_result ok=%d samples=%d yaw_deg=%.6f b=%.6f,%.6f,%.6f m=%.6f,%.6f,%.6f median_m=%.6f p95_m=%.6f max_m=%.6f why=%s",
      f.ok, f.n, f.yaw * kDeg, f.b.x, f.b.y, f.b.z, f.m.x, f.m.y, f.m.z, f.median, f.p95, f.max, JsonString(f.why).c_str());
  if (!f.ok && f.more) {  // not enough spread to pin the yaw: the least useful go, as many more are collected
    size_t before = cal_samples_.size();
    {
      std::lock_guard<std::mutex> g(cal_m_);
      manualcal::DropLeastUseful(cal_samples_, manualcal::kRetryDrop);
    }
    Rec(now, "D manual_cal_retry dropped=%zu kept=%zu why=%s", before - cal_samples_.size(), cal_samples_.size(),
        JsonString(f.why).c_str());
    cal_msg_ = Fmt("Not enough spread to pin the yaw: the %d least useful samples are dropped, collecting %d more. Move further about the room, and turn the devices", manualcal::kRetryDrop, manualcal::kRetryDrop);
    log_("manual calibration: " + cal_msg_);
    return;
  }
  cal_ref_ = cal_tgt_ = -1;
  cal_samples_.clear();
  CalApply(f);
}

void Sync::CalApply(const manualcal::Fit &f) {
  std::map<std::string, std::pair<V3, M3>> raw;
  {
    std::lock_guard<std::mutex> g(raw_m_);
    raw = raw_;
  }
  if (!f.ok) {
    cal_state_ = 3;
    cal_msg_ = "Rejected: " + f.why;
    log_("manual calibration: " + cal_msg_);
    return;
  }
  std::map<std::string, V3> r;
  for (const auto &kv : raw) r[kv.first] = kv.second.first;
  if (r.size()<2) { cal_state_=3; cal_msg_="Need at least two base stations"; return; }
  cal_lock_.Begin(f.yaw, f.b, r, map_);
  int found = 0;
  for (auto &[key, s] : cal_lock_.st) found += s.light != 0;
  SaveManual();
  cal_state_ = 2;
  cal_msg_ = Fmt("Done: the tracker stays within %.1f cm (median %.1f) of its place; %d base stations pinned, %d found",
                 f.p95 * 100, f.median * 100, (int)r.size(), found);
  log_(Fmt("manual calibration: yaw %+.2f deg, mount %.1f cm; ", f.yaw * kDeg, norm(f.m) * 100) + cal_msg_);
  cal_trace_ = -1e18;
}

void Sync::CalStep(const std::map<std::string, std::pair<V3, M3>> &raw, double now) {
  if (!cal_lock_.active()) {
    cal_out_ok_ = false;
    return;
  }
  std::map<std::string, V3> r;
  for (const auto &kv : raw) r[kv.first] = kv.second.first;
  if (cal_lock_.Update(map_)) SaveManual();
  double yaw = 0;
  V3 b;
  int used = 0;
  bool ok = cal_lock_.Output(r, yaw, b, &used);
  if (ok != cal_out_ok_)
    log_(ok ? Fmt("manual calibration: %d pinned base stations place the lighthouse devices", used)
            : "manual calibration: fewer than two pinned base stations are valid: back to the optical alignment");
  cal_out_ok_ = ok;
  if (ok) cal_target_ = {yaw, b.x, b.y, b.z};
  if (!recording_ || now - cal_trace_ < 1) return;
  cal_trace_ = now;
  for (const auto &kv : cal_lock_.st) {
    const manualcal::Station &s = kv.second;
    V3 p{NAN, NAN, NAN};
    int light = map_.MatchedStation(kv.first, p);
    Rec(now,
        "D manual_cal_station serial=%s present=%d valid=%d found=%d found_p=%.9f,%.9f,%.9f ideal=%.9f,%.9f,%.9f "
        "offset=%.9f,%.9f,%.9f anchored=%d light=%d",
        kv.first.c_str(), r.count(kv.first) != 0, s.hasTarget, light != 0, p.x, p.y, p.z, s.ideal.x, s.ideal.y, s.ideal.z,
        s.offset.x, s.offset.y, s.offset.z, s.light != 0, s.light);
  }
  Rec(now, "D manual_cal_output active=%d stations=%d yaw_deg=%.6f b=%.6f,%.6f,%.6f", ok, used, yaw * kDeg, b.x, b.y, b.z);
}

Sync::CalStatus Sync::GetCal() {
  CalStatus s;
  s.state = cal_state_;
  {
    std::lock_guard<std::mutex> g(cal_m_);
    s.accepted = (int)cal_samples_.size();
  }
  s.active = cal_out_ok_;
  s.total = (int)cal_lock_.st.size();
  std::lock_guard<std::mutex> g(raw_m_);
  for (const auto &kv : cal_lock_.st) s.valid += kv.second.hasTarget && raw_.count(kv.first) != 0;
  s.msg = cal_msg_;
  return s;
}
Transform Sync::Tick(double now) {
  ApplyHeadset();
  std::map<std::string, std::pair<V3, M3>> raw;
  std::map<std::string, int> chans;
  {
    std::lock_guard<std::mutex> g(raw_m_);
    raw = raw_;
    chans = channels_;
  }
  bool step = WillStep(now);
  if (step) {
    last_step_ = now;
    if (!cfg_.shared_up && !sfile_.loaded && !raw.empty()) {  // optional tilt reference
      auto best = raw.begin();
      for (auto it = raw.begin(); it != raw.end(); ++it)
        if (norm(it->second.first) < norm(best->second.first)) best = it;
      sfile_.loaded = sfile_.autogen = true;
      sfile_.anchor = best->first;
      sfile_.anchor_p = best->second.first;
      sfile_.anchor_R = best->second.second;
      sfile_.SaveAuto(Join(cfg_.dir, "stations.json"));
      log_("reference frame set: anchor " + best->first);
    } else if (!cfg_.shared_up && sfile_.autogen && !frame_.layout() && raw.count(sfile_.anchor)) {
      auto &a = raw[sfile_.anchor];
      if (RotDeg(sfile_.anchor_R * T(a.second)) > kMaxRot || norm(a.first - sfile_.anchor_p) > kMoved) {
        sfile_.anchor_p = a.first;
        sfile_.anchor_R = a.second;
        sfile_.level = M3();  // SteamVR's frame as it is now: its level is found again
        sfile_.level_n = 0;
        sfile_.SaveAuto(Join(cfg_.dir, "stations.json"));
        log_("anchor " + sfile_.anchor + " moved: reference frame reset");
      }
    }
    if (!cfg_.shared_up) frame_.Update(raw);
    for (auto &kv : raw) {
      V3 p; M3 R;
      if (recording_) {  // as SteamVR gives it, before any frame
        Quat rq = ToQuat(kv.second.second);
        Rec(now, "D raw_station serial=%s p=%.9f,%.9f,%.9f q=%.9f,%.9f,%.9f,%.9f", kv.first.c_str(), kv.second.first.x,
            kv.second.first.y, kv.second.first.z, rq.w, rq.x, rq.y, rq.z);
      }
      if (now - last_s_ >= 10) {
        frame_.Unlevelled(kv.second.first, kv.second.second, p, R);
        Quat q = ToQuat(R);
        auto c = chans.find(kv.first);
        Rec(now, "S %s %.5f %.5f %.5f %.5f %.5f %.5f %.5f %d", kv.first.c_str(), p.x, p.y, p.z, q.w, q.x, q.y, q.z,
            c == chans.end() ? 0 : c->second);
      }
    }
    if (now - last_s_ >= 10 && !raw.empty()) last_s_ = now;
    if (recording_) {  // worn and held lighthouse devices, in the reference frame like the stations (before the level)
      std::deque<BodyS> nb;
      {
        std::lock_guard<std::mutex> g(body_m_);
        nb.swap(body_new_);
      }
      for (const BodyS &e : nb) {
        V3 p;
        M3 R;
        frame_.Unlevelled(e.p, M3(), p, R);
        Rec(e.t, "B %d %.4f %.4f %.4f", e.dev, p.x, p.y, p.z);
        Rec(now, "D body_pose t=%.9f dev=%d raw=%.9f,%.9f,%.9f", e.t, e.dev, e.p.x, e.p.y, e.p.z);
      }
    }
  }
  layout_.clear();
  std::map<std::string, V3> cs;
  for (auto &[key, st] : raw) {
    V3 p;
    M3 R;
    frame_.Apply(st.first, st.second, p, R);
    layout_[key] = {p, R.col(2) * -1};
    cs[key] = p;
  }
  if (!seeded_ && cs.size() >= 2) {
    seeded_ = true;
    double miss;
    if (!have_optical_ && Seed(cs, optical_, miss) && miss < .05) have_optical_ = true;
  }
  std::deque<LightMap::Exposure> pending;
  {
    std::lock_guard<std::mutex> g(net_);
    pending.swap(exposures_);
  }
  int brk = poses_.brk_id();
  if (brk != brk_seen_) {
    brk_seen_ = brk;
    map_.ResetTracking();
    log_("HMD pose break: rebuilding light map");
  }
  if (pending.empty()) map_.Match(layout_);
  double since = poses_.brk_t();
  for (auto &e : pending) {
    if (e.time < since) continue;
    map_.Observe(e);
    map_.Match(layout_);
  }
  const auto &fit = map_.best;
  if (fit.score) {
    if (!locked_) lock_time_ = now;
    auto &x = fit.pose;
    optical_ = {Wrap(x.yaw), x.offset.x, x.offset.y, x.offset.z};
    have_optical_ = true;
  } else
    lock_time_ = -1;
  locked_ = fit.score > 0;
  CalCollect(now);
  CalStep(raw, now);
  if (step) {
    StepStat st;
    st.cond = st.has_per = locked_;
    std::vector<double> errors;
    for (auto &[key, id] : fit.ids)
      if (auto l = map_.Find(id)) {
        st.per[key] = (int)l->samples.size();
        st.n += st.per[key];
        st.last[key] = l->last;
        for (auto &r : l->samples)
          errors.push_back(std::acos(std::clamp(dot(l->p - r->o, r->d) / norm(l->p - r->o), -1., 1.)) * kDeg);
        Rec(now, "D lock_station serial=%s inliers=%d last=%.9f light=%d", key.c_str(), st.per[key], l->last, id);
      }
    if (!errors.empty()) {
      st.has_med = true;
      st.med = Median(errors);
    }
    Rec(now, "D lock_quality locked=%d cond=%d n=%d med_deg=%.6f held=%d score=%.9f lights=%zu", locked_, st.cond, st.n,
        st.has_med ? st.med : NAN, locked_, fit.score, map_.lights.size());
    {
      std::lock_guard<std::mutex> g(st_m_);
      last_st_ = st;
    }
    // not acquired: what became of the cameras' bright spots, after a minute and then every 5
    if (locked_)
      sum_t_ = -1;
    else {
      Spots sp = spots();
      if (sum_t_ < 0) { sum_t_ = now; sum_sp_ = sp; sum_n_ = 0; }
      else if (now - sum_t_ >= (sum_n_ ? 300 : 60)) {
        if (sp.frames > sum_sp_.frames) log_(Fmt("acquiring, last %.0f s: ", now - sum_t_) + Describe(sum_sp_, sp));
        sum_t_ = now; sum_sp_ = sp; sum_n_++;
      }
    }
    X4 x = optical_;
    if (recording_) {
      std::string per;
      for (auto &kv : st.per) per += Fmt("%s'%s': %d", per.empty() ? "{" : ", ", kv.first.c_str(), kv.second);
      per = st.has_per ? per + "}" : "None";
      Rec(now, "A %s | %s | %d %s %s%s%s", have_applied_ ? Fmt("%+.4f %.4f %.4f %.4f", applied_[0] * kDeg, applied_[1], applied_[2], applied_[3]).c_str() : "-",
          have_optical_ ? Fmt("%+.4f %.4f %.4f %.4f", x[0] * kDeg, x[1], x[2], x[3]).c_str() : "-", st.n,
          st.has_med ? Fmt("%.4f", st.med).c_str() : "None", per.c_str(), st.cond ? " cond" : "", "");
    }
    if (locked_ && now-last_save_>10) {
      last_save_ = now;
      SaveState(x, cs);
      if (cal_lock_.active()) SaveManual();  // checkpoint motion since the last assignment change
    }
    // timing: every 15 s on a well-pinned alignment (under 0.4 deg: a wrong timing spreads the sightings itself, and
    // a Frame's at -6.2 ms sat at 0.33, where 0.3 kept it from ever being corrected)
    if (cfg_.learn_timing && locked_ && st.has_med && st.med < 0.4 && now - last_timing_ > 15) {
      last_timing_ = now;
      std::vector<V3> S, Z;
      for (auto &[key,s] : layout_) { S.push_back(s.p); Z.push_back(s.axis*-1); }
      double best;
      int n;
      Timing::Split sp;
      bool ok;
      double cur = expo_;
      {
        std::lock_guard<std::mutex> g(net_);
        ok = timing_.Estimate(poses_, x, S, Z, cur, !timing_learned_, best, n, sp);
      }
      Rec(now, "D timing result=%s current_s=%.9f best_s=%.9f sightings=%d left_s=%.9f right_s=%.9f left_n=%d right_n=%d ci_s=%.9f",
          ok ? "estimated" : "no_estimate", cur, ok ? best : NAN, ok ? n : 0, sp.left, sp.right, sp.nl, sp.nr, sp.ci);
      if (!ok && std::isfinite(sp.left) && now - split_said_ >= 300) {
        split_said_ = now;
        log_(Fmt("timing: turning left fits %.1f ms, turning right %.1f ms%s: too unsure to take, it stays %.1f ms",
                 sp.left * 1000, sp.right * 1000,
                 std::isfinite(sp.ci) ? Fmt(", their mean within %.1f ms", sp.ci * 1000).c_str() : "", cur * 1000));
      }
      if (ok) {
        // the step trusts the estimate by how much turning it saw, both ways
        double e = timing_learned_ ? cur + std::min(1.0, 2.0 * std::min(sp.nl, sp.nr) / kTimingFullN) * (best - cur)
                                   : best;
        e = std::max(-0.05, std::min(0.12, e));
        expo_ = e;
        bool first = !timing_learned_;
        timing_learned_ = true;
        std::string sys;
        {
          std::lock_guard<std::mutex> g(st_m_);
          sys = streamer_;
        }
        if (!sys.empty()) {
          std::lock_guard<std::mutex> g(st_m_);
          timings_[sys] = e;
        }
        if (first || std::fabs(best - cur) > 0.002)
          log_(Fmt("timing%s%s: %.1f ms (best fit %.1f ms within %.1f, on %d fast-head sightings: %.1f turning left, "
                   "%.1f right)", sys.empty() ? "" : " for ", sys.c_str(), e * 1000, best * 1000, sp.ci * 1000, n,
                   sp.left * 1000, sp.right * 1000));
        Rec(now, "I timing %.5f best %.5f ci %.5f n %d left %.5f %d right %.5f %d", e, best, sp.ci, n, sp.left, sp.nl,
            sp.right, sp.nr);
      }
    }
  }
  // One exponential follower for every correction, including large changes.
  // Interpolate around the headset to avoid a translation arc as yaw changes.
  double dt = applied_t_ > 0 ? std::max(0., now - applied_t_) : 0;
  applied_t_ = now;
  X4 x = cal_out_ok_ ? cal_target_ : optical_;
  M3 C;
  V3 tc;
  if (!cal_out_ok_) frame_.Rotation(C, tc);
  Transform out;
  if (cal_out_ok_ || have_optical_) {
    Quat goal_rotation = ToQuat(Ry(x[0]) * C);
    V3 goal = Ry(x[0]) * tc + V3{x[1], x[2], x[3]};
    if (!have_applied_) {
      applied_rotation_ = goal_rotation;
      applied_ = {x[0], goal.x, goal.y, goal.z};
      have_applied_ = true;
    } else if (!paused_) {
      double alpha = -std::expm1(-dt);
      V3 h, t{applied_[1], applied_[2], applied_[3]};
      poses_.Latest(h);
      V3 pivot = T(ToM3(applied_rotation_)) * (h - t);
      applied_rotation_ = Slerp(applied_rotation_, goal_rotation, alpha);
      M3 R = ToM3(applied_rotation_);
      applied_[0] = std::atan2(R.m[0][2], R.m[2][2]);
      t = h + (ToM3(goal_rotation) * pivot + goal - h) * alpha - R * pivot;
      for (int i = 0; i < 3; ++i) applied_[i + 1] = t[i];
    }
    out.active = true;
    out.q = applied_rotation_;
    out.t = V3{applied_[1], applied_[2], applied_[3]};
  }
  if (!out.active) return out;
  if (recording_ && now - last_transform_trace_ >= 1) {
    last_transform_trace_ = now;
    Rec(now,
        "D transform q=%.9f,%.9f,%.9f,%.9f t=%.9f,%.9f,%.9f solved=%.9f,%.9f,%.9f,%.9f applied=%.9f,%.9f,%.9f,%.9f "
        "paused=%d shared_up=%d tilt_deg=%.9f",
        out.q.w, out.q.x, out.q.y, out.q.z, out.t.x, out.t.y, out.t.z, x[0], x[1], x[2], x[3], applied_[0], applied_[1],
        applied_[2], applied_[3], paused_, cfg_.shared_up, TiltDeg(ToM3(out.q)));
  }
  return out;
}

Sync::Status Sync::GetStatus(double now) {
  Status s;
  Spots sp = spots();
  if (now - rate_t_ >= 2.0) {
    long f = nframes_;
    if (rate_t_ > 0) {
      double dt = now - rate_t_;
      cam_fps_ = (f - rate_f_) / dt;
      spot_rate_ = (sp.seen - rate_sp_.seen) / dt;
      sight_rate_ = (sp.used - rate_sp_.used) / dt;
    }
    rate_t_ = now; rate_f_ = f; rate_sp_ = sp;
  }
  s.cam_fps = cam_fps_;
  s.spot_rate = spot_rate_;
  s.sight_rate = sight_rate_;
  double th;
  V3 h;
  s.head_still = poses_.Latest(h, &th) && poses_.Still(th);
  // still for kFrozen s while the lamps and windows the cameras see keep moving: SteamVR's pose isn't the head's
  if (!s.head_still || !(cam_fps_ > 5)) still_since_ = -1;
  else if (still_since_ < 0) still_since_ = now;
  long moved, stayed;
  {
    std::lock_guard<std::mutex> g(net_);
    moved = img_moved_;
    stayed = img_still_;
  }
  bool frozen = still_since_ >= 0 && now - still_since_ >= kFrozen && moved >= 20 && moved > 3 * stayed;
  if (frozen) {
    s.head_still = 2;
    if (!frozen_said_)
      log_(Fmt("SteamVR's headset pose hasn't moved for %.0f s while the cameras see the room move (%ld lamp or window "
               "spots moved, %ld stayed): SteamVR isn't getting the head's motion. Is its view in the headset?",
               now - still_since_, moved, stayed));
  }
  frozen_said_ = frozen || (frozen_said_ && still_since_ >= 0);
  s.has_x = cal_out_ok_ || have_optical_;
  s.x = cal_out_ok_ ? cal_target_ : optical_;
  s.expo = expo_;
  s.timing_learned = timing_learned_;
  {
    std::lock_guard<std::mutex> g(net_);
    s.rtt = clock_.rtt();
  }
  StepStat st;
  {
    std::lock_guard<std::mutex> g(st_m_);
    st = last_st_;
  }
  s.cond = st.cond;
  s.n = st.n;
  s.med = st.has_med ? st.med : -1;
  s.locked = s.has_x && locked_;
  s.locked_for = lock_time_ >= 0 ? now - lock_time_ : -1;
  if (s.has_x && have_applied_) {
    V3 h{0, 1.5, 0};
    poses_.Latest(h);
    M3 C; V3 tc;
    if (!cal_out_ok_) frame_.Rotation(C, tc);
    V3 at{applied_[1], applied_[2], applied_[3]};
    V3 pivot = T(ToM3(applied_rotation_)) * (h - at);
    s.lag_cm = norm(Ry(s.x[0]) * (C * pivot + tc) + V3{s.x[1], s.x[2], s.x[3]} - h) * 100;
  }
  s.nstations = (int)layout_.size();
  V3 head;
  bool hh = poses_.Latest(head);
  for (auto &[key, station] : layout_) {
    Status::St e;
    e.serial = key;
    e.measured = map_.best.ids.count(key) != 0;
    auto it = st.per.find(key);
    e.support = it == st.per.end() ? 0 : it->second;
    auto lt = st.last.find(key);
    e.last_seen = lt == st.last.end() ? -1 : std::max(0.0, now - lt->second);
    if (s.has_x && hh) e.dist = norm(Ry(s.x[0]) * station.p + V3{s.x[1], s.x[2], s.x[3]} - head);
    s.st.push_back(e);
  }
  return s;
}
