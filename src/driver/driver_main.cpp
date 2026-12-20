// QuestLHSync: keeps the lighthouse universe aligned to a headset's own tracking, a rooted Quest's or a Steam Frame's,
// whatever streams it to SteamVR. The headset's lhsyncd (Magisk module / Frame package) serves base station laser
// flashes seen by the tracking cameras; this driver solves the 4-DOF lighthouse -> headset transform (sync.cpp) and
// applies it to every lighthouse-tracked device (trackers, controllers, base stations).
//
// Hooks IVRServerDriverHost::TrackedDevicePoseUpdated (MinHook on the function, so every driver's calls go
// through it): lighthouse devices get the transform prepended to their WorldFromDriver, and the HMD's own poses
// (any streamer's) feed the solver with their exact times. Status and commands for the dashboard overlay
// (QuestLHSync.exe, launched from here) go through the shared memory in qlhs_status.h.
#include <winsock2.h>
#include <windows.h>
#include <shlobj.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "../common/qlhs_status.h"
#include "MinHook.h"
#include "gravity.h"
#include "net.h"
#include "openvr_driver.h"
#include "relations.h"
#include "sync.h"

static const char *kSection = "driver_questlhsync";

// ---------------------------------------------------------------- logging
static std::mutex g_log_m;
static FILE *g_logf;
static QlhsStatus *g_st;
static std::unique_ptr<Sync> g_sync;
static std::unique_ptr<Gravity> g_gravity;
static std::unique_ptr<Relations> g_rel;

static void PushStatusLog(const std::string &s);

static void Log(const std::string &s) {
  if (vr::VRDriverLog()) vr::VRDriverLog()->Log(("questlhsync: " + s).c_str());
  std::lock_guard<std::mutex> g(g_log_m);
  if (g_logf) {
    time_t t = time(nullptr);
    struct tm tm;
    localtime_s(&tm, &t);
    char b[32];
    strftime(b, sizeof b, "%Y-%m-%d %H:%M:%S", &tm);
    fprintf(g_logf, "%s %s\n", b, s.c_str());
    fflush(g_logf);
  }
  PushStatusLog(s);
  if (g_sync) g_sync->Rec(QpcNow(), "J event %s", JsonString(s).c_str());  // the recording keeps what the log said
}

static std::string Fmt(const char *fmt, ...) {
  char buf[1024];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  return buf;
}

static std::string DataDir() {
  PWSTR p = nullptr;
  std::filesystem::path d;
  if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_LocalAppData, 0, nullptr, &p))) d = std::filesystem::path(p) / "QuestLHSync";
  CoTaskMemFree(p);
  std::error_code ec;
  std::filesystem::create_directories(d, ec);
  return d.string();
}

// ---------------------------------------------------------------- the transform the hook applies
struct Xf { int active; Quat q; double t[3]; };
static std::atomic<uint32_t> g_xf_seq{0};
static Xf g_xf_buf{};

static void WriteXf(const Transform &x) {
  g_xf_seq.fetch_add(1, std::memory_order_acq_rel);  // odd: writing
  std::atomic_thread_fence(std::memory_order_release);
  g_xf_buf.active = x.active;
  g_xf_buf.q = x.q;
  g_xf_buf.t[0] = x.t.x; g_xf_buf.t[1] = x.t.y; g_xf_buf.t[2] = x.t.z;
  std::atomic_thread_fence(std::memory_order_release);
  g_xf_seq.fetch_add(1, std::memory_order_acq_rel);
}

static bool ReadXf(Xf &x) {
  static thread_local Xf last{};
  for (int i = 0; i < 64; i++) {
    uint32_t s = g_xf_seq.load(std::memory_order_acquire);
    if (s & 1) { YieldProcessor(); continue; }
    Xf c = g_xf_buf;
    std::atomic_thread_fence(std::memory_order_acquire);
    if (g_xf_seq.load(std::memory_order_acquire) == s) { last = c; break; }
  }
  x = last;
  return x.active != 0;
}

// ---------------------------------------------------------------- devices
enum Kind { kUnknown = 0, kLighthouse = 1, kOther = 2, kHmd = 3 };
static std::atomic<int> g_kind[vr::k_unMaxTrackedDeviceCount];
static std::atomic<int> g_hmd{-1};             // the eligible HMD's index
static std::atomic<bool> g_off{false};         // a wired headset: poses pass untouched
static std::atomic<bool> g_hide{false};        // the headset is about to place the lighthouse devices
static std::atomic<double> g_unplaced{0};      // when a controller or tracker first came while not placed (0: none)
constexpr double kHideFor = 20;                // s from then, at most
struct StationPose {
  char serial[32];
  char model[40];  // for the dashboard's device lists
  int cls;
  std::atomic<int> channel;  // 0 unknown
  std::atomic<uint32_t> seq;
  double p[3];
  double q[4];
  // what SteamVR last said of a base station, for the recording (D station_health)
  std::atomic<int> health_flags{0}, health_result{0};
  std::atomic<double> health_updated{0}, health_valid{0};
};
static StationPose g_dev[vr::k_unMaxTrackedDeviceCount];
static std::atomic<long long> g_hooked{0}, g_moved{0};
static std::atomic<long long> g_pose_recorded[vr::k_unMaxTrackedDeviceCount];

static vr::HmdQuaternion_t Mul(const vr::HmdQuaternion_t &a, const vr::HmdQuaternion_t &b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

static void Rotate(const vr::HmdQuaternion_t &q, const double v[3], double out[3]) {
  double ux = q.x, uy = q.y, uz = q.z;  // v + 2w(u x v) + 2 u x (u x v)
  double cx = uy * v[2] - uz * v[1], cy = uz * v[0] - ux * v[2], cz = ux * v[1] - uy * v[0];
  double dx = uy * cz - uz * cy, dy = uz * cx - ux * cz, dz = ux * cy - uy * cx;
  out[0] = v[0] + 2 * (q.w * cx + dx);
  out[1] = v[1] + 2 * (q.w * cy + dy);
  out[2] = v[2] + 2 * (q.w * cz + dz);
}

// the pose as OpenVR reports it (raw universe): WorldFromDriver * pose * DriverFromHead
static void RawPose(const vr::DriverPose_t &p, double pos[3], vr::HmdQuaternion_t &q) {
  double head[3], loc[3], raw[3];
  Rotate(p.qRotation, p.vecDriverFromHeadTranslation, head);
  for (int i = 0; i < 3; i++) loc[i] = p.vecPosition[i] + head[i];
  Rotate(p.qWorldFromDriverRotation, loc, raw);
  for (int i = 0; i < 3; i++) pos[i] = raw[i] + p.vecWorldFromDriverTranslation[i];
  q = Mul(Mul(p.qWorldFromDriverRotation, p.qRotation), p.qDriverFromHeadRotation);
}

// A device's pose as it came and as it left, for the recording: at most every 10 ms per device. Where the pose is in the
// world is WorldFromDriver (this driver's moving of it) and the driver's own local part; both are kept.
static void RecordDevicePose(uint32_t id, const vr::DriverPose_t &p, const Xf &xf, bool applied, double arrival) {
  if (!g_sync || !g_sync->recording()) return;
  long long ns = (long long)(arrival * 1e9), old = g_pose_recorded[id].load();
  if (ns - old < 10000000 || !g_pose_recorded[id].compare_exchange_strong(old, ns)) return;
  double raw[3];
  vr::HmdQuaternion_t rq;
  RawPose(p, raw, rq);
  V3 rp{raw[0], raw[1], raw[2]}, out = rp;
  Quat q{rq.w, rq.x, rq.y, rq.z}, oq = q;
  if (applied) { out = ToM3(xf.q) * rp + V3{xf.t[0], xf.t[1], xf.t[2]}; oq = xf.q * q; }
  g_sync->Rec(arrival, "D device_pose dev=%u serial=%s class=%d kind=%d sample_t=%.9f arrival=%.9f offset_s=%.9f connected=%d valid=%d result=%d applied=%d raw_p=%.9f,%.9f,%.9f raw_q=%.9f,%.9f,%.9f,%.9f out_p=%.9f,%.9f,%.9f out_q=%.9f,%.9f,%.9f,%.9f xf_q=%.9f,%.9f,%.9f,%.9f xf_t=%.9f,%.9f,%.9f world_q=%.9f,%.9f,%.9f,%.9f world_t=%.9f,%.9f,%.9f local_q=%.9f,%.9f,%.9f,%.9f local_t=%.9f,%.9f,%.9f",
      id, g_dev[id].serial, g_dev[id].cls, g_kind[id].load(), arrival + p.poseTimeOffset, arrival, p.poseTimeOffset,
      p.deviceIsConnected, p.poseIsValid, (int)p.result, applied, rp.x, rp.y, rp.z, q.w, q.x, q.y, q.z, out.x, out.y, out.z,
      oq.w, oq.x, oq.y, oq.z, xf.q.w, xf.q.x, xf.q.y, xf.q.z, xf.t[0], xf.t[1], xf.t[2], p.qWorldFromDriverRotation.w,
      p.qWorldFromDriverRotation.x, p.qWorldFromDriverRotation.y, p.qWorldFromDriverRotation.z,
      p.vecWorldFromDriverTranslation[0], p.vecWorldFromDriverTranslation[1], p.vecWorldFromDriverTranslation[2],
      p.qRotation.w, p.qRotation.x, p.qRotation.y, p.qRotation.z, p.vecPosition[0], p.vecPosition[1], p.vecPosition[2]);
}

static bool Apply(uint32_t id, vr::DriverPose_t &p) {
  g_hooked.fetch_add(1, std::memory_order_relaxed);
  if (g_off.load(std::memory_order_relaxed) || id >= vr::k_unMaxTrackedDeviceCount) return false;
  int kind = g_kind[id].load(std::memory_order_relaxed);
  double callback_pc = QpcNow();
  if (kind == kHmd) {
    RecordDevicePose(id, p, Xf{}, false, callback_pc);
    if ((int)id == g_hmd.load(std::memory_order_relaxed) && p.poseIsValid && g_sync) {
      double pos[3];
      vr::HmdQuaternion_t q;
      RawPose(p, pos, q);
      g_sync->OnHmdPose(callback_pc + p.poseTimeOffset, Quat{q.w, q.x, q.y, q.z}, V3{pos[0], pos[1], pos[2]});
    }
    return false;
  }
  if (kind != kLighthouse) {
    // controllers SteamVR tracks some other way (a headset's own): what a lighthouse device is compared with
    if (kind == kOther && g_dev[id].cls == vr::TrackedDeviceClass_Controller) {
      RecordDevicePose(id, p, Xf{}, false, callback_pc);
      if (g_sync && g_sync->CalWants((int)id) && p.poseIsValid && p.deviceIsConnected && p.result == vr::TrackingResult_Running_OK) {
        double pos[3];  // a manual calibration's headset-native device
        vr::HmdQuaternion_t q;
        RawPose(p, pos, q);
        g_sync->OnCalPose((int)id, callback_pc + p.poseTimeOffset, V3{pos[0], pos[1], pos[2]}, Quat{q.w, q.x, q.y, q.z});
      }
    }
    return false;
  }
  StationPose &d = g_dev[id];
  if (d.cls == vr::TrackedDeviceClass_TrackingReference) {
    d.health_flags = (p.poseIsValid ? 1 : 0) | (p.deviceIsConnected ? 2 : 0);
    d.health_result = (int)p.result;
    d.health_updated = callback_pc;
  }
  // a base station's pose is kept only while valid: SteamVR hands out zero poses while it starts and stops (a NaN
  // reference frame, and the measured station "408 cm away")
  if (d.cls == vr::TrackedDeviceClass_TrackingReference && p.poseIsValid && p.deviceIsConnected &&
      p.result == vr::TrackingResult_Running_OK) {
    double pos[3];
    vr::HmdQuaternion_t q;
    RawPose(p, pos, q);
    double qq = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (qq > 0.9 && qq < 1.1 && std::isfinite(pos[0] + pos[1] + pos[2])) {
      d.seq.fetch_add(1, std::memory_order_acq_rel);
      d.health_valid = callback_pc;
      memcpy(d.p, pos, sizeof pos);
      d.q[0] = q.w; d.q[1] = q.x; d.q[2] = q.y; d.q[3] = q.z;
      d.seq.fetch_add(1, std::memory_order_acq_rel);
    }
  }
  // controllers and trackers: worn or held, they stay near the head, which tells a fit from its mirror (sync.cpp)
  if (d.cls != vr::TrackedDeviceClass_TrackingReference && p.poseIsValid && p.result == vr::TrackingResult_Running_OK &&
      g_sync) {
    double pos[3];
    vr::HmdQuaternion_t q;
    RawPose(p, pos, q);
    if (std::isfinite(pos[0] + pos[1] + pos[2])) {
      double t = callback_pc + p.poseTimeOffset;
      g_sync->OnBodyPose((int)id, t, V3{pos[0], pos[1], pos[2]});
      if (g_sync->CalWants((int)id)) g_sync->OnCalPose((int)id, t, V3{pos[0], pos[1], pos[2]}, Quat{q.w, q.x, q.y, q.z});
      if (g_gravity) g_gravity->OnPose((int)id, t, V3{pos[0], pos[1], pos[2]}, Quat{q.w, q.x, q.y, q.z});
    }
  }
  Xf x;
  bool active = ReadXf(x);
  RecordDevicePose(id, p, x, active, callback_pc);
  if (!active) {
    // not placed yet while the headset's cameras are about to: hidden, rather than shown metres away in SteamVR's own
    // lighthouse universe and then snapped into place
    if (d.cls == vr::TrackedDeviceClass_TrackingReference || !g_hide.load(std::memory_order_relaxed)) return false;
    double now = QpcNow(), since = g_unplaced.load(std::memory_order_relaxed);
    if (since == 0) g_unplaced.compare_exchange_strong(since, now);
    else if (now - since > kHideFor) return false;
    p.poseIsValid = false;
    p.result = vr::TrackingResult_Running_OutOfRange;
    return true;
  }
  vr::HmdQuaternion_t xq{x.q.w, x.q.x, x.q.y, x.q.z};
  double wt[3];
  Rotate(xq, p.vecWorldFromDriverTranslation, wt);
  p.qWorldFromDriverRotation = Mul(xq, p.qWorldFromDriverRotation);
  for (int i = 0; i < 3; i++) p.vecWorldFromDriverTranslation[i] = wt[i] + x.t[i];
  g_moved.fetch_add(1, std::memory_order_relaxed);
  return true;
}

using PoseFn = void (*)(void *, uint32_t, const vr::DriverPose_t &, uint32_t);
static PoseFn g_orig[2];
static void *g_target[2], *g_detour[2];

template <int I>
static void Detour(void *self, uint32_t id, const vr::DriverPose_t &pose, uint32_t size) {
  if (size == sizeof(vr::DriverPose_t)) {
    vr::DriverPose_t p = pose;
    if (Apply(id, p)) { g_orig[I](self, id, p, size); return; }
  }
  g_orig[I](self, id, pose, size);
}

static void HookHost(const char *version, int i, void *detour) {
  vr::EVRInitError err = vr::VRInitError_None;
  void *host = vr::VRDriverContext()->GetGenericInterface(version, &err);
  if (!host) { Log(Fmt("no %s", version)); return; }
  void *fn = (*(void ***)host)[1];
  for (int j = 0; j < 2; j++)
    if (g_target[j] == fn) { Log(Fmt("%s shares the hooked function", version)); return; }
  if (MH_CreateHook(fn, detour, (void **)&g_orig[i]) != MH_OK || MH_EnableHook(fn) != MH_OK) {
    Log(Fmt("hooking %s failed", version));
    return;
  }
  g_target[i] = fn;
  g_detour[i] = detour;
  Log(Fmt("hooked %s::TrackedDevicePoseUpdated", version));
}

// takes the pose hooks out, each only while its function still jumps straight to our detour (MinHook's jmp to a relay
// holding the detour's address): one another driver has hooked over since stays, passing poses on untouched, as taking
// it out would take theirs with it
static void UnhookHost() {
  for (int j = 0; j < 2; j++) {
    if (!g_target[j]) continue;
    auto *p = (const uint8_t *)g_target[j];
    const uint8_t *relay = p[0] == 0xE9 ? p + 5 + *(const int32_t *)(p + 1) : nullptr;
    if (relay && relay[0] == 0xFF && relay[1] == 0x25 && *(const int32_t *)(relay + 2) == 0 &&
        *(void *const *)(relay + 6) == g_detour[j]) {
      MH_DisableHook(g_target[j]);
      Log("pose hook taken out");
    } else {
      Log("another driver hooked SteamVR's pose updates after QuestLHSync: its hook stays, passing poses on untouched");
    }
  }
}

// ---------------------------------------------------------------- status shared memory
static std::mutex g_stlog_m;
static std::vector<std::string> g_pending_log;

static void PushStatusLog(const std::string &s) {
  std::lock_guard<std::mutex> g(g_stlog_m);
  time_t t = time(nullptr);
  struct tm tm;
  localtime_s(&tm, &t);
  char b[16];
  strftime(b, sizeof b, "%H:%M:%S", &tm);
  g_pending_log.push_back(std::string(b) + "  " + s);
  if (g_pending_log.size() > 16) g_pending_log.erase(g_pending_log.begin());
}

static void Copy(char *dst, size_t n, const std::string &s) {
  strncpy(dst, s.c_str(), n - 1);
  dst[n - 1] = 0;
}

static std::string GetStr(vr::PropertyContainerHandle_t c, vr::ETrackedDeviceProperty p) {
  char buf[256] = "";
  vr::ETrackedPropertyError e = vr::TrackedProp_Success;
  vr::VRProperties()->GetStringProperty(c, p, buf, sizeof buf, &e);
  return e == vr::TrackedProp_Success ? buf : "";
}

// the streamer's name for people, from its driver's
static std::string StreamerName(const std::string &driver) {
  static const char *const names[][2] = {{"oculus_virtualdesktop", "Virtual Desktop"}, {"oculus", "Quest Link"},
                                         {"creolecast", "CreoleCast"}, {"vrlink", "Steam Link"},
                                         {"alvr_server", "ALVR"}};
  for (auto &n : names)
    if (driver == n[0]) return n[1];
  return driver;
}

// ---------------------------------------------------------------- provider
class Provider : public vr::IServerTrackedDeviceProvider {
 public:
  vr::EVRInitError Init(vr::IVRDriverContext *ctx) override {
    VR_INIT_SERVER_DRIVER_CONTEXT(ctx);
    dir_ = DataDir();
    {
      std::lock_guard<std::mutex> g(g_log_m);
      std::string lp = dir_ + "\\questlhsync.log";
      std::error_code ec;
      if (std::filesystem::file_size(lp, ec) > (2 << 20)) std::filesystem::rename(lp, lp + ".old", ec);
      g_logf = fopen(lp.c_str(), "a");
    }
    map_ = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, sizeof(QlhsStatus), QLHS_SHM_NAME);
    if (map_) g_st = (QlhsStatus *)MapViewOfFile(map_, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(QlhsStatus));
    if (g_st) {
      memset((void *)g_st, 0, sizeof(QlhsStatus));
      g_st->version = QLHS_VERSION;
      g_st->magic = QLHS_MAGIC;
    }
    Log("QuestLHSync " QLHS_RELEASE " driver starting, data in %LOCALAPPDATA%\\QuestLHSync");
    SyncConfig cfg;
    cfg.dir = dir_;
    cfg.per_headset = true;
    vr::EVRSettingsError se = vr::VRSettingsError_None;
    bool shared_up = vr::VRSettings()->GetBool(kSection, "sharedUp", &se);  // yaw and shift alone, no levelling; on unset
    cfg.shared_up = shared_up_ = se != vr::VRSettingsError_None || shared_up;
    g_sync = std::make_unique<Sync>(cfg, [](const std::string &s) { Log(s); });
    g_gravity = std::make_unique<Gravity>(dir_, [](const std::string &s) { Log(s); });
    g_gravity->SetRecord([](double t, const std::string &s) { if (g_sync) g_sync->Rec(t, "%s", s.c_str()); });
    g_rel = std::make_unique<Relations>(dir_, [](const std::string &s) { Log(s); });
    link_ = std::make_unique<HeadsetLink>(
        g_sync.get(), [](const std::string &s) { Log(s); },
        [](double t, const std::string &s) { if (g_sync) g_sync->Rec(t, "%s", s.c_str()); });
    link_->SetMemory(dir_ + "\\headset.txt");
    ReadSettings();
    if (MH_Initialize() != MH_OK) { Log("MH_Initialize failed"); return vr::VRInitError_None; }
    HookHost("IVRServerDriverHost_006", 0, (void *)&Detour<0>);
    HookHost("IVRServerDriverHost_005", 1, (void *)&Detour<1>);
    rel_done_ = !steady_ || g_rel->Hook();  // the lighthouse driver loads first; if not, the worker retries
    link_->Start();
    run_ = true;
    worker_ = std::thread(&Provider::Worker, this);
    return vr::VRInitError_None;
  }

  void Cleanup() override {
    run_ = false;
    if (worker_.joinable()) worker_.join();
    if (g_gravity) g_gravity->Stop();
    if (link_) link_->Stop();
    for (int j = 0; j < 2; j++)
      if (g_target[j]) MH_DisableHook(g_target[j]);
    if (g_rel) { g_rel->Unhook(); g_rel->Flush(true); }
    MH_Uninitialize();
    if (g_sync) g_sync->SetRecord(nullptr);
    Log("QuestLHSync driver stopped");
    // g_sync and the mappings stay: a late pose update on another thread may still touch them while vrserver exits
    VR_CLEANUP_SERVER_DRIVER_CONTEXT();
  }

  const char *const *GetInterfaceVersions() override { return vr::k_InterfaceVersions; }

  void RunFrame() override {
    if (wired_ || ++tick_ % 45) return;  // classify devices about twice a second
    auto *props = vr::VRProperties();
    for (uint32_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
      int kind = g_kind[i].load();
      if (kind == kLighthouse && g_dev[i].cls == vr::TrackedDeviceClass_TrackingReference) ReadChannel(i);
      if (kind == kLighthouse && g_dev[i].cls != vr::TrackedDeviceClass_TrackingReference) ReadReceiver(i);
      if (kind != kUnknown) continue;
      auto c = props->TrackedDeviceToPropertyContainer(i);
      if (c == vr::k_ulInvalidPropertyContainer) continue;
      std::string sys = GetStr(c, vr::Prop_TrackingSystemName_String);
      if (sys.empty()) continue;
      vr::ETrackedPropertyError e = vr::TrackedProp_Success;
      int32_t cls = props->GetInt32Property(c, vr::Prop_DeviceClass_Int32, &e);
      std::string serial = GetStr(c, vr::Prop_SerialNumber_String), model = GetStr(c, vr::Prop_ModelNumber_String);
      Copy(g_dev[i].serial, sizeof g_dev[i].serial, serial);  // all devices, for the recording and the dashboard
      Copy(g_dev[i].model, sizeof g_dev[i].model, model);
      g_dev[i].cls = cls;
      g_sync->Metadata(QpcNow(), "device." + std::to_string(i),
                       Fmt("serial=%s model=%s system=%s class=%d", serial.c_str(), model.c_str(), sys.c_str(), cls));
      if (cls == vr::TrackedDeviceClass_HMD && sys == "lighthouse" && g_hmd.load() < 0) {  // an Index, a Vive, ...
        SetWired(sys, model);
        g_kind[i] = kOther;  // not moved: its own lighthouse tracking is the truth
        continue;
      }
      if (sys == "lighthouse") {
        Copy(g_dev[i].serial, sizeof g_dev[i].serial, serial);
        g_dev[i].cls = cls;
        g_kind[i] = kLighthouse;
        Log(Fmt("device %u: %s %s (%s) -> moved", i, sys.c_str(), serial.c_str(), model.c_str()));
        if (cls == vr::TrackedDeviceClass_TrackingReference) ReadChannel(i);
        else ReadReceiver(i);
        continue;
      }
      if (cls == vr::TrackedDeviceClass_HMD && g_hmd.load() < 0) {
        // a Quest Pro, 3, 3S or a Steam Frame, whoever streams it: Link, Air Link, Virtual Desktop, ALVR, Steam Link,
        // CreoleCast, ...
        std::string family;
        for (const std::string &p : {model, GetStr(c, vr::Prop_RenderModelName_String), serial,
                                     GetStr(c, vr::Prop_ManufacturerName_String)})
          if (family.empty()) family = QuestFamily(p);
        // Virtual Desktop goes through SteamVR's oculus driver like Link does, but times its poses its own way: the
        // actual driver name tells them apart ("oculus_virtualdesktop")
        std::string actual = GetStr(c, vr::Prop_ActualTrackingSystemName_String);
        if (!actual.empty()) sys = actual;
        // Virtual Desktop names every headset newer than the Quest Pro "Meta Quest 3", ALVR the one it emulates (a
        // Quest 2 unless set otherwise): neither name tells, so whichever headset answers is used (the one last used
        // with that streamer first). Virtual Desktop's "Meta Quest Pro" is one, though, and a Steam Frame or another
        // Quest left awake isn't used in its place
        bool any = any_hmd_ || (sys == "oculus_virtualdesktop" && family != "Quest Pro") || sys == "alvr_server";
        if (family.empty() && !any && StreamerName(sys) == sys) {  // no streamer's driver: a headset on a cable
          SetWired(sys, model);
          g_kind[i] = kOther;
          continue;
        }
        if (!family.empty() || any) {
          link_->SetFamily(any ? "" : family);  // before g_hmd: the link searches from then on
          link_->SetStreamer(sys);
          g_hmd = (int)i;
          g_kind[i] = kHmd;
          std::lock_guard<std::mutex> g(hmd_m_);
          hmd_model_ = model.empty() ? "headset" : model;
          hmd_system_ = StreamerName(sys);
          g_sync->SetStreamer(sys);
          Log(Fmt("HMD %u: %s via %s%s", i, hmd_model_.c_str(), hmd_system_.c_str(), !family.empty() || !any_hmd_ ? "" :
                  " - not named a Quest Pro, 3, 3S or Steam Frame, used because anyHmd is set"));
          continue;
        }
        std::lock_guard<std::mutex> g(hmd_m_);
        hmd_model_ = model.empty() ? "headset" : model;
        hmd_system_ = StreamerName(sys);
        Log(Fmt("HMD %u: %s via %s isn't a Quest Pro, 3, 3S or Steam Frame: idle", i, hmd_model_.c_str(),
                hmd_system_.c_str()));
      }
      g_kind[i] = kOther;
    }
  }

  // a headset that isn't streamed: nothing of QuestLHSync applies, the worker stands down and the dashboard closes
  void SetWired(const std::string &sys, const std::string &model) {
    if (wired_.exchange(true)) return;
    g_off = true;
    g_gravity->SetEnabled(false);
    g_rel->SetEnabled(false);
    Log(Fmt("HMD: %s (%s) isn't streamed, it's a wired headset: QuestLHSync is off", model.empty() ? "headset" : model.c_str(),
            sys.c_str()));
  }

  // a 2.0 base station's mode label is its channel, "1".."16"
  void ReadChannel(uint32_t i) {
    auto c = vr::VRProperties()->TrackedDeviceToPropertyContainer(i);
    if (c == vr::k_ulInvalidPropertyContainer) return;
    std::string label = GetStr(c, vr::Prop_ModeLabel_String);
    int ch = 0;
    if (!label.empty() && std::all_of(label.begin(), label.end(), [](char x) { return isdigit((unsigned char)x); }))
      ch = atoi(label.c_str());
    if (ch < 1 || ch > 16) ch = 0;
    if (ch != g_dev[i].channel.exchange(ch) && !label.empty())
      Log(Fmt("base station %s: channel %s", g_dev[i].serial, label.c_str()));
  }

  // a controller's or tracker's wireless receiver (gravity.h reads its accelerometer through it)
  void ReadReceiver(uint32_t i) {
    auto c = vr::VRProperties()->TrackedDeviceToPropertyContainer(i);
    if (c == vr::k_ulInvalidPropertyContainer) return;
    std::string r = GetStr(c, vr::Prop_ConnectedWirelessDongle_String);
    if (r == receiver_[i]) return;
    receiver_[i] = r;
    g_gravity->SetDevice((int)i, g_dev[i].serial, r);
  }

  bool ShouldBlockStandbyMode() override { return false; }
  void EnterStandby() override {}
  void LeaveStandby() override {}

 private:
  HANDLE map_ = nullptr;
  unsigned tick_ = 0;
  std::string dir_;
  std::unique_ptr<HeadsetLink> link_;
  std::atomic<bool> run_{false};
  std::thread worker_;
  std::mutex hmd_m_;
  std::string hmd_model_, hmd_system_;
  std::string receiver_[vr::k_unMaxTrackedDeviceCount];
  double last_gravity_ = 0, last_health_ = 0;
  std::map<std::string, int> health_seen_;
  std::atomic<bool> wired_{false};  // SteamVR's headset is wired (not streamed): everything here stays off
  bool any_hmd_ = false, recording_ = false, overlay_started_ = false, steady_ = true, rel_done_ = true;
  bool shared_up_ = true;  // Sync's: yaw and shift alone, nothing to level
  bool stood_down_ = false;  // the worker's, once wired: hooks out, search and levelling stopped
  int cmd_seen_ = 0;
  double started_ = 0, last_status_ = 0;
  Sync::Spots rec_spots_;  // when the recording started

  void ReadSettings() {
    auto *s = vr::VRSettings();
    vr::EVRSettingsError e = vr::VRSettingsError_None;
    any_hmd_ = s->GetBool(kSection, "anyHmd", &e);
    if (e != vr::VRSettingsError_None) any_hmd_ = false;
    char hosts[512] = "";
    s->GetString(kSection, "host", hosts, sizeof hosts, &e);
    std::vector<std::string> hv;
    if (e == vr::VRSettingsError_None) {
      std::string h = hosts, cur;
      for (char c : h + ",") {
        if (c == ',' || c == ' ' || c == ';') { if (!cur.empty()) hv.push_back(cur); cur.clear(); }
        else cur += c;
      }
    }
    link_->SetHosts(hv);
    char pref[64] = "";
    s->GetString(kSection, "headset", pref, sizeof pref, &e);
    if (e == vr::VRSettingsError_None) link_->SetPreferred(pref);
    bool grav = s->GetBool(kSection, "gravity", &e);  // levelling by resting devices' gravity (gravity.h); on unset
    bool gravity = !shared_up_ && (e != vr::VRSettingsError_None || grav);
    g_gravity->SetEnabled(gravity);
    bool steady = s->GetBool(kSection, "steadyStations", &e);  // base station moves averaged (relations.h); on unset
    steady_ = e != vr::VRSettingsError_None || steady;
    g_rel->SetEnabled(steady_);
    g_sync->Metadata(QpcNow(), "driver_settings",
                     Fmt("anyHmd=%d sharedUp=%d gravity=%d steadyStations=%d host=%s headset=%s", any_hmd_, shared_up_,
                         gravity, steady_, hosts, pref));
    bool rec = s->GetBool(kSection, "record", &e);
    SetRecording(e == vr::VRSettingsError_None && rec);
  }

  void SetRecording(bool on) {
    if (on == recording_) return;
    recording_ = on;
    if (!on) {
      g_sync->Rec(QpcNow(), "D record_end complete=1");
      g_sync->SetRecord(nullptr);
      Log("recording off: " + Sync::Describe(rec_spots_, g_sync->spots()));
      return;
    }
    namespace fs = std::filesystem;
    fs::path rd = fs::path(dir_) / "recordings";
    std::vector<fs::path> old;  // keep the newest 9 + this one
    std::error_code ec;
    fs::create_directories(rd, ec);
    for (auto &e : fs::directory_iterator(rd, ec))
      if (e.path().extension() == ".txt") old.push_back(e.path());
    std::sort(old.begin(), old.end());
    while (old.size() > 9) { fs::remove(old.front(), ec); old.erase(old.begin()); }
    time_t t = time(nullptr);
    struct tm tm;
    localtime_s(&tm, &t);
    char b[64];
    strftime(b, sizeof b, "qlhs-%Y%m%d-%H%M%S.txt", &tm);
    FILE *f = fopen((rd / b).string().c_str(), "w");
    if (!f) { Log("can't open a recording file"); recording_ = false; return; }
    setvbuf(f, nullptr, _IOFBF, 1 << 16);
    g_sync->SetRecord(f);
    rec_spots_ = g_sync->spots();
    g_sync->Rec(QpcNow(), "I QuestLHSync recording (qlhs_replay reads it)");
    double now = QpcNow();
    g_sync->Metadata(now, "driver_version", QLHS_RELEASE);
    g_sync->Metadata(now, "headset", "serial=" + link_->serial() + " model=" + link_->model() + " firmware=" + link_->fw() +
                                         " address=" + link_->addr());
    g_sync->Snapshot(now);
    Log(std::string("recording to recordings\\") + b);
  }

  void LaunchOverlay() {
    HANDLE m = OpenMutexW(SYNCHRONIZE, FALSE, QLHS_OVERLAY_MUTEX);
    if (m) { CloseHandle(m); return; }
    HMODULE mod = nullptr;
    GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                       (LPCWSTR)&HmdDriverFactoryAnchor, &mod);
    wchar_t path[MAX_PATH];
    GetModuleFileNameW(mod, path, MAX_PATH);
    std::filesystem::path exe = std::filesystem::path(path).parent_path() / L"QuestLHSync.exe";
    if (!std::filesystem::exists(exe)) { Log("dashboard app missing: no QuestLHSync.exe next to the driver"); return; }
    std::wstring cmd = L"\"" + exe.wstring() + L"\"";
    STARTUPINFOW si{};
    si.cb = sizeof si;
    PROCESS_INFORMATION pi{};
    if (CreateProcessW(exe.c_str(), cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW | DETACHED_PROCESS, nullptr,
                       exe.parent_path().c_str(), &si, &pi)) {
      CloseHandle(pi.hThread);
      CloseHandle(pi.hProcess);
      Log("dashboard app started");
    } else {
      Log(Fmt("dashboard app didn't start (error %lu)", GetLastError()));
    }
  }

  static void HmdDriverFactoryAnchor() {}

  void Stations() {
    std::map<std::string, std::pair<V3, M3>> raw;
    std::map<std::string, int> chans;
    for (uint32_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
      if (g_kind[i].load() != kLighthouse || g_dev[i].cls != vr::TrackedDeviceClass_TrackingReference) continue;
      StationPose &d = g_dev[i];
      if (int ch = d.channel.load()) chans[d.serial] = ch;
      for (int tries = 0; tries < 8; tries++) {
        uint32_t s = d.seq.load(std::memory_order_acquire);
        if (s == 0 || (s & 1)) { Sleep(0); continue; }
        double p[3], q[4];
        memcpy(p, d.p, sizeof p);
        memcpy(q, d.q, sizeof q);
        std::atomic_thread_fence(std::memory_order_acquire);
        if (d.seq.load(std::memory_order_acquire) != s) continue;
        raw[d.serial] = {V3{p[0], p[1], p[2]}, ToM3(Quat{q[0], q[1], q[2], q[3]})};
        break;
      }
    }
    g_sync->SetStationsRaw(raw);
    g_sync->SetChannels(chans);
    double now = QpcNow();
    if (g_sync->recording() && now - last_health_ >= 1) {  // what SteamVR says of each base station, once a second
      last_health_ = now;
      for (uint32_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        if (g_kind[i].load() != kLighthouse || g_dev[i].cls != vr::TrackedDeviceClass_TrackingReference) continue;
        StationPose &d = g_dev[i];
        int flags = d.health_flags.load(), result = d.health_result.load(), state = flags | (result << 2);
        bool changed = !health_seen_.count(d.serial) || health_seen_[d.serial] != state;
        health_seen_[d.serial] = state;
        double updated = d.health_updated.load(), valid = d.health_valid.load();
        g_sync->Rec(now, "D station_health serial=%s device=%u channel=%d connected=%d valid=%d result=%d update_age_s=%.9f valid_pose_age_s=%.9f supplied_to_solver=%d transition=%d pose_seq=%u",
                    d.serial, i, d.channel.load(), (flags & 2) != 0, (flags & 1) != 0, result, updated ? now - updated : -1,
                    valid ? now - valid : -1, raw.count(d.serial) != 0, changed, d.seq.load());
      }
    }
  }

  void Commands() {
    if (!g_st) return;
    int s = g_st->cmd_seq;
    if (s == cmd_seen_) return;
    cmd_seen_ = s;
    switch (g_st->cmd) {
      case QLHS_CMD_PAUSE: g_sync->SetPaused(true); Log("corrections paused"); break;
      case QLHS_CMD_RESUME: g_sync->SetPaused(false); Log("corrections resumed"); break;
      case QLHS_CMD_RECORD_ON: SetRecording(true); break;
      case QLHS_CMD_RECORD_OFF: SetRecording(false); break;
      case QLHS_CMD_RECALIBRATE: g_sync->ForceRecalibrate(); break;
      case QLHS_CMD_CAL_START: g_sync->CalStart(g_st->cmd_arg[0], g_st->cmd_arg[1]); break;
      case QLHS_CMD_CAL_CANCEL: g_sync->CalCancel(); break;
      case QLHS_CMD_CAL_CLEAR: g_sync->CalClear(); break;
      case QLHS_CMD_BOOKMARK: {  // a mark the user put in the recording (dashboard: lights, a station switched, ...)
        char text[sizeof g_st->bookmark];
        memcpy(text, g_st->bookmark, sizeof text);
        text[sizeof text - 1] = 0;
        if (g_sync->recording()) {
          g_sync->Rec(QpcNow(), "M %s", JsonString(text).c_str());
          Log(std::string("bookmark: ") + text);
        }
        break;
      }
    }
  }

  static QlhsScene Scene(double now) {
    QlhsScene scene{};
    auto point = [](V3 p) { return QlhsPoint{p.x, p.y, p.z}; };
    V3 head;
    M3 R;
    const auto &poses = g_sync->poses();
    if (poses.Latest(head, nullptr, &R)) {
      scene.head_valid = 1;
      scene.head = point(head);
      scene.forward = point(R.col(2) * -1);
      scene.right = point(R.col(0));
    }
    const auto &map = g_sync->Scene();
    for (auto &l : map.lights) {
      if (!l.Confirmed()) continue;
      if (scene.lights >= 128) break;
      scene.light[scene.lights++] = {point(l.p), point(l.normal), l.radius, l.Quality()};
    }
    for (auto &ray : map.recent) {
      if (now - ray.time > .35 || scene.rays >= 64) continue;
      auto l = map.Find(ray.owner);
      scene.ray[scene.rays++] = {point(ray.o), point(ray.o + ray.d * (l && l->Confirmed() ? norm(l->p - ray.o) : 3.))};
    }
    auto &m = map.best;
    for (auto &[key, s] : m.layout) {
      if (scene.stations >= 16) break;
      scene.station[scene.stations++] = {point(m.pose.Apply(s.p)), point(Ry(m.pose.yaw) * s.axis), int(m.ids.count(key))};
    }
    return scene;
  }

  void Publish(double now) {
    if (!g_st) return;
    Sync::Status s = g_sync->GetStatus(now);
    int hmd = g_hmd.load();
    std::string model, system;
    {
      std::lock_guard<std::mutex> g(hmd_m_);
      model = hmd_model_;
      system = hmd_system_;
    }
    int state;
    auto ls = link_->state();
    if (wired_) state = QLHS_WIRED;
    else if (hmd < 0) state = QLHS_NO_HMD;
    else if (ls == HeadsetLink::kSearching || ls == HeadsetLink::kIdle) state = QLHS_SEARCHING;
    else if (ls == HeadsetLink::kConnecting) state = QLHS_CONNECTING;
    else if (now - link_->last_frame() > 3 && now - link_->connected_at() > 5) state = QLHS_NO_CAMERAS;
    else if (s.nstations < 2) state = QLHS_NO_STATIONS;
    else if (s.locked) state = QLHS_LOCKED;
    else state = QLHS_ACQUIRING;
    auto scene=Scene(now);
    QlhsStatus *t = g_st;
    InterlockedIncrement((volatile LONG *)&t->seq);  // odd: writing
    MemoryBarrier();
    t->state = state;
    t->scene = scene;
    t->updated = now;
    Copy(t->hmd, sizeof t->hmd, model);
    Copy(t->hmd_system, sizeof t->hmd_system, system);
    Copy(t->headset, sizeof t->headset, link_->model());
    Copy(t->headset_addr, sizeof t->headset_addr, ls == HeadsetLink::kConnected ? link_->addr() : "");
    Copy(t->headset_fw, sizeof t->headset_fw, link_->fw());
    t->cam_fps = s.cam_fps;
    t->sight_rate = s.sight_rate;
    t->spot_rate = s.spot_rate;
    t->head_still = s.head_still;
    t->rtt_ms = s.rtt * 1000;
    t->expo_ms = s.expo * 1000;
    t->expo_learned = s.timing_learned;
    t->nst = (int)std::min<size_t>(s.st.size(), 8);
    for (int i = 0; i < t->nst; i++) {
      auto &e = s.st[i];
      Copy(t->st[i].serial, sizeof t->st[i].serial, e.serial);
      t->st[i].support = e.support;
      t->st[i].anchor = e.anchor;
      t->st[i].measured = e.measured;
      t->st[i].last_seen = e.last_seen;
      t->st[i].dist = e.dist;
      t->st[i].channel = 0;
      for (const auto &d : g_dev)
        if (e.serial == d.serial) { t->st[i].channel = d.channel.load(); break; }
    }
    int nd = 0;  // the devices a manual calibration can use: headset-native controllers, lighthouse trackers and wands
    for (uint32_t i = 0; i < vr::k_unMaxTrackedDeviceCount && nd < 12; i++) {
      int kind = g_kind[i].load(), cls = g_dev[i].cls;
      bool native = kind == kOther && cls == vr::TrackedDeviceClass_Controller;
      bool lh = kind == kLighthouse && cls != vr::TrackedDeviceClass_TrackingReference;
      if ((!native && !lh) || !g_dev[i].serial[0]) continue;
      t->dev[nd].id = (int)i;
      t->dev[nd].kind = native ? 2 : 1;
      Copy(t->dev[nd].name, sizeof t->dev[nd].name, g_dev[i].model);
      Copy(t->dev[nd].serial, sizeof t->dev[nd].serial, g_dev[i].serial);
      nd++;
    }
    t->ndev = nd;
    Sync::CalStatus cs = g_sync->GetCal();
    t->cal_state = cs.state;
    t->cal_accepted = cs.accepted;
    t->cal_target = cs.target;
    t->cal_active = cs.active;
    t->cal_valid = cs.valid;
    t->cal_total = cs.total;
    Copy(t->cal_msg, sizeof t->cal_msg, cs.msg);
    t->locked = s.locked;
    t->cond = s.cond;
    t->yaw_deg = s.has_x ? s.x[0] * kDeg : 0;
    for (int i = 0; i < 3; i++) t->t[i] = s.has_x ? s.x[i + 1] : 0;
    t->med_deg = s.med;
    t->nfit = s.n;
    t->paused = g_sync->paused();
    t->locked_for = s.locked_for;
    t->lag_cm = s.lag_cm;
    t->recording = recording_;
    {
      std::lock_guard<std::mutex> g(g_stlog_m);
      for (auto &l : g_pending_log) {
        Copy(t->log[t->nlog % 8], sizeof t->log[0], l);
        t->nlog++;
      }
      g_pending_log.clear();
    }
    MemoryBarrier();
    InterlockedIncrement((volatile LONG *)&t->seq);
  }

  // a wired headset: the hooks come out, the headset search and levelling stop, as close to the add-on being off as
  // a loaded driver gets
  void StandDown() {
    stood_down_ = true;
    link_->Stop();
    g_gravity->Stop();
    g_rel->Unhook();
    UnhookHost();
  }

  void Worker() {
    started_ = QpcNow();
    while (run_) {
      double now = QpcNow();
      if (wired_) {  // only the status goes on, which closes a dashboard already open
        if (!stood_down_) StandDown();
      g_hide.store(false);
        if (now - last_status_ >= 0.25) { last_status_ = now; Publish(now); }
        Sleep(50);
        continue;
      }
      link_->SetWanted(g_hmd.load() >= 0);
      Stations();
      Commands();
      Transform xf = g_sync->Tick(now);
      WriteXf(xf);
      g_hide.store(!xf.active && link_->state() == HeadsetLink::kConnected);
      if (xf.active) g_unplaced.store(0);
      if (now - last_gravity_ >= 1) {
        last_gravity_ = now;
        Gravity::Ref ref;
        ref.ok = g_sync->GravityFrame(ref.C, ref.turn, ref.key);
        bool on;
        M3 tilt;
        if (g_gravity->Step(ref, on, tilt)) g_sync->SetGravity(on, tilt);
      }
      if (!rel_done_ && now - started_ < 60) rel_done_ = g_rel->Hook();
      g_rel->Flush();
      if (now - last_status_ >= 0.25) { last_status_ = now; Publish(now); }
      if (!overlay_started_ && !wired_ && now - started_ > 2 && !vr::VRServerDriverHost()->IsExiting()) {
        overlay_started_ = true;
        LaunchOverlay();
      }
      Sleep(50);
    }
  }
};

static Provider g_provider;

extern "C" __declspec(dllexport) void *HmdDriverFactory(const char *name, int *ret) {
  if (strcmp(name, vr::IServerTrackedDeviceProvider_Version) == 0) return &g_provider;
  if (ret) *ret = vr::VRInitError_Init_InterfaceNotFound;
  return nullptr;
}
