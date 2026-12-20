// QuestLHSync core: the lighthouse universe -> headset space alignment (4 DOF: yaw + translation, both spaces are
// gravity-aligned) from base station laser flashes seen by the headset's tracking cameras (a Quest's or a Steam
// Frame's). Shared by the SteamVR driver and the offline tools (qlhs_replay, qlhs_nettest).
//   Optics    pixel -> ray in the HMD pose's frame (the headset's own calibration: Meta's Fisheye62, or the Frame's KB4)
//   FrameGrid the cameras' exact frame grid: a detection's poll lag comes off its timestamp (Quest; the Frame's
//             timestamps are the frames' own)
//   Clock     headset CLOCK_MONOTONIC -> PC clock (QPC seconds): round trips (live) or arrival envelope (old logs)
//   PoseHist  HMD pose history (SteamVR raw = the Quest's STAGE space), interpolated at exposure time
//   Frame     SteamVR's lighthouse frame of this run -> the reference frame (stations.json)
//   LightMap  camera rays -> stationary lights -> rigid station layout
//   Timing    learns the frame grid -> HMD pose time offset per streamer (they report poses differently)
//   Sync      ties them together: seeding, slewing, state files, status
#pragma once
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "lightmap.h"
#include "manual_cal.h"
#include "mathx.h"
#include "telemetry.h"

using LogFn = std::function<void(const std::string &)>;
using X4 = std::array<double, 4>;  // yaw, tx, ty, tz

constexpr double kIR = 1 / 1.00434;  // side cameras (OV7251): the near-IR laser images 0.434% further out than the
                                     // visible-light calibration predicts (lateral colour); measured on 4 Quest Pro
                                     // sessions, and assumed for the Quest 3's (the same sensor)
constexpr int kMaxCam = 16;             // camera ids 0..15
constexpr double kLagFallback = 0.005;  // s, typical poll lag while the frame grid isn't known yet
constexpr double kExpoArrival = 0.020;  // s, grid -> exposure with the arrival-envelope clock (logs without round trips)
constexpr double kExpoDefault = 0.018;  // s, grid -> pose time with the round-trip clock, before it's learned
                                        // (CreoleCast learns 18.5, a replayed streamer 20.8)
constexpr double kWmax = 60.0;          // deg/s: sightings while the head turns faster are skipped
constexpr double kNearDeg = 5.0;        // deg: a fast-head sighting this close to a base station counts for timing
constexpr int kTimingFirstN = 200;      // such sightings before the first (wide) timing estimate
constexpr int kTimingNextN = 40;        // ... before each later one
constexpr int kTimingFullN = 270;       // a later estimate moves the timing all the way from this many on
// an estimate's left and right turns (a quarter of its sightings each, at least, turning kTimingTurn about the
// vertical) each find the timing. A camera a little off its calibration moves them apart, as far one way as the other,
// and the timing is their mean. Up to kTimingSplit apart (0.5 deg at 35 deg/s is 14 ms either way); wider is no
// camera's error, and isn't taken
constexpr double kTimingTurn = 10.0, kTimingSplit = 0.030;  // deg/s, s
// ... and the sightings pin that mean: resampled kTimingBoot times, 90% of the means lie within kTimingCI (Quest
// recordings: 1.1-3.9 ms; a Frame's, its few sightings coming in bursts: 5-15 ms, and it keeps kExpoDefault)
constexpr int kTimingBoot = 200;
constexpr double kTimingCI = 0.006;  // s
constexpr int kMaxPx = 400;             // bigger blobs are lamps/windows, not a laser dot
constexpr int kBright = 250;
constexpr int kLampPx = 20;             // blobs this big are steady lights (the frozen-pose check)
// a camera frame whose head pose hasn't come in yet waits for it this long: a learned timing can put the pose time
// after the frame's arrival (the Frame's Steam Link: -6 ms, the newest pose then a few ms short of it)
constexpr double kPoseWait = 0.1;       // s
constexpr double kFrozen = 10.0;        // s: SteamVR's headset this still while the cameras see the room move
constexpr double kRecPoses = 30.0;      // s of head poses a recording starts with
constexpr double kMoved = 0.25;         // m: SteamVR has a measured station this far off: it was moved
constexpr double kMaxRot = 3.0;         // deg: the anchor turned this much against the reference
constexpr double kLine = 0.3;  // m: stations within this distance of a line pin no tilt
constexpr double kUpward = 0.1;        // a camera whose axis climbs this much (of 1) looks up: the Frame's upper pair

// ---------------------------------------------------------------- optics
struct CamCal {
  bool valid = false;
  bool use = true;  // the cameras that look where base stations hang (the Frame's two upper ones); all on a Quest
  int w = 0, h = 0;
  double ir = 1.0;  // near-IR laser image scale about the centre: kIR for the Quest side cameras
  M3 R;  // device <- camera
  V3 t;
  double f = 0, fy = 0, cx = 0, cy = 0, k[6] = {}, p[2] = {};
  void Dist(double a, double b, double &u, double &v) const;
  bool Unproject(double px, double py, V3 &d) const;  // unit ray, camera frame
};

struct JVal;

class Optics {
 public:
  bool Load(const std::string &json, std::string *err);
  const CamCal &Camera(int cam) const { return cams_[cam]; }
  bool Ray(int cam, double x, double y, V3 &o, V3 &d) const;  // device frame
  bool Pose(int cam, M3 &R, V3 &t) const;                     // device <- camera
  bool InImage(int cam, V3 dc, double margin) const;          // a camera-frame direction lands on the image
  bool Used(int cam) const { return cam >= 0 && cam < kMaxCam && cams_[cam].valid && cams_[cam].use; }  // sightings count
  std::string Unused() const;  // "0, 1": the calibrated cameras left out, "" for none
  const std::string &device() const { return device_; }       // "Seacliff" (Quest Pro), "Eureka" (Quest 3), ...
  enum Headset { kQuest, kFrame, kGalaxyXR };
  Headset headset() const { return headset_; }     // whose calibration it is
  bool exact_time() const { return exact_time_; }  // frame times are the frames' own, no poll lag to take off
  void Trace(double now, const TraceFn &trace) const;  // recordings: the cameras as parsed

 private:
  CamCal cams_[kMaxCam];
  std::string device_;
  Headset headset_ = kQuest;
  bool exact_time_ = false;
  bool LoadFrame(const JVal &root, std::string *err);
};

// ---------------------------------------------------------------- timing helpers
class FrameGrid {
 public:
  // s: a Quest's short frames, every third at 37.5 fps, or at 45 fps with its power line frequency set to 60 Hz
  static constexpr double kQuest50 = 3 / 37.5, kQuest60 = 3 / 45.0;
  static constexpr double WIN = 10.0, LEARN_WIN = 30.0;  // s: the grid's window, the period's
  // quest: the period is whichever of the two the frames fold at; otherwise it's learned (the Frame), and learned
  // again when the camera's rate changes
  explicit FrameGrid(bool quest = true) : quest_(quest) {}
  bool Lag(int cam, double t, double &lag);  // t: a short frame's detection time (headset s), call for all
  double period(int cam) const;              // s, 0 while unknown

 private:
  struct Cam { std::deque<double> h, longer; double p = 0, next = 0; bool learn = false; };
  bool quest_;
  std::map<int, Cam> c_;
  static double Learn(const std::deque<double> &h, double prev);
};

class Clock {
 public:
  void AddArrival(double pc, double hs);                      // arrival low envelope (old logs)
  void AddPing(double pc_send, double pc_recv, double hs);   // round trip: offset at its middle, min RTT wins
  bool Map(double hs, double &pc);
  double rtt() const { return rtt_; }
  void Clear() { env_.clear(); has_ = false; dirty_ = false; rtt_ = 0; }
  void Trace(double now, const TraceFn &trace) const;  // recordings: the fit and its bins
  // replays: the fit and bins a recording starts from (Trace's fields)
  void Restore(bool has, bool dirty, double slope, double offset, double ref_hs, double rtt) {
    has_ = has; dirty_ = dirty; a_ = slope; b_ = offset; x0_ = ref_hs; rtt_ = rtt; env_.clear();
  }
  void RestoreBin(long long bin, double hs, double offset, double rtt) { env_[bin] = {hs, offset, rtt}; }

 private:
  struct E { double hs, d, rtt; };
  std::map<long long, E> env_;
  double a_ = 0, b_ = 0, x0_ = 0, rtt_ = 0;
  bool has_ = false, dirty_ = false;
  void Fit();
};

struct PoseS { double t; Quat q; V3 p; };

class PoseHist {
 public:
  static constexpr int N = 1 << 17;
  PoseHist() : ring_(N) {}
  void Add(double t, const Quat &q, V3 p);
  bool At(double t, M3 &R, V3 &p) const;
  bool AtQ(double t, Quat &q, V3 &p) const;
  bool Still(double t, double span = 2.0, double rot = 0.1, double pos = 0.002) const;
  bool Speed(double t, double &w, double span = 0.08) const;  // deg/s
  bool Latest(V3 &p, double *t = nullptr, M3 *R = nullptr) const;
  void TraceBracket(double t, double &before, double &after, double &latest) const;  // recordings: the poses around t
  void TraceHistory(double now, const TraceFn &trace) const;                       // ... all those kept
  int brk_id() const { return brk_id_; }
  double brk_t() const { std::lock_guard<std::mutex> g(m_); return brk_t_; }
  std::string brk_what() const { std::lock_guard<std::mutex> g(m_); return brk_what_; }
  // the last break's gap (s) and how far up the head jumped across it (m)
  void brk_jump(double &gap, double &dy) const { std::lock_guard<std::mutex> g(m_); gap = brk_gap_; dy = brk_dy_; }
  void Clear() { std::lock_guard<std::mutex> g(m_); i_ = 0; pend_ = 0; }

 private:
  std::vector<PoseS> ring_;
  uint64_t i_ = 0;
  mutable std::mutex m_;
  std::atomic<int> brk_id_{0};
  double brk_t_ = 0, brk_gap_ = 0, brk_dy_ = 0;
  std::string brk_what_;
  uint64_t pend_ = 0;  // a jump waiting for the poses after it: the index of the first pose past it
  bool Find(double t, uint64_t &i) const;  // newest index with time <= t (caller holds m_)
  bool Back(const PoseS &s) const;
  void Settle();
  void Break(const PoseS &a, const PoseS &b);
};

// ---------------------------------------------------------------- reference frame
struct StationsFile {
  bool loaded = false, autogen = false;
  std::string anchor;
  V3 anchor_p;
  M3 anchor_R;
  M3 level;  // tilt saved by earlier versions
  int level_n = 0;
  std::map<std::string, V3> fix;  // measured positions, reference frame
  // automatic frames of three or more stations: each one's pose in the reference frame, before the level
  std::map<std::string, std::pair<V3, M3>> ref;
  // automatic frames of two stations: the other's distance (horizontal) and height from the anchor as the cameras
  // measured them, and how well (m)
  struct Place { double d = 0, h = 0, sd_d = 1, sd_h = 1; };
  std::map<std::string, Place> place;
  bool Load(const std::string &path);
  bool SaveAuto(const std::string &path) const;
};

// SteamVR's lighthouse frame -> the reference frame: the anchor's pose pins it (an automatic frame of three or more
// stations: the best fit of all their places, Layout), then the level (three stations' sightings) or gravity's tilt
// (gravity.h)
class Frame {
 public:
  // shared_up: both tracking spaces are taken as gravity-aligned already, so the frame is a turn about the vertical and
  // a shift, nothing else: no level, no gravity tilt, and the stations keep the tilt SteamVR gives them
  Frame(const StationsFile &f, LogFn log, bool shared_up) : f_(f), log_(std::move(log)), shared_up_(shared_up) {}
  void Update(const std::map<std::string, std::pair<V3, M3>> &raw);
  bool layout() const { return f_.autogen && f_.ref.size() >= 3; }
  const std::string &left() const { return left_; }  // the station the layout fit leaves out: moved against the rest
  double miss() const { return miss_; }  // m: the layout fit's worst miss of the stations it keeps
  void Apply(V3 p, const M3 &R, V3 &po, M3 &Ro) const { po = oref_ + C_ * (p - o_); Ro = C_ * R; }
  // before the level: what recordings hold, so a replay with the same stations.json levels them once
  void Unlevelled(V3 p, const M3 &R, V3 &po, M3 &Ro) const { po = oref_ + Cs_ * (p - o_); Ro = Cs_ * R; }
  void Rotation(M3 &C, V3 &t) const { C = C_; t = oref_ - C_ * o_; }  // p_ref = C p_raw + t
  // levelled by gravity (gravity.h): tilt after the level; from the next Update
  void SetGravity(bool on, const M3 &tilt) { grav_ = on; G_ = tilt; }
  const M3 &gravity() const { return GC_; }  // the tilt in C_ (none: identity)
  M3 Anchored() const { return shared_up_ ? Cs_ : f_.level * Cs_; }  // SteamVR's frame -> the reference frame, before gravity's tilt
  int ok() const { return ok_; }
  double deg() const { return deg_; }
  void Reset();  // forgets the last update: the reference frame is new (Sync::ForceRecalibrate)

 private:
  const StationsFile &f_;
  LogFn log_;
  M3 C_, Cs_;  // SteamVR's frame -> the reference frame, with (and gravity's tilt) and without the level
  M3 G_, GC_;
  bool grav_ = false, shared_up_;
  V3 o_, oref_;
  int ok_ = -1;
  double deg_ = 0;
  std::string left_;
  double miss_ = 0;
  bool Layout(const std::map<std::string, std::pair<V3, M3>> &raw, M3 &Cs, V3 &o, std::string &left, double &off,
              double &miss) const;
};

// ---------------------------------------------------------------- solver
struct StepStat {
  int n = 0;
  bool has_med = false, has_per = false, cond = false;
  double med = 0;
  std::map<std::string, int> per;
  std::map<std::string, double> last;  // newest inlier sighting per station
};

extern FILE *g_ray_dump;  // tools only (qlhs_replay --rays): every sighting's ray and head pose

// ---------------------------------------------------------------- timing
class Timing {
 public:
  struct Rec { double tg; V3 od, dd; double hg; int cam; bool bright; };  // grid time (PC s), device-frame ray,
                                                                          // headset grid time, peak >= kBright
  void Record(double tg, V3 od, V3 dd, double hg, int cam, bool bright);
  const std::deque<Rec> &recs() const { return rec_; }
  // the left and right turns' timings (NaN: none), their sightings, and the 90% spread of their mean (s)
  struct Split { double left, right; int nl = 0, nr = 0; double ci; };
  // grid search of the offset on fast-head sightings against the current alignment: true if it found one
  bool Estimate(const PoseHist &poses, const X4 &x, const std::vector<V3> &S, const std::vector<V3> &Z, double cur,
                bool wide, double &best, int &n, Split &sp);

 private:
  std::deque<Rec> rec_;
  bool Search(const PoseHist &poses, const X4 &x, const std::vector<V3> &S, const std::vector<V3> &Z, double cur,
              bool wide, double &best, int &n, Split &sp, bool &edge);  // edge: a minimum at the search's edge
};

// ---------------------------------------------------------------- the app
// a hash of a headset's serial ("" without one): tells two of a kind apart, in file and folder names, without the serial
std::string HeadsetId(const std::string &serial);

struct SyncConfig {
  std::string dir;         // state files (stations.json, state.json)
  bool per_headset = false;    // the driver: state.json per headset (Sync::SetHeadset); the tools keep it in dir
  bool arrival_clock = false;  // old logs: no round trips, fixed EXPO
  bool learn_timing = true;
  bool learn_grid = false;     // tools: learn the frame period even on a Quest Pro
  bool lossless_record = false;  // tools: a full record queue makes Rec wait, not drop (the driver must never wait)
  bool shared_up = true;       // align by a turn about the vertical and a shift alone (Frame); false: tilt too, levelled
};

struct Transform { bool active = false; Quat q; V3 t; };  // raw lighthouse -> Quest

class Sync {
 public:
  Sync(SyncConfig cfg, LogFn log);
  ~Sync();
  // headset
  bool SetCalibration(const std::string &json, std::string *err, double pc = 0);
  void OnLine(double pc, const char *line);                         // lhsight lines
  void OnPing(double pc_send, double pc_recv, double hs) { std::lock_guard<std::mutex> g(net_); clock_.AddPing(pc_send, pc_recv, hs); }
  void HeadsetReset();                                              // new connection: new clock, grid
  // SteamVR
  void OnHmdPose(double t, const Quat &q, V3 p);
  void OnBodyPose(int dev, double t, V3 raw);  // lighthouse controllers and trackers (raw lighthouse universe)
  void SetStationsRaw(const std::map<std::string, std::pair<V3, M3>> &raw);
  void SetChannels(const std::map<std::string, int> &ch);
  void SetStreamer(const std::string &system);
  // the headset this session talks to (its serial and model from its hello): state.json is kept per headset. Safe from
  // any thread; Tick takes it up
  void SetHeadset(const std::string &serial, const std::string &model);
  // 20 Hz; returns the transform for the lighthouse devices
  Transform Tick(double now);
  bool WillStep(double now) const { return now - last_step_ >= 1.0; }
  void ForceExpo(double e) { expo_ = e; }
  // commands
  // a reference frame to level by gravity (gravity.h): SteamVR's frame -> the reference frame before gravity's tilt
  // (rotation), the frame's turn on top of that now, and which reference frame (key). False when the cameras level it
  bool GravityFrame(M3 &C, M3 &turn, std::string &key);
  void SetGravity(bool on, const M3 &tilt) { frame_.SetGravity(on, tilt); }  // the driver's worker thread, as Tick
  void SetPaused(bool p) { paused_ = p; }
  // forgets everything learned about the alignment and starts over: the sightings, the fit, the saved alignment and
  // pose timing of this headset, and an automatic reference frame. Call from Tick's thread
  void ForceRecalibrate();
  bool paused() const { return paused_; }
  // Manual calibration (manual_cal.h): a lighthouse device held on a headset-native device is moved about; the base
  // stations then stay where that puts them, and lighthouse devices get the transform they give. Worker thread, but
  // OnCalPose and CalWants: the pose hooks.
  void CalStart(int ref_dev, int tgt_dev);  // ref_dev: the headset-native device, tgt_dev: the lighthouse one
  void CalApply(const manualcal::Fit &fit);  // accepted live fit or recorded result, worker thread
  void CalCancel();
  void CalClear();  // back to the optical alignment, the pinned places dropped
  bool CalWants(int dev) const { return dev == cal_ref_ || dev == cal_tgt_; }
  void OnCalPose(int dev, double t, V3 raw, const Quat &q);  // raw: SteamVR's pose of the device
  struct CalStatus {
    int state = 0;  // 0 idle, 1 collecting, 2 done, 3 failed
    int accepted = 0, target = manualcal::kSamples, valid = 0, total = 0;  // samples; pinned stations still valid / of all
    bool active = false;  // lighthouse devices get the pinned stations' transform
    std::string msg;
  };
  CalStatus GetCal();
  // status
  struct Status {
    bool has_x = false, locked = false, cond = false, timing_learned = false;
    X4 x{};
    double med = -1, expo = 0, rtt = 0, cam_fps = 0, spot_rate = 0, sight_rate = 0, lag_cm = 0, locked_for = -1;
    int head_still = 0;  // 1: still for 2 s; 2: still for kFrozen s while the cameras see the room move
    int n = 0, nstations = 0;
    struct St { std::string serial; int support = 0; bool anchor = false, measured = false; double last_seen = -1, dist = 0; };
    std::vector<St> st;
  };
  Status GetStatus(double now);
  // the cameras' bright spots so far, and what became of them
  struct Spots { long frames = 0, seen = 0, used = 0, still = 0, fast = 0, big = 0, other = 0, dim = 0; };
  Spots spots() { std::lock_guard<std::mutex> g(net_); return spots_; }
  static std::string Describe(const Spots &from, const Spots &to);
  void StationsForDump(std::vector<std::string> &keys, std::vector<V3> &S) const {  // tools
    for (auto &[key,station] : layout_) { keys.push_back(key); S.push_back(station.p); }
  }
  // recording: every input as log records (qlhs_replay reads them), and diagnostics in D and J records (docs/recording.md)
  const LightMap &Scene() const { return map_; }  // worker thread only
  void SetRecord(FILE *f);
  void Rec(double t, const char *fmt, ...);
  void Metadata(double now, const std::string &key, const std::string &value);  // a J record, repeated by Snapshot
  void Snapshot(double now);  // the state a recording starts from: calibration, saved files, clock, poses, rays
  // replays: the records Snapshot wrote (the D and J ones of the recording's first instant, "D clock ...") put back, so
  // that a replay starts from the state the live driver did. Call after SetCalibration and SetStreamer; returns how many
  // records it took
  int RestoreStart(const std::vector<std::string> &records);
  bool recording() const { return recording_; }
  const PoseHist &poses() const { return poses_; }

 private:
  SyncConfig cfg_;
  LogFn log_;
  std::mutex net_;  // headset-side state (optics, clock, grid, timing records)
  Optics optics_;
  bool have_optics_ = false;
  std::string calibration_;  // as the headset sent it, for recordings
  Clock clock_;
  FrameGrid grid_;
  bool grid_quest_ = true;             // a Quest's frame grid (otherwise learned)
  std::map<int, double> grid_logged_;  // frame periods as last logged, per camera
  PoseHist poses_;
  StationsFile sfile_;
  Frame frame_;
  LightMap map_;
  LightMap::Layout layout_;
  std::deque<LightMap::Exposure> exposures_;  // net_ -> worker
  X4 optical_{};
  bool have_optical_ = false;
  void SaveManual();
  void SnapshotLights(double now);
  bool RestoreLight(const std::string &record);
  Timing timing_;
  std::atomic<double> expo_{kExpoDefault};
  std::atomic<bool> timing_learned_{false};
  std::string streamer_;
  std::map<std::string, double> timings_;  // learned per streamer (state.json)

  std::mutex raw_m_;
  std::map<std::string, std::pair<V3, M3>> raw_;
  std::map<std::string, int> channels_;
  std::map<std::string, V3> quest_;  // saved station positions in Quest space
  bool seeded_ = false, have_applied_ = false, paused_ = false, locked_ = false;
  X4 applied_{};
  Quat applied_rotation_{};
  double last_step_ = 0, last_save_ = 0, last_s_ = 0, last_timing_ = 0, last_level_ = 0, lock_time_ = -1;
  double split_said_ = -1e18;  // when a timing estimate too unsure to take was last logged
  int brk_seen_ = 0;
  double last_prec_ = -1e18;
  StepStat last_st_;
  std::atomic<long> nframes_{0};
  Spots spots_;  // under net_
  std::map<int, std::vector<std::pair<double, double>>> prev_big_;  // under net_: each camera's last steady lights
  long img_moved_ = 0, img_still_ = 0;  // under net_: of those, while SteamVR's headset stands still
  // under net_: short frames waiting for their head pose (kPoseWait), in arrival order
  struct Spot { int x10, y10, npx, peak; };
  struct Shot { double pc, t, hg, grid_pc; int cam; bool have_lag; std::vector<Spot> bl; unsigned seq; };
  std::deque<Shot> waiting_;
  void Use(const Shot &f);  // under net_
  // recordings: what became of each blob of a frame (reason: why it wasn't given to the solver, null: it was); R, p:
  // the head pose, for the rays in the world
  void TraceSpots(const Shot &f, const char *reason, double speed, const M3 *R = nullptr, const V3 *p = nullptr);
  double processing_pc_ = 0;  // under net_: when Use runs, for the recording
  double still_since_ = -1;
  bool frozen_said_ = false;
  double rate_t_ = 0, cam_fps_ = 0, spot_rate_ = 0, sight_rate_ = 0;
  long rate_f_ = 0;
  Spots rate_sp_;
  double sum_t_ = -1;  // not acquired: since then (< 0: acquired), and the spots then
  Spots sum_sp_;
  int sum_n_ = 0;
  std::mutex rec_m_;
  FILE *rec_ = nullptr;
  // records are queued and written by a thread of their own, so the driver's hooks never wait for the disk; a queue
  // over kRecQueue bytes drops records, and the file says how many (D record_loss)
  static constexpr size_t kRecQueue = 64u << 20;
  std::condition_variable rec_cv_;
  std::thread rec_writer_;
  std::deque<std::string> rec_queue_;
  size_t rec_bytes_ = 0;
  uint64_t rec_dropped_ = 0;
  long long rec_last_ns_ = 0;
  bool rec_stopping_ = false;
  std::atomic<bool> recording_{false};
  std::mutex meta_m_;
  std::map<std::string, std::string> metadata_;  // J records for Snapshot, from the driver (settings, devices)
  double last_transform_trace_ = -1e18;
  X4 saved_x_{};  // what state.json holds: rewritten only when the alignment moves
  std::map<std::string, V3> saved_cs_;
  std::map<std::string, double> saved_timings_;
  bool has_saved_ = false;
  std::mutex st_m_;
  struct BodyS { double t; int dev; V3 p; };  // raw lighthouse universe
  std::mutex body_m_;
  std::deque<BodyS> body_, body_new_;  // the last ACQ_WIN s; new ones, for the recording
  std::map<int, double> body_last_;
  // manual calibration
  struct CalPose { double t; V3 p; Quat q; };
  std::mutex cal_m_;  // the buffers, between the pose hooks and the worker
  std::atomic<int> cal_ref_{-1}, cal_tgt_{-1};
  std::deque<CalPose> cal_ref_buf_, cal_tgt_buf_;
  int cal_state_ = 0;  // the worker's from here on
  double cal_started_ = 0;
  std::vector<manualcal::Sample> cal_samples_;
  std::string cal_msg_;
  manualcal::Lock cal_lock_;
  std::string saved_manual_;
  bool cal_out_ok_ = false;
  X4 cal_target_{};
  double applied_t_ = 0, cal_trace_ = -1e18;
  void CalCollect(double now);
  void CalFinish(double now);
  void CalStep(const std::map<std::string, std::pair<V3, M3>> &raw, double now);
  void CalReset();

  void LoadState();
  // state.json lives in headsets/<model>-<serial hash>/ once the headset is known (before that, and for the tools,
  // directly in dir); the one of earlier versions goes to the first headset that connects
  std::string state_path_;
  std::mutex hs_m_;
  std::string hs_pending_, hs_key_;  // the headset SetHeadset named, Tick's current one
  std::atomic<bool> hs_new_{false};
  void ApplyHeadset();
  void ApplyTiming();  // expo_ for the current streamer from timings_, the default if it has none (st_m_ held)
  void ClearAlignment();
  void SaveState(const X4 &x, const std::map<std::string, V3> &cs, bool force = false);  // force: even if unmoved
  bool Seed(const std::map<std::string, V3> &raw, X4 &x, double &miss);
};
