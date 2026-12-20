// qlhs_replay: run a QuestLHSync recording through the driver's Sync, as if live.
//   qlhs_replay <log> --calib <camera calibration json> --dir <state dir> [--out file] [--learn] [--expo s] [--tilt] [--record f]
//               [--learn-grid] [--pings]
// Logs without clock round trips use the arrival envelope clock and EXPO 0.020. --pings: the round trips alone, like the
// live driver (QuestLHSync recordings have them).
// --learn: round-trip-less logs still learn the timing (starting from --expo), to test the estimator.
// --learn-grid: learn the cameras' frame period as for headsets other than the Quest Pro, to test that.
// --channel SERIAL=N: a base station's channel, for older logs.
// --xf file: the transform applied to the lighthouse devices (raw -> Quest: pc_ns qw qx qy qz tx ty tz), every 0.25 s
// --tilt: align the tilt too, levelled (SyncConfig::shared_up off) - the way before shared up.
// --record file: the replay's own recording (the diagnostics of docs/recording.md): the same sightings and the same
// decisions' records as a live session's, to diff a change of behaviour against the original recording.
// A recording that has its start state (D clock, history_*, solver_initial, ...: schema 1) is replayed from it, with the
// settings it ran with (D config, J streamer), and its solver steps happen at the times the live driver's did (its
// lock_quality records), so the replay's lock_station and lock_quality follow the recording's own. --cold: without that
// (old logs; a cold solver); --grid-ticks: Tick every 0.05 s, whatever the live driver stepped at.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "../driver/sync.h"

int main(int argc, char **argv) {
  std::string log, calib, dir, outp, xfp, record, perstep;
  bool learn = false, learn_grid = false, pings = false, tilt = false, cold = false, grid_ticks = false, cal = false;
  bool cal_results = false;
  double expo = -1;
  std::map<std::string, int> chans;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--channel" && i + 1 < argc) {
      std::string v = argv[++i];
      size_t eq = v.find('=');
      if (eq != std::string::npos) chans[v.substr(0, eq)] = atoi(v.c_str() + eq + 1);
    } else if (a == "--calib" && i + 1 < argc) calib = argv[++i];
    else if (a == "--dir" && i + 1 < argc) dir = argv[++i];
    else if (a == "--out" && i + 1 < argc) outp = argv[++i];
    else if (a == "--xf" && i + 1 < argc) xfp = argv[++i];
    else if (a == "--record" && i + 1 < argc) record = argv[++i];  // the replay's own recording, to compare with the first
    else if (a == "--rays" && i + 1 < argc) g_ray_dump = fopen(argv[++i], "w");  // every sighting + the stations
    else if (a == "--expo" && i + 1 < argc) expo = atof(argv[++i]);
    else if (a == "--learn") learn = true;
    else if (a == "--learn-grid") learn_grid = true;
    else if (a == "--tilt") tilt = true;  // levelled frame, not shared up
    else if (a == "--pings") pings = true;
    else if (a == "--per-step" && i + 1 < argc) perstep = argv[++i];  // each solver step: lock, cond, n, the stations' support
    else if (a == "--cal") cal = true;  // run the recording's manual calibration from its own poses
    else if (a == "--cal-results") cal_results = true;  // isolate tracking after each recorded successful fit
    else if (a == "--cold") cold = true;  // ignore the recording's start state
    else if (a == "--grid-ticks") grid_ticks = true;  // tick every 0.05 s, not at the recording's steps
    else log = a;
  }
  if (log.empty() || calib.empty()) { fprintf(stderr, "usage: qlhs_replay <log> --calib file --dir statedir [--out f] [--learn] [--expo s] [--tilt] [--record f]\n"); return 2; }
  if (cal && cal_results) { fprintf(stderr, "choose either --cal or --cal-results\n"); return 2; }
  std::ifstream cf(calib, std::ios::binary);
  std::stringstream ss;
  ss << cf.rdbuf();
  double t0 = 0, tnow = 0;
  auto logfn = [&](const std::string &s) { printf("%6.0fs    %s\n", tnow - t0, s.c_str()); };
  SyncConfig cfg;
  cfg.dir = dir;
  cfg.arrival_clock = !pings;
  cfg.learn_timing = learn;
  cfg.learn_grid = learn_grid;
  cfg.shared_up = !tilt;
  cfg.lossless_record = true;
  // The state the recording started from (its first instant's D and J records: the clock, the sightings kept, the fit
  // so far, ...) and the settings it ran with. A recording begun mid-session replays cold without them: nothing like the
  // run it records. --cold: ignore them (old logs have none)
  std::vector<std::string> start;
  std::vector<double> steps;  // when the live driver stepped the solver (the recording's lock_quality times)
  std::string streamer = "replay";
  if (!cold) {
    FILE *sf = fopen(log.c_str(), "rb");
    if (sf) {
      static char l2[1 << 16];
      long long ts0 = -1;
      while (fgets(l2, sizeof l2, sf)) {
        size_t L = strlen(l2);
        while (L && (l2[L - 1] == '\n' || l2[L - 1] == '\r')) l2[--L] = 0;
        char *sp = strchr(l2, ' ');
        if (!sp || sp[1] == 0 || sp[2] != ' ') continue;
        long long ts = atoll(l2);
        if (!strncmp(sp+1,"I recording_schema ",19)) ts0=ts;
        if (sp[1] != 'D' && sp[1] != 'J') continue;  // (the first record, "I", is stamped a moment before them)
        if (ts0 < 0) ts0 = ts;
        if (!strncmp(sp + 1, "D lock_quality ", 15)) steps.push_back(ts / 1e9);
        if (ts != ts0) continue;  // the records of the session itself come in among them (another thread)
        start.push_back(sp + 1);
      }
      fclose(sf);
    }
    for (const std::string &r : start) {
      if (r.compare(0, 9, "D config ") == 0) {
        int a, lt, lg, su;
        if (sscanf(r.c_str() + 9, "arrival_clock=%d learn_timing=%d learn_grid=%d shared_up=%d", &a, &lt, &lg, &su) == 4) {
          cfg.arrival_clock = a != 0;
          cfg.learn_timing = lt != 0 || learn;
          cfg.learn_grid = lg != 0 || learn_grid;
          cfg.shared_up = su != 0 && !tilt;
        }
      } else if (r.compare(0, 11, "J streamer ") == 0) {
        size_t a = r.find('"'), b = r.rfind('"');
        if (a != std::string::npos && b > a) streamer = r.substr(a + 1, b - a - 1);
      }
    }
  }
  Sync sync(cfg, logfn);
  if (expo >= 0) sync.ForceExpo(expo);
  sync.SetStreamer(streamer);
  sync.SetChannels(chans);
  std::string err;
  if (!sync.SetCalibration(ss.str(), &err)) { fprintf(stderr, "calibration: %s\n", err.c_str()); return 1; }
  if (!start.empty()) {
    int took = sync.RestoreStart(start);
    printf("started from the recording's own start state: %d records of %zu, streamer %s, arrival_clock %d learn_timing %d\n", took,
           start.size(), streamer.c_str(), (int)cfg.arrival_clock, (int)cfg.learn_timing);
    if (expo >= 0) sync.ForceExpo(expo);
  }
  if (!record.empty()) {
    FILE *capture = fopen(record.c_str(), "w");
    if (!capture) { fprintf(stderr, "can't open %s\n", record.c_str()); return 1; }
    sync.SetRecord(capture);
  }
  FILE *out = outp.empty() ? nullptr : fopen(outp.c_str(), "w");
  FILE *xf = xfp.empty() ? nullptr : fopen(xfp.c_str(), "w");
  FILE *ps = perstep.empty() ? nullptr : fopen(perstep.c_str(), "w");
  long ticks = 0;
  FILE *f = fopen(log.c_str(), "rb");
  if (!f) { fprintf(stderr, "can't open %s\n", log.c_str()); return 1; }
  static char line[1 << 16];
  std::map<std::string, std::pair<V3, M3>> raw;
  double raw_time = -1;
  bool raw_pending = false;
  double next_tick = 0, next_print = 0;
  size_t si = 0;  // the next of the live driver's steps
  long nl = 0;
  auto wall = std::chrono::steady_clock::now();
  while (fgets(line, sizeof line, f)) {
    size_t L = strlen(line);
    while (L && (line[L - 1] == '\n' || line[L - 1] == '\r')) line[--L] = 0;
    char *sp = strchr(line, ' ');
    if (!sp || sp[1] == 0 || sp[2] != ' ') continue;
    double pc = atoll(line) / 1e9;
    char kind = sp[1];
    const char *rest = sp + 3;
    if (!t0) {
      t0 = pc; next_tick = pc; next_print = pc + 10;
      while (si < steps.size() && steps[si] < pc) si++;
      sync.Snapshot(pc);  // when recording (--record): the calibration, the saved files and the rest it starts from
    }
    tnow = pc;
    nl++;
    if (kind == 'D' && !strncmp(rest, "connection_reset ", 17)) {
      sync.HeadsetReset();
      sync.Rec(pc, "D %s", rest);
    }
    if (cal_results && kind == 'D' && !strncmp(rest, "manual_cal_result ", 18)) {
      manualcal::Fit fit{};
      if (sscanf(rest, "manual_cal_result ok=1 samples=%d yaw_deg=%lf b=%lf,%lf,%lf m=%lf,%lf,%lf median_m=%lf p95_m=%lf",
                 &fit.n, &fit.yaw, &fit.b.x, &fit.b.y, &fit.b.z, &fit.m.x, &fit.m.y, &fit.m.z, &fit.median, &fit.p95) == 10) {
        fit.ok = true;
        fit.yaw /= kDeg;
        sync.CalApply(fit);
      }
    }
    if (kind == 'D' && cal) {  // the recording's manual calibration: its start, and the two devices' poses
      if (!strncmp(rest, "manual_cal_start ", 17)) {
        int rd, td;
        if (sscanf(rest + 17, "ref=%d tgt=%d", &rd, &td) == 2) sync.CalStart(rd, td);
      } else if (!strncmp(rest, "device_pose dev=", 16)) {
        int dev = atoi(rest + 16);
        const char *st = strstr(rest, " sample_t="), *rp = strstr(rest, " raw_p="), *rq = strstr(rest, " raw_q=");
        double ts, p[3], q[4];
        if (sync.CalWants(dev) && st && rp && rq && sscanf(st + 10, "%lf", &ts) == 1 &&
            sscanf(rp + 7, "%lf,%lf,%lf", &p[0], &p[1], &p[2]) == 3 && sscanf(rq + 7, "%lf,%lf,%lf,%lf", &q[0], &q[1], &q[2], &q[3]) == 4)
          sync.OnCalPose(dev, ts, V3{p[0], p[1], p[2]}, Quat{q[0], q[1], q[2], q[3]});
      }
    }
    if (kind=='D' && !strncmp(rest,"raw_station ",12)) {
      char key[128]; V3 p; Quat q;
      if (sscanf(rest+12,"serial=%127s p=%lf,%lf,%lf q=%lf,%lf,%lf,%lf",key,&p.x,&p.y,&p.z,&q.w,&q.x,&q.y,&q.z)==8) {
        if (pc!=raw_time) raw.clear();
        raw_time=pc; raw_pending=true;
        raw[key]={p,ToM3(q)};
      }
    } else if (kind=='D' && raw_pending && !strncmp(rest,"lock_quality ",13)) {
      sync.SetStationsRaw(raw);
      raw_pending=false;
    } else if (kind == 'P') {
      int idx;
      double m[12];
      if (sscanf(rest, "%d %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf", &idx, &m[0], &m[1], &m[2], &m[3], &m[4], &m[5],
                 &m[6], &m[7], &m[8], &m[9], &m[10], &m[11]) == 13 && idx == 0) {
        M3 R;
        for (int r = 0; r < 3; r++)
          for (int c = 0; c < 3; c++) R.m[r][c] = m[r * 4 + c];
        sync.OnHmdPose(pc, ToQuat(R), V3{m[3], m[7], m[11]});
      }
    } else if (kind == 'S' && raw_time<0) {
      char serial[64];
      double v[7];
      int ch = 0;
      int got = sscanf(rest, "%63s %lf %lf %lf %lf %lf %lf %lf %d", serial, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &ch);
      if (got >= 8) {
        raw[serial] = {V3{v[0], v[1], v[2]}, ToM3(Quat{v[3], v[4], v[5], v[6]})};
        sync.SetStationsRaw(raw);
        if (got == 9 && ch > 0 && !chans.count(serial)) {  // recorded channels; --channel wins
          chans[serial] = ch;
          sync.SetChannels(chans);
        }
      }
    } else if (kind == 'F') {
      sync.OnLine(pc, sp + 1);
    } else if (kind == 'B') {  // worn and held lighthouse devices (reference frame)
      int dev;
      double v[3];
      if (sscanf(rest, "%d %lf %lf %lf", &dev, &v[0], &v[1], &v[2]) == 4) sync.OnBodyPose(dev, pc, V3{v[0], v[1], v[2]});
    } else if (kind == 'Q') {  // QuestLHSync recordings: clock round trips "Q pc_send pc_recv hs"
      double a, b, h;
      if (sscanf(rest, "%lf %lf %lf", &a, &b, &h) == 3) sync.OnPing(a, b, h);
    }
    // 20 Hz, but a recording's steps (the live driver's Tick that stepped the solver) happen at their own times: the
    // grid's ticks leave them be, so the replay steps on the same sightings the live driver did
    for (;;) {
      double te = next_tick;
      bool at_step = false;
      if (si < steps.size() && steps[si] <= te && !grid_ticks) { te = steps[si]; at_step = true; }
      if (pc < te) break;
      if (!at_step && !grid_ticks && si < steps.size() && sync.WillStep(te)) { next_tick += 0.05; continue; }
      bool step = sync.WillStep(te);
      Transform x = sync.Tick(te);
      if (xf && x.active && ticks++ % 5 == 0)
        fprintf(xf, "%lld %.7f %.7f %.7f %.7f %.5f %.5f %.5f\n", (long long)(te * 1e9), x.q.w, x.q.x, x.q.y, x.q.z,
                x.t.x, x.t.y, x.t.z);
      if (step && out) {
        auto st = sync.GetStatus(te);
        if (st.has_x)
          fprintf(out, "%lld %.5f %.5f %.5f %.5f\n", (long long)(te * 1e9), st.x[0] * kDeg, st.x[1], st.x[2], st.x[3]);
      }
      if (step && ps) {
        auto st = sync.GetStatus(te);
        fprintf(ps, "%lld %d %d %d", (long long)(te * 1e9), (int)st.locked, (int)st.cond, st.n);
        for (auto &e : st.st) fprintf(ps, " %s:%d", e.serial.c_str(), e.support);
        fprintf(ps, "\n");
      }
      if (at_step) si++;
      else next_tick += 0.05;
    }
    if (pc >= next_print) {
      next_print += 10;
      auto st = sync.GetStatus(pc);
      std::string sts;
      for (auto &e : st.st) sts += " " + e.serial + ":" + std::to_string(e.support);
      if (st.has_x)
        printf("%6.0fs yaw %+.3f t [%.1f %.1f %.1f] cm n %d med %.3f%s%s expo %.1f ms\n", pc - t0, st.x[0] * kDeg, st.x[1] * 100,
               st.x[2] * 100, st.x[3] * 100, st.n, st.med, sts.c_str(), st.cond ? " cond" : "", st.expo * 1000);
      else
        printf("%6.0fs unlocked%s\n", pc - t0, sts.c_str());
    }
  }
  auto st = sync.GetStatus(tnow);
  double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall).count();
  printf("replayed %ld lines (%.0f s of log) in %.1f s; expo %.1f ms%s\n", nl, tnow - t0, secs, st.expo * 1000,
         st.timing_learned ? " (learned)" : "");
  printf("%s\n", Sync::Describe({}, sync.spots()).c_str());
  if (out) fclose(out);
  if (xf) fclose(xf);
  if (ps) fclose(ps);
  sync.SetRecord(nullptr);
  if (g_ray_dump) {
    std::vector<std::string> keys;
    std::vector<V3> S, Z;
    sync.StationsForDump(keys, S);
    for (size_t i = 0; i < keys.size(); i++) fprintf(g_ray_dump, "S %s %.6f %.6f %.6f\n", keys[i].c_str(), S[i].x, S[i].y, S[i].z);
    fprintf(g_ray_dump, "X %.6f %.6f %.6f %.6f %.5f\n", st.x[0] * kDeg, st.x[1], st.x[2], st.x[3], st.expo);
    fclose(g_ray_dump);
  }
  return 0;
}
