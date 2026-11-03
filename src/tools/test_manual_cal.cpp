// Checks manual_cal.h: the fit finds a known alignment, turns away what it should, and the stations stay, follow or
// drop as designed.   cl /EHsc /std:c++17 src/tools/test_manual_cal.cpp && test_manual_cal
#include <cassert>
#include <cstdio>
#include <random>

#include "../driver/manual_cal.h"
using namespace manualcal;

static std::mt19937 rng(7);
static double U(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
static M3 RandomTurn(double spread) {  // a turn about a random axis
  V3 ax{U(-1, 1), U(-1, 1), U(-1, 1)};
  ax = ax * (1 / norm(ax));
  double a = U(-spread, spread), c = std::cos(a), s = std::sin(a), k = 1 - c;
  M3 r;
  r.m[0][0] = c + k * ax.x * ax.x; r.m[0][1] = k * ax.x * ax.y - s * ax.z; r.m[0][2] = k * ax.x * ax.z + s * ax.y;
  r.m[1][0] = k * ax.x * ax.y + s * ax.z; r.m[1][1] = c + k * ax.y * ax.y; r.m[1][2] = k * ax.y * ax.z - s * ax.x;
  r.m[2][0] = k * ax.x * ax.z - s * ax.y; r.m[2][1] = k * ax.y * ax.z + s * ax.x; r.m[2][2] = c + k * ax.z * ax.z;
  return r;
}

// a tracker rigid on a controller, moved about; lighthouse space = headset space turned by -yaw0 and shifted
static std::vector<Sample> Session(double yaw0, V3 b0, V3 mount, double turn, double noise, bool rigid = true, double reach = 0.6, int n = 200) {
  std::vector<Sample> out;
  for (int i = 0; i < n; i++) {
    Sample s;
    s.pc = {U(-reach, reach), 1.2 + U(-reach, reach), U(-reach, reach)};
    s.Rc = RandomTurn(turn);
    V3 pos = s.pc + s.Rc * mount + (rigid ? V3{} : V3{U(-.2, .2), U(-.2, .2), U(-.2, .2)}) +
             V3{U(-noise, noise), U(-noise, noise), U(-noise, noise)};
    s.pt = detail::RyV(-yaw0, pos - b0);
    out.push_back(s);
  }
  return out;
}

int main() {
  double yaw0 = 2.1;
  V3 b0{0.4, 0.9, -1.3}, mount{0.02, -0.05, 0.09};
  {  // recovers the alignment
    Fit f = Calibrate(Session(yaw0, b0, mount, 1.5, 0.01));
    printf("fit: ok %d yaw err %.3f deg b err %.2f cm m err %.2f cm p95 %.2f cm\n", f.ok, std::fabs(Wrap(f.yaw - yaw0)) * kDeg,
           norm(f.b - b0) * 100, norm(f.m - mount) * 100, f.p95 * 100);
    assert(f.ok && std::fabs(Wrap(f.yaw - yaw0)) * kDeg < 0.3 && norm(f.b - b0) < 0.02 && norm(f.m - mount) < 0.01);
  }
  {  // a tracker that isn't on the controller; a controller hardly moved or turned
    Fit f = Calibrate(Session(yaw0, b0, mount, 1.5, 0.01, false));
    printf("loose: %d (%s)\n", f.ok, f.why.c_str());
    assert(!f.ok);
    f = Calibrate(Session(yaw0, b0, mount, 0.02, 0.003, true, 0.02));
    printf("no movement: %d (%s)\n", f.ok, f.why.c_str());
    assert(!f.ok);
  }
  {  // too little spread asks for more samples: the 50 least useful go, 50 more come, until the yaw is pinned
    std::vector<Sample> have = Session(yaw0, b0, mount, 1.5, 0.003, true, 0.03, kSamples);
    Fit f = Calibrate(have);
    printf("narrow: %d more %d (%s)\n", f.ok, f.more, f.why.c_str());
    assert(!f.ok && f.more);
    // the ones nearest the middle go
    std::vector<Sample> mixed = Session(yaw0, b0, mount, 1.5, 0.003, true, 0.5, 100);
    std::vector<Sample> core = Session(yaw0, b0, mount, 1.5, 0.003, true, 0.02, 50);  // 2 cm about the middle
    for (Sample &s : core) s.pc.y += 3;  // marked by their height, which doesn't count
    mixed.insert(mixed.end(), core.begin(), core.end());
    DropLeastUseful(mixed, 50);
    assert(mixed.size() == 100);
    int core_left = 0;
    for (const Sample &s : mixed) core_left += s.pc.y > 2.5;
    printf("drop: %d of the 50 central samples left\n", core_left);
    assert(core_left <= 3);  // the middle goes (a wide sample may happen to lie as near it)
    int rounds = 0;
    while (!f.ok && f.more && rounds < 8) {
      DropLeastUseful(have, kRetryDrop);
      assert((int)have.size() == kSamples - kRetryDrop);
      std::vector<Sample> more = Session(yaw0, b0, mount, 1.5, 0.003, true, 0.6, kRetryDrop);  // the user moves about now
      have.insert(have.end(), more.begin(), more.end());
      f = Calibrate(have);
      rounds++;
      printf("  round %d: ok %d more %d p95 %.1f cm\n", rounds, f.ok, f.more, f.p95 * 100);
    }
    assert(f.ok && rounds <= 6 && std::fabs(Wrap(f.yaw - yaw0)) * kDeg < 0.5);
  }
  {  // the novelty gate
    std::vector<Sample> have;
    Sample a; a.pc = {0, 1, 0};
    assert(Novel(have, a));
    have.push_back(a);
    Sample near = a; near.pc = {0.01, 1, 0};
    assert(!Novel(have, near));
    Sample moved = a; moved.pc = {0.03, 1, 0};
    assert(Novel(have, moved));
    Sample turned = a; turned.Rc = Ry(0.2);
    assert(Novel(have, turned));
  }
  // the stations: three in lighthouse space, the ideal alignment puts them in the headset's
  std::map<std::string, V3> raw{{"A", {0, 2, 0}}, {"B", {3, 2.2, 0.5}}, {"C", {1, 1.9, -3}}}, found;
  auto place = [&](double y, V3 b) { std::map<std::string, V3> r; for (auto &kv : raw) r[kv.first] = detail::RyV(y, kv.second) + b; return r; };
  auto ideal = place(yaw0, b0);
  auto log = [](const std::string &s) { printf("  log: %s\n", s.c_str()); };
  {
    Lock lock;
    found = {{"A", ideal["A"] + V3{0.03, 0, 0}}, {"B", ideal["B"] + V3{0, 0.02, 0}}};  // C not found yet
    lock.Begin(yaw0, b0, raw, found);
    double yaw; V3 b; int used;
    assert(lock.Output(raw, yaw, b, &used) && used == 3 && std::fabs(Wrap(yaw - yaw0)) < 1e-9 && norm(b - b0) < 1e-9);
    // optical jitter around the ideal place and around the first-found place: nothing moves
    for (int i = 0; i < 20; i++) {
      found = {{"A", ideal["A"] + V3{U(-.06, .06), U(-.06, .06), U(-.06, .06)}}, {"B", ideal["B"] + V3{U(-.06, .06), 0, 0}}};
      lock.Update(raw, found, log);
    }
    assert(norm(lock.st["A"].ideal - ideal["A"]) < 1e-12 && norm(lock.st["B"].ideal - ideal["B"]) < 1e-12);
    // C is found for the first time, near its ideal place: pinned there
    found["C"] = ideal["C"] + V3{0.05, 0, 0};
    lock.Update(raw, found, log);
    assert(lock.st["C"].valid && lock.st["C"].has_f0);
    // the headset's space jumps: every station found 0.8 m and a turn away; the ideals follow
    double jy = 0.4; V3 jb{0.8, 0, -0.3};
    found.clear();
    for (auto &kv : ideal) found[kv.first] = detail::RyV(jy, kv.second) + jb;
    lock.Update(raw, found, log);
    for (auto &kv : ideal) assert(norm(lock.st[kv.first].ideal - found[kv.first]) < 0.06);  // each by what it was found at
    assert(lock.Output(raw, yaw, b, &used) && used == 3);
    for (auto &kv : raw) assert(norm(detail::RyV(yaw, kv.second) + b - found[kv.first]) < 0.08);
    // then jitter about the new places holds again
    auto moved = lock.st;
    for (int i = 0; i < 10; i++) {
      auto j = found;
      for (auto &kv : j) kv.second = kv.second + V3{U(-.04, .04), U(-.04, .04), U(-.04, .04)};
      lock.Update(raw, j, log);
    }
    for (auto &kv : moved) assert(norm(lock.st[kv.first].ideal - kv.second.ideal) < 1e-12);
    // SteamVR moves C by 10 cm: C alone drops, the others stay and still give the output
    auto r2 = raw; r2["C"] = r2["C"] + V3{0.1, 0, 0};
    lock.Update(r2, found, log);
    assert(!lock.st["C"].valid && lock.st["A"].valid && lock.st["B"].valid);
    assert(lock.Output(r2, yaw, b, &used) && used == 2);
  }
  {  // two stations whose distance changes: both drop
    Lock lock;
    std::map<std::string, V3> two{{"A", raw["A"]}, {"B", raw["B"]}}, none;
    lock.Begin(yaw0, b0, two, none);
    auto r2 = two; r2["B"] = r2["B"] + V3{0.08, 0, 0};
    lock.Update(r2, none, log);
    assert(!lock.st["A"].valid && !lock.st["B"].valid);
    double yaw; V3 b;
    assert(!lock.Output(r2, yaw, b));
  }
  {  // found for the first time far from the ideal place: dropped at once
    Lock lock;
    std::map<std::string, V3> none;
    lock.Begin(yaw0, b0, raw, none);
    found = {{"A", ideal["A"] + V3{0.5, 0, 0}}, {"B", ideal["B"]}};
    lock.Update(raw, found, log);
    assert(!lock.st["A"].valid && lock.st["B"].valid && lock.st["B"].has_f0);
  }
  {  // no pose break or jump (follow off): the optical places wander 0.3 m, a station comes back far off: nothing changes
    Lock lock;
    lock.Begin(yaw0, b0, raw, {{"A", ideal["A"] + V3{0.25, 0, 0}}, {"B", ideal["B"] + V3{0.25, 0, 0}}});
    auto before = lock.st;
    for (int i = 0; i < 5; i++) {
      found = {{"A", ideal["A"] + V3{0.0, 0.07, -0.15}}, {"B", ideal["B"] + V3{0.25, 0, 0}}, {"C", ideal["C"] + V3{0.3, 0.1, 0}}};
      lock.Update(raw, found, log, {}, false);
    }
    for (auto &kv : before) assert(norm(lock.st[kv.first].ideal - kv.second.ideal) < 1e-12 && lock.st[kv.first].valid);
    assert(lock.st["C"].valid);
    double yaw; V3 b; int used;
    assert(lock.Output(raw, yaw, b, &used) && used == 3 && std::fabs(Wrap(yaw - yaw0)) < 1e-9 && norm(b - b0) < 1e-9);
    // then the space does move (follow on): the ideals go by what the places moved since the last look
    found = {{"A", ideal["A"] + V3{0.0, 0.07, -0.15}}, {"B", ideal["B"] + V3{0.25, 0, 0}}, {"C", ideal["C"] + V3{0.3, 0.1, 0}}};
    lock.Update(raw, found, log, {}, false);
    for (auto &kv : found) kv.second = kv.second + V3{0.8, 0, 0};
    lock.Update(raw, found, log, {}, true);
    assert(norm(lock.st["A"].ideal - (ideal["A"] + V3{0.8, 0, 0})) < 1e-9);
  }
  printf("manual_cal: ok\n");
}
