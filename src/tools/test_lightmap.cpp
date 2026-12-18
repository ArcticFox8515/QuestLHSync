// Native reconstruction, warm recording and the applied tracker transform.
#include "../driver/sync.h"
#include <cassert>
#include <filesystem>
#include <fstream>

static void Reconstruct() {
  LightMap map;
  LightMap::Layout layout{{"A", {{-1, 0, -2}, {0, 0, 1}}}, {"B", {{1, 0, -2}, {0, 0, 1}}}};
  for (int i = 0; i < 40; ++i) {
    LightMap::Exposure e{i * .05, 0, {i * .04 - .8, 0, 0}, M3{}, true};
    for (auto &[key, s] : layout) {
      V3 d = s.p - e.head;
      e.rays.push_back(std::make_shared<LightMap::Ray>(LightMap::Ray{e.head, d * (1 / norm(d)), .008, .2, false}));
    }
    map.Observe(e);
  }
  assert(map.lights.size() == 2 && !map.best.score);
  map.Match(layout);
  assert(map.best.ids.size() == 2 && norm(map.best.pose.offset) < 1e-6);
  // With one station facing away neither ordering is physically possible.
  layout["A"].axis = layout["A"].axis * -1;
  map.Match(layout);
  assert(!map.best.score);
}

int main() {
  Reconstruct();
  SyncConfig cfg;
  cfg.dir = "build/tests/map";
  std::filesystem::create_directories(cfg.dir);
  auto log = [](const std::string &) {};
  Sync sync(cfg, log);
  sync.ForceRecalibrate();
  std::map<std::string, std::pair<V3, M3>> raw{{"A", {{-1, 0, 2}, {}}}, {"B", {{1, 0, 2}, {}}}};
  sync.SetStationsRaw(raw);
  std::vector<std::string> start{"D light_map count=2 next=4",
                                 "D light_source id=1 p=-1,0,2 normal=0,0,-1 radius=.02 sigma=.01 rms=.1 confidence=.9 "
                                 "absence=0 hits=100 misses=1 last=99 refit=99 dirty=0",
                                 "D light_ray id=1 t=99 o=0,0,0 d=-.4472135955,0,.894427191 radius=.01",
                                 "D light_view id=1 cam=2 bearing=0,0,1 offset=0,0,0 margin=.1",
                                 "D light_distinct id=1 other=3",
                                 "D light_source id=3 p=1,0,2 normal=0,0,-1 radius=.02 sigma=.01 rms=.1 confidence=.9 "
                                 "absence=0 hits=100 misses=0 last=99 refit=99 dirty=0",
                                 "D light_ray id=3 t=99 o=0,0,0 d=.4472135955,0,.894427191 radius=.01",
                                 "D light_pin serial=A ideal=-.9,0,2 offset=.1,0,0 anchored=1",
                                 "D light_pin serial=B ideal=1.1,0,2 offset=.1,0,0 anchored=1"};
  assert(sync.RestoreStart(start) == (int)start.size());
  auto x = sync.Tick(100);
  assert(sync.GetCal().active && x.active && std::abs(x.t.x - .1) < 1e-9);
  FILE *f = fopen("build/tests/map/snapshot.txt", "w");
  assert(f);
  sync.SetRecord(f);
  sync.Snapshot(100);
  sync.OnHmdPose(100.05, {}, {});
  sync.Rec(100.05, "D frame cam=2 seq=1 pose_t=100.05 blobs=0");
  sync.SetRecord(nullptr);
  std::ifstream in("build/tests/map/snapshot.txt");
  std::string line;
  std::vector<std::string> records;
  while (std::getline(in, line)) records.push_back(line.substr(line.find(' ') + 1));
  Sync replay(cfg, log);
  replay.RestoreStart(records);
  const auto &m = replay.Scene();
  assert(m.lights.size() == 2 && m.nextId == 4 && m.best.ids.at("B") == 3);
  assert(m.Find(1)->samples.size() == 1 && m.Find(1)->views.count(2) && m.Find(1)->distinct.count(3));
  assert(std::abs(replay.Tick(100).t.x - .1) < 1e-9 && replay.GetCal().active);
  // The estimated transform shifts by a metre. No snap, even above the old jump threshold.
  for (auto &[key, st] : raw) st.first.x -= 1;
  replay.SetStationsRaw(raw);
  for (int i = 1; i <= 60; ++i) {
    x = replay.Tick(100 + i * .05);
    assert(std::abs(x.t.x - (1.1 - std::exp(-i * .05))) < 1e-8);
  }
  replay.SetPaused(true);
  replay.CalClear();
  assert(norm(replay.Tick(104).t - x.t) < 1e-9);
  replay.SetPaused(false);
  assert(replay.Tick(104.05).t.x < x.t.x);
  puts("lightmap: ok");
}
