// Native reconstruction, warm recording and the applied tracker transform.
#include "../driver/sync.h"
#include <cassert>
#include <filesystem>
#include <fstream>

static void Reconstruct() {
  // qlhs-20261220-233628: nearby clutter can persist for well over five seconds.
  // Even at the ends of this sweep the nearer source is under one metre away.
  for (double z : {.99,1.01}) {
    LightMap scene;
    for (int i=0; i<14; ++i) {
      V3 o{.04*((i%7)-3),0,0}, d=V3{0,0,z}-o;
      LightMap::Exposure e{double(i),2,o,{},true};
      e.rays.push_back(std::make_shared<LightMap::Ray>(LightMap::Ray{o,d*(1/norm(d)),.008,.2,false}));
      scene.Observe(e);
    }
    if (z<1) assert(scene.lights.empty());
    else assert(scene.lights.size()==1 && scene.lights.front().Confirmed());
  }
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
  // Both candidates have many hits, but neither spans five seconds yet.
  const V3 head{.76, 0, 0};
  auto sight = [&](double t, int count) {
    LightMap::Exposure e{t, 0, head, M3{}, true};
    for (auto &[key,s] : layout) {
      if (!count--) break;
      V3 d = s.p - head;
      e.rays.push_back(std::make_shared<LightMap::Ray>(LightMap::Ray{head, d*(1/norm(d)), .008, .2, false}));
    }
    map.Observe(e);
    map.Match(layout);
  };
  sight(4.999, 2);
  assert(!map.best.score && !map.lights[0].Confirmed() && !map.lights[1].Confirmed());
  sight(5, 1);
  assert(!map.best.score && map.lights[0].Confirmed() != map.lights[1].Confirmed());
  sight(5.5, 0);
  assert(!map.best.score);
  sight(6, 2);
  map.Match(layout);
  assert(map.best.ids.size() == 2 && norm(map.best.pose.offset) < 1e-6);
  const auto ids = map.best.ids;
  const auto id = ids.at("A");
  const auto p = map.Find(id)->p;
  const double quality = map.Find(id)->Quality();
  const auto before = *map.Find(id);
  for (int i = 0; i < 500; ++i) {
    map.Observe({6.05 + i * .05, 0, head, M3{}, true});
    map.Match(layout);
  }
  assert(map.best.ids == ids && map.lights.size() == 2);
  const auto faded = *map.Find(id);
  assert(faded.misses == before.misses + 500 && faded.hitScore == before.hitScore);
  assert(faded.Quality() < quality * .1);
  assert(norm(map.Find(id)->p - p) < 1e-9);
  LightMap::Exposure seen{32, 0, head, M3{}, true};
  V3 d = p - seen.head;
  seen.rays.push_back(std::make_shared<LightMap::Ray>(LightMap::Ray{seen.head, d * (1 / norm(d)), .008, .2, false}));
  map.Observe(seen);
  map.Match(layout);
  assert(map.best.ids == ids && map.Find(id)->Quality() > faded.Quality());
  assert(map.Find(id)->hits == faded.hits + 1 && map.Find(id)->misses == faded.misses);
  assert(map.Find(id)->hitScore == faded.hitScore + map.Find(id)->confidence);
  // With one station facing away neither ordering is physically possible.
  layout["A"].axis = layout["A"].axis * -1;
  map.Match(layout);
  assert(!map.best.score);

  // Walk enough new viewpoints to evict every original fit ray. Keep a
  // separate sum of what each exposure actually contributed at the time.
  const auto initial = *map.Find(id);
  double sum = initial.hitScore;
  for (int i = 1; i <= 150; ++i) {
    LightMap::Exposure e{32 + .05*i, 0, head + V3{0, .04*i, 0}, M3{}, true};
    V3 ray = p - e.head;
    e.rays.push_back(std::make_shared<LightMap::Ray>(LightMap::Ray{e.head, ray*(1/norm(ray)), .008, .2, false}));
    map.Observe(e);
    const auto &l = *map.Find(id);
    sum += l.confidence;
    assert(l.hits == initial.hits+i && l.misses == initial.misses);
    assert(l.Quality() == sum/(l.hits+l.misses));
  }
  assert(map.Find(id)->samples.size() == 128 && map.Find(id)->samples.front()->time > 32);
  assert(map.Find(id)->first == 0 && map.Find(id)->Confirmed());
}

// qlhs-20261220-024506: use the recorded raw layout, initial reconstructed
// positions and first successful calibration. Force the later mapping changes
// independently of discovery timing. Replacement coordinates are synthetic.
static void ManualHandoff() {
  const std::string a = "LHB-7CF4F763", b = "LHB-987914F7", c = "LHB-FD456EA8";
  std::map<std::string, V3> raw{{a, {-.163812608,.039881755,-.003753159}},
                                {b, {1.618442774,-.033487976,-3.593858242}},
                                {c, {1.937878847,-1.672129393,-.422793329}}};
  const double yaw = -68.327445 / kDeg;
  const V3 t{-2.033130,.792151,-.040613};
  LightMap map;
  auto add = [&](int id, V3 p) {
    auto &l = map.lights.emplace_back();
    l.id = id;
    l.p = p;
    map.nextId = id + 1;
  };
  add(4, {-2.012586240,.672210718,-.178747081});
  add(6, {1.951327049,.737034837,.109587584});
  add(7, {-.737576105,-.999417175,1.507393709});
  auto &fit = map.best;
  for (auto &[key, p] : raw) fit.layout[key].p = p;
  fit.score = .422;
  fit.pose = {-1.191919806, {-2.020652423,.679409587,-.042894800}};
  fit.ids = {{a,4},{b,6},{c,7}};
  manualcal::Lock lock;
  lock.Begin(yaw, t, raw, map);
  auto check = [&](double dy = 0.) {
    lock.Update(map);
    double y; V3 translation;
    assert(lock.Output(raw, y, translation));
    assert(std::abs(y-yaw) < 1e-9 && norm(translation-t-V3{0,dy,0}) < 1e-9);
    for (auto &[key, p] : raw) {
      auto &pin = lock.st.at(key);
      assert(norm(pin.ideal - (Ry(yaw)*p + t + V3{0,dy,0})) < 1e-9);
      if (fit.score && fit.ids.count(key)) {
        assert(pin.light == fit.ids.at(key) && norm(pin.offset - (pin.ideal-fit.pose.Apply(p))) < 1e-9);
      } else assert(pin.light == 0);
    }
  };
  check();
  map.lights.pop_back();
  fit.ids.erase(c);
  check();
  add(13, {-.81,-.95,1.55});
  check();  // appearing in the scene alone is insufficient
  fit.ids[c] = 13;
  check();
  fit.pose = {112.032 / kDeg, {1.8895,.7398,-.0554}};
  map.lights.pop_back();
  fit.ids = {{a,6},{b,4}};
  check();  // 180-degree swap, third station still present in the layout
  add(15, {-.92,-.88,1.60});
  fit.pose = {-68.0426 / kDeg, {-2.0385,.7237,-.0572}};
  fit.ids = {{a,4},{b,6},{c,15}};
  check();
  // Dec 19: the triangulated source moves 15.5 cm in depth while the
  // automatic rigid fit only moves 7.4 mm. Only the latter moves the pins.
  const auto before = lock.st;
  map.lights.front().p.z += .155;
  check();
  fit.pose.offset.y += .0074;
  check(.0074);
  for (auto &[key, pin] : lock.st) assert(norm(pin.offset-before.at(key).offset)<1e-12);
  add(16, lock.st.at(c).ideal);
  fit.ids[c] = 16;
  fit.pose.offset.y += .02;
  // qlhs-20261220-011010 at 4:00.749: 14F7 changes source while F763
  // keeps #50. The shared refit must preserve every manual target.
  check(.0074);
  add(50, fit.pose.Apply(raw.at(a)));
  fit.ids[a] = 50;
  fit.pose.offset += V3{-.0075,.0075,.0349};
  check(.0074);
  add(40, fit.pose.Apply(raw.at(b)));
  fit.ids[b] = 40;
  fit.pose.offset += V3{-.0681,.0515,-.0009};
  check(.0074);
  const auto rebased = lock.st;
  fit.pose.offset.y += .03;
  check(.0374);
  for (auto &[key, pin] : lock.st) assert(norm(pin.offset-rebased.at(key).offset)<1e-12);
  fit.score = 0;
  check(.0374);
  fit.pose.offset.y += .2;
  fit.score = .5;
  check(.0374);  // reacquisition establishes a fresh offset
  map.ResetTracking();
  assert(map.nextId > 16);
  check(.0374);
}

// qlhs-20261218-202126: after a headset pose break the first pair is
// mirrored. The three-station fit is in a new headset coordinate system.
static void TrackingSpaceReset() {
  const std::string a="LHB-7CF4F763", b="LHB-987914F7", c="LHB-FD456EA8";
  std::map<std::string,V3> raw{{a,{-.163677,.040504,-.002915}}, {b,{1.602708,.076472,-3.591973}},
                               {c,{1.935424,-1.668681,-.466939}}};
  LightMap map;
  auto match = [&](double yaw, V3 t, int i, int j, int k) {
    map.best.score=.5;
    map.best.pose={yaw/kDeg,t};
    map.best.ids={{a,i},{b,j}};
    if (k) map.best.ids[c]=k;
    for (auto &[key,p] : raw) map.best.layout[key].p=p;
    for (auto &[key,id] : map.best.ids) {
      if (!map.Find(id)) map.lights.emplace_back().id=id;
      map.nextId=std::max(map.nextId,id+1);
    }
  };
  match(-44.0512,{-2.0004,.5672,.7489},4,3,6);
  manualcal::Lock lock;
  lock.Begin(-45.154995/kDeg,{-2.018947,.571065,.708871},raw,map);
  const auto prior=lock.st;
  auto held = [&]() {
    lock.Update(map);
    for (auto &[key,s] : prior) assert(norm(lock.st.at(key).ideal-s.ideal)<1e-9);
  };
  map.ResetTracking();
  held();
  match(108.834,{2.3636,.5546,-.3144},17,15,0);
  held();
  match(-70.7048,{-1.4251,.5601,-.5019},15,17,18);
  lock.Update(map);
  for (auto &[key,s] : prior) {
    const auto &current=lock.st.at(key);
    assert(current.light==map.best.ids.at(key));
    assert(norm(current.offset-s.offset)<1e-9);
    assert(norm(current.ideal-(map.best.pose.Apply(raw.at(key))+s.offset))<1e-9);
  }
  double yaw; V3 translation;
  assert(lock.Output(raw,yaw,translation) && std::abs(yaw*kDeg+71.7)<.2);
  // A later ordinary replacement within this space still preserves the pin.
  const auto recovered=lock.st.at(c).ideal;
  match(-70.75,{-1.4053,.5599,-.5012},15,17,20);
  lock.Update(map);
  assert(norm(lock.st.at(c).ideal-recovered)<1e-9);
}

// Give the viewer the very same inputs, without recording the native winner.
static LightMap::Mapping MatchSnapshot(const std::string &name, const std::vector<std::string> &rows) {
  SyncConfig cfg;
  cfg.dir="build/tests/map";
  Sync sync(cfg,[](auto){});
  assert(sync.RestoreStart(rows)==int(rows.size()));
  std::ofstream fixture(cfg.dir+"/"+name+".txt");
  for(const auto &row:rows) fixture<<"100000000000 "<<row<<'\n';
  fixture<<"100050000000 P 0 1 0 0 0 0 1 0 0 0 0 1 0\n"
           "100050000000 D frame cam=2 seq=1 pose_t=100.05 blobs=0\n";
  assert(fixture.good());
  sync.Tick(100.05);
  return sync.Scene().best;
}

static void StationScores() {
  const std::string tail=" radius=.01 sigma=.01 rms=.1 confidence=", hits=" hits=100 misses=0 last=100 refit=100 dirty=0";
  std::vector<std::string> pair={"D light_map count=2 next=4",
    "D light_raw serial=A p=-1,0,2 q=1,0,0,0", "D light_raw serial=B p=1,0,2 q=1,0,0,0",
    "D light_source id=1 p=-1,0,2 normal=0,0,-1"+tail+"1 absence=2 hits=100 misses=700 last=100 refit=100 dirty=0",
    "D light_ray id=1 t=100 o=0,0,0 d=-.4472135955,0,.894427191 radius=.01",
    "D light_source id=2 p=1,0,2 normal=0,0,-1"+tail+"1 absence=0"+hits,
    "D light_station serial=A id=1 p=-1,0,2 axis=0,0,-1", "D light_station serial=B id=2 p=1,0,2 axis=0,0,-1",
    "D light_fit score=1 a=1 b=2 yaw=0 offset=0,0,0"};
  const auto faded=MatchSnapshot("faded",pair);
  // qlhs-20261220-200155 at 16:24: isolate the two lifetime detection
  // rates on identical geometry. Legacy snapshots lack the hit score sum.
  auto history=pair;
  history[0]="D light_map count=3 next=15";
  history[3]="D light_source id=14 p=-1,0,2 normal=0,0,-1"+tail+".7762 absence=0 hits=455 misses=13030 last=100 refit=100 dirty=0";
  history[4]="D light_ray id=14 t=100 o=0,0,0 d=-.4472135955,0,.894427191 radius=.01";
  history[6]="D light_station serial=A id=14 p=-1,0,2 axis=0,0,-1";
  history[8]="D light_fit score=1 a=14 b=2 yaw=0 offset=0,0,0";
  history.insert(history.begin()+6,"D light_source id=4 p=-1,0,2 normal=0,0,-1"+tail+".8796 absence=.51049 hits=5950 misses=15041 last=98 refit=98 dirty=0");
  const auto established=MatchSnapshot("history",history);
  assert(established.ids.at("A")==4 && std::abs(established.score-(1+.8796*5950/20991)*.5)<1e-9);
  // Already ahead of the stored score, even without rescoring. This tests
  // just the former veto on replacing a well-observed, nearby emitter.
  pair.front()="D light_map count=3 next=4";
  pair.back()="D light_fit score=.6 a=1 b=2 yaw=0 offset=0,0,0";
  pair.insert(pair.begin()+6,"D light_source id=3 p=-1,.03,2 normal=0,0,-1"+tail+".95 absence=0"+hits);
  const auto nearby=MatchSnapshot("nearby",pair);
  // A challenger below the historical peak must also win. Shift both
  // candidates away from the old pair so the proximity test is independent.
  pair.front()="D light_map count=4 next=5";
  pair.back()="D light_fit score=1 a=1 b=2 yaw=0 offset=0,0,0";
  pair[6]="D light_source id=3 p=-1,.6,2 normal=0,0,-1"+tail+".8 absence=0"+hits;
  pair.insert(pair.begin()+7,"D light_source id=4 p=1,.6,2 normal=0,0,-1"+tail+".8 absence=0"+hits);
  // The matcher only visits four of the six pairs in a frame. Put the
  // challenger first, without changing which IDs the snapshot has selected.
  std::rotate(pair.begin()+3,pair.begin()+6,pair.begin()+8);
  const auto better=MatchSnapshot("better",pair);

  // qlhs-20261220-011010 final-frame diagnostics. Isolate each triple so
  // acquisition order and the existing movement margin cannot decide its score.
  // #45's normal is inferred from the recorded three-station fit.
  auto triple=[&](bool use53) {
    return MatchSnapshot(use53?"fit53":"fit10",{"D light_map count=3 next=54",
      "D light_raw serial=F763 p=-.163812608,.039881755,-.003753159 q=.959458880,-.259922681,-.095938876,-.051716432",
      "D light_raw serial=14F7 p=1.598949671,-.030648470,-3.598207474 q=.092111925,-.036331565,.962964915,.250786728",
      "D light_raw serial=6EA8 p=1.939516068,-1.672173023,-.424261957 q=.987159590,-.006282614,.157400381,-.026487581",
      "D light_source id=49 p=-2.050568644,.724652888,-.183851964 normal=.763059482,-.573715767,.297641470"+tail+".774437122 absence=0"+hits,
      "D light_ray id=49 t=100 o=0,0,0 d=-.94,.33,-.08 radius=.01",
      use53?"D light_source id=53 p=1.923201718,.760659773,.080328647 normal=-.904194553,-.389704170,.174822393"+tail+".828066767 absence=0"+hits:
            "D light_source id=10 p=1.910687271,.621845030,.189658625 normal=-.687334041,-.680690427,.253441234"+tail+".620109408 absence=0"+hits,
      "D light_source id=45 p=-.903367562,-.977101451,1.483727340 normal=.360530871,.316583955,-.877377963"+tail+".768032121 absence=0"+hits});
  };
  const auto low=triple(false), high=triple(true);
  printf("retained %.6f, nearby #%d, 49/10/45 %.6f, 49/53/45 %.6f\n",faded.score,nearby.ids.at("A"),low.score,high.score);
  fflush(stdout);
  assert(std::abs(faded.score-.5625)<1e-9);
  assert(better.ids.at("A")==3 && better.ids.at("B")==4 && std::abs(better.score-.8)<1e-9);
  assert(nearby.ids.at("A")==3 && nearby.ids.at("B")==2);
  assert(low.ids.at("14F7")==10 && high.ids.at("14F7")==53);
  for(const auto *m:{&low,&high}) assert(m->ids.at("F763")==49 && m->ids.at("6EA8")==45);
  assert(high.score>low.score && std::abs(low.score-.62608)<1e-4 && std::abs(high.score-.64202)<1e-4);
}

// qlhs-20261220-200155: the same serials returned in a different headset
// space. Old absolute targets must never activate, even with all raw poses.
static void ColdStart() {
  SyncConfig cfg;
  cfg.dir="build/tests/map/cold";
  cfg.per_headset=true;
  const auto dir=cfg.dir+"/headsets/Frame";
  std::filesystem::create_directories(dir);
  const auto path=dir+"/state.json.manual.json";
  std::ofstream(path) << R"({"A":[-2,0.8,-0.2,0.03,0.01,0,1],"B":[2,0.8,0.1,0.03,0.01,0,1],
                          "C":[-1,-1,1,0.03,0.01,0,1],"D":[42,42,42,0,0,0,0]})";
  const std::map<std::string,std::pair<V3,M3>> raw{{"A",{{-1,0,2},{}}},{"B",{{1,0,2},{}}},{"C",{{0,1,2},{}}}};
  auto log=[](auto){};
  const std::string tail=" normal=0,0,-1 radius=.01 sigma=.01 rms=.1 confidence=1 absence=0 hits=100 misses=0 last=100 refit=100 dirty=0 first=90";
  const std::string a="D light_source id=1 p=-1,0,2"+tail,b="D light_source id=2 p=1,0,2"+tail,c="D light_source id=3 p=0,1,2"+tail;
  {
    Sync sync(cfg,log);
    sync.RestoreStart({"D light_map count=0 next=4"});
    sync.SetHeadset("","Frame");
    sync.SetStationsRaw(raw);
    sync.Tick(100);
    assert(sync.GetCal().total==3 && !sync.GetCal().active && !sync.GetCal().valid);
    assert(sync.RestoreStart({a,b})==2);
    sync.Tick(102);
    assert(sync.Scene().best.ids.size()==2 && !sync.GetCal().active && !sync.GetCal().valid);
    FILE *f=fopen("build/tests/map/cold.txt","w");
    assert(f);
    sync.SetRecord(f);
    sync.Snapshot(102);
    sync.SetRecord(nullptr);
  }
  // A restart during partial acquisition must not discard the saved offsets.
  Sync again(cfg,log);
  again.RestoreStart({"D light_map count=0 next=4",a,b,c});
  again.SetHeadset("","Frame");
  again.SetStationsRaw(raw);
  auto x=again.Tick(103);
  assert(again.GetCal().active && again.GetCal().valid==3);
  assert(norm(x.t-V3{.03,.01,0})<1e-8);
  again.CalClear();
  Sync cleared(cfg,log);
  cleared.SetHeadset("","Frame");
  cleared.Tick(104);
  assert(!cleared.GetCal().total);
}

// qlhs-20261220-233628: six snapshot rays per track. Starting at #18
// downweights the longer baseline of #3 and fails the joint support test.
static void DepthMerge() {
  const std::string tail=" normal=-1,0,0 radius=.01 sigma=.01 rms=.3 confidence=";
  const std::string history=" absence=0 hits=6 misses=1 last=99 refit=99 dirty=0 first=90";
  const std::vector<std::string> records{
    "D light_map count=2 next=19",
    "D light_source id=3 p=1.498964,.648268,.777649"+tail+".65"+history,
    "D light_ray id=3 t=90 o=.162504,.0895344,-.0728037 d=.7964286,.3345433,.5037682 radius=.004865",
    "D light_ray id=3 t=91 o=.0850565,.0915975,-.0563913 d=.8182163,.3191668,.4781784 radius=.0042132",
    "D light_ray id=3 t=92 o=.0349647,.0892854,-.0471588 d=.8272132,.3143532,.4657257 radius=.0024325",
    "D light_ray id=3 t=93 o=-.0010203,.0900309,-.0458254 d=.8324314,.3093602,.4597327 radius=.0034401",
    "D light_ray id=3 t=94 o=-.0387299,.0929647,-.0518656 d=.8367745,.300057,.4580112 radius=.0064358",
    "D light_ray id=3 t=95 o=.5075482,.055645,.0244516 d=.7252463,.4238653,.5425458 radius=.0064285",
    "D light_source id=18 p=1.242767,.434451,.789212"+tail+".81"+history,
    "D light_ray id=18 t=94 o=-.065093,-.8378299,.8725588 d=.7156865,.696956,-.0452236 radius=.0064358",
    "D light_ray id=18 t=95 o=-.2226905,-.9111124,.7568469 d=.7368229,.6756599,.0239958 radius=.0059584",
    "D light_ray id=18 t=96 o=-.235445,-.9362436,.7258068 d=.7288686,.6838599,.0329586 radius=.004865",
    "D light_ray id=18 t=97 o=-.2276611,-.8554967,.8003767 d=.7517294,.6594711,-.0008864 radius=.004865",
    "D light_ray id=18 t=98 o=-.0664667,-.8678073,.8136135 d=.7082992,.7058143,-.0117627 radius=.004865",
    "D light_ray id=18 t=99 o=-.0284363,-.8549257,.8629905 d=.7023174,.7106444,-.0416505 radius=.004865"};
  SyncConfig cfg;
  cfg.dir="build/tests/map";
  Sync sync(cfg,[](auto){});
  assert(sync.RestoreStart(records)==(int)records.size());
  for (bool separate : {false,true}) {
    LightMap map=sync.Scene();
    if (separate) {
      map.lights[0].distinct.insert(18);
      map.lights[1].distinct.insert(3);
    }
    map.Observe({100,2,{},{},true});
    assert(map.lights.size()==(separate ? 2 : 1));
    if (!separate) {
      assert(map.Find(3)->hits==12 && map.Find(3)->misses==2);
      assert(norm(map.Find(3)->p-sync.Scene().Find(3)->p)<.1);
    }
  }
  std::ofstream file("build/tests/map/depth.txt");
  for (auto &s : records) file << "100000000000 " << s << '\n';
  // The discarded depth is over 15 cm away, but the merged source fits
  // the saved pose. Keep the pose and transfer both references to #3.
  const std::vector<std::string> layout{
    "D light_source id=1 p=-1,0,2"+tail+".8"+history,
    "D light_station serial=A id=1 p=-1,0,2 axis=-1,0,0",
    "D light_station serial=B id=18 p=1.48,.65,.78 axis=-1,0,0",
    "D light_fit score=.3 a=1 b=18 yaw=0 offset=0,0,0"};
  assert(sync.RestoreStart(layout)==(int)layout.size());
  for (auto &s : layout) file << "100000000000 " << s << '\n';
  for (bool facing : {true,false}) {
    LightMap map=sync.Scene();
    if (!facing) map.best.layout.at("B").axis={1,0,0};
    auto stations=map.best.layout;
    map.Observe({100,2,{},{},true});
    assert(map.best.b==3 && map.best.ids.at("B")==3);
    // Isolate retention: fresh proposals must fall below the score floor.
    for (auto &l : map.lights) l.hitScore=.01;
    map.Match(stations);
    if (facing) assert(map.best.b==3 && map.best.ids.at("B")==3);
    else assert(!map.best.score);
  }
}

int main() {
  Reconstruct();
  ManualHandoff();
  TrackingSpaceReset();
  SyncConfig cfg;
  cfg.dir = "build/tests/map";
  std::filesystem::create_directories(cfg.dir);
  StationScores();
  DepthMerge();
  ColdStart();
  auto log = [](const std::string &) {};
  Sync sync(cfg, log);
  sync.ForceRecalibrate();
  std::map<std::string, std::pair<V3, M3>> raw{{"A", {{-1, 0, 2}, {}}}, {"B", {{1, 0, 2}, {}}}};
  sync.SetStationsRaw(raw);
  std::vector<std::string> start{"D light_map count=2 next=4",
                                 "D light_source id=1 p=-1,0,2 normal=0,0,-1 radius=.02 sigma=.01 rms=.1 confidence=.9 "
                                  "absence=0 hits=100 misses=1 last=99 refit=99 dirty=0 hit_score=80",
                                 "D light_ray id=1 t=99 o=0,0,0 d=-.4472135955,0,.894427191 radius=.01",
                                 "D light_view id=1 cam=2 bearing=0,0,1 offset=0,0,0 margin=.1",
                                 "D light_distinct id=1 other=3",
                                 "D light_source id=3 p=1,0,2 normal=0,0,-1 radius=.02 sigma=.01 rms=.1 confidence=.9 "
                                  "absence=0 hits=100 misses=1 last=99 refit=99 dirty=0 hit_score=80",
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
  // The pins follow the fitted stations, not the individual source. A 1 cm
  // change stays under the movement margin. At 6 cm the refit now beats
  // the rescored incumbent, moving both stations by the midpoint shift.
  auto checkDrift = [&](double dy, double expected) {
    auto moved = records;
    for (auto &r : moved) {
      if (r.find("D light_source id=1 ") != 0) continue;
      auto pos = r.find(" p=-1,0,2 ");
      assert(pos != std::string::npos);
      r.replace(pos, 10, " p=-1," + std::to_string(dy) + ",2 ");
    }
    Sync follow(cfg, log);
    follow.RestoreStart(moved);
    follow.Tick(100);
    assert(std::abs(follow.Scene().best.pose.offset.y-expected)<1e-9);
    assert(follow.GetCal().active && std::abs(follow.GetStatus(100).x[2]-expected)<1e-9);
  };
  checkDrift(.01,0);
  checkDrift(.06,.03);
  Sync replay(cfg, log);
  replay.RestoreStart(records);
  const auto &m = replay.Scene();
  assert(m.lights.size() == 2 && m.nextId == 4 && m.best.ids.at("B") == 3);
  assert(m.Find(1)->Quality() == 80./101);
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
