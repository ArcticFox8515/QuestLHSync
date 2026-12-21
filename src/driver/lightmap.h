// Incremental headset-space reconstruction. Only Match reads the Lighthouse layout.
#pragma once
#include "mathx.h"
#include <algorithm>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

class LightMap {
 public:
  struct Ray {
    V3 o, d;
    double radius, margin;
    bool clipped;
    double time = 0;
    uint64_t frame = 0;
    int owner = 0;
    std::set<int> separate;
  };
  using Sample = std::shared_ptr<Ray>;
  using Samples = std::vector<Sample>;
  struct Exposure {
    double time;
    int cam;
    V3 head;
    M3 rotation;
    bool valid;
    Samples rays;
  };
  struct Fit {
    V3 p, normal;
    double radius = 0, sigma = 0, rms = 0, confidence = 0;
    Samples samples;
  };
  struct View {
    V3 bearing, offset;
    double margin;
  };
  struct Light : Fit {
    int id = 0, hits = 0, misses = 0;
    double first = 0, last = 0, refit = 0, hitScore = 0;
    // Only actual sightings advance the span, even after the first ray ages out.
    bool Confirmed() const { return last - first >= 5; }
    bool dirty = false;
    uint64_t frame = 0;
    std::map<int, View> views;
    std::set<int> distinct;
    // Average over the light's lifetime in expected camera exposures. A hit
    // contributes its fit confidence at that time; an expected miss adds zero.
    // Replacing rays in Fit cannot remove or reweight previous observations.
    double Quality() const { return hits ? hitScore / (double(hits) + misses) : confidence; }
  };
  struct Station {
    V3 p, axis;
  };
  using Layout = std::map<std::string, Station>;
  struct Pose {
    double yaw = 0;
    V3 offset;
    V3 Apply(V3 p) const { return Ry(yaw) * p + offset; }
  };
  struct Mapping {
    Pose pose;
    Layout layout;
    std::map<std::string, int> ids;
    double score = 0;
    int a = 0, b = 0;
  } best;
  std::vector<Light> lights;
  std::deque<Ray> recent;
  int nextId = 1;
  unsigned generation = 0;  // changes only when the entire tracking space is rebuilt
  const Light *Find(int id) const {
    for (const auto &l : lights)
      if (l.id == id) return &l;
    return nullptr;
  }
  // Return the source identity and the fitted station position together.
  // A projected station without an assigned source cannot anchor an offset.
  int MatchedStation(const std::string &serial, V3 &position) const {
    auto it = best.ids.find(serial);
    auto station = best.layout.find(serial);
    if (!best.score || it == best.ids.end() || station == best.layout.end() || !Find(it->second)) return 0;
    position = best.pose.Apply(station->second.p);
    return it->second;
  }
  void ResetTracking() {
    // A new reconstruction must never reuse an existing manual anchor's ID.
    int next = nextId;
    unsigned nextGeneration = generation + 1;
    *this = LightMap{};
    nextId = next;
    generation = nextGeneration;
  }

 private:
  static constexpr double deg = 1 / kDeg, noise = .25 * deg;
  static constexpr double minDiscoveryDistance = 1.0;  // metres from the headset
  Samples pool;
  uint32_t seed = 42, cursor = 0;
  uint64_t frame = 0;
  double nextMerge = 0;
  V3 head;
  static double Sq(double x) { return x * x; }
  static V3 Unit(V3 x) { return x * (1 / std::max(1e-12, norm(x))); }
  static double Error(V3 p, const Ray &r) {
    V3 v = p - r.o;
    double t = dot(v, r.d);
    return t > .15 ? std::max(0., 1 - t * t / dot(v, v)) : INFINITY;
  }
  static double Gate(const Ray &r) { return Sq(std::min(2.5 * deg, .75 * deg + .5 * r.radius)); }
  static double Association(const Fit &l, const Ray &r) {
    double e = Error(l.p, r);
    if (!std::isfinite(e)) return INFINITY;
    double extent = std::asin(std::min(1., l.radius / norm(l.p - r.o))) + r.radius;
    double limit = Sq(std::sin(std::min(kPi / 2, extent)));
    return e <= limit ? e / std::max(limit, 1e-12) : 1 + e;
  }
  // Solve sum w(I-dd')p = sum w(I-dd')o. The first trial pass lets a
  // longer baseline correct depth before applying the robust angular weights.
  static bool Solve(const Samples &samples, V3 &p, double &sigma, bool trial = false) {
    for (int pass = 0; pass < (trial ? 2 : 3); ++pass) {
      V3 a, b, c, rhs;
      for (const auto &q : samples) {
        V3 d = q->d, v = p - q->o;
        double w = 1 / (dot(v, v) * (trial && !pass ? 1 : 1 + Error(p, *q) / Sq(.35 * deg)));
        a += (V3{1, 0, 0} - d * d.x) * w;
        b += (V3{0, 1, 0} - d * d.y) * w;
        c += (V3{0, 0, 1} - d * d.z) * w;
        rhs += (q->o - d * dot(q->o, d)) * w;
      }
      V3 u = cross(b, c), v = cross(c, a), w = cross(a, b);
      double det = dot(a, u);
      if (!(det > 1e-12)) return false;
      p = V3{dot(rhs, u), dot(rhs, v), dot(rhs, w)} * (1 / det);
      sigma = noise * std::sqrt((u.x + v.y + w.z) / det);
    }
    return true;
  }
  static bool Estimate(const Samples &samples, V3 p, Fit &out) {
    Fit f;
    if (!Solve(samples, p, f.sigma) || !(f.sigma < .25)) return false;
    f.p = p;
    std::vector<double> radii;
    double sum = 0;
    for (const auto &r : samples) {
      double e = Error(p, *r);
      if (e >= Gate(*r)) continue;
      f.samples.push_back(r);
      f.normal = f.normal - r->d;
      radii.push_back(norm(p - r->o) * r->radius);
      sum += e;
    }
    double n = (double)radii.size();
    if (n < 6 || n < samples.size() * .65) return false;
    std::sort(radii.begin(), radii.end());
    f.radius = radii[radii.size() / 2];
    f.normal = Unit(f.normal);
    f.rms = std::sqrt(sum / n) * kDeg;
    f.confidence = std::min(1., std::sqrt(n / 24)) / (1 + f.sigma / .15 + Sq(f.rms / .7));
    out = std::move(f);
    return true;
  }
  static int Nearby(const Samples &list, const Ray &r) {
    for (int i = (int)list.size() - 1; i >= 0; --i) {
      V3 v = list[i]->o - r.o;
      if (dot(v, v) < Sq(.035) && dot(list[i]->d, r.d) > .9998) return i;
    }
    return -1;
  }
  static void Trim(Samples &s) {
    std::stable_sort(s.begin(), s.end(), [](const Sample &a, const Sample &b) { return a->time < b->time; });
    if (s.size() > 128) s.erase(s.begin(), s.end() - 128);
  }
  static bool Common(const Fit &a, const Fit &b, Fit &out) {
    if (norm(a.p - b.p) > .35) return false;
    Samples s = a.samples;
    for (auto &r : b.samples)
      if (Nearby(s, *r) < 0) s.push_back(r);
    // Residual weighting can suppress the rays that correct a bad depth.
    // Retry from the other track, with the same support required from each.
    auto explainsBoth = [&](V3 seed) {
      if (!Estimate(s, seed, out)) return false;
      for (auto f : {&a, &b}) {
        int n = 0;
        for (auto &r : f->samples) n += Association(out, *r) <= 1 || Error(out.p, *r) < Gate(*r);
        if (n < .8 * f->samples.size()) return false;
      }
      return true;
    };
    bool preferA = a.confidence > b.confidence;
    if (!explainsBoth(preferA ? a.p : b.p) && !explainsBoth(preferA ? b.p : a.p)) return false;
    Trim(out.samples);
    return true;
  }
  // Partition shared evidence atomically: a failed split cannot damage a track.
  Light *Discover(const Sample &r) {
    if (pool.size() < 5 || lights.size() >= 128) return nullptr;
    seed = seed * 1664525u + 1013904223u;
    size_t start = (size_t)((uint64_t(seed) * pool.size()) >> 32);
    Fit bestFit;
    double score = 4;
    int tried = 0;
    for (size_t i = 0; i < pool.size() && tried < 12; ++i) {
      const Ray &q = *pool[(start + i) % pool.size()];
      double c = dot(r->d, q.d), sin2 = 1 - c * c;
      if (sin2 < .0027) continue;
      V3 v = q.o - r->o;
      double b = dot(v, q.d), t = (dot(v, r->d) - b * c) / sin2, u = t * c - b;
      if (t < .25 || u < .25 || t > 12 || u > 12) continue;
      V3 p = r->o + r->d * t;
      if (Error(p, q) > Sq(1.2 * deg)) continue;
      ++tried;
      Samples s{r};
      for (auto &x : pool)
        if (Error(p, *x) < Sq(.85 * deg)) s.push_back(x);
      Fit f;
      if (s.size() <= score || s.size() < 6 || !Estimate(s, p, f) || Error(f.p, *r) > Sq(.85 * deg) ||
          norm(f.p - head) < minDiscoveryDistance)
        continue;
      double value = f.samples.size() / (1 + f.rms);
      if (value > score) {
        bestFit = std::move(f);
        score = value;
      }
    }
    int novel = 0;
    Samples won;
    for (auto &q : bestFit.samples) {
      if (novel < 4 && std::none_of(
                           lights.begin(), lights.end(),
                           [&](const Light &l) {
                             return Error(l.p, *q) < Gate(*q) || (!q->separate.count(l.id) && Association(l, *q) <= 1);
                           }))
        ++novel;
      auto owner = Find(q->owner);
      if (!owner || (q->frame != frame && Association(bestFit, *q) < Association(*owner, *q))) won.push_back(q);
    }
    if (novel < 4 || won.size() < 6) return nullptr;
    Trim(won);
    Light candidate;
    if (!Estimate(won, bestFit.p, candidate) || norm(candidate.p - head) < minDiscoveryDistance) return nullptr;
    std::set<Sample> taken(candidate.samples.begin(), candidate.samples.end());
    if (!taken.count(r)) return nullptr;
    std::map<Light *, Fit> changes;
    for (auto &l : lights) {
      if (norm(l.p - candidate.p) < .05 + std::min(.15, l.sigma + candidate.sigma)) return nullptr;
      if (std::none_of(taken.begin(), taken.end(), [&](const Sample &q) { return q->owner == l.id; })) continue;
      Samples rest;
      for (auto &q : l.samples)
        if (!taken.count(q)) rest.push_back(q);
      Fit joint;
      const Fit *result = &l;
      if (rest.size() != l.samples.size()) {
        if (!Estimate(rest, l.p, changes[&l])) return nullptr;
        result = &changes[&l];
      }
      if (l.frame != frame && Common(*result, candidate, joint)) return nullptr;
    }
    for (auto &[l, f] : changes) {
      static_cast<Fit &>(*l) = std::move(f);
      l->dirty = false;
      l->refit = r->time;
    }
    candidate.id = nextId++;
    candidate.first = candidate.samples.front()->time;  // Trim sorted the inliers
    candidate.refit = r->time;
    for (auto &q : taken) q->owner = candidate.id;
    lights.push_back(std::move(candidate));
    return &lights.back();
  }
  static bool TryRay(Light &l, const Sample &r) {
    Samples s = l.samples;
    s.push_back(r);
    V3 p = l.p;
    double sigma, change = 0;
    if (!Solve(s, p, sigma, true) || Error(p, *r) > Gate(*r)) return false;
    for (auto &q : l.samples) {
      double before = Error(l.p, *q), after = Error(p, *q);
      if (!std::isfinite(after) || after > std::max(Gate(*q), before) + Sq(.4 * deg)) return false;
      change += after - before;
    }
    if (change > l.samples.size() * Sq(noise)) return false;
    int old = Nearby(l.samples, *r);
    if (old >= 0 && Error(p, *r) >= Error(p, *s[old])) return true;
    if (old >= 0) s.erase(s.begin() + old);
    if (s.size() > 128) s.erase(s.begin());
    l.samples = std::move(s);
    l.p = p;
    l.dirty = true;
    return true;
  }
  void Remove(size_t i, int successor = 0) {
    const Light &old = lights[i];
    for (auto &l : lights)
      if (l.distinct.erase(old.id) && successor) l.distinct.insert(successor);
    // A depth correction can exceed the proximity limit for an unrelated
    // replacement. Carry the known successor through normal pose validation.
    bool available = successor && std::none_of(best.ids.begin(), best.ids.end(),
                                               [&](const auto &kv) { return kv.second == successor; });
    for (auto &[key, id] : best.ids)
      if (id == old.id) {
        if (!available) retired[id] = {old.p, old.normal};
        else {
          if (best.a == id) best.a = successor;
          if (best.b == id) best.b = successor;
          id = successor;
        }
      }
    lights.erase(lights.begin() + i);
  }
  std::map<int, Station> retired;
  void Merge() {
    for (size_t i = lights.size(); i-- > 0;)
      for (size_t j = 0; j < i; ++j) {
        auto &a = lights[j], &b = lights[i];
        Fit f;
        if (a.distinct.count(b.id) || !Common(a, b, f)) continue;
        static_cast<Fit &>(a) = std::move(f);
        for (auto &q : pool) {
          if (q->owner == b.id) q->owner = a.id;
          if (q->separate.erase(b.id)) q->separate.insert(a.id);
        }
        a.first = std::min(a.first, b.first);
        a.last = std::max(a.last, b.last);
        a.hitScore += b.hitScore;
        a.hits += b.hits;
        a.misses += b.misses;
        a.views.insert(b.views.begin(), b.views.end());
        a.distinct.insert(b.distinct.begin(), b.distinct.end());
        Remove(i, a.id);
        break;
      }
  }

 public:
  void Observe(const Exposure &e) {
    if (frame && norm(e.head - head) > .5) ResetTracking();
    ++frame;
    head = e.head;
    if (e.time >= nextMerge) {
      Merge();
      nextMerge = e.time + 1;
    }
    pool.erase(pool.begin(), std::find_if(pool.begin(), pool.end(), [&](auto &r) { return e.time - r->time <= 45; }));
    std::set<int> hits;
    auto hit = [&](Light &l, const Sample &r) {
      ++l.hits;
      l.last = l.hits == 1 ? e.time : std::max(l.last, e.time);
      l.frame = frame;
      if (l.dirty && e.time - l.refit > .1) {
        Estimate(l.samples, l.p, l);
        l.dirty = false;
        l.refit = e.time;
      }
      l.hitScore += l.confidence;
      hits.insert(l.id);
      r->owner = l.id;
      l.views[e.cam] = {T(e.rotation) * r->d, T(e.rotation) * (r->o - head), r->margin};
    };
    struct Pair {
      Light *l;
      Sample r;
      double score;
    };
    std::vector<Pair> pairs;
    for (auto &r : e.rays) {
      r->frame = frame;
      r->time = e.time;
      for (auto &l : lights) {
        double score = Association(l, *r);
        if (std::isfinite(score)) pairs.push_back({&l, r, score});
      }
    }
    std::stable_sort(pairs.begin(), pairs.end(), [](auto &a, auto &b) { return a.score < b.score; });
    std::set<Ray *> tried;
    for (const auto &[l, r, score] : pairs) {
      if (hits.count(l->id) || !tried.insert(r.get()).second) continue;
      bool refined = !r->clipped && TryRay(*l, r);
      if (score <= 1 || refined || (r->clipped && Error(l->p, *r) < Gate(*r))) hit(*l, r);
    }
    for (auto &r : e.rays) {
      if (!r->clipped && Nearby(pool, *r) < 0) {
        if (!r->owner) {
          r->separate = hits;
          if (auto l = Discover(r)) hit(*l, r);
        }
        pool.push_back(r);
        if (pool.size() > 1024) pool.erase(pool.begin());
      }
      recent.push_back(*r);
      if (recent.size() > 64) recent.pop_front();
    }
    for (size_t i = lights.size(); i-- > 0;) {
      auto &l = lights[i];
      if (hits.count(l.id)) {
        for (int id : hits)
          if (id != l.id) l.distinct.insert(id);
        continue;
      }
      if (!e.valid) continue;
      bool lost = std::any_of(e.rays.begin(), e.rays.end(), [&](auto &r) {
        return r->owner && !l.distinct.count(r->owner) && (Association(l, *r) <= 1 || Error(l.p, *r) < Gate(*r));
      });
      if (!lost) {
        if (!l.views.count(e.cam)) continue;
        auto &v = l.views.at(e.cam);
        if (dot(Unit(T(e.rotation) * (l.p - head) - v.offset), v.bearing) < std::cos(v.margin)) continue;
      }
      ++l.misses;
    }
  }

 private:
  // W = I - 8/9 nn': depth error costs a third as much as lateral error.
  static V3 Weighted(V3 v, V3 n) { return v - n * (8. / 9 * dot(v, n)); }
  static double Distance(V3 p, const Light &l) {
    V3 v = p - l.p;
    return dot(v, Weighted(v, l.normal));
  }
  static double Support(const Pose &pose, const Station &s, const Light &l) {
    double facing = dot(Ry(pose.yaw) * s.axis, l.normal), d = Distance(pose.Apply(s.p), l);
    if (facing <= 0 || d > Sq(.2)) return 0;
    // Half support at 12 cm across the axis or 36 cm along it.
    return std::sqrt(facing) * l.Quality() / (1 + d / Sq(.12));
  }
  static double Score(double sum, size_t matched, size_t total) {
    return sum / total * Sq(double(matched) / total);
  }
  struct Assignment {
    const Layout::value_type *station;
    const Light *light;
    double score = 0;
  };
  static bool Refine(Pose &pose, const std::vector<Assignment> &matches) {
    for (int pass = 0; pass < 4; ++pass) {
      double rows[4][5] = {};
      for (auto &m : matches) {
        V3 q = Ry(pose.yaw) * m.station->second.p, n = m.light->normal;
        V3 jac[5] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {q.z, 0, -q.x}, m.light->p - (q + pose.offset)};
        double w = m.light->Quality();
        for (int i = 0; i < 4; ++i)
          for (int j = 0; j < 5; ++j) rows[i][j] += w * dot(jac[i], Weighted(jac[j], n));
      }
      for (int i = 0; i < 4; ++i) {
        double pivot = rows[i][i];
        if (!(pivot > 1e-10)) return false;
        for (int j = i + 1; j <= 4; ++j) rows[i][j] /= pivot;
        for (int k = 0; k < 4; ++k)
          if (k != i)
            for (int j = i + 1; j <= 4; ++j) rows[k][j] -= rows[k][i] * rows[i][j];
      }
      pose.offset += V3{rows[0][4], rows[1][4], rows[2][4]};
      pose.yaw += rows[3][4];
      if (std::abs(rows[3][4]) < 1e-6) break;
    }
    return true;
  }
  void Evaluate(const Layout &layout, const Light &a, const Light &b) {
    V3 d = b.p - a.p;
    double h = std::hypot(d.x, d.z);
    if (h < .05) return;
    for (auto &s : layout)
      for (auto &t : layout) {
        V3 v = t.second.p - s.second.p;
        double length = std::hypot(v.x, v.z);
        if (length < .05 || std::hypot(h - length, d.y - v.y) > .8) continue;
        Pose pose;
        pose.yaw = std::atan2(v.z, v.x) - std::atan2(d.z, d.x);
        pose.offset = (a.p + b.p - Ry(pose.yaw) * (s.second.p + t.second.p)) * .5;
        std::vector<Assignment> matches{{&s, &a}, {&t, &b}}, options;
        if (!Refine(pose, matches)) continue;
        for (auto &st : layout)
          if (&st != &s && &st != &t)
            for (auto &l : lights)
              if (l.Confirmed() && &l != &a && &l != &b) {
                double score = Support(pose, st.second, l);
                if (score >= .08) options.push_back({&st, &l, score});
              }
        std::stable_sort(options.begin(), options.end(), [](auto &x, auto &y) { return x.score > y.score; });
        for (auto &o : options)
          if (std::none_of(matches.begin(), matches.end(),
                           [&](auto &m) { return m.station == o.station || m.light == o.light; }))
            matches.push_back(o);
        if (matches.size() > 2 && !Refine(pose, matches)) continue;
        double sum = 0;
        for (auto &m : matches) {
          double support = Support(pose, m.station->second, *m.light);
          if (!(support > 0)) {
            sum = 0;
            break;
          }
          sum += support;
        }
        double score = Score(sum, matches.size(), layout.size());
        if (score < .1 || score <= best.score) continue;
        if (matches.size() <= best.ids.size() && std::all_of(best.ids.begin(), best.ids.end(), [&](auto &kv) {
              auto l = Find(kv.second);
              return l && l->hits >= 50;
            })) {
          double step = 0;
          for (auto &[key, st] : layout)
            step = std::max(step, norm(pose.Apply(st.p) - best.pose.Apply(best.layout.at(key).p)));
          if (score < best.score * (1 + std::min(.1, step))) continue;
        }
        best = {pose, layout, {}, score, a.id, b.id};
        for (auto &m : matches) best.ids[m.station->first] = m.light->id;
      }
  }
  bool Retain() {
    if (best.ids.empty()) return false;
    // Compare challengers with current evidence for the saved pose, including
    // any transferred IDs. Rescoring alone does not move the layout.
    double sum = 0;
    std::set<int> used;
    for (auto &[key, id] : best.ids) used.insert(id);
    for (auto &[key, id] : best.ids) {
      auto &s = best.layout.at(key);
      if (auto l = Find(id)) {
        if (!l->Confirmed()) return false;
        // Retention depends on geometry even if confidence decays to numerical zero.
        if (dot(Ry(best.pose.yaw) * s.axis, l->normal) <= 0 || Distance(best.pose.Apply(s.p), *l) > Sq(.2)) return false;
        sum += Support(best.pose, s, *l);
        continue;
      }
      if (!retired.count(id)) return false;
      auto &last = retired.at(id);
      double value = .08;
      int replacement = 0;
      for (auto &l : lights) {
        if (!l.Confirmed() || used.count(l.id) || norm(l.p - last.p) > .15 || dot(l.normal, last.axis) < .8) continue;
        double score = Support(best.pose, s, l);
        if (score > value) {
          value = score;
          replacement = l.id;
        }
      }
      if (!replacement) return false;
      sum += value;
      if (best.a == id) best.a = replacement;
      if (best.b == id) best.b = replacement;
      id = replacement;
      used.insert(id);
    }
    best.score = Score(sum, best.ids.size(), best.layout.size());
    return true;
  }

 public:
  void Match(const Layout &layout) {
    if (best.score && (best.layout.size() != layout.size() || std::any_of(layout.begin(), layout.end(), [&](auto &kv) {
                         auto old = best.layout.find(kv.first);
                         return old == best.layout.end() || norm(old->second.p - kv.second.p) > .1 ||
                                dot(old->second.axis, kv.second.axis) < std::cos(10 * deg);
                       }))) {
      auto a = Find(best.a), b = Find(best.b);
      best = {};
      if (a && b && a->Confirmed() && b->Confirmed()) Evaluate(layout, *a, *b);
    }
    if (!Retain()) best = {};
    retired.clear();
    if (layout.size() < 2) return;
    // Discovery and snapshot restore cap the map at 128 tracks. Don't spend
    // any of the four pair evaluations on provisional tracks.
    const Light *confirmed[128];
    int n = 0;
    for (auto &l : lights) if (l.Confirmed()) confirmed[n++] = &l;
    int count = n * (n - 1) / 2;
    for (int k = 0; k < std::min(count, 4); ++k) {
      int j = cursor++ % count, i = int((1 + std::sqrt(1 + 8. * j)) / 2);
      Evaluate(layout, *confirmed[j - i * (i - 1) / 2], *confirmed[i]);
    }
  }
};
