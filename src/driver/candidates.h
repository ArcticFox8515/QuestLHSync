// Per-camera spot confidence. Saturation elsewhere never disqualifies a compact dim dot.
#pragma once
#include <algorithm>
#include <deque>
#include <functional>
#include <map>
#include <vector>
#include "mathx.h"

class CandidateTracker {
 public:
  struct Dot { V3 direction; int pixels, peak; bool valid; };
  std::vector<double> Update(int camera, double t, const std::vector<Dot> &dots,
                             const std::function<bool(V3)> &visible) {
    auto &tracks = tracks_[camera];
    tracks.erase(std::remove_if(tracks.begin(), tracks.end(), [&](const Track &x) { return t - x.last > 2 || t < x.last; }), tracks.end());
    std::vector<int> match(dots.size(), -1);
    std::vector<bool> taken(tracks.size(), false);
    for (size_t n = 0; n < dots.size(); n++) {
      if (!dots[n].valid) continue;
      double best = std::cos(2.0 / kDeg);
      for (size_t k = 0; k < tracks.size(); k++) {
        double c = dot(tracks[k].direction, dots[n].direction);
        if (!taken[k] && c > best) { best = c; match[n] = (int)k; }
      }
      if (match[n] >= 0) taken[match[n]] = true;
    }
    for (size_t k = 0; k < tracks.size(); k++) {
      auto &x = tracks[k];
      while (!x.history.empty() && x.history.front().first < t - 2) x.history.pop_front();
      if (taken[k] || visible(x.direction)) x.history.push_back({t, taken[k]});
    }
    std::vector<double> confidence(dots.size(), 0);
    for (size_t n = 0; n < dots.size(); n++) {
      if (!dots[n].valid) continue;
      if (match[n] < 0) { match[n] = (int)tracks.size(); tracks.push_back({dots[n].direction, t, {{t, true}}}); }
      auto &x = tracks[match[n]];
      x.direction = dots[n].direction; x.last = t;
      double compact = std::min(1.0, 64.0 / std::max(1, dots[n].pixels));
      double contrast = .6 + .4 * std::clamp((dots[n].peak - 64) / 64.0, 0.0, 1.0);
      size_t seen = 0;
      for (const auto &h : x.history) seen += h.second;
      // A rotor flash need not blink on every short exposure. Wait for enough visible opportunities before
      // suppressing a nearly continuous source; frames outside the camera's field of view are not misses.
      bool steady = x.history.size() >= 18 && x.history.back().first - x.history.front().first >= .5 &&
                    seen >= .94 * x.history.size();
      confidence[n] = compact * contrast * (steady ? .08 : 1.0);
    }
    return confidence;
  }
  void Clear() { tracks_.clear(); }

 private:
  struct Track { V3 direction; double last; std::deque<std::pair<double, bool>> history; };
  std::map<int, std::vector<Track>> tracks_;
};
