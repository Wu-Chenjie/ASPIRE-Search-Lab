#pragma once
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <optional>
#include <string>
#include <vector>
#include <Eigen/Core>

// Select a short observation leg toward a frontier RACER already chose. Only
// live frontier samples and measured occupancy are inputs. This is a proposal:
// native trajectory generation and both independent authorizers are mandatory.
namespace aspire_steps {
using V = Eigen::Vector3d;
inline bool enabled() {
  const char* p=std::getenv("ASPIRE_FRONTIER_STEPS");
  return p && std::string(p)=="1";
}

// A stream of rejected staged views must leave opportunities to retrace a
// previously authorized root. Recheck eligibility on the current map.
template<class Eligible>
std::optional<V> recoveryRetreat(const std::vector<V>& roots, int attempts, Eligible eligible) {
  if (attempts % 2 == 0) return std::nullopt;
  const auto it = std::find_if(roots.rbegin(), roots.rend(), eligible);
  if (it == roots.rend()) return std::nullopt;
  return *it;
}

template<class Visit>
bool segmentBoxes(const V& start, const V& end, double res, Visit visit) {
  const V delta = end - start;
  const int count = std::max(1, static_cast<int>(std::ceil(delta.norm() / (.5 * res))));
  for (int i = 0; i < count; ++i) {
    const V a = start + delta * (double(i) / count);
    const V b = start + delta * (double(i + 1) / count);
    if (!visit(a.cwiseMin(b), a.cwiseMax(b))) return false;
  }
  return true;
}

template<class Map, class Check>
bool voxelBox(Map& map, const V& low, const V& high, Check check) {
  Eigen::Vector3i lo, hi;
  map.posToIndex(low.array() - 1e-8, lo);
  map.posToIndex(high.array() + 1e-8, hi);
  for (int x = lo.x(); x <= hi.x(); ++x)
    for (int y = lo.y(); y <= hi.y(); ++y)
      for (int z = lo.z(); z <= hi.z(); ++z)
        if (!check(Eigen::Vector3i(x, y, z))) return false;
  return true;
}

// Distance between an axis-aligned voxel box and the body ellipsoid.
// Match execution_safety._ellipsoid_distance in the radial/vertical plane.
inline double bodyGap(const V& delta, double xy) {
  constexpr double z = .30;
  const double r = std::hypot(delta.x(), delta.y()), h = delta.z();
  const double a2 = xy*xy, b2 = z*z;
  if (r*r/a2 + h*h/b2 <= 1.) return 0.;
  double t = std::max({xy*r-a2, z*h-b2, 0.});
  for (int i=0; i<10; ++i) {
    const double a = a2+t, b = b2+t;
    const double fa = a2*r*r/(a*a), fb = b2*h*h/(b*b);
    const double step = (fa+fb-1.)/(2.*(fa/a+fb/b));
    t = std::max(0., t+step);
    if (std::abs(step) <= 1e-12) break;
  }
  return std::hypot(r-a2*r/(a2+t), h-b2*h/(b2+t));
}

// Ranking only. The gateway uses an additional measured map and the
// executor checks a newer map. A lower rank never removes a candidate.
template<class Map>
bool preferredStop(Map& map, const V& p, double xy) {
  const double res = map.getResolution(), half = res*.5;
  const double margin = std::min(.55, .25+half);
  Eigen::Vector3i center, lo, hi;
  map.posToIndex(p, center);
  if (map.getInflateOccupancy(center) != 0) return false;
  map.posToIndex(p.array()-margin, lo);
  map.posToIndex(p.array()+margin, hi);
  const V reach(xy+.55, xy+.55, .30+.55);
  return voxelBox(map, p-reach, p+reach, [&](const Eigen::Vector3i& idx) {
    const int state = map.getOccupancy(idx);
    if (state == Map::FREE) return true;
    if ((idx.array() >= lo.array()).all() && (idx.array() <= hi.array()).all()) return false;
    const double band = state == Map::OCCUPIED ? .55 : margin-1e-4;
    V point;
    map.indexToPos(idx, point);
    const V gap = ((point-p).cwiseAbs().array()-half).max(0.);
    if (gap.squaredNorm() >= (xy+band)*(xy+band)) return true;
    return bodyGap(gap,xy) >= band;
  });
}

// Promote at most one member of RACER's original high-visibility set
// before computing any cached tour edges. Keep the other views in order.
template<class Map, class View>
void preferView(Map& map, std::vector<View>& views, double xy, double decay) {
  const int cutoff = views.front().visib_num_*decay;
  for (auto it=views.begin(); it!=views.end() && it->visib_num_>cutoff; ++it) {
    if (preferredStop(map,it->pos_,xy)) {
      std::rotate(views.begin(),it,it+1);
      break;
    }
  }
}

// Cheap proposal screen on the native map. Authorization still checks the
// actual trajectory and stopping reserve against both live maps.
template<class Map>
bool measuredLeg(Map& map, const V& start, const V& end, const V& radii, double res) {
  return segmentBoxes(start, end, res, [&](const V& a, const V& b) {
    const V low = a.array() - .10;
    const V high = b.array() + .10;
    if (!map.isInBox(low) || !map.isInBox(high)) return false;
    return voxelBox(map, low - radii, high + radii, [&](const Eigen::Vector3i& idx) {
      V center;
      map.indexToPos(idx, center);
      const V gap = (low - center).cwiseMax(center - high).array() - .5 * res;
      const V outside = gap.cwiseMax(0.);
      if (outside.isZero(1e-8) && map.getInflateOccupancy(idx) != 0) return false;
      return outside.cwiseQuotient(radii).squaredNorm() >= 1. || map.getOccupancy(idx) == Map::FREE;
    });
  });
}

template<class Map>
bool liveFrontier(Map& map, const V& cell) {
  Eigen::Vector3i idx;
  map.posToIndex(cell, idx);
  if (map.getOccupancy(idx) != Map::FREE) return false;
  for (int axis = 0; axis < 3; ++axis) {
    const Eigen::Vector3i offset = Eigen::Vector3i::Unit(axis);
    const Eigen::Vector3i before = idx - offset, after = idx + offset;
    if (map.getOccupancy(before) == Map::UNKNOWN || map.getOccupancy(after) == Map::UNKNOWN)
      return true;
  }
  return false;
}

enum class Source { None, Native, Staged };
struct Observation {
  V point;
  double yaw;
  int visible = 0;
  Source source = Source::None;
};

inline constexpr double min_observation_leg = .6;
inline constexpr double max_observation_leg = 1.6;

class ReplacementHistory {
public:
  bool accept(const V& root, const V& goal, double resolution) {
    if (last_ && (goal - last_->goal).norm() <= resolution &&
        (root - last_->root).norm() < min_observation_leg) return false;
    last_ = Leg{root, goal};
    return true;
  }

private:
  struct Leg { V root; V goal; };
  std::optional<Leg> last_;
};

template<class Visit>
void stagedSamples(const V& root, const V& target, Visit visit) {
  const V delta = target - root;
  const double horizontal = delta.head<2>().norm();
  if (horizontal < min_observation_leg) return;
  const V forward(delta.x() / horizontal, delta.y() / horizontal, 0.);
  const V side(-forward.y(), forward.x(), 0.);
  // Bound the full displacement, including the interpolated altitude change.
  const double reach = horizontal * std::min(1., max_observation_leg / delta.norm());
  for (double range : {reach, reach * .67, reach * .45})
    for (int i : {0, 1, -1, 2, -2, 3, -3}) {
      const double angle = i * M_PI / 9;
      V point = root + range * (std::cos(angle) * forward + std::sin(angle) * side);
      point.z() += (range / horizontal) * delta.z();
      if (delta.norm() - (target - point).norm() >= .20) visit(point);
    }
}

// A temporary return leg must make headway before retrying the fixed home.
template<class Eligible>
std::optional<V> homewardStep(const V& root, const V& home, Eligible eligible) {
  std::optional<V> goal;
  stagedSamples(root, home, [&](const V& p) {
    if (!goal && (p-root).norm() >= min_observation_leg && eligible(p)) goal = p;
  });
  return goal;
}

template<class Map, class Camera>
Observation refine(Map& map, Camera& camera, const V& root, double root_yaw, const V& target,
    double target_yaw, const std::vector<V>& alternatives, const std::vector<double>& headings,
    const std::vector<V>& cells, const V& center, const V& radii, double speed, double yaw_rate,
    double terminal_radius=0.) {
  Observation best{target, target_yaw};
  if (cells.empty() || !target.allFinite() || !center.allFinite() ||
      (target - root).norm() <= max_observation_leg) return best;
  const double res = map.getResolution();
  std::vector<V> live;
  const size_t stride = (cells.size() + 23) / 24;
  for (size_t i = 0; i < cells.size(); i += stride)
    if (liveFrontier(map, cells[i])) live.push_back(cells[i]);
  if (live.empty()) return best;
  const int min_visible = std::min<int>(3, live.size());
  double best_time = 0.;
  bool best_clear = false;
  auto consider = [&](const V& p, double heading, Source source) {
    const double distance = (p - root).norm();
    if (!(distance >= min_observation_leg && distance <= max_observation_leg + 1e-8) ||
        !std::isfinite(heading)) return;
    camera.setPose(p, heading);
    int visible = 0;
    for (const auto& cell : live) {
      if ((cell - p).norm() < res || !camera.insideFOV(cell)) continue;
      if (segmentBoxes(p, cell, res, [&](const V& low, const V& high) {
            return voxelBox(map, low, high, [&](const Eigen::Vector3i& idx) {
              return map.getOccupancy(idx) == Map::FREE;
            });
          })) ++visible;
    }
    if (visible < min_visible) return;
    const double turn = std::abs(std::remainder(heading - root_yaw, 2 * M_PI));
    const double time = std::max(distance / speed, turn / yaw_rate);
    const bool clear = terminal_radius > 0. && preferredStop(map,p,terminal_radius);
    if (best_clear && !clear) return;
    if (clear == best_clear && (visible < best.visible ||
        (visible == best.visible && time >= best_time))) return;
    if (!measuredLeg(map, root, p, radii, res)) return;
    best = {p, heading, visible, source};
    best_clear = clear;
    best_time = time;
  };
  for (size_t i = 0; i < alternatives.size(); ++i)
    if (alternatives[i] != target || headings[i] != target_yaw)
      consider(alternatives[i], headings[i], Source::Native);
  if (best.source == Source::None) {
    stagedSamples(root, target, [&](const V& point) {
      const V look = center - point;
      const double heading = look.head<2>().norm() > .2 ? std::atan2(look.y(), look.x()) : target_yaw;
      consider(point, heading, Source::Staged);
    });
  }
  return best;
}

template<class Map, class Eligible>
bool select(Map& map, const V& root, const V& target, const std::vector<V>& cells,
            const V& center, Eligible eligible, V& goal, double& yaw, bool prefer_level=false,
            const std::function<bool(const V&)>& preferred={}) {
  // A descending prefix can repeatedly stop above unseen lower voxels.
  // Try the same bearing at the settled height before the sloped approach.
  if (prefer_level && target.allFinite() && target.z() < root.z()) {
    V level = target;
    level.z() = root.z();
    if (select(map, root, level, cells, center, eligible, goal, yaw, false, preferred)) return true;
  }
  const double res=map.getResolution();
  const V delta=target-root;
  const double horizontal=delta.head<2>().norm();
  if (!(res>0.) || !delta.allFinite() || !center.allFinite() ||
      horizontal<.6 || cells.empty()) return false;
  const V forward(delta.x()/horizontal,delta.y()/horizontal,0);
  const V side(-forward.y(),forward.x(),0);
  const double reach=std::min(1.6,horizontal);
  auto clear=[&](const V& p){return map.isInBox(p) &&
      map.getOccupancy(p)==Map::FREE && map.getInflateOccupancy(p)==0;};
  auto corridor=[&](const V& p){
    const int n=std::max(1,int(std::ceil((p-root).norm()/(.5*res))));
    for(int j=0;j<=n;++j) {
      V q=root+(p-root)*(double(j)/n);
      if(!clear(q) || !clear(q+.10*side) || !clear(q-.10*side) ||
         !clear(q+V(0,0,.10)) || !clear(q-V(0,0,.10)))return false;
    }
    return true;
  };
  // Count sampled frontier cells that an actual view could reveal, stopping
  // the line of sight at unknown or occupied intervening voxels.
  auto views=[&](const V& p,double h){
    int good=0,total=0;const size_t stride=(cells.size()+23)/24;
    for(size_t i=0;i<cells.size();i+=stride) {
      ++total;const V ray=cells[i]-p;const double r=ray.norm();
      if(r<res || r>6. || std::abs(std::remainder(std::atan2(ray.y(),ray.x())-h,2*M_PI))>.58 ||
         std::abs(ray.z())>.48*ray.head<2>().norm())continue;
      const int n=std::max(1,int(std::ceil(r/res)));bool seen=true;
      for(int j=1;j<n;++j){V q=p+ray*(double(j)/n);
        if(!map.isInBox(q) || map.getOccupancy(q)!=Map::FREE){seen=false;break;}}
      if(seen)++good;
    }
    return double(good)/total;
  };
  const double fallback_yaw=yaw;double best=-1e9;
  bool best_clear=false;
  // Symmetric bearings about the actual frontier, not about a world heading.
  for(double range : {reach,reach*.67,reach*.45})for(int i : {0,1,-1,2,-2,3,-3}) {
    const double angle=i*M_PI/9;
    V p=root+range*(std::cos(angle)*forward+std::sin(angle)*side);
    p.z()+=(range/horizontal)*delta.z();
    const double gain=delta.norm()-(target-p).norm();
    if(gain<.20 || !eligible(p) || !corridor(p))continue;
    const V toward=center-p;
    const double h=toward.head<2>().norm()>.2?std::atan2(toward.y(),toward.x()):fallback_yaw;
    const double score=gain+1.2*views(p,h);
    const bool safe_stop=preferred && preferred(p);
    if(safe_stop!=best_clear ? safe_stop : score>best){
      best_clear=safe_stop;best=score;goal=p;yaw=h;
    }
  }
  return best>-1e9;
}
}
