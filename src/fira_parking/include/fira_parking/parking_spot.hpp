#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

struct SpotPoint
{
  double x = 0.0;
  double y = 0.0;
};

struct ParkingCluster
{
  int id = 0;
  std::vector<SpotPoint> points;

  SpotPoint centroid() const
  {
    if (points.empty()) {
      return {};
    }
    double sx = 0.0;
    double sy = 0.0;
    for (const auto & p : points) {
      sx += p.x;
      sy += p.y;
    }
    const double inv = 1.0 / static_cast<double>(points.size());
    return {sx * inv, sy * inv};
  }
};

enum class ParkingSide
{
  Left,   // y >= 0 (non-parallel parking)
  Right,  // y < 0 (parallel parking)
};

struct ParkingSpot
{
  ParkingSide side = ParkingSide::Left;
  int first_cluster_id = 0;
  int second_cluster_id = 0;
  SpotPoint first_point;
  SpotPoint second_point;
  double gap = 0.0;

  SpotPoint center() const
  {
    return {
      0.5 * (first_point.x + second_point.x),
      0.5 * (first_point.y + second_point.y)};
  }

  double angle() const
  {
    return std::atan2(second_point.y - first_point.y, second_point.x - first_point.x);
  }
};

struct ClosestPair
{
  SpotPoint a;
  SpotPoint b;
  double distance = 0.0;
};

// Returns the closest pair of points between two non-empty clusters.
inline ClosestPair closest_points_between(
  const std::vector<SpotPoint> & a, const std::vector<SpotPoint> & b)
{
  double best_sq = std::numeric_limits<double>::infinity();
  ClosestPair best;
  for (const auto & pa : a) {
    for (const auto & pb : b) {
      const double dx = pb.x - pa.x;
      const double dy = pb.y - pa.y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_sq) {
        best_sq = d2;
        best = {pa, pb, 0.0};
      }
    }
  }
  best.distance = std::isfinite(best_sq) ? std::sqrt(best_sq) : 0.0;
  return best;
}

// Finds parking spots between consecutive clusters (sorted by mean x) on each side of the car.
// Left side uses mean y >= 0 (non-parallel); right side uses mean y < 0 (parallel).
// Setting a side's min_gap <= 0 disables detection on that side.
// Setting a side's max_gap <= 0 disables the upper gap limit on that side.
inline std::vector<ParkingSpot> detect_parking_spots(
  const std::vector<ParkingCluster> & clusters,
  double left_min_gap,
  double right_min_gap,
  double left_max_gap = 0.0,
  double right_max_gap = 0.0)
{
  struct Entry
  {
    const ParkingCluster * cluster;
    SpotPoint centroid;
  };
  std::vector<Entry> left;
  std::vector<Entry> right;
  for (const auto & c : clusters) {
    if (c.points.empty()) {
      continue;
    }
    const SpotPoint ctr = c.centroid();
    if (ctr.y >= 0.0) {
      left.push_back({&c, ctr});
    } else {
      right.push_back({&c, ctr});
    }
  }

  auto scan_side = [](std::vector<Entry> & side_entries, ParkingSide side, double min_gap,
      double max_gap, std::vector<ParkingSpot> & out) {
      if (min_gap <= 0.0 || side_entries.size() < 2) {
        return;
      }
      std::sort(
        side_entries.begin(), side_entries.end(),
        [](const Entry & a, const Entry & b) {
          if (a.centroid.x != b.centroid.x) {
            return a.centroid.x < b.centroid.x;
          }
          return a.cluster->id < b.cluster->id;
        });
      for (size_t i = 0; i + 1 < side_entries.size(); ++i) {
        const auto & a = *side_entries[i].cluster;
        const auto & b = *side_entries[i + 1].cluster;
        const auto pair = closest_points_between(a.points, b.points);
        if (pair.distance >= min_gap && (max_gap <= 0.0 || pair.distance <= max_gap)) {
          out.push_back({side, a.id, b.id, pair.a, pair.b, pair.distance});
        }
      }
    };

  std::vector<ParkingSpot> spots;
  scan_side(left, ParkingSide::Left, left_min_gap, left_max_gap, spots);
  scan_side(right, ParkingSide::Right, right_min_gap, right_max_gap, spots);
  return spots;
}
