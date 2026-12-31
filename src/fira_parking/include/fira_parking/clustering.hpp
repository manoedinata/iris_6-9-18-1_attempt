#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "Hdbscan/hdbscan.hpp"

inline bool within_roi(
  double x, double y, double max_longitudinal, double max_lateral)
{
  return (max_longitudinal <= 0.0 || std::abs(x) <= max_longitudinal) &&
         (max_lateral <= 0.0 || std::abs(y) <= max_lateral);
}

// Ranges outside [range_min, range_max], including inf and NaN, are dropped.
// max_longitudinal (|x|) and max_lateral (|y|) further crop points when > 0.
inline std::vector<std::vector<double>> scan_to_points(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double range_min, double range_max,
  double max_longitudinal = 0.0, double max_lateral = 0.0)
{
  std::vector<std::vector<double>> points;
  for (size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r < range_min || r > range_max) {
      continue;
    }
    const double a = angle_min + i * angle_increment;
    const double x = r * std::cos(a);
    const double y = r * std::sin(a);
    if (!within_roi(x, y, max_longitudinal, max_lateral)) {
      continue;
    }
    points.push_back({x, y});
  }
  return points;
}

// Close the gaps in the numbering, so the cluster numbers stay 1..N.
inline void renumber_clusters(std::vector<int> & labels)
{
  std::map<int, int> numbers;
  for (int & label : labels) {
    if (label > 0) {
      label = numbers.emplace(label, static_cast<int>(numbers.size()) + 1).first->second;
    }
  }
}

// Cuts a cluster wherever its points are more than distance apart. 0 turns it off.
// Pieces with fewer than min_size points become noise.
inline void split_far_clusters(
  const std::vector<std::vector<double>> & points, std::vector<int> & labels, double distance,
  size_t min_size)
{
  if (distance <= 0.0) {
    return;
  }
  std::vector<int> pieces(labels.size(), -1);
  std::vector<bool> visited(labels.size(), false);
  int next = 0;
  for (size_t seed = 0; seed < points.size(); ++seed) {
    if (visited[seed] || labels[seed] < 1) {
      continue;
    }
    std::vector<size_t> piece{seed};
    visited[seed] = true;
    for (size_t k = 0; k < piece.size(); ++k) {
      const auto & p = points[piece[k]];
      for (size_t j = 0; j < points.size(); ++j) {
        if (!visited[j] && labels[j] == labels[seed] &&
          std::hypot(p[0] - points[j][0], p[1] - points[j][1]) <= distance)
        {
          visited[j] = true;
          piece.push_back(j);
        }
      }
    }
    if (piece.size() >= min_size) {
      ++next;
      for (size_t i : piece) {
        pieces[i] = next;
      }
    }
  }
  labels = pieces;
}

// Joins clusters whose closest points are nearer than distance, chains included. Noise (-1) stays.
inline void merge_close_clusters(
  const std::vector<std::vector<double>> & points, std::vector<int> & labels, double distance)
{
  for (size_t i = 0; i < points.size(); ++i) {
    for (size_t j = 0; j < i; ++j) {
      if (labels[i] < 1 || labels[j] < 1 || labels[i] == labels[j] ||
        std::hypot(points[i][0] - points[j][0], points[i][1] - points[j][1]) >= distance)
      {
        continue;
      }
      const int from = std::max(labels[i], labels[j]);
      const int to = std::min(labels[i], labels[j]);
      std::replace(labels.begin(), labels.end(), from, to);
    }
  }
  renumber_clusters(labels);
}

struct SideDistances
{
  double merge = 0.0;
  double split = 0.0;
};

// A cluster is left (+y) or right (-y) of the car by its mean y, so one behind the car is not cut
// in half. Clusters on opposite sides never merge.
inline std::vector<int> split_and_merge_by_side(
  const std::vector<std::vector<double>> & points, const std::vector<int> & labels,
  const SideDistances & left, const SideDistances & right, size_t min_size)
{
  std::map<int, double> y_sum;
  for (size_t i = 0; i < points.size(); ++i) {
    if (labels[i] > 0) {
      y_sum[labels[i]] += points[i][1];
    }
  }
  std::vector<int> result(labels.size(), -1);
  int offset = 0;
  for (const bool is_left : {true, false}) {
    const SideDistances & distances = is_left ? left : right;
    std::vector<int> side(labels.size(), -1);
    for (size_t i = 0; i < labels.size(); ++i) {
      if (labels[i] > 0 && (y_sum[labels[i]] >= 0.0) == is_left) {
        side[i] = labels[i];
      }
    }
    // Split first: merging then rejoins pieces that are nearer than the merge distance.
    split_far_clusters(points, side, distances.split, min_size);
    merge_close_clusters(points, side, distances.merge);
    renumber_clusters(side);
    int highest = offset;
    for (size_t i = 0; i < side.size(); ++i) {
      if (side[i] > 0) {
        result[i] = side[i] + offset;
        highest = std::max(highest, result[i]);
      }
    }
    offset = highest;
  }
  return result;
}

// One label per point: 1..N for clusters, -1 for noise.
inline std::vector<int> cluster_points(
  const std::vector<std::vector<double>> & points, int min_points, int min_cluster_size,
  const std::string & metric, const SideDistances & left = {},
  const SideDistances & right = {})
{
  // The library gives meaningless core distances with fewer points than these.
  if (points.size() < static_cast<size_t>(min_points) ||
    points.size() < static_cast<size_t>(min_cluster_size))
  {
    return std::vector<int>(points.size(), -1);
  }
  Hdbscan hdbscan("");  // the file name is only used by loadCsv()
  hdbscan.dataset = points;
  hdbscan.execute(min_points, min_cluster_size, metric);
  return split_and_merge_by_side(
    points, hdbscan.normalizedLabels_, left, right, static_cast<size_t>(min_cluster_size));
}

struct Point2D
{
  double x = 0.0;
  double y = 0.0;
};

struct TrackedCluster
{
  int id = 0;
  Point2D centroid;
  int missed_scans = 0;
};

// Keeps cluster IDs consistent across scans by matching centroids in a fixed frame (e.g. odom).
// Tracks stay alive for max_missed unseen scans before their ID is released.
class ClusterTracker
{
public:
  // Remaps positive labels in `labels` to persistent track IDs (>= 1). Noise (-1) stays -1.
  // If match_distance <= 0.0, tracking is disabled and `labels` is returned unchanged.
  std::vector<int> update(
    const std::vector<std::vector<double>> & odom_points,
    const std::vector<int> & labels,
    double match_distance,
    int max_missed)
  {
    if (match_distance <= 0.0) {
      tracks_.clear();
      return labels;
    }

    // Group points by label and compute each cluster's centroid in the fixed frame.
    struct Acc
    {
      double x = 0.0;
      double y = 0.0;
      size_t count = 0;
    };
    std::map<int, Acc> sums;
    for (size_t i = 0; i < labels.size(); ++i) {
      if (labels[i] > 0) {
        auto & acc = sums[labels[i]];
        acc.x += odom_points[i][0];
        acc.y += odom_points[i][1];
        ++acc.count;
      }
    }

    std::vector<int> raw_labels;
    std::vector<Point2D> centroids;
    raw_labels.reserve(sums.size());
    centroids.reserve(sums.size());
    for (const auto & [raw_label, acc] : sums) {
      raw_labels.push_back(raw_label);
      centroids.push_back({acc.x / acc.count, acc.y / acc.count});
    }

    // Build all (distance, track_id, cluster_idx, track_idx) candidates within match_distance.
    std::vector<std::tuple<double, int, size_t, size_t>> candidates;
    for (size_t c = 0; c < centroids.size(); ++c) {
      for (size_t t = 0; t < tracks_.size(); ++t) {
        const double dist = std::hypot(
          centroids[c].x - tracks_[t].centroid.x,
          centroids[c].y - tracks_[t].centroid.y);
        if (dist <= match_distance) {
          candidates.emplace_back(dist, tracks_[t].id, c, t);
        }
      }
    }
    std::sort(candidates.begin(), candidates.end());

    // Greedy 1-to-1 nearest-neighbor matching.
    std::vector<int> assigned_id(centroids.size(), -1);
    std::vector<bool> track_matched(tracks_.size(), false);
    for (const auto & [dist, track_id, c, t] : candidates) {
      (void)dist;
      (void)track_id;
      if (assigned_id[c] > 0 || track_matched[t]) {
        continue;
      }
      assigned_id[c] = tracks_[t].id;
      tracks_[t].centroid = centroids[c];
      tracks_[t].missed_scans = 0;
      track_matched[t] = true;
    }

    // Mark unmatched tracks missed; keep them reserved until after new IDs are allocated so a
    // brand-new cluster cannot immediately steal the ID of a cluster that expired this scan.
    std::set<int> used_ids;
    for (size_t t = 0; t < tracks_.size(); ++t) {
      if (!track_matched[t]) {
        ++tracks_[t].missed_scans;
      }
      used_ids.insert(tracks_[t].id);
    }

    // Assign lowest free positive ID to unmatched clusters.
    int next_id = 1;
    std::vector<TrackedCluster> new_tracks;
    for (size_t c = 0; c < centroids.size(); ++c) {
      if (assigned_id[c] > 0) {
        continue;
      }
      while (used_ids.count(next_id) > 0) {
        ++next_id;
      }
      assigned_id[c] = next_id;
      used_ids.insert(next_id);
      new_tracks.push_back({next_id, centroids[c], 0});
    }

    // Release expired tracks, then append newly created ones.
    tracks_.erase(
      std::remove_if(
        tracks_.begin(), tracks_.end(),
        [max_missed](const TrackedCluster & tr) {return tr.missed_scans > max_missed;}),
      tracks_.end());
    tracks_.insert(tracks_.end(), new_tracks.begin(), new_tracks.end());

    std::map<int, int> remap;
    for (size_t c = 0; c < raw_labels.size(); ++c) {
      remap[raw_labels[c]] = assigned_id[c];
    }

    std::vector<int> result(labels.size(), -1);
    for (size_t i = 0; i < labels.size(); ++i) {
      if (labels[i] > 0) {
        result[i] = remap[labels[i]];
      }
    }
    return result;
  }

  void reset() {tracks_.clear();}
  const std::vector<TrackedCluster> & tracks() const {return tracks_;}

private:
  std::vector<TrackedCluster> tracks_;
};
