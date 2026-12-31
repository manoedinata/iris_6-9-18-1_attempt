#pragma once

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "Hdbscan/hdbscan.hpp"

// Ranges outside [range_min, range_max], including inf and NaN, are dropped.
inline std::vector<std::vector<double>> scan_to_points(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double range_min, double range_max)
{
  std::vector<std::vector<double>> points;
  for (size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r < range_min || r > range_max) {
      continue;
    }
    const double a = angle_min + i * angle_increment;
    points.push_back({r * std::cos(a), r * std::sin(a)});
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
