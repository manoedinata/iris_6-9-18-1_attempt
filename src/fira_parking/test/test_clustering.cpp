#include <gtest/gtest.h>

#include <limits>

#include "fira_parking/clustering.hpp"

TEST(Clustering, DropsInvalidRanges)
{
  const float inf = std::numeric_limits<float>::infinity();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  EXPECT_EQ(scan_to_points({1.0F, inf, nan, 0.01F, 99.0F}, 0.0, 0.1, 0.1, 10.0).size(), 1U);
}

TEST(Clustering, CropsByLongitudinalAndLateralDistance)
{
  const double half_pi = 1.5707963267948966;
  // Angles: 0 (+x=3), pi/2 (+y=2), pi (-x=3), 3*pi/2 (-y=2)
  const std::vector<float> ranges{3.0F, 2.0F, 3.0F, 2.0F};
  // Longitudinal limit 2.5 drops +/-x=3, keeps +/-y=2.
  EXPECT_EQ(scan_to_points(ranges, 0.0, half_pi, 0.1, 10.0, 2.5, 0.0).size(), 2U);
  // Lateral limit 1.5 drops +/-y=2, keeps +/-x=3.
  EXPECT_EQ(scan_to_points(ranges, 0.0, half_pi, 0.1, 10.0, 0.0, 1.5).size(), 2U);
  // Both limits generous keeps all 4.
  EXPECT_EQ(scan_to_points(ranges, 0.0, half_pi, 0.1, 10.0, 3.5, 2.5).size(), 4U);
  // Both limits 0 disables cropping and keeps all 4.
  EXPECT_EQ(scan_to_points(ranges, 0.0, half_pi, 0.1, 10.0, 0.0, 0.0).size(), 4U);
}

TEST(Clustering, SeparatesTwoGroups)
{
  std::vector<std::vector<double>> points;
  for (int i = 0; i < 10; ++i) {
    points.push_back({0.01 * i, 0.0});
  }
  for (int i = 0; i < 10; ++i) {
    points.push_back({5.0 + 0.01 * i, 0.0});
  }
  const auto labels = cluster_points(points, 3, 5, "Euclidean");
  ASSERT_EQ(labels.size(), 20U);
  EXPECT_GT(labels.front(), 0);
  EXPECT_GT(labels.back(), 0);
  EXPECT_NE(labels.front(), labels.back());
}

TEST(Clustering, TooFewPointsAreNoise)
{
  EXPECT_EQ(cluster_points({{0.0, 0.0}}, 5, 5, "Euclidean"), std::vector<int>{-1});
  EXPECT_TRUE(cluster_points({}, 5, 5, "Euclidean").empty());
}

TEST(Clustering, MergesCloseClustersThroughAChain)
{
  const std::vector<std::vector<double>> points{{0.0, 0.0}, {0.3, 0.0}, {0.6, 0.0}, {5.0, 0.0}, {0.9, 0.0}};
  std::vector<int> labels{1, 2, 3, 4, -1};
  merge_close_clusters(points, labels, 0.4);
  EXPECT_EQ(labels, (std::vector<int>{1, 1, 1, 2, -1}));
}

TEST(Clustering, SplitsAtWideGaps)
{
  const std::vector<std::vector<double>> points{{0.0, 0.0}, {0.1, 0.0}, {1.0, 0.0}, {1.1, 0.0}, {3.0, 0.0}};
  std::vector<int> labels{1, 1, 1, 1, 1};
  split_far_clusters(points, labels, 0.5, 2);
  EXPECT_EQ(labels, (std::vector<int>{1, 1, 2, 2, -1}));
}

TEST(Clustering, EachSideUsesItsOwnDistances)
{
  const std::vector<std::vector<double>> points{
    {0.0, 1.0}, {0.5, 1.0}, {0.0, -1.0}, {0.5, -1.0}};
  const std::vector<int> labels{1, 2, 3, 4};
  const auto result = split_and_merge_by_side(points, labels, {1.0, 0.0}, {0.1, 0.0}, 1);
  EXPECT_EQ(result, (std::vector<int>{1, 1, 2, 3}));
}

TEST(ClusterTracker, KeepsIdsWhenOrderChangesOrClusterAppears)
{
  ClusterTracker tracker;
  // Scan 1: cluster A at (1, 0) labeled 1, cluster B at (4, 0) labeled 2.
  EXPECT_EQ(
    tracker.update({{1.0, 0.0}, {4.0, 0.0}}, {1, 2}, 0.5, 2),
    (std::vector<int>{1, 2}));
  // Scan 2: raw labels swap and a new cluster C appears at (2.5, 0) with raw label 1.
  EXPECT_EQ(
    tracker.update({{2.5, 0.0}, {4.05, 0.0}, {1.05, 0.0}, {9.0, 0.0}}, {1, 2, 3, -1}, 0.5, 2),
    (std::vector<int>{3, 2, 1, -1}));
}

TEST(ClusterTracker, HoldsLostTrackThenReleasesId)
{
  ClusterTracker tracker;
  EXPECT_EQ(
    tracker.update({{1.0, 0.0}, {5.0, 0.0}}, {1, 2}, 0.5, 1),
    (std::vector<int>{1, 2}));
  // Scan 2: cluster 1 disappears (missed_scans = 1 <= 1, still held). New cluster gets ID 3.
  EXPECT_EQ(
    tracker.update({{5.0, 0.0}, {8.0, 0.0}}, {1, 2}, 0.5, 1),
    (std::vector<int>{2, 3}));
  // Scan 3: cluster 1 still absent (missed_scans = 2 > 1, released after ID allocation).
  // A new cluster on this same scan gets ID 4 instead of stealing ID 1.
  EXPECT_EQ(
    tracker.update({{5.0, 0.0}, {8.0, 0.0}, {10.0, 0.0}}, {1, 2, 3}, 0.5, 1),
    (std::vector<int>{2, 3, 4}));
  // Scan 4: ID 1 is now free and gets reused by the next new cluster.
  EXPECT_EQ(
    tracker.update({{5.0, 0.0}, {8.0, 0.0}, {10.0, 0.0}, {12.0, 0.0}}, {1, 2, 3, 4}, 0.5, 1),
    (std::vector<int>{2, 3, 4, 1}));
}

TEST(ClusterTracker, DisablingClearsTracksAndReturnsRawLabels)
{
  ClusterTracker tracker;
  EXPECT_EQ(tracker.update({{1.0, 0.0}}, {1}, 0.5, 2), (std::vector<int>{1}));
  EXPECT_EQ(tracker.update({{1.0, 0.0}}, {5}, 0.0, 2), (std::vector<int>{5}));
  EXPECT_TRUE(tracker.tracks().empty());
}
