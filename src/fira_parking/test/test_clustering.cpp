#include <gtest/gtest.h>

#include <limits>

#include "fira_parking/clustering.hpp"

TEST(Clustering, DropsInvalidRanges)
{
  const float inf = std::numeric_limits<float>::infinity();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  EXPECT_EQ(scan_to_points({1.0F, inf, nan, 0.01F, 99.0F}, 0.0, 0.1, 0.1, 10.0).size(), 1U);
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
