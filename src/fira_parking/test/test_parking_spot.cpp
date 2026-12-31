#include <gtest/gtest.h>

#include "fira_parking/parking_spot.hpp"

TEST(ParkingSpot, UsesClosestEdgePointsBetweenClusters)
{
  const auto pair = closest_points_between(
    {{0.0, 1.0}, {0.5, 1.0}},
    {{1.1, 1.0}, {1.8, 1.0}});
  EXPECT_DOUBLE_EQ(pair.a.x, 0.5);
  EXPECT_DOUBLE_EQ(pair.b.x, 1.1);
  EXPECT_NEAR(pair.distance, 0.6, 1e-9);
}

TEST(ParkingSpot, AppliesDifferentThresholdsPerSide)
{
  const std::vector<ParkingCluster> clusters{
    // Left side (y > 0): gap between cluster 1 and 2 is 0.5 m.
    {1, {{0.0, 1.0}}},
    {2, {{0.5, 1.0}}},
    // Right side (y < 0): gap between cluster 3 and 4 is 0.5 m.
    {3, {{0.0, -1.0}}},
    {4, {{0.5, -1.0}}},
  };
  // Left threshold 0.4 triggers a spot; right threshold 0.7 does not.
  const auto spots = detect_parking_spots(clusters, 0.4, 0.7);
  ASSERT_EQ(spots.size(), 1U);
  EXPECT_EQ(spots[0].side, ParkingSide::Left);
  EXPECT_EQ(spots[0].first_cluster_id, 1);
  EXPECT_EQ(spots[0].second_cluster_id, 2);
  EXPECT_NEAR(spots[0].gap, 0.5, 1e-9);
  EXPECT_NEAR(spots[0].center().x, 0.25, 1e-9);
}

TEST(ParkingSpot, OnlyChecksAdjacentClustersSortedByX)
{
  const std::vector<ParkingCluster> clusters{
    // Unsorted order along x: 0.0, 0.6, 1.4.
    {10, {{1.4, -1.0}}},
    {20, {{0.0, -1.0}}},
    {30, {{0.6, -1.0}}},
  };
  // Adjacent gaps are 0.6 (20-30) and 0.8 (30-10); only 30-10 meets 0.7.
  const auto spots = detect_parking_spots(clusters, 0.0, 0.7);
  ASSERT_EQ(spots.size(), 1U);
  EXPECT_EQ(spots[0].side, ParkingSide::Right);
  EXPECT_EQ(spots[0].first_cluster_id, 30);
  EXPECT_EQ(spots[0].second_cluster_id, 10);
  EXPECT_NEAR(spots[0].gap, 0.8, 1e-9);
}

TEST(ParkingSpot, ZeroThresholdDisablesSide)
{
  const std::vector<ParkingCluster> clusters{
    {1, {{0.0, 1.0}}},
    {2, {{2.0, 1.0}}},
    {3, {{0.0, -1.0}}},
    {4, {{2.0, -1.0}}},
  };
  EXPECT_TRUE(detect_parking_spots(clusters, 0.0, 0.0).empty());
}

TEST(ParkingSpot, RespectsMaxGapPerSide)
{
  const std::vector<ParkingCluster> clusters{
    // Left gap = 1.5 m, right gap = 1.5 m.
    {1, {{0.0, 1.0}}},
    {2, {{1.5, 1.0}}},
    {3, {{0.0, -1.0}}},
    {4, {{1.5, -1.0}}},
  };
  // Left capped at 1.0 rejects 1.5; right uncapped (0.0) keeps 1.5.
  const auto spots = detect_parking_spots(clusters, 0.4, 0.7, 1.0, 0.0);
  ASSERT_EQ(spots.size(), 1U);
  EXPECT_EQ(spots[0].side, ParkingSide::Right);
  // Boundary gap == max_gap is accepted.
  EXPECT_EQ(detect_parking_spots(clusters, 0.4, 0.7, 1.5, 1.5).size(), 2U);
}
