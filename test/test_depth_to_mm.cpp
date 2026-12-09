// Copyright 2026 Team SOBITS. BSD-3-Clause, see LICENSE.
//
// sim_depth_to_mm's conversion: 16UC1 millimetres, 0 = no reading,
// as the real depth drivers publish.
#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <vector>

#include "sobits_sim_worlds/depth_to_mm.hpp"

using sobits_sim_worlds::depth_m_to_mm;

TEST(DepthToMm, RoundsToTheNearestMillimetre)
{
  EXPECT_EQ(depth_m_to_mm(1.2345f, 0.0, 10.0), 1235);  // 1234.5000x in float
  EXPECT_EQ(depth_m_to_mm(1.2344f, 0.0, 10.0), 1234);
  EXPECT_EQ(depth_m_to_mm(0.8f, 0.8, 3.5), 800);  // the range is inclusive
  EXPECT_EQ(depth_m_to_mm(3.5f, 0.8, 3.5), 3500);
}

TEST(DepthToMm, OutsideTheCameraRangeIsNoReading)
{
  EXPECT_EQ(depth_m_to_mm(0.5f, 0.8, 3.5), 0);  // too close for an Xtion
  EXPECT_EQ(depth_m_to_mm(3.6f, 0.8, 3.5), 0);  // too far
  EXPECT_EQ(depth_m_to_mm(0.01f, 0.07, 0.5), 0);  // MuJoCo renders 10 mm, a D405 starts at 70 mm
}

TEST(DepthToMm, NonFiniteAndUnrepresentableAreNoReading)
{
  const float inf = std::numeric_limits<float>::infinity();
  EXPECT_EQ(depth_m_to_mm(inf, 0.0, 1e9), 0);  // gz beyond its clip
  EXPECT_EQ(depth_m_to_mm(-inf, 0.0, 1e9), 0);
  EXPECT_EQ(depth_m_to_mm(std::numeric_limits<float>::quiet_NaN(), 0.0, 1e9), 0);
  // MuJoCo's 100 m far plane must not wrap around to a near value
  EXPECT_EQ(depth_m_to_mm(100.0f, 0.0, 1e9), 0);
  EXPECT_EQ(depth_m_to_mm(65.535f, 0.0, 1e9), 65535);
  EXPECT_EQ(depth_m_to_mm(65.536f, 0.0, 1e9), 0);
  EXPECT_EQ(depth_m_to_mm(0.0f, 0.0, 10.0), 0);
  EXPECT_EQ(depth_m_to_mm(0.0004f, 0.0, 10.0), 0);  // rounds to 0 mm
  EXPECT_EQ(depth_m_to_mm(-1.0f, -5.0, 10.0), 0);
}

TEST(DepthToMm, Row)
{
  const std::vector<float> in = {0.5f, 1.0f, std::numeric_limits<float>::infinity(), 4.0f};
  std::vector<uint16_t> out(in.size(), 7);
  sobits_sim_worlds::depth_m_to_mm(in.data(), out.data(), in.size(), 0.8, 3.5);
  EXPECT_EQ(out, (std::vector<uint16_t>{0, 1000, 0, 0}));
}
