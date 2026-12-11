#include <gtest/gtest.h>

#include "pairing.hpp"

using logicat_camera_relay::pick_pair;

TEST(Pairing, NewestDueDepthWithNearestColour)
{
  // colour 30 fps, depth 15 fps, nothing sent yet: newest depth (0.200) pairs with colour 0.201
  std::deque<double> c{0.100, 0.133, 0.167, 0.201}, d{0.133, 0.200};
  auto p = pick_pair(c, d, -1.0, 15.0, 0.02);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->first, 3u);
  EXPECT_EQ(p->second, 1u);
}

TEST(Pairing, NotDueYet)
{
  std::deque<double> c{0.200}, d{0.200};
  EXPECT_FALSE(pick_pair(c, d, 0.180, 15.0, 0.02));   // 20 ms after the last pair, 15 Hz wants ~57 ms
}

TEST(Pairing, FallsBackToOlderDepthWhenNewestHasNoColour)
{
  // newest depth 0.300 has no colour within 20 ms yet; the older 0.233 does (as the Python relay)
  std::deque<double> c{0.234}, d{0.233, 0.300};
  auto p = pick_pair(c, d, -1.0, 15.0, 0.02);
  ASSERT_TRUE(p);
  EXPECT_EQ(p->second, 0u);
}

TEST(Pairing, NoColourNoPair)
{
  std::deque<double> c, d{0.2};
  EXPECT_FALSE(pick_pair(c, d, -1.0, 15.0, 0.02));
}
