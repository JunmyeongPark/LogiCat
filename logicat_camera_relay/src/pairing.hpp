// Colour/depth pair choice of the relay, kept free of ROS so it can be tested: the newest depth frame due at the
// relay rate whose nearest colour frame lies within slop (same rule as tools/wrist_cam_throttle.py).
#pragma once
#include <cmath>
#include <cstddef>
#include <deque>
#include <optional>
#include <utility>

namespace logicat_camera_relay
{
// Returns {colour index, depth index} into the buffers, or nothing. sent_t: stamp of the last pair sent (-1: none).
inline std::optional<std::pair<std::size_t, std::size_t>> pick_pair(
  const std::deque<double> & colors, const std::deque<double> & depths, double sent_t, double hz, double slop)
{
  for (std::size_t k = depths.size(); k-- > 0;) {
    const double t = depths[k];
    if (t - sent_t < 1.0 / hz - 0.01) {
      continue;
    }
    std::optional<std::size_t> best;
    for (std::size_t i = 0; i < colors.size(); ++i) {
      if (!best || std::abs(colors[i] - t) < std::abs(colors[*best] - t)) {
        best = i;
      }
    }
    if (best && std::abs(colors[*best] - t) <= slop) {
      return std::make_pair(*best, k);
    }
  }
  return std::nullopt;
}
}  // namespace logicat_camera_relay
