// Copyright 2026 Team SOBITS. BSD-3-Clause, see LICENSE.
//
// Simulator depth (32FC1 metres) to the real drivers' encoding
// (16UC1 millimetres, 0 = no reading).
#ifndef SOBITS_SIM_WORLDS__DEPTH_TO_MM_HPP_
#define SOBITS_SIM_WORLDS__DEPTH_TO_MM_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace sobits_sim_worlds
{

/// One pixel: 0 outside [min_m, max_m] (the camera's range: a real camera gives no reading
/// there), for non-finite values and for anything a uint16 cannot hold (> 65.535 m);
/// otherwise the nearest millimetre.
inline uint16_t depth_m_to_mm(float m, double min_m, double max_m)
{
  if (!std::isfinite(m) || m < min_m || m > max_m) {
    return 0;
  }
  const double mm = std::round(static_cast<double>(m) * 1000.0);
  if (mm < 1.0 || mm > 65535.0) {
    return 0;
  }
  return static_cast<uint16_t>(mm);
}

/// A row (or any run) of n pixels.
inline void depth_m_to_mm(
  const float * in, uint16_t * out, std::size_t n, double min_m,
  double max_m)
{
  for (std::size_t i = 0; i < n; ++i) {
    out[i] = depth_m_to_mm(in[i], min_m, max_m);
  }
}

}  // namespace sobits_sim_worlds

#endif  // SOBITS_SIM_WORLDS__DEPTH_TO_MM_HPP_
