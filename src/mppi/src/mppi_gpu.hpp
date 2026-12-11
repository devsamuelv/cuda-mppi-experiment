#pragma once

// Plain C++ interface to the CUDA MPPI controller. No CUDA, Eigen or ROS types
// appear here, so it can be included from .cpp files built by gcc.

#include <array>
#include <memory>

class MppiGpu {
public:
  MppiGpu();
  ~MppiGpu();
  MppiGpu(const MppiGpu &) = delete;
  MppiGpu &operator=(const MppiGpu &) = delete;

  // One MPPI iteration from `state` (cartpole: x, x_dot, theta, theta_dot).
  // Returns the first control (force) of the optimised sequence.
  float compute_control(const std::array<float, 4> &state);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};