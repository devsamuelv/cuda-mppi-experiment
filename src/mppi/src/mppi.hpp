#pragma once

// Plain C++ interface to the CUDA MPPI controller. No CUDA, Eigen or ROS types
// appear here, so it can be included from .cpp files built by gcc.

#include <array>
#include <cstddef>
#include <driver_types.h>
#include <memory>

class Mppi {
public:
  Mppi();
  ~Mppi();
  Mppi(const Mppi &) = delete;
  Mppi &operator=(const Mppi &) = delete;

  // One MPPI iteration from `state` (cartpole: x, x_dot, theta, theta_dot).
  // Returns the first control (force) of the optimised sequence.
  float compute_control(const std::array<float, 4> &state);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};