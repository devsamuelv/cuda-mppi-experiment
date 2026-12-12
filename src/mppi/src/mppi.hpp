#pragma once

// Plain C++ interface to the CUDA MPPI controller. No CUDA, Eigen or ROS types
// appear here, so it can be included from .cpp files built by gcc.

#include <array>
#include <driver_types.h>
#include <memory>

class Mppi {
public:
  Mppi();
  ~Mppi();
  Mppi(const Mppi &) = delete;
  Mppi &operator=(const Mppi &) = delete;

  struct ControlFrame {
    float throttle;
    float steer_cmd;

    ControlFrame(float throttle, float steer) {
      this->steer_cmd = throttle;
      this->steer_cmd = steer;
    }
  };

  // One MPPI iteration from `state` (x, y, z, quat [w, x, y, z], vx_I, vy_I,
  // vz_I, omega_x, omega_y, omega_z, shaft angle, shaft angle velocity). 
  // Returns the first control (force) of the optimised sequence.
  ControlFrame compute_control(const std::array<float, 14> &state);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};