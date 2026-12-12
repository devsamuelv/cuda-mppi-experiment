#include "mppi/cost_functions/quadratic_cost/quadratic_cost.cuh"
#include "mppi/dynamics/racer_suspension/racer_suspension.cuh"
#include "mppi/instantiations/cartpole_mppi/cartpole_mppi.cuh"
#include "mppi.hpp"
#include <cuda_runtime_api.h>
#include <driver_types.h>
#include <mppi/utils/gpu_err_chk.cuh>
#include <mppi/utils/texture_helpers/two_d_texture_helper.cuh>

namespace {
using SAMPLER_T =
    mppi::sampling_distributions::GaussianDistribution<RacerSuspension::DYN_PARAMS_T>;
constexpr int kNumTimesteps = 100;
using FEEDBACK_T = DDPFeedback<RacerSuspension, kNumTimesteps>;
using CONTROLLER_T =
    VanillaMPPIController<RacerSuspension, QuadraticCost<RacerSuspension>,
                          FEEDBACK_T, kNumTimesteps, 2048>;
} // namespace

struct Mppi::Impl {
  Impl() {
    cudaStream_t stream;
    HANDLE_ERROR(cudaStreamCreate(&stream));

    RacerSuspensionParams suspension_parms;
    suspension_parms.wheel_radius = 0.058;
    suspension_parms.mass = 4;
    suspension_parms.wheel_base = 0.33;

    dynamics = new RacerSuspension(suspension_parms, stream);
    auto ranges = dynamics->getControlRanges();
    ranges[0] = make_float2(-1, 1); // throttle/brake
    ranges[1] = make_float2(-1, 1); // steering
    dynamics->setControlRanges(ranges);
    dynamics->GPUSetup();

    auto sampler_params = SAMPLER_T::SAMPLING_PARAMS_T();
    for (int i = 0; i < RacerSuspension::CONTROL_DIM; i++) {
      sampler_params.std_dev[i] = 5.0;
    }
    sampler = new SAMPLER_T(sampler_params);
    fb_controller = new FEEDBACK_T(dynamics, dt);
    controller = new CONTROLLER_T(dynamics, cost, fb_controller, sampler, dt,
                                  max_iter, lambda, alpha);

    // auto controller_params = controller->getParams();
    // controller_params.dynamics_rollout_dim_ = dim3(64, 4, 1);
    // controller_params.cost_rollout_dim_ = dim3(64, 4, 1);
    // controller->setParams(controller_params);
  }

  ~Impl() {
    delete controller;
    delete cost;
    delete fb_controller;
    delete sampler;
  }

  Impl(const Impl &) = delete;
  Impl &operator=(const Impl &) = delete;

  ControlFrame compute_control(const std::array<float, 14> &s) {
    RacerSuspension::state_array curr_state = dynamics->getZeroState();
    RacerSuspension::state_array next_state = dynamics->getZeroState();
    RacerSuspension::state_array dot_state = dynamics->getZeroState();
    RacerSuspension::control_array control = controller->getControlSeq().block(
        0, 0, RacerSuspension::CONTROL_DIM, 1);
    RacerSuspension::output_array y;

    for (int i = 0; i < RacerSuspension::STATE_DIM; ++i) {
      curr_state(i) = s[i];
    }

    dynamics->step(curr_state, next_state, dot_state, control, y, 0.0f, dt);
    controller->computeControl(next_state, 1);
    dynamics->enforceConstraints(next_state, control);

    // Slide the controls down before the next optimisation.
    controller->slideControlSequence(1);
    return ControlFrame(control(0), control(1));
  }

  RacerSuspension *dynamics = nullptr;
  QuadraticCost<RacerSuspension> *cost = nullptr;
  SAMPLER_T *sampler = nullptr;
  FEEDBACK_T *fb_controller = nullptr;
  CONTROLLER_T *controller = nullptr;

  float dt = 0.02f;
  int max_iter = 1;
  float lambda = 0.25f;
  float alpha = 0.0f;
};

Mppi::Mppi() : impl_(std::make_unique<Impl>()) {}
Mppi::~Mppi() = default;

Mppi::ControlFrame Mppi::compute_control(const std::array<float, 14> &state) {
  return impl_->compute_control(state);
}