#include "mppi_gpu.hpp"
#include <cmath>
#include "mppi/instantiations/cartpole_mppi/cartpole_mppi.cuh"

namespace {
using SAMPLER_T = mppi::sampling_distributions::GaussianDistribution<
    CartpoleDynamics::DYN_PARAMS_T>;
constexpr int kNumTimesteps = 100;
using FEEDBACK_T = DDPFeedback<CartpoleDynamics, kNumTimesteps>;
using CONTROLLER_T =
    VanillaMPPIController<CartpoleDynamics, CartpoleQuadraticCost, FEEDBACK_T,
                          kNumTimesteps, 2048>;
} // namespace

struct MppiGpu::Impl {
  Impl() {
    model = new CartpoleDynamics(1.0, 1.0, 1.0);
    cost = new CartpoleQuadraticCost;

    model->control_rngs_->x = -5;
    model->control_rngs_->y = 5;

    CartpoleQuadraticCostParams new_params;
    new_params.cart_position_coeff = 50;
    new_params.pole_angle_coeff = 200;
    new_params.cart_velocity_coeff = 10;
    new_params.pole_angular_velocity_coeff = 1;
    new_params.control_cost_coeff[0] = 0;
    new_params.terminal_cost_coeff = 0;
    new_params.desired_terminal_state[0] = 20;
    new_params.desired_terminal_state[1] = 0;
    new_params.desired_terminal_state[2] = M_PI;
    new_params.desired_terminal_state[3] = 0;
    cost->setParams(new_params);

    auto sampler_params = SAMPLER_T::SAMPLING_PARAMS_T();
    for (int i = 0; i < CartpoleDynamics::CONTROL_DIM; i++) {
      sampler_params.std_dev[i] = 5.0;
    }
    sampler = new SAMPLER_T(sampler_params);
    fb_controller = new FEEDBACK_T(model, dt);
    controller = new CONTROLLER_T(model, cost, fb_controller, sampler, dt,
                                  max_iter, lambda, alpha);

    auto controller_params = controller->getParams();
    controller_params.dynamics_rollout_dim_ = dim3(64, 4, 1);
    controller_params.cost_rollout_dim_ = dim3(64, 4, 1);
    controller->setParams(controller_params);
  }

  ~Impl() {
    delete controller;
    delete cost;
    delete model;
    delete fb_controller;
    delete sampler;
  }

  Impl(const Impl &) = delete;
  Impl &operator=(const Impl &) = delete;

  float compute_control(const std::array<float, 4> &s) {
    CartpoleDynamics::state_array state = model->getZeroState();
    for (int i = 0; i < CartpoleDynamics::STATE_DIM; ++i) {
      state(i) = s[i];
    }

    controller->computeControl(state, 1);

    CartpoleDynamics::control_array control = controller->getControlSeq().block(
        0, 0, CartpoleDynamics::CONTROL_DIM, 1);
    model->enforceConstraints(state, control);

    // Slide the controls down before the next optimisation.
    controller->slideControlSequence(1);
    return control(0);
  }

  CartpoleDynamics *model = nullptr;
  CartpoleQuadraticCost *cost = nullptr;
  SAMPLER_T *sampler = nullptr;
  FEEDBACK_T *fb_controller = nullptr;
  CONTROLLER_T *controller = nullptr;

  float dt = 0.02f;
  int max_iter = 1;
  float lambda = 0.25f;
  float alpha = 0.0f;
};

MppiGpu::MppiGpu() : impl_(std::make_unique<Impl>()) {}
MppiGpu::~MppiGpu() = default;

float MppiGpu::compute_control(const std::array<float, 4> &state) {
  return impl_->compute_control(state);
}