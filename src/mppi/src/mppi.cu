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

// F1TENTH vehicle, matching F1TENTH_VEHICLE_PARAMETERS in f1tenth_gym
// (f1tenth_gym/envs/dynamic_models/__init__.py).
constexpr float kMass = 3.74f;          // kg
constexpr float kLf = 0.15875f;         // CG to front axle, m
constexpr float kLr = 0.17145f;         // CG to rear axle, m
constexpr float kWheelBase = kLf + kLr; // 0.3302 m
constexpr float kTrackWidth = 0.31f;    // m
constexpr float kCgHeight = 0.074f;     // CG above ground, m
constexpr float kIz = 0.04712f;         // yaw inertia, kg m^2
constexpr float kMu = 1.0489f;          // tire friction coefficient
constexpr float kMaxAccel = 9.51f;      // m/s^2
constexpr float kWheelRadius = 0.058f;  // m
constexpr float kBodyHeight = 0.10f;    // only used for roll/pitch inertia, m

constexpr int S(RacerSuspensionParams::StateIndex i) {
  return static_cast<int>(i);
}
} // namespace

struct Mppi::Impl {
  Impl() {
    cudaStream_t stream;
    HANDLE_ERROR(cudaStreamCreate(&stream));

    // The GPU rollouts integrate with explicit Euler at dt = 0.05 s, so the
    // stiff parts of this model (springs, tire grip) are chosen for numerical
    // stability first, realism second. The sim is flat, so the suspension
    // only has to hold the car level, not be accurate.
    RacerSuspensionParams vp;
    vp.mass = kMass;
    vp.wheel_base = kWheelBase;
    vp.width = kTrackWidth;
    vp.height = kBodyHeight;
    vp.wheel_radius = kWheelRadius;
    vp.mu = kMu;

    // Heave ~8 rad/s, damping ratio ~0.7. Roll/pitch come out ~13 rad/s and
    // slightly overdamped. All stay well inside Euler's stability limit at
    // dt = 0.05. Real F1TENTH springs (~10x stiffer) would blow up here.
    for (int i = 0; i < 4; ++i) {
      vp.k_s[i] = 60.0f;  // N/m
      vp.c_s[i] = 10.5f;  // N s/m
    }

    // Lateral grip ramps from 0 to mu over v_slip of sideways slip. The
    // default 0.1 m/s makes the yaw mode ~7x too stiff for dt = 0.05. 1.0
    // keeps it stable at the cost of softer, understeery cornering.
    vp.v_slip = 1.0f;

    // Throttle +1 = full acceleration of the sim car.
    vp.c_t = kMaxAccel;
    vp.c_b = kMaxAccel;
    vp.c_v = 0.2f;
    vp.c_0 = 0.0f;

    // Steer command +1 = +s_max (left), first-order lag ~0.2 s. The RACER
    // default scale (-2.45) is negative, which flips left and right.
    vp.steer_command_angle_scale = 1.0f / Mppi::kMaxSteerRad;
    vp.steering_constant = 5.0f;

    // Recompute l_0, wheel positions and inertias from the values above,
    // then override what recalcParams() hard-codes for the RACER truck.
    vp.recalcParams();
    vp.cg_pos_wrt_base_link = make_float3(kLr, 0.0f, kCgHeight - kWheelRadius);
    vp.Jzz = kIz;

    dynamics = new RacerSuspension(vp, stream);
    auto ranges = dynamics->getControlRanges();
    ranges[0] = make_float2(-8, 8); // throttle/brake
    ranges[1] = make_float2(-8, 8); // steering
    dynamics->setControlRanges(ranges);
    dynamics->GPUSetup();

    using O = RacerSuspensionParams::OutputIndex;
    auto p = cost.getParams();
    for (int i = 0; i < RacerSuspension::OUTPUT_DIM; ++i) {
      p.s_coeffs[i] = 0.0f;
    }
    p.s_goal[static_cast<int>(O::BASELINK_VEL_B_X)] = 2.0f; // target speed, m/s
    p.s_coeffs[static_cast<int>(O::BASELINK_VEL_B_X)] = 10.0f;
    p.s_coeffs[static_cast<int>(O::OMEGA_Z)] =
        0.1f; // optional: discourage wobble
    cost.setParams(p);

    auto sampler_params = SAMPLER_T::SAMPLING_PARAMS_T();
    // 5.0 is too high goes towards bang bang control
    // for (int i = 0; i < RacerSuspension::CONTROL_DIM; i++) {
    //   sampler_params.std_dev[i] = 5.0;
    // }
    sampler = new SAMPLER_T(sampler_params);
    fb_controller = new FEEDBACK_T(dynamics, dt);
    controller = new CONTROLLER_T(dynamics, &cost, fb_controller, sampler, dt,
                                  max_iter, lambda, alpha);

    // auto controller_params = controller->getParams();
    // controller_params.dynamics_rollout_dim_ = dim3(64, 4, 1);
    // controller_params.cost_rollout_dim_ = dim3(64, 4, 1);
    // controller->setParams(controller_params);
  }

  ~Impl() {
    delete controller;
    delete fb_controller;
    delete sampler;
    delete dynamics;
  }

  Impl(const Impl &) = delete;
  Impl &operator=(const Impl &) = delete;

  ControlFrame compute_control(const std::array<float, 14> &s, float latency) {
    RacerSuspension::state_array curr = dynamics->getZeroState();
    RacerSuspension::state_array next = dynamics->getZeroState();
    RacerSuspension::state_array dot = dynamics->getZeroState();
    RacerSuspension::output_array y;

    for (int i = 0; i < RacerSuspension::STATE_DIM; ++i) {
      curr(i) = s[i];
    }

    // The sim is planar, so odometry Z is 0. Put the body at the height where
    // the springs hold it at rest (wheel radius + CG offset = CG height),
    // otherwise every rollout starts with the car dropping onto the ground.
    curr(S(RacerSuspensionParams::StateIndex::P_I_Z)) = kCgHeight;
    curr(S(RacerSuspensionParams::StateIndex::V_I_Z)) = 0.0f;

    latency = std::clamp(latency, 0.0f, 0.2f); // or a max_latency_sec param

    // Roll forward through the delay using the control already being applied
    for (float t = 0; t < latency; t += dt) {
      float h = std::min(dt, latency - t);
      dynamics->step(curr, next, dot, last_control_, y, t, h);
      dynamics->enforceConstraints(next, last_control_);
      curr = next;
    }

    controller->computeControl(curr, 1);
    RacerSuspension::control_array u = controller->getControlSeq().col(0);
    last_control_ = u;

    // Slide the controls down before the next optimisation.
    controller->slideControlSequence(1);
    return ControlFrame(u(0), u(1));
  }

  void set_cost_goal() {
    
  }

  RacerSuspension::control_array last_control_ =
      RacerSuspension::control_array::Zero();
  RacerSuspension *dynamics =
      nullptr;
  QuadraticCost<RacerSuspension> cost;
  SAMPLER_T *sampler = nullptr;
  FEEDBACK_T *fb_controller = nullptr;
  CONTROLLER_T *controller = nullptr;

  float dt = 0.05f;
  int max_iter = 1;
  float lambda = 0.25f;
  float alpha = 0.0f;
};

Mppi::Mppi() : impl_(std::make_unique<Impl>()) {}
Mppi::~Mppi() = default;

Mppi::ControlFrame Mppi::compute_control(const std::array<float, 14> &state,
                                         float latency) {
  return impl_->compute_control(state, latency);
}