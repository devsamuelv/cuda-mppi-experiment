#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_with_covariance.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "mppi.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace mppi {

struct State {
  rclcpp::Time stamp;
  float YAW{};
  float SPEED{};
  float STEER_ANGLE{};
  float X{}, Y{}, Z{};
  float V_I_X{}, V_I_Y{}, V_I_Z{};
  float ATTITUDE_QW{}, QX{}, QY{}, QZ{};
  float OMEGA_B_X{}, OMEGA_B_Y{}, OMEGA_B_Z{};
};

struct Control {
  double speed{};
  double steering_angle{};
};

struct Config {
  std::string odom_topic;
  std::string command_topic;
  int horizon_steps{};
  int num_samples{};
  double time_step_sec{};
  double temperature{};
  double control_rate_hz{};
  double compute_delay_sec{};
  double actuation_delay_sec{};
};

class MppiNode final : public rclcpp::Node {
public:
  MppiNode() : Node("mppi_node") {
    this->mppi = std::make_shared<Mppi>();
    config_.odom_topic =
        declare_parameter<std::string>("odom_topic", "/ego_racecar/odom");
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&MppiNode::publish_control, this, std::placeholders::_1));
    config_.command_topic =
        declare_parameter<std::string>("command_topic", "/drive");
    config_.horizon_steps = declare_parameter<int>("horizon_steps", 30);
    config_.num_samples = declare_parameter<int>("num_samples", 1000);
    config_.time_step_sec = declare_parameter<double>("time_step_sec", 0.05);
    config_.temperature = declare_parameter<double>("temperature", 1.0);
    config_.control_rate_hz =
        declare_parameter<double>("control_rate_hz", 20.0);
    validate_config();

    config_.compute_delay_sec =
        declare_parameter<double>("compute_delay_sec", 0.0);
    config_.actuation_delay_sec =
        declare_parameter<double>("actuation_delay_sec", 0.0);

    inital_pose_publisher_ =
        create_publisher<geometry_msgs::msg::PoseWithCovariance>("/initialpose",
                                                                 10);
    command_publisher_ =
        create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
            config_.command_topic, 10);
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
        config_.odom_topic, 10,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
          state_ = state_from_odometry(*message);
          has_state_ = true;
        });
    const auto timer_period =
        std::chrono::duration<double>(1.0 / config_.control_rate_hz);
    control_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
        [this]() {

        });

    geometry_msgs::msg::Pose pose;
    geometry_msgs::msg::PoseWithCovariance inital_pose;
    // pose.position.set__x(-84.85);
    // pose.position.set__y(-36.30);
    // inital_pose.set__pose(pose);

    inital_pose_publisher_->publish(inital_pose);

    RCLCPP_INFO(get_logger(),
                "MPPI scaffold ready: odom='%s', command='%s', "
                "horizon=%d, samples=%d",
                config_.odom_topic.c_str(), config_.command_topic.c_str(),
                config_.horizon_steps, config_.num_samples);
  }

private:
  static State state_from_odometry(const nav_msgs::msg::Odometry &odometry) {
    const auto &position = odometry.pose.pose.position;
    const auto &orientation = odometry.pose.pose.orientation;

    State state;
    state.X = position.x;
    state.Y = position.y;
    state.YAW = std::atan2(
        2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y * orientation.y +
                     orientation.z * orientation.z));

    state.ATTITUDE_QW = orientation.w;
    state.QX = orientation.x;
    state.QY = orientation.y;
    state.QZ = orientation.z;
    state.SPEED = odometry.twist.twist.linear.x;

    // Odometry twist is expressed in the body frame (child_frame_id).
    // The model wants linear velocity in the inertial frame, so rotate it by
    // the orientation: v_I = v + 2w(q x v) + 2 q x (q x v), q = (x, y, z).
    const auto &v_b = odometry.twist.twist.linear;
    const double qw = orientation.w, qx = orientation.x, qy = orientation.y,
                 qz = orientation.z;
    const double tx = 2.0 * (qy * v_b.z - qz * v_b.y);
    const double ty = 2.0 * (qz * v_b.x - qx * v_b.z);
    const double tz = 2.0 * (qx * v_b.y - qy * v_b.x);
    state.V_I_X = v_b.x + qw * tx + (qy * tz - qz * ty);
    state.V_I_Y = v_b.y + qw * ty + (qz * tx - qx * tz);
    state.V_I_Z = v_b.z + qw * tz + (qx * ty - qy * tx);

    // Angular velocity is already in the body frame, which is what the model
    // expects.
    state.OMEGA_B_X = odometry.twist.twist.angular.x;
    state.OMEGA_B_Y = odometry.twist.twist.angular.y;
    state.OMEGA_B_Z = odometry.twist.twist.angular.z;

    state.stamp = rclcpp::Time(odometry.header.stamp);
    return state;
  }

  void validate_config() const {
    if (config_.odom_topic.empty() || config_.command_topic.empty()) {
      throw std::invalid_argument(
          "odom_topic and command_topic must not be empty");
    }
    if (config_.horizon_steps <= 0 || config_.num_samples <= 0) {
      throw std::invalid_argument(
          "horizon_steps and num_samples must be positive");
    }
    if (!std::isfinite(config_.time_step_sec) || config_.time_step_sec <= 0.0 ||
        !std::isfinite(config_.temperature) || config_.temperature <= 0.0 ||
        !std::isfinite(config_.control_rate_hz) ||
        config_.control_rate_hz <= 0.0) {
      throw std::invalid_argument(
          "time_step_sec, temperature, and control_rate_hz must be finite and "
          "positive");
    }
  }

  Control compute_control(const State &state) const {
    /**
     * x, y, z, quat [w, x, y, z], vx_I, vy_I, vz_I, omega_x, omega_y, omega_z,
     * shaft angle, shaft angle velocity
     */
    std::array<float, 14> array = {
        state.X,         state.Y,          state.Z,         state.ATTITUDE_QW,
        state.QX,        state.QY,         state.QZ,        state.V_I_X,
        state.V_I_Y,     state.V_I_Z,      state.OMEGA_B_X, state.OMEGA_B_Y,
        state.OMEGA_B_Z, state.STEER_ANGLE};
    const float latency = static_cast<float>((now() - state.stamp).seconds()) +
                          config_.compute_delay_sec +
                          config_.actuation_delay_sec;

    Mppi::ControlFrame control_frame = mppi->compute_control(array, latency);

    RCLCPP_INFO(get_logger(), "MPPI control intr: steer='%f', speed='%f",
                control_frame.steer_cmd, control_frame.throttle);

    return {.speed = control_frame.throttle,
            .steering_angle = control_frame.steer_cmd * Mppi::kMaxSteerRad};
  }

  void
  publish_control(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) {
    const Control control = has_state_ ? compute_control(state_) : Control{};

    ackermann_msgs::msg::AckermannDriveStamped message;
    message.header.stamp = now();
    message.drive.speed = control.speed;
    message.drive.steering_angle = control.steering_angle;
    command_publisher_->publish(message);
  }

  Config config_;
  State state_;
  bool has_state_{false};
  std::shared_ptr<Mppi> mppi;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr
      command_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovariance>::SharedPtr
      inital_pose_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

} // namespace mppi

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mppi::MppiNode>());
  rclcpp::shutdown();
  return 0;
}