// End-to-end test runner for the simulated Mission state machine.
// It does not drive the robot directly: it waits for INIT -> IDLE, presses the
// virtual button once, and observes the exact mission/jump states published by
// scaler_sim_node. All movement and jump decisions stay in scaler_sim_node.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/string.hpp"

#include "scaler_twin/hexapod_kinematics.hpp"

namespace scaler_twin
{

class ScalerTestJump : public rclcpp::Node
{
public:
  ScalerTestJump()
  : Node("scaler_test_jump")
  {
    start_on_idle_ = declare_parameter<bool>("start_on_idle", true);
    exit_when_done_ = declare_parameter<bool>("exit_when_done", true);
    telemetry_period_ = declare_parameter<double>("telemetry_period", 0.5);

    cmd_pub_ = create_publisher<std_msgs::msg::String>("/scaler/sim/cmd", 10);
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/scaler/imu/data", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        const auto & q = m->orientation;
        roll_deg_ = std::atan2(
          2.0 * (q.w * q.x + q.y * q.z),
          1.0 - 2.0 * (q.x * q.x + q.y * q.y)) * 57.29578;
        pitch_deg_ = std::asin(std::clamp(
          2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0)) * 57.29578;
        yaw_deg_ = std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z)) * 57.29578;
        ax_ = m->linear_acceleration.x;
        ay_ = m->linear_acceleration.y;
        az_ = m->linear_acceleration.z;
        has_imu_ = true;
      });
    range_l_sub_ = create_subscription<sensor_msgs::msg::Range>(
      "/scaler/range/left", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Range::ConstSharedPtr m) {
        tof_l_mm_ = std::isfinite(m->range) ? m->range * 1000.0 : -1.0;
        has_tof_l_ = true;
      });
    range_r_sub_ = create_subscription<sensor_msgs::msg::Range>(
      "/scaler/range/right", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Range::ConstSharedPtr m) {
        tof_r_mm_ = std::isfinite(m->range) ? m->range * 1000.0 : -1.0;
        has_tof_r_ = true;
      });
    mission_sub_ = create_subscription<std_msgs::msg::Int8>(
      "/scaler/mission/state", 10,
      [this](std_msgs::msg::Int8::ConstSharedPtr m) {
        if (mission_state_ != m->data) {
          mission_state_ = m->data;
          RCLCPP_INFO(get_logger(), "Mission: %s (%d)",
            mission_state_name(mission_state_), mission_state_);
        }
      });
    jump_sub_ = create_subscription<std_msgs::msg::Int8>(
      "/scaler/jump/state", 10,
      [this](std_msgs::msg::Int8::ConstSharedPtr m) {
        if (jump_state_ != m->data) {
          jump_state_ = m->data;
          RCLCPP_INFO(get_logger(), "Jump: %s (%d)",
            jump_state_name(jump_state_), jump_state_);
        }
      });

    start_time_ = now();
    last_telemetry_ = start_time_;
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {tick();});

    RCLCPP_INFO(get_logger(),
      "Mission test ready: waiting for simulated sensors and INIT -> IDLE; "
      "then pressing the virtual start button.");
  }

private:
  void send_button()
  {
    std_msgs::msg::String msg;
    msg.data = "button";
    cmd_pub_->publish(msg);
    button_sent_ = true;
    RCLCPP_INFO(get_logger(), "Virtual start button sent on /scaler/sim/cmd");
  }

  void print_telemetry()
  {
    const double t = (now() - start_time_).seconds();
    RCLCPP_INFO(get_logger(),
      "t=%.1fs | mission=%s | jump=%s | ToF L/R=%.0f/%.0f mm | "
      "IMU r/p/y=%+.1f/%+.1f/%+.1f deg | acc=(%+.2f,%+.2f,%+.2f)",
      t, mission_state_name(mission_state_), jump_state_name(jump_state_),
      tof_l_mm_, tof_r_mm_, roll_deg_, pitch_deg_, yaw_deg_, ax_, ay_, az_);
  }

  void tick()
  {
    if (!button_sent_ && start_on_idle_ &&
      mission_state_ == static_cast<int8_t>(MissionState::IDLE) &&
      has_imu_ && (has_tof_l_ || has_tof_r_))
    {
      send_button();
    }

    const auto now_time = now();
    if ((now_time - last_telemetry_).seconds() >= telemetry_period_) {
      print_telemetry();
      last_telemetry_ = now_time;
    }

    if (mission_state_ == static_cast<int8_t>(MissionState::DONE)) {
      if (!terminal_reported_) {
        RCLCPP_INFO(get_logger(), "MISSION COMPLETED: DONE");
        terminal_reported_ = true;
      }
      if (exit_when_done_) {
        rclcpp::shutdown();
      }
    } else if (mission_state_ == static_cast<int8_t>(MissionState::ERROR)) {
      if (!terminal_reported_) {
        RCLCPP_ERROR(get_logger(), "MISSION FAILED: ERROR");
        terminal_reported_ = true;
      }
      if (exit_when_done_) {
        rclcpp::shutdown();
      }
    }
  }

  bool start_on_idle_{true};
  bool exit_when_done_{true};
  bool button_sent_{false};
  bool terminal_reported_{false};
  bool has_imu_{false};
  bool has_tof_l_{false};
  bool has_tof_r_{false};
  double telemetry_period_{0.5};
  int8_t mission_state_{-1};
  int8_t jump_state_{-1};
  double tof_l_mm_{-1.0};
  double tof_r_mm_{-1.0};
  double roll_deg_{0.0}, pitch_deg_{0.0}, yaw_deg_{0.0};
  double ax_{0.0}, ay_{0.0}, az_{0.0};
  rclcpp::Time start_time_;
  rclcpp::Time last_telemetry_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_l_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_r_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr mission_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr jump_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace scaler_twin

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scaler_twin::ScalerTestJump>());
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
