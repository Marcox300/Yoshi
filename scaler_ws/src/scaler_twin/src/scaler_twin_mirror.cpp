// Digital Twin Mirror Node (mode:=twin).
// Subscribes ONLY to the real ESP32 micro-ROS topics under /scaler/*:
//   /scaler/joint_states   (quantized crank angles, carriage, latch_servo, optional encoder slots)
//   /scaler/odom           (odom -> base_link planar pose)
//   /scaler/imu/data       (3D roll/pitch/yaw orientation, best-effort QoS)
//   /scaler/mission/state  (Int8 mission state telemetry)
//   /scaler/jump/state     (Int8 jump state telemetry)
// Solves the full 16-DOF planar 6-bar hexapod + latch kinematics in real time, drives the
// Gazebo ros2_control controllers, and broadcasts odom -> base_link TF for RViz2.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/int8.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "scaler_twin/hexapod_kinematics.hpp"

namespace scaler_twin
{

class ScalerTwinMirror : public rclcpp::Node
{
public:
  ScalerTwinMirror()
  : Node("scaler_twin_mirror")
  {
    use_imu_orientation_ = declare_parameter<bool>("use_imu_orientation", true);
    band_scale_ = declare_parameter<double>("band_force_scale", 1.0);

    mech_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/mechanism_position_controller/commands", 10);
    carriage_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/carriage_effort_controller/commands", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // Real ESP32 micro-ROS topics (/scaler/*)
    esp_joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/scaler/joint_states", 10,
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {on_esp_joints(*msg);});

    esp_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/scaler/odom", 10,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {on_esp_odom(*msg);});

    esp_imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/scaler/imu/data", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {on_esp_imu(*msg);});

    esp_mission_sub_ = create_subscription<std_msgs::msg::Int8>(
      "/scaler/mission/state", 10,
      [this](std_msgs::msg::Int8::ConstSharedPtr msg) {
        if (msg->data != last_mission_) {
          RCLCPP_INFO(
            get_logger(), "ESP32 mission state: %d (%s)",
            msg->data, mission_state_name(msg->data));
          last_mission_ = msg->data;
        }
      });

    esp_jump_sub_ = create_subscription<std_msgs::msg::Int8>(
      "/scaler/jump/state", 10,
      [this](std_msgs::msg::Int8::ConstSharedPtr msg) {
        if (msg->data != last_jump_) {
          RCLCPP_INFO(
            get_logger(), "ESP32 jump state: %d (%s)",
            msg->data, jump_state_name(msg->data));
          last_jump_ = msg->data;
        }
      });

    // Local Gazebo joint_states feedback for smooth PD tracking of carriage
    gz_joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        for (size_t i = 0; i < msg->name.size(); ++i) {
          if (msg->name[i] == "carriage") {
            if (i < msg->position.size()) {
              gz_carriage_pos_ = msg->position[i];
            }
            if (i < msg->velocity.size()) {
              gz_carriage_vel_ = msg->velocity[i];
            }
          }
        }
      });

    timer_ = create_wall_timer(
      std::chrono::milliseconds(10),
      [this]() {control_step();});

    RCLCPP_INFO(
      get_logger(),
      "Scaler Digital Twin Mirror active: listening to /scaler/* from micro-ROS ESP32");
  }

private:
  void on_esp_joints(const sensor_msgs::msg::JointState & msg)
  {
    for (size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
      const auto & n = msg.name[i];
      if (n == "crank_l") {
        target_crank_l_ = msg.position[i];
      } else if (n == "crank_r") {
        target_crank_r_ = msg.position[i];
      } else if (n == "carriage") {
        target_carriage_ = std::clamp(msg.position[i], -0.004, 0.081);
      } else if (n == "latch_servo") {
        target_servo_ = std::clamp(msg.position[i], -0.30, 1.20);
      }
    }
  }

  void on_esp_odom(const nav_msgs::msg::Odometry & msg)
  {
    odom_x_ = msg.pose.pose.position.x;
    odom_y_ = msg.pose.pose.position.y;
    odom_z_ = msg.pose.pose.position.z;
    if (!has_imu_ || !use_imu_orientation_) {
      qx_ = msg.pose.pose.orientation.x;
      qy_ = msg.pose.pose.orientation.y;
      qz_ = msg.pose.pose.orientation.z;
      qw_ = msg.pose.pose.orientation.w;
    }
    publish_tf();
  }

  void on_esp_imu(const sensor_msgs::msg::Imu & msg)
  {
    const double n2 = msg.orientation.w * msg.orientation.w +
      msg.orientation.x * msg.orientation.x +
      msg.orientation.y * msg.orientation.y +
      msg.orientation.z * msg.orientation.z;
    if (n2 > 0.1 && use_imu_orientation_) {
      qx_ = msg.orientation.x;
      qy_ = msg.orientation.y;
      qz_ = msg.orientation.z;
      qw_ = msg.orientation.w;
      has_imu_ = true;
      publish_tf();
    }
  }

  void publish_tf()
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now();
    tf.header.frame_id = "odom";
    tf.child_frame_id = "base_link";
    tf.transform.translation.x = odom_x_;
    tf.transform.translation.y = odom_y_;
    tf.transform.translation.z = odom_z_;
    tf.transform.rotation.x = qx_;
    tf.transform.rotation.y = qy_;
    tf.transform.rotation.z = qz_;
    tf.transform.rotation.w = qw_;
    tf_broadcaster_->sendTransform(tf);
  }

  void control_step()
  {
    const HexapodAngles hl = solve_hexapod_side(target_crank_l_);
    const HexapodAngles hr = solve_hexapod_side(target_crank_r_);
    const bool firing_or_airborne =
      last_jump_ == static_cast<int8_t>(JumpState::FIRING) ||
      last_jump_ == static_cast<int8_t>(JumpState::AIRBORNE) ||
      target_servo_ > 0.25 ||
      target_carriage_ > 0.040;
    const bool loading = last_jump_ == static_cast<int8_t>(JumpState::LOADING);

    double hook = 0.0;
    double force = -15.0;
    if (firing_or_airborne) {
      hook = 0.38;
      force = band_scale_ * latex_band_force_n(gz_carriage_pos_, true);
    } else if (loading || gz_carriage_pos_ > 0.005) {
      hook = (gz_carriage_pos_ > 0.001 && gz_carriage_pos_ < 0.010) ? 0.22 : 0.0;
      force = -12.0 - 10.0 * gz_carriage_vel_;
    }

    // Order matches mechanism_position_controller joints in scaler_controllers.yaml
    std_msgs::msg::Float64MultiArray cmd;
    cmd.data = {
      hl.crank, hl.mid, hl.conn, hl.rear, hl.front, hl.link_rear, hl.link_front,
      hr.crank, hr.mid, hr.conn, hr.rear, hr.front, hr.link_rear, hr.link_front,
      target_servo_, hook
    };
    mech_pub_->publish(cmd);

    std_msgs::msg::Float64MultiArray eff;
    eff.data = {std::clamp(force, -250.0, 250.0)};
    carriage_pub_->publish(eff);

    publish_tf();
  }

  bool use_imu_orientation_{true};
  bool has_imu_{false};
  double band_scale_{1.0};

  double target_crank_l_{0.0};
  double target_crank_r_{0.0};
  double target_carriage_{0.0};
  double target_servo_{0.0};

  double gz_carriage_pos_{0.0};
  double gz_carriage_vel_{0.0};

  double odom_x_{0.0};
  double odom_y_{0.0};
  double odom_z_{0.0};
  double qx_{0.0};
  double qy_{0.0};
  double qz_{0.0};
  double qw_{1.0};

  int8_t last_mission_{-1};
  int8_t last_jump_{-1};

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr mech_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr carriage_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr esp_joint_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr esp_odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr esp_imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr esp_mission_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr esp_jump_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr gz_joint_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace scaler_twin

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scaler_twin::ScalerTwinMirror>());
  rclcpp::shutdown();
  return 0;
}
