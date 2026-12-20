// Interactive CLI for the Scaler Digital Twin & Gazebo simulation (inspired by scara_cli).
// Reads telemetry from /scaler/* (works identically with simulation AND real ESP32!) and
// sends simulation control commands on /scaler/sim/cmd.

#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/string.hpp"

#include "scaler_twin/hexapod_kinematics.hpp"

static const char * HELP =
  "Scaler Digital Twin CLI. Commands:\n"
  "  start | button        Press virtual GPIO23 start/stop button (autonomous mission)\n"
  "  walk <v> <w>          Manual walk/turn duty in [-1..1] (e.g., walk 0.8 0.0)\n"
  "  stop                  Stop leg motors\n"
  "  park                  Park hexapod legs for jumping\n"
  "  load                  Rewind winch & latch carriage\n"
  "  fire                  Trip SG90 servo & launch jump\n"
  "  status                Print live /scaler/* telemetry (works with sim & real ESP32)\n"
  "  help | quit\n";

class ScalerCli : public rclcpp::Node
{
public:
  ScalerCli()
  : Node("scaler_cli")
  {
    cmd_pub_ = create_publisher<std_msgs::msg::String>("/scaler/sim/cmd", 10);

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/scaler/imu/data", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        const double qw = m->orientation.w, qx = m->orientation.x;
        const double qy = m->orientation.y, qz = m->orientation.z;
        roll_deg_ = std::atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy)) * 57.29578;
        pitch_deg_ = std::asin(std::clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0)) * 57.29578;
        yaw_deg_ = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)) * 57.29578;
      });

    range_l_sub_ = create_subscription<sensor_msgs::msg::Range>(
      "/scaler/range/left", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Range::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        tof_l_m_ = m->range;
      });

    range_r_sub_ = create_subscription<sensor_msgs::msg::Range>(
      "/scaler/range/right", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Range::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        tof_r_m_ = m->range;
      });

    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/scaler/joint_states", 10,
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {
          if (m->name[i] == "crank_l") {crank_l_ = m->position[i];}
          else if (m->name[i] == "crank_r") {crank_r_ = m->position[i];}
          else if (m->name[i] == "crank_l_slot") {crank_l_slot_ = static_cast<int>(std::lround(m->position[i]));}
          else if (m->name[i] == "crank_r_slot") {crank_r_slot_ = static_cast<int>(std::lround(m->position[i]));}
          else if (m->name[i] == "carriage") {carriage_ = m->position[i];}
          else if (m->name[i] == "latch_servo") {servo_ = m->position[i];}
        }
      });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/scaler/odom", 10,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        odom_x_ = m->pose.pose.position.x;
        odom_y_ = m->pose.pose.position.y;
        odom_z_ = m->pose.pose.position.z;
      });

    mission_sub_ = create_subscription<std_msgs::msg::Int8>(
      "/scaler/mission/state", 10,
      [this](std_msgs::msg::Int8::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        mission_ = m->data;
      });

    jump_sub_ = create_subscription<std_msgs::msg::Int8>(
      "/scaler/jump/state", 10,
      [this](std_msgs::msg::Int8::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        jump_ = m->data;
      });
  }

  void print_status()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    std::cout << std::fixed << std::setprecision(3)
              << "  mission : " << static_cast<int>(mission_) << " ("
              << scaler_twin::mission_state_name(mission_) << ")\n"
              << "  jump    : " << static_cast<int>(jump_) << " ("
              << scaler_twin::jump_state_name(jump_) << ")\n"
              << "  odom    : x=" << odom_x_ << " m, y=" << odom_y_ << " m, z=" << odom_z_ << " m\n"
              << std::setprecision(1)
              << "  imu     : roll=" << roll_deg_ << " deg, pitch=" << pitch_deg_
              << " deg, yaw=" << yaw_deg_ << " deg\n"
              << "  ToF     : left=" << (std::isfinite(tof_l_m_) ? tof_l_m_ * 1000.0 : -1.0)
              << " mm, right=" << (std::isfinite(tof_r_m_) ? tof_r_m_ * 1000.0 : -1.0) << " mm\n"
              << std::setprecision(3)
              << "  joints  : crank_l=" << crank_l_ << " rad, crank_r=" << crank_r_
              << " rad, slots L/R=" << crank_l_slot_ << "/" << crank_r_slot_ << " (0..19)"
              << ", carriage=" << carriage_ * 1000.0 << " mm, latch_servo="
              << servo_ * 57.29578 << " deg\n";
  }

  void send_cmd(const std::string & text)
  {
    if (cmd_pub_->get_subscription_count() == 0) {
      std::cout << "Warning: /scaler/sim/cmd has no subscribers (is scaler_sim_node running?)\n";
    }
    std_msgs::msg::String msg;
    msg.data = text;
    cmd_pub_->publish(msg);
  }

  void run_loop()
  {
    std::cout << HELP;
    std::string line;
    while (rclcpp::ok()) {
      std::cout << "scaler> " << std::flush;
      if (!std::getline(std::cin, line)) {
        break;
      }
      std::istringstream in(line);
      std::string cmd;
      if (!(in >> cmd)) {
        continue;
      }
      if (cmd == "quit" || cmd == "exit") {
        break;
      } else if (cmd == "help") {
        std::cout << HELP;
      } else if (cmd == "status") {
        print_status();
      } else if (cmd == "start" || cmd == "button" || cmd == "stop" ||
        cmd == "park" || cmd == "load" || cmd == "fire")
      {
        send_cmd(cmd == "start" ? "button" : cmd);
      } else if (cmd == "walk") {
        double v = 0.0, w = 0.0;
        if (!(in >> v >> w)) {
          std::cout << "Usage: walk <v> <w>  (each in -1..1)\n";
          continue;
        }
        std::ostringstream out;
        out << "walk " << v << " " << w;
        send_cmd(out.str());
      } else {
        std::cout << "Unknown command '" << cmd << "' (type help)\n";
      }
    }
  }

private:
  std::mutex mtx_;
  int8_t mission_{0};
  int8_t jump_{0};
  double odom_x_{0.0}, odom_y_{0.0}, odom_z_{0.0};
  double roll_deg_{0.0}, pitch_deg_{0.0}, yaw_deg_{0.0};
  double tof_l_m_{INFINITY}, tof_r_m_{INFINITY};
  double crank_l_{0.0}, crank_r_{0.0}, carriage_{0.0}, servo_{0.0};
  int crank_l_slot_{0}, crank_r_slot_{0};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_l_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_r_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr mission_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr jump_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ScalerCli>();
  std::thread spin_thread([node]() {rclcpp::spin(node);});
  node->run_loop();
  rclcpp::shutdown();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  return 0;
}
