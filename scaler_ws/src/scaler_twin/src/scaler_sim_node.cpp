// Gazebo Physics Simulation + Virtual ESP32 Firmware Node (mode:=sim).
//
// 1. Publishes the EXACT 7 micro-ROS topics of scaler_firmware (RosBridge.cpp):
//      /scaler/imu/data        sensor_msgs/msg/Imu         (frame_id: imu_link, best_effort, 50 Hz)
//      /scaler/range/left      sensor_msgs/msg/Range       (frame_id: tof_left_link, best_effort, 10 Hz)
//      /scaler/range/right     sensor_msgs/msg/Range       (frame_id: tof_right_link, best_effort, 10 Hz)
//      /scaler/joint_states    sensor_msgs/msg/JointState  (four joints + two encoder slots, 12.5 Hz)
//      /scaler/odom            nav_msgs/msg/Odometry       (odom -> base_link, 10 Hz) + TF
//      /scaler/mission/state   std_msgs/msg/Int8           (0..12, 2 Hz + on change)
//      /scaler/jump/state      std_msgs/msg/Int8           (0..6, 2 Hz + on change)
//
// 2. Drives the Gazebo ros2_control actuators:
//      - mechanism_position_controller: 2 N20 cranks (100 rpm max, pi phase-locked) +
//        12 analytical 6-bar hexapod linkage joints + latch_servo + hook_joint.
//      - carriage_effort_controller: physical latch hold force when READY, neo-Hookean
//        latex band thrust force (~100 N) when FIRING/AIRBORNE, and winch pull when LOADING.
//
// 3. Implements the exact autonomous stair-climbing mission of scaler_firmware (Mission.cpp)
//    plus manual CLI (/scaler/sim/cmd) and Twist teleop (/cmd_vel).
//
// 4. SIMULATION-ONLY extension: after ALIGN the robot verifies that the obstacle is really a flat
//    wall (stairs) by rotating in place (SCAN). If the ToF readings are not coherent with a flat
//    wall, it sidesteps (SIDESTEP) and approaches again.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "scaler_twin/hexapod_kinematics.hpp"

namespace scaler_twin
{

constexpr int kEncoderHolesPerRev = 20;

int encoder_slot(double angle_rad)
{
  const auto ticks = static_cast<long long>(std::llround(
      angle_rad * static_cast<double>(kEncoderHolesPerRev) / (2.0 * M_PI)));
  return static_cast<int>((ticks % kEncoderHolesPerRev + kEncoderHolesPerRev) % kEncoderHolesPerRev);
}

// Constants matching scaler_firmware/include/scaler/config.hpp & Javi/sim/params.py
namespace cfg
{
constexpr double TOF_MAX_MM = 1200.0;
constexpr double TOF_SEPARATION_MM = 80.0;
constexpr double TOF_FRONT_OFFSET_MM = 5.4;
constexpr double TOF_FILTER = 0.5;
constexpr double OBSTACLE_MM = 250.0;
constexpr double RISER_DETECT_MM = 350.0;
constexpr double RISER_DIFF_MM = 60.0;
constexpr double FIRE_GAP_MIN_MM = 180.0;
constexpr double FIRE_GAP_MAX_MM = 210.0;
constexpr double ALIGN_ANGLE_TOL_RAD = 0.05;
constexpr int ALIGN_STABLE_CYCLES = 8;
constexpr double APPROACH_TIMEOUT_S = 90.0;
constexpr double AVOID_MIN_TURN_S = 0.50;
constexpr double AVOID_TURN_TIMEOUT_S = 6.0;
constexpr double AVOID_FWD_S = 1.50;
constexpr double ALIGN_TIMEOUT_S = 25.0;
constexpr double PARK_TIMEOUT_S = 10.0;
constexpr double ARM_TIMEOUT_S = 25.0;
constexpr double FLIGHT_TIMEOUT_S = 2.0;
constexpr double LAND_SETTLE_S = 1.0;
constexpr double REWIND_TIMEOUT_S = 25.0;
constexpr bool USE_YAW_HOLD = true;

constexpr double N20_MAX_RAD_S = 100.0 * 2.0 * 3.141592653589793 / 60.0;  // 100 rpm = 10.472 rad/s
constexpr double PHASE_RAD = 3.141592653589793;
constexpr double PHASE_KP = 1.5;
constexpr double PARK_CRANK_RAD = 0.0;
constexpr double PARK_DUTY = 0.6;
constexpr double PARK_TOL_RAD = 0.05;

constexpr double CRUISE = 0.80;
constexpr double SLOW = 0.45;
constexpr double TURN = 0.60;
constexpr double YAW_HOLD_KP = 0.8;
constexpr double YAW_HOLD_MAX = 0.3;

constexpr double SERVO_FIRE_RAD = 35.0 * 3.141592653589793 / 180.0;       // +35 deg
constexpr double SERVO_SPEED_RAD_S = 10.5;                                // SG90: 0.1 s / 60 deg
constexpr double FIRE_HOLD_S = 0.30;
constexpr double WINCH_SPEED_M_S = 0.030;                                 // ~2.7 s full rewind
constexpr double WINCH_SLACK_S = 0.40;
constexpr double WINCH_SETTLE_S = 0.25;
constexpr double CARRIAGE_STROKE_M = 0.081;
constexpr double LAND_MAX_TILT_DEG = 35.0;

// ---- Stair verification (SCAN) & sidestep (SIDESTEP): simulation only ----
constexpr double SCAN_ANGLE_RAD = 25.0 * 3.141592653589793 / 180.0;
constexpr double SCAN_YAW_TOL_RAD = 0.05;
constexpr int SCAN_SETTLE_CYCLES = 20;        // 0.4 s parado antes de medir (50 Hz)
constexpr double SCAN_TOL_MM = 35.0;
constexpr double TOF_X_MM = 71.5;             // posicion x de los ToF respecto a base_link
constexpr double SCAN_TIMEOUT_S = 40.0;
constexpr double SIDESTEP_TURN_RAD = 1.5707963267948966;
constexpr double SIDESTEP_PHASE_TIMEOUT_S = 20.0;
constexpr int MAX_SIDESTEPS = 3;
}  // namespace cfg

struct ObstacleInfo
{
  double dist_left{cfg::TOF_MAX_MM};
  double dist_right{cfg::TOF_MAX_MM};
  double min_dist{cfg::TOF_MAX_MM};
  double gap_mm{cfg::TOF_MAX_MM};
  double angle{0.0};
  bool blocked{false};
  bool looks_like_riser{false};
};

class ScalerSimNode : public rclcpp::Node
{
public:
  ScalerSimNode()
  : Node("scaler_sim_node")
  {
    stairs_expected_ = declare_parameter<bool>("stairs_expected", true);
    auto_esp32_mirror_ = declare_parameter<bool>("auto_esp32_mirror", true);
    band_scale_ = declare_parameter<double>("band_force_scale", 1.0);
    verify_stairs_ = declare_parameter<bool>("verify_stairs", true);
    sidestep_dist_m_ = declare_parameter<double>("sidestep_dist_m", 0.22);
    // Sesgo "fisico" inyectado en cada ToF (mm) y compensacion por software (mm).
    // Lectura usada por la mision = medida + bias - cal.
    tof_bias_l_mm_ = declare_parameter<double>("tof_bias_left_mm", 0.0);
    tof_bias_r_mm_ = declare_parameter<double>("tof_bias_right_mm", 0.0);
    tof_cal_l_mm_ = declare_parameter<double>("tof_cal_left_mm", 0.0);
    tof_cal_r_mm_ = declare_parameter<double>("tof_cal_right_mm", 0.0);
    tof_noise_l_stddev_mm_ = declare_parameter<double>("tof_noise_left_stddev_mm", 0.0);
    tof_noise_r_stddev_mm_ = declare_parameter<double>("tof_noise_right_stddev_mm", 0.0);
    const auto tof_noise_seed = declare_parameter<int64_t>("tof_noise_seed", 1);
    if (tof_noise_l_stddev_mm_ < 0.0 || tof_noise_r_stddev_mm_ < 0.0) {
      throw std::invalid_argument("ToF noise standard deviations must be >= 0 mm");
    }
    tof_rng_l_.seed(static_cast<std::mt19937::result_type>(tof_noise_seed));
    tof_rng_r_.seed(static_cast<std::mt19937::result_type>(tof_noise_seed + 1));
    init_sensor_timeout_s_ = declare_parameter<double>("init_sensor_timeout_s", 5.0);

    // Internal Gazebo actuators
    mech_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/mechanism_position_controller/commands", 10);
    carriage_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/carriage_effort_controller/commands", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // Exact 7 micro-ROS topics of scaler_firmware (/scaler/*)
    pub_imu_ = create_publisher<sensor_msgs::msg::Imu>(
      "/scaler/imu/data", rclcpp::SensorDataQoS());
    pub_range_l_ = create_publisher<sensor_msgs::msg::Range>(
      "/scaler/range/left", rclcpp::SensorDataQoS());
    pub_range_r_ = create_publisher<sensor_msgs::msg::Range>(
      "/scaler/range/right", rclcpp::SensorDataQoS());
    pub_joint_ = create_publisher<sensor_msgs::msg::JointState>("/scaler/joint_states", 10);
    pub_odom_ = create_publisher<nav_msgs::msg::Odometry>("/scaler/odom", 10);
    pub_mission_ = create_publisher<std_msgs::msg::Int8>("/scaler/mission/state", 10);
    pub_jump_ = create_publisher<std_msgs::msg::Int8>("/scaler/jump/state", 10);

    // Gazebo sensor subscriptions
    gz_imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/scaler/gz/imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_gz_imu(*m);});

    gz_tof_l_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scaler/gz/tof_left_scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
        tof_l_mm_ = noisy_scan_to_mm(*m, tof_noise_l_stddev_mm_, tof_rng_l_);
        tof_l_ok_ = true;
      });

    gz_tof_r_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scaler/gz/tof_right_scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
        tof_r_mm_ = noisy_scan_to_mm(*m, tof_noise_r_stddev_mm_, tof_rng_r_);
        tof_r_ok_ = true;
      });

    gz_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/scaler/gz/odom_gt", 10,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        latest_odom_ = *m;
        odom_ok_ = true;
      });

    gz_joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        for (size_t i = 0; i < m->name.size(); ++i) {
          if (m->name[i] == "carriage") {
            if (i < m->position.size()) {carriage_pos_ = m->position[i];}
            if (i < m->velocity.size()) {carriage_vel_ = m->velocity[i];}
          } else if (!joints_ok_ && m->name[i] == "crank_l" && i < m->position.size()) {
            crank_l_ = m->position[i];
          } else if (!joints_ok_ && m->name[i] == "crank_r" && i < m->position.size()) {
            crank_r_ = m->position[i];
          }
        }
        joints_ok_ = true;
      });

    // CLI & teleop inputs
    cmd_sub_ = create_subscription<std_msgs::msg::String>(
      "/scaler/sim/cmd", 10,
      [this](std_msgs::msg::String::ConstSharedPtr m) {on_cmd(m->data);});

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        manual_override_ = true;
        const double v = std::clamp(m->linear.x / 0.10, -1.0, 1.0);
        const double w = std::clamp(m->angular.z / 0.60, -1.0, 1.0);
        if (std::fabs(v) < 1e-3 && std::fabs(w) < 1e-3) {
          drive_stop();
        } else {
          hold_phase_ = true;
          drive_vw(v, w);
        }
      });

    // Start latched & ready on the floor (just as exported from jordan.FCStd)
    jump_state_ = JumpState::READY;
    mission_state_ = MissionState::INIT;

    // External ESP32 subscriptions (used when auto_esp32_mirror:=true detects an ESP32 on /scaler/*)
    rclcpp::SubscriptionOptions ext_opts;
    ext_opts.ignore_local_publications = true;

    esp_joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/scaler/joint_states", 10,
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        if (!auto_esp32_mirror_ || !esp32_mirror_active_) {
          return;
        }
        for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {
          const auto & n = m->name[i];
          if (n == "crank_l") {
            esp_crank_l_ = m->position[i];
          } else if (n == "crank_r") {
            esp_crank_r_ = m->position[i];
          } else if (n == "carriage") {
            esp_carriage_ = std::clamp(m->position[i], -0.004, cfg::CARRIAGE_STROKE_M);
          } else if (n == "latch_servo") {
            esp_servo_ = std::clamp(m->position[i], -0.30, 1.20);
          }
        }
      },
      ext_opts);

    esp_jump_sub_ = create_subscription<std_msgs::msg::Int8>(
      "/scaler/jump/state", 10,
      [this](std_msgs::msg::Int8::ConstSharedPtr m) {
        if (!auto_esp32_mirror_) {
          return;
        }
        if (m->data != esp_jump_state_) {
          esp_jump_state_ = m->data;
          if (esp32_mirror_active_) {
            RCLCPP_INFO(
              get_logger(), "ESP32 jump state: %d (%s)",
              m->data, jump_state_name(m->data));
          }
        }
      },
      ext_opts);

    esp_mission_sub_ = create_subscription<std_msgs::msg::Int8>(
      "/scaler/mission/state", 10,
      [this](std_msgs::msg::Int8::ConstSharedPtr m) {
        if (!auto_esp32_mirror_) {
          return;
        }
        if (m->data != esp_mission_state_) {
          esp_mission_state_ = m->data;
          if (esp32_mirror_active_) {
            RCLCPP_INFO(
              get_logger(), "ESP32 mission state: %d (%s)",
              m->data, mission_state_name(m->data));
          }
        }
      },
      ext_opts);

    // 200 Hz control & physics loop (uses ROS / Gazebo sim clock when use_sim_time:=true)
    last_time_ = now();
    timer_ = create_timer(
      std::chrono::milliseconds(5),
      [this]() {step_loop();});

    RCLCPP_INFO(
      get_logger(),
      "scaler_sim_node started: publishing /scaler/* telemetry & driving Gazebo physics "
      "(verify_stairs=%d)", verify_stairs_);
  }

private:
  static double scan_to_mm(const sensor_msgs::msg::LaserScan & scan)
  {
    double best = std::numeric_limits<double>::infinity();
    for (float r : scan.ranges) {
      if (std::isfinite(r) && r >= scan.range_min && r <= 1.20f) {
        best = std::min(best, static_cast<double>(r));
      }
    }
    return std::isfinite(best) ? best * 1000.0 : -1.0;
  }

  static double noisy_scan_to_mm(
    const sensor_msgs::msg::LaserScan & scan, double stddev_mm, std::mt19937 & rng)
  {
    const double measured_mm = scan_to_mm(scan);
    if (measured_mm < 0.0 || stddev_mm == 0.0) {
      return measured_mm;
    }
    std::normal_distribution<double> noise(0.0, stddev_mm);
    return std::clamp(
      measured_mm + noise(rng), static_cast<double>(scan.range_min * 1000.0),
      static_cast<double>(cfg::TOF_MAX_MM));
  }

  void on_gz_imu(const sensor_msgs::msg::Imu & m)
  {
    latest_imu_ = m;
    latest_imu_.header.frame_id = "imu_link";
    for (int i : {0, 4, 8}) {
      latest_imu_.orientation_covariance[i] = 0.02;
      latest_imu_.angular_velocity_covariance[i] = 0.01;
      latest_imu_.linear_acceleration_covariance[i] = 0.1;
    }
    const double qw = m.orientation.w, qx = m.orientation.x;
    const double qy = m.orientation.y, qz = m.orientation.z;
    roll_ = std::atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy));
    pitch_ = std::asin(std::clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0));
    yaw_ = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
    const double cz = 1.0 - 2.0 * (qx * qx + qy * qy);
    tilt_rad_ = std::acos(std::clamp(cz, -1.0, 1.0));

    const double ax = m.linear_acceleration.x;
    const double ay = m.linear_acceleration.y;
    const double az = m.linear_acceleration.z;
    const double a_g = std::sqrt(ax * ax + ay * ay + az * az) / 9.80665;
    if (a_g > 2.2) {
      impact_latched_ = true;
    }
    imu_ok_ = true;
  }

  void on_cmd(const std::string & line)
  {
    std::istringstream in(line);
    std::string cmd;
    if (!(in >> cmd)) {
      return;
    }
    if (cmd == "button" || cmd == "start") {
      manual_override_ = false;
      press_req_ = true;
      RCLCPP_INFO(get_logger(), "Virtual mission button pressed");
    } else if (cmd == "stop") {
      manual_override_ = true;
      drive_stop();
      RCLCPP_INFO(get_logger(), "Manual STOP");
    } else if (cmd == "park") {
      manual_override_ = true;
      drive_park();
      RCLCPP_INFO(get_logger(), "Manual PARK legs");
    } else if (cmd == "load") {
      request_load();
      RCLCPP_INFO(get_logger(), "Manual LOAD winch");
    } else if (cmd == "fire") {
      request_fire();
      RCLCPP_INFO(get_logger(), "Manual FIRE jump!");
    } else if (cmd == "walk") {
      double v = 0.0, w = 0.0;
      if (in >> v >> w) {
        manual_override_ = true;
        hold_phase_ = true;
        drive_vw(std::clamp(v, -1.0, 1.0), std::clamp(w, -1.0, 1.0));
        RCLCPP_INFO(get_logger(), "Manual WALK v=%.2f w=%.2f", v, w);
      }
    }
  }

  // ---------------- DriveTrain (matching scaler_firmware/src/scaler/DriveTrain.cpp) ----------------
  enum class DriveMode { STOP, TANK, PARK };

  void drive_stop()
  {
    drive_mode_ = DriveMode::STOP;
    cmd_l_ = cmd_r_ = 0.0;
  }

  void drive_vw(double v, double w)
  {
    double l = v - w;
    double r = v + w;
    const double m = std::max(std::fabs(l), std::fabs(r));
    if (m > 1.0) {
      l /= m;
      r /= m;
    }
    drive_mode_ = DriveMode::TANK;
    cmd_l_ = std::clamp(l, -1.0, 1.0);
    cmd_r_ = std::clamp(r, -1.0, 1.0);
  }

  void drive_park()
  {
    if (drive_mode_ != DriveMode::PARK) {
      legs_parked_ = false;
      park_stable_ticks_ = 0;
    }
    drive_mode_ = DriveMode::PARK;
  }

  static double park_duty(double q)
  {
    const double e = wrap_pi(cfg::PARK_CRANK_RAD - q);
    if (std::fabs(e) < 0.25) {
      return std::clamp(e / 0.10, -1.0, 1.0) * cfg::PARK_DUTY;
    }
    return cfg::PARK_DUTY;
  }

  // Gira en sitio hasta el yaw absoluto 'target'. Devuelve true cuando esta dentro de la tolerancia.
  bool turn_to_yaw(double target, double tol)
  {
    const double e = wrap_pi(target - yaw_);
    if (std::fabs(e) < tol) {
      drive_stop();
      return true;
    }
    const double mag = std::clamp(2.0 * std::fabs(e), 0.25, 0.5);
    drive_vw(0.0, e > 0.0 ? mag : -mag);
    return false;
  }

  // Comprueba si las lecturas ToF son coherentes con un muro plano visto con el robot girado 'a' rad.
  bool scan_matches(double a, const ObstacleInfo & ob) const
  {
    const double W = scan_m0_mm_ + cfg::TOF_X_MM;
    const double ca = std::max(std::cos(a), 0.3);
    const double m_exp = W / ca - cfg::TOF_X_MM;
    const double dl = 0.5 * cfg::TOF_SEPARATION_MM * std::tan(a);
    return std::fabs(ob.dist_left - (m_exp + dl)) < cfg::SCAN_TOL_MM &&
           std::fabs(ob.dist_right - (m_exp - dl)) < cfg::SCAN_TOL_MM;
  }

  void update_drivetrain(double dt)
  {
    double duty_l = 0.0;
    double duty_r = 0.0;

    switch (drive_mode_) {
      case DriveMode::STOP:
        duty_l = duty_r = 0.0;
        break;
      case DriveMode::TANK: {
          duty_l = cmd_l_;
          duty_r = cmd_r_;
          if (hold_phase_ && std::fabs(duty_l - duty_r) < 1e-4 && std::fabs(duty_l) > 1e-4) {
            const double e = wrap_pi(crank_l_ - crank_r_ + cfg::PHASE_RAD) *
              (duty_l > 0.0 ? 1.0 : -1.0);
            const double k = std::clamp(cfg::PHASE_KP * e, -0.6, 0.6);
            duty_l *= 1.0 - std::max(k, 0.0);
            duty_r *= 1.0 + std::min(k, 0.0);
          }
          break;
        }
      case DriveMode::PARK: {
          duty_l = park_duty(crank_l_);
          duty_r = park_duty(crank_r_);
          const bool ok =
            std::fabs(wrap_pi(cfg::PARK_CRANK_RAD - crank_l_)) < cfg::PARK_TOL_RAD &&
            std::fabs(wrap_pi(cfg::PARK_CRANK_RAD - crank_r_)) < cfg::PARK_TOL_RAD;
          park_stable_ticks_ = ok ? park_stable_ticks_ + 1 : 0;
          legs_parked_ = park_stable_ticks_ >= 40;  // 0.20 s at 200 Hz
          break;
        }
    }

    crank_l_ += duty_l * cfg::N20_MAX_RAD_S * dt;
    crank_r_ += duty_r * cfg::N20_MAX_RAD_S * dt;
  }

  // ---------------- JumpMechanism + Latex Band Physics ----------------
  void set_jump_state(JumpState s)
  {
    if (jump_state_ != s) {
      RCLCPP_INFO(
        get_logger(), "JumpState: %s -> %s",
        jump_state_name(static_cast<int8_t>(jump_state_)),
        jump_state_name(static_cast<int8_t>(s)));
      jump_state_ = s;
      jump_t_ = 0.0;
      publish_states_now();
    }
  }

  void request_load()
  {
    if (jump_state_ == JumpState::UNKNOWN || jump_state_ == JumpState::AIRBORNE ||
      jump_state_ == JumpState::FAULT || carriage_pos_ > 0.005)
    {
      winch_target_m_ = std::clamp(carriage_pos_, 0.0, cfg::CARRIAGE_STROKE_M);
      servo_target_ = 0.0;
      set_jump_state(JumpState::LOADING);
    }
  }

  void request_fire()
  {
    if (jump_state_ == JumpState::READY) {
      servo_target_ = cfg::SERVO_FIRE_RAD;
      set_jump_state(JumpState::FIRING);
    }
  }

  void abort_jump()
  {
    servo_target_ = 0.0;
    hook_pos_ = 0.0;
    set_jump_state(JumpState::FAULT);
  }

  double update_jump_and_effort(double dt)
  {
    jump_t_ += dt;

    // Ramp SG90 servo at realistic speed
    const double dmax = cfg::SERVO_SPEED_RAD_S * dt;
    servo_pos_ += std::clamp(servo_target_ - servo_pos_, -dmax, dmax);

    double effort_n = 0.0;

    switch (jump_state_) {
      case JumpState::READY: {
          hook_pos_ = 0.0;
          // Constant upward hold against the URDF lower=0.0 hard stop (zero discrete oscillation)
          effort_n = -15.0;
          break;
        }
      case JumpState::FIRING: {
          // Once SG90 horn swings > ~4 deg (0.07 rad), hook opens and bands shoot carriage down!
          if (servo_pos_ < 0.07) {
            hook_pos_ = servo_pos_;
            effort_n = -15.0;
          } else {
            hook_pos_ = 0.38;
            effort_n = band_scale_ * latex_band_force_n(carriage_pos_, true);
          }
          if (jump_t_ >= cfg::FIRE_HOLD_S) {
            servo_target_ = 0.0;
            set_jump_state(JumpState::AIRBORNE);
          }
          break;
        }
      case JumpState::AIRBORNE:
      case JumpState::UNKNOWN: {
          hook_pos_ = (carriage_pos_ < 0.003) ? 0.0 : 0.15;
          effort_n = (jump_state_ == JumpState::AIRBORNE) ?
            band_scale_ * latex_band_force_n(carriage_pos_, true) : 0.0;
          break;
        }
      case JumpState::LOADING: {
          servo_target_ = 0.0;
          hook_pos_ = (carriage_pos_ > 0.001 && carriage_pos_ < 0.010) ? 0.22 : 0.0;
          // Winch pulls 76 g carriage smoothly back up to the latch stop (q = 0.0 m)
          effort_n = -12.0 - 10.0 * carriage_vel_;
          if (carriage_pos_ <= 0.0015 && jump_t_ > 0.4) {
            set_jump_state(JumpState::SLACKING);
          } else if (jump_t_ > 12.0) {
            set_jump_state(JumpState::FAULT);
          }
          break;
        }
      case JumpState::SLACKING: {
          hook_pos_ = 0.0;
          effort_n = -15.0;
          if (jump_t_ >= cfg::WINCH_SLACK_S + cfg::WINCH_SETTLE_S) {
            set_jump_state(JumpState::READY);
          }
          break;
        }
      case JumpState::FAULT: {
          hook_pos_ = 0.0;
          effort_n = 0.0;
          break;
        }
    }

    return std::clamp(effort_n, -250.0, 250.0);
  }

  // ---------------- ObstacleDetector & Mission (matching Mission.cpp) ----------------
  ObstacleInfo evaluate_obstacles()
  {
    // Bias/calibracion solo a lecturas validas y ANTES del filtro IIR
    auto fix = [](double mm, double bias, double cal) {
        if (mm < 0.0) {return cfg::TOF_MAX_MM;}
        return std::clamp(mm + bias - cal, 0.0, cfg::TOF_MAX_MM);
      };
    const double rl = fix(tof_l_mm_, tof_bias_l_mm_, tof_cal_l_mm_);
    const double rr = fix(tof_r_mm_, tof_bias_r_mm_, tof_cal_r_mm_);
    if (!tof_filter_init_) {
      fl_mm_ = rl;
      fr_mm_ = rr;
      tof_filter_init_ = true;
    }
    fl_mm_ += cfg::TOF_FILTER * (rl - fl_mm_);
    fr_mm_ += cfg::TOF_FILTER * (rr - fr_mm_);

    ObstacleInfo o;
    o.dist_left = fl_mm_;
    o.dist_right = fr_mm_;
    o.min_dist = std::min(fl_mm_, fr_mm_);
    o.gap_mm = 0.5 * (fl_mm_ + fr_mm_) - cfg::TOF_FRONT_OFFSET_MM;
    o.angle = std::atan2(fl_mm_ - fr_mm_, cfg::TOF_SEPARATION_MM);
    o.blocked = (fl_mm_ < cfg::OBSTACLE_MM) || (fr_mm_ < cfg::OBSTACLE_MM);
    o.looks_like_riser =
      (fl_mm_ < cfg::RISER_DETECT_MM) &&
      (fr_mm_ < cfg::RISER_DETECT_MM) &&
      (std::fabs(fl_mm_ - fr_mm_) < cfg::RISER_DIFF_MM);
    return o;
  }

  void set_mission_state(MissionState s)
  {
    if (mission_state_ != s) {
      RCLCPP_INFO(
        get_logger(), "MissionState: %s -> %s",
        mission_state_name(static_cast<int8_t>(mission_state_)),
        mission_state_name(static_cast<int8_t>(s)));
      mission_state_ = s;
      mission_t_ = 0.0;
      mission_entry_ = true;
      publish_states_now();
    }
  }

  void update_mission(double dt)
  {
    if (press_req_) {
      press_req_ = false;
      if (mission_state_ == MissionState::IDLE) {
        sidestep_count_ = 0;
        set_mission_state(MissionState::APPROACH);
      } else if (mission_state_ == MissionState::DONE ||
        mission_state_ == MissionState::ERROR)
      {
        // Limpiar FAULT: si no, el chequeo de fallo de salto devuelve a ERROR de inmediato
        if (jump_state_ == JumpState::FAULT) {
          jump_state_ = JumpState::UNKNOWN;
        }
        set_mission_state(MissionState::INIT);
      } else if (mission_state_ != MissionState::INIT) {
        RCLCPP_WARN(get_logger(), "Mission stopped by button");
        set_mission_state(MissionState::ERROR);
      }
    }

    if (manual_override_) {
      return;
    }

    const ObstacleInfo ob = evaluate_obstacles();
    const bool entry = mission_entry_;
    mission_entry_ = false;
    mission_t_ += dt;

    if (mission_state_ != MissionState::ERROR && jump_state_ == JumpState::FAULT) {
      RCLCPP_ERROR(get_logger(), "Jump mechanism fault");
      set_mission_state(MissionState::ERROR);
      return;
    }

    switch (mission_state_) {
      case MissionState::INIT:
        if (entry) {
          drive_stop();
          init_load_sent_ = false;
          tof_filter_init_ = false;
        }
        if (!init_load_sent_) {
          if (!imu_ok_ || !tof_l_ok_ || !tof_r_ok_) {
            if (mission_t_ > init_sensor_timeout_s_) {
              RCLCPP_ERROR(
                get_logger(), "Sensors unavailable (imu=%d tof_left=%d tof_right=%d)",
                imu_ok_, tof_l_ok_, tof_r_ok_);
              set_mission_state(MissionState::ERROR);
            }
            break;
          }
          request_load();
          init_load_sent_ = true;
        }
        if (jump_state_ == JumpState::READY) {
          set_mission_state(MissionState::IDLE);
        }
        break;

      case MissionState::IDLE:
        drive_stop();
        break;

      case MissionState::APPROACH: {
        if (entry) {
          heading_ref_ = yaw_;
          hold_phase_ = true;
        }
        if (ob.looks_like_riser && stairs_expected_) {
          set_mission_state(MissionState::ALIGN);
          break;
        }
        if (ob.blocked) {
          set_mission_state(MissionState::AVOID);
          break;
        }
        double w = 0.0;
        if (cfg::USE_YAW_HOLD) {
          w = std::clamp(
            cfg::YAW_HOLD_KP * wrap_pi(heading_ref_ - yaw_),
            -cfg::YAW_HOLD_MAX, cfg::YAW_HOLD_MAX);
        }
        drive_vw(cfg::CRUISE, w);
        if (mission_t_ > cfg::APPROACH_TIMEOUT_S) {
          set_mission_state(MissionState::ERROR);
        }
        break;
      }

      case MissionState::AVOID:
        if (entry) {
          turn_dir_ = (ob.dist_left < ob.dist_right) ? -1.0 : 1.0;
          avoid_phase_ = 0;
          clear_cnt_ = 0;
          avoid_t2_ = 0.0;
        }
        if (avoid_phase_ == 0) {
          drive_vw(0.0, turn_dir_ * cfg::TURN);
          clear_cnt_ = ob.blocked ? 0 : clear_cnt_ + 1;
          if (mission_t_ > cfg::AVOID_MIN_TURN_S && clear_cnt_ >= 3) {
            avoid_phase_ = 1;
            avoid_t2_ = 0.0;
          }
          if (mission_t_ > cfg::AVOID_TURN_TIMEOUT_S) {
            set_mission_state(MissionState::ERROR);
          }
        } else {
          avoid_t2_ += dt;
          if (ob.blocked) {
            avoid_phase_ = 0;
            clear_cnt_ = 0;
            mission_t_ = 0.0;
          } else {
            drive_vw(cfg::CRUISE, 0.0);
          }
          if (avoid_t2_ > cfg::AVOID_FWD_S) {
            set_mission_state(MissionState::APPROACH);
          }
        }
        break;

      case MissionState::ALIGN:
        if (entry) {
          hold_phase_ = true;
          align_stable_ = 0;
          align_lost_ = 0;
        }
        if (ob.min_dist >= cfg::RISER_DETECT_MM) {
          if (++align_lost_ >= 20) {
            set_mission_state(MissionState::APPROACH);
            break;
          }
        } else {
          align_lost_ = 0;
        }
        if (std::fabs(ob.angle) > cfg::ALIGN_ANGLE_TOL_RAD) {
          const double w = std::clamp(3.0 * std::fabs(ob.angle), 0.3, 0.5);
          drive_vw(0.0, ob.angle > 0.0 ? -w : w);
          align_stable_ = 0;
        } else if (ob.gap_mm > cfg::FIRE_GAP_MAX_MM) {
          drive_vw(cfg::SLOW, 0.0);
          align_stable_ = 0;
        } else if (ob.gap_mm < cfg::FIRE_GAP_MIN_MM) {
          drive_vw(-cfg::SLOW, 0.0);
          align_stable_ = 0;
        } else {
          drive_stop();
          if (++align_stable_ >= cfg::ALIGN_STABLE_CYCLES) {
            set_mission_state(verify_stairs_ ? MissionState::SCAN : MissionState::PARK);
          }
        }
        if (mission_t_ > cfg::ALIGN_TIMEOUT_S) {
          set_mission_state(MissionState::ERROR);
        }
        break;

      case MissionState::SCAN: {
        if (entry) {
          drive_stop();
          scan_ref_yaw_ = yaw_;
          scan_phase_ = 0;
          scan_settle_ = 0;
          scan_ok_ = true;
          scan_m0_mm_ = 0.5 * (ob.dist_left + ob.dist_right);
          scan_m_[0] = scan_m_[1] = cfg::TOF_MAX_MM;
          RCLCPP_INFO(
            get_logger(),
            "SCAN: verificando si el obstaculo es una pared plana (m0=%.0f mm)", scan_m0_mm_);
        }
        if (mission_t_ > cfg::SCAN_TIMEOUT_S) {
          set_mission_state(MissionState::ERROR);
          break;
        }
        const double offsets[3] = {cfg::SCAN_ANGLE_RAD, -cfg::SCAN_ANGLE_RAD, 0.0};
        if (!turn_to_yaw(scan_ref_yaw_ + offsets[scan_phase_], cfg::SCAN_YAW_TOL_RAD)) {
          scan_settle_ = 0;
        } else if (++scan_settle_ >= cfg::SCAN_SETTLE_CYCLES) {
          scan_settle_ = 0;
          const double a = wrap_pi(yaw_ - scan_ref_yaw_);
          if (scan_phase_ < 2) {
            scan_m_[scan_phase_] = 0.5 * (ob.dist_left + ob.dist_right);
          }
          if (!scan_matches(a, ob)) {
            RCLCPP_WARN(
              get_logger(), "SCAN: a %+.1f deg L/R=%.0f/%.0f mm no encaja con un muro plano",
              a * 57.29578, ob.dist_left, ob.dist_right);
            scan_ok_ = false;
          }
          if (++scan_phase_ >= 3) {
            if (scan_ok_) {
              RCLCPP_INFO(get_logger(), "SCAN: pared plana confirmada -> escalera");
              set_mission_state(MissionState::PARK);
            } else if (++sidestep_count_ > cfg::MAX_SIDESTEPS) {
              RCLCPP_ERROR(get_logger(), "SCAN: demasiados obstaculos, abortando");
              set_mission_state(MissionState::ERROR);
            } else {
              side_heading_ = scan_ref_yaw_;
              sidestep_dir_ = (scan_m_[0] >= scan_m_[1]) ? 1.0 : -1.0;  // lado mas libre
              RCLCPP_WARN(
                get_logger(), "SCAN: obstaculo (no escalera) -> esquivando por la %s",
                sidestep_dir_ > 0 ? "izquierda" : "derecha");
              set_mission_state(MissionState::SIDESTEP);
            }
          }
        }
        break;
      }

      case MissionState::SIDESTEP: {
        if (entry) {
          side_phase_ = 0;
          side_settle_ = 0;
          side_t_ = 0.0;
          hold_phase_ = true;
        }
        side_t_ += dt;
        if (side_t_ > cfg::SIDESTEP_PHASE_TIMEOUT_S) {
          set_mission_state(MissionState::ERROR);
          break;
        }
        const double side_yaw = side_heading_ + sidestep_dir_ * cfg::SIDESTEP_TURN_RAD;
        switch (side_phase_) {
          case 0:  // girar 90 grados hacia el lado libre
            if (!turn_to_yaw(side_yaw, cfg::SCAN_YAW_TOL_RAD)) {
              side_settle_ = 0;
            } else if (++side_settle_ >= 10) {
              side_phase_ = 1;
              side_t_ = 0.0;
              side_x0_ = latest_odom_.pose.pose.position.x;
              side_y0_ = latest_odom_.pose.pose.position.y;
            }
            break;
          case 1: {  // avanzar lateralmente
            const double traveled = std::hypot(
              latest_odom_.pose.pose.position.x - side_x0_,
              latest_odom_.pose.pose.position.y - side_y0_);
            const bool done = (odom_ok_ && traveled >= sidestep_dist_m_) ||
              (!odom_ok_ && side_t_ > sidestep_dist_m_ / 0.08) || ob.blocked;
            if (done) {
              drive_stop();
              side_phase_ = 2;
              side_t_ = 0.0;
              side_settle_ = 0;
            } else {
              const double w = std::clamp(
                cfg::YAW_HOLD_KP * wrap_pi(side_yaw - yaw_),
                -cfg::YAW_HOLD_MAX, cfg::YAW_HOLD_MAX);
              drive_vw(cfg::CRUISE, w);
            }
            break;
          }
          case 2:  // volver a ponerse de frente
            if (!turn_to_yaw(side_heading_, cfg::SCAN_YAW_TOL_RAD)) {
              side_settle_ = 0;
            } else if (++side_settle_ >= 10) {
              RCLCPP_INFO(get_logger(), "SIDESTEP completado -> reaproximando a la escalera");
              set_mission_state(MissionState::APPROACH);
            }
            break;
        }
        break;
      }

      case MissionState::PARK:
        if (entry) {
          drive_park();
        }
        if (legs_parked_) {
          set_mission_state(MissionState::ARM);
        } else if (mission_t_ > cfg::PARK_TIMEOUT_S) {
          set_mission_state(MissionState::ERROR);
        }
        break;

      case MissionState::ARM:
        if (entry && jump_state_ != JumpState::READY) {
          request_load();
        }
        if (jump_state_ == JumpState::READY) {
          set_mission_state(MissionState::FIRE);
        } else if (mission_t_ > cfg::ARM_TIMEOUT_S) {
          set_mission_state(MissionState::ERROR);
        }
        break;

      case MissionState::FIRE:
        request_fire();
        set_mission_state(MissionState::FLIGHT);
        break;

      case MissionState::FLIGHT:
        if (entry) {
          impact_cleared_ = false;
        }
        if (!impact_cleared_ && mission_t_ > 0.5) {
          impact_latched_ = false;
          impact_cleared_ = true;
        }
        if ((impact_cleared_ && impact_latched_) || mission_t_ > cfg::FLIGHT_TIMEOUT_S) {
          set_mission_state(MissionState::LAND_CHECK);
        }
        break;

      case MissionState::LAND_CHECK:
        if (entry && jump_state_ == JumpState::AIRBORNE) {
          set_jump_state(JumpState::UNKNOWN);  // simulated notifyLanded()
        }
        if (mission_t_ > cfg::LAND_SETTLE_S) {
          const double tilt_deg = tilt_rad_ * 57.29578;
          RCLCPP_INFO(get_logger(), "Landing tilt: %.1f deg", tilt_deg);
          set_mission_state(
            tilt_deg > cfg::LAND_MAX_TILT_DEG ? MissionState::ERROR : MissionState::REWIND);
        }
        break;

      case MissionState::REWIND:
        if (entry) {
          request_load();
        }
        if (jump_state_ == JumpState::READY) {
          set_mission_state(MissionState::DONE);
        } else if (mission_t_ > cfg::REWIND_TIMEOUT_S) {
          set_mission_state(MissionState::ERROR);
        }
        break;

      case MissionState::DONE:
        drive_stop();
        break;

      case MissionState::ERROR:
        if (entry) {
          drive_stop();
          abort_jump();
        }
        break;
    }
  }

  void publish_states_now()
  {
    std_msgs::msg::Int8 m, j;
    m.data = static_cast<int8_t>(mission_state_);
    j.data = static_cast<int8_t>(jump_state_);
    if (!ext_mission_ && !esp32_mirror_active_) {
      pub_mission_->publish(m);
    }
    if (!ext_jump_ && !esp32_mirror_active_) {
      pub_jump_->publish(j);
    }
  }

  bool has_external_publisher(const std::string & topic) const
  {
    const auto infos = get_publishers_info_by_topic(topic);
    const std::string my_name = get_name();
    const std::string my_ns = get_namespace();
    for (const auto & info : infos) {
      if (info.node_name() != my_name || info.node_namespace() != my_ns) {
        return true;
      }
    }
    return false;
  }

  void update_external_esp32_detection()
  {
    if (!auto_esp32_mirror_) {
      return;
    }
    ext_imu_ = has_external_publisher("/scaler/imu/data");
    ext_range_l_ = has_external_publisher("/scaler/range/left");
    ext_range_r_ = has_external_publisher("/scaler/range/right");
    ext_joint_ = has_external_publisher("/scaler/joint_states");
    ext_odom_ = has_external_publisher("/scaler/odom");
    ext_mission_ = has_external_publisher("/scaler/mission/state");
    ext_jump_ = has_external_publisher("/scaler/jump/state");

    const bool active_now = ext_joint_;
    if (active_now && !esp32_mirror_active_) {
      esp32_mirror_active_ = true;
      esp_crank_l_ = crank_l_;
      esp_crank_r_ = crank_r_;
      esp_servo_ = servo_pos_;
      esp_carriage_ = carriage_pos_;
      RCLCPP_INFO(
        get_logger(),
        "ESP32 detectada en /scaler/joint_states -> modo Gemelo Digital en vivo "
        "(silenciando telemetria simulada /scaler/*)");
    } else if (!active_now && esp32_mirror_active_) {
      esp32_mirror_active_ = false;
      drive_stop();
      servo_target_ = 0.0;
      servo_pos_ = 0.0;
      RCLCPP_INFO(
        get_logger(),
        "ESP32 desconectada de /scaler/joint_states -> volviendo a modo Simulacion");
    }
  }

  double update_esp32_mirror_effort()
  {
    crank_l_ = esp_crank_l_;
    crank_r_ = esp_crank_r_;
    servo_pos_ = esp_servo_;

    const bool firing_or_airborne =
      esp_jump_state_ == static_cast<int8_t>(JumpState::FIRING) ||
      esp_jump_state_ == static_cast<int8_t>(JumpState::AIRBORNE) ||
      esp_servo_ > 0.25 ||
      esp_carriage_ > 0.040;

    const bool loading =
      esp_jump_state_ == static_cast<int8_t>(JumpState::LOADING);

    double effort_n = -15.0;
    if (firing_or_airborne) {
      hook_pos_ = 0.38;
      effort_n = band_scale_ * latex_band_force_n(carriage_pos_, true);
    } else if (loading || carriage_pos_ > 0.005) {
      hook_pos_ = (carriage_pos_ > 0.001 && carriage_pos_ < 0.010) ? 0.22 : 0.0;
      effort_n = -12.0 - 10.0 * carriage_vel_;
    } else {
      hook_pos_ = 0.0;
      effort_n = -15.0;
    }
    return std::clamp(effort_n, -250.0, 250.0);
  }

  sensor_msgs::msg::Range make_range_msg(const std::string & frame_id, double mm, rclcpp::Time t)
  {
    sensor_msgs::msg::Range r;
    r.header.stamp = t;
    r.header.frame_id = frame_id;
    r.radiation_type = sensor_msgs::msg::Range::INFRARED;
    r.field_of_view = 0.44f;
    r.min_range = 0.03f;
    r.max_range = static_cast<float>(cfg::TOF_MAX_MM / 1000.0);
    r.range = (mm < 0.0 || mm > cfg::TOF_MAX_MM) ?
      std::numeric_limits<float>::infinity() : static_cast<float>(mm / 1000.0);
    return r;
  }

  bool controllers_ready() const
  {
    return joints_ok_ &&
           mech_pub_->get_subscription_count() > 0 &&
           carriage_pub_->get_subscription_count() > 0;
  }

  void step_loop()
  {
    const rclcpp::Time t_now = now();
    double dt = (t_now - last_time_).seconds();
    last_time_ = t_now;
    if (dt <= 0.0 || dt > 0.1) {
      dt = 0.005;
    }

    if (tick_ == 0 || tick_ % 40 == 0) {
      update_external_esp32_detection();
    }

    double carriage_effort = 0.0;
    if (esp32_mirror_active_) {
      carriage_effort = update_esp32_mirror_effort();
    } else {
      if (controllers_ready()) {
        mission_accum_ += dt;
        if (mission_accum_ >= 0.020) {
          const double mission_dt = mission_accum_;
          mission_accum_ = 0.0;
          update_mission(mission_dt);
        }
        update_drivetrain(dt);
      }
      carriage_effort = update_jump_and_effort(dt);
    }

    // 1. Send 16 joint positions to mechanism_position_controller
    const HexapodAngles hl = solve_hexapod_side(crank_l_);
    const HexapodAngles hr = solve_hexapod_side(crank_r_);
    std_msgs::msg::Float64MultiArray pos_cmd;
    pos_cmd.data = {
      hl.crank, hl.mid, hl.conn, hl.rear, hl.front, hl.link_rear, hl.link_front,
      hr.crank, hr.mid, hr.conn, hr.rear, hr.front, hr.link_rear, hr.link_front,
      servo_pos_, hook_pos_
    };
    mech_pub_->publish(pos_cmd);

    // 2. Send jump band / latch / winch effort to carriage_effort_controller
    std_msgs::msg::Float64MultiArray eff_cmd;
    eff_cmd.data = {carriage_effort};
    carriage_pub_->publish(eff_cmd);

    // 3. Publish /scaler/* telemetry at firmware frequencies (200 Hz base tick)
    tick_++;

    // odom -> base_link TF at 50 Hz
    if (odom_ok_ && tick_ % 4 == 0) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = t_now;
      tf.header.frame_id = "odom";
      tf.child_frame_id = "base_link";
      tf.transform.translation.x = latest_odom_.pose.pose.position.x;
      tf.transform.translation.y = latest_odom_.pose.pose.position.y;
      tf.transform.translation.z = latest_odom_.pose.pose.position.z;
      tf.transform.rotation = latest_odom_.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
    }

    // IMU: 50 Hz (muted if external ESP32 publishes /scaler/imu/data)
    if (imu_ok_ && tick_ % 4 == 0 && !ext_imu_ && !esp32_mirror_active_) {
      latest_imu_.header.stamp = t_now;
      pub_imu_->publish(latest_imu_);
    }

    // Firmware joints plus modular encoder slot metadata: ~12.5 Hz.
    if (tick_ % 16 == 0 && !ext_joint_ && !esp32_mirror_active_) {
      sensor_msgs::msg::JointState js;
      js.header.stamp = t_now;
      js.name = {"crank_l", "crank_r", "carriage", "latch_servo", "crank_l_slot", "crank_r_slot"};
      // Angles emulate signed 20-hole counts (unwrapped); slots wrap to [0, 19].
      const double encoder_step = 2.0 * M_PI / static_cast<double>(kEncoderHolesPerRev);
      const double encoder_crank_l = std::round(crank_l_ / encoder_step) * encoder_step;
      const double encoder_crank_r = std::round(crank_r_ / encoder_step) * encoder_step;
      js.position = {encoder_crank_l, encoder_crank_r, carriage_pos_, servo_pos_,
        static_cast<double>(encoder_slot(crank_l_)), static_cast<double>(encoder_slot(crank_r_))};
      pub_joint_->publish(js);
    }

    // /scaler/odom & /scaler/range/{left,right}: 10 Hz (muted per-topic if ESP32 publishes them)
    if (tick_ % 20 == 0 && !esp32_mirror_active_) {
      if (odom_ok_ && !ext_odom_) {
        nav_msgs::msg::Odometry od = latest_odom_;
        od.header.stamp = t_now;
        od.header.frame_id = "odom";
        od.child_frame_id = "base_link";
        pub_odom_->publish(od);
      }
      if (!ext_range_l_) {
        pub_range_l_->publish(make_range_msg("tof_left_link", tof_l_mm_, t_now));
      }
      if (!ext_range_r_) {
        pub_range_r_->publish(make_range_msg("tof_right_link", tof_r_mm_, t_now));
      }
    }

    // /scaler/mission/state & /scaler/jump/state: 2 Hz
    if (tick_ % 100 == 0 && !esp32_mirror_active_) {
      publish_states_now();
    }
  }

  bool stairs_expected_{true};
  bool auto_esp32_mirror_{true};
  bool esp32_mirror_active_{false};
  bool ext_imu_{false}, ext_range_l_{false}, ext_range_r_{false};
  bool ext_joint_{false}, ext_odom_{false}, ext_mission_{false}, ext_jump_{false};
  double esp_crank_l_{0.0}, esp_crank_r_{0.0}, esp_carriage_{0.0}, esp_servo_{0.0};
  int8_t esp_jump_state_{-1}, esp_mission_state_{-1};
  bool manual_override_{false};
  bool press_req_{false};
  double band_scale_{1.0};

  // Stair verification (SCAN) & sidestep (SIDESTEP)
  bool verify_stairs_{true};
  double sidestep_dist_m_{0.22};
  double tof_bias_l_mm_{0.0}, tof_bias_r_mm_{0.0};
  double tof_cal_l_mm_{0.0}, tof_cal_r_mm_{0.0};
  double tof_noise_l_stddev_mm_{0.0}, tof_noise_r_stddev_mm_{0.0};
  std::mt19937 tof_rng_l_{1}, tof_rng_r_{2};
  double init_sensor_timeout_s_{5.0};
  bool init_load_sent_{false};
  double scan_ref_yaw_{0.0}, scan_m0_mm_{0.0}, scan_m_[2]{0.0, 0.0};
  int scan_phase_{0}, scan_settle_{0};
  bool scan_ok_{true};
  int sidestep_count_{0}, side_phase_{0}, side_settle_{0};
  double sidestep_dir_{1.0}, side_heading_{0.0}, side_t_{0.0}, side_x0_{0.0}, side_y0_{0.0};

  // Sensor state
  bool joints_ok_{false};
  bool imu_ok_{false}, tof_l_ok_{false}, tof_r_ok_{false}, odom_ok_{false};
  sensor_msgs::msg::Imu latest_imu_;
  nav_msgs::msg::Odometry latest_odom_;
  double tof_l_mm_{-1.0}, tof_r_mm_{-1.0};
  double roll_{0.0}, pitch_{0.0}, yaw_{0.0}, tilt_rad_{0.0};
  bool impact_latched_{false};

  // Obstacle filter
  bool tof_filter_init_{false};
  double fl_mm_{cfg::TOF_MAX_MM}, fr_mm_{cfg::TOF_MAX_MM};

  // DriveTrain state
  DriveMode drive_mode_{DriveMode::STOP};
  bool hold_phase_{true};
  bool legs_parked_{true};
  int park_stable_ticks_{0};
  double cmd_l_{0.0}, cmd_r_{0.0};
  double crank_l_{0.0}, crank_r_{0.0};

  // JumpMechanism state
  JumpState jump_state_{JumpState::READY};
  double jump_t_{0.0};
  double carriage_pos_{0.0}, carriage_vel_{0.0};
  double winch_target_m_{0.0};
  double servo_pos_{0.0}, servo_target_{0.0};
  double hook_pos_{0.0};

  // Mission state
  MissionState mission_state_{MissionState::INIT};
  bool mission_entry_{true};
  double mission_t_{0.0};
  double mission_accum_{0.0};
  double heading_ref_{0.0};
  double turn_dir_{1.0};
  int avoid_phase_{0};
  int clear_cnt_{0};
  double avoid_t2_{0.0};
  int align_stable_{0};
  int align_lost_{0};
  bool impact_cleared_{false};

  uint64_t tick_{0};
  rclcpp::Time last_time_;

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr mech_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr carriage_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr pub_range_l_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr pub_range_r_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_joint_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr pub_mission_;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr pub_jump_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gz_imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr gz_tof_l_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr gz_tof_r_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gz_odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr gz_joint_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr esp_joint_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr esp_jump_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr esp_mission_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace scaler_twin

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scaler_twin::ScalerSimNode>());
  rclcpp::shutdown();
  return 0;
}
