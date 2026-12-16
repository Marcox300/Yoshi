// Test & Demo Node for Scaler Digital Twin (scaler_test_jump):
//   Run in parallel in a separate terminal while simulation.launch.py is running:
//     Terminal 1: ros2 launch scaler_bringup simulation.launch.py
//     Terminal 2: ros2 launch scaler_bringup demo_test.launch.py
//                 (or: ros2 run scaler_twin scaler_test_jump)
//
//   1. Waits for the Gazebo simulation (/scaler/* + /scaler/sim/cmd) to be ready.
//   2. Rewinds the winch automatically if a previous jump left the carriage unlatched.
//   3. Publishes forward velocity (/cmd_vel) for 2.0 seconds.
//   4. Stops (/cmd_vel = 0 + park legs) and triggers the jump ("fire").
//   5. Continuously prints simulated IMU (roll/pitch/yaw, linear acc + |a| in g, gyro)
//      and left/right VL53L0X ToF distances (mm) on screen.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <random>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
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
  : Node("scaler_test_jump"), rng_(42)
  {
    forward_speed_ = declare_parameter<double>("forward_speed", 0.08);   // m/s (~0.8 cruise duty)
    walk_duration_ = declare_parameter<double>("walk_duration", 2.0);    // s
    stop_duration_ = declare_parameter<double>("stop_duration", 0.9);    // s (stop & park before jump)
    post_jump_duration_ = declare_parameter<double>("post_jump_duration", 3.0);  // s
    exit_when_done_ = declare_parameter<bool>("exit_when_done", true);
    standalone_fallback_ = declare_parameter<bool>("standalone_fallback", false);

    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    sim_cmd_pub_ = create_publisher<std_msgs::msg::String>("/scaler/sim/cmd", 10);

    // Subscribe to /scaler/* IMU, ToF, mission & jump states (Best Effort for sensors, like ESP32)
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/scaler/imu/data", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_imu(*m);});

    range_l_sub_ = create_subscription<sensor_msgs::msg::Range>(
      "/scaler/range/left", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Range::ConstSharedPtr m) {
        tof_l_m_ = m->range;
        has_tof_ = true;
      });

    range_r_sub_ = create_subscription<sensor_msgs::msg::Range>(
      "/scaler/range/right", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Range::ConstSharedPtr m) {
        tof_r_m_ = m->range;
        has_tof_ = true;
      });

    mission_sub_ = create_subscription<std_msgs::msg::Int8>(
      "/scaler/mission/state", 10,
      [this](std_msgs::msg::Int8::ConstSharedPtr m) {mission_state_ = m->data;});

    jump_sub_ = create_subscription<std_msgs::msg::Int8>(
      "/scaler/jump/state", 10,
      [this](std_msgs::msg::Int8::ConstSharedPtr m) {jump_state_ = m->data;});

    start_wall_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      [this]() {tick();});

    std::printf(
      "\n====================================================================================\n"
      "  SCALER TEST NODE: 2.0 s Avance (/cmd_vel) -> Parada -> Salto + Telemetria IMU/ToF\n"
      "====================================================================================\n");
    std::fflush(stdout);
  }

private:
  enum class Phase { WAIT_SIM, WALK_FWD, STOP_BEFORE_JUMP, JUMP_AND_OBSERVE, FINISHED };

  void on_imu(const sensor_msgs::msg::Imu & m)
  {
    has_imu_ = true;
    const double t_msg = static_cast<double>(m.header.stamp.sec) +
      static_cast<double>(m.header.stamp.nanosec) * 1e-9;
    if (t_msg > 0.0) {
      sim_now_s_ = t_msg;
      has_sim_clock_ = true;
    }

    const double qw = m.orientation.w, qx = m.orientation.x;
    const double qy = m.orientation.y, qz = m.orientation.z;
    roll_deg_ = std::atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy)) * 57.29578;
    pitch_deg_ = std::asin(std::clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0)) * 57.29578;
    yaw_deg_ = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)) * 57.29578;

    ax_ = m.linear_acceleration.x;
    ay_ = m.linear_acceleration.y;
    az_ = m.linear_acceleration.z;
    acc_g_ = std::sqrt(ax_ * ax_ + ay_ * ay_ + az_ * az_) / 9.80665;

    gx_ = m.angular_velocity.x;
    gy_ = m.angular_velocity.y;
    gz_ = m.angular_velocity.z;
  }

  double elapsed_wall_s() const
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_wall_).count();
  }

  double current_time_s() const
  {
    if (!synthetic_mode_ && has_sim_clock_) {
      return sim_now_s_;
    }
    return elapsed_wall_s();
  }

  void publish_twist(double vx, double wz)
  {
    geometry_msgs::msg::Twist t;
    t.linear.x = vx;
    t.angular.z = wz;
    cmd_vel_pub_->publish(t);
  }

  void publish_sim_cmd(const std::string & c)
  {
    std_msgs::msg::String m;
    m.data = c;
    sim_cmd_pub_->publish(m);
  }

  // Fallback synthetic IMU & ToF generator if user runs node without Gazebo open
  void enable_synthetic_sensors()
  {
    synthetic_mode_ = true;
    syn_imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(
      "/scaler/imu/data", rclcpp::SensorDataQoS());
    syn_range_l_pub_ = create_publisher<sensor_msgs::msg::Range>(
      "/scaler/range/left", rclcpp::SensorDataQoS());
    syn_range_r_pub_ = create_publisher<sensor_msgs::msg::Range>(
      "/scaler/range/right", rclcpp::SensorDataQoS());
    syn_dist_m_ = 0.430;  // start 430 mm in front of simulated stair riser
    std::printf(
      "[INFO] Gazebo no detectado tras 4 s -> activando simulador sintetico interno de IMU y ToF\n");
    std::fflush(stdout);
  }

  void update_synthetic_sensors(double dt, double phase_t)
  {
    std::normal_distribution<double> n_acc(0.0, 0.08);
    std::normal_distribution<double> n_gyr(0.0, 0.015);
    std::normal_distribution<double> n_tof(0.0, 0.002);

    double pitch_rad = 0.0, roll_rad = 0.0;
    double ax = 0.0, ay = 0.0, az = 9.80665;
    double gx = 0.0, gy = 0.0, gz = 0.0;

    if (phase_ == Phase::WALK_FWD) {
      syn_dist_m_ = std::max(0.05, syn_dist_m_ - forward_speed_ * dt);
      // Hexapod gait bob & roll (~5 deg at ~1.3 Hz)
      const double w = 2.0 * 3.14159265 * 1.35;
      pitch_rad = 0.06 * std::sin(w * phase_t);
      roll_rad = 0.08 * std::cos(w * phase_t);
      gy = 0.06 * w * std::cos(w * phase_t);
      gx = -0.08 * w * std::sin(w * phase_t);
      ax = 0.45 * std::sin(2.0 * w * phase_t);
      az = 9.80665 + 0.75 * std::cos(2.0 * w * phase_t);
    } else if (phase_ == Phase::JUMP_AND_OBSERVE) {
      if (phase_t < 0.08) {
        // Takeoff impulse (~3.8 g along 65 deg launcher)
        ax = 15.0;
        az = 34.0;
        pitch_rad = -0.18;
        gy = -1.8;
      } else if (phase_t < 0.62) {
        // Ballistic free-fall flight (|a| ~ 0 g in accelerometer frame!)
        ax = 0.1;
        az = 0.15;
        pitch_rad = -0.10 + 0.25 * (phase_t - 0.08);
        syn_dist_m_ = 0.30;  // sees next step riser in flight
      } else if (phase_t < 0.74) {
        // Landing impact spike (~3.1 g) on step
        ax = -6.5;
        az = 29.5;
        pitch_rad = 0.05;
        syn_dist_m_ = 0.140;
      } else {
        syn_dist_m_ = 0.140;
      }
    }

    sensor_msgs::msg::Imu imu;
    imu.header.stamp = now();
    imu.header.frame_id = "imu_link";
    const double cr = std::cos(roll_rad * 0.5), sr = std::sin(roll_rad * 0.5);
    const double cp = std::cos(pitch_rad * 0.5), sp = std::sin(pitch_rad * 0.5);
    imu.orientation.w = cr * cp;
    imu.orientation.x = sr * cp;
    imu.orientation.y = cr * sp;
    imu.orientation.z = -sr * sp;
    imu.linear_acceleration.x = ax + n_acc(rng_);
    imu.linear_acceleration.y = ay + n_acc(rng_);
    imu.linear_acceleration.z = az + n_acc(rng_);
    imu.angular_velocity.x = gx + n_gyr(rng_);
    imu.angular_velocity.y = gy + n_gyr(rng_);
    imu.angular_velocity.z = gz + n_gyr(rng_);
    syn_imu_pub_->publish(imu);
    on_imu(imu);

    auto make_tof = [&](const char * frame, double d) {
        sensor_msgs::msg::Range r;
        r.header.stamp = imu.header.stamp;
        r.header.frame_id = frame;
        r.radiation_type = sensor_msgs::msg::Range::INFRARED;
        r.field_of_view = 0.44f;
        r.min_range = 0.03f;
        r.max_range = 1.20f;
        r.range = static_cast<float>(std::clamp(d + n_tof(rng_), 0.03, 1.20));
        return r;
      };
    const auto rl = make_tof("tof_left_link", syn_dist_m_);
    const auto rr = make_tof("tof_right_link", syn_dist_m_);
    syn_range_l_pub_->publish(rl);
    syn_range_r_pub_->publish(rr);
    tof_l_m_ = rl.range;
    tof_r_m_ = rr.range;
    has_tof_ = true;
  }

  void print_telemetry(const char * tag, double t_rel)
  {
    const double tl_mm = std::isfinite(tof_l_m_) ? tof_l_m_ * 1000.0 : -1.0;
    const double tr_mm = std::isfinite(tof_r_m_) ? tof_r_m_ * 1000.0 : -1.0;
    const auto fmt_tof = [](double mm) -> std::string {
        char buf[24];
        if (mm < 0.0) {
          std::snprintf(buf, sizeof(buf), "  INF ");
        } else {
          std::snprintf(buf, sizeof(buf), "%5.0fmm", mm);
        }
        return std::string(buf);
      };

    std::printf(
      "[t=%4.2fs | %-10s] ToF(L=%s, R=%s) | IMU rpy=(%+5.1f, %+5.1f, %+5.1f)deg "
      "acc=(%+5.2f, %+5.2f, %+5.2f)m/s2 [%4.2fg] gyro=(%+5.2f, %+5.2f, %+5.2f)rad/s\n",
      t_rel, tag,
      fmt_tof(tl_mm).c_str(), fmt_tof(tr_mm).c_str(),
      roll_deg_, pitch_deg_, yaw_deg_,
      ax_, ay_, az_, acc_g_,
      gx_, gy_, gz_);
    std::fflush(stdout);
  }

  void tick()
  {
    tick_count_++;

    if (phase_ == Phase::WAIT_SIM) {
      // Ready as soon as Gazebo publishes IMU & mission state is past INIT (or >= 1 IDLE)
      const bool gazebo_ready =
        sim_cmd_pub_->get_subscription_count() > 0 && has_imu_ && has_tof_ && mission_state_ >= 1;
      if (gazebo_ready) {
        if (jump_state_ != static_cast<int8_t>(JumpState::READY)) {
          publish_sim_cmd("load");
          std::printf("[INFO] Recargando cabrestante antes del salto (load)...\n");
        }
        t0_s_ = current_time_s();
        phase_start_s_ = t0_s_;
        phase_ = Phase::WALK_FWD;
        std::printf(
          "\n>>> FASE 1: Publicando velocidad hacia delante (/cmd_vel vx=%.2f m/s) durante %.1f s...\n",
          forward_speed_, walk_duration_);
        std::fflush(stdout);
      } else if (
        standalone_fallback_ && elapsed_wall_s() > 10.0 &&
        sim_cmd_pub_->get_subscription_count() == 0)
      {
        enable_synthetic_sensors();
        t0_s_ = current_time_s();
        phase_start_s_ = t0_s_;
        phase_ = Phase::WALK_FWD;
        std::printf(
          "\n>>> FASE 1: Publicando velocidad hacia delante (/cmd_vel vx=%.2f m/s) durante %.1f s...\n",
          forward_speed_, walk_duration_);
        std::fflush(stdout);
      } else if (tick_count_ == 1 || tick_count_ % 60 == 0) {
        std::printf(
          "[INFO] Esperando a la simulacion en paralelo "
          "(lanza en otra terminal: ros2 launch scaler_bringup simulation.launch.py)...\n");
        std::fflush(stdout);
      }
      return;
    }

    const double now_s = current_time_s();
    const double t_total = now_s - t0_s_;
    const double t_phase = now_s - phase_start_s_;

    if (synthetic_mode_) {
      update_synthetic_sensors(0.05, t_phase);
    }

    const char * phase_tag = "IDLE";

    switch (phase_) {
      case Phase::WALK_FWD:
        phase_tag = "AVANCE";
        publish_twist(forward_speed_, 0.0);
        if (t_phase >= walk_duration_) {
          publish_twist(0.0, 0.0);
          publish_sim_cmd("park");
          phase_start_s_ = now_s;
          phase_ = Phase::STOP_BEFORE_JUMP;
          std::printf(
            "\n>>> FASE 2: Parando (/cmd_vel = 0) y aparcando patas antes del salto (%.1f s)...\n",
            stop_duration_);
          std::fflush(stdout);
        }
        break;

      case Phase::STOP_BEFORE_JUMP:
        phase_tag = "PARADA";
        publish_twist(0.0, 0.0);
        if (
          t_phase >= stop_duration_ &&
          (synthetic_mode_ || jump_state_ == static_cast<int8_t>(JumpState::READY) ||
          t_phase >= stop_duration_ + 4.0))
        {
          publish_sim_cmd("fire");
          phase_start_s_ = now_s;
          phase_ = Phase::JUMP_AND_OBSERVE;
          std::printf("\n>>> FASE 3: SALTO DISPARADO! (servo SG90 -> +35 deg, liberando gomas)\n");
          std::fflush(stdout);
        }
        break;

      case Phase::JUMP_AND_OBSERVE:
        phase_tag = (t_phase < 0.70) ? "VUELO" : "ATERRIZAJE";
        if (t_phase >= post_jump_duration_) {
          phase_ = Phase::FINISHED;
          std::printf(
            "\n>>> PRUEBA COMPLETADA (avance %.1fs -> parada -> salto).\n"
            "====================================================================================\n",
            walk_duration_);
          std::fflush(stdout);
          if (exit_when_done_) {
            rclcpp::shutdown();
            return;
          }
        }
        break;

      case Phase::FINISHED:
      case Phase::WAIT_SIM:
        return;
    }

    // Print telemetry every 200 ms (4 ticks) and every 50 ms during jump flight!
    const int print_div = (phase_ == Phase::JUMP_AND_OBSERVE && t_phase < 0.85) ? 2 : 4;
    if (tick_count_ % print_div == 0) {
      print_telemetry(phase_tag, t_total);
    }
  }

  double forward_speed_{0.08};
  double walk_duration_{2.0};
  double stop_duration_{0.9};
  double post_jump_duration_{3.0};
  bool exit_when_done_{true};
  bool standalone_fallback_{false};

  Phase phase_{Phase::WAIT_SIM};
  bool synthetic_mode_{false};
  bool has_imu_{false};
  bool has_tof_{false};
  bool has_sim_clock_{false};

  std::chrono::steady_clock::time_point start_wall_;
  double sim_now_s_{0.0};
  double t0_s_{0.0};
  double phase_start_s_{0.0};
  uint64_t tick_count_{0};

  int8_t mission_state_{-1};
  int8_t jump_state_{-1};

  double tof_l_m_{std::numeric_limits<double>::infinity()};
  double tof_r_m_{std::numeric_limits<double>::infinity()};
  double roll_deg_{0.0}, pitch_deg_{0.0}, yaw_deg_{0.0};
  double ax_{0.0}, ay_{0.0}, az_{9.80665}, acc_g_{1.0};
  double gx_{0.0}, gy_{0.0}, gz_{0.0};
  double syn_dist_m_{0.430};
  std::mt19937 rng_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr sim_cmd_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr syn_imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr syn_range_l_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr syn_range_r_pub_;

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
