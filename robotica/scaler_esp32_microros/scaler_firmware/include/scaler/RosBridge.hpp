#pragma once
// Unico codigo que toca micro-ROS. SOLO PUBLICA. Si cae el WiFi o el agente, el robot sigue con la mision
// (el control nunca llama a rcl_*): este puente reintenta conectar cada 2 s.
#include <cstdint>
extern "C" {
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/joint_state.h>
#include <sensor_msgs/msg/range.h>
#include <std_msgs/msg/int8.h>
}
#include "scaler/RobotState.hpp"

namespace scaler {

class RosBridge {
public:
    explicit RosBridge(RobotState& s);
    static void initNetwork();     // WiFi (una vez, antes de lanzar la tarea)
    void run();                    // bucle infinito (tarea)

private:
    enum Pub { P_IMU, P_RANGE_L, P_RANGE_R, P_JOINT, P_ODOM, P_MISSION, P_JUMP, P_COUNT };
    bool connect();
    void disconnect();
    bool publishAll(uint32_t tick);
    bool pub(Pub p, const void* msg);
    void stamp(builtin_interfaces__msg__Time& t);

    RobotState& st_;
    bool support_up_ = false;
    rcl_init_options_t opt_;
    rclc_support_t support_;
    rcl_node_t node_;
    rcl_publisher_t pubs_[P_COUNT];
    sensor_msgs__msg__Imu imu_;
    sensor_msgs__msg__Range rangeL_, rangeR_;
    sensor_msgs__msg__JointState joint_;
    nav_msgs__msg__Odometry odom_;
    std_msgs__msg__Int8 mission_, jump_;
};

}  // namespace scaler
