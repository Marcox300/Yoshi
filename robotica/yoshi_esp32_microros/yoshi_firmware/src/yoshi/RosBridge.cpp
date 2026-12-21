#include "yoshi/RosBridge.hpp"
#include <cmath>
#include <initializer_list>
#include <cstring>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "yoshi/config.hpp"

extern "C" {
#include <rosidl_runtime_c/string_functions.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>
#include <uros_network_interfaces.h>
}

namespace yoshi {

static const char* TAG = "ros";
// Al cerrar no importa el resultado; IDF 6 compila con -Werror=unused-result y (void) no basta con GCC.
static inline void ignore(rcl_ret_t) {}
static constexpr float G = 9.80665f, DEG2RAD = 0.01745329252f;

RosBridge::RosBridge(RobotState& s) : st_(s)
{
    for (auto& p : pubs_) p = rcl_get_zero_initialized_publisher();

    sensor_msgs__msg__Imu__init(&imu_);
    rosidl_runtime_c__String__assign(&imu_.header.frame_id, "imu_link");
    for (int i : {0, 4, 8}) {
        imu_.orientation_covariance[i] = 0.02;
        imu_.angular_velocity_covariance[i] = 0.01;
        imu_.linear_acceleration_covariance[i] = 0.1;
    }

    sensor_msgs__msg__Range__init(&rangeL_);
    sensor_msgs__msg__Range__init(&rangeR_);
    rosidl_runtime_c__String__assign(&rangeL_.header.frame_id, "tof_left_link");
    rosidl_runtime_c__String__assign(&rangeR_.header.frame_id, "tof_right_link");
    for (auto* r : {&rangeL_, &rangeR_}) {
        r->radiation_type = sensor_msgs__msg__Range__INFRARED;
        r->field_of_view = 0.44f;
        r->min_range = 0.03f;
        r->max_range = cfg::TOF_MAX_MM / 1000.0f;
    }

    // joint_states: rad (manivelas/servo), m (carro estimado) y ranura ITR9608 [0..19].
    sensor_msgs__msg__JointState__init(&joint_);
    static const char* names[6] = {"crank_l", "crank_r", "carriage", "latch_servo", "crank_l_slot", "crank_r_slot"};
    rosidl_runtime_c__String__Sequence__init(&joint_.name, 6);
    rosidl_runtime_c__double__Sequence__init(&joint_.position, 6);
    for (int i = 0; i < 6; i++) rosidl_runtime_c__String__assign(&joint_.name.data[i], names[i]);

    nav_msgs__msg__Odometry__init(&odom_);
    rosidl_runtime_c__String__assign(&odom_.header.frame_id, "odom");
    rosidl_runtime_c__String__assign(&odom_.child_frame_id, "base_link");
    for (int i : {0, 7, 14, 21, 28, 35}) {
        odom_.pose.covariance[i] = 0.05;
        odom_.twist.covariance[i] = 0.05;
    }
    std_msgs__msg__Int8__init(&mission_);
    std_msgs__msg__Int8__init(&jump_);
}

void RosBridge::initNetwork()
{
#if defined(CONFIG_MICRO_ROS_ESP_NETIF_WLAN) || defined(CONFIG_MICRO_ROS_ESP_NETIF_ENET)
    ESP_ERROR_CHECK(uros_network_interface_initialize());
#endif
}

void RosBridge::stamp(builtin_interfaces__msg__Time& t)
{
    int64_t ns = rmw_uros_epoch_nanos();                 // hora del PC (tras sync_session)
    if (ns <= 0) ns = esp_timer_get_time() * 1000LL;     // sin sincronizar: tiempo desde el arranque
    t.sec = static_cast<int32_t>(ns / 1000000000LL);
    t.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
}

bool RosBridge::connect()
{
    rcl_allocator_t alloc = rcl_get_default_allocator();
    opt_ = rcl_get_zero_initialized_init_options();
    if (rcl_init_options_init(&opt_, alloc) != RCL_RET_OK) return false;
    rmw_init_options_t* rmw = rcl_init_options_get_rmw_init_options(&opt_);
    rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw);
    if (rmw_uros_ping_agent_options(500, 1, rmw) != RMW_RET_OK) {   // sin agente: reintentar luego
        ignore(rcl_init_options_fini(&opt_));
        return false;
    }

#define TRY(x) do { rcl_ret_t rc_ = (x); if (rc_ != RCL_RET_OK) { ESP_LOGE(TAG, "%s -> %d", #x, (int)rc_); disconnect(); return false; } } while (0)
    TRY(rclc_support_init_with_options(&support_, 0, nullptr, &opt_, &alloc));
    support_up_ = true;
    node_ = rcl_get_zero_initialized_node();
    TRY(rclc_node_init_default(&node_, "yoshi_esp32", "yoshi", &support_));   // topics bajo /yoshi/

    // sensores a alta frecuencia: best effort. joint_states, odom y estados: reliable
    // (robot_state_publisher y RViz se suscriben por defecto en reliable).
    TRY(rclc_publisher_init_best_effort(&pubs_[P_IMU], &node_, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data"));
    TRY(rclc_publisher_init_best_effort(&pubs_[P_RANGE_L], &node_, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "range/left"));
    TRY(rclc_publisher_init_best_effort(&pubs_[P_RANGE_R], &node_, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "range/right"));
    TRY(rclc_publisher_init_default(&pubs_[P_JOINT], &node_, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "joint_states"));
    TRY(rclc_publisher_init_default(&pubs_[P_ODOM], &node_, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));
    TRY(rclc_publisher_init_default(&pubs_[P_MISSION], &node_, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int8), "mission/state"));
    TRY(rclc_publisher_init_default(&pubs_[P_JUMP], &node_, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int8), "jump/state"));
#undef TRY
    rmw_uros_sync_session(1000);
    ESP_LOGI(TAG, "conectado al agente micro-ROS");
    return true;
}

void RosBridge::disconnect()
{
    for (auto& p : pubs_) {
        if (rcl_publisher_is_valid(&p)) ignore(rcl_publisher_fini(&p, &node_));
        p = rcl_get_zero_initialized_publisher();
    }
    if (rcl_node_is_valid(&node_)) ignore(rcl_node_fini(&node_));
    if (support_up_) { ignore(rclc_support_fini(&support_)); support_up_ = false; }
    ignore(rcl_init_options_fini(&opt_));
}

bool RosBridge::pub(Pub p, const void* msg)
{
    return rcl_publish(&pubs_[p], msg, nullptr) == RCL_RET_OK;
}

bool RosBridge::publishAll(uint32_t tick)
{
    RobotData d = st_.get();
    bool ok = true;

    // IMU: 50 Hz
    stamp(imu_.header.stamp);
    float cr = std::cos(d.roll * 0.5f), sr = std::sin(d.roll * 0.5f);
    float cp = std::cos(d.pitch * 0.5f), sp = std::sin(d.pitch * 0.5f);
    float cy = std::cos(d.yaw * 0.5f), sy = std::sin(d.yaw * 0.5f);
    imu_.orientation.w = cr * cp * cy + sr * sp * sy;
    imu_.orientation.x = sr * cp * cy - cr * sp * sy;
    imu_.orientation.y = cr * sp * cy + sr * cp * sy;
    imu_.orientation.z = cr * cp * sy - sr * sp * cy;
    imu_.angular_velocity.x = d.imu.gx * DEG2RAD;
    imu_.angular_velocity.y = d.imu.gy * DEG2RAD;
    imu_.angular_velocity.z = d.imu.gz * DEG2RAD;
    imu_.linear_acceleration.x = d.imu.ax * G;
    imu_.linear_acceleration.y = d.imu.ay * G;
    imu_.linear_acceleration.z = d.imu.az * G;
    ok &= pub(P_IMU, &imu_);

    if (tick % cfg::PUB_JOINT_EVERY == 0) {
        stamp(joint_.header.stamp);
        joint_.position.data[0] = d.crankL;
        joint_.position.data[1] = d.crankR;
        joint_.position.data[2] = d.carriageM;                       // estimada
        joint_.position.data[3] = (d.servoDeg - cfg::SERVO_REST_DEG) * DEG2RAD;
        joint_.position.data[4] = d.crankLSlot;
        joint_.position.data[5] = d.crankRSlot;
        ok &= pub(P_JOINT, &joint_);
    }
    if (tick % cfg::PUB_ODOM_EVERY == 0) {
        stamp(odom_.header.stamp);
        odom_.pose.pose.position.x = d.odom.x;
        odom_.pose.pose.position.y = d.odom.y;
        odom_.pose.pose.orientation.z = std::sin(d.odom.yaw * 0.5f);
        odom_.pose.pose.orientation.w = std::cos(d.odom.yaw * 0.5f);
        odom_.twist.twist.linear.x = d.speed;
        ok &= pub(P_ODOM, &odom_);
    }
    if (tick % cfg::PUB_RANGE_EVERY == 0) {
        stamp(rangeL_.header.stamp);
        stamp(rangeR_.header.stamp);
        rangeL_.range = d.tofL == TOF_INVALID ? INFINITY : d.tofL / 1000.0f;
        rangeR_.range = d.tofR == TOF_INVALID ? INFINITY : d.tofR / 1000.0f;
        ok &= pub(P_RANGE_L, &rangeL_);
        ok &= pub(P_RANGE_R, &rangeR_);
    }
    if (tick % cfg::PUB_STATE_EVERY == 0) {
        mission_.data = static_cast<int8_t>(d.mission);
        jump_.data = static_cast<int8_t>(d.jump);
        ok &= pub(P_MISSION, &mission_);
        ok &= pub(P_JUMP, &jump_);
    }
    return ok;
}

void RosBridge::run()
{
    bool up = false;
    uint32_t tick = 0, fails = 0;
    for (;;) {
        if (!up) {
            up = connect();
            if (!up) { vTaskDelay(pdMS_TO_TICKS(2000)); continue; }
            tick = fails = 0;
        }
        TickType_t t0 = xTaskGetTickCount();
        fails = publishAll(tick) ? 0 : fails + 1;
        tick++;
        if (tick % 100 == 0 && rmw_uros_ping_agent(100, 1) != RMW_RET_OK) fails = 99;
        if (tick % 3000 == 0) rmw_uros_sync_session(500);        // re-sincroniza la hora cada ~60 s
        if (fails >= 5) {
            ESP_LOGW(TAG, "agente perdido, reconectando");
            disconnect();
            up = false;
            continue;
        }
        vTaskDelayUntil(&t0, pdMS_TO_TICKS(cfg::PUB_TICK_MS));
    }
}

}  // namespace yoshi
