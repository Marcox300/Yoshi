#include "esp_log.h"
#include "yoshi/Robot.hpp"

static const char* TAG = "yoshi";

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "=== yoshi firmware ===");
    auto* robot = new yoshi::Robot();   // vive para siempre
    robot->begin();                      // HAL: motores, encoders, servo, switch, ToF, IMU
    yoshi::RosBridge::initNetwork();    // WiFi
    yoshi::startTasks(*robot);          // imu, tof, control(+mision), ros
}
