#include "esp_log.h"
#include "scaler/Robot.hpp"

static const char* TAG = "scaler";

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "=== scaler firmware ===");
    auto* robot = new scaler::Robot();   // vive para siempre
    robot->begin();                      // HAL: motores, encoders, servo, switch, ToF, IMU
    scaler::RosBridge::initNetwork();    // WiFi
    scaler::startTasks(*robot);          // imu, tof, control(+mision), ros
}
