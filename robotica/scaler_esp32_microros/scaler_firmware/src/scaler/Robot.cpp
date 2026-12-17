#include "scaler/Robot.hpp"
#include "esp_log.h"

namespace scaler {

static const char* TAG = "robot";

void Robot::begin()
{
    Motor::initTimer();
    Servo::initTimer();
    mL.begin(); mR.begin(); winch.begin();
    encL.begin(); encR.begin(); encW.begin();
    servo.begin();
    latch.begin();
    startBtn.begin();
    led.begin();
    jump.begin();                          // servo en reposo, winch parado

    bool imuOk = false, tl = false, tr = false;
    if (i2c.begin(cfg::I2C_SDA, cfg::I2C_SCL) == ESP_OK) {
        tofL.powerDown();                  // los dos en reset antes de repartir direcciones
        tofR.powerDown();
        tl = tofL.begin();
        tr = tofR.begin();
        imuOk = imu.begin() && imu.calibrate();
    } else {
        ESP_LOGE(TAG, "no arranca el bus I2C");
    }
    ESP_LOGI(TAG, "imu=%d tofL=%d tofR=%d", imuOk, tl, tr);
    state.modify([&](RobotData& d) { d.imuOk = imuOk; d.tofLOk = tl; d.tofROk = tr; });
}

}  // namespace scaler
