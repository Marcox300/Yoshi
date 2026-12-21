#include "yoshi/Robot.hpp"
#include <cstdio>
#include "esp_log.h"

namespace yoshi {

static const char* TAG = "robot";

void Robot::begin()
{
    Motor::initTimer();
    Servo::initTimer();
    mL.begin(); mR.begin(); winch.begin();
    encL.begin(); encR.begin();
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
        // Diagnostico: que responde en el bus. Esperado: 0x30/0x31 (ToF), 0x53 (ADXL345), 0x68 (ITG-3205) y
        // 0x1E o 0x0D (magnetometro de la GY-85, sin usar).
        char found[128] = "";
        int len = 0;
        for (uint8_t a = 0x08; a < 0x78 && len < (int)sizeof(found) - 6; a++)
            if (i2c.probe(a)) len += snprintf(found + len, sizeof(found) - len, " 0x%02X", a);
        ESP_LOGI(TAG, "I2C responde en:%s", len ? found : " (nada)");
    } else {
        ESP_LOGE(TAG, "no arranca el bus I2C");
    }
    ESP_LOGI(TAG, "imu=%d tofL=%d tofR=%d", imuOk, tl, tr);
    state.modify([&](RobotData& d) { d.imuOk = imuOk; d.tofLOk = tl; d.tofROk = tr; });
}

}  // namespace yoshi
