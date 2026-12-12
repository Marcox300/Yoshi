#pragma once
#include "scaler/I2cBus.hpp"
#include "scaler/Types.hpp"

namespace scaler {

class Mpu6050 {   // +-8 g, +-500 dps, DLPF 44 Hz, 100 Hz
public:
    explicit Mpu6050(I2cBus& bus) : bus_(bus) {}
    bool begin();
    bool calibrate(int samples = 200);     // sensor quieto: offset del giroscopio
    esp_err_t read(ImuSample& out);

private:
    esp_err_t writeReg(uint8_t reg, uint8_t val);
    esp_err_t readRegs(uint8_t reg, uint8_t* dst, size_t len);
    I2cBus& bus_;
    i2c_master_dev_handle_t dev_ = nullptr;
    float bx_ = 0, by_ = 0, bz_ = 0;
};

}  // namespace scaler
