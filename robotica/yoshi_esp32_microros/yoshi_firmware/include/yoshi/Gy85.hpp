#pragma once
#include "yoshi/I2cBus.hpp"
#include "yoshi/Types.hpp"

namespace yoshi {

// IMU GY-85: ADXL345 (acelerometro, +-16 g resolucion completa) + ITG-3205 (giroscopio, +-2000 dps, DLPF 42 Hz),
// ambos a 100 Hz. Igual que electronics/pruebas_realizadas/prueba_electronica/main/main.c salvo el rango del
// acelerometro (alli +-2 g: recortaria el impacto del aterrizaje). El magnetometro no se usa (motores cerca).
class Gy85 {
public:
    explicit Gy85(I2cBus& bus) : bus_(bus) {}
    bool begin();
    bool calibrate(int samples = 200);     // robot quieto: offset del giroscopio y comprobacion de los datos
    esp_err_t read(ImuSample& out);        // g y grados/s

private:
    esp_err_t write(i2c_master_dev_handle_t d, uint8_t reg, uint8_t val);
    esp_err_t readRegs(i2c_master_dev_handle_t d, uint8_t reg, uint8_t* dst, size_t len);
    I2cBus& bus_;
    i2c_master_dev_handle_t acc_ = nullptr, gyr_ = nullptr;
    float bx_ = 0, by_ = 0, bz_ = 0;
};

}  // namespace yoshi
