#pragma once
#include "scaler/AttitudeEstimator.hpp"
#include "scaler/DriveTrain.hpp"
#include "scaler/Encoder.hpp"
#include "scaler/I2cBus.hpp"
#include "scaler/JumpMechanism.hpp"
#include "scaler/LimitSwitch.hpp"
#include "scaler/Led.hpp"
#include "scaler/Mission.hpp"
#include "scaler/Motor.hpp"
#include "scaler/Mpu6050.hpp"
#include "scaler/ObstacleDetector.hpp"
#include "scaler/Odometry.hpp"
#include "scaler/RobotState.hpp"
#include "scaler/RosBridge.hpp"
#include "scaler/Servo.hpp"
#include "scaler/TofSensor.hpp"
#include "scaler/config.hpp"

namespace scaler {

// Agrupa todos los objetos del robot. Los constructores no tocan hardware; begin() lo inicializa.
struct Robot {
    I2cBus i2c;
    Motor mL{cfg::N20L_PWM, cfg::N20L_IN1, cfg::N20L_IN2, cfg::CH_N20L, cfg::N20L_INVERT};
    Motor mR{cfg::N20R_PWM, cfg::N20R_IN1, cfg::N20R_IN2, cfg::CH_N20R, cfg::N20R_INVERT};
    Motor winch{cfg::WINCH_PWM, cfg::WINCH_IN1, cfg::WINCH_IN2, cfg::CH_WINCH, cfg::WINCH_INVERT};
    Encoder encL{cfg::ENC_L_A, cfg::ENC_L_B, cfg::ENC_TICKS_PER_CRANK_REV, cfg::ENC_L_INVERT};
    Encoder encR{cfg::ENC_R_A, cfg::ENC_R_B, cfg::ENC_TICKS_PER_CRANK_REV, cfg::ENC_R_INVERT};
    Encoder encW{cfg::ENC_W_A, cfg::ENC_W_B, cfg::ENC_W_TICKS_PER_REV, cfg::ENC_W_INVERT};
    Servo servo{cfg::SERVO_PIN, cfg::CH_SERVO};
    LimitSwitch latch{cfg::LATCH_PIN, cfg::LATCH_ACTIVE_LOW, cfg::LATCH_INTERNAL_PULLUP};
    Led led{cfg::LED_PIN};
    LimitSwitch startBtn{cfg::START_PIN, true, true};   // boton de inicio / parada
    bool autoMission = true;                           // false: la mision no actua y controlas tu desde main
    Mpu6050 imu{i2c};
    TofSensor tofL{i2c, cfg::TOF1_XSHUT, cfg::TOF1_ADDR};
    TofSensor tofR{i2c, cfg::TOF2_XSHUT, cfg::TOF2_ADDR};
    DriveTrain drive{mL, mR, encL, encR};
    JumpMechanism jump{winch, encW, servo, latch};
    AttitudeEstimator att;
    ObstacleDetector obs;
    Odometry odom;
    RobotState state;
    Mission mission{drive, jump, att, obs, state};
    RosBridge ros{state};

    void begin();
};

void startTasks(Robot& r);   // tasks.cpp

}  // namespace scaler
