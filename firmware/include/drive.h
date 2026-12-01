#pragma once
#include <Arduino.h>
#include "pin_config.h"

// ============================================================
// 底盘驱动层：TB6612 + 编码器 + 速度环 + 安全停机
// 上层（main）只负责"给油门和转向"，不关心 PWM 与 PI 细节
// ============================================================

struct DriveTuning {
    float maxRpm      = MOTOR_RATED_RPM;  // 指令上限，默认取额定转速
    float accRpmPerSec = 28.0f;           // 加速度上限
    float kickPwmPct  = 18.0f;            // 起转台阶，越过死区
    float pwmCapPct   = 60.0f;            // 占空比硬上限（首次调试） 
    float kp          = 0.8f;
    float ki          = 4.0f;
};

class Drive {
public:
    void  begin();
    void  setTuning(const DriveTuning& t) { tuning_ = t; }

    // 每 10ms 调用一次；throttle/steer 均为 -100..100
    void  update(float dt, int8_t throttle, int8_t steer);

    // 立即停止：切断 PWM + STBY 拉低（默认安全状态）
    void  stop();
    void  coast();

    // 反馈量
    float   rpmL() const { return rpmL_; }
    float   rpmR() const { return rpmR_; }
    int32_t rawL() const;
    int32_t rawR() const;
    float   distanceM() const { return distM_; }
    bool    stall() const { return stall_; }
    bool    encoderAlive() const { return encAlive_; }
    void    clearStall() { stall_ = false; stallMs_ = 0; }
    void    resetOdometer();

private:
    void  applyWheel(int idx, float targetRpm, float dt);
    void  setMotor(int idx, int duty);   // duty: -PWM_MAX..PWM_MAX

    DriveTuning tuning_;
    float rpmL_ = 0, rpmR_ = 0;
    float refL_ = 0, refR_ = 0;          // 斜坡后的参考转速
    float integL_ = 0, integR_ = 0;
    float distM_ = 0;
    bool  stall_ = false;
    bool  encAlive_ = false;
    uint32_t stallMs_ = 0;
};
