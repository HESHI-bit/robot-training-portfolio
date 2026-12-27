#pragma once
#include <Arduino.h>
#include "pin_config.h"

// ============================================================
// 底盘驱动层：TB6612 + 编码器 + 速度环 + 安全停机
// 上层（main）只负责"给油门和转向"，不关心 PWM 与 PI 细节
// ============================================================

struct DriveTuning {
    float maxRpm      = MOTOR_RATED_RPM;  // 指令上限，默认取额定转速
    // 加速度上限 rpm/s。28 太保守：0->满速(28rpm)要 1s，换向 2s，操作感迟钝。
    // 2026-12-27 提到 80：满速爬升 0.35s。堵转电流仍由 pwmCapPct=45% 兜底，
    // 若爬墙起步出现打滑/电流尖峰再降回 40~60。
    float accRpmPerSec = 80.0f;
    float kickPwmPct  = 18.0f;            // 起转台阶，越过死区
    // 占空比硬上限。真机模式设为 45%：
    //   电机内阻约 5Ω（12V/2.4A），45% 占空比下堵转电流约 1.08A，
    //   仍低于 TB6612 连续 1.2A，但余量变小；60% 时堵转 1.44A 会超规格。
    //   真机由编码器闭环 + 堵转检测兜底，堵转 1s 会自动停车。
    float pwmCapPct   = 45.0f;
    float kp          = 0.8f;
    float ki          = 4.0f;
};

class Drive {
public:
    void  begin();
    void  setTuning(const DriveTuning& t) { tuning_ = t; }

    // 每 10ms 调用一次；throttle/steer 均为 -100..100
    void  update(float dt, int8_t throttle, int8_t steer);

    // 立即停止：切断 PWM + 两块驱动板 STBY 拉低（默认安全状态）
    void  stop();
    void  coast();

    // 单轮直驱诊断：pct -45..+45，绕过 PI/斜坡，直接给该轮 PWM。
    // 用于区分"电机驱动通道问题"与"编码器反馈问题"。
    void  directWheel(int idx, int pct);

    // 上层只看左右两侧；内部 4 轮：左侧 = M1+M3，右侧 = M2+M4
    float   rpmL() const;
    float   rpmR() const;
    int32_t rawL() const;
    int32_t rawR() const;

    // 单轮调试用：0=M1左前 1=M2右前 2=M3左后 3=M4右后
    float   rpmAt(int i) const;
    int32_t rawAt(int i) const;

    float   distanceM() const { return distM_; }
    bool    stall() const { return stall_; }
    bool    encoderAlive() const { return encAlive_; }
    void    clearStall() { stall_ = false; stallMs_ = 0; }
    void    resetOdometer();

private:
    void  applyWheel(int idx, float targetRpm, float dt);
    void  setMotor(int idx, int duty);   // duty: -PWM_MAX..PWM_MAX

    DriveTuning tuning_;
    float rpm_[4]   = {0, 0, 0, 0};   // 实测转速（各轮独立）
    float ref_[4]   = {0, 0, 0, 0};   // 斜坡后的参考转速
    float integ_[4] = {0, 0, 0, 0};   // PI 积分项
    float distM_ = 0;
    bool  stall_ = false;
    bool  encAlive_ = false;
    uint32_t stallMs_ = 0;
    uint32_t moveMs_ = 0;   // 有油门指令的累计时间，用于起步保护（前 800ms 不判堵转）
};
