#include "drive.h"
#include <math.h>

// ============================================================
// 轮子索引：0=M1左前 1=M2右前 2=M3左后 3=M4右后
// 侧映射：0=左 1=右
// ============================================================
static const uint8_t SIDE[4] = { 0, 1, 0, 1 };

// ============================================================
// 方向约定
// 索引：0=M1左前 1=M2右前 2=M3左后 3=M4右后
// DIR_SIGN：只作用于【输出占空比】。2026-12-27 实测电机重装后，
// M2 的"电正方向"变成朝车尾滚，输出需取反 -> DIR_SIGN[1] = -1。
// ENC_SIGN：只作用于【编码器 rpm/里程换算】。M2 输出取反后，
// 车前进时编码器本身已读正数（W1 实测：e=+1 时 d=-2323，
// 则 e=-1 即前滚时 d=+2323），故 ENC_SIGN 全 +1。
// 注意：两者绝不能再用同一个数组——混用会让 M2 的 rpm 变负，
// App 右轮速度 = (M2负 + M4正)/2 ≈ 0，显示在 0 附近徘徊。
// ============================================================
static const int8_t DIR_SIGN[4] = { +1, -1, +1, +1 };
static const int8_t ENC_SIGN[4] = { +1, +1, +1, +1 };

static const uint8_t IN1[4]  = { PIN_AIN1, PIN_BIN1, PIN_AIN3, PIN_BIN3 };
static const uint8_t IN2[4]  = { PIN_AIN2, PIN_BIN2, PIN_AIN4, PIN_BIN4 };
static const uint8_t STBY[2] = { PIN_STBY1, PIN_STBY2 };

// ---------- 编码器状态 ----------
// 声明必须放在 allEncodersReady() 之前，否则编译报 "not declared in this scope"
static volatile bool s_encAlive = false;

// ---------- 编码器就绪检查 ----------
[[maybe_unused]] static bool allEncodersReady() {
    return s_encAlive;  // 台架模式下编码器中断未启用，s_encAlive 永远 false
    // 真机模式下收到过脉冲后 s_encAlive=true
}

// ---------- PWM ----------
static const int PWM_FREQ_HZ  = 20000;   // 20kHz，高于人耳，避开编码器带宽
static const int PWM_RES_BITS = 10;      // 10bit = 1024 级，低速更细腻
static const int PWM_FULL     = (1 << PWM_RES_BITS) - 1;

struct PwmCh { uint8_t pin; uint8_t ch; };
static PwmCh s_pwm[4] = {
    { PIN_PWMA, 0 }, { PIN_PWMB, 1 }, { PIN_PWMC, 2 }, { PIN_PWMD, 3 }
};

static void pwmInit(PwmCh& p) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttach(p.pin, PWM_FREQ_HZ, PWM_RES_BITS);
#else
    ledcSetup(p.ch, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(p.pin, p.ch);
#endif
}

static void pwmOut(PwmCh& p, int duty) {
    duty = constrain(duty, 0, PWM_FULL);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(p.pin, (uint32_t)duty);
#else
    ledcWrite(p.ch, (uint32_t)duty);
#endif
}

// ---------- 编码器 ----------
static const uint8_t ENC_A[4] = { PIN_ENC_L1A, PIN_ENC_R1A, PIN_ENC_L2A, PIN_ENC_R2A };
static const uint8_t ENC_B[4] = { PIN_ENC_L1B, PIN_ENC_R1B, PIN_ENC_L2B, PIN_ENC_R2B };

static volatile int32_t s_cnt[4] = {0, 0, 0, 0};
static int32_t s_prev[4] = {0, 0, 0, 0};

// A 相上升沿计数，同时读 B 相判方向（1 倍频，够用于测速）
// ISR 不能带参数，所以四个通道各写一个函数
static void IRAM_ATTR isrEnc0() { s_cnt[0] += (digitalRead(ENC_B[0]) ? 1 : -1); s_encAlive = true; }
static void IRAM_ATTR isrEnc1() { s_cnt[1] += (digitalRead(ENC_B[1]) ? 1 : -1); s_encAlive = true; }
static void IRAM_ATTR isrEnc2() { s_cnt[2] += (digitalRead(ENC_B[2]) ? 1 : -1); s_encAlive = true; }
static void IRAM_ATTR isrEnc3() { s_cnt[3] += (digitalRead(ENC_B[3]) ? 1 : -1); s_encAlive = true; }

static void (*const s_isr[4])() = { isrEnc0, isrEnc1, isrEnc2, isrEnc3 };

// 5 点滑动平均，把 10ms 窗口的量化噪声压下去
static float s_ring[4][5] = {};
static uint8_t s_ringIdx = 0;

static float ringAvg(const float* r) {
    float s = 0;
    for (int i = 0; i < 5; i++) s += r[i];
    return s / 5.0f;
}

// ============================================================
void Drive::begin() {
    // 默认安全状态：两块驱动板全关断、方向脚全低
    for (int b = 0; b < 2; b++) {
        pinMode(STBY[b], OUTPUT);
        digitalWrite(STBY[b], LOW);
    }

    for (int i = 0; i < 4; i++) {
        pinMode(IN1[i], OUTPUT);
        pinMode(IN2[i], OUTPUT);
        digitalWrite(IN1[i], LOW);
        digitalWrite(IN2[i], LOW);
        pwmInit(s_pwm[i]);
        pwmOut(s_pwm[i], 0);

        // 必须开内部上拉：JGB37-520 霍尔编码器输出为开集电极，
        // 用 INPUT 时信号线浮空，会读不到脉冲（表现为计数恒 0 或随机小负数）。
        pinMode(ENC_A[i], INPUT_PULLUP);
        pinMode(ENC_B[i], INPUT_PULLUP);
    }

#if ENC_INT_ENABLE
    // 中断必须先挂，再等编码器就绪；否则 s_encAlive 永远 false，自检必然误报
    for (int i = 0; i < 4; i++) {
        attachInterrupt(digitalPinToInterrupt(ENC_A[i]), s_isr[i], RISING);
    }
    Serial.println("[ENC] 4 interrupts attached");
#else
    Serial.println("[ENC] interrupts OFF (ENC_INT_ENABLE=0), rpm stays 0");
#endif

#if !BENCH_MODE
    // 真机模式：等待编码器就绪，1500ms 超时降级
    uint32_t t0 = millis();
    while (!allEncodersReady() && millis() - t0 < 1500) {
        delay(5);  // 让出 CPU，顺便喂狗
    }
    if (!allEncodersReady()) {
        Serial.println("[WARN] 编码器未接齐，跳过闭环自检，进入开环台架模式");
    } else {
        Serial.println("[ENC] all 4 encoders ready");
    }
#else
    // 台架模式：跳过闭环自检，直接就绪
    Serial.println("[ENC] bench mode: encoder check skipped");
#endif

    for (int i = 0; i < 4; i++) s_prev[i] = s_cnt[i];
    s_ringIdx = 0;
}

void Drive::setMotor(int idx, int duty) {
    if (duty > 0) {
        digitalWrite(IN1[idx], HIGH);
        digitalWrite(IN2[idx], LOW);
    } else if (duty < 0) {
        digitalWrite(IN1[idx], LOW);
        digitalWrite(IN2[idx], HIGH);
    } else {
        digitalWrite(IN1[idx], LOW);
        digitalWrite(IN2[idx], LOW);
    }
    pwmOut(s_pwm[idx], abs(duty));
}

void Drive::stop() {
    for (int i = 0; i < 4; i++) {
        pwmOut(s_pwm[i], 0);
        digitalWrite(IN1[i], LOW);
        digitalWrite(IN2[i], LOW);
        ref_[i] = 0;
        integ_[i] = 0;
        // 不清零 rpm_ 和 s_ring：保留真实转速读数，避免 fault 期间每 10ms 清零
        // 导致 rpm 永远显示 0（曾造成心跳 rpm 恒 0 的假象）。
    }
    for (int b = 0; b < 2; b++) digitalWrite(STBY[b], LOW);   // 全桥关断，电机自由滑行
}

void Drive::coast() {
    for (int i = 0; i < 4; i++) {
        pwmOut(s_pwm[i], 0);
        digitalWrite(IN1[i], LOW);
        digitalWrite(IN2[i], LOW);
    }
    for (int b = 0; b < 2; b++) digitalWrite(STBY[b], HIGH);  // 保持使能但不输出，用于惯量/反电动势测量
}

void Drive::directWheel(int idx, int pct) {
    if (idx < 0 || idx > 3) return;
    // 只开该轮所在驱动板的 STBY，其余电机保持关断
    for (int b = 0; b < 2; b++) digitalWrite(STBY[b], (b == idx / 2) ? HIGH : LOW);
    int duty = (int)(constrain((float)pct, -tuning_.pwmCapPct, tuning_.pwmCapPct)
                     / 100.0f * PWM_FULL);
    setMotor(idx, (int)(duty * (pct >= 0 ? 1 : -1)) * DIR_SIGN[idx]);
}

// ============================================================
// 主控制入口：10ms 周期
// ============================================================
void Drive::update(float dt, int8_t throttle, int8_t steer) {
    if (dt <= 0.0001f) return;

    // ---------- 1. 读编码器、算转速 ----------
    float dSumL = 0, dSumR = 0;
    for (int i = 0; i < 4; i++) {
        int32_t c = s_cnt[i];
        int32_t d = c - s_prev[i];
        s_prev[i] = c;

        float r = (d / ENC_CPR_SINGLE) / dt * 60.0f * ENC_SIGN[i];
        s_ring[i][s_ringIdx] = r;
        rpm_[i] = ringAvg(s_ring[i]);

        if (SIDE[i] == 0) dSumL += d * ENC_SIGN[i];
        else              dSumR += d * ENC_SIGN[i];
    }
    s_ringIdx = (s_ringIdx + 1) % 5;
    encAlive_ = s_encAlive;

    // 里程：四轮平均位移
    distM_ += ((dSumL + dSumR) * 0.25f) / ENC_CPR_SINGLE * WHEEL_CIRC_M;

    // ---------- 2. 摇杆混合（arcade drive） ----------
    float t = throttle / 100.0f;
    float s = steer / 100.0f;
    float lN = t + s;          // 右转时左轮加速
    float rN = t - s;
    float m = fmaxf(1.0f, fmaxf(fabsf(lN), fabsf(rN)));
    lN /= m;
    rN /= m;

    if (throttle == 0 && steer == 0) {
        // 指令归零：走正常斜坡减速到 0，而不是硬切
        for (int i = 0; i < 4; i++) applyWheel(i, 0.0f, dt);
    } else {
        for (int b = 0; b < 2; b++) digitalWrite(STBY[b], HIGH);
        // 同侧两轮必须严格同速，否则会互相"打架"（电流升高、轮胎磨损、墙面打滑）
        for (int i = 0; i < 4; i++) {
            float n = (SIDE[i] == 0) ? lN : rN;
            applyWheel(i, n * tuning_.maxRpm, dt);
        }
    }

    // ---------- 3. 堵转判断 ----------
#if !BENCH_MODE
    // 保守判据：必须是"所有被指令的轮子都不转"才判堵转。
    // 原因：起步瞬间 rpm 滑动平均尚未建立，且个别轮编码器读数可能滞后，
    // 用"任一轮不转"会误触发，把正常起步判成堵转并锁存。
    bool anyCommanded = false;
    bool allStopped   = true;
    for (int i = 0; i < 4; i++) {
        if (fabsf(ref_[i]) > 5.0f) {
            anyCommanded = true;
            if (fabsf(rpm_[i]) >= STALL_RPM_EPS) {
                allStopped = false;   // 至少有一个轮在转 → 不是堵转
            }
        }
    }
    moveMs_ = anyCommanded ? (moveMs_ + (uint32_t)(dt * 1000.0f)) : 0;

    // 起步保护：给油门后前 800ms 不判堵转，等 rpm 建立
    bool stallDetected = anyCommanded && allStopped && (moveMs_ > 800);
    if (stallDetected) {
        stallMs_ += (uint32_t)(dt * 1000.0f);
        if (stallMs_ > STALL_TIMEOUT_MS) {
            stall_ = true;
            stop();
        }
    } else {
        stallMs_ = 0;
    }
#else
    // 台架模式：没有编码器反馈时 rpm 恒为 0，堵转判断必然在 1.2 秒后误触发。
    // 这里关掉它，改由两道限流兜底：
    //   1. pwmCapPct = 45%  -> 堵转电流约 1.08A，低于 TB6612 连续 1.2A
    //   2. 串口 T 命令 1 秒后自动失效 -> 不会长时间堵转
    stall_ = false;
    stallMs_ = 0;
#endif
}

// ============================================================
// 单轮：斜坡 + 前馈 + PI + 抗饱和 + 起转台阶
// ============================================================
void Drive::applyWheel(int idx, float tgt, float dt) {
    float& ref  = ref_[idx];
    float& ig   = integ_[idx];
    float  meas = rpm_[idx];

    // --- 斜坡，限制加速度 ---
    float step = tuning_.accRpmPerSec * dt;
    if (tgt > ref)      ref = fminf(ref + step, tgt);
    else if (tgt < ref) ref = fmaxf(ref - step, tgt);

    float refAbs = fabsf(ref);
    if (refAbs < 0.05f) {
        ig = 0;
        setMotor(idx, 0);
        return;
    }

    float dir = (ref >= 0) ? 1.0f : -1.0f;
    float err = refAbs - meas * dir;

    // --- PI，单向积分 + 上限钳位（抗饱和） ---
    ig += tuning_.ki * err * dt;
    ig = constrain(ig, 0.0f, tuning_.pwmCapPct);

    // --- 前馈：按转速线性给基础占空比 ---
    float ff = tuning_.kickPwmPct +
               (refAbs / tuning_.maxRpm) * (tuning_.pwmCapPct - tuning_.kickPwmPct);

    float u = ff + tuning_.kp * err + ig;

    // --- 起转台阶：还完全没转时，至少给到死区以上 ---
    if (fabsf(meas) < 0.5f) u = fmaxf(u, tuning_.kickPwmPct);

    u = constrain(u, 0.0f, tuning_.pwmCapPct);

    int duty = (int)(u / 100.0f * PWM_FULL);
    setMotor(idx, (int)(duty * dir) * DIR_SIGN[idx]);
}

// ============================================================
// 上层只看左右两侧：左侧 = M1 + M3，右侧 = M2 + M4
// ============================================================
float Drive::rpmL() const { return (rpm_[0] + rpm_[2]) / 2.0f; }
float Drive::rpmR() const { return (rpm_[1] + rpm_[3]) / 2.0f; }

int32_t Drive::rawL() const { return s_cnt[0] + s_cnt[2]; }
int32_t Drive::rawR() const { return s_cnt[1] + s_cnt[3]; }

float Drive::rpmAt(int i) const { return (i >= 0 && i < 4) ? rpm_[i] : 0.0f; }
int32_t Drive::rawAt(int i) const { return (i >= 0 && i < 4) ? s_cnt[i] : 0; }

void Drive::resetOdometer() {
    distM_ = 0;
    for (int i = 0; i < 4; i++) s_prev[i] = s_cnt[i];
}
