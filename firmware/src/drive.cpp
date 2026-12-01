#include "drive.h"
#include <math.h>

// ============================================================
// 方向约定
// 左右电机镜像安装，所以右轮电气方向取反。
// 若实测"前进指令导致原地打转"，把对应的 +1/-1 对调即可。
// ============================================================
static const int8_t DIR_SIGN[2] = { +1, -1 };

static const uint8_t IN1[2] = { PIN_AIN1, PIN_BIN1 };
static const uint8_t IN2[2] = { PIN_AIN2, PIN_BIN2 };

// ---------- PWM ----------
static const int PWM_FREQ_HZ  = 20000;   // 20kHz，高于人耳，避开编码器带宽
static const int PWM_RES_BITS = 10;      // 10bit = 1024 级，低速更细腻
static const int PWM_FULL     = (1 << PWM_RES_BITS) - 1;

struct PwmCh { uint8_t pin; uint8_t ch; };
static PwmCh s_pwm[2] = { { PIN_PWMA, 0 }, { PIN_PWMB, 1 } };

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
static volatile int32_t s_cntL = 0;
static volatile int32_t s_cntR = 0;
static int32_t s_prevL = 0, s_prevR = 0;
static volatile bool s_encAlive = false;

// A 相上升沿计数，同时读 B 相判方向（1 倍频，够用于测速）
static void IRAM_ATTR isrEncL() {
    s_cntL += (digitalRead(PIN_ENC_LB) ? 1 : -1);
    s_encAlive = true;
}
static void IRAM_ATTR isrEncR() {
    s_cntR += (digitalRead(PIN_ENC_RB) ? 1 : -1);
    s_encAlive = true;
}

// 5 点滑动平均，把 10ms 窗口的量化噪声压下去
static float s_ringL[5] = {0}, s_ringR[5] = {0};
static uint8_t s_ringIdx = 0;

static float ringAvg(const float* r) {
    float s = 0;
    for (int i = 0; i < 5; i++) s += r[i];
    return s / 5.0f;
}

// ============================================================
void Drive::begin() {
    // 默认安全状态：驱动关断、方向脚全低
    pinMode(PIN_STBY, OUTPUT);
    digitalWrite(PIN_STBY, LOW);

    for (int i = 0; i < 2; i++) {
        pinMode(IN1[i], OUTPUT);
        pinMode(IN2[i], OUTPUT);
        digitalWrite(IN1[i], LOW);
        digitalWrite(IN2[i], LOW);
        pwmInit(s_pwm[i]);
        pwmOut(s_pwm[i], 0);
    }

    pinMode(PIN_ENC_LA, INPUT_PULLUP);
    pinMode(PIN_ENC_LB, INPUT_PULLUP);
    pinMode(PIN_ENC_RA, INPUT_PULLUP);
    pinMode(PIN_ENC_RB, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(PIN_ENC_LA), isrEncL, RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_RA), isrEncR, RISING);

    s_prevL = s_cntL;
    s_prevR = s_cntR;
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
    for (int i = 0; i < 2; i++) {
        pwmOut(s_pwm[i], 0);
        digitalWrite(IN1[i], LOW);
        digitalWrite(IN2[i], LOW);
    }
    digitalWrite(PIN_STBY, LOW);       // 全桥关断，电机自由滑行
    refL_ = refR_ = 0;
    integL_ = integR_ = 0;
    rpmL_ = rpmR_ = 0;
    for (int i = 0; i < 5; i++) { s_ringL[i] = 0; s_ringR[i] = 0; }
}

void Drive::coast() {
    for (int i = 0; i < 2; i++) {
        pwmOut(s_pwm[i], 0);
        digitalWrite(IN1[i], LOW);
        digitalWrite(IN2[i], LOW);
    }
    digitalWrite(PIN_STBY, HIGH);      // 保持使能但不输出，用于惯量/反电动势测量
}

// ============================================================
// 主控制入口：10ms 周期
// ============================================================
void Drive::update(float dt, int8_t throttle, int8_t steer) {
    if (dt <= 0.0001f) return;

    // ---------- 1. 读编码器、算转速 ----------
    int32_t cL = s_cntL;
    int32_t cR = s_cntR;
    int32_t dL = cL - s_prevL;
    int32_t dR = cR - s_prevR;
    s_prevL = cL;
    s_prevR = cR;

    float rL = (dL / ENC_CPR_SINGLE) / dt * 60.0f * DIR_SIGN[0];
    float rR = (dR / ENC_CPR_SINGLE) / dt * 60.0f * DIR_SIGN[1];

    s_ringL[s_ringIdx] = rL;
    s_ringR[s_ringIdx] = rR;
    s_ringIdx = (s_ringIdx + 1) % 5;

    rpmL_ = ringAvg(s_ringL);
    rpmR_ = ringAvg(s_ringR);
    encAlive_ = s_encAlive;

    distM_ += ((dL * DIR_SIGN[0] + dR * DIR_SIGN[1]) * 0.5f)
              / ENC_CPR_SINGLE * WHEEL_CIRC_M;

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
        applyWheel(0, 0.0f, dt);
        applyWheel(1, 0.0f, dt);
    } else {
        digitalWrite(PIN_STBY, HIGH);
        applyWheel(0, lN * tuning_.maxRpm, dt);
        applyWheel(1, rN * tuning_.maxRpm, dt);
    }

    // ---------- 3. 堵转判断 ----------
    bool commanded = (fabsf(refL_) > 5.0f) || (fabsf(refR_) > 5.0f);
    bool notMoving = (fabsf(rpmL_) < STALL_RPM_EPS) && (fabsf(rpmR_) < STALL_RPM_EPS);
    if (commanded && notMoving) {
        stallMs_ += (uint32_t)(dt * 1000.0f);
        if (stallMs_ > STALL_TIMEOUT_MS) {
            stall_ = true;
            stop();
        }
    } else {
        stallMs_ = 0;
    }
}

// ============================================================
// 单轮：斜坡 + 前馈 + PI + 抗饱和 + 起转台阶
// ============================================================
void Drive::applyWheel(int idx, float tgt, float dt) {
    float& ref  = (idx == 0) ? refL_   : refR_;
    float& ig   = (idx == 0) ? integL_ : integR_;
    float  meas = (idx == 0) ? rpmL_   : rpmR_;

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
int32_t Drive::rawL() const { return s_cntL; }
int32_t Drive::rawR() const { return s_cntR; }

void Drive::resetOdometer() {
    distM_ = 0;
    s_prevL = s_cntL;
    s_prevR = s_cntR;
}
