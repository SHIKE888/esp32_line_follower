#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <math.h>
#include <string.h>
#include <U8g2lib.h>

#if defined(ESP32)
#include "driver/pcnt.h"
#include "driver/mcpwm.h"
#include "esp_heap_caps.h"
#if __has_include("esp32-hal-psram.h")
#include "esp32-hal-psram.h"
#elif __has_include("esp_psram.h")
#include "esp_psram.h"
#endif
#else
#error "This sketch is for ESP32-S3 (ESP32 Arduino core)"
#endif

// OLED: SSD1306 128x64，迁移到 U8g2（完整缓冲模式，刷新更顺滑）。
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

// -------------------- Pin Map (ESP32-S3) --------------------
// 如与你的开发板引脚不一致，只改这里即可。
// I2C 引脚用于 OLED。
const uint8_t I2C_SDA_PIN = 8;
const uint8_t I2C_SCL_PIN = 9;

// 5路数字循迹输入（从左到右）。
const uint8_t SENSOR_PINS[5] = {11, 12, 13, 14, 15};
// 位置加权：左负右正，中心为 0。
const int8_t SENSOR_WEIGHTS[5] = {-2, -1, 0, 1, 2};

// 电机驱动引脚：IN1/IN2 控方向，PWM 为使能占空比输入。
// 说明：本工程采用“方向脚 + 单路 PWM”的驱动方式（非互补半桥直驱）。
const uint8_t L_IN1_PIN = 4;
const uint8_t L_IN2_PIN = 5;
const uint8_t L_PWM_PIN = 6;
const uint8_t R_IN1_PIN = 16;
const uint8_t R_IN2_PIN = 17;
const uint8_t R_PWM_PIN = 18;

// MG513X 自带 GMR 编码器 A/B 相输入。
const uint8_t L_ENC_A_PIN = 2;
const uint8_t L_ENC_B_PIN = 3;
const uint8_t R_ENC_A_PIN = 41;
const uint8_t R_ENC_B_PIN = 42;

// ESP32 MCPWM 资源配置。
// UNIT0/TIMER0 下，A 路输出左轮 PWM，B 路输出右轮 PWM。
const mcpwm_unit_t PWM_UNIT = MCPWM_UNIT_0;
const mcpwm_timer_t PWM_TIMER = MCPWM_TIMER_0;
const mcpwm_operator_t PWM_OPR_L = MCPWM_OPR_A;
const mcpwm_operator_t PWM_OPR_R = MCPWM_OPR_B;
const uint16_t PWM_FREQ = 20000;

// 方向切换死区（us）：防止正反切换瞬间桥臂冲击。
const uint16_t DIR_SWITCH_DEADTIME_US = 40;

// 控制循环周期（外环+内环同周期），以及上电极性识别时长。
const uint16_t LOOP_DT_MS = 10;
const uint16_t POLARITY_DETECT_MS = 1200;

// -------------------- Encoder / Wheel --------------------
// 轮径 65mm，用于将编码器计数换算成线速度。
const float WHEEL_DIAMETER_M = 0.065f; // 65mm
const float WHEEL_CIRC_M = WHEEL_DIAMETER_M * 3.1415926f;
const uint16_t ENCODER_PPR = 500; // 编码器线数（每圈脉冲线数）
const uint8_t ENCODER_QUAD_X = 4; // A/B 正交四倍频计数
const float COUNTS_PER_REV = (float)(ENCODER_PPR * ENCODER_QUAD_X);

// -------------------- Control Config --------------------
// 电机驱动上限与死区补偿。
const int16_t MAX_PWM = 255;
const int16_t MOTOR_DEADZONE = 32;

// 速度目标单位统一为 m/s。
const float BASE_SPEED_TARGET = 0.55f; // m/s
const float BASE_SPEED_MIN = 0.26f;    // m/s
const float MAX_WHEEL_SPEED = 1.10f;   // m/s
const float MAX_DIFF_SPEED = 0.38f;    // 左右速度差上限（转向能力上限）

// 前馈参数：curv 作用于变化率，bias 作用于当前位置偏差。
const float FF_GAIN_CURV = 0.11f;
const float FF_GAIN_BIAS = 0.07f;
const float FF_LIMIT = 0.20f;

// 丢线重捕分段阈值（按控制周期计数）。
const uint16_t LOST_STAGE1_LAPS = 10;
const uint16_t LOST_STAGE2_LAPS = 32;
const uint16_t SCAN2_FLIP_MS = 220;

// 重捕阶段的底速与转向差速（m/s）。
const float RECOVER_BASE_1 = 0.22f;
const float RECOVER_TURN_1 = 0.17f;
const float RECOVER_BASE_2 = 0.16f;
const float RECOVER_TURN_2 = 0.30f;

// 轮速内环 PI 初值（后续可在线自适应微调）。
const float SPEED_KP_INIT = 260.0f;
const float SPEED_KI_INIT = 110.0f;
const float SPEED_KFF_INIT = 160.0f;

struct PidParamBlock
{
    // magic 用于区分版本/区域，crc 用于数据完整性校验。
    uint16_t magic;
    float kp;
    float ki;
    float kd;
    uint16_t crc;
};

struct SpeedParamBlock
{
    // 速度内环自学习参数块：PI + 左右前馈系数
    uint16_t magic;
    float speedKp;
    float speedKi;
    float speedKffL;
    float speedKffR;
    uint16_t crc;
};

const uint16_t EEPROM_MAGIC_RUN = 0x5A3C;
const uint16_t EEPROM_MAGIC_STABLE = 0x7B4D;
const uint16_t EEPROM_MAGIC_SPEED_RUN = 0x62AE;
const uint16_t EEPROM_MAGIC_SPEED_STABLE = 0x74BF;
const int EEPROM_ADDR_RUN = 0;
const int EEPROM_ADDR_STABLE = EEPROM_ADDR_RUN + (int)sizeof(PidParamBlock) + 16;
const int EEPROM_ADDR_SPEED_RUN = EEPROM_ADDR_STABLE + (int)sizeof(PidParamBlock) + 16;
const int EEPROM_ADDR_SPEED_STABLE = EEPROM_ADDR_SPEED_RUN + (int)sizeof(SpeedParamBlock) + 16;

// 循迹外环 PID 初始值（会被 EEPROM 恢复值覆盖）。
float kp = 0.75f;
float ki = 0.0018f;
float kd = 0.42f;

// 线位置控制相关状态。
float err = 0.0f;
float lastErr = 0.0f;
float integralLine = 0.0f;
float ffOut = 0.0f;
float pidOut = 0.0f;
float posRateNow = 0.0f;

// 每个车轮的目标/实测速度与速度内环积分项。
float targetLeftMps = 0.0f;
float targetRightMps = 0.0f;
float speedLeftMps = 0.0f;
float speedRightMps = 0.0f;
float speedErrIntL = 0.0f;
float speedErrIntR = 0.0f;
float speedKp = SPEED_KP_INIT;
float speedKi = SPEED_KI_INIT;
float speedKffL = SPEED_KFF_INIT;
float speedKffR = SPEED_KFF_INIT;
int16_t lastPwmL = 0;
int16_t lastPwmR = 0;

struct MotorDriveState
{
    int8_t currentSign;
    unsigned long deadtimeUntilUs;
};

MotorDriveState driveStateL = {0, 0};
MotorDriveState driveStateR = {0, 0};

// 传感器归一化结果缓存：默认在内部 RAM，若 PSRAM 可用则迁移到 PSRAM。
float sensorNormLocal[5] = {0};
float *sensorNorm = sensorNormLocal;

// 将统计缓冲迁移到 PSRAM，减少内部 RAM 占用并为算法留出更大工作区。
struct PsramWorkspace
{
    float sensorNormBuf[5];
    float speedHistL[64];
    float speedHistR[64];
    float errHist[128];
};

PsramWorkspace *gPsramWs = nullptr;
bool gPsramReady = false;
bool gPsramOpiMode = false;
uint16_t gHistIdxSpeed = 0;
uint16_t gHistIdxErr = 0;
bool whiteStateIsHigh = true;
bool onLine = true;
bool wasOnLine = true;

// 循迹与重捕辅助状态。
float lastPosition = 0.0f;
float lastPositionForRate = 0.0f;
uint16_t lapsNoLine = 0;
uint8_t recoverStage = 0;
int8_t scan2FlipSign = 1;
char modeText[10] = "TRACK";

// 定时器与 EEPROM 保存节流状态。
unsigned long lastControlMs = 0;
unsigned long lastDisplayMs = 0;
unsigned long lastAdaptMs = 0;
unsigned long lastParamChangeMs = 0;
unsigned long lastSavedMs = 0;
unsigned long stableEnterMs = 0;
unsigned long lastStableSavedMs = 0;
unsigned long lastScan2FlipMs = 0;
unsigned long lastSpeedParamChangeMs = 0;
unsigned long lastSpeedSavedMs = 0;
unsigned long speedStableEnterMs = 0;
unsigned long lastSpeedStableSavedMs = 0;
unsigned long lastUiPageSwitchMs = 0;
uint8_t uiPage = 0;

// 通用限幅函数，避免控制量越界。
static float clampFloat(float x, float lo, float hi)
{
    if (x < lo)
    {
        return lo;
    }
    if (x > hi)
    {
        return hi;
    }
    return x;
}

void initPsramWorkspace()
{
    // OPI 模式由工程/开发板配置决定：Tools -> PSRAM 需选择 OPI PSRAM。
#if defined(CONFIG_SPIRAM_MODE_OCT)
    gPsramOpiMode = true;
#else
    gPsramOpiMode = false;
#endif

    if (!psramFound())
    {
        gPsramReady = false;
        sensorNorm = sensorNormLocal;
        return;
    }

    gPsramWs = (PsramWorkspace *)heap_caps_malloc(sizeof(PsramWorkspace), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (gPsramWs == nullptr)
    {
        gPsramReady = false;
        sensorNorm = sensorNormLocal;
        return;
    }

    memset(gPsramWs, 0, sizeof(PsramWorkspace));
    sensorNorm = gPsramWs->sensorNormBuf;
    gPsramReady = true;
}

float avgArray(const float *arr, uint16_t n)
{
    float s = 0.0f;
    for (uint16_t i = 0; i < n; i++)
    {
        s += arr[i];
    }
    return s / (float)n;
}

uint16_t calcCrc16(const uint8_t *data, size_t len)
{
    // MODBUS 风格 CRC16，用于 EEPROM 参数块防损坏校验。
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++)
        {
            crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
        }
    }
    return crc;
}

void writePidBlock(int addr, uint16_t magic, float p, float i, float d)
{
    // 单次写入完整参数块，降低断电时出现部分更新的风险。
    PidParamBlock block;
    block.magic = magic;
    block.kp = p;
    block.ki = i;
    block.kd = d;
    block.crc = calcCrc16((const uint8_t *)&block, sizeof(PidParamBlock) - sizeof(uint16_t));
    EEPROM.put(addr, block);
    EEPROM.commit();
}

bool readPidBlock(int addr, uint16_t expectedMagic, float &p, float &i, float &d)
{
    // 读取后先校验 magic + crc，只有通过校验才认为有效。
    PidParamBlock block;
    EEPROM.get(addr, block);
    uint16_t crcNow = calcCrc16((const uint8_t *)&block, sizeof(PidParamBlock) - sizeof(uint16_t));
    bool ok = (block.magic == expectedMagic) && (crcNow == block.crc);
    if (!ok)
    {
        return false;
    }

    // 再次做边界保护，防止历史版本参数越界。
    p = clampFloat(block.kp, 0.20f, 2.50f);
    i = clampFloat(block.ki, 0.0f, 0.03f);
    d = clampFloat(block.kd, 0.05f, 2.20f);
    return true;
}

void writeSpeedBlock(int addr, uint16_t magic, float skp, float ski, float skffL, float skffR)
{
    SpeedParamBlock block;
    block.magic = magic;
    block.speedKp = skp;
    block.speedKi = ski;
    block.speedKffL = skffL;
    block.speedKffR = skffR;
    block.crc = calcCrc16((const uint8_t *)&block, sizeof(SpeedParamBlock) - sizeof(uint16_t));
    EEPROM.put(addr, block);
    EEPROM.commit();
}

bool readSpeedBlock(int addr, uint16_t expectedMagic, float &skp, float &ski, float &skffL, float &skffR)
{
    SpeedParamBlock block;
    EEPROM.get(addr, block);
    uint16_t crcNow = calcCrc16((const uint8_t *)&block, sizeof(SpeedParamBlock) - sizeof(uint16_t));
    bool ok = (block.magic == expectedMagic) && (crcNow == block.crc);
    if (!ok)
    {
        return false;
    }

    skp = clampFloat(block.speedKp, 180.0f, 340.0f);
    ski = clampFloat(block.speedKi, 70.0f, 160.0f);
    skffL = clampFloat(block.speedKffL, 90.0f, 260.0f);
    skffR = clampFloat(block.speedKffR, 90.0f, 260.0f);
    return true;
}

void savePidToEeprom(bool force)
{
    // 运行快照：只在参数稳定一段时间后保存，避免频繁擦写 EEPROM。
    unsigned long now = millis();
    if (!force)
    {
        if ((now - lastParamChangeMs) < 3000)
        {
            return;
        }
        if ((now - lastSavedMs) < 5000)
        {
            return;
        }
    }

    writePidBlock(EEPROM_ADDR_RUN, EEPROM_MAGIC_RUN, kp, ki, kd);
    lastSavedMs = now;
}

void saveStableSnapshotIfNeeded(unsigned long now)
{
    // 稳定快照：仅当循迹误差和控制量都较小且持续一段时间才写入。
    // 用于下次上电提供更“稳态”的参数起点。
    if (!onLine)
    {
        stableEnterMs = 0;
        return;
    }

    bool stableNow = fabs(err) < 0.18f && fabs(lastErr) < 0.22f && fabs(pidOut) < 0.14f && fabs(ffOut) < 0.10f;
    if (!stableNow)
    {
        stableEnterMs = 0;
        return;
    }

    if (stableEnterMs == 0)
    {
        stableEnterMs = now;
        return;
    }

    if ((now - stableEnterMs) > 2500 && (now - lastStableSavedMs) > 10000)
    {
        writePidBlock(EEPROM_ADDR_STABLE, EEPROM_MAGIC_STABLE, kp, ki, kd);
        lastStableSavedMs = now;
    }
}

void saveSpeedToEeprom(bool force)
{
    unsigned long now = millis();
    if (!force)
    {
        if ((now - lastSpeedParamChangeMs) < 3000)
        {
            return;
        }
        if ((now - lastSpeedSavedMs) < 5000)
        {
            return;
        }
    }

    writeSpeedBlock(EEPROM_ADDR_SPEED_RUN, EEPROM_MAGIC_SPEED_RUN, speedKp, speedKi, speedKffL, speedKffR);
    lastSpeedSavedMs = now;
}

void saveSpeedStableSnapshotIfNeeded(unsigned long now)
{
    bool stableNow = onLine && fabs(targetLeftMps - speedLeftMps) < 0.06f && fabs(targetRightMps - speedRightMps) < 0.06f;
    if (!stableNow)
    {
        speedStableEnterMs = 0;
        return;
    }

    if (speedStableEnterMs == 0)
    {
        speedStableEnterMs = now;
        return;
    }

    if ((now - speedStableEnterMs) > 3000 && (now - lastSpeedStableSavedMs) > 10000)
    {
        writeSpeedBlock(EEPROM_ADDR_SPEED_STABLE, EEPROM_MAGIC_SPEED_STABLE, speedKp, speedKi, speedKffL, speedKffR);
        lastSpeedStableSavedMs = now;
    }
}

void loadPidFromEeprom()
{
    // 启动策略：优先运行快照，其次稳定快照，最后才使用默认值。
    float rp = 0.0f;
    float ri = 0.0f;
    float rd = 0.0f;
    float sp = 0.0f;
    float si = 0.0f;
    float sd = 0.0f;

    bool runOk = readPidBlock(EEPROM_ADDR_RUN, EEPROM_MAGIC_RUN, rp, ri, rd);
    bool stableOk = readPidBlock(EEPROM_ADDR_STABLE, EEPROM_MAGIC_STABLE, sp, si, sd);

    if (runOk)
    {
        kp = rp;
        ki = ri;
        kd = rd;
    }
    else if (stableOk)
    {
        kp = sp;
        ki = si;
        kd = sd;
    }
    else
    {
        writePidBlock(EEPROM_ADDR_STABLE, EEPROM_MAGIC_STABLE, kp, ki, kd);
        savePidToEeprom(true);
    }
}

void loadSpeedParamsFromEeprom()
{
    float rkP = 0.0f;
    float rkI = 0.0f;
    float rkffL = 0.0f;
    float rkffR = 0.0f;
    float skP = 0.0f;
    float skI = 0.0f;
    float skffL = 0.0f;
    float skffR = 0.0f;

    bool runOk = readSpeedBlock(EEPROM_ADDR_SPEED_RUN, EEPROM_MAGIC_SPEED_RUN, rkP, rkI, rkffL, rkffR);
    bool stableOk = readSpeedBlock(EEPROM_ADDR_SPEED_STABLE, EEPROM_MAGIC_SPEED_STABLE, skP, skI, skffL, skffR);

    if (runOk)
    {
        speedKp = rkP;
        speedKi = rkI;
        speedKffL = rkffL;
        speedKffR = rkffR;
    }
    else if (stableOk)
    {
        speedKp = skP;
        speedKi = skI;
        speedKffL = skffL;
        speedKffR = skffR;
    }
    else
    {
        writeSpeedBlock(EEPROM_ADDR_SPEED_STABLE, EEPROM_MAGIC_SPEED_STABLE, speedKp, speedKi, speedKffL, speedKffR);
        saveSpeedToEeprom(true);
    }
}

void motorWriteOne(uint8_t in1, uint8_t in2, mcpwm_operator_t op, int16_t pwm, MotorDriveState &st)
{
    // 方向由 IN1/IN2 决定，占空比由 MCPWM 输出；对低占空比增加死区补偿。
    // 控制量范围沿用 -255..255，后续映射为 MCPWM 的 0..100% 占空比。
    pwm = (int16_t)clampFloat((float)pwm, -MAX_PWM, MAX_PWM);

    int8_t targetSign = 0;
    if (pwm > 0)
    {
        targetSign = 1;
    }
    else if (pwm < 0)
    {
        targetSign = -1;
    }

    unsigned long nowUs = micros();

    // 方向反转时先拉低所有驱动并等待短死区，再进入新方向。
    if (targetSign != 0 && st.currentSign != 0 && targetSign != st.currentSign)
    {
        st.deadtimeUntilUs = nowUs + DIR_SWITCH_DEADTIME_US;
        st.currentSign = targetSign;

        digitalWrite(in1, LOW);
        digitalWrite(in2, LOW);
        mcpwm_set_duty(PWM_UNIT, PWM_TIMER, op, 0.0f);
        mcpwm_set_duty_type(PWM_UNIT, PWM_TIMER, op, MCPWM_DUTY_MODE_0);
        return;
    }

    if (targetSign != 0)
    {
        st.currentSign = targetSign;
    }
    else
    {
        st.currentSign = 0;
    }

    if (nowUs < st.deadtimeUntilUs)
    {
        digitalWrite(in1, LOW);
        digitalWrite(in2, LOW);
        mcpwm_set_duty(PWM_UNIT, PWM_TIMER, op, 0.0f);
        mcpwm_set_duty_type(PWM_UNIT, PWM_TIMER, op, MCPWM_DUTY_MODE_0);
        return;
    }

    int16_t absPwm = abs(pwm);
    if (absPwm > 0)
    {
        absPwm = min<int16_t>(MAX_PWM, absPwm + MOTOR_DEADZONE);
    }

    if (pwm > 0)
    {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
    }
    else if (pwm < 0)
    {
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
    }
    else
    {
        digitalWrite(in1, LOW);
        digitalWrite(in2, LOW);
    }

    // MCPWM API 使用百分比占空比，因此将 8bit PWM 等比例转换。
    float duty = ((float)absPwm / 255.0f) * 100.0f;
    mcpwm_set_duty(PWM_UNIT, PWM_TIMER, op, duty);
    // DUTY_MODE_0: 高电平有效，适合大多数电机驱动 EN/PWM 输入。
    mcpwm_set_duty_type(PWM_UNIT, PWM_TIMER, op, MCPWM_DUTY_MODE_0);
}

void setMotorPwm(int16_t leftPwm, int16_t rightPwm)
{
    // 左右轮同时更新，保证双轮控制同步。
    motorWriteOne(L_IN1_PIN, L_IN2_PIN, PWM_OPR_L, leftPwm, driveStateL);
    motorWriteOne(R_IN1_PIN, R_IN2_PIN, PWM_OPR_R, rightPwm, driveStateR);
}

void setupPcntQuadrature(pcnt_unit_t unit, gpio_num_t pinA, gpio_num_t pinB)
{
    // 使用 PCNT 双通道配置实现 A/B 相四倍频解码：
    // channel0 计 A，B 作方向控制；channel1 计 B，A 作方向控制。
    pcnt_config_t c0;
    c0.pulse_gpio_num = pinA;
    c0.ctrl_gpio_num = pinB;
    c0.channel = PCNT_CHANNEL_0;
    c0.unit = unit;
    c0.pos_mode = PCNT_COUNT_INC;
    c0.neg_mode = PCNT_COUNT_DEC;
    c0.lctrl_mode = PCNT_MODE_REVERSE;
    c0.hctrl_mode = PCNT_MODE_KEEP;
    c0.counter_h_lim = 32000;
    c0.counter_l_lim = -32000;
    pcnt_unit_config(&c0);

    pcnt_config_t c1;
    c1.pulse_gpio_num = pinB;
    c1.ctrl_gpio_num = pinA;
    c1.channel = PCNT_CHANNEL_1;
    c1.unit = unit;
    c1.pos_mode = PCNT_COUNT_INC;
    c1.neg_mode = PCNT_COUNT_DEC;
    c1.lctrl_mode = PCNT_MODE_REVERSE;
    c1.hctrl_mode = PCNT_MODE_KEEP;
    c1.counter_h_lim = 32000;
    c1.counter_l_lim = -32000;
    pcnt_unit_config(&c1);

    // 开启输入毛刺滤波，减小编码器抖动带来的伪计数。
    pcnt_set_filter_value(unit, 100);
    pcnt_filter_enable(unit);
    pcnt_counter_pause(unit);
    pcnt_counter_clear(unit);
    pcnt_counter_resume(unit);
}

int16_t readAndClearPcnt(pcnt_unit_t unit)
{
    // 每个控制周期“读一次+清零”，得到该周期内增量计数。
    int16_t c = 0;
    pcnt_get_counter_value(unit, &c);
    pcnt_counter_clear(unit);
    return c;
}

void detectSensorPolarity()
{
    // 自动识别“白底是高电平还是低电平”，避免手动改代码适配不同模块。
    uint32_t highCount = 0;
    uint32_t sampleCount = 0;
    unsigned long startMs = millis();

    while ((millis() - startMs) < POLARITY_DETECT_MS)
    {
        for (uint8_t i = 0; i < 5; i++)
        {
            highCount += digitalRead(SENSOR_PINS[i]) == HIGH ? 1 : 0;
            sampleCount++;
        }
        delay(8);
    }

    if (sampleCount == 0)
    {
        whiteStateIsHigh = true;
        return;
    }

    float highRatio = (float)highCount / (float)sampleCount;
    whiteStateIsHigh = (highRatio > 0.5f);
}

float readLinePosition()
{
    // 5路数字传感器加权求线位置：左负右正。
    float weighted = 0.0f;
    float total = 0.0f;

    for (uint8_t i = 0; i < 5; i++)
    {
        bool pinHigh = digitalRead(SENSOR_PINS[i]) == HIGH;
        bool isLine = (pinHigh != whiteStateIsHigh);
        float v = isLine ? 1.0f : 0.0f;
        sensorNorm[i] = v;
        weighted += v * SENSOR_WEIGHTS[i];
        total += v;
    }

    // 触发数量不足认为丢线，保持上一次位置用于重捕方向记忆。
    if (total < 0.5f)
    {
        onLine = false;
        return lastPosition;
    }

    onLine = true;
    float pos = clampFloat(weighted / total, -2.0f, 2.0f);
    lastPosition = pos;
    return pos;
}

float computeFeedforward(float pos, float dt)
{
    // 前馈项用于提前“预转向”，降低高速下纯反馈带来的滞后。
    if (!wasOnLine)
    {
        lastPositionForRate = pos;
    }

    posRateNow = (pos - lastPositionForRate) / dt;
    float ff = FF_GAIN_CURV * posRateNow + FF_GAIN_BIAS * pos;
    ff = clampFloat(ff, -FF_LIMIT, FF_LIMIT);
    lastPositionForRate = pos;
    return ff;
}

float computeDynamicBaseSpeed(float pos)
{
    // 根据“当前位置 + 变化率”评估弯道强度并动态降速。
    // 弯越急，基础速度越低；出弯自动回升。
    float curve = 0.68f * fabs(pos) + 0.32f * clampFloat(fabs(posRateNow) * 0.45f, 0.0f, 2.0f);
    float v = BASE_SPEED_TARGET - 0.18f * curve;
    return clampFloat(v, BASE_SPEED_MIN, BASE_SPEED_TARGET);
}

void setRecoverTargets(float base, float turn, int8_t dir)
{
    // 将“重捕策略”转成左右轮目标速度。
    float s = (float)dir;
    targetLeftMps = base + s * turn;
    targetRightMps = base - s * turn;
}

void applyLostLineRecovery()
{
    // 丢线重捕分三级：
    // 1) HOLD：轻微保持方向；2) SCAN1：温和扫线；3) SCAN2：激进摆扫。
    uint8_t prevStage = recoverStage;
    int8_t dir = (lastPosition >= 0.0f) ? 1 : -1;

    if (lapsNoLine < LOST_STAGE1_LAPS)
    {
        recoverStage = 0;
        strncpy(modeText, "HOLD", sizeof(modeText));
        modeText[sizeof(modeText) - 1] = '\0';
        setRecoverTargets(0.26f, 0.14f, dir);
        return;
    }

    if (lapsNoLine < LOST_STAGE2_LAPS)
    {
        recoverStage = 1;
        strncpy(modeText, "SCAN1", sizeof(modeText));
        modeText[sizeof(modeText) - 1] = '\0';
        setRecoverTargets(RECOVER_BASE_1, RECOVER_TURN_1, dir);
        return;
    }

    recoverStage = 2;
    if (prevStage != 2)
    {
        scan2FlipSign = 1;
        lastScan2FlipMs = millis();
    }
    // 在 SCAN2 中周期反向，避免长期单侧空转。
    if (millis() - lastScan2FlipMs > SCAN2_FLIP_MS)
    {
        scan2FlipSign = -scan2FlipSign;
        lastScan2FlipMs = millis();
    }

    strncpy(modeText, scan2FlipSign > 0 ? "SC2+" : "SC2-", sizeof(modeText));
    modeText[sizeof(modeText) - 1] = '\0';
    setRecoverTargets(RECOVER_BASE_2, RECOVER_TURN_2 * scan2FlipSign, dir);
}

void adaptivePidUpdate(float dt)
{
    // 自适应外环 PID：
    // 误差大时提高响应；振荡时增阻尼降积分；误差小时慢慢补积分。
    unsigned long now = millis();
    if (now - lastAdaptMs < 50)
    {
        return;
    }
    lastAdaptMs = now;

    float absE = fabs(err);
    float dErr = (err - lastErr) / dt;
    bool oscillation = (err * lastErr < 0.0f) && (fabs(dErr) > 8.0f);

    float oldKp = kp;
    float oldKi = ki;
    float oldKd = kd;

    if (absE > 1.2f)
    {
        kp += 0.012f;
        kd += 0.010f;
    }
    else if (absE > 0.6f)
    {
        kp += 0.004f;
    }
    else
    {
        kp -= 0.0015f;
    }

    if (oscillation)
    {
        kp -= 0.016f;
        kd += 0.020f;
        ki -= 0.00012f;
    }
    else if (absE < 0.2f)
    {
        ki += 0.00010f;
        kd -= 0.002f;
    }

    kp = clampFloat(kp, 0.20f, 2.50f);
    ki = clampFloat(ki, 0.0f, 0.03f);
    kd = clampFloat(kd, 0.05f, 2.20f);

    if (fabs(kp - oldKp) > 0.00001f || fabs(ki - oldKi) > 0.00001f || fabs(kd - oldKd) > 0.00001f)
    {
        lastParamChangeMs = now;
    }
}

void updateWheelSpeed(float dt)
{
    // 将增量计数 -> 每轮线速度（m/s）。
    // v = (delta_count / counts_per_rev) / dt * wheel_circumference
    int16_t cntL = readAndClearPcnt(PCNT_UNIT_0);
    int16_t cntR = readAndClearPcnt(PCNT_UNIT_1);

    float revL = ((float)cntL) / COUNTS_PER_REV;
    float revR = ((float)cntR) / COUNTS_PER_REV;

    float vL = (revL / dt) * WHEEL_CIRC_M;
    float vR = (revR / dt) * WHEEL_CIRC_M;

    if (gPsramReady)
    {
        gPsramWs->speedHistL[gHistIdxSpeed] = vL;
        gPsramWs->speedHistR[gHistIdxSpeed] = vR;
        gHistIdxSpeed = (uint16_t)((gHistIdxSpeed + 1) % 64);

        // 使用 PSRAM 大缓冲做低通平均，提升测速抗抖表现。
        speedLeftMps = avgArray(gPsramWs->speedHistL, 64);
        speedRightMps = avgArray(gPsramWs->speedHistR, 64);
    }
    else
    {
        speedLeftMps = vL;
        speedRightMps = vR;
    }
}

int16_t speedLoopOne(float targetMps, float measuredMps, float &intTerm, float dt)
{
    // 单轮速度 PI + 前馈（前馈系数可在线辨识），输出 PWM。
    // 该函数保留默认版本，兼容旧调用；实际运行使用带 kff 的重载版本。
    targetMps = clampFloat(targetMps, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED);

    float e = targetMps - measuredMps;
    intTerm += e * dt;
    intTerm = clampFloat(intTerm, -1.2f, 1.2f);

    float u = speedKp * e + speedKi * intTerm + (SPEED_KFF_INIT * targetMps);
    u = clampFloat(u, -MAX_PWM, MAX_PWM);
    return (int16_t)u;
}

int16_t speedLoopOne(float targetMps, float measuredMps, float &intTerm, float dt, float kff)
{
    targetMps = clampFloat(targetMps, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED);

    float e = targetMps - measuredMps;
    intTerm += e * dt;
    intTerm = clampFloat(intTerm, -1.2f, 1.2f);

    float u = speedKp * e + speedKi * intTerm + (kff * targetMps);
    u = clampFloat(u, -MAX_PWM, MAX_PWM);
    return (int16_t)u;
}

void updateSpeedFeedforwardId(float targetMps, float measuredMps, int16_t pwmCmd, float &kff)
{
    // 在线辨识条件：有足够速度、方向一致、稳态误差较小。
    if (fabs(targetMps) < 0.20f || fabs(measuredMps) < 0.12f)
    {
        return;
    }
    if (targetMps * measuredMps <= 0.0f)
    {
        return;
    }

    float absErr = fabs(targetMps - measuredMps);
    if (absErr > 0.08f)
    {
        return;
    }

    float old = kff;
    float est = fabs((float)pwmCmd) / max(0.05f, fabs(measuredMps));
    kff = clampFloat(0.985f * kff + 0.015f * est, 90.0f, 260.0f);
    if (fabs(kff - old) > 0.01f)
    {
        lastSpeedParamChangeMs = millis();
    }
}

void updateSpeedLoopAdaptive(float dt)
{
    (void)dt;
    // 依据当前运行状态轻微自适应 Kp/Ki，避免大幅突变。
    float eL = fabs(targetLeftMps - speedLeftMps);
    float eR = fabs(targetRightMps - speedRightMps);
    float eAvg = 0.5f * (eL + eR);

    float oldKp = speedKp;
    float oldKi = speedKi;

    if (eAvg > 0.20f)
    {
        speedKp += 0.40f;
        speedKi -= 0.10f;
    }
    else if (eAvg < 0.06f)
    {
        speedKp -= 0.15f;
        speedKi += 0.06f;
    }

    speedKp = clampFloat(speedKp, 180.0f, 340.0f);
    speedKi = clampFloat(speedKi, 70.0f, 160.0f);

    if (fabs(speedKp - oldKp) > 0.01f || fabs(speedKi - oldKi) > 0.01f)
    {
        lastSpeedParamChangeMs = millis();
    }
}

void drawTopBar()
{
    u8g2.setDrawColor(1);
    u8g2.drawBox(0, 0, 128, 12);
    u8g2.setDrawColor(0);
    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.drawStr(3, 9, "LINE BOT");
    u8g2.drawStr(54, 9, modeText);
    u8g2.drawStr(102, 9, gPsramReady ? (gPsramOpiMode ? "OPI" : "QPI") : "NOR");
    u8g2.setDrawColor(1);
}

void drawBar(int x, int y, int w, int h, float value, float vmin, float vmax)
{
    float t = (value - vmin) / (vmax - vmin);
    t = clampFloat(t, 0.0f, 1.0f);
    int fill = (int)(t * (float)(w - 2));
    u8g2.drawRFrame(x, y, w, h, 2);
    if (fill > 0)
    {
        u8g2.drawBox(x + 1, y + 1, fill, h - 2);
    }
}

void drawSparkline(int x, int y, int w, int h)
{
    u8g2.drawRFrame(x, y, w, h, 2);
    if (!gPsramReady)
    {
        return;
    }

    const int n = 16;
    for (int i = 0; i < n - 1; i++)
    {
        uint16_t idxA = (uint16_t)((gHistIdxErr + 128 - n + i) % 128);
        uint16_t idxB = (uint16_t)((gHistIdxErr + 128 - n + i + 1) % 128);
        float va = clampFloat(gPsramWs->errHist[idxA], -2.0f, 2.0f);
        float vb = clampFloat(gPsramWs->errHist[idxB], -2.0f, 2.0f);

        int xa = x + 2 + i * ((w - 4) / (n - 1));
        int xb = x + 2 + (i + 1) * ((w - 4) / (n - 1));
        int ya = y + h / 2 - (int)(va * (float)(h - 6) / 4.0f);
        int yb = y + h / 2 - (int)(vb * (float)(h - 6) / 4.0f);
        u8g2.drawLine(xa, ya, xb, yb);
    }
}

void drawPageRun()
{
    char line[20];
    u8g2.setFont(u8g2_font_5x8_tf);

    u8g2.drawRFrame(2, 14, 60, 24, 3);
    u8g2.drawStr(6, 22, "Err");
    dtostrf(err, 5, 2, line);
    u8g2.drawStr(20, 22, line);
    drawBar(6, 26, 52, 8, err, -2.0f, 2.0f);

    u8g2.drawRFrame(66, 14, 60, 24, 3);
    u8g2.drawStr(70, 22, "Turn");
    dtostrf(pidOut, 5, 2, line);
    u8g2.drawStr(92, 22, line);
    drawBar(70, 26, 52, 8, pidOut, -MAX_DIFF_SPEED, MAX_DIFF_SPEED);

    u8g2.drawRFrame(2, 40, 60, 22, 3);
    u8g2.drawStr(6, 48, "VL");
    dtostrf(speedLeftMps, 4, 2, line);
    u8g2.drawStr(22, 48, line);
    drawBar(6, 52, 52, 7, speedLeftMps, 0.0f, MAX_WHEEL_SPEED);

    u8g2.drawRFrame(66, 40, 60, 22, 3);
    u8g2.drawStr(70, 48, "VR");
    dtostrf(speedRightMps, 4, 2, line);
    u8g2.drawStr(86, 48, line);
    drawBar(70, 52, 52, 7, speedRightMps, 0.0f, MAX_WHEEL_SPEED);
}

void drawPageTune()
{
    char line[20];
    u8g2.setFont(u8g2_font_5x8_tf);

    u8g2.drawRFrame(2, 14, 62, 16, 3);
    dtostrf(kp, 5, 3, line);
    u8g2.drawStr(6, 24, "Kp");
    u8g2.drawStr(22, 24, line);

    u8g2.drawRFrame(66, 14, 60, 16, 3);
    dtostrf(kd, 5, 3, line);
    u8g2.drawStr(70, 24, "Kd");
    u8g2.drawStr(86, 24, line);

    u8g2.drawRFrame(2, 31, 62, 16, 3);
    dtostrf(speedKp, 5, 1, line);
    u8g2.drawStr(6, 41, "SKp");
    u8g2.drawStr(26, 41, line);

    u8g2.drawRFrame(66, 31, 60, 16, 3);
    dtostrf((speedKffL + speedKffR) * 0.5f, 5, 1, line);
    u8g2.drawStr(70, 41, "Kff");
    u8g2.drawStr(90, 41, line);

    drawSparkline(2, 48, 124, 14);
}

void drawMainUI()
{
    u8g2.clearBuffer();
    drawTopBar();
    if (uiPage == 0)
    {
        drawPageRun();
    }
    else
    {
        drawPageTune();
    }
    u8g2.sendBuffer();
}

void setup()
{
    // ESP32 EEPROM 仿真区初始化。
    EEPROM.begin(512);

    // 初始化 PSRAM 工作区；若启用 OPI PSRAM，会在状态区显示 OPI。
    initPsramWorkspace();

    // 显式指定 I2C 引脚，适配 ESP32S3 多引脚映射。
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    u8g2.begin();
    u8g2.setBusClock(400000);

    pinMode(L_IN1_PIN, OUTPUT);
    pinMode(L_IN2_PIN, OUTPUT);
    pinMode(R_IN1_PIN, OUTPUT);
    pinMode(R_IN2_PIN, OUTPUT);

    for (uint8_t i = 0; i < 5; i++)
    {
        pinMode(SENSOR_PINS[i], INPUT);
    }

    // 初始化 MCPWM 输出：MCPWM0A -> 左轮 PWM，MCPWM0B -> 右轮 PWM。
    mcpwm_gpio_init(PWM_UNIT, MCPWM0A, (gpio_num_t)L_PWM_PIN);
    mcpwm_gpio_init(PWM_UNIT, MCPWM0B, (gpio_num_t)R_PWM_PIN);

    mcpwm_config_t pwmCfg;
    pwmCfg.frequency = PWM_FREQ;
    pwmCfg.cmpr_a = 0.0f;
    pwmCfg.cmpr_b = 0.0f;
    // UP_DOWN_COUNTER 为中心对齐 PWM，谐波更低、驱动更平滑。
    pwmCfg.counter_mode = MCPWM_UP_DOWN_COUNTER;
    // 高电平有效占空比模式。
    pwmCfg.duty_mode = MCPWM_DUTY_MODE_0;
    mcpwm_init(PWM_UNIT, PWM_TIMER, &pwmCfg);

    setMotorPwm(0, 0);

    // 初始化双轮编码器四倍频计数。
    setupPcntQuadrature(PCNT_UNIT_0, (gpio_num_t)L_ENC_A_PIN, (gpio_num_t)L_ENC_B_PIN);
    setupPcntQuadrature(PCNT_UNIT_1, (gpio_num_t)R_ENC_A_PIN, (gpio_num_t)R_ENC_B_PIN);

    // 先恢复参数，再识别传感器电平极性。
    loadPidFromEeprom();
    loadSpeedParamsFromEeprom();
    detectSensorPolarity();

    lastControlMs = millis();
    lastDisplayMs = millis();
    lastParamChangeMs = millis();
    lastSpeedParamChangeMs = millis();
    lastUiPageSwitchMs = millis();
}

void loop()
{
    // 主循环采用固定周期执行，保证控制计算时间基准一致。
    unsigned long now = millis();
    if (now - lastControlMs < LOOP_DT_MS)
    {
        return;
    }

    float dt = (now - lastControlMs) / 1000.0f;
    lastControlMs = now;

    // 先更新实际轮速，供速度内环使用。
    updateWheelSpeed(dt);

    float pos = readLinePosition();
    err = pos;

    if (gPsramReady)
    {
        gPsramWs->errHist[gHistIdxErr] = err;
        gHistIdxErr = (uint16_t)((gHistIdxErr + 1) % 128);

        // 使用 PSRAM 历史窗口做轻量平滑，降低离散开关传感器带来的抖动。
        float errAvg = 0.0f;
        for (uint8_t i = 0; i < 8; i++)
        {
            uint16_t idx = (uint16_t)((gHistIdxErr + 128 - 1 - i) % 128);
            errAvg += gPsramWs->errHist[idx];
        }
        errAvg *= 0.125f;
        err = 0.72f * err + 0.28f * errAvg;
    }

    if (!onLine)
    {
        // 丢线：冻结前馈、衰减积分、进入分级重捕。
        wasOnLine = false;
        lapsNoLine++;
        integralLine *= 0.92f;
        ffOut = 0.0f;
        applyLostLineRecovery();
    }
    else
    {
        // 在轨：执行正常循迹控制。
        bool recovered = !wasOnLine;
        wasOnLine = true;
        lapsNoLine = 0;
        recoverStage = 0;
        strncpy(modeText, "TRACK", sizeof(modeText));
        modeText[sizeof(modeText) - 1] = '\0';

        integralLine += err * dt;
        integralLine = clampFloat(integralLine, -2.4f, 2.4f);
        float derivative = (err - lastErr) / dt;

        ffOut = computeFeedforward(pos, dt);
        if (recovered)
        {
            // 刚重捕到线时对积分和前馈做软化，减少冲击。
            integralLine *= 0.7f;
            ffOut *= 0.5f;
        }

        // 外环输出的是左右速度差（m/s）。
        float baseMps = computeDynamicBaseSpeed(pos);
        pidOut = kp * err + ki * integralLine + kd * derivative + ffOut;
        pidOut = clampFloat(pidOut, -MAX_DIFF_SPEED, MAX_DIFF_SPEED);

        targetLeftMps = clampFloat(baseMps + pidOut, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED);
        targetRightMps = clampFloat(baseMps - pidOut, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED);

        // 参数在线微调与参数快照保存。
        adaptivePidUpdate(dt);
        savePidToEeprom(false);
        saveStableSnapshotIfNeeded(now);
        saveSpeedToEeprom(false);
        saveSpeedStableSnapshotIfNeeded(now);
    }

    // 双轮速度内环：将目标速度转换为最终 PWM。
    int16_t pwmL = speedLoopOne(targetLeftMps, speedLeftMps, speedErrIntL, dt, speedKffL);
    int16_t pwmR = speedLoopOne(targetRightMps, speedRightMps, speedErrIntR, dt, speedKffR);
    lastPwmL = pwmL;
    lastPwmR = pwmR;
    setMotorPwm(pwmL, pwmR);

    updateSpeedFeedforwardId(targetLeftMps, speedLeftMps, pwmL, speedKffL);
    updateSpeedFeedforwardId(targetRightMps, speedRightMps, pwmR, speedKffR);
    updateSpeedLoopAdaptive(dt);

    lastErr = err;

    // OLED 降频刷新，避免占用过多控制周期时间。
    if (now - lastDisplayMs >= 80)
    {
        lastDisplayMs = now;
        if (now - lastUiPageSwitchMs >= 1600)
        {
            uiPage = (uint8_t)((uiPage + 1) % 2);
            lastUiPageSwitchMs = now;
        }
        drawMainUI();
    }
}
