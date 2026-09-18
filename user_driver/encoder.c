/**
 * @copyright (c) 2026 good1example (hzt), hya, cyx. All rights reserved.
 * @date      2026-08-01
 */

/**
  ******************************************************************************
  * @file    encoder.c
  * @brief   TIMG8 硬件 QEI + TIMG12 PWM 组合捕获实现
  ******************************************************************************
  * QEI 硬件为 16 位计数；每 5 ms 采样一次，用 int16_t 差值扩展为 int32_t 多圈计数。
  * PWM 中断记录上升沿周期与下降沿高电平时间，再按 MT6816 公式换算绝对角度。
  ******************************************************************************
  */
#include "encoder.h"
#include "demo_config.h"
#include "ti_msp_dl_config.h"

/* 优先使用 SysConfig 生成的实例宏；下列回退宏供缺省生成时编译。 */
#ifdef QEI_0_INST
#define ENCODER_QEI_INST QEI_0_INST
#else
#define ENCODER_QEI_INST TIMG8
#endif

#ifdef ENCODER_PWM_INST
#define ENCODER_PWM_TIMER      ENCODER_PWM_INST
#define ENCODER_PWM_LOAD       ENCODER_PWM_INST_LOAD_VALUE
#define ENCODER_PWM_IRQN       ENCODER_PWM_INST_INT_IRQN
#else
#define ENCODER_PWM_TIMER      TIMG12
#define ENCODER_PWM_LOAD       3999999U /* 80 MHz 下约 50 ms 装载值 */
#define ENCODER_PWM_IRQN       TIMG12_INT_IRQn
#endif

/* 超过 100 ms 无有效 PWM 捕获，则判定 PWM 信号丢失。 */
/* Z 信号中断备用定义（SysConfig 未启用中断时使用）*/
#ifndef ENCODER_Z_INT_IRQN
#define ENCODER_Z_INT_IRQN      GPIOA_INT_IRQn
#endif
#ifndef ENCODER_Z_Z_IIDX
#define ENCODER_Z_Z_IIDX        DL_GPIO_IIDX_DIO2
#endif

#define ENCODER_PWM_TIMEOUT_MS 100U

/* A/B 相对位置状态：硬件 16 位计数在软件中扩展为有符号 32 位多圈计数。 */
typedef struct {
    volatile int32_t accumulated;
    int32_t zero;
    int32_t speed_last;
    uint16_t last_hw_count;
    volatile int32_t z_count;
    volatile int32_t count_at_z;
} EncoderState_t;

static EncoderState_t s_encoder;
/* PWM 捕获状态：TIMG12 中断写入、主循环读取，相关变量为 volatile。 */
static volatile uint32_t s_pwm_last_rise;
static volatile uint32_t s_pwm_period;
static volatile uint32_t s_pwm_high;
static volatile uint32_t s_pwm_age_ms;
static volatile uint8_t s_pwm_have_rise;
static volatile uint8_t s_pwm_valid;

/* 无 SysConfig QEI_0 时的软件初始化回退。 */
static void Encoder_InitQEIWithoutGeneratedConfig(void)
{
#ifndef QEI_0_INST
    static DL_TimerG_ClockConfig clock_config = {
        .clockSel = DL_TIMER_CLOCK_BUSCLK,
        .divideRatio = DL_TIMER_CLOCK_DIVIDE_1,
        .prescale = 0U
    };

    DL_TimerG_enablePower(ENCODER_QEI_INST);
    DL_TimerG_reset(ENCODER_QEI_INST);
    DL_Common_delayCycles(POWER_STARTUP_DELAY);
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM2,
        IOMUX_PINCM2_PF_TIMG8_CCP0); /* PA1 = 编码器 A */
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM1,
        IOMUX_PINCM1_PF_TIMG8_CCP1); /* PA0 = 编码器 B */
    DL_TimerG_setClockConfig(ENCODER_QEI_INST, &clock_config);
    DL_TimerG_configQEI(ENCODER_QEI_INST, DL_TIMER_QEI_MODE_2_INPUT,
        DL_TIMER_CC_INPUT_INV_NOINVERT, DL_TIMER_CC_0_INDEX);
    DL_TimerG_configQEI(ENCODER_QEI_INST, DL_TIMER_QEI_MODE_2_INPUT,
        DL_TIMER_CC_INPUT_INV_NOINVERT, DL_TIMER_CC_1_INDEX);
    DL_TimerG_setLoadValue(ENCODER_QEI_INST, 0xFFFFU);
    DL_TimerG_setTimerCount(ENCODER_QEI_INST, 0U);
    DL_TimerG_enableClock(ENCODER_QEI_INST);
    DL_TimerG_startCounter(ENCODER_QEI_INST);
#endif
}

/* 无 SysConfig ENCODER_PWM 时的 PWM 捕获初始化回退。 */
static void Encoder_InitPwmWithoutGeneratedConfig(void)
{
#ifndef ENCODER_PWM_INST
    static DL_TimerG_ClockConfig clock_config = {
        .clockSel = DL_TIMER_CLOCK_BUSCLK,
        .divideRatio = DL_TIMER_CLOCK_DIVIDE_1,
        .prescale = 0U
    };
    static DL_TimerG_CaptureCombinedConfig capture_config = {
        .captureMode = DL_TIMER_CAPTURE_COMBINED_MODE_PULSE_WIDTH_AND_PERIOD,
        .period = ENCODER_PWM_LOAD,
        .startTimer = DL_TIMER_START,
        .inputChan = DL_TIMER_INPUT_CHAN_0,
        .inputInvMode = DL_TIMER_CC_INPUT_INV_NOINVERT
    };

    DL_TimerG_enablePower(ENCODER_PWM_TIMER);
    DL_TimerG_reset(ENCODER_PWM_TIMER);
    DL_Common_delayCycles(POWER_STARTUP_DELAY);
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM48,
        IOMUX_PINCM48_PF_TIMG12_CCP0); /* PB20 = 编码器 PWM */
    DL_TimerG_setClockConfig(ENCODER_PWM_TIMER, &clock_config);
    DL_TimerG_initCaptureCombinedMode(ENCODER_PWM_TIMER, &capture_config);
    DL_TimerG_enableInterrupt(ENCODER_PWM_TIMER,
        DL_TIMERG_INTERRUPT_CC0_DN_EVENT | DL_TIMERG_INTERRUPT_CC1_DN_EVENT);
    DL_TimerG_enableClock(ENCODER_PWM_TIMER);
#endif
    NVIC_ClearPendingIRQ(ENCODER_PWM_IRQN);
    NVIC_EnableIRQ(ENCODER_PWM_IRQN);
}

/* TIMG 向下计数捕获：计算两次捕获时刻之间的经过计数。 */
static uint32_t Encoder_PwmElapsed(uint32_t older, uint32_t newer)
{
    if (older >= newer) return older - newer;
    return older + (ENCODER_PWM_LOAD + 1U - newer);
}

/* 读取 QEI 当前逻辑方向，并应用 ENCODER_AXIS_X_SIGN。 */
static int8_t Encoder_GetDirectionSign(void)
{
    uint8_t counting_down =
        (DL_TimerG_getQEIDirection(ENCODER_QEI_INST) == DL_TIMER_QEI_DIR_DOWN) ? 1U : 0U;
#if (ENCODER_AXIS_X_SIGN < 0)
    counting_down = (uint8_t)!counting_down;
#endif
    return (counting_down != 0U) ? -1 : 1;
}

/* 在 Z 中断时取接近边沿时刻的 A/B 位置，不等待下一个 5 ms 采样。 */
static int32_t Encoder_GetCountAtCurrentEdge(void)
{
    uint16_t now = (uint16_t)DL_TimerG_getTimerCount(ENCODER_QEI_INST);
    int16_t delta = (int16_t)(now - s_encoder.last_hw_count);
#if (ENCODER_AXIS_X_SIGN < 0)
    delta = (int16_t)-delta;
#endif
    return s_encoder.accumulated + (int32_t)delta - s_encoder.zero;
}
/* 清零软件状态，并把上电当前位置记为 A/B 累计计数零点。 */
void Encoder_Init(void)
{
    s_pwm_last_rise = 0U;
    s_pwm_period = 0U;
    s_pwm_high = 0U;
    s_pwm_age_ms = ENCODER_PWM_TIMEOUT_MS + 1U;
    s_pwm_have_rise = 0U;
    s_pwm_valid = 0U;
    Encoder_InitQEIWithoutGeneratedConfig();
    Encoder_InitPwmWithoutGeneratedConfig();
    DL_TimerG_setTimerCount(ENCODER_QEI_INST, 0U);
    DL_TimerG_startCounter(ENCODER_QEI_INST);
    s_encoder.accumulated = 0;
    s_encoder.zero = 0;
    s_encoder.speed_last = 0;
    s_encoder.last_hw_count = 0U;
    s_encoder.z_count = 0;
    s_encoder.count_at_z = 0;
    DL_GPIO_setLowerPinsPolarity(GPIOA, DL_GPIO_PIN_2_EDGE_RISE);
    DL_GPIO_clearInterruptStatus(ENCODER_Z_PORT, ENCODER_Z_Z_PIN);
    DL_GPIO_enableInterrupt(ENCODER_Z_PORT, ENCODER_Z_Z_PIN);
    NVIC_ClearPendingIRQ(ENCODER_Z_INT_IRQN);
    NVIC_EnableIRQ(ENCODER_Z_INT_IRQN);
}

/**
  * 5 ms 周期采样 QEI：
  * 将 16 位无符号差值强制转为 int16_t，在相邻采样位移小于 32768 计数时
  * 自动处理 0↔65535 回绕，并累加成 32 位多圈位置。
  */
void Encoder_Tick(uint32_t elapsed_ms)
{
    uint16_t now;
    int16_t delta;
    now = (uint16_t)DL_TimerG_getTimerCount(ENCODER_QEI_INST);
    delta = (int16_t)(now - s_encoder.last_hw_count);
    s_encoder.last_hw_count = now;
#if (ENCODER_AXIS_X_SIGN < 0)
    delta = (int16_t)-delta;
#endif
    s_encoder.accumulated += (int32_t)delta;
    if (s_pwm_age_ms <= ENCODER_PWM_TIMEOUT_MS) s_pwm_age_ms += elapsed_ms;
    if (s_pwm_age_ms > ENCODER_PWM_TIMEOUT_MS) s_pwm_valid = 0U;
}

int32_t Encoder_GetCount(EncoderAxis_t axis)
{
    if (axis != ENCODER_AXIS_X) return 0;
    return s_encoder.accumulated - s_encoder.zero;
}

float Encoder_GetAngle(EncoderAxis_t axis)
{
    return (float)Encoder_GetCount(axis) * 360.0f / ENCODER_COUNTS_PER_REV;
}

/* 速度 = 计数增量 / 每圈计数 * 360° / 采样时间。 */
float Encoder_CalcSpeedDps(EncoderAxis_t axis, uint32_t period_ms)
{
    int32_t now, delta;
    if (axis != ENCODER_AXIS_X || period_ms == 0U) return 0.0f;
    now = Encoder_GetCount(axis);
    delta = now - s_encoder.speed_last;
    s_encoder.speed_last = now;
    return (float)delta * 360000.0f /
           ((float)ENCODER_COUNTS_PER_REV * (float)period_ms);
}

/* 置零只改软件偏置，不强制改写硬件 QEI 计数器。 */
void Encoder_SetZero(EncoderAxis_t axis)
{
    if (axis != ENCODER_AXIS_X) return;
    s_encoder.zero = s_encoder.accumulated;
    s_encoder.speed_last = 0;
    s_encoder.z_count = 0;
    s_encoder.count_at_z = 0;
}

/* 置零只改软件偏置，不强制改写硬件 QEI 计数器。 */
void Encoder_SetZeroAll(void) { Encoder_SetZero(ENCODER_AXIS_X); }

/* 读取物理 Z 脉冲累计的有符号净圈数。 */
int32_t Encoder_GetZCount(EncoderAxis_t axis)
{
    return (axis == ENCODER_AXIS_X) ? s_encoder.z_count : 0;
}

int32_t Encoder_GetCountAtLastZ(EncoderAxis_t axis)
{
    return (axis == ENCODER_AXIS_X) ? s_encoder.count_at_z : 0;
}

/**
  * PWM 占空比转绝对角度。
  * 参考 MS42CG/MT6816 公式：位置码 = duty*4115-1，再映射到 0~360°。
  */
uint8_t Encoder_GetPwmAngle(EncoderAxis_t axis, float *angle_deg)
{
    float duty;
    float angle;
    uint32_t period;
    uint32_t high;
    if (axis != ENCODER_AXIS_X || angle_deg == 0 || s_pwm_valid == 0U) return 0U;
    period = s_pwm_period;
    high = s_pwm_high;
    if (period == 0U || high == 0U || high >= period) return 0U;
    duty = (float)high / (float)period;
    angle = ((duty * 4115.0f) - 1.0f) * 360.0f / 4115.0f;
    if (angle < 0.0f) angle = 0.0f;
    if (angle >= 360.0f) angle -= 360.0f;
    *angle_deg = angle;
    return 1U;
}

/**
  * PWM 输入捕获中断：CC1 记上升沿并算周期，CC0 记下降沿并算高电平。
  * 仅当 0 < 高电平 < 周期 时才视为有效数据并刷新超时计时。
  */
void TIMG12_IRQHandler(void)
{
    DL_TIMER_IIDX pending;
    do {
        pending = DL_TimerG_getPendingInterrupt(ENCODER_PWM_TIMER);
        if (pending == DL_TIMERG_IIDX_CC1_DN) {
            uint32_t rise = DL_TimerG_getCaptureCompareValue(
                ENCODER_PWM_TIMER, DL_TIMER_CC_1_INDEX);
            if (s_pwm_have_rise != 0U) {
                s_pwm_period = Encoder_PwmElapsed(s_pwm_last_rise, rise);
            }
            s_pwm_last_rise = rise;
            s_pwm_have_rise = 1U;
        } else if (pending == DL_TIMERG_IIDX_CC0_DN) {
            uint32_t fall = DL_TimerG_getCaptureCompareValue(
                ENCODER_PWM_TIMER, DL_TIMER_CC_0_INDEX);
            if (s_pwm_have_rise != 0U) {
                uint32_t high = Encoder_PwmElapsed(s_pwm_last_rise, fall);
                s_pwm_high = high;
                if (s_pwm_period > high && high != 0U) {
                    s_pwm_age_ms = 0U;
                    s_pwm_valid = 1U;
                }
            }
        }
    } while ((uint32_t)pending != 0U);
}
/**
  * 编码器 Z 相上升沿中断。
  * Z 信号本身无方向，必须同时读取硬件 QEI 方向，才能得到有符号净圈数。
  */
void GROUP0_IRQHandler(void)
{
    /* 读 GPIOA 全部已使能中断的状态，全部清除，防止未知中断源死循环 */
    uint32_t status = DL_GPIO_getEnabledInterruptStatus(ENCODER_Z_PORT,
        0xFFFFFFFFu);
    if (status & ENCODER_Z_Z_PIN) {
        s_encoder.z_count += Encoder_GetDirectionSign();
        s_encoder.count_at_z = Encoder_GetCountAtCurrentEdge();
    }
    DL_GPIO_clearInterruptStatus(ENCODER_Z_PORT, status);
}
