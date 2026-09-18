/**
 * @copyright (c) 2026 good1example (hzt), hya, cyx. All rights reserved.
 * @date      2026-08-01
 */


/**
 * @file    uart.c
 * @brief   K230 UART 中断服务 — 18字节帧接收 + 数据提取
 */

#include "uart.h"
#include "mspm0_k230_comm.h"
#include "balance_pid.h"
#include "motor.h"
#include <stdio.h>

extern volatile uint32_t sys_tick_ms;

/* Fixed channel order. Build one field per main-loop visit to bound formatting work.
 * The frame is emitted as VOFA+ FireWater: numeric CSV values followed by ';'.
 * Channel names are configured in VOFA+ in this order; do not put name:value
 * pairs on the wire because VOFA+ treats that whole line as one text channel.
 */
#include <stddef.h>
#include <string.h>
static const struct { const char *name; size_t offset; uint8_t is_float; } s_fields[] = {
    {"angle", offsetof(BalanceDebug, angle), 1U},
    {"target_angle", offsetof(BalanceDebug, target_angle), 1U},
    {"ball_pos", offsetof(BalanceDebug, ball_pos), 1U},
    {"ball_vel", offsetof(BalanceDebug, ball_vel), 1U},
    {"ball_target", offsetof(BalanceDebug, ball_target), 1U},
    {"confidence", offsetof(BalanceDebug, confidence), 0U},
    {"active", offsetof(BalanceDebug, active), 0U},
    {"motor_busy", offsetof(BalanceDebug, motor_busy), 0U},
    {"ctrl_target", offsetof(BalanceDebug, ctrl_target), 1U},
    {"pos_err", offsetof(BalanceDebug, pos_err), 1U},
    {"p_out", offsetof(BalanceDebug, p_out), 1U},
    {"i_out", offsetof(BalanceDebug, i_out), 1U},
    {"d_out", offsetof(BalanceDebug, d_out), 1U},
    {"pid_raw", offsetof(BalanceDebug, pid_raw), 1U},
    {"pid_out", offsetof(BalanceDebug, pid_out), 1U},
    {"ff_out", offsetof(BalanceDebug, ff_out), 1U},
    {"pre_out", offsetof(BalanceDebug, pre_out), 1U},
    {"angle_raw", offsetof(BalanceDebug, angle_raw), 1U},
    {"angle_err", offsetof(BalanceDebug, angle_err), 1U},
    {"kp_used", offsetof(BalanceDebug, kp_used), 1U},
    {"ki_used", offsetof(BalanceDebug, ki_used), 1U},
    {"kd_used", offsetof(BalanceDebug, kd_used), 1U},
    {"kff_used", offsetof(BalanceDebug, kff_used), 1U},
    {"kff2_used", offsetof(BalanceDebug, kff2_used), 1U},
    {"motor_dir", offsetof(BalanceDebug, motor_dir), 0U},
    {"motor_freq", offsetof(BalanceDebug, motor_freq), 0U},
    {"mode", offsetof(BalanceDebug, mode), 0U},
    {"phase", offsetof(BalanceDebug, phase), 0U},
    {"pid_valid", offsetof(BalanceDebug, pid_valid), 0U},
    {"new_data", offsetof(BalanceDebug, new_data), 0U},
    {"rx_timeout", offsetof(BalanceDebug, rx_timeout), 0U},
    {"saturated", offsetof(BalanceDebug, saturated), 0U},
    {"vision_status", offsetof(BalanceDebug, vision_status), 0U},
    {"profile_velocity", offsetof(BalanceDebug, profile_velocity), 1U},
    {"profile_reference", offsetof(BalanceDebug, profile_reference), 1U},
    {"stopping_distance", offsetof(BalanceDebug, stopping_distance), 1U},
    {"braking", offsetof(BalanceDebug, braking), 0U},
    {"settled", offsetof(BalanceDebug, settled), 0U},
    {"stuck_active", offsetof(BalanceDebug, stuck_active), 0U},
    {"stuck_elapsed_ms", offsetof(BalanceDebug, stuck_elapsed_ms), 0U},
    {"stuck_range_mm", offsetof(BalanceDebug, stuck_range_mm), 1U},
    {"t_ms", offsetof(BalanceDebug, t_ms), 0U},
    {"ctrl_dt", offsetof(BalanceDebug, ctrl_dt), 0U},
    {"ctrl_max", offsetof(BalanceDebug, ctrl_max), 0U},
    {"data_age", offsetof(BalanceDebug, data_age), 0U},
    {"task_stable_ms", offsetof(BalanceDebug, task_stable_ms), 0U},
    {"task_elapsed_ms", offsetof(BalanceDebug, task_elapsed_ms), 0U},
    {"tracking_error", offsetof(BalanceDebug, tracking_error), 1U},
    {"tracking_max_error", offsetof(BalanceDebug, tracking_max_error), 1U},
    {"tracking_target_velocity", offsetof(BalanceDebug, tracking_target_velocity), 1U},
    {"tracking_samples", offsetof(BalanceDebug, tracking_samples), 0U},
    {"tracking_violations", offsetof(BalanceDebug, tracking_violations), 0U},
};

void UART_SendVOFA(void)
{
    static char buffer[2048]; /* Includes TASK 3 error statistics. */
    static BalanceDebug sample;
    static uint16_t length, index, field;
    static uint8_t building;
    static uint32_t last_tick;
    const uint16_t count_fields = sizeof(s_fields) / sizeof(s_fields[0]);

    if (index < length && !building) {
        while (index < length) {
            if (!DL_UART_Main_transmitDataCheck(DEBUG_INST, (uint8_t)buffer[index])) return;
            index++;
        }
        return;
    }
    if (!building) {
        uint32_t now = sys_tick_ms;
        if ((uint32_t)(now - last_tick) < 100U) return;
        last_tick = now;
        sample = *Balance_GetDebug();
        length = index = field = 0U;
        building = 1U;
    }
    const unsigned char *value = (const unsigned char *)&sample + s_fields[field].offset;
    int count;
    if (s_fields[field].is_float) {
        float v;
        memcpy(&v, value, sizeof(v));
        count = snprintf(buffer + length, sizeof(buffer) - length, "%s%.4f",
            field ? "," : "", (double)v);
    } else {
        uint32_t v;
        memcpy(&v, value, sizeof(v));
        count = snprintf(buffer + length, sizeof(buffer) - length, "%s%lu",
            field ? "," : "", (unsigned long)v);
    }
    if (count <= 0 || (unsigned int)count >= sizeof(buffer) - length - 2U) {
        /* Drop the entire frame on overflow; never send a partial record. */
        length = index = building = 0U;
        return;
    }
    length += (uint16_t)count;
    if (++field == count_fields) {
        /* FireWater frame delimiter. CRLF is retained after it for terminal
         * readability and is ignored by VOFA+ after the semicolon. */
        buffer[length++] = ';';
        buffer[length++] = '\r';
        buffer[length++] = '\n';
        building = 0U;
    }
}

/* ================================================================
 * 全局实例 (main.c)
 * ================================================================ */
extern K230_FrameParser g_k230_parser;

/* ================================================================
 * 全局数据 (balance_pid.c)
 * ================================================================ */
extern volatile float   g_ball_error_mm;
extern volatile float   g_ball_velocity_mm_s;
extern volatile uint8_t g_ball_data_valid;
extern volatile uint8_t g_ball_confidence;
extern volatile uint8_t g_ball_status;

/* ================================================================
 * 阻塞式发送 (调试用)
 * ================================================================ */
void UART_send_char(UART_Regs *uart, const uint8_t chr)
{
    DL_UART_transmitDataBlocking(uart, chr);
}

void UART_send_string(UART_Regs *uart, const char *str)
{
    while (*str) {
        UART_send_char(uart, (uint8_t)*str);
        str++;
    }
}

/* ================================================================
 * K230 UART3 接收中断
 * ================================================================ */
void K230_UART_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(K230_UART_INST)) {
    case DL_UART_MAIN_IIDX_RX: {
        uint8_t byte_val = DL_UART_Main_receiveData(K230_UART_INST);
        g_rx_byte_count++;
        K230_BallFrame frame;

        if (K230_FrameParser_PushByte(&g_k230_parser, byte_val, &frame)) {
            g_debug_vision_status = frame.status;
            /* CRC 通过 — 检查数据是否有效 (非 LOST + 有 RAW_VALID 或 TRACK_VALID) */
            if (K230_DATA_VALID(frame.status)) {
                g_ball_error_mm     = (float)frame.x_mm;
                g_ball_velocity_mm_s = (float)frame.vx_mm_s;
                g_ball_confidence   = frame.confidence;
                g_ball_status       = frame.status;
                g_ball_rx_tick_ms   = sys_tick_ms;
                g_ball_rx_seen      = 1U;
                g_ball_data_valid   = 1;
            }
        }
        break;
    }
    default:
        break;
    }
}
