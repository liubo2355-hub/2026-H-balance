/**
 * @copyright (c) 2026 good1example (hzt), hya, cyx. All rights reserved.
 * @date      2026-08-01
 */


#ifndef KEY_H
#define KEY_H

#include "ti_msp_dl_config.h"
#include <stdint.h>

// ========== 编码器计数值（motor.c 引用）==========
extern volatile int Get_Encoder_countA;
extern volatile int Get_Encoder_countB;

// ========== 菜单按键引脚定义 ==========
// 四个按键均采用 SysConfig 已配置的 GPIO 上拉输入，按下为低电平
// PB6=KEY2(上键) PB7=KEY1(下键) PB4=KEY4(确认) PB5=KEY3(返回)
#define KEY_UP_PORT      GPIOB
#define KEY_UP_PIN       KEY_KEY2_PIN    // PB6 — 上键
#define KEY_DOWN_PORT    GPIOB
#define KEY_DOWN_PIN     KEY_KEY1_PIN    // PB7 — 下键
#define KEY_OK_PORT      GPIOB
#define KEY_OK_PIN       KEY_KEY4_PIN    // PB4 — 确认键
#define KEY_BACK_PORT    GPIOB
#define KEY_BACK_PIN     KEY_KEY3_PIN    // PB5 — 返回键

// ========== 基础按键 API ==========
uint8_t get_key_state(uint32_t key);

// ========== 菜单 API ==========
void Menu_Init(void);       // 初始化菜单状态
void Menu_Run(void);        // 每 50ms 调用一次：刷新显示 + 处理按键

#endif
