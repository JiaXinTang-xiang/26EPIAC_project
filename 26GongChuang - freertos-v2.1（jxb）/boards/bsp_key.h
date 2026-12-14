#ifndef BSP_KEY_H
#define BSP_KEY_H
#include "bsp.h"

extern uint8_t key;
/* KEY1(PD10), KEY2(PD11) 已由 CubeMX 在 main.h 中定义 */

/* ===================== 长按阈值 ===================== */
/**
 * @brief  长按判定阈值 (以 Key_Tick 实际检测周期为单位)
 *         Key_Tick 每 1ms 调用, 内部每 20 次执行一次检测 → 实际检测周期 20ms
 *         长按时间 = 20ms × count
 *         默认 50 → 20ms × 50 = 1000ms = 1 秒触发长按
 */
#define KEY_LONG_PRESS_COUNT  50

/* ===================== 按键事件值定义 ===================== */
/* 短按: 奇数; 长按: 偶数; 编号规则: (按键序号-1)*2 + 类型偏移 */
#define KEY1_SHORT     1
#define KEY1_LONG      2
#define KEY2_SHORT     3
#define KEY2_LONG      4

/* ===================== 函数声明 ===================== */
/**
 * @brief  获取按键事件 (消费式读取, 读后清除)
 * @retval 0 = 无事件, KEY_xxx_SHORT / KEY_xxx_LONG = 对应事件
 */
uint8_t Key_GetNum(void);

/**
 * @brief  按键周期扫描, 需以固定周期调用 (建议 10ms)
 * @note   内部每 20 次调用执行一次实际检测 (即 200ms 扫描一次)
 */
void Key_Tick(void);

/* ===================== 简易阻塞式按键检测 ===================== */
/**
 * @brief  阻塞式按键检测, 适合搭配 HAL_Delay 在 RTOS 任务中使用
 * @note   内部含 HAL_Delay(10) 软件去抖, 调用后阻塞当前任务约 10ms
 *         无长按功能, 无需配合 Key_Tick 周期扫描
 *         同时按下时 KEY2 优先级高于 KEY1 (后判断覆盖前判断)
 */

#define KEY1        HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin)   /* 读取 KEY1 引脚状态 (PD10) */
#define KEY2        HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin)   /* 读取 KEY2 引脚状态 (PD11) */

#define KEY1_PRESS    1       /* 按键事件: KEY1 按下 */
#define KEY2_PRESS    2       /* 按键事件: KEY2 按下 */

uint8_t Key_Detect(void);

/* 任务侧轮询的 KEY2 去抖按下沿。持续按住时只产生一次事件。 */
uint8_t Key2_PollPress(uint32_t now);

#endif /* BSP_KEY_H */
