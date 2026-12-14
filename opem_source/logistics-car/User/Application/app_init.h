#ifndef CAR_APP_INIT_H
#define CAR_APP_INIT_H

/* CubeMX 外设和 FDCAN 过滤器配置完成后、调度器启动前调用一次。
 * 路线/区域状态机仍在 StartTask 中初始化，保持原来的 RESET 发送时机。 */
void App_Init(void);

#endif
