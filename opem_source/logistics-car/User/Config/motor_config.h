#ifndef CAR_MOTOR_CONFIG_H
#define CAR_MOTOR_CONFIG_H

/* 软件斜坡速率由位置步长和更新间隔共同决定；Is_At_Target 判断的是指令值。 */

/*============================== 达妙位置速度模式：后台指令斜坡 ==============================*/
#define COMMAND_CONTROL_DM_MOTOR_ID           1U                                        // 达妙电机 CAN ID，使用 FDCAN3
#define COMMAND_CONTROL_DM_POSITION_MIN       (-12.5f)                                  // 达妙目标位置下限，单位 rad
#define COMMAND_CONTROL_DM_POSITION_MAX       12.5f                                     // 达妙目标位置上限，单位 rad
#define COMMAND_CONTROL_DM_POSITION_STEP_RAD  0.05f                                    // 每个标准斜坡间隔的位置步长，单位 rad；与间隔共同决定速率，低于下发速度上限
#define COMMAND_CONTROL_DM_RAMP_INTERVAL_MS   10U                                       // 软件斜坡两次更新的最小间隔，单位 ms
#define COMMAND_CONTROL_DM_RAMP_MAX_ELAPSED_MS 30U                                      // 单次斜坡按经过时间推进的上限，单位 ms；不补偿空闲或长时间停顿
#define COMMAND_CONTROL_DM_SPEED              8.0f                                      // 达妙位置速度模式下发速度，单位 rad/s；不是斜坡步长

#endif /* CAR_MOTOR_CONFIG_H */
