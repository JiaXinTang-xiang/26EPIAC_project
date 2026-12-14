#ifndef CAR_DEBUG_CONFIG_H
#define CAR_DEBUG_CONFIG_H

/*============================== 底盘速度输出诊断 ==============================*/
#define CHASSIS_DIAGNOSTIC_LOG                1U                                        // 底盘诊断日志开关，1 输出/0 关闭
#define CHASSIS_VELOCITY_LOG_INTERVAL_MS      250U                                      // 底盘速度日志最小输出间隔，单位 ms；降低阻塞串口占用，阶段事件仍单独记录

/*============================== 导航闭环诊断 ==============================*/
#define FIELD_NAV_DIAGNOSTIC_LOG              1U                                        // 导航诊断日志开关，1 输出/0 关闭
#define FIELD_NAV_LOG_INTERVAL_MS             250U                                      // 导航速度和误差日志最小输出间隔，单位 ms；与阶段耗时事件独立
#define FIELD_NAV_TIMING_LOG                  1U                                        // 导航阶段耗时日志开关，1 输出/0 关闭；仅阶段切换输出，供上位机比较旋转与直行衔接

/*============================== 摄像头通信诊断 ==============================*/
#define CAMERA_REVICE_DIAGNOSTIC_INTERVAL_MS  2000U                                     // 摄像头接收诊断最小输出间隔，单位 ms

/*============================== 电机接收恢复诊断 ==============================*/
#define EMM_TRANSPORT_RX_LOG_INTERVAL_MS      1000U                                     // 电机接收恢复日志最小输出间隔，单位 ms

/*============================== USART1 上位机接收恢复诊断 ==============================*/
#define COMMAND_CONTROL_RX_LOG_INTERVAL_MS    1000U                                     // 上位机接收持续故障日志间隔，单位 ms；恢复成功时输出一行

/*============================== printf 日志输出通道 ==============================*/
#define DEBUG_PRINTF_TO_UART1                 1U                                        // printf 输出选择，1 为 USART1，0 为 USB CDC

#endif /* CAR_DEBUG_CONFIG_H */
