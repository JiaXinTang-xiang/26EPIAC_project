#ifndef CAR_COMMUNICATION_CONFIG_H
#define CAR_COMMUNICATION_CONFIG_H

/*============================== USART1 上位机命令接收与电机反馈轮询 ==============================*/
#define COMMAND_CONTROL_DMA_BUFFER_SIZE           128U                                  // USART1 接收 DMA 缓冲区长度，单位 byte
#define COMMAND_CONTROL_QUEUE_SIZE                256U                                  // USART1 软件接收环形队列长度，单位 byte
#define COMMAND_CONTROL_COMMAND_SIZE              64U                                   // 单条 ASCII 命令缓冲区长度，含字符串终止符，单位 byte
/* USART1 发送容量/超时见 tx_config.h；提交结果不等于 UART 完成。 */
#define COMMAND_CONTROL_RX_RETRY_MS               100U                                  // USART1 接收启动失败或错误后恢复的最小尝试间隔，单位 ms
#define COMMAND_CONTROL_MOTOR_POLL_INTERVAL_MS    10U                                   // 相邻底盘电机位置查询最小间隔，单位 ms
#define COMMAND_CONTROL_MOTOR_POLL_TIMEOUT_MS     30U                                   // 单台底盘电机位置查询应答超时，单位 ms

/*============================== UART7 摄像头接收和发送恢复 ==============================*/
#define CAMERA_REVICE_DMA_BUFFER_SIZE             128U                                  // 摄像头接收 DMA 缓冲区长度，单位 byte
#define CAMERA_REVICE_QUEUE_SIZE                  512U                                  // 摄像头软件接收环形队列长度，单位 byte
#define CAMERA_REVICE_RING_MOTION_TIMEOUT_MS      250U                                  // 分阶段圆环误差允许驱动底盘的最大数据年龄，单位 ms
#define CAMERA_REVICE_RING_MAX_LINEAR_MM_S         55                                   // 圆环视觉速度每轴接收上限，单位 mm/s；与相机 RING3_MAX_SPEED_MM_S 同步
#define CAMERA_REVICE_RING_MAX_ANGULAR_MRAD_S       100                                  // 圆环视觉角速度接收上限，单位 mrad/s

/*============================== UART7 摄像头发送和接收恢复周期 ==============================*/
#define CAMERA_REVICE_UART_TIMEOUT_MS             100U                                  // 摄像头命令串口发送超时，单位 ms
#define CAMERA_REVICE_RX_RETRY_MS                 100U                                  // 摄像头接收 DMA 恢复重试间隔，单位 ms

/*============================== UART8/9 EMM 电机传输缓冲和接收保护 ==============================*/
#define EMM_TRANSPORT_BUFFER_SIZE                 520U                                  // 每条电机总线独立发送缓冲区长度，单位 byte
#define EMM_TRANSPORT_READY_TIMEOUT_MS            1000U                                 // 等待电机串口发送就绪的最长时间，单位 ms
#define EMM_TRANSPORT_RX_DMA_SIZE                 256U                                  // 每条电机总线接收 DMA 缓冲区长度，单位 byte
#define EMM_TRANSPORT_RX_QUEUE_SIZE               512U                                  // 每条电机总线软件接收队列长度，单位 byte
#define EMM_TRANSPORT_POSITION_RESPONSE_GUARD_MS  2U                                    // 底盘发送前等待未结束位置应答的保护时间，单位 ms
#define EMM_TRANSPORT_RX_RECOVERY_RETRY_MS        20U                                   // 电机接收 DMA 恢复失败后的重试间隔，单位 ms

/*============================== USART10 串口屏发送 ==============================*/
#define TJC_HMI_TX_TIMEOUT_MS                     100U                                  // 串口屏单次发送的最长等待时间，单位 ms
#define TJC_HMI_ASCII_BUFFER_SIZE                 16U                                   // 串口屏 ASCII 数字接收缓冲区长度，单位 byte

#endif /* CAR_COMMUNICATION_CONFIG_H */
