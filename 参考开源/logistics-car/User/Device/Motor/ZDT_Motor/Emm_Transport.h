#ifndef __EMM_TRANSPORT_H
#define __EMM_TRANSPORT_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "usart.h"

#define EMM_POSITION_COUNTS_PER_REVOLUTION 65536.0f

/*====================================================反馈数据结构====================================================*/
/**
 * @brief 单个 EMM 电机最近一次反馈数据。
 *
 * Emm 固件的位置字段使用每圈 65536 计数的编码器角度单位，不是位置控制
 * 命令使用的细分脉冲数。协议采用“符号字节+大端数值”格式，本传输层会
 * 将其转换为 C 语言有符号数值。
 */
typedef struct
{
  uint8_t motor_id;                 /**< 电机地址，范围 1~6。 */
  uint16_t bus_voltage_mv;          /**< 总线电压，单位 mV。 */
  uint16_t phase_current_ma;        /**< 电机相电流，单位 mA。 */
  uint16_t linear_encoder_value;    /**< 线性化编码器原始值。 */
  int64_t target_position_counts;   /**< 目标位置，每圈 65536 计数。 */
  int32_t velocity_rpm;             /**< 电机实时转速，单位 RPM。 */
  int64_t position_counts;          /**< 实时位置，每圈 65536 计数。 */
  int64_t position_error_counts;    /**< 位置误差，每圈 65536 计数。 */
  uint8_t homing_status;            /**< 回零/找原点状态。 */
  uint8_t motor_status;             /**< 电机状态标志。 */
  uint32_t update_tick;             /**< 该帧接收完成时的 HAL 系统时钟。 */
  uint32_t sequence;                /**< 每收到一帧新位置反馈递增一次。 */
  bool valid;                       /**< 已收到有效帧后为 true。 */
} Emm_Motor_Feedback_t;

typedef struct
{
  uint8_t motor_id;                 /**< 电机地址。 */
  uint8_t function_code;            /**< 产生该应答的命令功能码。 */
  uint8_t status;                   /**< 02/12/22/E2/EE/9F。 */
  uint32_t update_tick;             /**< 收到该应答时的 HAL 系统时钟。 */
  uint32_t sequence;                /**< 每收到一条新应答递增一次。 */
  bool valid;                       /**< 已收到应答后为 true。 */
} Emm_Motor_Response_t;

typedef struct
{
  uint32_t rx_byte_count;           /**< DMA 已交给软件队列的接收字节数。 */
  uint32_t queue_overflow_count;     /**< 软件接收队列已满而丢弃的字节数。 */
  uint32_t response_frame_count;     /**< 有效四字节控制应答数量。 */
  uint32_t position_frame_count;     /**< 有效 0x36 实时位置帧数量。 */
  uint32_t system_state_frame_count; /**< 有效 0x43 Emm 系统状态帧数量。 */
  uint32_t invalid_frame_count;      /**< 候选帧格式或校验失败数量。 */
  uint32_t response_timeout_count;   /**< 位置轮询等待响应超时数量。 */
  uint32_t uart8_error_count;        /**< UART8 HAL 接收错误次数。 */
  uint32_t uart9_error_count;        /**< UART9 HAL 接收错误次数。 */
  uint32_t uart8_recovery_count;     /**< UART8 接收恢复成功次数。 */
  uint32_t uart9_recovery_count;     /**< UART9 接收恢复成功次数。 */
  uint32_t uart8_recovery_fail_count; /**< UART8 接收恢复失败次数。 */
  uint32_t uart9_recovery_fail_count; /**< UART9 接收恢复失败次数。 */
  uint32_t uart8_last_error;         /**< UART8 最近一次 HAL 错误码。 */
  uint32_t uart9_last_error;         /**< UART9 最近一次 HAL 错误码。 */
  uint32_t uart8_last_error_tick;    /**< UART8 最近一次 HAL 错误时刻。 */
  uint32_t uart9_last_error_tick;    /**< UART9 最近一次 HAL 错误时刻。 */
} Emm_Transport_Stats_t;

/*====================================================命令发送接口====================================================*/
/**
 * @brief 根据命令首字节地址，将 EMM 命令发送到对应的电机总线。
 * @param data 命令缓冲区，第 0 字节为电机地址。
 * @param length 命令字节数。
 * @return 发送成功时返回 true。
 */
bool Emm_Transport_Send(const uint8_t *data, uint16_t length);

/**
 * @brief 判断 UART8、UART9 两条电机发送通道是否都处于空闲状态。
 * @return 两条发送通道均空闲时返回 true。
 */
bool Emm_Transport_AllReady(void);

/*================================================反馈接收与解析接口================================================*/
/**
 * @brief 启动 UART8、UART9 电机总线的循环 DMA 接收。
 * @return 两条 DMA 接收通道均启动成功时返回 true。
 */
bool Emm_Transport_Init(void);

/**
 * @brief 转发 HAL 空闲接收回调事件到电机传输层。
 * @param huart 产生回调的 UART 句柄。
 * @param size DMA 回调报告的当前写入位置。
 */
void Emm_Transport_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size);

/** @brief 记录 HAL UART 错误；实际 DMA 重启在控制任务执行。 */
void Emm_Transport_ErrorCallback(UART_HandleTypeDef *huart);

/** @brief 在控制任务中恢复已停止的 RX DMA，并应用完整反馈；不会重置反馈缓存。 */
void Emm_Transport_Process(void);
void Emm_Transport_RequestRxRecovery(bool uart8);  // 仅控制任务请求 RX 恢复
bool Emm_Transport_ReceiveProcess(bool uart8, uint16_t budget);

/**
 * @brief 读取指定电机最近一次缓存的反馈数据。
 * @param motor_id 要读取的电机地址，范围 1~6。
 * @param feedback 用于保存反馈数据的目标结构体。
 * @return 已收到过有效反馈帧时返回 true，否则返回 false。
 */
bool Emm_Transport_Get_Feedback(uint8_t motor_id,
                                Emm_Motor_Feedback_t *feedback);

/**
 * @brief 读取尚未被消费的最新反馈；同一序号只返回一次。
 */
bool Emm_Transport_Take_Feedback(uint8_t motor_id,
                                 Emm_Motor_Feedback_t *feedback);

/**
 * @brief 判断指定电机是否尚无反馈或反馈已经超过允许时限。
 */
bool Emm_Transport_Feedback_Is_Stale(uint8_t motor_id,
                                     uint32_t timeout_ms);

/** @brief 读取尚未被消费的最新控制应答；同一序号只返回一次。 */
bool Emm_Transport_Take_Response(uint8_t motor_id,
                                 Emm_Motor_Response_t *response);

/** @brief 读取当前通信诊断统计。 */
void Emm_Transport_Get_Stats(Emm_Transport_Stats_t *stats);

/**
 * @brief 启动电机 1~4 的 0x36 实时位置轮询。
 * @param interval_ms 相邻查询命令的最小间隔，必须大于 0。
 * @param response_timeout_ms 单台电机响应超时，必须大于 0。
 */
bool Emm_Transport_Start_Position_Polling(uint16_t interval_ms,
                                          uint16_t response_timeout_ms);

/** @brief 停止位置轮询。 */
void Emm_Transport_Stop_Position_Polling(void);

/** @brief 在控制任务中推进一次非阻塞位置轮询状态机。 */
void Emm_Transport_Position_Poll_Process(void);

/**
 * @brief 解析一帧完整的 31 字节 EMM 系统状态响应。
 * @param data 完整响应帧，必须包含末尾 0x6B。
 * @param length data 中的字节数，必须为 31。
 * @param feedback 用于保存解析结果的目标结构体。
 * @return 帧格式正确时返回 true，否则返回 false。
 */
bool Emm_Transport_Parse_Feedback_Frame(const uint8_t *data,
                                        uint16_t length,
                                        Emm_Motor_Feedback_t *feedback);

#endif
