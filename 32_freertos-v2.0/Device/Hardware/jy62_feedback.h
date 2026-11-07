#ifndef JY62_FEEDBACK_H
#define JY62_FEEDBACK_H
#include <stdint.h>

/* 已解码的反馈快照；sequence=0表示尚未收到对应有效帧，不能用默认0判定停稳。 */
typedef struct {
    float yaw_deg, rate_deg_s;
    uint32_t angle_tick_ms, rate_tick_ms, angle_sequence, rate_sequence;
} JY62Feedback;

/* 任务内读取，非阻塞；角度和角速度各有独立序号/接收时刻，不伪装成同步采样。 */
void JY62_GetFeedback(JY62Feedback *feedback);
#endif
