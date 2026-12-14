#ifndef RING_TARGET_MAPPER_H
#define RING_TARGET_MAPPER_H

#include <stdbool.h>
#include <stdint.h>

/*============================== 视觉圆环结果：与相机协议解耦的只读快照 ==============================*/
typedef struct
{
  bool valid;                                      // 当前帧是否包含有效三圆环结果
  int16_t x_px[3];                                 // 圆环 1/2/3 中心横坐标，单位 pixel
  int16_t y_px[3];                                 // 圆环 1/2/3 中心纵坐标，单位 pixel
  uint8_t confidence;                              // 三圆环整体置信度，范围 0..100
  uint16_t stability_01px;                         // 三圆环稳定度，单位 0.1 pixel
  uint32_t tick;                                   // 接收时间戳，单位 ms
} RingTargetVisionSample_t;

/*============================== 视觉坐标到机械目标的标定参数 ==============================*/
typedef struct
{
  bool enabled;                                    // 是否允许用视觉坐标修正固定圆环姿态
  uint8_t min_confidence;                          // 允许进入机械映射的最低置信度，范围 0..100
  uint16_t max_stability_01px;                     // 允许进入机械映射的最大抖动，单位 0.1 pixel
  uint32_t max_age_ms;                             // 视觉结果最大有效年龄，单位 ms
  int16_t reference_x_px[3];                       // 圆环 1/2/3 标定参考横坐标，单位 pixel
  int16_t reference_y_px[3];                       // 圆环 1/2/3 标定参考纵坐标，单位 pixel
  float dm_per_x_px;                               // 横向像素误差对应达妙修正，单位 rad/pixel
  float dm_per_y_px;                               // 纵向像素误差对应达妙修正，单位 rad/pixel
  float extend_per_x_px;                           // 横向像素误差对应伸缩修正，单位 pulse/pixel
  float extend_per_y_px;                           // 纵向像素误差对应伸缩修正，单位 pulse/pixel
  float dm_min;                                    // 动态达妙目标下限，单位 rad
  float dm_max;                                    // 动态达妙目标上限，单位 rad
  uint32_t extend_min;                             // 动态伸缩目标下限，单位 pulse
  uint32_t extend_max;                             // 动态伸缩目标上限，单位 pulse
  bool direct_enabled;                              // 是否直接使用每个圆环的像素仿射参数计算机械目标
  float dm_bias[3];                                 // 圆环1/2/3达妙仿射截距，单位 rad
  float dm_per_x_px_direct[3];                     // 圆环1/2/3横向像素达妙比例，单位 rad/pixel
  float dm_per_y_px_direct[3];                     // 圆环1/2/3纵向像素达妙比例，单位 rad/pixel
  float extend_bias[3];                             // 圆环1/2/3伸缩仿射截距，单位 pulse
  float extend_per_x_px_direct[3];                 // 圆环1/2/3横向像素伸缩比例，单位 pulse/pixel
  float extend_per_y_px_direct[3];                 // 圆环1/2/3纵向像素伸缩比例，单位 pulse/pixel
} RingTargetMapperConfig_t;

typedef struct
{
  float dm;                                         // 计算后的达妙目标，单位 rad
  uint32_t extend;                                  // 计算后的伸缩目标，单位 pulse
} RingTargetMechanicalTarget_t;

bool RingTargetMapper_Compute(uint8_t ring,
                              const RingTargetVisionSample_t *sample,
                              uint32_t now,
                              const RingTargetMapperConfig_t *config,
                              float fixed_dm,
                              uint32_t fixed_extend,
                              RingTargetMechanicalTarget_t *target);

bool RingTargetMapper_ComputeDirect(uint8_t ring,
                                    const RingTargetVisionSample_t *sample,
                                    uint32_t now,
                                    const RingTargetMapperConfig_t *config,
                                    RingTargetMechanicalTarget_t *target);

#endif
