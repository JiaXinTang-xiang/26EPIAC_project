#ifndef CHASSIS_ODOMETRY_H
#define CHASSIS_ODOMETRY_H

#include <stdint.h>

/* 地图坐标：X向右、Y向上；车头朝上为0度，逆时针为正。单位均为mm/度。 */
typedef struct {
    float x_mm, y_mm, heading_deg;
} ChassisPose; // 地图位姿：当前跑图目标与后续上位机目标共用此坐标和单位

typedef struct {
    float x_mm, y_mm, heading_deg;
    float start_heading_deg, start_imu_deg;
    int32_t last_position[4];
    uint8_t valid;
} ChassisOdometry;

/* 发车时设置已知地图位姿并记录当时的四轮计数和JY62角度。
 * 后续有外部定位时，可由运动任务在停车后用实测位姿和新反馈重新建立基准。
 * 例：ChassisOdometry_Reset(&odom, 2250.0f, 150.0f, 0.0f, imu_yaw, position)。 */
void ChassisOdometry_Reset(ChassisOdometry *odom, float x_mm, float y_mm,
                           float map_heading_deg, float imu_yaw_deg,
                           const int32_t position[4]);

/* 每收到一批四轮新位置调用一次；轮径和每圈反馈计数由调用者传入。
 * ID1/2前进反馈为负，ID3/4前进反馈为正；用本批JY62航向将车体前/左位移转为地图X/Y。
 * 注意：编码器只能估计轮子运动，打滑、起点摆放和四轮非同时采样的误差仍会累积。 */
void ChassisOdometry_Update(ChassisOdometry *odom, const int32_t position[4],
                            float imu_yaw_deg, float wheel_diameter_mm,
                            float counts_per_turn);

/* 把地图目标与当前估算车心的差，投影到计划车头的前方和左方，单位mm。
 * 行驶任务据此求剩余距离、横向修正和目标点附近的低速二维收尾。 */
void ChassisOdometry_TargetError(const ChassisOdometry *odom, float target_x_mm,
                                 float target_y_mm, float planned_heading_deg,
                                 float *forward_mm, float *left_mm);

/* 在已初始化的坐标系中换算地图航向与JY62航向，均为度。
 * 角度控制可直接用最新JY62帧，无需等下一批轮位置。 */
float ChassisOdometry_MapHeading(const ChassisOdometry *odom, float imu_yaw_deg);
float ChassisOdometry_ImuTarget(const ChassisOdometry *odom, float map_heading_deg);

/* 将计划航向下的前/左分量原地转换为当前车体的前/左分量，单位保持不变。
 * 例：计划0度、车头实际左偏时，向地图正前方行驶需要叠加车体右移。 */
void ChassisOdometry_ToBody(float planned_heading_deg, float actual_heading_deg,
                           float *forward, float *left);

/* 将角度折回[-180,180]，供跑图目标和跨±180度的IMU差值共用。 */
float ChassisOdometry_Wrap(float degrees);

#endif
