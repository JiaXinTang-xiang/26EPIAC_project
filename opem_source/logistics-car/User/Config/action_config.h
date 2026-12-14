#ifndef CAR_ACTION_CONFIG_H
#define CAR_ACTION_CONFIG_H

/* 普通串口动作和自动区域动作可能选择不同等待分支；按下方分组调整。
 * 达妙斜坡完成表示指令发送完成，不是机械反馈到位；升降/伸缩保护仍由原状态机执行。 */

/*============================== End 复位命令 ==============================*/
#define END_DM_POSITION                        0.0f                                     // End 复位的达妙目标位置，单位 rad
#define END_DM_WAIT_MS                         100U                                     // End 下发达妙复位后的等待时间，单位 ms
#define END_UP_POSITION                        0U                                       // End 复位的升降目标位置，单位 pulse
#define END_UP_WAIT_MS                         100U                                     // End 下发升降复位后的等待时间，单位 ms
#define END_PU_POSITION                        0U                                       // End 复位的伸缩目标位置，单位 pulse
#define END_PU_WAIT_MS                         100U                                     // End 下发伸缩复位后的等待时间，单位 ms
#define END_OPEN_WAIT_MS                       100U                                     // End 张开夹爪后的等待时间，单位 ms

/*============================== Claw,g 独立抓取命令 ==============================*/
#define CLAW_G_CLAW_OPEN_WAIT_MS               100U                                     // 张开夹爪后、开始下降前的等待时间，单位 ms
#define CLAW_G_CLAW_CLOSE_WAIT_MS              500U                                     // 闭合夹爪后、开始上升前的等待时间，单位 ms
#define CLAW_G_LIFT_DOWN_WAIT_MS               1500U                                    // 下降后、闭合夹爪前的等待时间，单位 ms
#define CLAW_G_LIFT_UP_WAIT_MS                 800U                                     // 升降返回后的等待时间，单位 ms
#define CLAW_G_CLAW_DOWN_POSITION              45500U                                   // 抓取时的升降下降目标位置，单位 pulse
#define CLAW_G_CLAW_RETURN_POSITION            2500U                                    // 抓取后的升降返回目标位置，单位 pulse

/*============================== Claw,p 独立抓取命令 ==============================*/
#define CLAW_P_CLAW_OPEN_WAIT_MS               100U                                     // 张开夹爪后、开始下降前的等待时间，单位 ms
#define CLAW_P_CLAW_CLOSE_WAIT_MS              500U                                     // 闭合夹爪后、开始上升前的等待时间，单位 ms
#define CLAW_P_LIFT_DOWN_WAIT_MS               500U                                     // 下降后、闭合夹爪前的等待时间，单位 ms
#define CLAW_P_LIFT_UP_WAIT_MS                 500U                                     // 升降返回后的等待时间，单位 ms
#define CLAW_P_CLAW_DOWN_POSITION              18000U                                   // 抓取时的升降下降目标位置，单位 pulse
#define CLAW_P_CLAW_RETURN_POSITION            2500U                                    // Claw,p 默认/P2 抓取后的升降返回目标位置，单位 pulse；P1/P3 使用对应 PP_*_HOME_POSITION

/*============================== pp,1 命令：放置自身转盘 ==============================*/
#define PP_1_HOME_POSITION                      4000U                                   // pp,1 开始动作时的升降安全位置，单位 pulse
#define PP_1_RETURN_POSITION                   8000U                                    // pp,1 物料放入槽位 1 后返回的升降安全位置，单位 pulse
#define PP_1_PREOPEN_POSITION                  20500U                                   // pp,1 释放物块时的升降目标位置，单位 pulse
#define PP_1_DM_POSITION                       (-2.485f)                                // pp,1 达妙目标位置，单位 rad
#define PP_1_EXTEND_POSITION                   1790U                                    // pp,1 伸缩电机目标位置，单位 pulse
#define PP_1_LIFT_HOME_WAIT_MS                 50U                                      // pp,1 升降回到安全位置后的等待时间，单位 ms
#define PP_1_DM_WAIT_MS                        400U                                     // pp,1 指令斜坡完成后的稳定等待，单位 ms；不代表机械反馈到位
#define PP_1_LIFT_PREOPEN_WAIT_MS              200U                                     // pp,1 升降到释放位置后的等待时间，单位 ms
#define PP_1_CLAW_OPEN_WAIT_MS                 800U                                     // pp,1 半开夹爪后的稳定等待时间，单位 ms
#define PP_1_LIFT_RETURN_WAIT_MS               500U                                     // pp,1 返回 12000 pulse 后的最小等待，单位 ms；仍受升降运动预算门槛保护
#define PP_1_RESET_WAIT_MS                     400U                                     // pp,1 机构复位后的等待时间，单位 ms

/*============================== pp,2 命令：放置自身转盘 ==============================*/
#define PP_2_HOME_POSITION                     2500U                                    // pp,2 开始动作时的升降安全位置，单位 pulse
#define PP_2_RETURN_POSITION                   2500U                                    // pp,2 物料放入槽位 2 后返回的升降安全位置，单位 pulse
#define PP_2_PREOPEN_POSITION                  20500U                                   // pp,2 释放物块时的升降目标位置，单位 pulse
#define PP_2_DM_POSITION                       (-2.8455f)                               // pp,2 达妙目标位置，单位 rad
#define PP_2_EXTEND_POSITION                   100U                                     // pp,2 伸缩电机目标位置，单位 pulse
#define PP_2_LIFT_HOME_WAIT_MS                 50U                                      // pp,2 升降回到安全位置后的等待时间，单位 ms
#define PP_2_DM_WAIT_MS                        400U                                     // pp,2 指令斜坡完成后的稳定等待，单位 ms；不代表机械反馈到位
#define PP_2_LIFT_PREOPEN_WAIT_MS              200U                                     // pp,2 升降到释放位置后的等待时间，单位 ms
#define PP_2_CLAW_OPEN_WAIT_MS                 800U                                     // pp,2 半开夹爪后的稳定等待时间，单位 ms
#define PP_2_LIFT_RETURN_WAIT_MS               900U                                     // pp,2 升降返回安全位置后的等待时间，单位 ms
#define PP_2_RESET_WAIT_MS                     400U                                     // pp,2 机构复位后的等待时间，单位 ms

/*============================== pp,3 命令：放置自身转盘 ==============================*/
#define PP_3_HOME_POSITION                     4000U                                   // pp,3 开始动作时的升降安全位置，单位 pulse
#define PP_3_RETURN_POSITION                   2500U                                    // pp,3 物料放入槽位 3 后返回的升降安全位置，单位 pulse
#define PP_3_PREOPEN_POSITION                  20500U                                   // pp,3 释放物块时的升降目标位置，单位 pulse
#define PP_3_DM_POSITION                       (3.47f)                                  // pp,3 达妙目标位置，单位 rad
#define PP_3_EXTEND_POSITION                   148U                                     // pp,3 伸缩电机目标位置，单位 pulse
#define PP_3_LIFT_HOME_WAIT_MS                 50U                                      // pp,3 升降回到安全位置后的等待时间，单位 ms
#define PP_3_DM_WAIT_MS                        400U                                     // pp,3 指令斜坡完成后的稳定等待，单位 ms；不代表机械反馈到位
#define PP_3_LIFT_PREOPEN_WAIT_MS              200U                                     // pp,3 升降到释放位置后的等待时间，单位 ms
#define PP_3_CLAW_OPEN_WAIT_MS                 800U                                     // pp,3 半开夹爪后的稳定等待时间，单位 ms
#define PP_3_LIFT_RETURN_WAIT_MS               500U                                     // pp,3 返回 12000 pulse 后的最小等待，单位 ms；仍受升降运动预算门槛保护
#define PP_3_RESET_WAIT_MS                     400U                                     // pp,3 机构复位后的等待时间，单位 ms

/*============================== gp,1 命令：从自身转盘取物 ==============================*/
#define GP_1_RETURN_POSITION                   2500U                                    // gp,1 开始和结束时的升降安全位置，单位 pulse
#define GP_1_DOWN_POSITION                     20500U                                   // gp,1 夹取物块时的升降目标位置，单位 pulse
#define GP_1_DM_POSITION                       (-2.3f)                                  // gp,1 达妙目标位置，单位 rad
#define GP_1_EXTEND_POSITION                   450U                                     // gp,1 伸缩电机目标位置，单位 pulse
#define GP_1_LIFT_HOME_WAIT_MS                 300U                                     // gp,1 升降回到安全位置后的等待时间，单位 ms
#define GP_1_DM_WAIT_MS                        TURNTABLE_PICK_DM_SETTLE_WAIT_MS         // gp,1 指令斜坡完成后的稳定等待，单位 ms；不代表机械反馈到位
#define GP_1_LIFT_DOWN_WAIT_MS                 500U                                     // gp,1 下降到夹取位置后的等待时间，单位 ms
#define GP_1_CLAW_CLOSE_WAIT_MS                300U                                     // gp,1 闭合夹爪后的稳定等待时间，单位 ms
#define GP_1_LIFT_UP_WAIT_MS                   800U                                     // gp,1 升降返回安全位置后的等待时间，单位 ms
#define GP_1_RESET_WAIT_MS                     1000U                                    // gp,1 机构复位后的等待时间，单位 ms

/*============================== gp,2 命令：从自身转盘取物 ==============================*/
#define GP_2_RETURN_POSITION                   2500U                                    // gp,2 开始和结束时的升降安全位置，单位 pulse
#define GP_2_DOWN_POSITION                     20500U                                   // gp,2 夹取物块时的升降目标位置，单位 pulse
#define GP_2_DM_POSITION                       (-2.53f)                                 // gp,2 达妙目标位置，单位 rad；实车标定后可调整
#define GP_2_EXTEND_POSITION                   1650U                                    // gp,2 伸缩电机目标位置，单位 pulse
#define GP_2_LIFT_HOME_WAIT_MS                 300U                                     // gp,2 升降回到安全位置后的等待时间，单位 ms
#define GP_2_DM_WAIT_MS                        TURNTABLE_PICK_DM_SETTLE_WAIT_MS         // gp,2 指令斜坡完成后的稳定等待，单位 ms；不代表机械反馈到位
#define GP_2_LIFT_DOWN_WAIT_MS                 500U                                     // gp,2 下降到夹取位置后的等待时间，单位 ms
#define GP_2_CLAW_CLOSE_WAIT_MS                410U                                     // gp,2 闭合夹爪后的稳定等待时间，单位 ms
#define GP_2_LIFT_UP_WAIT_MS                   800U                                     // gp,2 升降返回安全位置后的等待时间，单位 ms
#define GP_2_RESET_WAIT_MS                     1000U                                    // gp,2 机构复位后的等待时间，单位 ms

/*============================== gp,3 命令：从自身转盘取物 ==============================*/
#define GP_3_RETURN_POSITION                   2500U                                    // gp,3 开始和结束时的升降安全位置，单位 pulse
#define GP_3_DOWN_POSITION                     20500U                                   // gp,3 夹取物块时的升降目标位置，单位 pulse
#define GP_3_DM_POSITION                       (-2.85f)                                  // gp,3 达妙目标位置，单位 rad
#define GP_3_EXTEND_POSITION                   220U                                     // gp,3 伸缩电机目标位置，单位 pulse
#define GP_3_LIFT_HOME_WAIT_MS                 300U                                     // gp,3 升降回到安全位置后的等待时间，单位 ms
#define GP_3_DM_WAIT_MS                        TURNTABLE_PICK_DM_SETTLE_WAIT_MS         // gp,3 指令斜坡完成后的稳定等待，单位 ms；不代表机械反馈到位
#define GP_3_LIFT_DOWN_WAIT_MS                 500U                                     // gp,3 下降到夹取位置后的等待时间，单位 ms
#define GP_3_CLAW_CLOSE_WAIT_MS                390U                                     // gp,3 闭合夹爪后的稳定等待时间，单位 ms
#define GP_3_LIFT_UP_WAIT_MS                   800U                                     // gp,3 升降返回安全位置后的等待时间，单位 ms
#define GP_3_RESET_WAIT_MS                     1000U                                    // gp,3 机构复位后的等待时间，单位 ms

/*============================== 转盘取物和普通 RT/RG 搬运动作等待 ==============================*/
#define TURNTABLE_PICK_DM_SETTLE_WAIT_MS       500U                                     // gp 和 rt 从转盘取物前的达妙稳定等待，单位 ms；斜坡完成非反馈到位
#define TURNTABLE_PLACE_CLAW_OPEN_WAIT_MS      500U                                     // gp,g 追加放置及普通 RT 圆环释放后的张爪等待，单位 ms
#define RG_PLACE_CLAW_OPEN_WAIT_MS             RAW_PICK_CLAW_WAIT_MS                    // RG 向自身转盘放料后的半开稳定等待，复用 pp 原料流程参数
#define TRANSFER_TARGET_LIFT_DOWN_WAIT_MS      800U                                     // RT/RG 目标下降的通用等待，单位 ms
#define RG_TARGET_TURNTABLE_DOWN_WAIT_MS       RAW_PICK_PLACE_DOWN_WAIT_MS              // RG 向自身转盘下降后的等待，复用 pp 原料流程参数
#define TRANSFER_SOURCE_LIFT_DOWN_WAIT_MS      500U                                     // 搬运源位置下降后的普通等待，单位 ms
#define TRANSFER_SOURCE_CLOSE_WAIT_MS          500U                                     // 搬运源位置闭爪后的普通等待，单位 ms
#define TRANSFER_SOURCE_LIFT_SAFE_WAIT_MS      800U                                     // 搬运源位置抬升到安全高度后的普通等待，单位 ms
#define TRANSFER_SOURCE_LIFT_SAFE_SHORT_WAIT_MS 300U                                    // 搬运源返回自定义中间安全高度后的最小等待，单位 ms；仍受升降运动预算门槛保护
#define TRANSFER_TARGET_LIFT_RETURN_WAIT_MS    800U                                     // 搬运目标释放后升降安全返回的等待，单位 ms

/*============================== 粗加工连续搬运：仍受升降和伸缩运动保护约束 ==============================*/
#define TRANSFER_CONTINUOUS_HOME_WAIT_MS       50U                                      // 已排队连续搬运的安全高度等待，单位 ms
#define TRANSFER_CONTINUOUS_DM_SETTLE_WAIT_MS  180U                                     // 已排队连续搬运的达妙稳定等待，单位 ms
#define TRANSFER_TARGET_DM_SETTLE_WAIT_MS      250U                                     // 普通搬运目标达妙指令斜坡完成后的稳定等待，单位 ms
#define TRANSFER_CONTINUOUS_TARGET_DM_SETTLE_WAIT_MS 180U                               // 自动连续/末件目标达妙斜坡后的稳定等待，单位 ms；仍等待伸缩及升降预算
#define TRANSFER_CONTINUOUS_CLAW_WAIT_MS       300U                                     // 已排队连续搬运的夹爪等待，单位 ms
#define RG_TURNTABLE_2_RELEASE_WAIT_MS         500U                                     // RG 放入转盘槽位 2 后的释放等待，单位 ms
#define RG_RING_12_DOWN_WAIT_MS                500U                                   // 连续回收圆环 1/2 时的下降等待，单位 ms
#define RG_RING_12_CLOSE_WAIT_MS               600U                                     // 回收圆环 1/2 时闭爪到抬升的等待，单位 ms
#define STACK_PLACE_CLAW_OPEN_WAIT_MS          500U                                    // 第二批暂存堆叠放置后的张爪等待，单位 ms

/*============================== 原料区 P1/P2/P3 专用等待：不替代独立 Claw/pp 参数 ==============================*/
#define RAW_PICK_CLAW_WAIT_MS                  500U ///                                    // 原料组合动作半开夹爪后的稳定等待，单位 ms
#define RAW_PICK_CLOSE_WAIT_MS                 500U                                     // 原料组合动作闭爪到抬升的等待，单位 ms
#define RAW_PICK_DOWN_WAIT_MS                  600U                                     // 原料组合动作下降到抓取位置后的等待，单位 ms
#define RAW_PICK_PLACE_DOWN_WAIT_MS            300U                                     // 原料组合动作下降到转盘释放位置后的稳定等待，单位 ms；仍受升降运动完成门限约束
#define RAW_PICK_P2_DM_SETTLE_WAIT_MS          400U                                     // 原料 P2 达妙斜坡结束后的稳定等待，单位 ms

/*============================== gp1,g/m 追加放置前伸 ==============================*/
#define GP_1_EXTRA_EXTEND_POSITION             1000U                                    // gp1,g/m 追加放置前的伸缩目标，单位 pulse
#define GP_1_EXTRA_EXTEND_WAIT_MS              300U                                     // gp1,g/m 追加前伸后的等待，单位 ms

/*============================== gp1,g 追加放置命令 ==============================*/
#define GP_1_G_DOWN_POSITION                   45500U                                   // gp1,g 追加释放的升降目标位置，单位 pulse
#define GP_1_G_LIFT_DOWN_WAIT_MS               1500U                                    // gp1,g 追加下降后的等待，单位 ms
#define GP_1_G_CLAW_OPEN_WAIT_MS               TURNTABLE_PLACE_CLAW_OPEN_WAIT_MS        // gp1,g/m 共用：追加张爪后的等待，引用共用释放时间，单位 ms
#define GP_1_G_RETURN_POSITION                 2500U                                    // gp1,g/m 共用：释放后的升降返回位置，单位 pulse

/*============================== gp1,m 追加放置命令 ==============================*/
#define GP_1_M_DOWN_POSITION                   27000U                                   // gp1,m 追加释放的升降目标位置，单位 pulse
#define GP_1_M_LIFT_DOWN_WAIT_MS               500U                                     // gp1,m 追加下降后的等待，单位 ms

/*============================== gp2,g/m 追加放置前伸 ==============================*/
#define GP_2_EXTRA_EXTEND_POSITION             1000U                                    // gp2,g/m 追加放置前的伸缩目标，单位 pulse
#define GP_2_EXTRA_EXTEND_WAIT_MS              300U                                     // gp2,g/m 追加前伸后的等待，单位 ms

/*============================== gp2,g 追加放置命令 ==============================*/
#define GP_2_G_DOWN_POSITION                   45500U                                   // gp2,g 追加释放的升降目标位置，单位 pulse
#define GP_2_G_LIFT_DOWN_WAIT_MS               1500U                                    // gp2,g 追加下降后的等待，单位 ms
#define GP_2_G_CLAW_OPEN_WAIT_MS               TURNTABLE_PLACE_CLAW_OPEN_WAIT_MS        // gp2,g/m 共用：追加张爪后的等待，引用共用释放时间，单位 ms
#define GP_2_G_RETURN_POSITION                 2500U                                    // gp2,g/m 共用：释放后的升降返回位置，单位 pulse

/*============================== gp2,m 追加放置命令 ==============================*/
#define GP_2_M_DOWN_POSITION                   27000U                                   // gp2,m 追加释放的升降目标位置，单位 pulse
#define GP_2_M_LIFT_DOWN_WAIT_MS               500U                                     // gp2,m 追加下降后的等待，单位 ms

/*============================== gp3,g/m 追加放置前伸 ==============================*/
#define GP_3_EXTRA_EXTEND_POSITION             1000U                                    // gp3,g/m 追加放置前的伸缩目标，单位 pulse
#define GP_3_EXTRA_EXTEND_WAIT_MS              300U                                     // gp3,g/m 追加前伸后的等待，单位 ms

/*============================== gp3,g 追加放置命令 ==============================*/
#define GP_3_G_DOWN_POSITION                   45500U                                   // gp3,g 追加释放的升降目标位置，单位 pulse
#define GP_3_G_LIFT_DOWN_WAIT_MS               1500U                                    // gp3,g 追加下降后的等待，单位 ms
#define GP_3_G_CLAW_OPEN_WAIT_MS               TURNTABLE_PLACE_CLAW_OPEN_WAIT_MS        // gp3,g/m 共用：追加张爪后的等待，引用共用释放时间，单位 ms
#define GP_3_G_RETURN_POSITION                 2500U                                    // gp3,g/m 共用：释放后的升降返回位置，单位 pulse

/*============================== gp3,m 追加放置命令 ==============================*/
#define GP_3_M_DOWN_POSITION                   27000U                                   // gp3,m 追加释放的升降目标位置，单位 pulse
#define GP_3_M_LIFT_DOWN_WAIT_MS               500U                                     // gp3,m 追加下降后的等待，单位 ms

/*============================== 圆环 1 作业姿态 ==============================*/
#define RING_1_DM_POSITION                     0.675f                                     // 圆环 1 达妙目标位置，单位 rad
#define RING_1_EXTEND_POSITION                 3700U                                    // 圆环 1 伸缩目标位置，单位 pulse；最新实车标定

/*============================== 圆环 2 作业姿态 ==============================*/
#define RING_2_DM_POSITION                     -0.067f                                   // 圆环 2 达妙目标位置，单位 rad；最新实车标定
#define RING_2_EXTEND_POSITION                 450U                                     // 圆环 2 伸缩目标位置，单位 pulse；最新实车标定

/*============================== 圆环 3 作业姿态 ==============================*/
#define RING_3_DM_POSITION                     (-0.865f)                                 // 圆环 3 达妙目标位置，单位 rad
#define RING_3_EXTEND_POSITION                 1870U                                    // 圆环 3 伸缩目标位置，单位 pulse；最新实车标定

/*============================== 圆环视觉机械目标修正：默认关闭，需实车标定后启用 ==============================*/
#define RING_TARGET_VISION_ENABLED             false                                     // 是否使用 0x30 圆环坐标修正机械目标，默认关闭
#define RING_TARGET_VISION_MIN_CONFIDENCE      80U                                       // 允许修正的最低视觉置信度，范围 0..100
#define RING_TARGET_VISION_MAX_STABILITY_01PX  30U                                       // 允许修正的最大抖动，单位 0.1 pixel
#define RING_TARGET_VISION_MAX_AGE_MS          250U                                      // 圆环坐标最大有效年龄，单位 ms
#define RING_TARGET_VISION_R1_REFERENCE_X_PX   52                                        // 圆环 1 参考横坐标，单位 pixel；精准姿态样本四舍五入
#define RING_TARGET_VISION_R1_REFERENCE_Y_PX   90                                        // 圆环 1 参考纵坐标，单位 pixel；精准姿态样本四舍五入
#define RING_TARGET_VISION_R2_REFERENCE_X_PX   160                                       // 圆环 2 参考横坐标，单位 pixel；精准姿态样本四舍五入
#define RING_TARGET_VISION_R2_REFERENCE_Y_PX   90                                        // 圆环 2 参考纵坐标，单位 pixel；精准姿态样本四舍五入
#define RING_TARGET_VISION_R3_REFERENCE_X_PX   265                                       // 圆环 3 参考横坐标，单位 pixel；精准姿态样本四舍五入
#define RING_TARGET_VISION_R3_REFERENCE_Y_PX   90                                        // 圆环 3 参考纵坐标，单位 pixel；精准姿态样本四舍五入
#define RING_TARGET_VISION_DM_PER_X_PX         0.0f                                      // 横向像素误差对应达妙修正，单位 rad/pixel
#define RING_TARGET_VISION_DM_PER_Y_PX         0.0f                                      // 纵向像素误差对应达妙修正，单位 rad/pixel
#define RING_TARGET_VISION_EXTEND_PER_X_PX     0.0f                                      // 横向像素误差对应伸缩修正，单位 pulse/pixel
#define RING_TARGET_VISION_EXTEND_PER_Y_PX     0.0f                                      // 纵向像素误差对应伸缩修正，单位 pulse/pixel
#define RING_TARGET_VISION_DM_MIN              (-12.5f)                                  // 动态达妙目标下限，单位 rad
#define RING_TARGET_VISION_DM_MAX              12.5f                                     // 动态达妙目标上限，单位 rad
#define RING_TARGET_VISION_EXTEND_MIN          0U                                        // 动态伸缩目标下限，单位 pulse
#define RING_TARGET_VISION_EXTEND_MAX          4800U                                     // 动态伸缩目标上限，单位 pulse
#define RING_TARGET_VISION_DIRECT_ENABLED      false                                     // 是否按目标圆环像素坐标直接计算达妙/伸缩，完成标定后开启
#define RING_TARGET_VISION_R1_DM_BIAS          0.0f                                      // 圆环1直映射达妙截距，单位 rad
#define RING_TARGET_VISION_R1_DM_X             0.0f                                      // 圆环1横向像素达妙比例，单位 rad/pixel
#define RING_TARGET_VISION_R1_DM_Y             0.0f                                      // 圆环1纵向像素达妙比例，单位 rad/pixel
#define RING_TARGET_VISION_R1_EXTEND_BIAS      0.0f                                      // 圆环1直映射伸缩截距，单位 pulse
#define RING_TARGET_VISION_R1_EXTEND_X         0.0f                                      // 圆环1横向像素伸缩比例，单位 pulse/pixel
#define RING_TARGET_VISION_R1_EXTEND_Y         0.0f                                      // 圆环1纵向像素伸缩比例，单位 pulse/pixel
#define RING_TARGET_VISION_R2_DM_BIAS          0.0f                                      // 圆环2直映射达妙截距，单位 rad
#define RING_TARGET_VISION_R2_DM_X             0.0f                                      // 圆环2横向像素达妙比例，单位 rad/pixel
#define RING_TARGET_VISION_R2_DM_Y             0.0f                                      // 圆环2纵向像素达妙比例，单位 rad/pixel
#define RING_TARGET_VISION_R2_EXTEND_BIAS      0.0f                                      // 圆环2直映射伸缩截距，单位 pulse
#define RING_TARGET_VISION_R2_EXTEND_X         0.0f                                      // 圆环2横向像素伸缩比例，单位 pulse/pixel
#define RING_TARGET_VISION_R2_EXTEND_Y         0.0f                                      // 圆环2纵向像素伸缩比例，单位 pulse/pixel
#define RING_TARGET_VISION_R3_DM_BIAS          0.0f                                      // 圆环3直映射达妙截距，单位 rad
#define RING_TARGET_VISION_R3_DM_X             0.0f                                      // 圆环3横向像素达妙比例，单位 rad/pixel
#define RING_TARGET_VISION_R3_DM_Y             0.0f                                      // 圆环3纵向像素达妙比例，单位 rad/pixel
#define RING_TARGET_VISION_R3_EXTEND_BIAS      0.0f                                      // 圆环3直映射伸缩截距，单位 pulse
#define RING_TARGET_VISION_R3_EXTEND_X         0.0f                                      // 圆环3横向像素伸缩比例，单位 pulse/pixel
#define RING_TARGET_VISION_R3_EXTEND_Y         0.0f                                      // 圆环3纵向像素伸缩比例，单位 pulse/pixel

/*============================== gr,1/2/3 地面取物命令 ==============================*/
#define GR_PICK_DOWN_POSITION                  45500U                                   // gr 地面夹取时的升降目标位置，单位 pulse
#define GR_PICK_LIFT_DOWN_WAIT_MS              1500U                                    // gr 下降到地面夹取位置后的等待，单位 ms
#define GR_PICK_CLAW_OPEN_WAIT_MS              200U                                     // gr 夹取前张开夹爪后的等待，单位 ms
#define GR_PICK_CLAW_CLOSE_WAIT_MS             500U                                     // gr 闭合夹爪后的等待，单位 ms
#define GR_PICK_LIFT_UP_WAIT_MS                800U                                     // gr 升降返回安全高度后的等待，单位 ms

/*============================== RT/RG 搬运的源位置和释放高度 ==============================*/
#define TRANSFER_SOURCE_TURNTABLE_DOWN         21500U                                   // 从自身转盘取物的升降目标位置，单位 pulse
#define TRANSFER_SOURCE_HOME_POSITION          2500U                                    // RT/RT_M 默认开始取物时的升降安全位置，单位 pulse
#define TRANSFER_SOURCE_LIFT_SAFE_POSITION     14000U                                   // RT/RT_M 默认夹取自身转盘物料后的升降安全位置，单位 pulse；粗加工按顺序取物时使用
#define TRANSFER_RING_SOURCE_LIFT_SAFE_POSITION 14000U                                  // RG 从圆环夹取物料后的升降安全位置，单位 pulse
#define STORAGE_FIRST_SOURCE_LIFT_SAFE_POSITION 15000U                                  // 第一次暂存区按槽位顺序取物后的升降安全位置，单位 pulse
#define STORAGE_SECOND_SOURCE_LIFT_SAFE_POSITION 0U                                     // 第二次暂存区顺序不固定时普通取物后的升降安全位置，单位 pulse
#define STORAGE_SECOND_LAST_SOURCE_LIFT_SAFE_POSITION 15000U                            // 第二次暂存区顺序不固定时最后一次取物后的升降安全位置，单位 pulse
#define TRANSFER_SOURCE_RING_DOWN              45500U                                   // 从地面圆环取物的升降目标位置，单位 pulse
#define TRANSFER_TARGET_RING_DOWN              45500U                                   // 向地面圆环普通放置的升降目标位置，单位 pulse
#define TRANSFER_TARGET_RING_STACK_DOWN        27500U                                   // 向圆环堆叠放置的升降目标位置，单位 pulse
#define TRANSFER_TARGET_TURNTABLE_DOWN         20500U                                   // 向自身转盘放料的升降目标位置，单位 pulse
#define RG_NEXT_SOURCE_LIFT_POSITION           14000U                                   // RG 连续搬运放料后回升的中间安全高度，单位 pulse；到位后才允许启动下一次达妙/伸缩预置
#define RG_FINAL_DEPARTURE_LIFT_POSITION       2500U                                    // RG 末件离开粗加工区前的升降安全高度，单位 pulse；仅用于 Command_Rg_Final 离场交接

#endif /* CAR_ACTION_CONFIG_H */
