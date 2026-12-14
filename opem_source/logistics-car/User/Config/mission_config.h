#ifndef CAR_MISSION_CONFIG_H
#define CAR_MISSION_CONFIG_H

/* 区域级配置；具体机械位置/等待另见 action_config.h。
 * 原料目标持续等待视觉确认；机械执行预算和位置流失效阈值不等于整体颜色等待上限。 */

/*============================== 区域动作编号：与上位机协议一致，不用于调参 ==============================*/
#define MISSION_AREA_ACTION_NONE                       0U                                      // 无区域动作的协议编号，固定值
#define MISSION_AREA_ACTION_SCAN_QR                    1U                                      // 扫码动作协议编号，固定值
#define MISSION_AREA_ACTION_PICK_RAW                   2U                                      // 原料抓取动作协议编号，固定值
#define MISSION_AREA_ACTION_PLACE_ROUGH                3U                                      // 粗加工动作协议编号，固定值
#define MISSION_AREA_ACTION_PLACE_STORAGE              4U                                      // 暂存动作协议编号，固定值
#define MISSION_AREA_ACTION_FINISH                     5U                                      // 终点动作协议编号，固定值

/*============================== 区域姿态和二维码：达妙朝向优先服从屏幕起点选择 ==============================*/
#define MISSION_AREA_DM_MOVE_TIMEOUT_MS               30000U                                  // 区域姿态等待达妙指令斜坡的最长时间，单位 ms
#define MISSION_DEBUG_NAVIGATION_DM_POSITION           3.0f                                    // 点位测试 GO 移动期间的达妙目标位置，单位 rad
#define MISSION_DEBUG_NAVIGATION_DM_RESET_POSITION     0.0f                                    // 点位测试 GO 导航完成或故障后的达妙复位目标，单位 rad
#define MISSION_QR_SIDE_RIGHT                          0U                                      // 右侧二维码作业枚举值，固定为 0
#define MISSION_QR_SIDE_LEFT                           1U                                      // 左侧二维码作业枚举值，固定为 1
#define MISSION_QR_WORK_SIDE                           MISSION_QR_SIDE_RIGHT                   // 默认扫码侧；达妙朝向被起点 1 左侧、起点 2 右侧覆盖
#define MISSION_QR_RIGHT_DM_POSITION                   0.0f                                    // 右侧扫码达妙目标位置，单位 rad
#define MISSION_QR_RIGHT_LIFT_POSITION                 22000U                                  // 右侧扫码升降目标位置，单位 pulse
#define MISSION_QR_LEFT_DM_POSITION                    3.15f                                   // 左侧扫码达妙目标位置，单位 rad
#define MISSION_QR_LEFT_LIFT_POSITION                  22000U                                  // 左侧扫码升降目标位置，单位 pulse
#define MISSION_QR_SELECTED_DM_POSITION \
    ((MISSION_QR_WORK_SIDE == MISSION_QR_SIDE_LEFT) ? \
         MISSION_QR_LEFT_DM_POSITION : MISSION_QR_RIGHT_DM_POSITION)                           // 按默认扫码侧选择达妙姿态；运行时起点选择优先，单位 rad
#define MISSION_QR_SELECTED_LIFT_POSITION \
    ((MISSION_QR_WORK_SIDE == MISSION_QR_SIDE_LEFT) ? \
         MISSION_QR_LEFT_LIFT_POSITION : MISSION_QR_RIGHT_LIFT_POSITION)                       // 按默认扫码侧选择升降姿态，单位 pulse；不随起点单独覆盖
#define MISSION_QR_ACTION_TIMEOUT_MS                   15000U                                  // 扫码等待结果的默认时间预算，单位 ms
#define MISSION_QR_POSTURE_SETTLE_MS                   1500U                                   // 扫码姿态下发后的稳定等待，单位 ms
#define MISSION_QR_AFTER_SCAN_DM_POSITION              3.0f                                    // 扫码结束后的行驶达妙目标位置，单位 rad
#define MISSION_QR_AFTER_SCAN_DM_SETTLE_MS             100U                                    // 扫码结束后达妙斜坡完成的稳定等待，单位 ms
#define MISSION_QR_AFTER_SCAN_LIFT_POSITION            2500U                                   // 扫码结束后的升降安全位置，单位 pulse
#define MISSION_QR_AFTER_SCAN_LIFT_SETTLE_MS           800U                                    // 扫码结束后升降返回的等待，单位 ms

/*============================== 扫码停靠：与上位机独立扫码容差同步，旧路线也收紧 ==============================*/
#define MISSION_QR_DOCK_ACCEPTANCE_MM                  10U   // 扫码每轴位置容差上限，单位 mm；不沿用普通作业宽容差
#define MISSION_QR_DOCK_YAW_TOLERANCE_DEG               2.0f  // 扫码完成停靠的航向误差上限，单位 deg

/*============================== 原料区：两批取物姿态和机械衔接 ==============================*/
#define MISSION_RAW_FIRST_ACTION_ARG                   1U                                          // 第一批原料动作参数编号，与上位机一致
#define MISSION_RAW_SECOND_ACTION_ARG                  2U                                          // 第二批原料动作参数编号，与上位机一致
#define MISSION_RAW_FIRST_DM_POSITION                  0.0f                                        // 原料识别及抓取的达妙目标位置，单位 rad
#define MISSION_RAW_AFTER_PICK_DM_POSITION             3.0f                                        // 最后一次安全收尾后的行驶达妙目标，单位 rad；与导航并行
#define MISSION_RAW_TARGET_COUNT                       3U                                          // 每批原料目标数量，单位 个；需与二维码和相机批协议一致
#define MISSION_RAW_RECOGNITION_EXTEND_POSITION        0U                                          // 原料识别前的伸缩目标位置，单位 pulse
#define MISSION_RING_RECOGNITION_EXTEND_POSITION       500U                                    // 普通圆环识别前的伸缩目标位置，单位 pulse
#define MISSION_STACK_RECOGNITION_EXTEND_POSITION      900U                                    // 堆叠识别前的伸缩目标位置，单位 pulse
#define MISSION_RAW_EXTEND_SETTLE_MS                   30U                                         // 识别前伸缩稳定等待，单位 ms；还需运动反馈确认，不是转盘停留时间
#define MISSION_RAW_FIRST_TO_SECOND_DM_SETTLE_MS       30U                                         // 第一批 P1 后恢复识别前伸的额外等待，单位 ms；还需伸缩保护结束
#define MISSION_RAW_POSTURE_SETTLE_MS                  100U                                        // 原料作业初始姿态的稳定等待，单位 ms
#define MISSION_RAW_GRAB_ACTION_TIMEOUT_MS            180000U                                 // 单次原料机械抓取的最长执行时间，单位 ms

/*============================== 原料视觉活动边界：地图 +X 指向右侧外部转盘，两批共用 ==============================*/
#define MISSION_RAW_TOWARD_LIMIT_MM                    80.0f                                       // 相对批次交接点向转盘最大位移，单位 mm
#define MISSION_RAW_AWAY_LIMIT_MM                      100.0f                                      // 相对交接点远离转盘最大位移，单位 mm
#define MISSION_RAW_TANGENT_LIMIT_MM                   150.0f                                      // 地图 Y 两侧活动范围，单位 mm
#define MISSION_RAW_MOTION_RESERVE_MM                  15.0f                                       // 为定位误差、在途步进和制动保留的余量，单位 mm；需实车核验
#define MISSION_RAW_POSE_MAX_AGE_MS                    100U                                        // 原料运动/夹取使用的定位最大年龄，单位 ms
#define MISSION_RAW_FEEDBACK_RECOVER_TIMEOUT_MS       30000U                                  // 定位/车轮短时失效先停车保留会话，持续异常到此才终止，单位 ms
#define MISSION_RAW_GUARD_LOG_INTERVAL_MS             1000U                                   // 原料定位恢复等待诊断的最小输出间隔，单位 ms
#define MISSION_RAW_STOP_CONFIRM_MS                   36U                                          // 夹取前新鲜定位保持的最短时间，单位 ms
#define MISSION_RAW_STOP_TIMEOUT_MS                   10000U                                  // 停车确认及启动夹取的总预算，单位 ms
#define MISSION_RAW_STOP_DELTA_MM                     1.5f                                         // 每个新定位样本允许的平移增量，单位 mm
#define MISSION_RAW_STOP_DELTA_DEG                    0.5f                                         // 每个新定位样本允许的航向增量，单位 deg

/*============================== 相机批协议、位置数据失效和确认等待 ==============================*/
#define MISSION_RAW_CAMERA_STOP_TIMEOUT_MS            60000U                                  // 原料相机结束批次/回空闲的确认预算，单位 ms
#define MISSION_RAW_RESULT_ACK_TIMEOUT_MS              MISSION_RAW_CAMERA_STOP_TIMEOUT_MS          // 原料单块结果确认预算，引用相机停止超时，单位 ms
#define MISSION_RAW_RETRY_DELAY_MS                     100U                                        // 原料通信发送失败后的重试间隔，单位 ms
#define MISSION_RAW_STREAM_RETRY_INTERVAL_MS          1000U                                   // 位置流持续中断时重发相同批次请求的间隔，单位 ms；不重建锚点或换目标
#define MISSION_RAW_POSITION_WARN_TIMEOUT_MS           250U                                        // 位置帧新鲜到此阈值内时恢复一次重发资格，单位 ms
#define MISSION_RAW_POSITION_STOP_TIMEOUT_MS           800U                                        // 原料位置帧过期后停车的时间，单位 ms
#define MISSION_RAW_POSITION_RETRY_TIMEOUT_MS          800U                                        // 位置帧失效后重新请求识别的时间，单位 ms
#define MISSION_RAW_POSITION_FAULT_TIMEOUT_MS         60000U                                  // 原料批位置流持续失效的最终终止阈值；停车/恢复重试仍及时执行，单位 ms；由批位置看门狗判断
#define MISSION_RAW_POSITION_TIMEOUT_MS                MISSION_RAW_POSITION_STOP_TIMEOUT_MS        // 圆环对中位置帧最大年龄，引用原料停车阈值，单位 ms
#define MISSION_CAMERA_MODE_ACK_TIMEOUT_MS             500U                                    // 等待相机模式切换确认的时间，单位 ms
#define MISSION_CAMERA_MODE_MAX_RETRIES               120U                                    // 受限模式握手允许的最大重试次数，单位 次
#define MISSION_RAW_GRAB_FLAG_ALIGNED                  0x01U                                       // 原料已对中标志位，固定协议位 0x01

/*============================== 粗加工区：放置、回收和最后一次并行收尾 ==============================*/
#define MISSION_ROUGH_FIRST_ACTION_ARG                 1U                                      // 第一批粗加工动作参数编号，与上位机一致
#define MISSION_ROUGH_FIRST_DM_POSITION                0.0f                                    // 粗加工区初始达妙目标位置，单位 rad
#define MISSION_ROUGH_AFTER_ACTION_DM_POSITION         3.0f                                    // 最后一次 RG 收尾后的行驶达妙目标，单位 rad；与导航并行
#define MISSION_ROUGH_HANDOFF_MAX_OVERLAP_TURN_DEG   135.0f                                         // 粗加工末件交接允许与转向并行的最大转角；超过此值先完成机械交接，单位 deg
#define MISSION_ROUGH_RING_COUNT                       3U                                      // 每批粗加工操作的圆环数量，单位 个
#define MISSION_ROUGH_ALIGN_TIMEOUT_MS                300000U                                 // 粗加工视觉对中重请求预算，单位 ms；保持原位置流新鲜度门槛
#define MISSION_ROUGH_MOVE_SETTLE_MS                   100U                                    // 粗加工视觉移动后的稳定等待，单位 ms
#define MISSION_ROUGH_ACTION_TIMEOUT_MS               300000U                                 // 粗加工区域机械动作默认预算，单位 ms；不小于此值
#define MISSION_ROUGH_RING2_REBASE_X_MM                285.0f                                  // 粗加工圆环 2 对中后的世界 X 基准，单位 mm；与上位机实测逼近点同步
#define MISSION_ROUGH_RING2_REBASE_Y_MM                1200.0f                                 // 粗加工圆环 2 对中后的世界 Y 基准，单位 mm；与上位机实测逼近点同步
#define MISSION_ROUGH_RING2_REBASE_YAW_DEG             (-90.0f)                                // 粗加工圆环 2 对中后的世界航向，单位 deg；与上位机实测逼近航向同步
#define MISSION_ROUGH_RING_FLAG_ALIGNED                0x01U                                   // 粗加工圆环已对中标志位，固定协议位 0x01
#define MISSION_RING_ALIGNMENT_TOLERANCE_MM            20.0f                                   // 圆环视觉位置误差容差，单位 mm
#define MISSION_RING_YAW_LOCK_TOLERANCE_DEG            1.0f                                    // 区域内锁定航向的允许误差，单位 deg
#define MISSION_RING_YAW_CORRECTION_KP                 0.35f                                   // 区域视觉步进航向修正比例，单位 deg/deg
#define MISSION_RING_YAW_CORRECTION_MAX_DEG            2.0f                                    // 区域视觉单次航向修正上限，单位 deg

/*============================== 暂存区和第二批堆叠 ==============================*/
#define MISSION_STORAGE_FIRST_ACTION_ARG               1U                                      // 第一批暂存动作参数编号，与上位机一致
#define MISSION_STORAGE_FIRST_DM_POSITION              0.0f                                    // 暂存区初始达妙目标位置，单位 rad
#define MISSION_STORAGE_AFTER_ACTION_DM_POSITION       3.0f                                    // 暂存结束后的行驶达妙目标位置，单位 rad
#define MISSION_STORAGE_RING_COUNT                     3U                                      // 每批暂存操作的圆环数量，单位 个
#define MISSION_AREA_SECOND_STORAGE_FIRST_RING         2U                                      // 第二次暂存对中锚点 Ring2；实际目标顺序仍为 1、2、3
#define MISSION_STORAGE_ALIGN_TIMEOUT_MS              300000U                                 // 暂存区视觉对中的最长等待，单位 ms
#define MISSION_STORAGE_MOVE_SETTLE_MS                 500U                                    // 暂存区视觉移动后的稳定等待，单位 ms
#define MISSION_STORAGE_ACTION_TIMEOUT_MS             300000U                                 // 暂存区域机械动作默认预算，单位 ms；不小于此值
#define MISSION_STORAGE_RING2_REBASE_X_MM              1190.0f                                 // 暂存圆环 2 对中后的世界 X 基准，单位 mm；与上位机实测逼近点同步
#define MISSION_STORAGE_RING2_REBASE_Y_MM              2070.0f                                 // 暂存圆环 2 对中后的世界 Y 基准，单位 mm；与上位机实测逼近点同步
#define MISSION_STORAGE_RING2_REBASE_YAW_DEG           180.0f                                  // 暂存圆环 2 对中后的世界航向，单位 deg；与上位机实测逼近航向同步
#define MISSION_STORAGE_RING_FLAG_ALIGNED              0x01U                                   // 暂存圆环已对中标志位，固定协议位 0x01

/*============================== 正式路线导航终止预算 ==============================*/
#define MISSION_ROUTE_NAV_MIN_TIMEOUT_MS              60000U                                  // 正式路线单段导航的最小终止预算，覆盖旧上传路线短预算，单位 ms
/*============================== 屏幕起点选择：夹爪确认动作 ==============================*/
#define MISSION_START_ACTION_CLOSE_WAIT_MS             500U                                    // 屏幕选择起点后闭爪到再次张爪的等待，单位 ms
#define MISSION_START_ACTION_OPEN_WAIT_MS              300U                                    // 起点确认张爪后到允许启动的等待，单位 ms

#endif /* CAR_MISSION_CONFIG_H */
