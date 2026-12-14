#ifndef CAR_NAVIGATION_CONFIG_H
#define CAR_NAVIGATION_CONFIG_H

/*============================== 导航周期、位置与航向控制 ==============================*/
#define FIELD_NAV_PERIOD_MS                         20U                                 // 导航计算最小间隔，单位 ms；应与控制任务调度周期一致
#define FIELD_NAV_DEFAULT_TIMEOUT_MS                15000U                              // 未指定导航超时时的默认预算，单位 ms
#define FIELD_NAV_POSITION_KP                       1.10f                               // 位置比例增益，单位 (mm/s)/mm；值越大接近越快
#define FIELD_NAV_YAW_KP                            24.00f                              // 航向比例增益，单位 (mrad/s)/deg
#define FIELD_NAV_YAW_FINAL_KP                      36.00f                              // 航向末段比例增益，单位 (mrad/s)/deg
#define FIELD_NAV_YAW_FINAL_RANGE_DEG               15.0f                               // 启用末段航向增益的误差范围，单位 deg
#define FIELD_NAV_YAW_KD                            4.0f                                // HWT101 实测角速度阻尼增益，单位 (mrad/s)/(deg/s)
#define FIELD_NAV_YAW_MIN_MRAD_S                    0.0f                                // 末段最小角速度补偿，单位 mrad/s；当前为 0 表示关闭
#define FIELD_NAV_YAW_MIN_RATE_DEG_S                6.0f                                // 允许最小角速度补偿的实测角速度阈值，单位 deg/s
#define FIELD_NAV_YAW_SETTLE_RATE_DEG_S             3.0f                                // 停靠稳定时允许的最大实测角速度，单位 deg/s

/*============================== 导航限速、到达条件与反馈保护 ==============================*/
#define FIELD_NAV_POSE_MAX_AGE_MS                   100U                                // 导航可使用的定位快照最大年龄，单位 ms
#define FIELD_NAV_MAX_LINEAR_MM_S                   1950.0f                             // 远距离导航各车体方向的平移限速，单位 mm/s
#define FIELD_NAV_CRUISE_LINEAR_MM_S                1750.0f                             // 长直线巡航速度上限，单位 mm/s；仅在航向已对齐且距离足够远时启用
#define FIELD_NAV_CRUISE_DISTANCE_MM                600.0f                              // 长直线巡航启用距离，单位 mm；进入该范围后退出巡航并连续减速
#define FIELD_NAV_CRUISE_DECEL_KP                   1.6f                                // 比例导航退出巡航/正式路线转向前容差外逼近增益，单位 (mm/s)/mm；不改变共用制动预算
#define FIELD_NAV_MAX_YAW_MRAD_S                    1300.0f                             // 导航角速度指令上限，单位 mrad/s；1000 mrad/s = 1 rad/s
#define FIELD_NAV_BLEND_TURN                        0U                                  // 连续航点是否允许平移和航向同时闭环，1 开启，0 关闭；正式路线先完成旋转再直行
#define FIELD_NAV_POSITION_DEADBAND_MM              10.0f                               // 默认位置到达容差，单位 mm；航点 acceptance 可覆盖
#define FIELD_NAV_YAW_DEADBAND_DEG                  2.0f                                // 默认航向到达容差，单位 deg；作业停靠点可另设
#define FIELD_NAV_TRANSLATION_FULL_YAW_DEG          5.0f                                // 航向误差不大于此值时恢复全部平移输出，单位 deg
#define FIELD_NAV_TRANSLATION_STOP_YAW_DEG          30.0f                               // 远距离停靠接近时停止平移的航向误差，单位 deg
#define FIELD_NAV_TURN_HOLD_MAX_POSITION_MM         120.0f                              // 近距离旋转时保留低速位置保持的距离范围，单位 mm
#define FIELD_NAV_TURN_HOLD_MAX_MM_S                20.0f                               // 近距离大航向误差时合成平移速度上限，单位 mm/s
#define FIELD_NAV_POSE_INVALID_GRACE_CYCLES         20U                                 // 允许连续定位无效的导航周期数，单位 次；期间仍下发停车
#define FIELD_NAV_SETTLE_CYCLES                     8U                                  // 停靠到达所需连续稳定的定位样本数，单位 次
#define FIELD_NAV_DOCK_POSITION_KP                   5.00f                               // 扫码预测停车末段反馈增益，单位 (mm/s)/mm；向容差带内部收敛，保留实测速度制动
#define FIELD_NAV_DOCK_BRAKE_LOOKAHEAD_MS            500U                                // 扫码精确停车的实测速度前瞻，单位 ms；覆盖底盘减速滞后，需按载荷实测校准
#define FIELD_NAV_DOCK_VELOCITY_FILTER_MS             60U                                // 位移差分速度一阶滤波时间，单位 ms；只使用不同定位样本
#define FIELD_NAV_DOCK_SETTLE_SPEED_MM_S              30.0f                              // 扫码停车完成前的估算平移速度上限，单位 mm/s；不是独立轮速传感器
#define FIELD_NAV_DOCK_SETTLE_DELTA_MM               1.0f                                // 速度规划停车连续样本的最大定位增量，单位 mm；超过则继续停车确认，不是轮速反馈
#define FIELD_NAV_NEAR_TARGET_DISTANCE_MM           150.0f                              // 进入停靠末段限速区的目标距离，单位 mm；避免在比例减速段产生速度跳变
#define FIELD_NAV_NEAR_TARGET_MAX_LINEAR_MM_S       160.0f                              // 停靠减速区内的合成平移限速，单位 mm/s
#define FIELD_NAV_POINT_TEST_SPEED_SCALE            0.35f                               // 点位测试专用底盘平移速度倍率，无量纲；仅 G/AREA GO 与方形测试使用，正式路线不受影响

/*============================== 正式路线直线前瞻和可选速度规划 ==============================*/
#ifndef FIELD_NAV_ROUTE_PROFILE_ENABLE
#define FIELD_NAV_ROUTE_PROFILE_ENABLE              0U                                  // 正式路线平移控制选择，0 原比例/巡航，1 制动包络与软件斜坡；两者均保留几何和转向交接
#endif
#define FIELD_NAV_ROUTE_ACCEL_MM_S2                 1200.0f                             // 正式路线平移指令加速度上限，单位 mm/s²；初始值需按载物实车校准
#define FIELD_NAV_ROUTE_DECEL_MM_S2                 400.0f                              // 正式路线共用制动距离预算，单位 mm/s²；保守初值，需满载标定，非电机加速度编码
#define FIELD_NAV_ROUTE_BRAKE_RESPONSE_MS           120U                                // 正式路线制动响应预留时间，单位 ms；覆盖通信/调度/驱动延迟，非停车完成反馈
#define FIELD_NAV_ROUTE_JOIN_ANGLE_DEG              1.0f                                // 允许前瞻贯通的相邻直线最大夹角，单位 deg；折线仍按原路线逐点经过
#define FIELD_NAV_ROUTE_JOIN_YAW_DEG                0.1f                                // 允许前瞻贯通的航点航向差上限，单位 deg；改变车头方向时终止前瞻
#define FIELD_NAV_ROUTE_CROSS_TRACK_MM              50.0f                               // 正式路线允许前瞻/保速的横向偏差上限，单位 mm；还须不超过当前航点容差

/*============================== 连续圆角共享控制：保留扫码稳定基线与实体保护 ==============================*/
#define FIELD_NAV_QR_PIVOT_ENABLE                 1U         // 接收通用连续圆角路线；0时拒绝，不降级为普通直线
#define FIELD_NAV_QR_PIVOT_RADIUS_MM              240.0f     // 北向转东向圆角半径，单位mm；较280后移入口40mm并增加名义实体间距，上位机同步
#define FIELD_NAV_QR_PIVOT_LANE_SHIFT_MM          40.0f      // 接近线向东移到通道中部的距离，单位mm；相对扫码点X
#define FIELD_NAV_QR_PIVOT_ROW_SHIFT_MM           45.0f      // 圆角出口相对原东向通道线向北偏移，单位mm；与上位机一致
#define FIELD_NAV_QR_PIVOT_ENTRY_MM_S             330.0f     // 连续进弯及弯中速度，单位mm/s；按实体保护实车日志从384回调到原稳定值
#define FIELD_NAV_QR_PIVOT_EXIT_MM_S              400.0f     // 出弯交接速度，单位mm/s；保留400以控制横移滞后时的出口纠偏距离
#define FIELD_NAV_CORNER_APPROACH_DECEL_MM_S2     400.0f     // 圆角前直线制动预算，单位mm/s²；从1800回调，覆盖实车制动滞后
#define FIELD_NAV_CORNER_APPROACH_MAX_MM_S        FIELD_NAV_CRUISE_LINEAR_MM_S // 圆角接近恢复普通巡航上限，单位mm/s；只按剩余距离制动至330，不整段压到600
#define FIELD_NAV_CORNER_YAW_SLOW_DEG             10.0f      // 车头滞后路径切线开始降平移的误差，单位deg；不改变角速度与硬保护
#define FIELD_NAV_CORNER_YAW_MIN_SCALE            0.20f      // 航向明显滞后时的最低切向速度倍率，无量纲；保留移动并优先收敛车头
#define FIELD_NAV_CORNER_MERGE_ANGLE_DEG           6.0f      // 圆角后合流点与下一直线允许连续交接的最大夹角，单位 deg；仅显式圆角后的短合流
#define FIELD_NAV_CORNER_EXIT_MIN_MM_S            160.0f     // 出口尚未对准时的最低前进速度，单位mm/s；随航向/角速度收敛恢复EXIT速度
#define FIELD_NAV_ENTRY_ROTATE_SPEED_MM_S         220.0f     // 作业入口移动旋转平移速度上限，单位mm/s；另受转角、长度与角速度限制
#define FIELD_NAV_ENTRY_ROTATE_MIN_MM_S           40.0f      // 作业入口旋转尚未收敛时的移动下限，单位mm/s；不提前授予区域控制权
#define FIELD_NAV_ENTRY_ROTATE_MIN_LENGTH_MM      120.0f     // 允许下发的入口移动旋转最短距离，单位mm；与上位机一致，短段按旋转预算降低平移
#define FIELD_NAV_ENTRY_ROTATE_MAX_LENGTH_MM      500.0f     // 允许下发的入口移动旋转最长距离，单位mm；不扩展到整条走廊
#define FIELD_NAV_ENTRY_ROTATE_EXIT_MM             25.0f     // 入口旋转终点允许移动收敛的最大前移量，单位mm；上位机扫掠同步检查
#define FIELD_NAV_ENTRY_ROTATE_SLOW_RANGE_MM       60.0f     // 入口旋转末端平移收敛范围，单位mm；在此范围内连续减速
#define FIELD_NAV_ENTRY_ROTATE_POSITION_KP         2.0f      // 入口末段平移收敛增益，单位(mm/s)/mm；低于MIN速度时仍保留移动
#define FIELD_NAV_ENTRY_ROTATE_MIN_SCALE           0.25f     // 入口航向滞后时的最低平移倍率，无量纲；不绕过45度严重偏差保护
#define FIELD_NAV_ENTRY_ROTATE_PEAK_FACTOR         1.5f      // 三次平滑航向的最大导数，无量纲；旋转预算按此限速，协议几何不变
/* 圆角接近线交接：先收敛实际横偏/航向，再推进；不改变实体保护。 */
#define FIELD_NAV_CORNER_CORRECT_MAX_MM          14.0f      // 直线尚有收敛距离时允许移动纠偏的横偏上限，单位mm；规划同步覆盖
#define FIELD_NAV_CORNER_CORRECT_RESERVE_MM      40.0f      // 移动纠偏制动预算在圆弧切换前保留的直线距离，单位mm
#define FIELD_NAV_CORNER_ALIGN_ENTER_MM            10.0f    // 接近线横偏超过此值先低速纠偏，单位 mm；与上位机接近扫掠余量同步
#define FIELD_NAV_CORNER_ALIGN_EXIT_MM              8.0f    // 纠偏恢复前进的横偏阈值，单位 mm；回差避免边缘反复切换
#define FIELD_NAV_CORNER_ALIGN_YAW_DEG              2.0f    // 接近线恢复前进的航向误差阈值，单位 deg；上位机同步
#define FIELD_NAV_CORNER_ALIGN_MAX_MM_S           100.0f    // 接近线纠偏平移限速，单位 mm/s
#define FIELD_NAV_CORNER_ALIGN_SETTLE_MS           60U      // 纠偏到位后新鲜定位的稳定窗口，单位 ms；不是固定延时
#define FIELD_NAV_CORNER_ALIGN_DELTA_MM             1.5f    // 稳定窗口每个定位样本的最大平移增量，单位 mm
#define FIELD_NAV_QR_PIVOT_MAX_MRAD_S             1600.0f    // 连续圆角基础角速度上限，单位 mrad/s；中心大半径圆角沿用此限制
#define FIELD_NAV_CORNER_SMALL_MAX_MRAD_S         1800.0f    // 小半径圆角角速度上限，单位 mrad/s；仅曲率所需转速超出基础上限时使用，保留滞后降速和实体保护
#define FIELD_NAV_QR_PIVOT_ANG_ACCEL_MRAD_S2      5000.0f    // 连续角速度指令变化上限，单位mrad/s²；非驱动加速度编码
#define FIELD_NAV_QR_PIVOT_TRACK_KP               2.5f       // 圆角径向纠偏增益，单位(mm/s)/mm；不按实测转速推迟平移
#define FIELD_NAV_QR_PIVOT_TRACK_ERROR_MM         25.0f      // 软跟踪偏差，单位mm；超过先减速纠回，不立即故障
#define FIELD_NAV_QR_PIVOT_HARD_ERROR_MM          90.0f      // 脱轨硬上限，单位mm；实体禁行保护会更早限制危险方向
#define FIELD_NAV_QR_PIVOT_MIN_SPEED_SCALE        0.60f      // 软超差后的最低前进比例，无量纲；保持低速纠偏
#define FIELD_NAV_RAW_CORNER_PRESTEER_MS          650U       // 右下角进入原料通道的转向准备时间，单位 ms；其他圆角不变
#define FIELD_NAV_RAW_CORNER_PRESTEER_MAX_MM      140.0f      // 右下角提前建立转向的距离上限，单位 mm；规划扫掠同步
#define FIELD_NAV_RAW_CORNER_PRESTEER_YAW_DEG       8.0f      // 右下角切点前预转车头角度上限，单位 deg；规划同步
#define FIELD_NAV_CORNER_PRESTEER_YAW_DEG           4.0f      // 切点前预转航向上限，单位 deg；上位机同步检查
#define FIELD_NAV_CORNER_PRESTEER_MAX_MM          80.0f      // 入弯角速度建立的最远准备距离，单位 mm；上位机核对这段的预转车身扫掠
#define FIELD_NAV_QR_PIVOT_ENTRY_LEAD_MM          18.0f      // 圆弧平移切换提前距离，单位 mm；车头预转准备另由 PRESTEER 参数限制
#define FIELD_NAV_QR_PIVOT_RESPONSE_MS            120U       // 驱动响应前瞻时间，单位ms；用于航向预测制动，起转距离另受ENTRY_LEAD_MM封顶
#define FIELD_NAV_QR_PIVOT_YAW_ENVELOPE_DEG       10.0f      // 切向航向前瞻上限，单位deg；上位机新通行弯同步检查前瞻姿态
#define FIELD_NAV_QR_PIVOT_HARD_YAW_DEG           45.0f      // 路径切向航向偏差硬上限，单位deg；实体保护仍按实际航向检查
#define FIELD_NAV_QR_PIVOT_EXIT_YAW_DEG           5.0f       // 出弯交接航向误差，单位deg；接回普通航向闭环
#define FIELD_NAV_QR_PIVOT_EXIT_RATE_DEG_S        25.0f      // 出弯允许的实测角速度，单位deg/s；无需等待原地稳定窗口
#define FIELD_NAV_QR_PIVOT_EXIT_BLEND_DEG         20.0f      // 弯末角速度前馈渐退范围，单位deg
#define FIELD_NAV_QR_PIVOT_EXIT_LIMIT_MM          300.0f     // 圆角出口沿出弯方向允许前移，单位mm；给运动中航向收敛留空间，上位机同步
#define FIELD_NAV_QR_PIVOT_BODY_MARGIN_MM         5.0f       // 当前实体矩形到实际禁行区附加保护，单位mm；允许进入旧30mm余量
#define FIELD_NAV_RAW_SWEEP_STEP_MM                 5.0f    // 直行制动扫掠步长，单位 mm；加入半步余量
#define FIELD_NAV_RAW_TURNTABLE_X_MM             2470.0f    // 原料转盘圆心地图X，单位 mm；上位机地图同步
#define FIELD_NAV_RAW_TURNTABLE_Y_MM             1200.0f    // 原料转盘圆心地图Y，单位 mm
#define FIELD_NAV_RAW_TURNTABLE_RADIUS_MM         150.0f    // 原料转盘实际半径，单位 mm；导航整段检查车身及停车余量
#define FIELD_NAV_QR_PIVOT_FIELD_SIZE_MM          2400.0f    // 实体场地边长，单位mm；与默认地图同步，用于全部圆角实体保护
#define FIELD_NAV_QR_PIVOT_BLOCK_NEAR_MM          550.0f     // 四块实际禁行方块外侧下界，单位mm；与上位机地图一致
#define FIELD_NAV_QR_PIVOT_BLOCK_INNER_LOW_MM     1000.0f    // 中心通道左/下实际禁行边，单位mm；与上位机地图一致
#define FIELD_NAV_QR_PIVOT_BLOCK_INNER_HIGH_MM    1400.0f    // 中心通道右/上实际禁行边，单位mm；与上位机地图一致
#define FIELD_NAV_QR_PIVOT_BLOCK_FAR_MM           1850.0f    // 四块实际禁行方块外侧上界，单位mm；与上位机地图一致

/*============================== 正式路线保留横移的稳定控制 ==============================*/
#define FIELD_NAV_ROUTE_LATERAL_RATIO            0.707f     // 侧向主导平移的停车/限速门槛，约sin45°；前向主导斜线不受横移包络限制
#define FIELD_NAV_ROUTE_LATERAL_MAX_MM_S          220.0f     // 正式路线保留横移的车体侧向速度上限，单位mm/s；前向巡航和连续旋转另按原参数
#define FIELD_NAV_ROUTE_LATERAL_POSITION_KP          8.0f     // 横移末段预测位置增益，单位(mm/s)/mm；避免普通低增益长时间爬行
#define FIELD_NAV_ROUTE_LATERAL_LOOKAHEAD_MS         500U      // 横移实测位移速度前瞻，单位ms；同时保留制动距离和停车确认
#define FIELD_NAV_ROUTE_LATERAL_ACCEL_MM_S2       400.0f     // 横移起步和同向再加速上限，单位mm/s²；默认比例模式也生效
#define FIELD_NAV_ROUTE_LATERAL_DECEL_MM_S2       400.0f     // 横移制动距离预算，单位mm/s²；仍保留120ms响应与业务停车条件
#define FIELD_NAV_ROUTE_LATERAL_SETTLE_MS         200U       // 横移零速指令后连续新鲜定位保持到位的最短时间，单位ms；不是底盘零速反馈
#define FIELD_NAV_ROUTE_LATERAL_ACCEPTANCE_MM     10U        // 横移停车位置容差上限，单位mm；旧路线宽松经过点也不得提前放行

/*============================== TEB 轨迹流：默认关闭 ==============================*/
#ifndef FIELD_NAV_TEB_STREAM_ENABLE
#define FIELD_NAV_TEB_STREAM_ENABLE                 0U                                  // 上位机 TEB 轨迹流开关，0 使用原路线，1 启用轨迹缓存跟踪
#endif
#define FIELD_NAV_TEB_SAMPLE_PERIOD_MS              20U                                 // TEB 轨迹采样周期，单位 ms；应与导航外环周期一致
#define FIELD_NAV_TEB_HORIZON_MS                    1000U                               // 下位机预期轨迹时域，单位 ms；用于缓存和欠载保护
#define FIELD_NAV_TEB_WATCHDOG_MS                   150U                                // 轨迹连续无新鲜样本的停车阈值，单位 ms；超过后进入故障
#define FIELD_NAV_TEB_BUFFER_CAPACITY               64U                                 // 轨迹样本静态缓存容量，单位 sample；不使用动态内存
#define FIELD_NAV_TEB_MAX_LINEAR_MM_S               1900.0f                             // 轨迹跟踪平移速度上限，单位 mm/s；不超过底盘导航限速
#define FIELD_NAV_TEB_MAX_YAW_MRAD_S                1200.0f                             // 轨迹跟踪角速度上限，单位 mrad/s；下位机最终限幅
#define FIELD_NAV_TEB_TRACK_POSITION_KP             0.45f                               // 轨迹位置误差补偿增益，单位 (mm/s)/mm；用于抑制定位偏差
#define FIELD_NAV_TEB_TRACK_YAW_KP                  18.0f                               // 轨迹航向误差补偿增益，单位 (mrad/s)/deg；用于连续转弯
#define FIELD_NAV_TEB_TRACK_YAW_KD                  3.0f                                // 轨迹航向角速度阻尼增益，单位 (mrad/s)/(deg/s)

#define FIELD_NAV_TURN_POSITION_MIN_WAIT_MS         100U                                // CW/CCW 旋转后的最短等待时间，单位 ms；等待位置动作完成
#define FIELD_NAV_TURN_POSITION_WAIT_PER_DEG_MS     4U                                  // CW/CCW 旋转完成预估等待，单位 ms/deg；用于非阻塞等待
#define FIELD_NAV_TURN_POSITION_SETTLE_MS           20U                                 // 位置旋转后的机械稳定时间，单位 ms
#define FIELD_NAV_TURN_POSITION_RECHECK_MS         80U                                  // 位置旋转未完成时的非阻塞复查间隔，单位 ms
#define FIELD_NAV_TURN_POSITION_MAX_WAIT_MS        2600U                                // 位置旋转基础等待预算，单位 ms；大转角再按MIN_RATE扩展，总目标超时仍有效
#define FIELD_NAV_TURN_POSITION_MIN_RATE_DEG_S     60.0f                                // 大角度位置转向预算采用的最低有效转速，单位deg/s；仅延长大转角等待，90度仍至少沿用2600ms，不改变旋转速度
#define FIELD_NAV_TURN_VERIFY_TOLERANCE_DEG         2.0f                                // 位置旋转完成后的最终航向容差，单位 deg；超出后进入低速 IMU 微调
#define FIELD_NAV_TURN_TRIM_START_DEG              9.0f                                 // CW/CCW 动作结束后进入低速 IMU 微调的最大剩余误差，单位 deg
#define FIELD_NAV_TURN_TRIM_KP_MRAD_S              24.0f                                // 原地旋转末端微调比例增益，单位 (mrad/s)/deg
#define FIELD_NAV_TURN_TRIM_MAX_MRAD_S             300.0f                               // 原地旋转末端微调角速度上限，单位 mrad/s
#define FIELD_NAV_TURN_TRIM_SETTLE_CYCLES          3U                                   // 末端微调完成所需连续稳定样本数，单位 次

/*============================== 串口 test 方形导航：仅用于调试 ==============================*/
#define FIELD_NAV_SQUARE_SIDE_1_MM                  1000.0f                             // 第一组方形测试边长，单位 mm
#define FIELD_NAV_SQUARE_SIDE_2_MM                  1900.0f                             // 第二组方形测试边长，单位 mm
#define FIELD_NAV_SQUARE_SEGMENT_COUNT              4U                                  // 每组方形测试路线段数，固定为 4 段
#define FIELD_NAV_SQUARE_CORNER_SWITCH_DISTANCE_MM  50.0f                               // 方形中间角点提前切换的距离，单位 mm
#define FIELD_NAV_SQUARE_LONG_SIDE_SPEED_SCALE      1.0f                                // 第二组方形测试相对点位测试速度倍率，无量纲；当前 1 表示不额外降速

/*============================== 任务路线作业停靠航向 ==============================*/
#define MISSION_ROUTE_DOCK_YAW_TOLERANCE_DEG        3.0f                                // STOP_ACTION 且非原地旋转航点的终点航向容差，单位 deg

/*============================== 正式路线通行圆角几何边界 ==============================*/
#define FIELD_NAV_CORNER_MIN_RADIUS_MM          120.0f   // 可接收最小圆角半径，单位mm；小半径按角速度上限降低切向速度
#define FIELD_NAV_CORNER_MAX_RADIUS_MM          240.0f   // 可接收最大圆角半径，单位mm；上位机先尝试已验证的240mm
#define FIELD_NAV_CORNER_MIN_APPROACH_MM        60.0f    // 名义入口前的最小直行余长，单位mm；防止开始目标即越过起转区
#define FIELD_NAV_CORNER_HANDOFF_RESERVE_MM     100.0f   // 300mm出口修正后至下一点的余长，单位mm；防止经过点容差跳过交接
#define FIELD_NAV_CORNER_STORAGE_X_MIN_MM       910.0f   // 暂存实体长条左边界，单位mm；与地图固定禁行区同步
#define FIELD_NAV_CORNER_STORAGE_X_MAX_MM       1490.0f  // 暂存实体长条右边界，单位mm；圆角实体保护使用
#define FIELD_NAV_CORNER_STORAGE_Y_MIN_MM       2250.0f  // 暂存实体长条下边界，单位mm；上边界为场地边界

#endif /* CAR_NAVIGATION_CONFIG_H */
