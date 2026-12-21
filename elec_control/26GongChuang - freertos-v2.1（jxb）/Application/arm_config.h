#ifndef ARM_CONFIG_H
#define ARM_CONFIG_H

/* 机械臂统一参数：修改后重新编译、烧录才生效，不会自动改写驱动器Flash。
 * 本次集中参数沿用现有数值，不重新标定，不改变控制流程。
 * 1号升降：最高点为零；2号伸缩：完全缩回为零。
 * 驱动器位置计数向下/向外为负；毫米任务接口向下/向外为正。
 * 3号云台任务接口顺时针为正，单位为度；速度为度/秒，不能填转/分。
 */

/* 一、1/2号上电回零：先升降到顶，再伸缩缩回；3号独立启动。
 * 方向0是已实测的驱动器方向编码，不表示通用的顺时针方向。
 * CURRENT是本项目找零用的电流阈值；TORQUE是驱动器转矩限制对应的电流值。
 * 两者用途不同，200mA不是普通任务运动中一律禁止超过的电流。
 */
#define ARM_HOME1_DIRECTION 0U
#define ARM_HOME2_DIRECTION 0U
#define ARM_HOME1_SPEED_RPM 500U             /* 升降回零速度，转/分。 */
#define ARM_HOME2_SPEED_RPM 100U             /* 伸缩回零速度，转/分。 */
#define ARM_HOME1_CURRENT_MA 200U            /* 升降找零阈值，毫安。 */
#define ARM_HOME2_CURRENT_MA 200U            /* 伸缩找零阈值，毫安。 */
#define ARM_HOME1_TORQUE_MA 300U             /* 升降转矩限制电流，毫安。 */
#define ARM_HOME2_TORQUE_MA 600U             /* 伸缩转矩限制电流，毫安。 */
#define ARM_HOME_DRIVER_TIMEOUT_MS 99000U   /* 下发驱动器的回零超时，99秒。 */
#define ARM_HOME_TIMEOUT_MS 100000U          /* 主控回零运动截止，100秒。 */
#define ARM_HOME_READY_TIMEOUT_MS 10000U    /* 等待本次新反馈，最多10秒。 */
#define ARM_HOME_HOLD_TOLERANCE_COUNTS 64U  /* 停稳保持允许的位置计数误差。 */
#define ARM_ZERO_CONFIRM_TOLERANCE_COUNTS 64 /* 清零ACK之后新位置允许的±计数。 */
#define ARM_ZERO_STOP_STABLE_MS 100U         /* 发送清零前连续停稳观察时间。 */
#define ARM_ZERO_FEEDBACK_FRESH_MS 60U       /* 清零前速度/位置反馈最大年龄。 */

/* 二、1/2号位置边界和任务超时。
 * 下限是负计数；LEFT为零点一侧的+10计数余量，不是新增的机械行程。
 * 软件边界必须与机械结构、驱动器已有边界一致，修改数值不会自动重写驱动器限位。
 */
#define STEP_MOTOR_LEFT_LIMIT_COUNTS 10
#define STEP_MOTOR1_RIGHT_LIMIT_COUNTS (-2200000)
#define STEP_MOTOR2_RIGHT_LIMIT_COUNTS (-90000)
#define ARM_LIFT_POSITION_ACCELERATION 3U  /* 1号普通位置运动的加减速档位，范围0~200。值越大越快，0为直接启动。 */
#define ARM_MOTION_HANDOFF_TIMEOUT_MS 1000U /* 回零后新反馈交接上限。 */
#define ARM_MOTION_TIMEOUT_MS 99000U         /* 每段毫米运动最长99秒。 */
#define ARM_MOTION_NO_PROGRESS_MS 600U       /* 运动600毫秒无位置进展则退出。 */
#define ARM_MOTION_SETTLE_TIMEOUT_MS 600U    /* 新动作发出前，等待两轴零转速反馈的上限。 */
#define ARM_MOTION_ARRIVAL_COUNTS 64         /* 毫米运动到位允许误差，位置计数。 */
#define ARM_EXTEND_RETRACT_TOLERANCE_COUNTS 450 /* 2号回缩到0时，允许向外残差约1毫米（450/50000×111）。 */

/* 三、低位防碰撞，全部是驱动器位置计数，保留当前工程实际设置。
 * 升降位置<=ENTER时，伸缩位置必须<=EXTEND，即至少伸出所需距离。
 * 升降位置必须严格>RELEASE才能允许缩回。当前ENTER与RELEASE相同。
 * 若以后设置迟滞，RELEASE应比ENTER更接近零，例如-1800000>-1850000。
 * TARGET额外多伸出一个到位容差，防止停在容差边缘却不足避让量。
 */
#define ARM_CLEARANCE_SPEED_RPM 300U
#define ARM_CLEARANCE_ENTER_COUNTS (-1900000)
#define ARM_CLEARANCE_RELEASE_COUNTS (-1900000)
#define ARM_CLEARANCE_EXTEND_COUNTS (-12000)
#define ARM_CLEARANCE_TARGET_COUNTS (ARM_CLEARANCE_EXTEND_COUNTS - ARM_MOTION_ARRIVAL_COUNTS)

/* 四、毫米换算，每项为{位置负计数的绝对值, 从零点量起的毫米数}。
 * 1号电机直连丝杆，每转51200个位置计数，丝杆每转移动4毫米。
 * 用已验证的下限计数推导毫米上限，修改导程会同时更新正反向换算。
 */
#define ARM_LIFT_SCREW_LEAD_MM 4.0f
#define ARM_LIFT_COUNTS_PER_REV 51200U
#define ARM_LIFT_MAX_DOWN_MM \
    (-(float)STEP_MOTOR1_RIGHT_LIMIT_COUNTS * ARM_LIFT_SCREW_LEAD_MM / ARM_LIFT_COUNTS_PER_REV)

#define ARM_LIFT_DISTANCE_POINTS \
    {0U, 0.0f}, \
    {(uint32_t)(-STEP_MOTOR1_RIGHT_LIMIT_COUNTS), ARM_LIFT_MAX_DOWN_MM}

/* 2号同步带按实测点分段插值，70000至90000计数沿最后一段斜率外推，205毫米待实测确认，任务上限200毫米，预留约5毫米。 */
#define ARM_EXTEND_MAX_OUT_MM 200.0f
#define ARM_EXTEND_DISTANCE_POINTS \
    {0U, 0.0f}, \
    {50000U, 111.0f}, \
    {70000U, 158.0f}, \
    {90000U, 205.0f}

/* 五、3号云台启动和运动边界。
 * AUTO_HOME=1：使用驱动器已保存的零点回零，不把每次当前位置重新设为零。
 * WAIT_ARM_HOME=0：不等1/2号；=1：等1/2号都成功后才启动。
 * HOME_SPEED同时用于回零和随后的初始角度定位。INITIAL_ANGLE=+45为顺时针45度。
 * SPEED_LIMIT是接口允许的最高速度；MAX_TARGET是绝对任务角度的±边界。
 */
#ifndef GIMBAL_CONTROL_ENABLE
#define GIMBAL_CONTROL_ENABLE 1
#endif
#ifndef GIMBAL_AUTO_HOME_ENABLE
#define GIMBAL_AUTO_HOME_ENABLE 1U
#endif
#ifndef GIMBAL_WAIT_ARM_HOME_ENABLE
#define GIMBAL_WAIT_ARM_HOME_ENABLE 0U
#endif
#define GIMBAL_HOME_SPEED_DEG_S 100.0f
#define GIMBAL_INITIAL_ANGLE_DEG 45.0f
#define GIMBAL_SPEED_LIMIT_DEG_S 100.0f
#define GIMBAL_MAX_TARGET_DEG 180.0f
#define GIMBAL_ARRIVAL_TOLERANCE_DEG 0.2f     /* 角度在此范围且速度足够低，才累计到位时间。 */
#define GIMBAL_POSITION_MARGIN_DEG 2.0f      /* 运动包络余量；保持时偏离超过此值退出。 */
#define GIMBAL_STOP_SPEED_DEG_S 2.0f         /* 到位判断使用的速度上限。 */
#define GIMBAL_MOTION_TIMEOUT_MS 60000U      /* 单段运动总截止；正常保持不受此限制。 */
#define GIMBAL_HOME_READY_TIMEOUT_MS 10000U  /* 3号等待自身通信就绪，最多10秒。 */

/* 工位目标为相对标定零点的绝对角度，首站从+45度逆时针转135度到-90度。 */
#define GIMBAL_PREGRASP_ANGLE_DEG (-90.0f)
#define GIMBAL_PREGRASP_SPEED_DEG_S 100.0f   /* 到工位时的预抓取速度，度/秒。 */
#define GIMBAL_RETURN_SPEED_DEG_S 25.0f      /* 底盘抵达路线终点后，转回初始角的速度。 */

/* 六、3号CAN与主控断电失能。
 * 与1/2号共用CAN1；达妙使用标准帧，1/2号使用扩展帧，数值ID相同不代表同一报文。
 * 3号是机构编号，当前达妙CAN_ID为1，不能据机构编号直接改成3。
 * COMMAND_TIMEOUT=500毫秒：主控停止发控制命令后，驱动器超时退出使能。
 * TIMEOUT寄存器以50微秒计数，500毫秒=10000计数，不要把500直接当寄存器值。
 * 此参数每次使能前临时配置并核对读回，不保存整机参数到Flash。
 */
#ifndef GIMBAL_CAN_ID
#define GIMBAL_CAN_ID 1U
#endif
#ifndef GIMBAL_CAN_READ_BAUD
#define GIMBAL_CAN_READ_BAUD 0
#endif
#define GIMBAL_COMMAND_TIMEOUT_MS 500U
#define GIMBAL_COMMAND_TIMEOUT_COUNTS (GIMBAL_COMMAND_TIMEOUT_MS * 20U)
#define GIMBAL_CAN_QUERY_SLOT_MS 100U        /* 普通参数和反馈交替，每类约200毫秒。 */
#define GIMBAL_CAN_RESPONSE_TIMEOUT_MS 250U  /* 单次普通查询超时。 */
#define GIMBAL_CAN_STALE_MS 500U             /* 普通通信状态过期；运动另用300毫秒检查。 */

/* 原相对角度调试入口的默认值；正式上电流程不用此入口。 */
#define GIMBAL_MOTION_TRAVEL_DEG 5.0f
#define GIMBAL_MOTION_SPEED_DEG_S 100.0f

/* 七、两个180度位置舵机。
 * 夹爪：Servo4=PD15/TIM4_CH4；物料盘：Servo1=PD12/TIM4_CH1。
 * 角度是舵机指令角，不是传感器实测角度；持续PWM提供主动位置保持。
 * 物料盘HOME为舵机0度端点，相对任务范围仍为-180~0度。
 * 若改变盘初始角，必须重新检查全部目标是否仍在舵机0~180度物理范围内。
 */
#define CLAW_SERVO_CHANNEL 4U
#define TRAY_SERVO_CHANNEL 1U
#define CLAW_CLOSED_ANGLE_DEG 47U
#define CLAW_OPEN_ANGLE_DEG 100U
#define TRAY_HOME_SERVO_ANGLE_DEG 0
#define TRAY_STARTUP_SETTLE_MS 1000U   /* 物料盘上电转动的预留时间，单位毫秒；初始化与串口就绪等待共用。 */
#define TRAY_STARTUP_HOLD_MS 3000U    /* 给足归位时间后，在0度多停留的时间，单位毫秒。 */
#define TRAY_STARTUP_TARGET_DEG (-180) /* 物料盘的相对角度，映射到舵机180度。 */
#define TRAY_AFTER_PLACE_WAIT_MS 500U  /* 转盘换位后预留的转动时间，单位毫秒。 */

/* 抓放预设。伸出和下降距离填正毫米数，零表示回零位置。-1.0表示待标定。
 * 上位机发送带坐标的指令时使用当次坐标。 */
#define ARM_PICK_PLACE_OBSERVE_OUT_MM 32.0f  /* 观测位，2号从全缩回处向外伸出的距离。 */
#define ARM_PICK_PLACE_OBSERVE_DOWN_MM 20.0f /* 观测位，1号从最高点向下的距离。 */
#define ARM_PICK_PLACE_PICK_DOWN_MM 70.0f   /* 抓取高度，1号从最高点向下的总距离。 */
#define ARM_PICK_PLACE_PLACE_ANGLE_DEG -178.0f    /* 放置方向，云台相对标定零点的绝对角度，顺时针为正。 */
#define ARM_PICK_PLACE_PLACE_OUT_MM 12.0f   /* 放置位，2号从全缩回处向外伸出的距离。 */
#define ARM_PICK_PLACE_PLACE_DOWN_MM 50.0f  /* 放置高度，1号从最高点向下的总距离。 */

/* 运动速度和等待时间。夹爪两次动作各用这段时间等待。 */
#define ARM_PICK_PLACE_LIFT_RPM 2500U       /* 1号上升速度，转/分。 */
#define ARM_PICK_PLACE_DESCENT_RPM 2500U    /* 1号下降速度，转/分。用于观测、抓取和放置。 */
#define ARM_PICK_PLACE_EXTEND_RPM 350U     /* 2号伸缩速度，转/分。 */
#define ARM_PICK_PLACE_GIMBAL_DEG_S 100.0f  /* 抓放过程中的云台转速，度/秒。 */
#define ARM_PICK_PLACE_CLAW_WAIT_MS 500U       /* 联动模式的夹爪动作预留时间。 */
#define ARM_PICK_PLACE_KEY2_CLAW_WAIT_MS 400U  /* 连续抓放时的夹爪动作预留时间。 */
#define ARM_PICK_PLACE_KEY2_OVERLAP_DEG 5.0f   /* 云台剩余角度在此范围内时，普通高度可提前伸出和下降。0关闭。 */

/* 正式固件用0，由串口屏启动底盘与机械臂联动。1仅用于机械臂KEY2连续抓放单测。 */
#ifndef ARM_PICK_PLACE_KEY2_MODE
#define ARM_PICK_PLACE_KEY2_MODE 0U
#endif
#define ARM_PICK_PLACE_KEY2_ANGLE_DEG (GIMBAL_INITIAL_ANGLE_DEG - 135.0f)

/* 1：Qt 直接启动台架；0：恢复原整车/KEY2 入口。 */
#ifndef ARM_QT_BENCH_MODE
#define ARM_QT_BENCH_MODE 1U
#endif
#if ARM_QT_BENCH_MODE && ARM_PICK_PLACE_KEY2_MODE
#error ARM_QT_BENCH_MODE and ARM_PICK_PLACE_KEY2_MODE cannot both be enabled
#endif

/* 台架。XY 在观察高度跟随，确认抓取后保持 XY，再执行 Z 动作。 */
#define ARM_BENCH_OUT_MM 40.0f  /* 抓取台架观察位伸出量，mm。 */
#define ARM_BENCH_DOWN_MM 0.0f   /* 抓取台架观察位保持在回零最高点。 */
#define ARM_BENCH_OBSERVE_ANGLE_DEG ARM_PICK_PLACE_KEY2_ANGLE_DEG /* 相对标定零点的绝对角度。 */
#define ARM_BENCH_OBSERVE_SPEED_DEG_S ARM_PICK_PLACE_GIMBAL_DEG_S
#define ARM_BENCH_LIFT_RPM 500U
#define ARM_BENCH_EXTEND_RPM 300U
#define ARM_BENCH_OVERLAP_FINAL_DEG 5.0f /* 转向接近目标时提前完成剩余伸出。 */
#define ARM_BENCH_OVERLAP_LARGE_TURN_DEG 60.0f /* 大转角过半后允许短伸。 */
#define ARM_BENCH_OVERLAP_EARLY_OUT_MM 16.0f /* 转到一半时的试车伸出量，0 关闭短伸。 */
#define ARM_BENCH_YAW_DEG_S 30.0f
#define ARM_BENCH_YAW_ARRIVAL_TOLERANCE_DEG 0.20f /* 仅用于视觉跟随的云台停稳判定。 */
#define ARM_BENCH_FEEDBACK_SLOT_MS 10U /* 4项轮询，跟随中每项约40ms。 */

/* 矫正图du向右、dv向下。两行分别投影到云台角和伸缩方向。
 * 这是随相机安装调整的台架初值，先单轴确认方向。正输出为顺时针、向外。 */
#define ARM_BENCH_YAW_U 1.0f
#define ARM_BENCH_YAW_V 0.0f
#define ARM_BENCH_OUT_U 0.0f
#define ARM_BENCH_OUT_V (-1.0f) /* 台架实测，图像向下的偏差对应向内修正。 */
#define ARM_BENCH_YAW_KP 0.070f    /* 度 / px */
#define ARM_BENCH_YAW_KI 0.0f
#define ARM_BENCH_YAW_KD 0.0f
#define ARM_BENCH_OUT_KP 0.400f    /* mm / px */
#define ARM_BENCH_OUT_KI 0.0f
#define ARM_BENCH_OUT_KD 0.0f
#define ARM_BENCH_YAW_I_MAX_DEG 0.3f
#define ARM_BENCH_OUT_I_MAX_MM 1.0f
#define ARM_BENCH_DEADBAND_PX 4.0f
#define ARM_BENCH_SAMPLE_MAX_AGE_MS 500U
#define ARM_BENCH_Z_HEARTBEAT_MS 650U
#define ARM_BENCH_Z_TIMEOUT_MS 8000U
#define ARM_BENCH_STILL_PX 2
#define ARM_BENCH_STILL_MS 250U
#define ARM_BENCH_PICK_WAIT_MS 5000U


/* 补光灯统一参数：Servo2（PD13）连接WS2812灯板DIN。
 * RGB和亮度采用0~255的整数，实际发送值为RGB分量乘亮度后除以255。
 * 默认沿用原F103工程的暖白补光，修改参数后重新编译烧录。
 */
#define ARM_FILL_LIGHT_LED_COUNT 45U    /* 灯珠数量，按实物填写；数量变化会影响DMA缓冲区大小。 */
#define ARM_FILL_LIGHT_RED 255U         /* 红色分量，0~255。 */
#define ARM_FILL_LIGHT_GREEN 175U       /* 绿色分量，0~255。 */
#define ARM_FILL_LIGHT_BLUE 50U         /* 蓝色分量，0~255；与红绿分量组合形成暖白色。 */
#define ARM_FILL_LIGHT_BRIGHTNESS 128U  /* 全局亮度，0为熄灯，128约50%，255为满亮度。 */
#define ARM_FILL_LIGHT_AUTO_ON 0U       /* 1为上电发送默认颜色；0为仅初始化，任务可调用开灯函数。 */

#endif /* ARM_CONFIG_H */
