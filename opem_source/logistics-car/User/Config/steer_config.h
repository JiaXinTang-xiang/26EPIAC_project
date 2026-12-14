#ifndef CAR_STEER_CONFIG_H
#define CAR_STEER_CONFIG_H

/*============================== 夹爪开度：TIM1 PWM 比较值 ==============================*/
#define CLAW_FULL_OPEN_PWM   1700U                                                      // 夹爪完全张开比较值，识别时避让摄像头，单位 timer count
#define CLAW_WORK_OPEN_PWM   1200U                                                      // 夹爪工作张开比较值，抓取预张开和释放使用，单位 timer count
#define CLAW_CLOSE_PWM       500U                                                       // 夹爪闭合比较值，用于夹紧物块，单位 timer count
#define CLAW_OPEN_PWM        CLAW_FULL_OPEN_PWM                                         // 旧完全张开名称，直接引用 CLAW_FULL_OPEN_PWM
#define CLAW_HALF_CLOSE_PWM  CLAW_WORK_OPEN_PWM                                         // 旧工作开度名称，直接引用 CLAW_WORK_OPEN_PWM

/*============================== 自身转盘和补光灯 PWM 比较值 ==============================*/
#define TURNTABLE_ONE        1080U                                                      // 自身转盘位置 1 的 PWM 比较值，单位 timer count
#define TURNTABLE_TWO        1780U                                                      // 自身转盘位置 2 的 PWM 比较值，单位 timer count
#define TURNTABLE_THREE      750U                                                       // 自身转盘位置 3 的 PWM 比较值，单位 timer count
#define LIGHT_ON             10000U                                                     // 补光灯全亮比较值，TIM2 ARR=9999 时持续高电平
#define LIGHT_CLOSE          0U                                                         // 补光灯关闭比较值，输出低电平

#endif /* CAR_STEER_CONFIG_H */
