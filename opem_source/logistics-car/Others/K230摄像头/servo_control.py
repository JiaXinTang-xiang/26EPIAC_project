"""K230 舵机单独控制程序（立创·庐山派）—— 不开摄像头，带插值缓动。

接线（庐山派 K230）：
  信号线 -> 排针丝印 12 号脚（= 芯片 GPIO47，复用为 PWM3）
  电源   -> 建议外接 5V 电源，负极与板子 GND 共地（舵机别从板子 5V 取电，
            堵转电流会拉低板子电压，导致摄像头等外设掉线）

插值缓动：
  输入目标角度后，舵机不会一步跳到目标，而是由后台线程按 SERVO_STEP_DEG
  每 SERVO_STEP_MS 一小步地逼近目标。电流变化平缓，不会冲击 5V 电源，
  同一电源轨上的摄像头（QR 识别等）就不会因电压抖动掉线。

用法：CanMV IDE 直接运行。上电先转到初始角，终端输入 0~180 的整数并
      回车，舵机缓慢转到该角度；输入 q 或 quit 退出。角度自动限幅。
"""
import time

try:
    import _thread as thread
except ImportError:
    import thread

from machine import PWM, FPIOA

# =============================================================================
# 配置
# =============================================================================
SERVO_PIN = 47              # 排针丝印 12 号脚 = 芯片 GPIO47（官方舵机推荐脚）
SERVO_PWM_CH = 3            # GPIO47 复用的 PWM 通道
ANGLE_MIN = 0               # 舵机行程下限（度）
ANGLE_MAX = 180             # 舵机行程上限（度）
PULSE_MIN_NS = 500000       # 0.5ms -> ANGLE_MIN
PULSE_MAX_NS = 2500000      # 2.5ms -> ANGLE_MAX
INIT_ANGLE = 90             # 上电初始角度
SERVO_STEP_DEG = 2          # 插值：每步转动的角度（越大越快）
SERVO_STEP_MS = 20          # 插值：每步间隔毫秒（越小越快）
# =============================================================================

pwm = None
current = INIT_ANGLE         # 当前实际角度
target = INIT_ANGLE          # 目标角度（终端输入更新）


def set_pulse(angle):
    """直接输出角度对应脉宽（不做插值）。返回实际角度。"""
    global current
    angle = max(ANGLE_MIN, min(ANGLE_MAX, int(angle)))
    span = PULSE_MAX_NS - PULSE_MIN_NS
    ns = PULSE_MIN_NS + (angle - ANGLE_MIN) * span // (ANGLE_MAX - ANGLE_MIN)
    pwm.duty_ns(ns)
    current = angle
    return angle


def smooth_loop():
    """后台插值线程：每 SERVO_STEP_MS 把当前角度向目标推进一小步。"""
    global current
    while True:
        diff = target - current
        if diff != 0:
            step = SERVO_STEP_DEG if abs(diff) > SERVO_STEP_DEG else abs(diff)
            set_pulse(current + (step if diff > 0 else -step))
        time.sleep_ms(SERVO_STEP_MS)


def main():
    global pwm, target
    try:
        fpioa = FPIOA()
        fpioa.set_function(SERVO_PIN, getattr(FPIOA, "PWM%d" % SERVO_PWM_CH))
        pwm = PWM(SERVO_PWM_CH)
        pwm.freq(50)                          # 舵机标准 50Hz
        set_pulse(INIT_ANGLE)

        thread.start_new_thread(smooth_loop, ())

        print("== K230 舵机控制（插值缓动）==")
        print("排针12(GPIO%d) -> PWM%d  50Hz  初始角 %d 度"
              % (SERVO_PIN, SERVO_PWM_CH, INIT_ANGLE))
        print("缓动: 每 %dms 步进 %d 度（约 %.0f 度/秒）"
              % (SERVO_STEP_MS, SERVO_STEP_DEG,
                 SERVO_STEP_DEG * 1000.0 / SERVO_STEP_MS))
        print("输入 0~%d 的整数并回车，舵机缓慢转到该角度；输入 q 退出"
              % ANGLE_MAX)

        while True:
            try:
                line = input()
            except (EOFError, KeyboardInterrupt):
                break
            if line is None:
                continue
            text = str(line).strip()
            if text.lower() in ("q", "quit", "exit"):
                break
            try:
                angle = int(text)
            except ValueError:
                print("无效输入 %r，请输入 0~%d 的整数" % (text, ANGLE_MAX))
                continue
            target = max(ANGLE_MIN, min(ANGLE_MAX, angle))
            print("目标 -> %d 度（当前 %d，缓动中...）" % (target, current))
    except KeyboardInterrupt:
        print("\n用户停止")
    except BaseException as exc:
        print("异常: %s" % exc)
    finally:
        if pwm is not None:
            try:
                pwm.deinit()   # 释放 PWM，舵机卸力
            except Exception:
                pass
        print("舵机已释放")


if __name__ == "__main__":
    main()
