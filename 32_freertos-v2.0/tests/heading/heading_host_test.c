/* 历史测试，仅备查：依赖已移除的独立HeadingTest任务；现行回归见tests/runmap。
 * 原件已随本次修改备份。此文件不加入Keil，也不作为现行测试入口。 */
#include "HeadingTest_task.h"
#include "Stepcontrol_task.h"
#include <setjmp.h>
#include <string.h>

HostAngle Xreadangle;
uint8_t JY62_AngleValid = 1;
uint32_t JY62_LastAngleTick;
static uint32_t tick;
static uint8_t fail_send;
static float motor_speed[4];
static uint8_t motor_dir[4];
static unsigned sends, checks, failures, cycle, scenario, position_reads;
static char lines[5][32];
static jmp_buf task_exit;

static void check(int ok, const char *name)
{
    checks++;
    if (!ok) failures++;
    printf("%s %s\n", ok ? "PASS" : "FAIL", name);
}
static int near(float a, float b) { return fabsf(a - b) < 0.01f; }
TickType_t xTaskGetTickCount(void) { return tick; }
uint32_t HAL_GetTick(void) { return tick; }
/* 始终没有位置反馈：持续航向测试应完全不依赖此接口。 */
HAL_StatusTypeDef StepMotor_GetPosition(u8 id, int32_t *value)
{ (void)id; (void)value; position_reads++; return HAL_BUSY; }
HAL_StatusTypeDef StepMotor_GetSpeed(u8 id, int16_t *value)
{ (void)id; *value = 0; return HAL_OK; }
HAL_StatusTypeDef StepMotor_ReadPosition_Request(u8 id) { (void)id; return HAL_OK; }
HAL_StatusTypeDef StepMotor_ReadSpeed_Request(u8 id) { (void)id; return HAL_OK; }
void StepMotor_ParseReply(const CAN_Message_t *msg) { (void)msg; }
HAL_StatusTypeDef StepMotor_SpeedMode_Run(u8 id, u8 dir, u8 acc, float speed)
{
    (void)acc;
    sends++;
    if (fail_send) { fail_send = 0; return HAL_ERROR; }
    motor_speed[id - 1U] = speed;
    motor_dir[id - 1U] = dir;
    return HAL_OK;
}
void OLED_show_line(uint8_t row, const char *text)
{
    check(row < 5 && strlen(text) <= 21, "OLED line fits 21 columns x 5 rows");
    if (row < 5) snprintf(lines[row], sizeof(lines[row]), "%s", text);
}
static int stopped(void)
{
    return near(motor_speed[0], 0) && near(motor_speed[1], 0) &&
           near(motor_speed[2], 0) && near(motor_speed[3], 0);
}
static void check_targets(void)
{
    float right, left;
    HeadingHold_GetWheelTargets(&right, &left);
    check(near(right, motor_speed[0]) && near(right, motor_speed[1]) &&
          near(left, motor_speed[2]) && near(left, motor_speed[3]),
          "display target RPM matches all four queued commands");
}

/* 在任务让出CPU时注入事件，有限步结束电脑测试，不模拟真实底盘精度。 */
void vTaskDelayUntil(TickType_t *last, TickType_t period)
{
    if (scenario == 0)
    {
        check(heading_test_state == HEADING_TEST_READY && sends == 0, "power-on waits for KEY1");
        Stepcontrol_OLED_Render();
        check(strstr(lines[0], "READY") != NULL, "OLED shows READY");
        check(!strcmp(lines[3], "R:  0.0 L:  0.0"), "idle target RPM is zero");
        check(!strcmp(lines[4], "SET RPM Kp:-1.00"), "last row labels target RPM and negative gain");
        longjmp(task_exit, 1);
    }
    if (scenario == 1)
    {
        if (cycle == 0)
        {
            check(heading_test_state == HEADING_TEST_RUNNING &&
                  near(heading_test_target_yaw, 12), "KEY1 locks starting heading");
            Xreadangle.Yaw = 8;
            heading_test_command = HEADING_TEST_CMD_START;
        }
        if (cycle == 1)
        {
            char expected_rpm[32];
            check(near(heading_test_target_yaw, 12), "KEY1 while running cannot relock heading");
            check_targets();
            check(near(motor_speed[0], HEADING_TEST_SPEED_RPM + 4) &&
                  near(motor_speed[2], HEADING_TEST_SPEED_RPM - 4), "positive error corrects counterclockwise");
            Stepcontrol_OLED_Render();
            snprintf(expected_rpm, sizeof(expected_rpm), "R:%5.1f L:%5.1f",
                     HEADING_TEST_SPEED_RPM + 4, HEADING_TEST_SPEED_RPM - 4);
            check(!strcmp(lines[3], expected_rpm), "OLED shows correct right and left target RPM");
            check(strstr(lines[4], "D~") == NULL && strstr(lines[4], "L:") == NULL, "distance is absent from display");
            tick = 160000; /* 对应远超原2000mm行程的运行时间，保持IMU新鲜。 */
        }
        if (cycle == 2)
        {
            check(heading_test_state == HEADING_TEST_RUNNING && !stopped(),
                  "continues after 160 seconds without distance or time stop");
            check(position_reads == 0, "motion test never reads encoder position");
            heading_test_command = HEADING_TEST_CMD_STOP;
        }
        if (cycle == 3)
        {
            check(heading_test_state == HEADING_TEST_STOPPED && stopped(), "KEY2 stops all four motors");
            check_targets();
            Stepcontrol_OLED_Render();
            check(!strcmp(lines[3], "R:  0.0 L:  0.0"), "stopped OLED target RPM returns to zero");
            Xreadangle.Yaw = 22;
            heading_test_command = HEADING_TEST_CMD_START;
        }
        if (cycle == 4)
        {
            check(heading_test_state == HEADING_TEST_RUNNING &&
                  near(heading_test_target_yaw, 22), "KEY1 restarts immediately and locks new heading");
            longjmp(task_exit, 1);
        }
    }
    if (scenario == 2)
    {
        check(heading_test_state == HEADING_TEST_STOPPED && stopped() &&
              heading_test_fault == HEADING_TEST_FAULT_IMU, "invalid startup IMU still prevents motion");
        longjmp(task_exit, 1);
    }
    if (scenario == 3 || scenario == 4)
    {
        if (cycle == 0)
        {
            if (scenario == 3) JY62_AngleValid = 0;
            else fail_send = 1;
        }
        if (cycle == 1)
        {
            check(heading_test_state == HEADING_TEST_STOPPED && stopped(), "IMU/CAN failure attempts four-wheel stop");
            check_targets();
            longjmp(task_exit, 1);
        }
    }
    cycle++;
    if (cycle > 6) { check(0, "scenario terminates"); longjmp(task_exit, 1); }
    *last += period;
    if (tick < *last) tick = *last;
    JY62_LastAngleTick = tick;
}

static void run_scenario(unsigned selected)
{
    HeadingHold_Stop();
    scenario = selected; cycle = 0; tick = 0; sends = 0; position_reads = 0;
    fail_send = 0;
    JY62_AngleValid = selected == 2 ? 0 : 1; JY62_LastAngleTick = 0;
    Xreadangle.Yaw = selected == 1 ? 12.0f : 0.0f;
    heading_test_state = HEADING_TEST_READY;
    heading_test_fault = HEADING_TEST_FAULT_NONE;
    heading_test_target_yaw = 0;
    heading_test_command = selected ? HEADING_TEST_CMD_START : 0;
    if (setjmp(task_exit) == 0) HeadingTest_task(NULL);
}

int main(void)
{
    unsigned i;
    PID_Ctrl_Init();
    check(near(imu_pid.Kp, -1) && near(imu_pid.Kd, -10), "original turning PID unchanged");
    check(HeadingHold_Start(0) == HAL_OK, "heading controller starts with valid yaw");
    Xreadangle.Yaw = -4;
    check(HeadingHold_UpdateForward(50) == HAL_OK && near(HeadingHold_GetError(), 4) &&
          near(HeadingHold_GetCorrection(), -4), "positive error yields negative correction");
    check(near(motor_speed[0], 54) && near(motor_speed[2], 46), "right speeds up for counterclockwise recovery");
    check(motor_dir[0] == 1 && motor_dir[1] == 1 && motor_dir[2] == 0 && motor_dir[3] == 0,
          "tested forward direction codes preserved");
    check_targets();
    Xreadangle.Yaw = 4; HeadingHold_UpdateForward(50);
    check(near(HeadingHold_GetCorrection(), 4) && near(motor_speed[0], 46) &&
          near(motor_speed[2], 54), "negative error yields clockwise recovery");
    Xreadangle.Yaw = -20; HeadingHold_UpdateForward(50);
    check(near(HeadingHold_GetCorrection(), -8) && near(motor_speed[0], 58) &&
          near(motor_speed[2], 42), "20deg clockwise deviation uses clipped counterclockwise correction");
    check_targets();
    Xreadangle.Yaw = 0.05f; HeadingHold_UpdateForward(50);
    check(near(HeadingHold_GetCorrection(), 0), "inside 0.1deg deadband gives zero correction");
    Xreadangle.Yaw = 0.1f; HeadingHold_UpdateForward(50);
    check(near(HeadingHold_GetCorrection(), 0), "positive 0.1deg boundary gives zero correction");
    Xreadangle.Yaw = -0.1f; HeadingHold_UpdateForward(50);
    check(near(HeadingHold_GetCorrection(), 0), "negative 0.1deg boundary gives zero correction");
    Xreadangle.Yaw = 0.11f; HeadingHold_UpdateForward(50);
    check(near(HeadingHold_GetCorrection(), 0.11f), "outside 0.1deg deadband resumes correction");
    Xreadangle.Yaw = -0.11f; HeadingHold_UpdateForward(50);
    check(near(HeadingHold_GetCorrection(), -0.11f), "negative deviation outside deadband resumes correction");
    HeadingHold_Start(179); Xreadangle.Yaw = -179; HeadingHold_UpdateForward(50);
    check(near(HeadingHold_GetError(), -2), "angle wraps across +/-180");
    HeadingHold_Start(0); Xreadangle.Yaw = -40; HeadingHold_UpdateForward(10);
    check(near(HeadingHold_GetCorrection(), -5) && near(motor_speed[0], 15) &&
          near(motor_speed[2], 5), "half-speed correction limit preserved");
    check_targets();
    HeadingHold_UpdateForward(0);
    check(stopped(), "zero base speed sends four-wheel stop");
    check_targets();
    HeadingHold_Stop();
    check(stopped() && near(HeadingHold_GetCorrection(), 0), "stop clears correction");
    check_targets();
    HeadingHold_Start(0);
    tick = HEADING_HOLD_IMU_TIMEOUT_MS + 1U;
    check(HeadingHold_UpdateForward(50) != HAL_OK && stopped(), "stale angle still stops motion");
    tick = JY62_LastAngleTick = 0;
    HeadingHold_Start(0);
    check(HeadingHold_UpdateForward(HEADING_HOLD_MAX_FORWARD_RPM + 1) != HAL_OK &&
          stopped(), "unsupported speed remains rejected");
    for (i = 0; i <= 4; i++) run_scenario(i);
    /* 最大受支持基础速度及修正量，核对排版和显示值。 */
    tick = JY62_LastAngleTick = 0; JY62_AngleValid = 1;
    HeadingHold_Start(0); Xreadangle.Yaw = -180; HeadingHold_UpdateForward(HEADING_HOLD_MAX_FORWARD_RPM);
    heading_test_state = HEADING_TEST_RUNNING; heading_test_target_yaw = 0;
    Stepcontrol_OLED_Render();
    {
        char expected_rpm[32];
        snprintf(expected_rpm, sizeof(expected_rpm), "R:%5.1f L:%5.1f",
                 HEADING_HOLD_MAX_FORWARD_RPM + HEADING_HOLD_MAX_TURN_RPM,
                 HEADING_HOLD_MAX_FORWARD_RPM - HEADING_HOLD_MAX_TURN_RPM);
        check(!strcmp(lines[3], expected_rpm), "maximum wheel target remains readable");
    }
    check(strstr(lines[4], "Kp:-1.00") != NULL, "negative gain fully visible");
    printf("%u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}
