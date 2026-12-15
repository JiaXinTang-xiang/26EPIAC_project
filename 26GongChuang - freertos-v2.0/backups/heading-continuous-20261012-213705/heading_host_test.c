/* 编译真实控制器、测试任务、OLED排版和PID算法，只替换硬件/调度接口。 */
#include "HeadingTest_task.h"
#include "Stepcontrol_task.h"
#include <setjmp.h>
#include <string.h>

HostAngle Xreadangle;
uint8_t JY62_AngleValid = 1;
uint32_t JY62_LastAngleTick;
static uint32_t tick;
static int32_t positions[4];
static uint8_t missing_id, fail_send;
static float motor_speed[4];
static uint8_t motor_dir[4];
static unsigned sends, checks, failures, cycle, scenario;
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
HAL_StatusTypeDef StepMotor_GetPosition(u8 id, int32_t *value)
{
    if (id == missing_id) return HAL_BUSY;
    *value = positions[id - 1U];
    return HAL_OK;
}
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
static void render(void) { Stepcontrol_OLED_Render(); }

/* 在真实任务每次让出CPU时注入按键/编码器/IMU事件，有限步结束电脑测试。 */
void vTaskDelayUntil(TickType_t *last, TickType_t period)
{
    if (scenario == 0)
    {
        check(heading_test_state == HEADING_TEST_READY && sends == 0, "power-on idle sends no motor commands");
        render();
        check(strstr(lines[0], "READY") && lines[4][0] == 0, "idle screen and no distance result");
        check(strstr(lines[2], "+0.0") != NULL, "idle heading error is zero");
        longjmp(task_exit, 1);
    }
    if (scenario == 1) /* 停车后重测，且不能在结果采集中重新起步。 */
    {
        if (cycle == 0)
        {
            check(heading_test_state == HEADING_TEST_RUNNING && near(heading_test_target_yaw, 12), "KEY1 starts and locks current yaw");
            positions[0] = positions[1] = 51200;
            positions[2] = positions[3] = -51200;
            heading_test_command = HEADING_TEST_CMD_STOP;
        }
        if (cycle == 1)
        {
            check(heading_test_state == HEADING_TEST_STOPPED && stopped(), "KEY2 stops all four motors");
            check(heading_test_distance_status == HEADING_TEST_DISTANCE_SETTLING, "distance waits for final feedback");
            heading_test_command = HEADING_TEST_CMD_START;
            Xreadangle.Yaw = 22;
        }
        if (cycle == 2) check(heading_test_state == HEADING_TEST_STOPPED, "KEY1 during final sampling cannot move motors");
        if (cycle == 21)
        {
            check(heading_test_distance_status == HEADING_TEST_DISTANCE_READY && heading_test_distance_mm == 251, "one revolution estimates 251mm at 80mm diameter");
            render();
            check(!strcmp(lines[4], "D~:251mm"), "final distance is explicitly estimated");
            heading_test_command = HEADING_TEST_CMD_START;
        }
        if (cycle == 22)
        {
            check(heading_test_state == HEADING_TEST_RUNNING && near(heading_test_target_yaw, 22), "KEY1 restarts without reset and relocks yaw");
            check(heading_test_distance_status == HEADING_TEST_DISTANCE_WAIT, "restart clears previous result");
            render();
            check(lines[4][0] == 0, "running screen hides distance");
            longjmp(task_exit, 1);
        }
    }
    if (scenario == 2)
    {
        if (cycle == 0)
        {
            const uint64_t denominator = (uint64_t)HEADING_TEST_WHEEL_DIAMETER_MM * 314159U;
            int32_t counts = (int32_t)(((uint64_t)HEADING_TEST_DISTANCE_MM * HEADING_TEST_COUNTS_PER_REV * 100000U + denominator / 2U) / denominator);
            /* 直接取略大于目标的计数，避免测试自身舍入决定是否到点。 */
            counts += 2;
            positions[0] = positions[1] = counts;
            positions[2] = positions[3] = -counts;
        }
        if (cycle == 1) check(heading_test_state == HEADING_TEST_DONE && stopped(), "target distance stops all motors and reports DONE");
        if (cycle == 21)
        {
            check(heading_test_distance_status == HEADING_TEST_DISTANCE_READY && heading_test_distance_mm == HEADING_TEST_DISTANCE_MM, "DONE records final estimated distance");
            render();
            check(strstr(lines[0], "DONE") != NULL, "DONE screen uses current test status");
            longjmp(task_exit, 1);
        }
    }
    if (scenario == 3)
    {
        if (cycle == 0) Xreadangle.Yaw = 20;
        if (cycle == 1)
        {
            check(heading_test_state == HEADING_TEST_RUNNING, "20deg deviation has no artificial yaw-stop gate");
            check(near(HeadingHold_GetCorrection(), 8), "OLED correction is actual clipped output");
            tick = 12000;
        }
        if (cycle == 2)
        {
            check(heading_test_state == HEADING_TEST_RUNNING, "no 10-second movement timeout");
            heading_test_command = HEADING_TEST_CMD_STOP;
        }
        if (cycle == 3) { check(stopped(), "KEY2 still stops after long run"); longjmp(task_exit, 1); }
    }
    if (scenario == 4 || scenario == 5)
    {
        check(heading_test_state == HEADING_TEST_STOPPED && stopped(), "missing startup feedback prevents motion");
        check(heading_test_fault == (scenario == 4 ? HEADING_TEST_FAULT_POS : HEADING_TEST_FAULT_IMU), "startup failure remains available in Watch only");
        longjmp(task_exit, 1);
    }
    if (scenario >= 6)
    {
        if (cycle == 0)
        {
            if (scenario == 6) JY62_AngleValid = 0;
            if (scenario == 7) fail_send = 1;
            if (scenario == 8) missing_id = 2;
        }
        if (cycle == 1)
        {
            check(heading_test_state == HEADING_TEST_STOPPED && stopped(), "feedback/CAN failure still attempts four-wheel stop");
            if (scenario == 8) check(heading_test_error_id == 2, "failed feedback ID remains inspectable");
            longjmp(task_exit, 1);
        }
    }
    cycle++;
    if (cycle > 25) { check(0, "scenario terminates"); longjmp(task_exit, 1); }
    *last += period;
    if (tick < *last) tick = *last;
    JY62_LastAngleTick = tick;
}

static void run_scenario(unsigned selected)
{
    HeadingHold_Stop();
    scenario = selected; cycle = 0; tick = 0; sends = 0;
    missing_id = fail_send = 0;
    memset(positions, 0, sizeof(positions));
    JY62_AngleValid = 1; JY62_LastAngleTick = 0;
    Xreadangle.Yaw = selected == 1 ? 12.0f : 0.0f;
    heading_test_state = HEADING_TEST_READY;
    heading_test_fault = HEADING_TEST_FAULT_NONE;
    heading_test_error_id = 0;
    heading_test_distance_status = HEADING_TEST_DISTANCE_WAIT;
    heading_test_distance_mm = 0;
    heading_test_target_yaw = 0;
    heading_test_command = selected ? HEADING_TEST_CMD_START : 0;
    if (selected == 4) missing_id = 3;
    if (selected == 5) JY62_AngleValid = 0;
    if (setjmp(task_exit) == 0) HeadingTest_task(NULL);
}

int main(void)
{
    unsigned i;
    PID_Ctrl_Init();
    check(near(imu_pid.Kp, -1) && near(imu_pid.Kd, -10), "original turning PID unchanged");
    check(HeadingHold_Start(0) == HAL_OK, "heading controller starts with valid yaw");
    Xreadangle.Yaw = -4;
    check(HeadingHold_UpdateForward(50) == HAL_OK && near(HeadingHold_GetError(), 4) && near(HeadingHold_GetCorrection(), -2), "positive error produces negative correction with measured yaw sign");
    check(near(motor_speed[0], 52) && near(motor_speed[1], 52) && near(motor_speed[2], 48) && near(motor_speed[3], 48), "right speeds up and left slows for counterclockwise correction");
    check(motor_dir[0] == 1 && motor_dir[1] == 1 && motor_dir[2] == 0 && motor_dir[3] == 0, "tested forward direction codes preserved");
    Xreadangle.Yaw = 4;
    HeadingHold_UpdateForward(50);
    check(near(HeadingHold_GetCorrection(), 2) && near(motor_speed[0], 48) && near(motor_speed[2], 52), "negative error reverses differential correction");
    Xreadangle.Yaw = -20; HeadingHold_UpdateForward(50);
    check(near(HeadingHold_GetCorrection(), -8) && near(motor_speed[0], 58) && near(motor_speed[2], 42), "clockwise 20deg deviation commands counterclockwise recovery");
    Xreadangle.Yaw = 20; HeadingHold_UpdateForward(50);
    check(near(HeadingHold_GetCorrection(), 8) && near(motor_speed[0], 42) && near(motor_speed[2], 58), "counterclockwise 20deg deviation commands clockwise recovery");
    Xreadangle.Yaw = 0.4f;
    HeadingHold_UpdateForward(50);
    check(near(HeadingHold_GetCorrection(), 0), "0.5deg deadband reports zero actual correction");
    HeadingHold_Start(179); Xreadangle.Yaw = -179; HeadingHold_UpdateForward(50);
    check(near(HeadingHold_GetError(), -2), "angle wraps across +/-180 along shortest path");
    HeadingHold_Start(0); Xreadangle.Yaw = -40; HeadingHold_UpdateForward(10);
    check(near(HeadingHold_GetCorrection(), -5) && near(motor_speed[0], 15) && near(motor_speed[2], 5), "actual correction also respects half-speed limit");
    HeadingHold_Stop();
    check(stopped() && near(HeadingHold_GetCorrection(), 0), "stop clears correction and wheel commands");
    HeadingHold_Start(0);
    tick = HEADING_HOLD_IMU_TIMEOUT_MS + 1U;
    check(HeadingHold_UpdateForward(50) != HAL_OK && stopped(), "stale IMU stops instead of using an old angle");
    tick = JY62_LastAngleTick = 0;
    HeadingHold_Start(0);
    check(HeadingHold_UpdateForward(HEADING_HOLD_MAX_FORWARD_RPM + 1) != HAL_OK && stopped(), "unsupported speed cannot silently become a motor command");
    for (i = 0; i <= 8; i++) run_scenario(i);
    heading_test_state = HEADING_TEST_DONE;
    heading_test_target_yaw = -180; Xreadangle.Yaw = 180;
    heading_test_distance_status = HEADING_TEST_DISTANCE_READY;
    heading_test_distance_mm = UINT32_MAX;
    render();
    check(strstr(lines[3], "Kp:-0.50") != NULL, "OLED shows negative heading gain without truncation");
    check(!strcmp(lines[4], "D~:4294967295mm"), "largest distance remains within one row");
    printf("%u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}
