/* 电脑专用等价性检查：复用硬件替身，不加入Keil，不执行旧版参数测试。 */
#define main LegacyHeadingHostMain
#include "../../tests/heading/heading_host_test.c"
#undef main

int main(void)
{
    const float speeds[] = {0.0f, 0.1f, 1.0f, 10.0f, 50.0f, 59.9f, 60.0f, 60.1f, 70.0f, 100.0f};
    const float targets[] = {0.0f, 179.0f, -179.0f};
    const float yaws[] = {0.0f, 0.05f, 0.1f, -0.1f, 0.11f, -0.11f,
                          1.0f, 1.2f, 4.0f, -4.0f, 20.0f, -20.0f,
                          100.0f, -100.0f, 179.0f, -179.0f, 180.0f, -180.0f};
    unsigned s, t, y;
    PID_Ctrl_Init();
    JY62_AngleValid = 1;
    tick = JY62_LastAngleTick = 0;
    for (s = 0; s < sizeof(speeds) / sizeof(speeds[0]); s++)
        for (t = 0; t < sizeof(targets) / sizeof(targets[0]); t++)
        {
            HeadingHold_Start(targets[t]);
            for (y = 0; y < sizeof(yaws) / sizeof(yaws[0]); y++)
            {
                float right, left;
                HAL_StatusTypeDef status;
                Xreadangle.Yaw = yaws[y];
                status = HeadingHold_UpdateForward(speeds[s]);
                HeadingHold_GetWheelTargets(&right, &left);
                printf("%u,%u,%u,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%u,%u,%u,%u\n",
                       s, t, y, (unsigned)status, HeadingHold_GetCorrection(),
                       right, left, motor_speed[0], motor_speed[1], motor_speed[2], motor_speed[3],
                       motor_dir[0], motor_dir[1], motor_dir[2], motor_dir[3]);
            }
            HeadingHold_Stop();
            if (!stopped()) return 1;
        }
    return 0;
}
