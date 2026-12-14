#include "app_init.h"
#include "motor_service.h"
#include "Radar_reveice.h"
#include "hwt101.h"
#include "imu_attitude.h"
#include "tjc_usart_hmi.h"
#include "Command_control.h"
#include "Camera_revice.h"
#include "localization.h"
#include "field_navigation.h"

void App_Init(void)
{
    /* 保持原应用初始化顺序；CubeMX 外设初始化留在 main.c。 */
    Radar_Receive_Init();
    HWT101_Init();
    IMU_Attitude_Init();
    TJC_HMI_Start();

    Command_Control_Init();
    MotorService_Init();
    Command_Control_Start();

    /* UART7 只在这里启动一次；区域初始化随后发送相机 RESET。 */
    Camera_Revice_Start();
    Localization_Init();
    FieldNavigation_Init();
}
