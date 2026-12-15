/*
 * 跑图任务
*/

#include "Runmap_task.h"

#define RUNMAP_TASK_PERIOD 20	// 每20ms执行一次

uint8_t flag=0;
uint8_t run=1;
/* 原跑图模式的调度超期次数，便于切回时检查CAN发送耗时。 */
volatile uint32_t runmap_overrun_count = 0U;
void Runmap_task(void *pvParameters)
{
	// 获取当前的基准时间
    TickType_t xLastWakeTime = xTaskGetTickCount();

	for (;;)
	{
		switch(flag)
		{
			case 0:
				if(run){	/*这些run标志位是为了确保下面这些电机控制函数只执行一次，否则会卡死任务导致低优先级任务无法执行*/
					vTaskDelay(1); // 作用：防止发太快有的电机没收到数据
					StepMotor_PositionMode_Run(0x01, 1, 3, 120, 300000);
					StepMotor_PositionMode_Run(0x02, 1, 3, 120, 300000);
					StepMotor_PositionMode_Run(0x03, 0, 3, 120, 300000);
					StepMotor_PositionMode_Run(0x04, 0, 3, 120, 300000);
					run=0;		// 确保已经发了电机走位置指令之后再去判断速度是否为0
				}
				if(speed_rpm[0]!=0)	// 当速度不为0（确保电机启动了）
				{
					flag=1;	// 状态机标志位更新
				}
			break;	
			case 1:
				// 当速度为0（确保电机停下了）
				if(run==0 && speed_rpm[0]==0 && speed_rpm[1]==0 && speed_rpm[2]==0 && speed_rpm[3]==0)
				{
					Motor_Stop();
					Run=0;		// 配合Motor_Turn(-90)
					flag=2;		// 状态机标志位更新
				}				
			break;
			case 2:
				if( Motor_Turn(-90) == 0){}	// if(当前角度转到这个-90了）  （所有代码都去掉只保留这一行的话就是单角度环）
				else 						// 已经else了说明转完-90°了
				{
					Motor_Stop();			// 转完了让电机停止，因为我Motor_Turn(-90)里判断车转完的条件是误差值小于0.5，
											// 小于0.5会发速度为0的指令给电机，这个时候发了然后跳转代码速度太快了可能会有某个电机没停下，以一个很慢的速度转
											// 所以可以在这再发一次速度为0的指令让它停车，小bug，跟上面vTaskDelay(1);作用差不多，可以问问AI有没有更好看的代码方式
					run=1;
					flag=0;
				}
			break;
				
		}
		if ((xTaskGetTickCount() - xLastWakeTime) >= pdMS_TO_TICKS(RUNMAP_TASK_PERIOD))
		{
			/* 超期后从当前时刻重新计时，不连续补跑并挤压反馈/OLED任务。 */
			runmap_overrun_count++;
			xLastWakeTime = xTaskGetTickCount();
		}
		vTaskDelayUntil(&xLastWakeTime, RUNMAP_TASK_PERIOD);
	}
}
