#include "Communication_task.h"
#include "chassis_protocol.h"
#include "qr_search.h"
#include <limits.h>
#include <float.h>

/* 只调整通信轮询，不改变运动任务20ms周期、优先级或栈；缓存静态分配。 */
#define COM_TASK_PERIOD pdMS_TO_TICKS(10U)
#define COM_RX_SIZE 1024U
#define COM_TX_SLOTS 8U

/* 优先级0的串口ISR只写head，任务只写tail，不调用任何RTOS FromISR接口。 */
static uint8_t rx_bytes[COM_RX_SIZE];
static volatile uint16_t rx_head,rx_tail;
static volatile uint8_t rx_overflow;
static ChassisParser parser;
static ChassisFrame request,reply; // payload留在静态区，不反复压入任务栈
typedef struct { uint8_t bytes[CHASSIS_PROTOCOL_MAX_FRAME]; uint16_t length; } TxSlot;
static TxSlot tx_slots[COM_TX_SLOTS];
static uint8_t tx_head,tx_tail,tx_count,tx_active;
static struct {
    uint8_t pending,station;
    uint16_t seq;
    uint32_t run_id,ticket;
} stop;
/* 放行独立记录序号，避免STOP覆盖尚未回DONE的放行结果；不新增任务或倒计时。 */
static struct {
    uint8_t pending,station;
    uint16_t seq;
    uint32_t run_id,ticket;
} release;
/* 工位小步与返回共用一个在途请求，ACK后等待运动任务的完成票据。 */
static struct {
    uint8_t pending, station, command;
    uint16_t seq;
    uint32_t run_id, ticket;
} station_move;
/* 暂停有独立票据，允许打断在途搜索；原移动与暂停各自回对应序号DONE。 */
static struct {
    uint8_t pending, station;
    uint16_t seq;
    uint32_t run_id, ticket;
} station_hold;
static uint32_t arrived_run;
static uint8_t arrived_station;
static uint16_t arrived_seq;

/* 定点字段四舍五入、饱和；只影响通信显示，不限制实际运动速度。 */
static int32_t Com_Scaled(float value, double scale, int32_t minimum, int32_t maximum)
{
    double number=(double)value*scale;
    if(number!=number) return 0;
    if(number>=maximum) return maximum;
    if(number<=minimum) return minimum;
    return (int32_t)(number>=0.0 ? number+0.5 : number-0.5);
}
/* 逐字段写固定26字节状态，未知批次/工位填0，不发送带padding的C结构体。 */
static void Com_Status(void)
{
    RunmapStatus s;
    uint16_t flags=0U;
    uint8_t *p=reply.payload;
    Runmap_GetStatus(&s);
    if(s.distance_valid && s.distance_mm==s.distance_mm && fabsf(s.distance_mm)<=FLT_MAX) flags|=1U;
    if(s.target_yaw_valid && s.target_yaw_deg==s.target_yaw_deg && fabsf(s.target_yaw_deg)<=FLT_MAX) flags|=2U;
    reply.command=CHASSIS_STATUS; reply.run_id=s.run_id; reply.station=s.station; reply.length=26U;
    p[0]=(uint8_t)s.state;
    p[1]=s.route_selected ? (s.route_id==RUNMAP_ROUTE_START1 ? 1U : 2U) : 0U;
    ChassisProtocol_WriteU16(p+2,s.step_index);
    ChassisProtocol_WriteU16(p+4,s.route_selected ? s.route_count : 0U);
    ChassisProtocol_WriteU32(p+6,(uint32_t)Com_Scaled(s.distance_mm,1.0,INT32_MIN,INT32_MAX));
    ChassisProtocol_WriteU32(p+10,(uint32_t)Com_Scaled(s.target_mm,1.0,INT32_MIN,INT32_MAX));
    ChassisProtocol_WriteU16(p+14,(uint16_t)Com_Scaled(s.speed_rpm,100.0,INT16_MIN,INT16_MAX));
    ChassisProtocol_WriteU32(p+16,(uint32_t)Com_Scaled(s.target_yaw_deg,100.0,INT32_MIN,INT32_MAX));
    ChassisProtocol_WriteU16(p+20,(uint16_t)(s.completed_moves>UINT16_MAX ? UINT16_MAX : s.completed_moves));
    ChassisProtocol_WriteU16(p+22,flags); // bit15保持0，表示真实固件而非模拟器
    ChassisProtocol_WriteU16(p+24,0U);   // 一期尚未定义故障码，不代表完整健康诊断
}
/* 保存完整帧；DMA在途槽直到完成才释放，不能引用已经返回的栈数据。 */
static void Com_QueueReply(void)
{
    TxSlot *slot=&tx_slots[tx_head];
    slot->length=ChassisProtocol_Encode(&reply,slot->bytes,sizeof(slot->bytes));
    tx_head=(uint8_t)((tx_head+1U)%COM_TX_SLOTS);
    tx_count++;
}
/* ACK/DONE/NACK共用两字节载荷：原命令、结果码。 */
static void Com_Result(uint8_t message, uint8_t command, uint8_t result)
{
    reply.command=message; reply.length=2U;
    reply.payload[0]=command; reply.payload[1]=result;
    Com_QueueReply();
}
/* 只处理CRC正确的完整帧；STOP仅投递请求，不在通信任务发送电机CAN。 */
static void Com_HandleRequest(void)
{
    RunmapStatus s;
    reply.seq=request.seq; reply.run_id=request.run_id; reply.station=request.station;
    if((request.command==CHASSIS_PING && request.length!=4U) ||
       ((request.command==CHASSIS_GET_STATUS || request.command==CHASSIS_STOP) && request.length!=0U) ||
       (request.command==CHASSIS_RELEASE && request.length!=0U &&
        !(request.station==RUNMAP_STATION_QR && request.length==15U)) ||
       (request.command==CHASSIS_STATION_MOVE && request.length!=6U) ||
       (request.command==CHASSIS_STATION_RETURN && request.length!=2U) ||
       (request.command==CHASSIS_STATION_SEARCH && request.length!=4U) ||
       (request.command==CHASSIS_STATION_HOLD && request.length!=0U)) {
        Com_Result(CHASSIS_NACK,request.command,CHASSIS_BAD_LENGTH); return;
    }
    switch(request.command) {
    case CHASSIS_PING:
        reply.command=CHASSIS_PONG; reply.length=5U;
        memcpy(reply.payload,request.payload,4U); reply.payload[4]=0U;
        Com_QueueReply();
        break;
    case CHASSIS_GET_STATUS:
        Com_Status(); Com_QueueReply();
        break;
    case CHASSIS_STOP:
        if(stop.pending) { Com_Result(CHASSIS_NACK,request.command,CHASSIS_BUSY); break; }
        /* ACK先入同一队列，DONE即使很快生成，也不会越过它。 */
        Com_Result(CHASSIS_ACK,request.command,CHASSIS_OK);
        Runmap_RequestStop();
        Runmap_GetStatus(&s);
        stop.seq=request.seq; stop.run_id=request.run_id; stop.station=request.station;
        stop.ticket=s.stop_request_id; stop.pending=1U;
        break;
    case CHASSIS_RELEASE:
    {
        uint32_t ticket;
        HAL_StatusTypeDef result;
        if (release.pending) { Com_Result(CHASSIS_NACK,request.command,CHASSIS_BUSY); break; }
        if(request.length==15U) {
            if(!QrSearch_TaskValid((const char*)request.payload)) {
                Com_Result(CHASSIS_NACK,request.command,CHASSIS_BAD_VALUE); break;
            }
            result=Runmap_RequestQrRelease(request.run_id,(const char*)request.payload,&ticket);
        } else result=Runmap_RequestRelease(request.run_id,request.station,&ticket);
        if (result!=HAL_OK) {
            Com_Result(CHASSIS_NACK,request.command,
                       result==HAL_BUSY ? CHASSIS_BUSY : CHASSIS_WRONG_CONTEXT);
            break;
        }
        Com_Result(CHASSIS_ACK,request.command,CHASSIS_OK);
        release.seq=request.seq; release.run_id=request.run_id; release.station=request.station;
        release.ticket=ticket; release.pending=1U;
        break;
    }
    case CHASSIS_STATION_MOVE:
    case CHASSIS_STATION_RETURN:
    case CHASSIS_STATION_SEARCH:
    {
        uint32_t ticket;
        HAL_StatusTypeDef result;
        float speed_rpm;
        if (station_move.pending || station_hold.pending)
        {
            Com_Result(CHASSIS_NACK, request.command, CHASSIS_BUSY);
            break;
        }
        if (request.command == CHASSIS_STATION_MOVE)
        {
            /* 两个有符号位移字段单位0.1mm，转速字段单位0.01RPM。 */
            float forward_mm = (int16_t)ChassisProtocol_ReadU16(request.payload) * 0.1f;
            float left_mm = (int16_t)ChassisProtocol_ReadU16(request.payload + 2) * 0.1f;
            speed_rpm = ChassisProtocol_ReadU16(request.payload + 4) * 0.01f;
            result = Runmap_RequestStationMove(request.run_id, request.station,
                                               forward_mm, left_mm, speed_rpm, &ticket);
        }
        else if (request.command == CHASSIS_STATION_SEARCH)
        {
            float max_left_mm = ChassisProtocol_ReadU16(request.payload) * 0.1f;
            speed_rpm = ChassisProtocol_ReadU16(request.payload + 2) * 0.01f;
            if (max_left_mm <= 0.0f)
            {
                Com_Result(CHASSIS_NACK, request.command, CHASSIS_BAD_VALUE);
                break;
            }
            result = Runmap_RequestStationSearch(request.run_id, request.station,
                                                 max_left_mm, speed_rpm, &ticket);
        }
        else
        {
            speed_rpm = ChassisProtocol_ReadU16(request.payload) * 0.01f;
            result = Runmap_RequestStationReturn(request.run_id, request.station,
                                                 speed_rpm, &ticket);
        }
        if (speed_rpm <= 0.0f)
        {
            Com_Result(CHASSIS_NACK, request.command, CHASSIS_BAD_VALUE);
            break;
        }
        if (result != HAL_OK)
        {
            Com_Result(CHASSIS_NACK, request.command,
                       result == HAL_BUSY ? CHASSIS_BUSY : CHASSIS_WRONG_CONTEXT);
            break;
        }
        Com_Result(CHASSIS_ACK, request.command, CHASSIS_OK);
        station_move.command = request.command;
        station_move.seq = request.seq;
        station_move.run_id = request.run_id;
        station_move.station = request.station;
        station_move.ticket = ticket;
        station_move.pending = 1U;
        break;
    }
    case CHASSIS_STATION_HOLD:
    {
        uint32_t ticket;
        HAL_StatusTypeDef result;
        if (station_hold.pending)
        {
            Com_Result(CHASSIS_NACK, request.command, CHASSIS_BUSY);
            break;
        }
        result = Runmap_RequestStationHold(request.run_id, request.station, &ticket);
        if (result != HAL_OK)
        {
            Com_Result(CHASSIS_NACK, request.command,
                       result == HAL_BUSY ? CHASSIS_BUSY : CHASSIS_WRONG_CONTEXT);
            break;
        }
        Com_Result(CHASSIS_ACK, request.command, CHASSIS_OK);
        station_hold.seq = request.seq;
        station_hold.run_id = request.run_id;
        station_hold.station = request.station;
        station_hold.ticket = ticket;
        station_hold.pending = 1U;
        break;
    }
    default:
        Com_Result(CHASSIS_NACK,request.command,CHASSIS_UNSUPPORTED);
        break;
    }
}
/* ISR复制DMA数据，发布head前完成内存写入；不保存DMA原指针，不解析、不阻塞。 */
void My_UART_Callback(uint8_t *Buffer, uint16_t Length)
{
    uint16_t head=rx_head,i,next;
    if(Buffer==NULL || rx_overflow) return;
    for(i=0U;i<Length;i++) {
        next=(uint16_t)((head+1U)%COM_RX_SIZE);
        if(next==rx_tail) { rx_overflow=1U; break; } // 损坏批次统一丢弃，不增加报警或协议重试
        rx_bytes[head]=Buffer[i]; head=next;
    }
    __DMB();
    rx_head=head;
}
/* 极短PRIMASK临界区清理溢出批次；RTOS的BASEPRI不能屏蔽当前优先级0串口中断。 */
static int Com_ReadByte(uint8_t *byte)
{
    uint32_t mask;
    if(rx_overflow) {
        mask=__get_PRIMASK(); __disable_irq();
        rx_tail=rx_head; rx_overflow=0U;
        __set_PRIMASK(mask);
        ChassisProtocol_Init(&parser);
        return 0;
    }
    if(rx_tail==rx_head) return 0;
    __DMB();
    *byte=rx_bytes[rx_tail];
    __DMB();
    rx_tail=(uint16_t)((rx_tail+1U)%COM_RX_SIZE);
    return 1;
}
/* 队列满则暂缓消费请求，不能先吃掉帧再丢回应；半包继续等待，不做残帧超时。 */
static void Com_ProcessRx(void)
{
    uint8_t byte;
    while(tx_count<COM_TX_SLOTS) {
        if(ChassisProtocol_Next(&parser,&request)) { Com_HandleRequest(); continue; }
        if(!Com_ReadByte(&byte)) break;
        ChassisProtocol_Push(&parser,byte);
    }
}
/* 只有对应停止序号完成才回DONE；旧STOPPED及RequestStop返回都不代表本次完成。 */
static void Com_CheckStopDone(void)
{
    RunmapStatus s;
    if(!stop.pending || tx_count==COM_TX_SLOTS) return;
    Runmap_GetStatus(&s);
    if((int32_t)(s.stop_done_id-stop.ticket)<0) return;
    reply.seq=stop.seq; reply.run_id=stop.run_id; reply.station=stop.station;
    Com_Result(CHASSIS_DONE,CHASSIS_STOP,CHASSIS_OK);
    stop.pending=0U;
}
/* 放行DONE只表示原路线已接续；同周期STOP优先时回复取消，不能报成功。 */
static void Com_CheckReleaseDone(void)
{
    RunmapStatus s;
    if (!release.pending || tx_count==COM_TX_SLOTS) return;
    Runmap_GetStatus(&s);
    if ((int32_t)(s.release_done_id-release.ticket)<0) return;
    reply.seq=release.seq; reply.run_id=release.run_id; reply.station=release.station;
    Com_Result(CHASSIS_DONE,CHASSIS_RELEASE,s.release_result);
    release.pending=0U;
}

/* 零速未提交成功时不回DONE；STOP取消时保留原请求序号并返回结果8。 */
static void Com_CheckStationMoveDone(void)
{
    RunmapStatus status;
    if (!station_move.pending || tx_count == COM_TX_SLOTS)
        return;
    Runmap_GetStatus(&status);
    if ((int32_t)(status.station_done_id - station_move.ticket) < 0)
        return;
    reply.seq = station_move.seq;
    reply.run_id = station_move.run_id;
    reply.station = station_move.station;
    Com_Result(CHASSIS_DONE, station_move.command, status.station_result);
    station_move.pending = 0U;
}
/* 工位暂停只在四轮零速提交后完成，不把ACK或原移动取消当成暂停完成。 */
static void Com_CheckStationHoldDone(void)
{
    RunmapStatus status;
    if (!station_hold.pending || tx_count == COM_TX_SLOTS)
        return;
    Runmap_GetStatus(&status);
    if ((int32_t)(status.station_hold_done_id - station_hold.ticket) < 0)
        return;
    reply.seq = station_hold.seq;
    reply.run_id = station_hold.run_id;
    reply.station = station_hold.station;
    Com_Result(CHASSIS_DONE, CHASSIS_STATION_HOLD, status.station_hold_result);
    station_hold.pending = 0U;
}

/* 每次工位等待只通知一次；队列满时保留待通知条件，重连可通过GET_STATUS取回上下文。
 * 载荷3字节：route_id:u8、step_index:u16；事件序号由底盘生成，不当成请求应答。 */
static void Com_CheckArrived(void)
{
    RunmapStatus s;
    if (tx_count==COM_TX_SLOTS) return;
    Runmap_GetStatus(&s);
    if (s.state!=RUNMAP_STATION_WAIT || !s.station ||
        (s.run_id==arrived_run && s.station==arrived_station)) return;
    if (++arrived_seq==0U) arrived_seq=1U;
    reply.command=CHASSIS_ARRIVED; reply.seq=arrived_seq;
    reply.run_id=s.run_id; reply.station=s.station; reply.length=3U;
    reply.payload[0]=s.route_id==RUNMAP_ROUTE_START1 ? 1U : 2U;
    ChassisProtocol_WriteU16(reply.payload+1,s.step_index);
    Com_QueueReply();
    arrived_run=s.run_id; arrived_station=s.station;
}
/* HAL_BUSY保留原帧，DMA完成才释放在途槽；USART1协议发送只允许本任务使用。 */
static void Com_ProcessTx(void)
{
    if(tx_active) {
        if(huart1.gState!=HAL_UART_STATE_READY) return;
        tx_active=0U; tx_tail=(uint8_t)((tx_tail+1U)%COM_TX_SLOTS); tx_count--;
    }
    if(tx_count && huart1.gState==HAL_UART_STATE_READY &&
       UART_Send_Data(&huart1,tx_slots[tx_tail].bytes,tx_slots[tx_tail].length)==HAL_OK) tx_active=1U;
}
/* 每次执行非阻塞通信处理，先释放已完成DMA，再组帧和处理业务。 */
void Communication_Process(void)
{
    Com_ProcessTx(); Com_ProcessRx(); Com_CheckStopDone(); Com_CheckReleaseDone();
    Com_CheckStationMoveDone(); Com_CheckStationHoldDone(); Com_CheckArrived(); Com_ProcessTx();
}
/* 沿用原通信任务，10ms轮询；不增加业务超时、自动重发、视觉或路线放行。 */
void Communication_task(void *pvParameters)
{
    TickType_t last=xTaskGetTickCount();
    (void)pvParameters;
    for(;;) {
        Communication_Process();
        vTaskDelayUntil(&last,COM_TASK_PERIOD);
    }
}
