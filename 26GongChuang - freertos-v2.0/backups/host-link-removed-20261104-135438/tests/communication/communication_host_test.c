/* 电脑通信测试：复用CAN/编码器替身，真实编译通信业务、协议及Runmap，不烧录。 */
#define main base_runmap_test_main
#include "../runmap/runmap_host_test.c"
#undef main
#include "Communication_task.h"
#include "chassis_protocol.h"
#include "../../Appliaction/Communication_task.c"
#ifdef _WIN32
#include <io.h>
#include <fcntl.h>
#endif

UART_HandleTypeDef huart1={HAL_UART_STATE_READY};
static uint8_t wire[65536],dma_copy[CHASSIS_PROTOCOL_MAX_FRAME];
static uint8_t *dma_pointer;
static size_t wire_length;
static uint16_t dma_length;
static unsigned mock_busy,dma_checks;
static uint16_t test_seq;

/* 模拟DMA持有调用者缓存：不立即复制到输出，完成时检查在途数据没有被覆盖。 */
uint8_t UART_Send_Data(UART_HandleTypeDef *uart,uint8_t *data,uint16_t length)
{
    if(mock_busy || uart->gState!=HAL_UART_STATE_READY) return HAL_BUSY;
    dma_pointer=data;dma_length=length;memcpy(dma_copy,data,length);
    uart->gState=HAL_UART_STATE_BUSY_TX;
    return HAL_OK;
}
/* 只推进串口DMA，不推进运动任务，因此可验证ACK之后仍未真正处理STOP。 */
static void finish_dma(void)
{
    if(!dma_pointer)return;
    dma_checks++;
    if(memcmp(dma_copy,dma_pointer,dma_length)||wire_length+dma_length>sizeof(wire)){
        failures++;fprintf(stderr,"FAIL DMA buffer changed or output overflow\n");
    }else{
        memcpy(wire+wire_length,dma_pointer,dma_length);wire_length+=dma_length;
    }
    dma_pointer=NULL;huart1.gState=HAL_UART_STATE_READY;
}
/* 排空有限发送队列，不引入板上计时/重试功能。 */
static void pump(void)
{ for(unsigned i=0;i<100;i++){Communication_Process();finish_dma();} }
/* 逐字节或整包注入，随后覆盖原缓冲，确认ISR没有保存DMA原指针。 */
static uint16_t send_request(uint8_t command,const uint8_t *payload,uint16_t length,uint32_t run,uint8_t station,int split)
{
    ChassisFrame f={0};uint8_t bytes[CHASSIS_PROTOCOL_MAX_FRAME];
    f.command=command;f.seq=++test_seq;f.run_id=run;f.station=station;f.length=length;
    if(length)memcpy(f.payload,payload,length);
    uint16_t n=ChassisProtocol_Encode(&f,bytes,sizeof(bytes));
    if(split){for(unsigned i=0;i<n;i++){My_UART_Callback(bytes+i,1);Communication_Process();}}
    else My_UART_Callback(bytes,n);
    memset(bytes,0xCC,sizeof(bytes));
    pump();return f.seq;
}
/* 用同一协议解析输出，字节级独立互验另由Python端真实protocol.py完成。 */
static unsigned take(ChassisFrame out[64])
{
    ChassisParser p={0};unsigned count=0;
    for(size_t i=0;i<wire_length;i++){
        ChassisProtocol_Push(&p,wire[i]);
        while(count<64 && ChassisProtocol_Next(&p,&out[count]))count++;
    }
    check(p.used==0,"every response is a complete CRC-valid frame");
    wire_length=0;return count;
}
/* CRC、nonce、上下文回显、非法命令/载荷，以及初始状态的真实来源标志。 */
static void basic_tests(void)
{
    ChassisFrame f[64];uint8_t nonce[]={0x78,0x56,0x34,0x12};
    check(ChassisProtocol_CRC((const uint8_t*)"123456789",9)==0x29B1,"CCITT-FALSE standard vector");
    uint16_t seq=send_request(CHASSIS_PING,nonce,4,0x12345678U,6,1);
    check(take(f)==1&&f[0].command==CHASSIS_PONG&&f[0].seq==seq&&f[0].length==5&&
          !memcmp(f[0].payload,nonce,4)&&f[0].payload[4]==0&&f[0].run_id==0x12345678U&&f[0].station==6,
          "fragmented PING echoes nonce/context and marks real firmware source=0");
    seq=send_request(CHASSIS_GET_STATUS,NULL,0,99,7,0);
    check(take(f)==1&&f[0].seq==seq&&f[0].command==CHASSIS_STATUS&&f[0].length==26&&
          f[0].run_id==0&&f[0].station==0&&f[0].payload[0]==RUNMAP_READY&&f[0].payload[1]==0&&
          ChassisProtocol_ReadU16(f[0].payload+4)==0&&ChassisProtocol_ReadU16(f[0].payload+22)==0,
          "READY has no selected route, valid distance, heading, simulated marker or invented station");
    send_request(0x55,NULL,0,77,2,0);
    check(take(f)==1&&f[0].command==CHASSIS_NACK&&f[0].payload[0]==0x55&&f[0].payload[1]==2&&
          f[0].run_id==77&&f[0].station==2,"unknown command NACK echoes its context");
    send_request(CHASSIS_PING,nonce,3,0,0,0);
    check(take(f)==1&&f[0].command==CHASSIS_NACK&&f[0].payload[1]==1,"bad PING payload receives BAD_LENGTH");
    send_request(CHASSIS_STOP,nonce,1,0,0,0);
    check(take(f)==1&&f[0].command==CHASSIS_NACK&&status().state==RUNMAP_READY,
          "bad STOP payload cannot stop or mutate motion state");
    check(Com_Scaled(500,100,INT16_MIN,INT16_MAX)==32767&&Com_Scaled(-500,100,INT16_MIN,INT16_MAX)==-32768,
          "speed reporting saturates without adding a physical speed cap");
    check(Com_Scaled(1.5f,1,INT32_MIN,INT32_MAX)==2&&Com_Scaled(-1.5f,1,INT32_MIN,INT32_MAX)==-2&&
          Com_Scaled(NAN,1,INT32_MIN,INT32_MAX)==0&&Com_Scaled(INFINITY,1,INT32_MIN,INT32_MAX)==INT32_MAX,
          "integer rounding, NaN and overflow conversions are defined");
}
/* READY和已STOPPED都必须等待本次运动处理；ACK与DONE的seq/上下文一致。 */
static void stop_tests(void)
{
    ChassisFrame f[64];
    for(unsigned i=0;i<2;i++){
        uint16_t seq=send_request(CHASSIS_STOP,NULL,0,321,3,0);
        check(take(f)==1&&f[0].command==CHASSIS_ACK&&f[0].seq==seq,
              "STOP only ACKs before the movement task handles its fresh request");
        uint16_t busy=send_request(CHASSIS_STOP,NULL,0,321,3,0);
        check(take(f)==1&&f[0].command==CHASSIS_NACK&&f[0].seq==busy&&f[0].payload[1]==3,
              "one pending STOP is retained, another reports BUSY rather than overwriting it");
        update();pump();
        check(take(f)==1&&f[0].command==CHASSIS_DONE&&f[0].seq==seq&&f[0].run_id==321&&f[0].station==3&&
              f[0].payload[0]==CHASSIS_STOP&&f[0].payload[1]==0&&stopped(),
              "matching DONE follows actual four-wheel zero submission, even for repeated stopped-state requests");
    }
    set_test_legs(300,70);Xreadangle.Yaw=37;start_route();
    send_request(CHASSIS_GET_STATUS,NULL,0,0,0,0);
    check(take(f)==1&&f[0].payload[1]==2&&ChassisProtocol_ReadU16(f[0].payload+4)==runmap_route_count&&
          ChassisProtocol_ReadU16(f[0].payload+22)==3&&ChassisProtocol_ReadU32(f[0].payload+16)==3700,
          "C enum START2=0 maps to wire route 2 with valid current origin and heading");
    tick+=RUNMAP_POSITION_FRESH_MS+1U;
    send_request(CHASSIS_GET_STATUS,NULL,0,0,0,0);
    check(take(f)==1&&ChassisProtocol_ReadU16(f[0].payload+22)==2,
          "aged current distance loses its valid bit without borrowing final_valid");
    fail_zero_addr=1;
    uint16_t seq=send_request(CHASSIS_STOP,NULL,0,9,4,0);take(f);
    update();pump();
    check(wire_length==0&&status().state==RUNMAP_STOPPED&&!stopped(),
          "STOPPED alone does not produce DONE while zero submission is still pending");
    fail_zero_addr=0;update();pump();
    check(take(f)==1&&f[0].command==CHASSIS_DONE&&f[0].seq==seq&&stopped(),
          "existing motor-task retry completion releases the original matching DONE");
}
/* 半包、粘包、DMA忙和接收溢出不应破坏后续帧或覆盖在途缓存。 */
static void buffering_tests(void)
{
    ChassisFrame f[64];uint8_t nonce[4],noise[512];
    memset(noise,0x11,sizeof(noise));mock_busy=1;
    for(unsigned i=0;i<12;i++){
        ChassisProtocol_WriteU32(nonce,i);send_request(CHASSIS_PING,nonce,4,0,0,0);
    }
    check(wire_length==0&&tx_count==COM_TX_SLOTS,"HAL_BUSY preserves queued replies and backpressures RX parsing");
    mock_busy=0;pump();
    unsigned n=take(f);int ordered=n==12;
    for(unsigned i=0;i<n;i++)if(f[i].command!=CHASSIS_PONG||ChassisProtocol_ReadU32(f[i].payload)!=i)ordered=0;
    check(ordered,"twelve coalesced replies survive DMA busy with payloads and order intact");
    My_UART_Callback(noise,512);My_UART_Callback(noise,512);My_UART_Callback(noise,512);pump();
    ChassisProtocol_WriteU32(nonce,123);send_request(CHASSIS_PING,nonce,4,0,0,0);
    check(take(f)==1&&ChassisProtocol_ReadU32(f[0].payload)==123,"RX overflow discards the damaged batch and accepts the next good frame");
    check(dma_checks>10&&failures==0,"DMA pointers remained valid and unchanged through every completion");
}
/* 协议真实平移计数不包含0距离工位动作，且另一路线映射为1。 */
static void counter_tests(void)
{
    ChassisFrame f[64];
    stop_route();set_test_legs(RUNMAP_ARRIVAL_MM+12,70);
    runmap_route[0].turn_deg=0;runmap_route[1].point=runmap_route[0].point;runmap_route[1].turn_deg=0;
    start_route();advance(16);tick+=201;update();poll();update();update();
    send_request(CHASSIS_GET_STATUS,NULL,0,0,0,0);
    check(take(f)==1&&status().completed_legs==2&&ChassisProtocol_ReadU16(f[0].payload+20)==1,
          "STATUS completed_legs reports real translations, not stationary station actions");
    stop_route();Runmap_RequestStartRoute(RUNMAP_ROUTE_START1);update();poll();update();
    send_request(CHASSIS_GET_STATUS,NULL,0,0,0,0);
    check(take(f)==1&&f[0].payload[1]==1&&ChassisProtocol_ReadU16(f[0].payload+4)==runmap_route_start1_count,
          "selected START1 is wire route 1 with its own route count");
    stop_route();
}
/* 使用真实运动任务进入PROC1，验证主动到站通知、上下文校验、放行和STOP取消。 */
static void station_tests(void)
{
    ChassisFrame f[64];
    stop_route();set_test_legs(200,70);
    runmap_route[0].label="PROC1";runmap_route[0].turn_deg=90;
    start_route();advance(200);tick+=200;update();pump();
    RunmapStatus s=status();
    check(take(f)==1&&f[0].command==CHASSIS_ARRIVED&&f[0].run_id==s.run_id&&
          f[0].station==RUNMAP_STATION_PROC1&&f[0].length==3&&f[0].payload[0]==2&&
          ChassisProtocol_ReadU16(f[0].payload+1)==0,"ARRIVED is generated once from actual station waiting");
    pump();check(wire_length==0,"polling cannot duplicate an already queued arrival event");
    send_request(CHASSIS_GET_STATUS,NULL,0,0,0,0);
    check(take(f)==1&&f[0].payload[0]==RUNMAP_STATION_WAIT&&f[0].run_id==s.run_id&&
          f[0].station==s.station&&f[0].length==26,"unchanged STATUS payload reports real run/station for reconnect");
    send_request(CHASSIS_RELEASE,NULL,0,s.run_id+1,s.station,0);
    check(take(f)==1&&f[0].command==CHASSIS_NACK&&f[0].payload[1]==CHASSIS_WRONG_CONTEXT,
          "stale run cannot release the current station");
    uint16_t seq=send_request(CHASSIS_RELEASE,NULL,0,s.run_id,s.station,1);
    check(take(f)==1&&f[0].command==CHASSIS_ACK&&f[0].seq==seq&&
          status().state==RUNMAP_STATION_WAIT,"fragmented RELEASE ACK does not advance the motion task");
    send_request(CHASSIS_RELEASE,NULL,0,s.run_id,s.station,0);
    check(take(f)==1&&f[0].command==CHASSIS_NACK&&f[0].payload[1]==CHASSIS_BUSY,
          "a duplicate in-flight RELEASE cannot overwrite its first request");
    update();pump();
    check(take(f)==1&&f[0].command==CHASSIS_DONE&&f[0].seq==seq&&
          f[0].payload[0]==CHASSIS_RELEASE&&f[0].payload[1]==0&&status().state==RUNMAP_TURN,
          "RELEASE DONE follows actual resumption of the pending original turn");
    send_request(CHASSIS_RELEASE,NULL,0,s.run_id,s.station,0);
    check(take(f)==1&&f[0].command==CHASSIS_NACK&&f[0].payload[1]==CHASSIS_WRONG_CONTEXT,
          "replaying a completed RELEASE does not move a second time");

    stop_route();set_test_legs(200,70);runmap_route[0].label="PROC1";
    start_route();advance(200);tick+=200;update();pump();take(f);s=status();
    seq=send_request(CHASSIS_RELEASE,NULL,0,s.run_id,s.station,0);take(f);
    uint16_t stop_seq=send_request(CHASSIS_STOP,NULL,0,0,0,0);take(f);
    update();pump();unsigned count=take(f);int cancelled=0,stopped_done=0;
    for(unsigned i=0;i<count;i++){
        if(f[i].command==CHASSIS_DONE&&f[i].seq==seq&&f[i].payload[0]==CHASSIS_RELEASE&&
           f[i].payload[1]==CHASSIS_CANCELLED)cancelled=1;
        if(f[i].command==CHASSIS_DONE&&f[i].seq==stop_seq&&f[i].payload[0]==CHASSIS_STOP&&
           f[i].payload[1]==0)stopped_done=1;
    }
    check(cancelled&&stopped_done&&status().state==RUNMAP_STOPPED&&stopped(),
          "simultaneous STOP cancels RELEASE and completes both original request sequences");
}
/* QR真实协议路径：搜索中仍报告QR上下文，放行必须先停轮，之后才回DONE。 */
static void qr_station_tests(void)
{
    ChassisFrame f[64];RunmapStatus s;
    stop_route();set_test_legs(200,70);runmap_route[0].label="QR";
    runmap_route[0].hold_ms=0;runmap_route[0].turn_deg=0;
    start_route();advance(200);update();pump();
    check(take(f)==1&&f[0].command==CHASSIS_ARRIVED&&f[0].station==RUNMAP_STATION_QR,
          "QR arrival produces the real ARRIVED event before searching");
    tick+=QR_SCAN_WAIT_MS;poll();update();advance(0);s=status();
    send_request(CHASSIS_GET_STATUS,NULL,0,0,0,0);
    check(take(f)==1&&f[0].payload[0]==RUNMAP_QR_SEARCH&&f[0].station==RUNMAP_STATION_QR,
          "STATUS keeps its 26-byte layout while reporting QR_SEARCH and QR context");
    send_request(CHASSIS_RELEASE,(const uint8_t*)"452+321+156+312",15,s.run_id,s.station,1);
    check(take(f)==1&&f[0].command==CHASSIS_NACK&&f[0].payload[1]==CHASSIS_BAD_VALUE,
          "invalid QR task is rejected without releasing the route");
    uint16_t seq=send_request(CHASSIS_RELEASE,(const uint8_t*)"452+321+254+312",15,s.run_id,s.station,1);
    check(take(f)==1&&f[0].command==CHASSIS_ACK,"camera release with its CRC-protected task is accepted while searching");
    update();pump();check(wire_length==0&&stopped(),"QR release stops all wheels before DONE");
    update();pump();
    check(take(f)==1&&f[0].command==CHASSIS_DONE&&f[0].seq==seq&&f[0].payload[1]==0&&
          !strcmp(status().qr_task,"452+321+254+312")&&
          status().step_index==1,"QR DONE acknowledges actual continuation to the original next leg");
}

/* 工位新命令仍走原CRC、DMA和ACK/DONE路径，不在通信任务直接驱动轮子。 */
static void station_motion_protocol_tests(void)
{
    ChassisFrame frames[64];
    uint8_t payload[6];
    uint16_t seq, stop_seq;
    RunmapStatus anchor;
    stop_route();
    set_test_legs(200.0f, 70.0f);
    runmap_route[0].label = "PROC1";
    runmap_route[0].turn_deg = 0.0f;
    start_route();
    advance(200.0f);
    tick += 200U;
    update();
    pump();
    take(frames);
    anchor = status();
    ChassisProtocol_WriteU16(payload, 100U);
    ChassisProtocol_WriteU16(payload + 2, 0U);
    ChassisProtocol_WriteU16(payload + 4, 3000U);
    send_request(CHASSIS_STATION_MOVE, payload, 5U, anchor.run_id, anchor.station, 0);
    check(take(frames) == 1U && frames[0].command == CHASSIS_NACK &&
          frames[0].payload[1] == CHASSIS_BAD_LENGTH, "小步载荷必须完整6字节");
    seq = send_request(CHASSIS_STATION_MOVE, payload, 6U, anchor.run_id, anchor.station, 1);
    check(take(frames) == 1U && frames[0].command == CHASSIS_ACK &&
          status().state == RUNMAP_STATION_WAIT, "分包小步仅ACK，尚未执行运动");
    send_request(CHASSIS_STATION_MOVE, payload, 6U, anchor.run_id, anchor.station, 0);
    check(take(frames) == 1U && frames[0].command == CHASSIS_NACK &&
          frames[0].payload[1] == CHASSIS_BUSY, "第二个在途小步不能覆盖第一个序号");
    update();
    advance(0.0f);
    send_request(CHASSIS_GET_STATUS, NULL, 0U, 0U, 0U, 0);
    check(take(frames) == 1U && frames[0].payload[0] == RUNMAP_STATION_MOVE &&
          frames[0].length == 26U && frames[0].station == anchor.station,
          "精调沿用26字节状态，保留当前工位上下文");
    advance(11.0f);
    pump();
    check(take(frames) == 0U, "零速提交前后不把ACK误报为DONE");
    update();
    pump();
    check(take(frames) == 1U && frames[0].command == CHASSIS_DONE && frames[0].seq == seq &&
          frames[0].payload[0] == CHASSIS_STATION_MOVE && frames[0].payload[1] == 0U,
          "小步完成应答对应原命令和原序号");
    seq = send_request(CHASSIS_STATION_RETURN, payload + 4, 2U, anchor.run_id, anchor.station, 0);
    check(take(frames) == 1U && frames[0].command == CHASSIS_ACK, "返回载荷仅包含速度");
    update();
    advance(-11.0f);
    update();
    pump();
    check(take(frames) == 1U && frames[0].command == CHASSIS_DONE && frames[0].seq == seq &&
          frames[0].payload[0] == CHASSIS_STATION_RETURN && status().state == RUNMAP_STATION_WAIT &&
          near(status().x_mm, anchor.x_mm) && near(status().y_mm, anchor.y_mm),
          "返回DONE不放行路线，仍保留原到站位置");
    seq = send_request(CHASSIS_STATION_MOVE, payload, 6U, anchor.run_id, anchor.station, 0);
    take(frames);
    stop_seq = send_request(CHASSIS_STOP, NULL, 0U, 0U, 0U, 0);
    take(frames);
    update();
    pump();
    {
        unsigned count = take(frames);
        int cancelled = 0, stop_done = 0;
        for (unsigned i = 0; i < count; i++)
        {
            if (frames[i].command == CHASSIS_DONE && frames[i].seq == seq &&
                frames[i].payload[1] == CHASSIS_CANCELLED)
                cancelled = 1;
            if (frames[i].command == CHASSIS_DONE && frames[i].seq == stop_seq &&
                frames[i].payload[0] == CHASSIS_STOP)
                stop_done = 1;
        }
        check(cancelled && stop_done && stopped(), "STOP取消小步并分别完成两个请求的应答");
    }
}

/* 搜索在途时仍可接收暂停；两个命令分别按原序号完成，KEY2仍有最高优先级。 */
static void continuous_search_protocol_tests(void)
{
    ChassisFrame frames[64];
    uint8_t payload[4];
    uint16_t search_seq, hold_seq, stop_seq;
    RunmapStatus anchor;
    stop_route();
    set_test_legs(200.0f, 70.0f);
    runmap_route[0].label = "PROC1";
    runmap_route[0].turn_deg = 0.0f;
    start_route();
    advance(200.0f);
    tick += 200U;
    update();
    pump();
    take(frames);
    anchor = status();
    ChassisProtocol_WriteU16(payload, 200U);
    ChassisProtocol_WriteU16(payload + 2, 300U);
    send_request(CHASSIS_STATION_SEARCH, payload, 3U, anchor.run_id, anchor.station, 0);
    check(take(frames) == 1U && frames[0].payload[1] == CHASSIS_BAD_LENGTH,
          "连续搜索载荷必须完整4字节");
    send_request(CHASSIS_STATION_HOLD, payload, 1U, anchor.run_id, anchor.station, 0);
    check(take(frames) == 1U && frames[0].payload[1] == CHASSIS_BAD_LENGTH,
          "工位暂停只接受空载荷");
    ChassisProtocol_WriteU16(payload, 0U);
    send_request(CHASSIS_STATION_SEARCH, payload, 4U, anchor.run_id, anchor.station, 0);
    check(take(frames) == 1U && frames[0].payload[1] == CHASSIS_BAD_VALUE,
          "零搜索边界不提交动作");
    ChassisProtocol_WriteU16(payload, 200U);
    search_seq = send_request(CHASSIS_STATION_SEARCH, payload, 4U, anchor.run_id, anchor.station, 1);
    check(take(frames) == 1U && frames[0].command == CHASSIS_ACK && frames[0].seq == search_seq,
          "分包连续搜索只返回ACK，不提前报告完成");
    update();
    shift_left(4.0f);
    hold_seq = send_request(CHASSIS_STATION_HOLD, NULL, 0U, anchor.run_id, anchor.station, 1);
    check(take(frames) == 1U && frames[0].command == CHASSIS_ACK && frames[0].seq == hold_seq,
          "搜索在途不阻塞工位暂停ACK");
    fail_zero_addr = 1U;
    update();
    update();
    pump();
    check(take(frames) == 0U, "零速发送失败时，搜索和暂停都不提前回DONE");
    fail_zero_addr = 0U;
    update();
    update();
    pump();
    {
        unsigned count = take(frames);
        check(count == 2U && frames[0].command == CHASSIS_DONE && frames[0].seq == search_seq &&
              frames[0].payload[0] == CHASSIS_STATION_SEARCH && frames[0].payload[1] == CHASSIS_CANCELLED &&
              frames[1].command == CHASSIS_DONE && frames[1].seq == hold_seq &&
              frames[1].payload[0] == CHASSIS_STATION_HOLD && frames[1].payload[1] == CHASSIS_OK,
              "原搜索回取消，工位暂停回成功，两者不混用序号和命令");
    }
    check(stopped() && status().state == RUNMAP_STATION_WAIT && status().station == anchor.station &&
          status().step_index == anchor.step_index, "暂停保持到站上下文与路线进度");

    search_seq = send_request(CHASSIS_STATION_SEARCH, payload, 4U, anchor.run_id, anchor.station, 0);
    take(frames);
    update();
    shift_left(17.0f);
    update();
    pump();
    check(take(frames) == 1U && frames[0].seq == search_seq && frames[0].payload[1] == CHASSIS_OK,
          "续搜仍按原到站边界停止并正确回DONE");
    search_seq = send_request(CHASSIS_STATION_SEARCH, payload, 4U, anchor.run_id, anchor.station, 0);
    take(frames);
    hold_seq = send_request(CHASSIS_STATION_HOLD, NULL, 0U, anchor.run_id, anchor.station, 0);
    take(frames);
    stop_seq = send_request(CHASSIS_STOP, NULL, 0U, 0U, 0U, 0);
    take(frames);
    update();
    pump();
    {
        int search_cancelled = 0, hold_cancelled = 0, stop_done = 0;
        unsigned count = take(frames);
        for (unsigned i = 0; i < count; i++)
        {
            if (frames[i].command != CHASSIS_DONE)
                continue;
            if (frames[i].seq == search_seq && frames[i].payload[1] == CHASSIS_CANCELLED)
                search_cancelled = 1;
            if (frames[i].seq == hold_seq && frames[i].payload[1] == CHASSIS_CANCELLED)
                hold_cancelled = 1;
            if (frames[i].seq == stop_seq && frames[i].payload[0] == CHASSIS_STOP && frames[i].payload[1] == 0U)
                stop_done = 1;
        }
        check(search_cancelled && hold_cancelled && stop_done && status().state == RUNMAP_STOPPED,
              "同周期全局STOP分别取消搜索和工位暂停，不误报局部暂停成功");
    }
}

/* stdin/stdout桥接供真实Python协议互验；不连接物理串口，也不输出PASS文本。 */
static int wire_bridge(void)
{
    uint8_t input[16];size_t n;
#ifdef _WIN32
    _setmode(_fileno(stdin),_O_BINARY);_setmode(_fileno(stdout),_O_BINARY);
#endif
    PID_Ctrl_Init();
    while((n=fread(input,1,sizeof(input),stdin))!=0){
        My_UART_Callback(input,(uint16_t)n);Communication_Process();update();pump();
    }
    pump();fwrite(wire,1,wire_length,stdout);
    return failures?1:0;
}
int main(int argc,char **argv)
{
    if(argc>1&&!strcmp(argv[1],"--wire"))return wire_bridge();
    PID_Ctrl_Init();basic_tests();stop_tests();buffering_tests();counter_tests();station_tests();qr_station_tests();
    station_motion_protocol_tests();
    continuous_search_protocol_tests();
    printf("%u communication checks and %u DMA completions, %u failures; no physical UART\n",checks,dma_checks,failures);
    return failures?1:0;
}
