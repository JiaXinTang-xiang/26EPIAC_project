# 电脑测试，不加入Keil：提取真实两板串口/CAN函数，用电脑替身验证事件顺序。
param([string]$Gcc = 'C:\msys64\ucrt64\bin\gcc.exe')
$ErrorActionPreference = 'Stop'
$projectRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$testTemp = New-Item -ItemType Directory -Path (Join-Path ([IO.Path]::GetTempPath()) ('runmap-events-' + [guid]::NewGuid().ToString('N')))

# 这里只提取函数体，不重新实现被测逻辑；源文件改变后测试自动使用新实现。
function Read-CFunction([string]$Source, [string]$Name) {
    $pattern = '(?m)^(?:static\s+)?(?:void|uint8_t)\s+' + [regex]::Escape($Name) + '\([^;{}]*\)\s*\{'
    $match = [regex]::Match($Source, $pattern)
    if (-not $match.Success) { throw "Function not found: $Name" }
    $depth = 1
    $cursor = $match.Index + $match.Length
    while ($depth -gt 0 -and $cursor -lt $Source.Length) {
        if ($Source[$cursor] -eq '{') { $depth++ }
        if ($Source[$cursor] -eq '}') { $depth-- }
        $cursor++
    }
    if ($depth -ne 0) { throw "Unbalanced function: $Name" }
    return $Source.Substring($match.Index, $cursor - $match.Index)
}

function Invoke-CRegression([string]$Name, [string]$Source) {
    $executable = Join-Path $testTemp.FullName ($Name + '.exe')
    $previousEncoding = $OutputEncoding
    try {
        $OutputEncoding = [Text.UTF8Encoding]::new($false)
        $Source | & $Gcc -std=c99 -Wall -Wextra -Werror -x c - -o $executable
        if ($LASTEXITCODE -ne 0) { throw "$Name compilation failed" }
        & $executable
        if ($LASTEXITCODE -ne 0) { throw "$Name checks failed" }
    } finally { $OutputEncoding = $previousEncoding }
}

$basicSource = Get-Content -LiteralPath (Join-Path $projectRoot 'Appliaction\Basic_task.c') -Raw -Encoding UTF8
if ($basicSource -match '\b(Key_task|KEY1|KEY2|Runmap_Request(Start\w*|Stop))\b') {
    throw 'Physical buttons must not send route commands through the scheduler'
}

$linkSource = Get-Content -LiteralPath (Join-Path $projectRoot 'Appliaction\Arm_link_task.c') -Raw -Encoding UTF8
$linkHeader = Get-Content -LiteralPath (Join-Path $projectRoot 'boards\arm_chassis_link.h') -Raw -Encoding UTF8
$linkTypes = [regex]::Match($linkHeader, '(?s)enum\s*\{\s*LINK_IDLE.*?\};').Value
if (-not $linkTypes) { throw 'Missing chassis serial protocol enum' }
$linkFresh = [regex]::Match($linkHeader, '(?m)^#define\s+LINK_FRESH_MS\s+\d+U?').Value
if (-not $linkFresh) { throw 'Missing serial heartbeat freshness limit' }
$linkFunctions = @('ChassisArmLink_IsArmReady','ChassisArmLink_Receive') | ForEach-Object { Read-CFunction $linkSource $_ }
$linkStubs = @'
#include <stdint.h>
#include <stdio.h>

typedef enum { RUNMAP_READY, RUNMAP_FORWARD, RUNMAP_STOPPED, RUNMAP_DONE, RUNMAP_QR_WAIT, RUNMAP_ARM_WAIT } RunmapState;
typedef struct { RunmapState state; uint8_t arm_station; } RunmapStatus;
typedef enum { RUNMAP_ROUTE_START2, RUNMAP_ROUTE_START1 } RunmapRouteId;

static uint32_t task_id;
static uint8_t idle_seen, route_started, completed;
static volatile uint32_t arm_idle_tick;
static volatile uint8_t arm_idle_current;
static volatile uint32_t setup_still_tick;
static volatile uint8_t setup_still_seen;
static uint32_t fake_tick;
static uint32_t HAL_GetTick(void) { return fake_tick; }
static unsigned checks, failures, starts, stops, qr_releases, station_releases, can_start;
static RunmapRouteId last_route;
static uint32_t nudge_id, stopped_nudge;
static uint8_t nudge_direction, nudge_ticks;
static void Runmap_RequestNudge(uint32_t id, uint8_t direction, uint8_t ticks)
{
    nudge_id = id;
    nudge_direction = direction;
    nudge_ticks = ticks;
}
static void Runmap_StopNudge(uint32_t id) { stopped_nudge = id; }
static uint32_t drive_id, finished_drive;
static uint8_t drive_token;
static int8_t drive_forward, drive_left, drive_ccw;
static void Runmap_StartDrive(uint32_t id, uint8_t station) { (void)station; drive_id = id; }
static void Runmap_SetDriveSpeed(uint8_t token, int8_t forward, int8_t left, int8_t ccw)
{
    drive_token = token;
    drive_forward = forward;
    drive_left = left;
    drive_ccw = ccw;
}
static void Runmap_FinishDrive(uint32_t id) { finished_drive = id; }

static uint8_t Runmap_RequestArmStart(RunmapRouteId route)
{
    if (!can_start) return 0;
    starts++;
    last_route = route;
    return 1;
}
static void Runmap_RequestStop(void) { stops++; }
static void Runmap_RequestQrFinish(void) { qr_releases++; }
static void Runmap_RequestArmFinish(void) { station_releases++; }
static void check(int ok,const char *name)
{
    checks++;
    if (!ok) { failures++; printf("FAIL %s\n",name); }
}
'@
$linkMain = @'
int main(void)
{
    RunmapStatus status = {RUNMAP_READY,1};
    ChassisArmLink_Receive(LINK_START_ROUTE1,10,1,&status);
    check(!task_id && !starts,"start waits for arm idle handshake");
    check(!ChassisArmLink_IsArmReady(),"no heartbeat cannot start IMU calibration");
    ChassisArmLink_Receive(LINK_SETUP_STILL,0,0,&status);
    check(ChassisArmLink_IsArmReady() && !idle_seen,"setup heartbeat allows IMU calibration only");
    ChassisArmLink_Receive(LINK_SETUP_MOVE,20,0x43,&status);
    check(nudge_id == 20 && nudge_direction == 3 && nudge_ticks == 4,"setup direction and duration decoded");
    ChassisArmLink_Receive(LINK_SETUP_STOP,20,0,&status);
    check(stopped_nudge == 20,"setup stop targets the requested nudge");
    ChassisArmLink_Receive(LINK_DRIVE_START,21,0,&status);
    ChassisArmLink_Receive(LINK_DRIVE_SPEED,0x00EC32,21,&status);
    ChassisArmLink_Receive(LINK_DRIVE_FINISH,21,0,&status);
    check(drive_id == 21 && drive_token == 21 && drive_forward == 50 &&
          drive_left == -20 && drive_ccw == 0 && finished_drive == 21,
          "continuous drive start, signed velocities and finish are decoded");
    ChassisArmLink_Receive(LINK_IDLE,0,0,&status);
    check(ChassisArmLink_IsArmReady(),"fresh arm idle opens calibration gate");
    fake_tick += LINK_FRESH_MS + 1U;
    check(!ChassisArmLink_IsArmReady(),"stale idle cannot authorize calibration");
    ChassisArmLink_Receive(LINK_IDLE,0,0,&status);
    ChassisArmLink_Receive(LINK_NOT_READY,0,0,&status);
    check(!ChassisArmLink_IsArmReady(),"not-ready frame closes calibration gate immediately");
    ChassisArmLink_Receive(LINK_IDLE,0,0,&status);
    ChassisArmLink_Receive(LINK_START_ROUTE1,10,1,&status);
    check(!task_id && !starts,"start not accepted while motion task refuses launch");
    can_start = 1;
    ChassisArmLink_Receive(LINK_START_ROUTE1,10,1,&status);
    check(task_id == 10 && starts == 1 && last_route == RUNMAP_ROUTE_START1,"panel route 1 maps to start 1");
    status.state = RUNMAP_FORWARD;
    ChassisArmLink_Receive(LINK_START_ROUTE1,10,1,&status);
    ChassisArmLink_Receive(LINK_STOP,9,1,&status);
    check(starts == 1 && stops == 0,"duplicate start and wrong-job stop ignored");
    ChassisArmLink_Receive(LINK_STOP,10,1,&status);
    check(stops == 1,"panel stop requests wheel stop for active job");
    status.state = RUNMAP_STOPPED;
    ChassisArmLink_Receive(LINK_STOP,10,1,&status);
    ChassisArmLink_Receive(LINK_TRAVEL_READY,10,1,&status);
    check(stops == 1 && station_releases == 1,"repeated stop does not reset wheel-stop confirmation");
    status.state = RUNMAP_DONE;
    completed = 1;
    ChassisArmLink_Receive(LINK_IDLE,0,0,&status);
    ChassisArmLink_Receive(LINK_STOP,11,1,&status);
    ChassisArmLink_Receive(LINK_START,11,1,&status);
    check(completed && task_id == 11 && starts == 1,"stop before first start frame cancels the task ID");
    ChassisArmLink_Receive(LINK_IDLE,0,0,&status);
    ChassisArmLink_Receive(LINK_START,12,1,&status);
    check(task_id == 12 && starts == 2 && last_route == RUNMAP_ROUTE_START2,"panel route 2 maps to start 2");
    status.state = RUNMAP_QR_WAIT;
    ChassisArmLink_Receive(LINK_QR_READY,12,0,&status);
    check(qr_releases == 1,"panel route uses normal QR release");
    printf("%u panel route and stop dispatch checks, %u failures\n",checks,failures);
    return failures ? 1 : 0;
}
'@
Invoke-CRegression 'link-events' ($linkStubs + [char]10 + $linkTypes + [char]10 + $linkFresh + [char]10 + ($linkFunctions -join [char]10) + [char]10 + $linkMain)

$canSource = Get-Content -LiteralPath (Join-Path $projectRoot 'boards\drv_can.c') -Raw -Encoding UTF8
$canFunctions = @('CAN_Init','HAL_CAN_RxFifo0MsgPendingCallback','HAL_CAN_RxFifo1MsgPendingCallback') | ForEach-Object { Read-CFunction $canSource $_ }
$canStubs = @'
#include <stdint.h>
#include <stdio.h>
#include <stddef.h>
typedef enum {HAL_OK,HAL_ERROR} HAL_StatusTypeDef;
typedef struct {void *Instance;} CAN_HandleTypeDef;
typedef struct {unsigned Header;uint8_t Data[8];} Struct_CAN_Rx_Buffer;
typedef void (*CAN_Call_Back)(Struct_CAN_Rx_Buffer*);
typedef struct {
 CAN_HandleTypeDef *CAN_Handler;
 CAN_Call_Back Callback_Function;
 Struct_CAN_Rx_Buffer Rx_Buffer;
} Struct_CAN_Manage_Object;
#define CAN1 ((void*)11)
#define CAN2 ((void*)12)
#define CAN_FILTER(x) ((x)<<3)
#define CAN_FIFO_0 (0<<2)
#define CAN_FIFO_1 (1<<2)
#define CAN_STDID (0<<1)
#define CAN_EXTID (1<<1)
#define CAN_DATA_TYPE 0
#define CAN_IT_RX_FIFO0_MSG_PENDING 1
#define CAN_IT_RX_FIFO1_MSG_PENDING 2
#define CAN_FILTER_FIFO0 0
#define CAN_FILTER_FIFO1 1
static Struct_CAN_Manage_Object CAN1_Manage_Object,CAN2_Manage_Object;
static unsigned init_finished,checks,failures,filters,disabled,enabled,started,pops,business_calls;
static unsigned last_fifo;
static HAL_StatusTypeDef start_result=HAL_OK,rx_result=HAL_OK;
static void check(int ok,const char *name){checks++;if(!ok){failures++;printf("FAIL %s\n",name);}}
static void business(Struct_CAN_Rx_Buffer *p){(void)p;business_calls++;}
static void disable_it(CAN_HandleTypeDef *h,unsigned flags){
 (void)h;check(flags==3 && !filters && !started && !enabled,"disable notifications first");disabled++;
}
static void enable_it(CAN_HandleTypeDef *h,unsigned flags){
 (void)h;check(flags==3 && disabled==1 && filters==3 && started==1,"enable only after start and filters");enabled++;
}
#define __HAL_CAN_DISABLE_IT(h,f) disable_it(h,f)
#define __HAL_CAN_ENABLE_IT(h,f) enable_it(h,f)
static void can_filter_mask_config(CAN_HandleTypeDef *h,uint8_t o,uint32_t id,uint32_t mask){
 Struct_CAN_Manage_Object *obj=h->Instance==CAN1?&CAN1_Manage_Object:&CAN2_Manage_Object;
 (void)o;(void)id;(void)mask;
 check(disabled==1 && !enabled && !started && obj->CAN_Handler==h && obj->Callback_Function==business,
       "register callback before filters and receiving");filters++;
}
static HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h){
 (void)h;check(disabled==1 && filters==3 && !enabled,"start after callback and filters");started++;
 return start_result;
}
static HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h,unsigned fifo,unsigned *head,uint8_t *data){
 (void)h;pops++;last_fifo=fifo;*head=42;data[0]=0xC5;return rx_result;
}
'@
$canMain = @'
int main(void){
 CAN_HandleTypeDef handles[2]={{CAN1},{CAN2}};
 for(unsigned bus=0;bus<2;bus++){
   for(unsigned fail=0;fail<2;fail++){
     filters=disabled=enabled=started=0;start_result=fail?HAL_ERROR:HAL_OK;
     CAN_Init(&handles[bus],business);
     check(enabled==(fail?0U:1U),"failed HAL start leaves receive notification disabled");
   }
   for(unsigned fifo=0;fifo<2;fifo++){
     void (*receive)(CAN_HandleTypeDef*)=fifo?HAL_CAN_RxFifo1MsgPendingCallback:HAL_CAN_RxFifo0MsgPendingCallback;
     unsigned before=pops,handled=business_calls;
     init_finished=0;rx_result=HAL_OK;
     for(unsigned i=0;i<3;i++)receive(&handles[bus]);
     check(pops==before+3 && business_calls==handled && last_fifo==fifo,
           "startup frames are removed from either CAN FIFO without business dispatch");
     init_finished=1;receive(&handles[bus]);
     check(pops==before+4 && business_calls==handled+1,"initialized receive dispatches once");
     rx_result=HAL_ERROR;receive(&handles[bus]);
     check(pops==before+5 && business_calls==handled+1,"failed FIFO read never dispatches stale data");
   }
 }
 printf("%u CAN initialization/receive checks, %u failures\n",checks,failures);
 return failures?1:0;
}
'@
Invoke-CRegression 'can-events' ($canStubs + "`n" + ($canFunctions -join "`n") + "`n" + $canMain)
Write-Output "Computer-only executables: $($testTemp.FullName)"
