# 电脑测试，不加入Keil：提取真实按键/CAN函数，替换GPIO和HAL后验证事件顺序。
param([string]$Gcc = 'C:\msys64\ucrt64\bin\gcc.exe')
$ErrorActionPreference = 'Stop'
$projectRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$testTemp = New-Item -ItemType Directory -Path (Join-Path ([IO.Path]::GetTempPath()) ('runmap-events-' + [guid]::NewGuid().ToString('N')))

# 这里只提取函数体，不重新实现被测逻辑；源文件改变后测试自动使用新实现。
function Read-CFunction([string]$Source, [string]$Name) {
    $pattern = '(?m)^void\s+' + [regex]::Escape($Name) + '\([^;{}]*\)\s*\{'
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
$keyFunction = Read-CFunction $basicSource 'Key_task'
$basicHeader = Get-Content -LiteralPath (Join-Path $projectRoot 'Appliaction\Basic_task.h') -Raw -Encoding UTF8
$longPressDefine = [regex]::Match($basicHeader, '(?m)^#define\s+KEY1_ROUTE_LONG_PRESS_MS\s+\d+U?').Value
if (-not $longPressDefine) { throw 'Missing KEY1 long-press parameter' }
$keyStubs = @'
#include <stdint.h>
#include <stdio.h>
#include <setjmp.h>
typedef uint32_t TickType_t;
#define GPIO_PIN_RESET 0
#define KEY1_PRESS 1
#define KEY2_PRESS 2
#define KEY_TASK_PERIOD 10
#define pdMS_TO_TICKS(x) (x)
typedef enum {RUNMAP_ROUTE_START2=0,RUNMAP_ROUTE_START1} RunmapRouteId;
/* 每行：两键电平、该次扫描后累计短按/长按/停止次数；还测试tick回绕。 */
static unsigned keys[2048][5],key_count;
static unsigned key_index, starts, long_starts, stops, failures;
static TickType_t fake_tick=UINT32_MAX-500U;
static jmp_buf finished;
#define KEY1 keys[key_index][0]
#define KEY2 keys[key_index][1]
static TickType_t xTaskGetTickCount(void){return fake_tick;}
static void Runmap_RequestStart(void){starts++;}
static void Runmap_RequestStartRoute(RunmapRouteId route){
    if(route==RUNMAP_ROUTE_START1)long_starts++;else failures++;
}
static void Runmap_RequestStop(void){stops++;}
static void RGB_Control(int r,int g,int b){(void)r;(void)g;(void)b;}
static void vTaskDelayUntil(TickType_t *last,TickType_t period)
{
    *last+=period;fake_tick=*last;
    if(starts!=keys[key_index][2] || long_starts!=keys[key_index][3] || stops!=keys[key_index][4]){
        printf("FAIL key scan %u: short=%u long=%u stop=%u\n",key_index,starts,long_starts,stops);failures++;
    }
    if(++key_index==key_count)longjmp(finished,1);
}
static void scans(unsigned k1,unsigned k2,unsigned count,unsigned short_count,unsigned long_count,unsigned stop_count){
    while(count--){
        if(key_count>=2048)longjmp(finished,2);
        keys[key_count][0]=k1;keys[key_count][1]=k2;keys[key_count][2]=short_count;
        keys[key_count][3]=long_count;keys[key_count++][4]=stop_count;
    }
}
'@
$keyMain = @'
int main(void){
    unsigned n=(KEY1_ROUTE_LONG_PRESS_MS+KEY_TASK_PERIOD-1)/KEY_TASK_PERIOD;
    if(n<2||n>200)return 2;
    scans(1,1,2,0,0,0);
    scans(0,1,1,0,0,0);scans(1,1,2,0,0,0); /* 一帧抖动不启动 */
    scans(0,1,6,0,0,0);scans(1,1,1,0,0,0);scans(1,1,1,1,0,0); /* 短按只在松手后 */
    scans(0,1,2,1,0,0);scans(0,1,n-1,1,0,0);scans(0,1,1,1,1,0);
    scans(0,1,30,1,1,0);scans(1,1,2,1,1,0); /* 长按松手不补发短按 */
    scans(0,1,6,1,1,0);scans(0,0,1,1,1,0);scans(0,0,1,1,1,1);
    scans(0,1,n+10,1,1,1);scans(1,1,2,1,1,1); /* KEY2取消待定长按 */
    scans(0,1,6,1,1,1);scans(1,1,1,1,1,1);scans(1,1,1,2,1,1);
    scans(0,0,1,2,1,1);scans(0,0,1,2,1,2); /* 同时按时KEY2优先 */
    scans(0,1,n+10,2,1,2);scans(1,1,2,2,1,2);
    scans(0,1,2,2,1,2);scans(0,1,n-1,2,1,2);
    scans(0,0,1,2,1,2);scans(0,0,1,2,1,3); /* 长按门槛首帧KEY2也不发车 */
    scans(1,1,2,2,1,3);
    scans(0,1,2,2,1,3);scans(0,1,n-1,2,1,3);
    scans(1,1,1,2,1,3);scans(1,1,1,3,1,3); /* 门槛处已松手，不补算长按 */
    scans(0,1,2,3,1,3);scans(0,1,n-1,3,1,3);scans(0,1,1,3,2,3);
    scans(1,1,2,3,2,3);
    if(setjmp(finished)==0)Key_task(NULL);
    printf("%u key scans, %u failures; short/long selection, STOP priority and tick wrap\n",key_index,failures);
    return failures?1:0;
}
'@
Invoke-CRegression 'key-events' ($keyStubs + "`n" + $longPressDefine + "`n" + $keyFunction + "`n" + $keyMain)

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
