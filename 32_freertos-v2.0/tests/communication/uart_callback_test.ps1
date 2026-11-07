# 仅电脑：提取现有HAL回调本体，验证USART1启动前收集、HT忽略和其它口行为不变。
param([string]$Gcc='C:\msys64\ucrt64\bin\gcc.exe')
$ErrorActionPreference='Stop'
$root=[IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$source=Get-Content -LiteralPath (Join-Path $root 'boards\drv_uart.c') -Raw -Encoding UTF8
$match=[regex]::Match($source,'(?m)^void HAL_UARTEx_RxEventCallback\([^;{}]*\)\s*\{')
if(-not $match.Success){throw 'HAL UART callback missing'}
$cursor=$match.Index+$match.Length
$depth=1
while($depth -gt 0 -and $cursor -lt $source.Length){
    if($source[$cursor] -eq '{'){$depth++}
    if($source[$cursor] -eq '}'){$depth--}
    $cursor++
}
$callback=$source.Substring($match.Index,$cursor-$match.Index)
$stubs=@'
#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include <stddef.h>
typedef struct {unsigned Instance,event;} UART_HandleTypeDef;
typedef struct {void (*Callback_Function)(uint8_t*,uint16_t);uint8_t Rx_Buffer[512];uint16_t Rx_Buffer_Length;} Object;
static Object UART1_Manage_Object,UART2_Manage_Object,UART3_Manage_Object,UART4_Manage_Object,
              UART5_Manage_Object,UART6_Manage_Object;
#define USART1 1
#define USART2 2
#define USART3 3
#define UART4 4
#define UART5 5
#define USART6 6
#define HAL_UART_RXEVENT_HT 1
static bool init_finished;
static unsigned calls,rearms,bytes,failures,checks;
static void received(uint8_t *p,uint16_t n){(void)p;calls++;bytes+=n;}
static unsigned HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *u){return u->event;}
static int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u,uint8_t *p,uint16_t n){
    (void)u;(void)p;(void)n;rearms++;return 0;
}
static void check(int ok){checks++;if(!ok)failures++;}
'@
$main=@'
int main(void){
    UART_HandleTypeDef u={USART1,1};
    UART1_Manage_Object.Callback_Function=received;UART1_Manage_Object.Rx_Buffer_Length=512;
    HAL_UARTEx_RxEventCallback(&u,256);check(calls==0&&rearms==0);
    u.event=2;HAL_UARTEx_RxEventCallback(&u,19);check(calls==1&&rearms==1&&bytes==19);
    init_finished=true;u.event=1;HAL_UARTEx_RxEventCallback(&u,256);check(calls==1&&rearms==1);
    u.event=0;HAL_UARTEx_RxEventCallback(&u,512);check(calls==2&&rearms==2&&bytes==531);
    u.event=2;HAL_UARTEx_RxEventCallback(&u,7);check(calls==3&&rearms==3&&bytes==538);
    UART6_Manage_Object.Callback_Function=received;
    u.Instance=USART6;init_finished=false;HAL_UARTEx_RxEventCallback(&u,11);check(calls==3&&rearms==3);
    init_finished=true;HAL_UARTEx_RxEventCallback(&u,11);check(calls==4&&rearms==4);
    printf("%u UART callback checks, %u failures; host extraction only\n",checks,failures);
    return failures?1:0;
}
'@
$previousEncoding=$OutputEncoding
Push-Location -LiteralPath $root
try{
    $OutputEncoding=[Text.UTF8Encoding]::new($false)
    # GCC链接器不接受某些Windows中文绝对路径；使用项目内ASCII相对路径。
    $executable='tests/communication/uart_callback_test.exe'
    ($stubs+"`n"+$callback+"`n"+$main) | & $Gcc -std=c99 -Wall -Wextra -Werror -x c - -o $executable
    if($LASTEXITCODE -ne 0){throw 'HAL callback test compilation failed'}
    & ('.\'+$executable)
    if($LASTEXITCODE -ne 0){throw 'HAL callback regression failed'}
}finally{$OutputEncoding=$previousEncoding;Pop-Location}
