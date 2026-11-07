#include "tool_debug.h"

/* USART1已由二进制协议独占，printf不再混入该口；snprintf/OLED排版不受影响。
 * 后续文本日志请明确接入另一调试口，不要绕过通信模块的DMA队列。 */

#if defined(__CC_ARM) || defined(__ARMCC_VERSION)
/* Keil ARMCC / AC6: printf 调用 fputc，extern "C" 防止 C++ 命名冲突 */
#ifdef __cplusplus
extern "C" {
#endif
int fputc(int ch, FILE *f)
{
	(void)f;
	return ch;
}
#ifdef __cplusplus
}
#endif
#else
/* GCC (CubeIDE): printf 调用 __io_putchar */
int __io_putchar(int ch)
{
	return ch;
}
#endif
