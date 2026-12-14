#ifndef TOOL_DELAY_H
#define TOOL_DELAY_H
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

extern void delay_init(void);
extern void delay_us(uint16_t nus);
extern void delay_ms(uint16_t nms);
extern void delay_ns(uint32_t nns);

#ifdef __cplusplus
}
#endif

#endif

