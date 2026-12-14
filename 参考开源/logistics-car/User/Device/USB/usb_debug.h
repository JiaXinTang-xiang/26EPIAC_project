#ifndef USB_DEBUG_H
#define USB_DEBUG_H

#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "usbd_core.h"
#include "usart.h"
#include <stddef.h>
#include <string.h>
#include <stdint.h>

extern USBD_HandleTypeDef hUsbDeviceHS;

uint16_t USB_Debug_Send(const uint8_t *data, uint16_t length);

int _write(int file, char *ptr, int len);

#endif
