#include "debug_config.h"
#include "usb_debug.h"
#include "tx_service.h"
#include <errno.h>


static uint8_t USB_Debug_TxBuffer[APP_TX_DATA_SIZE];

uint16_t USB_Debug_Send(const uint8_t *data, uint16_t length)
{
    USBD_CDC_HandleTypeDef *cdc_handle;

    if ((data == NULL) || (length == 0U) ||
        (length > sizeof(USB_Debug_TxBuffer)) ||
        (hUsbDeviceHS.pClassData == NULL) ||
        (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED))
    {
        return 0U;
    }

    cdc_handle = (USBD_CDC_HandleTypeDef *)hUsbDeviceHS.pClassData;
    if (cdc_handle->TxState != 0U)
    {
        return 0U;
    }

    memcpy(USB_Debug_TxBuffer, data, length);
    if (CDC_Transmit_HS(USB_Debug_TxBuffer, length) != USBD_OK)
    {
        return 0U;
    }

    return length;
}

int _write(int file, char *ptr, int len)
{
    (void)file;

    if ((ptr == NULL) || (len <= 0))
    {
        return 0;
    }

#if DEBUG_PRINTF_TO_UART1
    int accepted = TxService_WriteLog(ptr, len);
    if (accepted < 0) errno = EAGAIN;
    return accepted;
#else
    if ((unsigned int)len <= sizeof(USB_Debug_TxBuffer))
    {
        (void)USB_Debug_Send((const uint8_t *)ptr, (uint16_t)len);
    }
#endif
    return len;
}
