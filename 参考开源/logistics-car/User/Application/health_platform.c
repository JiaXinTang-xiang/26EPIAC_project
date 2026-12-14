#include "health_platform.h"
#include "health_config.h"
#include "stm32h7xx_hal.h"
#include <stddef.h>

#define HEALTH_RECORD_MAGIC 0x484C5431UL
#define HEALTH_RECORD_VERSION 1U
static volatile HealthRetainedRecord_t retained __attribute__((section(".health_retained"), aligned(4)));
static HealthRetainedRecord_t boot_record;
static uint32_t boot_reset_flags;
static bool boot_record_valid;

static uint32_t HealthPlatform_Checksum(const HealthRetainedRecord_t *record)
{
    const uint8_t *bytes = (const uint8_t *)record;
    uint32_t hash = 2166136261UL;
    for (size_t i = 0U; i < offsetof(HealthRetainedRecord_t, checksum); ++i)
    {
        hash = (hash ^ bytes[i]) * 16777619UL;
    }
    return hash;
}

void HealthPlatform_EarlyInit(void)
{
    boot_reset_flags = RCC->RSR;
    boot_record_valid = false;
    boot_record = (HealthRetainedRecord_t){0};
    if ((boot_reset_flags & (RCC_RSR_PORRSTF | RCC_RSR_BORRSTF)) == 0U)
    {
        boot_record = retained;
        boot_record_valid = boot_record.magic == HEALTH_RECORD_MAGIC &&
            boot_record.version == HEALTH_RECORD_VERSION &&
            boot_record.checksum == HealthPlatform_Checksum(&boot_record);
    }
    /* 冷启动不读未初始化 SRAM4；按整字写入建立 ECC，再允许本次记录。
     * 暖复位也清除旧记录，但 boot_record 保留至下一次启动，支持稍后查询。 */
    volatile uint32_t *words = (volatile uint32_t *)&retained;
    for (size_t i = 0U; i < sizeof(retained) / sizeof(uint32_t); ++i)
    {
        words[i] = 0U;
    }
    __DSB();
    __HAL_RCC_CLEAR_RESET_FLAGS();
}

bool HealthPlatform_StartWatchdog(void)
{
#if HEALTH_IWDG_ENABLED
    /* CMSIS 寄存器适配集中于本文件；工程未携带 HAL IWDG 驱动。
     * 先启动 LSI/IWDG，再解锁配置，窗口关闭。调试暂停时冻结计数。 */
    DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1;
    IWDG1->KR = 0xCCCCU;
    IWDG1->KR = 0x5555U;
    IWDG1->PR = HEALTH_IWDG_PRESCALER_CODE;
    IWDG1->RLR = HEALTH_IWDG_RELOAD;
    IWDG1->WINR = IWDG_WINR_WIN;
    uint32_t start = HAL_GetTick();
    while (IWDG1->SR != 0U)
    {
        if ((uint32_t)(HAL_GetTick() - start) >= HEALTH_IWDG_READY_TIMEOUT_MS)
        {
            return false;
        }
    }
    IWDG1->KR = 0xAAAAU;
#endif
    return true;
}

void HealthPlatform_RefreshWatchdog(void)
{
#if HEALTH_IWDG_ENABLED
    IWDG1->KR = 0xAAAAU;
#endif
}

void HealthPlatform_SaveRecord(const HealthRetainedRecord_t *record)
{
    HealthRetainedRecord_t copy = *record;
    copy.magic = HEALTH_RECORD_MAGIC;
    copy.version = HEALTH_RECORD_VERSION;
    copy.checksum = HealthPlatform_Checksum(&copy);
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    retained.magic = 0U;
    __DMB();
    /* magic 最后提交，写到一半复位的记录会被校验拒绝。 */
    volatile uint32_t *destination = (volatile uint32_t *)&retained;
    const uint32_t *source = (const uint32_t *)&copy;
    for (size_t i = 1U; i < sizeof(copy) / sizeof(uint32_t); ++i)
    {
        destination[i] = source[i];
    }
    __DMB();
    retained.magic = HEALTH_RECORD_MAGIC;
    __DSB();
    __set_PRIMASK(primask);
}

bool HealthPlatform_GetBootRecord(uint32_t *reset_flags, HealthRetainedRecord_t *record)
{
    if (reset_flags != NULL)
    {
        *reset_flags = boot_reset_flags;
    }
    if (record != NULL)
    {
        *record = boot_record_valid ? boot_record : (HealthRetainedRecord_t){0};
    }
    return boot_record_valid;
}
