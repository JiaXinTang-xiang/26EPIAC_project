#include "fill_light.h"
#include "arm_config.h"
#include "main.h"

/* TIM8_CH2触发DMA2 Stream3 Channel7，直接写PD13的BSRR。
 * 一个WS2812位拆成8个等长时隙，保持原800kHz、GRB顺序和长短高电平。
 * TIM4仍提供舵机PWM，DMA传输期间CPU和CAN中断可继续工作。 */
#define LIGHT_SLOTS_PER_BIT 8U
#define LIGHT_FRAME_SLOTS (ARM_FILL_LIGHT_LED_COUNT * 24U * LIGHT_SLOTS_PER_BIT)
#define LIGHT_DATA_RATE 800000U
#define LIGHT_SET ((uint32_t)Servo2_Pin)
#define LIGHT_RESET ((uint32_t)Servo2_Pin << 16U)

static DMA_HandleTypeDef light_dma;
static uint32_t light_frame[LIGHT_FRAME_SLOTS];
static uint8_t light_ready;
static volatile uint8_t light_busy;

HAL_StatusTypeDef FillLight_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint32_t timer_clock = HAL_RCC_GetPCLK2Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE2) != RCC_HCLK_DIV1)
        timer_clock *= 2U;
    uint32_t slot_ticks = (timer_clock + LIGHT_DATA_RATE * LIGHT_SLOTS_PER_BIT / 2U) /
                          (LIGHT_DATA_RATE * LIGHT_SLOTS_PER_BIT);
    if (slot_ticks < 2U) return HAL_ERROR;

    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_TIM8_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    /* PD13从TIM4复用功能切换为GPIO，先置低再启用输出。 */
    Servo2_GPIO_Port->BSRR = LIGHT_RESET;
    gpio.Pin = Servo2_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(Servo2_GPIO_Port, &gpio);

    light_dma.Instance = DMA2_Stream3;
    light_dma.Init.Channel = DMA_CHANNEL_7;
    light_dma.Init.Direction = DMA_MEMORY_TO_PERIPH;
    light_dma.Init.PeriphInc = DMA_PINC_DISABLE;
    light_dma.Init.MemInc = DMA_MINC_ENABLE;
    light_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    light_dma.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    light_dma.Init.Mode = DMA_NORMAL;
    light_dma.Init.Priority = DMA_PRIORITY_HIGH;
    light_dma.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&light_dma) != HAL_OK) return HAL_ERROR;

    /* 168MHz时钟下26个计数为一个时隙，8个时隙约1.238us。 */
    TIM8->CR1 = 0U;
    TIM8->DIER = 0U;
    TIM8->PSC = 0U;
    TIM8->ARR = slot_ticks - 1U;
    TIM8->CCR2 = 1U;
    TIM8->CCMR1 = 0U;
    TIM8->CCER = 0U;
    TIM8->EGR = TIM_EGR_UG;
    TIM8->SR = 0U;
    light_ready = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef FillLight_SetColor(uint8_t red, uint8_t green, uint8_t blue, uint8_t brightness)
{
    if (!light_ready) return HAL_ERROR;

    /* 防止两个任务同时改写DMA缓冲区，关中断仅用于抢占标志。 */
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    if (light_busy)
    {
        __set_PRIMASK(saved);
        return HAL_BUSY;
    }
    light_busy = 1U;
    __set_PRIMASK(saved);

    /* 沿用F103的亮度换算及GRB发送顺序。 */
    uint8_t grb[3] = {
        (uint8_t)(((uint16_t)green * brightness + 127U) / 255U),
        (uint8_t)(((uint16_t)red * brightness + 127U) / 255U),
        (uint8_t)(((uint16_t)blue * brightness + 127U) / 255U)
    };
    uint32_t index = 0U;
    for (uint16_t led = 0U; led < ARM_FILL_LIGHT_LED_COUNT; ++led)
    {
        for (uint8_t color = 0U; color < 3U; ++color)
        {
            for (uint8_t bit = 0U; bit < 8U; ++bit)
            {
                /* 0码高约0.31us，1码高约0.77us，接近原F103时序。 */
                uint8_t high_slots = (grb[color] & (0x80U >> bit)) ? 5U : 2U;
                for (uint8_t slot = 0U; slot < LIGHT_SLOTS_PER_BIT; ++slot)
                    light_frame[index++] = slot < high_slots ? LIGHT_SET : LIGHT_RESET;
            }
        }
    }

    HAL_StatusTypeDef result = HAL_DMA_Start(&light_dma, (uint32_t)light_frame,
                                            (uint32_t)&Servo2_GPIO_Port->BSRR, LIGHT_FRAME_SLOTS);
    if (result == HAL_OK)
    {
        TIM8->CNT = 0U;
        TIM8->SR = 0U;
        TIM8->DIER = TIM_DIER_CC2DE;
        TIM8->CR1 = TIM_CR1_CEN;
        result = HAL_DMA_PollForTransfer(&light_dma, HAL_DMA_FULL_TRANSFER, 10U);
    }
    TIM8->DIER = 0U;
    TIM8->CR1 = 0U;
    if (result != HAL_OK && (light_dma.Instance->CR & DMA_SxCR_EN))
        (void)HAL_DMA_Abort(&light_dma);
    Servo2_GPIO_Port->BSRR = LIGHT_RESET;
    HAL_Delay(1U); /* 低电平复位并锁存整帧，灯珠随后保持颜色。 */
    light_busy = 0U;
    return result;
}

HAL_StatusTypeDef FillLight_On(void)
{
    return FillLight_SetBrightness(ARM_FILL_LIGHT_BRIGHTNESS);
}

HAL_StatusTypeDef FillLight_SetBrightness(uint8_t brightness)
{
    return FillLight_SetColor(ARM_FILL_LIGHT_RED, ARM_FILL_LIGHT_GREEN,
                              ARM_FILL_LIGHT_BLUE, brightness);
}

HAL_StatusTypeDef FillLight_Off(void)
{
    return FillLight_SetColor(0U, 0U, 0U, 0U);
}
