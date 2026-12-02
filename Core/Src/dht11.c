/*
 * DHT11 驱动 —— STM32 HAL 库版本
 * 所有外设操作均为 HAL 接口（HAL_GPIO_xxx / HAL_Delay），
 * 仅 DHT11_Init 里有 2 行直接配置内核 DWT 计数器（CMSIS，与所用固件库无关）。
 */
#include "dht11.h"

/* ============ 只改这两行就能换引脚 ============ */
#define DHT_PIN    GPIO_PIN_1
#define DHT_PORT   GPIOA
/* ============================================== */

/* 切成开漏输出：只主动拉低，释放时靠上拉变高，避免与传感器对拉
 * HAL 调用：HAL_GPIO_Init() */
static void DHT_SetOutput(void)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin   = DHT_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;   /* 开漏输出 */
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(DHT_PORT, &gpio);     /* HAL */
}

/* 切成输入：收数据时把总线交给 DHT11
 * HAL 调用：HAL_GPIO_Init() */
static void DHT_SetInput(void)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin  = DHT_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(DHT_PORT, &gpio);     /* HAL */
}

/*
 * 微秒级延时，用内核 DWT 周期计数器（CMSIS，不是标准库）
 * 不能用 HAL_Delay：它最小 1ms，而协议的时间单位是 us。
 * ticks = us * (SystemCoreClock / 1000000)，换主频不用改这里。
 */
static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);
    while ((DWT->CYCCNT - start) < ticks);
}

/* 等引脚变成指定电平；超时返回 0，防止传感器坏了把程序卡死
 * HAL 调用：HAL_GPIO_ReadPin() */
static uint8_t wait_level(GPIO_PinState level, uint32_t timeout_us)
{
    while (HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) != level)   /* HAL */
    {
        if (timeout_us-- == 0) return 0;
        delay_us(1);
    }
    return 1;
}

void DHT11_Init(void)
{
    /* ---- 下面 3 行是 CMSIS 内核寄存器，不是标准库，任何 HAL 工程都这么写 ---- */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    DWT->CYCCNT = 0;
    /* -------------------------------------------------------------------- */

    /* 总线空闲时保持高电平 */
    DHT_SetOutput();
    HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_SET);   /* HAL */
}

uint8_t DHT11_Read(uint8_t *temp, uint8_t *humi)
{
    uint8_t data[5] = {0};
    uint8_t i, j;

    /* ---- 阶段 A：主机拉低 18ms 叫醒传感器，然后释放 ---- */
    DHT_SetOutput();
    HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_RESET);  /* HAL */
    HAL_Delay(18);                                          /* HAL */
    HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_SET);    /* HAL */
    delay_us(30);

    /* ---- 阶段 B：切输入，等它应答（拉低 80us -> 拉高 80us）---- */
    DHT_SetInput();

    if (!wait_level(GPIO_PIN_RESET, 100)) return 1;
    if (!wait_level(GPIO_PIN_SET,   100)) return 2;
    if (!wait_level(GPIO_PIN_RESET, 100)) return 3;

    /* ---- 阶段 C：读 40 位（5 字节 x 8 位）---- */
    for (i = 0; i < 5; i++)
    {
        for (j = 0; j < 8; j++)
        {
            /* 每一位都以 50us 低电平开头，先等它变高 */
            if (!wait_level(GPIO_PIN_SET, 100)) return 4;

            /* 等 40us 再采样：此时还是高 = 1（高电平 70us），已变低 = 0（26~28us） */
            delay_us(40);

            data[i] <<= 1;
            if (HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) == GPIO_PIN_SET)  /* HAL */
            {
                data[i] |= 1;
                if (!wait_level(GPIO_PIN_RESET, 100)) return 5;
            }
        }
    }

    /* ---- 阶段 D：校验和 = 前 4 字节之和的低 8 位 ---- */
    if ((uint8_t)(data[0] + data[1] + data[2] + data[3]) != data[4])
        return 6;

    *humi = data[0];   /* data[1] 是湿度小数，DHT11 恒为 0 */
    *temp = data[2];   /* data[3] 是温度小数，DHT11 恒为 0 */
    return 0;
}