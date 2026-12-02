#include "delay.h"

/* ============================================================
 * 微秒/毫秒延时（不占用任何定时器）
 * 原理：用 Cortex-M3 内核自带的 DWT 周期计数器
 *      72MHz 下 1us = 72 个计数，比软件循环准，也不受中断影响
 * ============================================================ */

static uint8_t dwt_ready = 0;      /* DWT 是否已使能，只做一次 */

/* 使能 DWT 计数器（第一次调用时执行） */
static void dwt_enable(void)
{
    if (dwt_ready) return;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* 打开跟踪总开关 */
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;        /* 打开周期计数器 */
    DWT->CYCCNT       = 0;                             /* 清零 */

    dwt_ready = 1;
}

/* 微秒级延时 */
void delay_us(uint32_t us)
{
    uint32_t start, ticks;

    dwt_enable();

    start = DWT->CYCCNT;
    ticks = us * (SystemCoreClock / 1000000U);   /* 1us 需要多少个计数 */

    while ((DWT->CYCCNT - start) < ticks);
}

/* 毫秒级延时（循环调用 delay_us，不依赖 SysTick） */
void delay_ms(uint32_t ms)
{
    while (ms--)
    {
        delay_us(1000);
    }
}
