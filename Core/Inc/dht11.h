#ifndef __DHT11_H
#define __DHT11_H

#include "main.h"

/*
 * DHT11 驱动 —— STM32 HAL 库版本
 * 适用：CubeMX 生成的 HAL 工程（STM32F1 / F4 均可）
 * 不适用：标准库（SPL）工程
 *
 * 接线：VCC  -> 3.3V
 *       DATA -> PA1（4 针裸片需在 DATA 与 3.3V 之间接 4.7k 上拉）
 *       GND  -> GND
 *
 * 用法：
 *   DHT11_Init();                        // 上电后调用一次
 *   uint8_t t, h;
 *   if (DHT11_Read(&t, &h) == 0) { ... } // 两次读取间隔 >= 1 秒
 *
 * 本文件用到的库函数（全部来自 HAL）：
 *   HAL_GPIO_Init / HAL_GPIO_ReadPin / HAL_GPIO_WritePin / HAL_Delay
 * 另有 2 行直接操作 Cortex-M 内核的 DWT 计数器（CMSIS，与 HAL/标准库无关）
 */

void DHT11_Init(void);

/*
 * 返回值：
 *   0  成功
 *   1  等不到 DHT11 拉低应答（没接线 / 没上拉 / 没供电）
 *   2  拉低后等不到拉高（供电不稳）
 *   3  数据起始位超时（型号不对，比如买成 DHT22）
 *   4  读位时等不到变高（上拉太弱 / 线太长）
 *   5  读位时等不到变低（同上）
 *   6  校验和错误（时序偏差）
 */
uint8_t DHT11_Read(uint8_t *temp, uint8_t *humi);

#endif