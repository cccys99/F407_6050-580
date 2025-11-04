#include "bmp5_hal.h"
#include "spi.h" // 假设 CubeMX 生成的 SPI 句柄在 spi.h 中

/* 你的 SPI 句柄 (CubeMX 帮你生成的) */
extern SPI_HandleTypeDef hspi1; // 注意：改成你自己的 SPI 句柄，比如 hspi2

/* (可选) 你的微秒延时定时器句柄 */
// extern TIM_HandleTypeDef htim1; 

/**
 * @brief STM32 SPI 读函数 (修正版)
 */
int8_t bmp5_spi_read_hal(uint8_t reg_addr, uint8_t *reg_data, uint32_t length, void *intf_ptr)
{
    Bmp5_CS_t *cs = (Bmp5_CS_t*)intf_ptr;
    HAL_StatusTypeDef status;
    
    uint8_t tx_addr = reg_addr | 0x80; // 读操作：地址最高位置 1
    uint8_t dummy_tx = 0xFF;           // 虚拟(dummy)字节，用于在接收时产生时钟
    uint8_t dummy_rx;                  // 用于存放第一次接收到的垃圾字节

    HAL_GPIO_WritePin(cs->cs_port, cs->cs_pin, GPIO_PIN_RESET); // --- CS 拉低 ---

    /* 步骤 1: 发送寄存器地址, 接收到的第一个字节是无效的 */
    status = HAL_SPI_TransmitReceive(&hspi1, &tx_addr, &dummy_rx, 1, 100);
    
    if (status != HAL_OK)
    {
        HAL_GPIO_WritePin(cs->cs_port, cs->cs_pin, GPIO_PIN_SET); // 出错也要拉高 CS
        return -1; // 通信失败
    }

    /* 步骤 2: 循环发送 dummy 字节，以接收 'length' 个数据字节 */
    // (注意：博世驱动的 bmp5_init 会连续读两次，
    //  第一次读 CHIP_ID 是为了“唤醒” MISO 线，第二次才是真读)
    //  这个循环实现可以确保第二次真读时数据正确
    for (uint32_t i = 0; i < length; i++)
    {
        status = HAL_SPI_TransmitReceive(&hspi1, &dummy_tx, &reg_data[i], 1, 100);
        if (status != HAL_OK)
        {
             HAL_GPIO_WritePin(cs->cs_port, cs->cs_pin, GPIO_PIN_SET);
             return -1;
        }
    }

    HAL_GPIO_WritePin(cs->cs_port, cs->cs_pin, GPIO_PIN_SET); // --- CS 拉高 ---
    
    return 0; // 成功
}

/**
 * @brief STM32 SPI 写函数
 */
int8_t bmp5_spi_write_hal(uint8_t reg_addr, const uint8_t *reg_data, uint32_t length, void *intf_ptr) {
    Bmp5_CS_t *cs = (Bmp5_CS_t*)intf_ptr;
    HAL_StatusTypeDef status;

    uint8_t tx_addr = reg_addr & 0x7F; // 写操作：地址最高位清 0

    HAL_GPIO_WritePin(cs->cs_port, cs->cs_pin, GPIO_PIN_RESET); // --- CS 拉低 ---
    
    // 1. 发送寄存器地址
    status = HAL_SPI_Transmit(&hspi1, &tx_addr, 1, 100);
    if (status != HAL_OK) {
        HAL_GPIO_WritePin(cs->cs_port, cs->cs_pin, GPIO_PIN_SET);
        return -1;
    }

    // 2. 发送数据
    status = HAL_SPI_Transmit(&hspi1, (uint8_t*)reg_data, length, 100);
    
    HAL_GPIO_WritePin(cs->cs_port, cs->cs_pin, GPIO_PIN_SET); // --- CS 拉高 ---

    return (status == HAL_OK) ? 0 : -1;
}

/**
 * @brief STM32 微秒延时
 */
void bmp5_delay_us_hal(uint32_t period, void *intf_ptr) {
    /* * 你需要一个微秒延时。HAL_Delay() 是毫秒。
     * 最好的方法是使用一个 TIM 定时器。
     * * 简易方法 (不精确，但刚开始可以用)：
     */
    if (period < 1000) {
        // 粗略的软件延时
        volatile uint32_t delay = period * (SystemCoreClock / 1000000 / 5); // 估算
        while (delay--);
    } else {
        HAL_Delay(period / 1000); // 大于 1ms，用 HAL_Delay
    }
    
    /* * (推荐) TIM 定时器方法 (需在 CubeMX 中开启一个 TIM, 比如 TIM7):
     * __HAL_TIM_SET_COUNTER(&htim7, 0);
     * while (__HAL_TIM_GET_COUNTER(&htim7) < period);
     */
}

