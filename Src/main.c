/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include "mpu6050.h"
#include "bmp5.h"       // 包含官方驱动
#include "bmp5_hal.h"   // 包含刚写的HAL
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

#define ACCEL_SENSITIVITY 16384.0f //对应 ±2g
//#define GYRO_SENSITIVITY 131.0f //�?螺仪 ±2000 dps
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
int16_t ax, ay, az;
int16_t gx, gy, gz;
float AccX_g, AccY_g, AccZ_g;
float GyroX_dps, GyroY_dps, GyroZ_dps;

/* --- 新增：MPU6050 (手指 2 @ I2C2) --- */
  int16_t ax2, ay2, az2, gx2, gy2, gz2;
  float AccX_g2, AccY_g2, AccZ_g2;
  float GyroX_dps2, GyroY_dps2, GyroZ_dps2;

// 手指 1: 全部使用 hspi1
Bmp5_Hal_Config_t cs1 = { .hspi = &hspi1, .cs_port = GPIOC, .cs_pin = GPIO_PIN_4 };
Bmp5_Hal_Config_t cs2 = { .hspi = &hspi1, .cs_port = GPIOC, .cs_pin = GPIO_PIN_5 };
Bmp5_Hal_Config_t cs3 = { .hspi = &hspi1, .cs_port = GPIOB, .cs_pin = GPIO_PIN_0 };
Bmp5_Hal_Config_t cs4 = { .hspi = &hspi1, .cs_port = GPIOB, .cs_pin = GPIO_PIN_1 };

// 手指 2: 全部使用 hspi2
Bmp5_Hal_Config_t cs5 = { .hspi = &hspi2, .cs_port = GPIOF, .cs_pin = GPIO_PIN_2 };
Bmp5_Hal_Config_t cs6 = { .hspi = &hspi2, .cs_port = GPIOF, .cs_pin = GPIO_PIN_3 };
Bmp5_Hal_Config_t cs7 = { .hspi = &hspi2, .cs_port = GPIOF, .cs_pin = GPIO_PIN_4 };
Bmp5_Hal_Config_t cs8 = { .hspi = &hspi2, .cs_port = GPIOF, .cs_pin = GPIO_PIN_5 };

//定义设备结构�?(每个传感器一�?)
struct bmp5_dev dev_s1;
struct bmp5_dev dev_s2;
struct bmp5_dev dev_s3;
struct bmp5_dev dev_s4;
struct bmp5_dev dev_s5;
struct bmp5_dev dev_s6;
struct bmp5_dev dev_s7;
struct bmp5_dev dev_s8;

extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi2;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static int8_t set_config(struct bmp5_osr_odr_press_config *osr_odr_press_cfg, struct bmp5_dev *dev) {
    int8_t rslt;
    //struct bmp5_iir_config set_iir_cfg;
    rslt = bmp5_set_power_mode(BMP5_POWERMODE_STANDBY, dev);
    if (rslt != BMP5_OK) printf("Error: set_power_mode STANDBY failed\r\n");

    rslt = bmp5_get_osr_odr_press_config(osr_odr_press_cfg, dev);
    if (rslt != BMP5_OK) printf("Error: get_osr_odr failed\r\n");
  
    osr_odr_press_cfg->odr = BMP5_ODR_100_2_HZ;
    osr_odr_press_cfg->press_en = BMP5_ENABLE;
    osr_odr_press_cfg->osr_t = BMP5_OVERSAMPLING_2X;
    osr_odr_press_cfg->osr_p = BMP5_OVERSAMPLING_8X;
    rslt = bmp5_set_osr_odr_press_config(osr_odr_press_cfg, dev);
    if (rslt != BMP5_OK) printf("Error: set_osr_odr failed\r\n");
    
    struct bmp5_int_source_select int_source;
    int_source.drdy_en = BMP5_ENABLE;       // 启用 DRDY 标志
    int_source.fifo_full_en = BMP5_DISABLE; // (其他先禁�?)
    int_source.fifo_thres_en = BMP5_DISABLE;
    int_source.oor_press_en = BMP5_DISABLE;

    rslt = bmp5_int_source_select(&int_source, dev);
    if (rslt != BMP5_OK) printf("Error: bmp5_int_source_select failed\r\n");
    
    
    rslt = bmp5_set_power_mode(BMP5_POWERMODE_NORMAL, dev);
    if (rslt != BMP5_OK) printf("Error: set_power_mode NORMAL failed\r\n");
    
    return rslt;
}

//void I2C_Bus_Recovery(void)
//{
//    GPIO_InitTypeDef GPIO_InitStruct = {0};

//    HAL_I2C_DeInit(&hi2c1);
//    
//    __HAL_RCC_GPIOB_CLK_ENABLE();
//    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
//    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
//    GPIO_InitStruct.Pull = GPIO_PULLUP;
//    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
//    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

//    for(int i = 0; i < 9; i++)
//    {
//        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); // SCL = 0
//        HAL_Delay(1);
//        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   // SCL = 1
//        HAL_Delay(1);
//    }

//    MX_I2C1_Init();
//}

/**
 * @brief  通用的 I2C 总线恢复函数
 * @param  hi2c: I2C 句柄 (比如 &hi2c1 或 &hi2c2)
 * @retval None
 * @note   这个函数会关闭 I2C，手动模拟时钟，然后重新初始化 I2C。
 */
void I2C_Bus_Recovery(I2C_HandleTypeDef *hi2c)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_TypeDef* SCL_Port = NULL;
    GPIO_TypeDef* SDA_Port = NULL;
    uint16_t SCL_Pin = 0;
    uint16_t SDA_Pin = 0;

    // 判断是哪个I2C 获取正确的引脚
    if (hi2c->Instance == I2C1)
    {
        // I2C1 的引脚 (PB6, PB7)
        SCL_Port = GPIOB;
        SDA_Port = GPIOB;
        SCL_Pin = GPIO_PIN_6;
        SDA_Pin = GPIO_PIN_7;
        __HAL_RCC_GPIOB_CLK_ENABLE();
    }
    else if (hi2c->Instance == I2C2)
    {
        /* * ！！！注意！！！
         * F407 上的 I2C2 常用引脚是 PB10 (SCL) 和 PB11 (SDA)
         * 或者 PF1 (SCL) 和 PF0 (SDA)。
         * 请你务必检查你的 CubeMX 配置，并相应修改这里的引脚！
         * 我这里先假设你用的是 PB10 和 PB11。 改成PF0 SDA PF1SCL
        */
        SCL_Port = GPIOF;
        SDA_Port = GPIOF;
        SCL_Pin = GPIO_PIN_1;
        SDA_Pin = GPIO_PIN_0;
        __HAL_RCC_GPIOB_CLK_ENABLE();
    }
    else
    {
        return; // 不支持的 I2C
    }

    // --- 2. 关键：先关闭 I2C 外设 ---
    HAL_I2C_DeInit(hi2c);

    // --- 3. 把引脚设为 GPIO 输出 (开漏) ---
    GPIO_InitStruct.Pin = SCL_Pin | SDA_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD; // 开漏输出
    GPIO_InitStruct.Pull = GPIO_PULLUP;         // 靠上拉电阻拉高
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    // (假设 SCL 和 SDA 在同一个 GPIO Port)
    HAL_GPIO_Init(SCL_Port, &GPIO_InitStruct); 

    // --- 4. 手动在 SCL 上发 9 个时钟 ---
    for(int i = 0; i < 9; i++)
    {
        HAL_GPIO_WritePin(SCL_Port, SCL_Pin, GPIO_PIN_RESET); // SCL = 0
        HAL_Delay(1);
        HAL_GPIO_WritePin(SCL_Port, SCL_Pin, GPIO_PIN_SET);   // SCL = 1
        HAL_Delay(1);
    }
    
    // (可选：发送一个 I2C 停止位)
    HAL_GPIO_WritePin(SCL_Port, SCL_Pin, GPIO_PIN_SET);   // SCL = 1
    HAL_GPIO_WritePin(SDA_Port, SDA_Pin, GPIO_PIN_SET);   // SDA = 1

    // --- 5. 关键：重新初始化 I2C 外设 ---
    if (hi2c->Instance == I2C1)
    {
        MX_I2C1_Init(); // 重新初始化 I2C1
    }
    else if (hi2c->Instance == I2C2)
    {
        MX_I2C2_Init(); // 重新初始化 I2C2
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
    //int8_t rslt;
  struct bmp5_osr_odr_press_config osr_cfg_s1,osr_cfg_s2, osr_cfg_s3, osr_cfg_s4;
  struct bmp5_osr_odr_press_config osr_cfg_s5,osr_cfg_s6, osr_cfg_s7, osr_cfg_s8;
  struct bmp5_sensor_data data_s1,data_s2, data_s3, data_s4;
  struct bmp5_sensor_data data_s5,data_s6, data_s7, data_s8;
  uint8_t int_status_s1,int_status_s2, int_status_s3, int_status_s4;
  uint8_t int_status_s5,int_status_s6, int_status_s7, int_status_s8;
    
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_I2C2_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */

  dev_s1.read = bmp5_spi_read_hal;
  dev_s1.write = bmp5_spi_write_hal;
  dev_s1.delay_us = bmp5_delay_us_hal;
  dev_s1.intf = BMP5_SPI_INTF;
  dev_s1.intf_ptr = &cs1;

  dev_s2.read = bmp5_spi_read_hal;
  dev_s2.write = bmp5_spi_write_hal;
  dev_s2.delay_us = bmp5_delay_us_hal;
  dev_s2.intf = BMP5_SPI_INTF;
  dev_s2.intf_ptr = &cs2;

  dev_s3.read = bmp5_spi_read_hal;
  dev_s3.write = bmp5_spi_write_hal;
  dev_s3.delay_us = bmp5_delay_us_hal;
  dev_s3.intf = BMP5_SPI_INTF;
  dev_s3.intf_ptr = &cs3;

  dev_s4.read = bmp5_spi_read_hal;
  dev_s4.write = bmp5_spi_write_hal;
  dev_s4.delay_us = bmp5_delay_us_hal;
  dev_s4.intf = BMP5_SPI_INTF;
  dev_s4.intf_ptr = &cs4;
  
  dev_s5.read = bmp5_spi_read_hal;
  dev_s5.write = bmp5_spi_write_hal;
  dev_s5.delay_us = bmp5_delay_us_hal;
  dev_s5.intf = BMP5_SPI_INTF;
  dev_s5.intf_ptr = &cs5;
  
  dev_s6.read = bmp5_spi_read_hal;
  dev_s6.write = bmp5_spi_write_hal;
  dev_s6.delay_us = bmp5_delay_us_hal;
  dev_s6.intf = BMP5_SPI_INTF;
  dev_s6.intf_ptr = &cs6;
  
  dev_s7.read = bmp5_spi_read_hal;
  dev_s7.write = bmp5_spi_write_hal;
  dev_s7.delay_us = bmp5_delay_us_hal;
  dev_s7.intf = BMP5_SPI_INTF;
  dev_s7.intf_ptr = &cs7;
  
  dev_s8.read = bmp5_spi_read_hal;
  dev_s8.write = bmp5_spi_write_hal;
  dev_s8.delay_us = bmp5_delay_us_hal;
  dev_s8.intf = BMP5_SPI_INTF;
  dev_s8.intf_ptr = &cs8;

  uint8_t soft_reset_cmd = 0xB6;

  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs1);
  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs2);
  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs3);
  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs4);
  
  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs5);
  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs6);
  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs7);
  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs8);
  
  HAL_Delay(10); 
  set_config(&osr_cfg_s1, &dev_s1);
  set_config(&osr_cfg_s2, &dev_s2);
  set_config(&osr_cfg_s3, &dev_s3);
  set_config(&osr_cfg_s4, &dev_s4);
  
  set_config(&osr_cfg_s5, &dev_s5);
  set_config(&osr_cfg_s6, &dev_s6);
  set_config(&osr_cfg_s7, &dev_s7);
  set_config(&osr_cfg_s8, &dev_s8);
  
  /*
   * -----------------------------------------------------------------
   * MPU6050 (手指 1 @ I2C1) 初始化
   * -----------------------------------------------------------------
   */
  uint8_t ID1;
  HAL_StatusTypeDef status1;
    
  printf("\r\n--- MPU6050 (Finger 1 @ I2C1) Test ---\r\n");
  I2C_Bus_Recovery(&hi2c1); //调用新函数，传入 hi2c1

  status1 = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU6050_WHO_AM_I, 
                           I2C_MEMADD_SIZE_8BIT, &ID1, 1, 100);
    
  // (你的 MPU6050 地址是 0x69 / 0xD2)
  if (status1 == HAL_OK && (ID1 == 0x68 || ID1 == 0x69))
  {
      printf("Read OK. ID1 = 0x%02X\r\n", ID1);
      status1 = MPU6050_Init(&hi2c1);
      if (status1 == HAL_OK)
          printf("MPU6050 (Finger 1) Init OK.\r\n");
      else
          printf("Error: MPU6050 (Finger 1) Init Failed!\r\n");
  }
  else
  {
      printf("Error: MPU6050 (Finger 1) not found! Status=%d, ID=0x%02X\r\n", status1, ID1);
  }

  /*
   * -----------------------------------------------------------------
   * 新增：MPU6050 (手指 2 @ I2C2) 初始化
   * -----------------------------------------------------------------
   */
  uint8_t ID2;
  HAL_StatusTypeDef status2;
    
  printf("\r\n--- MPU6050 (Finger 2 @ I2C2) Test ---\r\n");
  I2C_Bus_Recovery(&hi2c2); // ！！！调用新函数，传入 hi2c2

  // (我们假设它的地址也是 0xD2)
  status2 = HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDR, MPU6050_WHO_AM_I, 
                           I2C_MEMADD_SIZE_8BIT, &ID2, 1, 100);
    
  if (status2 == HAL_OK && (ID2 == 0x68 || ID2 == 0x69))
  {
      printf("Read OK. ID2 = 0x%02X\r\n", ID2);
      status2 = MPU6050_Init(&hi2c2); // ！！！传入 hi2c2 句柄
      if (status2 == HAL_OK)
          printf("MPU6050 (Finger 2) Init OK.\r\n");
      else
          printf("Error: MPU6050 (Finger 2) Init Failed!\r\n");
  }
  else
  {
      printf("Error: MPU6050 (Finger 2) not found! Status=%d, ID=0x%02X\r\n", status2, ID2);
  }


/*  I2C Scanner
    printf("\r\n--- I2C Scanner Test ---\r\n");
    
    // 1. 恢复 I2C 总线
    I2C_Bus_Recovery(); 
  
    HAL_StatusTypeDef status;
    uint8_t found_device = 0;
  
    printf("Scanning I2C bus (PB6/PB7)...\r\n");

    // I2C 地址是从 0 �? 127
    for (uint8_t i = 0; i < 128; i++)
    {
        // HAL 库使�? 8 位地�?，所以左移一�?
        uint8_t i2c_addr = (i << 1); 

        // HAL_I2C_IsDeviceReady() 是一个专门用来�?�Ping”地�?的函�?
        // 它只发�?�地�?，看有没有人应答 (ACK)
        // 超时设短�?�? (10ms)
        status = HAL_I2C_IsDeviceReady(&hi2c1, i2c_addr, 3, 10); 

        if (status == HAL_OK)
        {
            // 找到了！
            printf("Found device at 7-bit address: 0x%02X (8-bit address: 0x%02X)\r\n", i, i2c_addr);
            found_device = 1;
        }
    }

    if (found_device == 0)
    {
        printf("No I2C devices found on this bus.\r\n");
        printf("Please check wiring and pull-up resistors.\r\n");
    }
    
    printf("--- Scan Complete ---\r\n");

    // 停在这里
    Error_Handler();
 */
  
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      int8_t rslt; 
  
      rslt = bmp5_get_interrupt_status(&int_status_s1, &dev_s1);
      if (rslt == BMP5_OK && (int_status_s1 & BMP5_INT_ASSERTED_DRDY))
      {
          bmp5_get_sensor_data(&data_s1, &osr_cfg_s1, &dev_s1);
      }

      rslt = bmp5_get_interrupt_status(&int_status_s2, &dev_s2);
      if (rslt == BMP5_OK && (int_status_s2 & BMP5_INT_ASSERTED_DRDY))
      {
          bmp5_get_sensor_data(&data_s2, &osr_cfg_s2, &dev_s2);
      }
      
      rslt = bmp5_get_interrupt_status(&int_status_s3, &dev_s3);
      if (rslt == BMP5_OK && (int_status_s3 & BMP5_INT_ASSERTED_DRDY))
      {
          bmp5_get_sensor_data(&data_s3, &osr_cfg_s3, &dev_s3);
      }
      
      rslt = bmp5_get_interrupt_status(&int_status_s4, &dev_s4);
      if (rslt == BMP5_OK && (int_status_s4 & BMP5_INT_ASSERTED_DRDY))
      {
          bmp5_get_sensor_data(&data_s4, &osr_cfg_s4, &dev_s4);
      }
      
      rslt = bmp5_get_interrupt_status(&int_status_s5, &dev_s5);
      if (rslt == BMP5_OK && (int_status_s5 & BMP5_INT_ASSERTED_DRDY))
      {
          bmp5_get_sensor_data(&data_s5, &osr_cfg_s5, &dev_s5);
      }
      
      rslt = bmp5_get_interrupt_status(&int_status_s6, &dev_s6);
      if (rslt == BMP5_OK && (int_status_s6 & BMP5_INT_ASSERTED_DRDY))
      {
          bmp5_get_sensor_data(&data_s6, &osr_cfg_s6, &dev_s6);
      }
      
      rslt = bmp5_get_interrupt_status(&int_status_s7, &dev_s7);
      if (rslt == BMP5_OK && (int_status_s7 & BMP5_INT_ASSERTED_DRDY))
      {
          bmp5_get_sensor_data(&data_s7, &osr_cfg_s7, &dev_s7);
      }
      
      rslt = bmp5_get_interrupt_status(&int_status_s8, &dev_s8);
      if (rslt == BMP5_OK && (int_status_s8 & BMP5_INT_ASSERTED_DRDY))
      {
          bmp5_get_sensor_data(&data_s8, &osr_cfg_s8, &dev_s8);
      }
      
      /* --- 读取 MPU6050 (手指 1 @ I2C1) --- */
      MPU6050_ReadAccel(&hi2c1, &ax, &ay, &az);
      AccX_g = ax / ACCEL_SENSITIVITY;
      AccY_g = ay / ACCEL_SENSITIVITY;
      AccZ_g = az / ACCEL_SENSITIVITY;
      // (如需陀螺仪，这里添加)
      // MPU6050_ReadGyro(&hi2c1, &gx, &gy, &gz);

      /* --- 读取 MPU6050 (手指 2 @ I2C2) --- */
      MPU6050_ReadAccel(&hi2c2, &ax2, &ay2, &az2); // ！！！使用 hi2c2
      AccX_g2 = ax2 / ACCEL_SENSITIVITY;
      AccY_g2 = ay2 / ACCEL_SENSITIVITY;
      AccZ_g2 = az2 / ACCEL_SENSITIVITY;

//      printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
//             data_s1.pressure,
//             data_s2.pressure,
//             data_s3.pressure,
//             data_s4.pressure,
//             AccX_g,
//             AccY_g,
//             AccZ_g);
      
//      printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
//             data_s5.pressure,
//             data_s6.pressure,
//             data_s7.pressure,
//             data_s8.pressure,
//             AccX_g,
//             AccY_g,
//             AccZ_g);

////打印8个气压传感器数据
//    printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
//           data_s1.pressure, // 手指 1
//           data_s2.pressure,
//           data_s3.pressure,
//           data_s4.pressure,
//           data_s5.pressure, // 手指 2
//           data_s6.pressure,
//           data_s7.pressure,
//           data_s8.pressure);
      
      // (4 个气压 + 3 个 IMU) + (4 个气压 + 3 个 IMU)
      printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
             data_s1.pressure, // 手指 1
             data_s2.pressure,
             data_s3.pressure,
             data_s4.pressure,
             AccX_g,
             AccY_g,
             AccZ_g,
             data_s5.pressure, // 手指 2
             data_s6.pressure,
             data_s7.pressure,
             data_s8.pressure,
             AccX_g2,
             AccY_g2,
             AccZ_g2);
      HAL_Delay(10);
          
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
