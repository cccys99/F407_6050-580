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
#define GYRO_SENSITIVITY  16.4f    // 对应 ±2000 dps (GYRO_CONFIG = 0x18)
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* --- 手指 1 变量 --- */
int16_t ax, ay, az;
int16_t gx, gy, gz;
float AccX_g, AccY_g, AccZ_g;
float GyroX_dps, GyroY_dps, GyroZ_dps;

/* --- 新增：MPU6050 (手指 2 @ I2C2) --- */
int16_t ax2, ay2, az2, gx2, gy2, gz2;
float AccX_g2, AccY_g2, AccZ_g2;
float GyroX_dps2, GyroY_dps2, GyroZ_dps2;

// 手指 1: 全部使用 hspi1
Bmp5_Hal_Config_t cs1 = { .hspi = &hspi1, .cs_port = GPIOC, .cs_pin = SPI1_CS1_Pin };
Bmp5_Hal_Config_t cs2 = { .hspi = &hspi1, .cs_port = GPIOC, .cs_pin = SPI1_CS2_Pin };
Bmp5_Hal_Config_t cs3 = { .hspi = &hspi1, .cs_port = GPIOB, .cs_pin = SPI1_CS3_Pin };
Bmp5_Hal_Config_t cs4 = { .hspi = &hspi1, .cs_port = GPIOB, .cs_pin = SPI1_CS4_Pin };

// 手指 2: 全部使用 hspi1
Bmp5_Hal_Config_t cs5 = { .hspi = &hspi1, .cs_port = GPIOF, .cs_pin = SPI1_CS5_Pin };
Bmp5_Hal_Config_t cs6 = { .hspi = &hspi1, .cs_port = GPIOF, .cs_pin = SPI1_CS6_Pin };
Bmp5_Hal_Config_t cs7 = { .hspi = &hspi1, .cs_port = GPIOF, .cs_pin = SPI1_CS7_Pin };
Bmp5_Hal_Config_t cs8 = { .hspi = &hspi1, .cs_port = GPIOF, .cs_pin = SPI1_CS8_Pin };

//定义设备结构体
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
static int8_t set_config(struct bmp5_osr_odr_press_config *osr_odr_press_cfg, struct bmp5_dev *dev) 
  {
    int8_t rslt;
    //struct bmp5_iir_config set_iir_cfg;
    rslt = bmp5_set_power_mode(BMP5_POWERMODE_STANDBY, dev);
    if (rslt != BMP5_OK) printf("Error: set_power_mode STANDBY failed\r\n");

    rslt = bmp5_get_osr_odr_press_config(osr_odr_press_cfg, dev);
    if (rslt != BMP5_OK) printf("Error: get_osr_odr failed\r\n");
  
    // 修改这里：将 100Hz 改为 240Hz (BMP5_ODR_240_HZ)
    // 为什么是240而不200？因为BMP580没有正好200的档位
    // 240Hz保证每次MCU来读的时候，数据都是新的值
    osr_odr_press_cfg->odr = BMP5_ODR_240_HZ;
    osr_odr_press_cfg->press_en = BMP5_ENABLE;
    
    osr_odr_press_cfg->osr_t = BMP5_OVERSAMPLING_1X;
    osr_odr_press_cfg->osr_p = BMP5_OVERSAMPLING_4X;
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

// --- I2C Scanner Function (新加的扫描器) ---
void I2C_Scan(I2C_HandleTypeDef *hi2c)
{
    printf("\r\n--- Scanning I2C Bus... ---\r\n");
    HAL_StatusTypeDef result;
    uint8_t i;
    uint8_t devices_found = 0;

    for (i = 1; i < 128; i++)
    {
        /* * HAL_I2C_IsDeviceReady 尝试发送地址并等待 ACK
         * 地址需要左移1位 (7-bit address -> 8-bit read/write address)
         * 尝试 2 次，超时 2ms
         */
        result = HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(i << 1), 2, 2);
        
        if (result == HAL_OK)
        {
            printf("Found Device at 0x%02X (7-bit: 0x%02X)\r\n", (i << 1), i);
            devices_found++;
        }
    }
    
    if (devices_found == 0)
    {
        printf("No I2C devices found.\r\n");
    }
    printf("--- Scan Complete ---\r\n\r\n");
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  struct bmp5_osr_odr_press_config osr_cfg_s1,osr_cfg_s2, osr_cfg_s3, osr_cfg_s4;
  struct bmp5_sensor_data data_s1,data_s2, data_s3, data_s4;
  uint8_t int_status_s1,int_status_s2, int_status_s3, int_status_s4;
// struct bmp5_osr_odr_press_config osr_cfg_s5,osr_cfg_s6, osr_cfg_s7, osr_cfg_s8;
// struct bmp5_sensor_data data_s5,data_s6, data_s7, data_s8;
// uint8_t int_status_s5,int_status_s6, int_status_s7, int_status_s8;
    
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
  /* USER CODE BEGIN 2 */
  
  I2C_Scan(&hi2c1);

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
  
//  dev_s5.read = bmp5_spi_read_hal;
//  dev_s5.write = bmp5_spi_write_hal;
//  dev_s5.delay_us = bmp5_delay_us_hal;
//  dev_s5.intf = BMP5_SPI_INTF;
//  dev_s5.intf_ptr = &cs5;
//  
//  dev_s6.read = bmp5_spi_read_hal;
//  dev_s6.write = bmp5_spi_write_hal;
//  dev_s6.delay_us = bmp5_delay_us_hal;
//  dev_s6.intf = BMP5_SPI_INTF;
//  dev_s6.intf_ptr = &cs6;
//  
//  dev_s7.read = bmp5_spi_read_hal;
//  dev_s7.write = bmp5_spi_write_hal;
//  dev_s7.delay_us = bmp5_delay_us_hal;
//  dev_s7.intf = BMP5_SPI_INTF;
//  dev_s7.intf_ptr = &cs7;
//  
//  dev_s8.read = bmp5_spi_read_hal;
//  dev_s8.write = bmp5_spi_write_hal;
//  dev_s8.delay_us = bmp5_delay_us_hal;
//  dev_s8.intf = BMP5_SPI_INTF;
//  dev_s8.intf_ptr = &cs8;

  uint8_t soft_reset_cmd = 0xB6;

  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs1);
  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs2);
  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs3);
  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs4);
  
//  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs5);
//  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs6);
//  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs7);
//  bmp5_spi_write_hal(0x7E, &soft_reset_cmd, 1, &cs8);
  
  HAL_Delay(10); 
  set_config(&osr_cfg_s1, &dev_s1);
  set_config(&osr_cfg_s2, &dev_s2);
  set_config(&osr_cfg_s3, &dev_s3);
  set_config(&osr_cfg_s4, &dev_s4);

//  set_config(&osr_cfg_s5, &dev_s5);
//  set_config(&osr_cfg_s6, &dev_s6);
//  set_config(&osr_cfg_s7, &dev_s7);
//  set_config(&osr_cfg_s8, &dev_s8);
   
// --- MPU6050 Init ---
  printf("Initializing MPU6050...\r\n");
  // 尝试初始化，不管扫描结果如何，试一次
  // 注意：如果你修改了 MPU6050_Init 里的地址，请确保和扫描结果一致
  // 默认通常是 0xD0 (0x68 << 1)
  if (HAL_OK == MPU6050_Init(&hi2c1)) {
      printf("MPU6050 Init OK.\r\n");
  } else {
      printf("MPU6050 Init Failed!\r\n");
      // 尝试读取 ID 看看是不是活的
      uint8_t id = 0;
      HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU6050_WHO_AM_I, 1, &id, 1, 100);
      printf("Read ID Register: 0x%02X\r\n", id);
  }

//  /*
//   * -----------------------------------------------------------------
//   * 新增：MPU6050 (手指 2 @ I2C2) 初始化
//   * -----------------------------------------------------------------
//   */
//  uint8_t ID2;
//  HAL_StatusTypeDef status2;
//    
//  printf("\r\n--- MPU6050 (Finger 2 @ I2C2) Test ---\r\n");
//  I2C_Bus_Recovery(&hi2c2); 

//  // (我们假设它的地址也是 0xD2)
//  status2 = HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDR, MPU6050_WHO_AM_I, 
//                           I2C_MEMADD_SIZE_8BIT, &ID2, 1, 100);
//    
//  if (status2 == HAL_OK && (ID2 == 0x68 || ID2 == 0x69))
//  {
//      printf("Read OK. ID2 = 0x%02X\r\n", ID2);
//      status2 = MPU6050_Init(&hi2c2);
//      if (status2 == HAL_OK)
//          printf("MPU6050 (Finger 2) Init OK.\r\n");
//      else
//          printf("Error: MPU6050 (Finger 2) Init Failed!\r\n");
//  }
//  else
//  {
//      printf("Error: MPU6050 (Finger 2) not found! Status=%d, ID=0x%02X\r\n", status2, ID2);
//  }
  
  uint32_t last_time = 0;
  uint32_t current_time = 0;
  // 200Hz (5ms)
  const uint32_t SAMPLE_PERIOD_MS = 5;
  
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    current_time = HAL_GetTick(); 
    if (current_time - last_time >= SAMPLE_PERIOD_MS)
      {
        last_time += SAMPLE_PERIOD_MS; // 这种写法�? last_time = current_time 更精准，无累计误�? 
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
        
//        rslt = bmp5_get_interrupt_status(&int_status_s5, &dev_s5);
//        if (rslt == BMP5_OK && (int_status_s5 & BMP5_INT_ASSERTED_DRDY))
//        {
//            bmp5_get_sensor_data(&data_s5, &osr_cfg_s5, &dev_s5);
//        }
//        
//        rslt = bmp5_get_interrupt_status(&int_status_s6, &dev_s6);
//        if (rslt == BMP5_OK && (int_status_s6 & BMP5_INT_ASSERTED_DRDY))
//        {
//            bmp5_get_sensor_data(&data_s6, &osr_cfg_s6, &dev_s6);
//        }
//        
//        rslt = bmp5_get_interrupt_status(&int_status_s7, &dev_s7);
//        if (rslt == BMP5_OK && (int_status_s7 & BMP5_INT_ASSERTED_DRDY))
//        {
//            bmp5_get_sensor_data(&data_s7, &osr_cfg_s7, &dev_s7);
//        }
//        
//        rslt = bmp5_get_interrupt_status(&int_status_s8, &dev_s8);
//        if (rslt == BMP5_OK && (int_status_s8 & BMP5_INT_ASSERTED_DRDY))
//        {
//            bmp5_get_sensor_data(&data_s8, &osr_cfg_s8, &dev_s8);
//        }
        
        /* --- 读取 MPU6050 (手指 1 @ I2C1) --- */
        if (HAL_OK == MPU6050_ReadAccel(&hi2c1, &ax, &ay, &az)) 
        {
          AccX_g = ax / ACCEL_SENSITIVITY;
          AccY_g = ay / ACCEL_SENSITIVITY;
          AccZ_g = az / ACCEL_SENSITIVITY;
        
        }
        else
        {
          AccX_g = 0.0f; 
          AccY_g = 0.0f; 
          AccZ_g = 0.0f;
        }
        
        if (HAL_OK == MPU6050_ReadGyro(&hi2c1, &gx, &gy, &gz)) 
        {
          GyroX_dps = gx / GYRO_SENSITIVITY;
          GyroY_dps = gy / GYRO_SENSITIVITY;
          GyroZ_dps = gz / GYRO_SENSITIVITY;        
        }
        else
        {
          GyroX_dps = 0.0f; 
          GyroY_dps = 0.0f; 
          GyroZ_dps = 0.0f;
        }


//        /* --- 读取 MPU6050 (手指 2 @ I2C2) --- */
//        MPU6050_ReadAccel(&hi2c2, &ax2, &ay2, &az2); // ！！！使�? hi2c2
//        AccX_g2 = ax2 / ACCEL_SENSITIVITY;
//        AccY_g2 = ay2 / ACCEL_SENSITIVITY;
//        AccZ_g2 = az2 / ACCEL_SENSITIVITY;
//        MPU6050_ReadGyro(&hi2c2, &gx2, &gy2, &gz2); 
//        GyroX_dps2 = gx2 / GYRO_SENSITIVITY;
//        GyroY_dps2 = gy2 / GYRO_SENSITIVITY;
//        GyroZ_dps2 = gz2 / GYRO_SENSITIVITY;
          
          
        // 格式: P1, P2, P3, P4, AccX, AccY, AccZ, GyroX, GyroY, GyroZ
        printf("%lu,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",
               (unsigned long)current_time,      // [0] 时间�? (关键�?)
               data_s1.pressure,  // [1] P1
               data_s2.pressure,  // [2] P2
               data_s3.pressure,  // [3] P3
               data_s4.pressure,  // [4] P4
               AccX_g,            // [5] Ax
               AccY_g,            // [6] Ay
               AccZ_g,            // [7] Az
               GyroX_dps,         // [8] Gx
               GyroY_dps,         // [9] Gy
               GyroZ_dps          // [10] Gz
               );
                        
//          printf("%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",
//                data_s5.pressure,
//                data_s6.pressure,
//                data_s7.pressure,
//                data_s8.pressure,
//                AccX_g2,
//                AccY_g2,
//                AccZ_g2,
//                GyroX_dps2,
//                GyroY_dps2,
//                GyroZ_dps2
//                );
      }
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
