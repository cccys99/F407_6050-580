#include "mpu6050.h"

//HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c)
//{
//    uint8_t data;
//    HAL_StatusTypeDef status = HAL_OK; //创建一个状态变量

//    //发送硬件复位
//    data = 0x80;
//    status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_PWR_MGMT_1, 1, &data, 1, 100);
//    HAL_Delay(100);
//    
//    // 唤醒MPU6050
//    data = 0x01;
//    status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_PWR_MGMT_1, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
// 
//    // 设置采样率
//    data = 0x09;
//    status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_SMPLRT_DIV, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

//    // 配置陀螺仪和加速度计
//    data = 0x00;
//    status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

//  // 配置陀螺仪量程 ±250 好像小了如需在灵巧手上使用改大些
//    data = 0x00;
//    status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_GYRO_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

//    // 配置加速度计量程
//    data = 0x00;
//    status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_ACCEL_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

//    // 使能中断
//    data = 0x01;
//    status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_INT_ENABLE, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
//    
//    return status;
//}

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c)
{ 
  uint8_t data;
  HAL_StatusTypeDef status = HAL_OK; 

  // 1. 发送硬件复位
  data = 0x80;
  status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_PWR_MGMT_1, 1, &data, 1, 100);
  HAL_Delay(100);
  
  // 2. 唤醒MPU6050
  data = 0x01; // 使用 X轴陀螺仪作为时钟参考 (比默认内部时钟稳)
  status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_PWR_MGMT_1, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

  // 3. 设置采样率分频
  // Sample Rate = Gyroscope Output Rate / (1 + SMPLRT_DIV)
  // 目标 200Hz -> 1 + SMPLRT_DIV = 5 -> SMPLRT_DIV = 4
  // 这里的配置依赖于 DLPF 设置。
  data = 0x04; // 设为0，保持最高采样率
  status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_SMPLRT_DIV, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

  // 4. 配置 DLPF (低通滤波)
  // 0x00 = 260Hz Bandwidth (最灵敏，噪声最大)
  // 0x03 = 44Hz Bandwidth (比较平滑)
  // 建议先用 0x00 或 0x01，保留高频滑移特征
  data = 0x03; 
  status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

  // 5. 配置陀螺仪量程 (关键修改!)
  // 0x00 = ±250 dps
  // 0x08 = ±500 dps
  // 0x10 = ±1000 dps
  // 0x18 = ±2000 dps <--- 推荐用于机器人/手指
  data = 0x18; 
  status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_GYRO_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

  // 6. 配置加速度计量程
  // 0x00 = ±2g  (16384 LSB/g) <--- 保持高灵敏度用于摩擦检测
  // 0x08 = ±4g  (8192 LSB/g)
  // 0x10 = ±8g 
  // 0x18 = ±16g
  data = 0x00;
  status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_ACCEL_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

  // 7. 使能中断 (Data Ready)
  data = 0x01;
  status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_INT_ENABLE, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
  
  return status;
}

HAL_StatusTypeDef MPU6050_ReadAccel(I2C_HandleTypeDef *hi2c, int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buffer[6];

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, MPU6050_ACCEL_XOUT_H, 
                                                I2C_MEMADD_SIZE_8BIT, buffer, 6, 100);
    
    if (status == HAL_OK) //只有在成功时才拼接数据
    {
        *ax = (int16_t)((buffer[0] << 8) | buffer[1]);
        *ay = (int16_t)((buffer[2] << 8) | buffer[3]);
        *az = (int16_t)((buffer[4] << 8) | buffer[5]);
    }
    
    return status;
}

HAL_StatusTypeDef MPU6050_ReadGyro(I2C_HandleTypeDef *hi2c, int16_t *gx, int16_t *gy, int16_t *gz)
{
  uint8_t buffer[6];

  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, MPU6050_GYRO_XOUT_H, I2C_MEMADD_SIZE_8BIT, buffer, 6, 100);

  *gx = (int16_t)((buffer[0] << 8) | buffer[1]);
  *gy = (int16_t)((buffer[2] << 8) | buffer[3]);
  *gz = (int16_t)((buffer[4] << 8) | buffer[5]);

  return status;
}


