#include "mpu6050.h"

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t data;
    HAL_StatusTypeDef status = HAL_OK; //创建一个状态变量

    //发送硬件复位
    data = 0x80;
    status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_PWR_MGMT_1, 1, &data, 1, 100);
    HAL_Delay(100);
    
    // 唤醒MPU6050
    data = 0x01;
    status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_PWR_MGMT_1, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
 
    // 设置采样率
    data = 0x09;
    status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_SMPLRT_DIV, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    // 配置陀螺仪和加速度计
    data = 0x00;
    status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

  // 配置陀螺仪量程 ±250 好像小了如需在灵巧手上使用改大些
    data = 0x00;
    status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_GYRO_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    // 配置加速度计量程
    data = 0x00;
    status |= HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_ACCEL_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    // 使能中断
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

void MPU6050_ReadGyro(I2C_HandleTypeDef *hi2c, int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buffer[6];

    HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, MPU6050_GYRO_XOUT_H, I2C_MEMADD_SIZE_8BIT, buffer, 6, 100);

    *gx = (int16_t)((buffer[0] << 8) | buffer[1]);
    *gy = (int16_t)((buffer[2] << 8) | buffer[3]);
    *gz = (int16_t)((buffer[4] << 8) | buffer[5]);
}


