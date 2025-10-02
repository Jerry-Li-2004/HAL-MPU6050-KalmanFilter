/*
 * MPU6050_custom.c
 *
 *  Created on: Apr 25, 2025
 *      Author: jerrylhm
 */

#include "MPU6050_custom.h"
#include <string.h>

void MPU6050_GYRO_Init(MPU6050_GYRO_HandleTypeDef *dev, I2C_HandleTypeDef *hi2c, uint8_t address)
{
    // Initialize device structure
    memset(dev, 0, sizeof(MPU6050_GYRO_HandleTypeDef));

    dev->i2c_handle = hi2c;
    dev->i2c_address = address;

    dev->sample_rate_div = 7;
    dev->dlpf_config = 0x03;

    dev->x_offset = 0;
    dev->y_offset = 0;
    dev->z_offset = 0;
    dev->accel_x_offset = 0;
    dev->accel_y_offset = 0;
    dev->accel_z_offset = 0;
    dev->roll = 0.0f;
    dev->pitch = 0.0f;
    dev->yaw = 0.0f;

    // Kalman filters initialization
    Kalman_Init(&dev->kalman_roll);
    Kalman_Init(&dev->kalman_pitch);

    // initialization
    uint8_t data;

    data = 0x01;
    HAL_I2C_Mem_Write(dev->i2c_handle, dev->i2c_address, MPU6050_PWR_MGMT_1, 1, &data, 1, 100);

    HAL_I2C_Mem_Write(dev->i2c_handle, dev->i2c_address, MPU6050_SMPLRT_DIV, 1, &dev->sample_rate_div, 1, 100);

    HAL_I2C_Mem_Write(dev->i2c_handle, dev->i2c_address, MPU6050_CONFIG, 1, &dev->dlpf_config, 1, 100);

    data = 0x18;
    HAL_I2C_Mem_Write(dev->i2c_handle, dev->i2c_address, MPU6050_GYRO_CONFIG, 1, &data, 1, 100);

    data = 0x00;
    HAL_I2C_Mem_Write(dev->i2c_handle, dev->i2c_address, MPU6050_ACCEL_CONFIG, 1, &data, 1, 100);

    data = 0x00;
    HAL_I2C_Mem_Write(dev->i2c_handle, dev->i2c_address, MPU6050_PWR_MGMT_2, 1, &data, 1, 100);

    dev->prev_time = HAL_GetTick();
}

void MPU6050_setTCAChannel(I2C_HandleTypeDef *hi2c, uint8_t i)
{
    uint8_t channel = 1 << i;
    HAL_I2C_Master_Transmit(hi2c, (0x70 << 1), &channel, 1, 1000);
}

bool MPU6050_GYRO_TestConnection(MPU6050_GYRO_HandleTypeDef *dev)
{
    uint8_t who_am_i;
    HAL_I2C_Mem_Read(dev->i2c_handle, dev->i2c_address, MPU6050_WHO_AM_I, 1, &who_am_i, 1, 100);
    return (who_am_i == 0x68);
}

void MPU6050_GYRO_Calibrate(MPU6050_GYRO_HandleTypeDef *dev, uint32_t num_samples)
{
    int32_t x_sum = 0, y_sum = 0, z_sum = 0;

    for (uint32_t i = 0; i < num_samples; i++)
    {
        int16_t x, y, z;
        MPU6050_GYRO_GetRawData(dev, &x, &y, &z);

        x_sum += x;
        y_sum += y;
        z_sum += z;
    }

    dev->x_offset = x_sum / num_samples;
    dev->y_offset = y_sum / num_samples;
    dev->z_offset = z_sum / num_samples;
}

void MPU6050_GYRO_EnhancedCalibrate(MPU6050_GYRO_HandleTypeDef *dev, uint32_t num_samples)
{
    int32_t x_sum = 0, y_sum = 0, z_sum = 0;
    int32_t x_sq_sum = 0, y_sq_sum = 0, z_sq_sum = 0;

    for (uint32_t i = 0; i < num_samples; i++)
    {
        int16_t x, y, z;
        MPU6050_GYRO_GetRawData(dev, &x, &y, &z);

        x_sum += x;
        y_sum += y;
        z_sum += z;

        HAL_Delay(5);
    }

    int32_t x_mean = x_sum / num_samples;
    int32_t y_mean = y_sum / num_samples;
    int32_t z_mean = z_sum / num_samples;

    for (uint32_t i = 0; i < num_samples; i++)
    {
        int16_t x, y, z;
        MPU6050_GYRO_GetRawData(dev, &x, &y, &z);

        x_sq_sum += (x - x_mean) * (x - x_mean);
        y_sq_sum += (y - y_mean) * (y - y_mean);
        z_sq_sum += (z - z_mean) * (z - z_mean);

        HAL_Delay(5);
    }

    float x_stddev = sqrtf(x_sq_sum / (float)num_samples);
    float y_stddev = sqrtf(y_sq_sum / (float)num_samples);
    float z_stddev = sqrtf(z_sq_sum / (float)num_samples);

    uint32_t valid_samples = 0;
    x_sum = y_sum = z_sum = 0;

    for (uint32_t i = 0; i < num_samples; i++)
    {
        int16_t x, y, z;
        MPU6050_GYRO_GetRawData(dev, &x, &y, &z);

        if (fabsf(x - x_mean) < 2 * x_stddev &&
            fabsf(y - y_mean) < 2 * y_stddev &&
            fabsf(z - z_mean) < 2 * z_stddev)
        {
            x_sum += x;
            y_sum += y;
            z_sum += z;
            valid_samples++;
        }

        HAL_Delay(5);
    }

    if (valid_samples > 0)
    {
        dev->x_offset = x_sum / valid_samples;
        dev->y_offset = y_sum / valid_samples;
        dev->z_offset = z_sum / valid_samples;
    }
}

void MPU6050_GYRO_Update(MPU6050_GYRO_HandleTypeDef *dev)
{
    int16_t gx, gy, gz;
    int16_t ax, ay, az;

    MPU6050_GYRO_GetRawData(dev, &gx, &gy, &gz);
    MPU6050_ACCEL_GetRawData(dev, &ax, &ay, &az);

    dev->accel_x = ax;
    dev->accel_y = ay;
    dev->accel_z = az;

    gx -= dev->x_offset;
    gy -= dev->y_offset;
    gz -= dev->z_offset;

    ax -= dev->accel_x_offset;
    ay -= dev->accel_y_offset;
    az -= dev->accel_z_offset;

    float gx_dps = gx / MPU6050_GYRO_SENSITIVITY_2000DPS;
    float gy_dps = gy / MPU6050_GYRO_SENSITIVITY_2000DPS;
    float gz_dps = gz / MPU6050_GYRO_SENSITIVITY_2000DPS;

    uint32_t current_time = HAL_GetTick();
    float dt = (current_time - dev->prev_time) / 1000.0f;
    dev->prev_time = current_time;

    float accel_roll, accel_pitch;
    MPU6050_ACCEL_GetAngles(dev, &accel_roll, &accel_pitch);

    dev->roll = Kalman_getAngle(&dev->kalman_roll, accel_roll, gx_dps, dt);
    dev->pitch = Kalman_getAngle(&dev->kalman_pitch, accel_pitch, gy_dps, dt);

    dev->yaw += gz_dps * dt;

    dev->yaw = fmodf(dev->yaw, 360.0f);
    dev->roll = fmodf(dev->roll, 360.0f);
    dev->pitch = fmodf(dev->pitch, 360.0f);

    if (dev->pitch < -180)
        dev->pitch += 360.0f;
    if (dev->pitch > 180)
        dev->pitch -= 360.0f;
}

float MPU6050_GetPitch(MPU6050_GYRO_HandleTypeDef *dev)
{
    int16_t gy, ay;
    MPU6050_GYRO_GetRawData(dev, NULL, &gy, NULL);
    MPU6050_ACCEL_GetRawData(dev, NULL, &ay, NULL);

    gy -= dev->y_offset;
    ay -= dev->accel_y_offset;

    float gy_dps = gy / MPU6050_GYRO_SENSITIVITY_2000DPS;

    uint32_t current_time = HAL_GetTick();
    float dt = (current_time - dev->prev_time) / 1000.0f;
    dev->prev_time = current_time;

    float accel_roll, accel_pitch;
    MPU6050_ACCEL_GetAngles(dev, &accel_roll, &accel_pitch);

    dev->pitch = Kalman_getAngle(&dev->kalman_pitch, accel_pitch, gy_dps, dt);

    dev->pitch = fmodf(dev->pitch, 360.0f);
    if (dev->pitch < 0)
    {
        dev->pitch += 360.0f;
    }

    return dev->pitch;
}

float MPU6050_GYRO_GetTemperature(MPU6050_GYRO_HandleTypeDef *dev)
{
    uint8_t temp_data[2];
    HAL_I2C_Mem_Read(dev->i2c_handle, dev->i2c_address, MPU6050_TEMP_OUT_H, 1, temp_data, 2, 100);

    int16_t temp_raw = (temp_data[0] << 8) | temp_data[1];
    dev->temperature = (temp_raw / 340.0f) + 36.53f;
    return dev->temperature;
}

void MPU6050_GYRO_GetRawData(MPU6050_GYRO_HandleTypeDef *dev, int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t data[6];
    HAL_I2C_Mem_Read(dev->i2c_handle, dev->i2c_address << 1, MPU6050_GYRO_XOUT_H, 1, data, 6, 100);

    *x = (data[0] << 8) | data[1];
    *y = (data[2] << 8) | data[3];
    *z = (data[4] << 8) | data[5];
}

void MPU6050_GYRO_GetAngularRates(MPU6050_GYRO_HandleTypeDef *dev, float *x, float *y, float *z)
{
    int16_t raw_x, raw_y, raw_z;
    MPU6050_GYRO_GetRawData(dev, &raw_x, &raw_y, &raw_z);

    *x = (raw_x - dev->x_offset) / MPU6050_GYRO_SENSITIVITY_2000DPS;
    *y = (raw_y - dev->y_offset) / MPU6050_GYRO_SENSITIVITY_2000DPS;
    *z = (raw_z - dev->z_offset) / MPU6050_GYRO_SENSITIVITY_2000DPS;
}

void MPU6050_GYRO_GetOrientation(MPU6050_GYRO_HandleTypeDef *dev, float *roll, float *pitch, float *yaw)
{
    *roll = dev->roll;
    *pitch = dev->pitch;
    *yaw = dev->yaw;
}

void MPU6050_GYRO_ResetOrientation(MPU6050_GYRO_HandleTypeDef *dev)
{
    dev->roll = 0.0f;
    dev->pitch = 0.0f;
    dev->yaw = 0.0f;

    Kalman_Init(&dev->kalman_roll);
    Kalman_Init(&dev->kalman_pitch);
}

int8_t MPU6050GetRelativePitch(int8_t x, int8_t y)
{
    return abs(x - y);
}

void MPU6050_ACCEL_Calibrate(MPU6050_GYRO_HandleTypeDef *dev, uint32_t num_samples)
{
    int32_t x_sum = 0, y_sum = 0, z_sum = 0;

    for (uint32_t i = 0; i < num_samples; i++)
    {
        int16_t x, y, z;
        MPU6050_ACCEL_GetRawData(dev, &x, &y, &z);

        x_sum += x;
        y_sum += y;
        z_sum += z;

        HAL_Delay(10);
    }

    dev->accel_x_offset = x_sum / num_samples;
    dev->accel_y_offset = y_sum / num_samples;
    dev->accel_z_offset = z_sum / num_samples - MPU6050_ACCEL_SENSITIVITY_2G;
}

void MPU6050_ACCEL_GetRawData(MPU6050_GYRO_HandleTypeDef *dev, int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t data[6];
    HAL_I2C_Mem_Read(dev->i2c_handle, dev->i2c_address << 1, MPU6050_ACCEL_XOUT_H, 1, data, 6, 100);

    *x = (data[0] << 8) | data[1];
    *y = (data[2] << 8) | data[3];
    *z = (data[4] << 8) | data[5];
}

void MPU6050_ACCEL_GetAngles(MPU6050_GYRO_HandleTypeDef *dev, float *roll, float *pitch)
{
    float ax = (dev->accel_x - dev->accel_x_offset) / MPU6050_ACCEL_SENSITIVITY_2G;
    float ay = (dev->accel_y - dev->accel_y_offset) / MPU6050_ACCEL_SENSITIVITY_2G;
    float az = (dev->accel_z - dev->accel_z_offset) / MPU6050_ACCEL_SENSITIVITY_2G;

    *roll = atan2f(ay, az) * RADIANS_TO_DEGREES;
    *pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RADIANS_TO_DEGREES;
}

void Kalman_Init(KalmanFilter *kalman)
{
    kalman->Q_angle = 0.001f;
    kalman->Q_bias = 0.003f;
    kalman->R_measure = 0.03f;

    kalman->angle = 0.0f;
    kalman->bias = 0.0f;

    kalman->P[0][0] = 0.0f;
    kalman->P[0][1] = 0.0f;
    kalman->P[1][0] = 0.0f;
    kalman->P[1][1] = 0.0f;
}

float Kalman_getAngle(KalmanFilter *kalman, float newAngle, float newRate, float dt)
{
    kalman->angle += dt * (newRate - kalman->bias);
    kalman->P[0][0] += dt * (dt * kalman->P[1][1] - kalman->P[0][1] - kalman->P[1][0] + kalman->Q_angle);
    kalman->P[0][1] -= dt * kalman->P[1][1];
    kalman->P[1][0] -= dt * kalman->P[1][1];
    kalman->P[1][1] += kalman->Q_bias * dt;

    float y = newAngle - kalman->angle;

    float S = kalman->P[0][0] + kalman->R_measure;

    float K[2];
    K[0] = kalman->P[0][0] / S;
    K[1] = kalman->P[1][0] / S;

    kalman->angle += K[0] * y;
    kalman->bias += K[1] * y;

    float P00_temp = kalman->P[0][0];
    float P01_temp = kalman->P[0][1];

    kalman->P[0][0] -= K[0] * P00_temp;
    kalman->P[0][1] -= K[0] * P01_temp;
    kalman->P[1][0] -= K[1] * P00_temp;
    kalman->P[1][1] -= K[1] * P01_temp;

    return kalman->angle;
}