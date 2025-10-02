/*
 * MPU6050_custom.h
 *
 *  Created on: Apr 25, 2025
 *      Author: jerrylhm
 */

#ifndef INC_MPU6050_CUSTOM_H_
#define INC_MPU6050_CUSTOM_H_

#include "stm32f1xx_hal.h"
#include <stdlib.h>
#include <stdbool.h>
#include "math.h"

#define MPU6050_DEFAULT_ADDRESS 0x68
#define MPU6050_WHO_AM_I 0x75
#define MPU6050_SMPLRT_DIV 0x19
#define MPU6050_CONFIG 0x1A
#define MPU6050_GYRO_CONFIG 0x1B
#define MPU6050_ACCEL_CONFIG 0x1C
#define MPU6050_INT_PIN_CFG 0x37
#define MPU6050_INT_ENABLE 0x38
#define MPU6050_TEMP_OUT_H 0x41
#define MPU6050_TEMP_OUT_L 0x42
#define MPU6050_GYRO_XOUT_H 0x43
#define MPU6050_GYRO_XOUT_L 0x44
#define MPU6050_GYRO_YOUT_H 0x45
#define MPU6050_GYRO_YOUT_L 0x46
#define MPU6050_GYRO_ZOUT_H 0x47
#define MPU6050_GYRO_ZOUT_L 0x48
#define MPU6050_PWR_MGMT_1 0x6B
#define MPU6050_PWR_MGMT_2 0x6C

#define GYRO_NOISE_THRESHOLD 0.5f // degrees/sec
#define STABLE_COUNT_THRESHOLD 2  // number of stable readings required
#define ROLL_NOISE_THRESHOLD 0.2f

// Scale factors
#define MPU6050_GYRO_SENSITIVITY_2000DPS 142.0f // fine tuned LSB/(°/sec)
#define RADIANS_TO_DEGREES 57.295779513f        // 180/PI

#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_ACCEL_XOUT_L 0x3C
#define MPU6050_ACCEL_YOUT_H 0x3D
#define MPU6050_ACCEL_YOUT_L 0x3E
#define MPU6050_ACCEL_ZOUT_H 0x3F
#define MPU6050_ACCEL_ZOUT_L 0x40

#define MPU6050_ACCEL_SENSITIVITY_2G 16384.0f
#define ACCEL_NOISE_THRESHOLD 0.1f

typedef struct
{
    float Q_angle;   // noise variance for the accelerometer
    float Q_bias;    // noise variance for the gyro bias
    float R_measure; // noise variance overall measurement

    float angle;
    float bias;

    float P[2][2]; // Error covariance matrix
} KalmanFilter;

typedef struct
{
    I2C_HandleTypeDef *i2c_handle;
    uint8_t i2c_address;

    int16_t x_offset;
    int16_t y_offset;
    int16_t z_offset;

    float roll;
    float pitch;
    float yaw;

    float temperature;

    uint32_t prev_time;

    uint8_t sample_rate_div;
    uint8_t dlpf_config;

    KalmanFilter kalman_roll;
    KalmanFilter kalman_pitch;
    KalmanFilter kalman_yaw;

    int16_t accel_x_offset;
    int16_t accel_y_offset;
    int16_t accel_z_offset;
    float accel_x, accel_y, accel_z;
} MPU6050_GYRO_HandleTypeDef;

void MPU6050_GYRO_Init(MPU6050_GYRO_HandleTypeDef *dev, I2C_HandleTypeDef *hi2c, uint8_t address);
bool MPU6050_GYRO_TestConnection(MPU6050_GYRO_HandleTypeDef *dev);
void MPU6050_GYRO_Calibrate(MPU6050_GYRO_HandleTypeDef *dev, uint32_t num_samples);
void MPU6050_GYRO_Update(MPU6050_GYRO_HandleTypeDef *dev);
float MPU6050_GYRO_GetTemperature(MPU6050_GYRO_HandleTypeDef *dev);
void MPU6050_GYRO_GetRawData(MPU6050_GYRO_HandleTypeDef *dev, int16_t *x, int16_t *y, int16_t *z);
float MPU6050_GetPitch(MPU6050_GYRO_HandleTypeDef *dev);
void MPU6050_GYRO_GetAngularRates(MPU6050_GYRO_HandleTypeDef *dev, float *x, float *y, float *z);
void MPU6050_GYRO_GetOrientation(MPU6050_GYRO_HandleTypeDef *dev, float *roll, float *pitch, float *yaw);
void MPU6050_GYRO_ResetOrientation(MPU6050_GYRO_HandleTypeDef *dev);
void MPU6050_GYRO_EnhancedCalibrate(MPU6050_GYRO_HandleTypeDef *dev, uint32_t num_samples);
void MPU6050_setTCAChannel(I2C_HandleTypeDef *hi2c, uint8_t i);
int8_t MPU6050GetRelativePitch(int8_t x, int8_t y);

void MPU6050_ACCEL_Calibrate(MPU6050_GYRO_HandleTypeDef *dev, uint32_t num_samples);
void MPU6050_ACCEL_GetRawData(MPU6050_GYRO_HandleTypeDef *dev, int16_t *x, int16_t *y, int16_t *z);
void MPU6050_ACCEL_GetAngles(MPU6050_GYRO_HandleTypeDef *dev, float *roll, float *pitch);

void Kalman_Init(KalmanFilter *kalman);
float Kalman_getAngle(KalmanFilter *kalman, float newAngle, float newRate, float dt);
#endif /* INC_MPU6050_CUSTOM_H_ */
