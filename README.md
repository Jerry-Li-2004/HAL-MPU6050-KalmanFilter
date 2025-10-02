# HAL-MPU6050-KalmanFilter Library for STM32

MPU6050 6-axis IMU (accelerometer + gyroscope) designed for STM32 microcontrollers using HAL libraries.

## Features

- **I2C communication** interface
- **Gyroscope and accelerometer** data acquisition
- **Temperature** reading
- **Onboard calibration** routines
- **Kalman filter** implementation for sensor fusion
- **Angle calculation** (roll, pitch, yaw)
- **Multiple calibration methods**:
  - Basic mean calibration
  - Enhanced calibration with standard deviation filtering
- **TCA9548A I2C multiplexer** support

## Hardware Requirements

- STM32 microcontroller (tested with STM32F1xx series)
- MPU6050 IMU module
- I2C interface connections
