/*
 * kalman_func.c
 *
 *  Created on: Oct 22, 2025
 *      Author: shreyaa_vinod
 */

#include "main.h"
#include "kalman_func.h"
#include <stdio.h>
#include <math.h>


extern I2C_HandleTypeDef hi2c1;
extern UART_HandleTypeDef huart2;

uint8_t config = 0x08;
uint8_t sleep = 0x00;
uint8_t accel_config = 0x00;

HAL_StatusTypeDef ret1;
uint8_t readbuffer[2];

float RateRoll, RatePitch, RateYaw;
float RateCalibrationRoll, RateCalibrationPitch, RateCalibrationYaw;
float accxCalibration, accyCalibration, acczCalibration;
float AccX, AccY, AccZ;
float AngleRoll, AnglePitch;
float KalmanAngleRoll=0, KalmanUncertaintyAngleRoll=4*4;
float KalmanAnglePitch=0, KalmanUncertaintyAnglePitch=4*4;
float KalmanGain;

uint32_t LoopTimer;

int RateCalibrationNumber, accCalibrationNumber;


void mpuint(void *params)
{
    ret1 = HAL_I2C_IsDeviceReady(&hi2c1, DEVADDRESS << 1, 1, 100);
    if (ret1 == HAL_OK)
        printf("Success\r\n");
    else
        printf("Failure\r\n");

    ret1 = HAL_I2C_Mem_Write(&hi2c1, DEVADDRESS << 1, GYRO_CONFIG, I2C_MEMADD_SIZE_8BIT, &config, 1, 100);
    if (ret1 == HAL_OK)
        printf("Success configuring gyro.\r\n");
    else
        printf("Failure configuring gyro.\r\n");

    ret1 = HAL_I2C_Mem_Write(&hi2c1, DEVADDRESS << 1, ACCEL_CONFIG, I2C_MEMADD_SIZE_8BIT, &accel_config, 1, 100);
    if (ret1 == HAL_OK)
        printf("Accelerometer configured.\r\n");
    else
        printf("Failed to configure accelerometer.\r\n");

    ret1 = HAL_I2C_Mem_Write(&hi2c1, DEVADDRESS << 1, PWR_MANG1, I2C_MEMADD_SIZE_8BIT, &sleep, 1, 100);
    if (ret1 == HAL_OK)
    {
        printf("Success disabling sleep mode.\r\n");
        HAL_Delay(1000);
    }
    else
    {
        printf("Failure disabling sleep mode.\r\n");
    }

    uint8_t read_val;
    HAL_I2C_Mem_Read(&hi2c1, DEVADDRESS << 1, GYRO_CONFIG, I2C_MEMADD_SIZE_8BIT, &read_val, 1, 100);
    printf("GYRO_CONFIG readback: 0x%02X\r\n", read_val);

    HAL_I2C_Mem_Read(&hi2c1, DEVADDRESS << 1, ACCEL_CONFIG, I2C_MEMADD_SIZE_8BIT, &read_val, 1, 100);
    printf("ACCEL_CONFIG readback: 0x%02X\r\n", read_val);

    HAL_I2C_Mem_Read(&hi2c1, DEVADDRESS << 1, PWR_MANG1, I2C_MEMADD_SIZE_8BIT, &read_val, 1, 100);
    printf("PWR_MANG_CONFIG readback: 0x%02X\r\n", read_val);
}


void MPU6050_read(void)
{
    ret1 = HAL_I2C_Mem_Read(&hi2c1, DEVADDRESS << 1, GYROX, I2C_MEMADD_SIZE_8BIT, readbuffer, 2, 100);
    if (ret1 == HAL_OK)
    {
        int16_t raw = (int16_t)((readbuffer[0] << 8) | readbuffer[1]);
        RatePitch = (float)raw / 65.5f;

        printf("Raw value: %d\r\n", raw);
        printf("Pitch value (deg/s): %.2f\r\n", RatePitch);
    }
    else
    {
        printf("Failure read.\r\n");
    }

    ret1 = HAL_I2C_Mem_Read(&hi2c1, DEVADDRESS << 1, ACC_X, I2C_MEMADD_SIZE_8BIT, readbuffer, 2, 100);
    if (ret1 == HAL_OK)
    {
        int16_t raw = (int16_t)((readbuffer[0] << 8) | readbuffer[1]);
        AccX = (float)raw / 16384.0f;

        printf("ACCX raw value: %d\r\n", raw);
        printf("ACCX value (g): %.3f\r\n", AccX);
    }
    else
    {
        printf("Failure read.\r\n");
    }

    ret1 = HAL_I2C_Mem_Read(&hi2c1, DEVADDRESS << 1, ACC_Y, I2C_MEMADD_SIZE_8BIT, readbuffer, 2, 100);
    if (ret1 == HAL_OK)
    {
        int16_t raw = (int16_t)((readbuffer[0] << 8) | readbuffer[1]);
        AccY = (float)raw / 16384.0f;

        printf("ACCY raw value: %d\r\n", raw);
        printf("ACCY value (g): %.3f\r\n", AccY);
    }
    else
    {
        printf("Failure read.\r\n");
    }

    ret1 = HAL_I2C_Mem_Read(&hi2c1, DEVADDRESS << 1, ACC_Z, I2C_MEMADD_SIZE_8BIT, readbuffer, 2, 100);
    if (ret1 == HAL_OK)
    {
        int16_t raw = (int16_t)((readbuffer[0] << 8) | readbuffer[1]);
        AccZ = (float)raw / 16384.0f;

        printf("ACCZ raw value: %d\r\n", raw);
        printf("ACCZ value (g): %.3f\r\n", AccZ);
    }
    else
    {
        printf("Failure read.\r\n");
    }
}


float clamp(float v, float minv, float maxv)
{
    if (v > maxv) return maxv;
    if (v < minv) return minv;
    return v;
}


void kalman_1d(float *KalmanState, float *KalmanUncertainty, float KalmanInput, float KalmanMeasurement)
{
    *KalmanState = *KalmanState + 0.004f * KalmanInput;
    *KalmanUncertainty = *KalmanUncertainty + 0.004f*0.004f * 50*50;

    KalmanGain = *KalmanUncertainty / (*KalmanUncertainty + 2*2);
    *KalmanState = *KalmanState + KalmanGain * (KalmanMeasurement - *KalmanState);
    *KalmanUncertainty = (1 - KalmanGain) * (*KalmanUncertainty);
}


float Kalman_values(void)
{
    MPU6050_read();

    RateRoll -= RateCalibrationRoll;
    RatePitch -= RateCalibrationPitch;
    RateYaw -= RateCalibrationYaw;

    AccX -= accxCalibration;
    AccY -= accyCalibration;
    AccZ -= acczCalibration;

    AccX = clamp(AccX, -0.9f, 0.9f);
    AccY = clamp(AccY, -0.9f, 0.9f);
    AccZ = clamp(AccZ, -0.9f, 0.9f);

    AnglePitch = -atan(AccX / sqrt(AccY*AccY + AccZ*AccZ)) * (180.0f / 3.142f) - accyCalibration;

    kalman_1d(&KalmanAnglePitch, &KalmanUncertaintyAnglePitch, RatePitch, AnglePitch);

    printf("Pitch: %f\r\n", KalmanAnglePitch);

    return KalmanAnglePitch;
}
