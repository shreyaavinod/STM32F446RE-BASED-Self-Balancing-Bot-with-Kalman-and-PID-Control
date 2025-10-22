/*
 * kalman_func.h
 *
 *  Created on: Oct 22, 2025
 *      Author: shreyaa_vinod
 */

#ifndef INC_KALMAN_FUNC_H_
#define INC_KALMAN_FUNC_H_

#define DEVADDRESS 0x68
#define GYRO_CONFIG 27
#define PWR_MANG1 107
#define ACCEL_CONFIG 28
#define GYROX 67
#define ACC_X	59
#define ACC_Y	61
#define ACC_Z	63


void mpuint(void *);
void MPU6050_read(void);
float clamp(float v, float minv, float maxv);
void kalman_1d(float *KalmanState, float *KalmanUncertainty, float KalmanInput, float KalmanMeasurement);
void Kalman_values(void);

#endif /* INC_KALMAN_FUNC_H_ */
