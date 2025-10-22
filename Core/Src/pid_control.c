#include "main.h"
#include "kalman_func.h"
#include <math.h>

float pid_cont(float actual_angle)
{
    float setpoint = 0.0f;
    float Kp = 30.0f;
    float Ki = 0.5f;
    float Kd = 1.2f;

    static float prev_error = 0.0f;
    static float integral = 0.0f;

    float dt = 0.004f;
    float error = setpoint - actual_angle;

    integral += error * dt;
    float derivative = (error - prev_error) / dt;
    float pid_output = (Kp * error) + (Ki * integral) + (Kd * derivative);

    float pid_val = clamp(pid_output, -255.0f, 255.0f);

    if (fabs(pid_val) < 10.0f) pid_val = 0.0f;

    prev_error = error;

    return pid_val;
}
