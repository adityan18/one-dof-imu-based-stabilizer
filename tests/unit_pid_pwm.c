#include "pid_mpu6050.h"
#include "pid_pwm.h"
#include <math.h>


/* Test-only wrapper implementation of the PWM generator used by tests. */
uint32_t pid_pwm_GeneratePwmSignal_ForTest(pid_controller_params_t *params, mpu6050_processed_data_t *processed_data)
{
    /* Calculate pitch angle from accelerometer data using arctangent of Y and Z axes */
    float theta_acc = atan2f(processed_data->ay, processed_data->az) * (180.0f / 3.14159265358979323846f);

    /* Apply complementary filter */
    params->theta =
        params->alpha * (params->theta + processed_data->gx * params->t_s) + (1.0f - params->alpha) * theta_acc;

    float error = ((params->k_p * params->theta) + (params->k_d * (processed_data->gx)));

    float pwm_signal = params->pwm_mid + error;

    if (pwm_signal > params->pwm_max)
    {
        pwm_signal = params->pwm_max;
    }
    else if (pwm_signal < params->pwm_min)
    {
        pwm_signal = params->pwm_min;
    }

    return (uint32_t)pwm_signal;
}
