#include "pid_mpu6050.h"
#include "pid_pwm.h"
#include <stdio.h>
#include <stdlib.h>


int test_pwm_mid()
{
    pid_controller_params_t params = {
        .theta = 0.0f,
        .t_s = 0.1f,
        .alpha = 0.5f,
        .k_p = 15.0f,
        .k_d = 0.1f,
        .pwm_mid = SERVO_PWM_MID,
        .pwm_max = SERVO_PWM_MAX,
        .pwm_min = SERVO_PWM_MIN,
    };

    mpu6050_processed_data_t p = {0};
    /* ay=0, az=1 -> theta_acc = 0; gx=0 -> no change */
    p.ay = 0.0f;
    p.az = 1.0f;
    p.gx = 0.0f;

    uint32_t pwm = pid_pwm_GeneratePwmSignal_ForTest(&params, &p);

    if (pwm != SERVO_PWM_MID)
    {
        printf("pwm mid test failed: got %u expected %u\n", pwm, (unsigned)SERVO_PWM_MID);
        return 1;
    }

    printf("test_pwm_mid: PASS\n");
    return 0;
}
