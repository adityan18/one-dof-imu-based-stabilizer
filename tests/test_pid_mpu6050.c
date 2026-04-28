#include "pid_mpu6050.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>


static int almost_equal(float a, float b)
{
    return fabsf(a - b) < 1e-6f;
}

int test_process_raw()
{
    mpu6050_raw_data_t raw = {16384, 16384, 16384, 131, 131, 131};

    /* Ensure selection indices */
    extern mpu6050_fsel_t af_sel;
    extern mpu6050_fsel_t gf_sel;
    af_sel = FSEL0;
    gf_sel = FSEL0;

    mpu6050_processed_data_t p = pid_mpu6050_ProcessRawSensorData(raw);

    if (!almost_equal(p.ax, 1.0f) || !almost_equal(p.ay, 1.0f) || !almost_equal(p.az, 1.0f))
    {
        printf("mpu6050 process raw accel failed: ax=%f ay=%f az=%f\n", p.ax, p.ay, p.az);
        return 1;
    }

    if (!almost_equal(p.gx, 1.0f) || !almost_equal(p.gy, 1.0f) || !almost_equal(p.gz, 1.0f))
    {
        printf("mpu6050 process raw gyro failed: gx=%f gy=%f gz=%f\n", p.gx, p.gy, p.gz);
        return 1;
    }

    printf("test_process_raw: PASS\n");
    return 0;
}
