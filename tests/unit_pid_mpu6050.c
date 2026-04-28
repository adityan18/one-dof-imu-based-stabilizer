#include "pid_mpu6050.h"

/* Test-only reimplementation of the data used by the processing function */
mpu6050_fsel_t af_sel = FSEL0; /* Default Accelerometer Full Scale Selection */
mpu6050_fsel_t gf_sel = FSEL0; /* Default Gyroscope Full Scale Selection */

/* Accelerometer Sensitivity LUT */
float accel_sensitivity[] = {
    AF_SEL_FSEL0_SENSE,
    AF_SEL_FSEL1_SENSE,
    AF_SEL_FSEL2_SENSE,
    AF_SEL_FSEL3_SENSE,
};

/* Gyroscope Sensitivity LUT */
float gyro_sensitivity[] = {
    GF_SEL_FSEL0_SENSE,
    GF_SEL_FSEL1_SENSE,
    GF_SEL_FSEL2_SENSE,
    GF_SEL_FSEL3_SENSE,
};

mpu6050_processed_data_t pid_mpu6050_ProcessRawSensorData(mpu6050_raw_data_t raw_data)
{
    mpu6050_processed_data_t processed_data;

    processed_data.ax = (float)raw_data.ax / accel_sensitivity[af_sel];
    processed_data.ay = (float)raw_data.ay / accel_sensitivity[af_sel];
    processed_data.az = (float)raw_data.az / accel_sensitivity[af_sel];

    processed_data.gx = (float)raw_data.gx / gyro_sensitivity[gf_sel];
    processed_data.gy = (float)raw_data.gy / gyro_sensitivity[gf_sel];
    processed_data.gz = (float)raw_data.gz / gyro_sensitivity[gf_sel];

    return processed_data;
}
