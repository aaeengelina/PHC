#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f1xx_hal.h"

#define MPU6050_ADDR         0xD0
#define WHO_AM_I_REG         0x75
#define MPU6050_WHO_AM_I     0x68U
#define MPU6500_WHO_AM_I     0x70U
#define PWR_MGMT_1_REG       0x6B
#define PWR_MGMT_2_REG       0x6C
#define SMPLRT_DIV_REG       0x19
#define MPU6050_CONFIG_REG           0x1A
#define ACCEL_CONFIG_REG     0x1C
#define MPU6500_ACCEL_CONFIG2_REG 0x1D
#define GYRO_CONFIG_REG      0x1B
#define ACCEL_XOUT_H_REG     0x3B
#define GYRO_XOUT_H_REG      0x43

typedef struct {
    float Accel_X;
    float Accel_Y;
    float Accel_Z;
    float Gyro_X;
    float Gyro_Y;
    float Gyro_Z;
    float Temp;
} MPU6050_Data;

/* One physical register burst, native signed counts including gyro bias. */
typedef struct {
    uint32_t tick_ms; /* MCU time just after the successful bus read */
    int16_t ax, ay, az, gx, gy, gz;
    uint8_t present;
} MPU6050_Raw6;

typedef enum {
    MPU6050_SAMPLE_OK = 0,
    MPU6050_SAMPLE_NOT_READY,
    MPU6050_SAMPLE_I2C,
    MPU6050_SAMPLE_ACCEL_NORM,
    MPU6050_SAMPLE_ACCEL_Z,
    MPU6050_SAMPLE_DT
} MPU6050_SampleFault_t;

static inline const char *MPU6050_SampleFaultName(MPU6050_SampleFault_t fault)
{
    switch (fault)
    {
        case MPU6050_SAMPLE_OK: return "none";
        case MPU6050_SAMPLE_NOT_READY: return "not_ready";
        case MPU6050_SAMPLE_I2C: return "i2c";
        case MPU6050_SAMPLE_ACCEL_NORM: return "accel_norm";
        case MPU6050_SAMPLE_ACCEL_Z: return "accel_z";
        case MPU6050_SAMPLE_DT: return "dt";
        default: return "unknown";
    }
}

/* 同一轮采样产生的直立环输入，供 TIM4 整组读取。 */
typedef struct {
    float pitch_deg; /* 前后俯仰 */
    float accel_pitch_deg; /* Accelerometer-only pitch for diagnostics. */
        float roll_deg;  /* 左右侧倾 */
    float gyro_dps;  /* 俯仰轴角速度 */
    float yaw_gyro_dps; /* 偏航轴角速度 (Gyro_Z - bias) */
    uint32_t sample_tick;
    uint8_t valid;
    MPU6050_SampleFault_t fault;
    float accel_norm_g; /* Accepted or rejected measurement; -1 if unavailable. */
    float ax_g, ay_g, az_g; /* Raw axes; meaningful when accel_norm_g >= 0. */
    MPU6050_Raw6 raw6;
    float fault_accel_norm_g; /* Failing frame magnitude for ACCEL_NORM / ACCEL_Z only. */
} MPU6050_ControlSample;

#define MPU6050_CONTROL_TIMEOUT_MS 50U

/* Startup diagnostics, read from main after init/calibration returns.
 * hal_status/i2c_error describe the last failed I2C transaction, or HAL_OK/0.
 * Standard deviations are meaningful when sample_count >= 2. */
typedef struct {
    const char *reason;
    HAL_StatusTypeDef hal_status;
    uint32_t i2c_error;
    uint32_t attempts;
    uint32_t sample_count;
    uint32_t read_failures;
    uint32_t elapsed_ms;
    uint8_t reg;
    uint8_t who_am_i;
    char axis;
    float value;
    float limit;
    float last_accel_g[3];
    float last_accel_norm_g;
    float gyro_mean_dps[3];
    float gyro_stddev_dps[3];
    float accel_stddev_g[3];
} MPU6050_StartupDiagnostic;

extern MPU6050_Data MyData;
extern float pitch;
extern float roll;
extern float gyro_bias[3];
/* Keep the sensor stationary until startup calibration completes. */
HAL_StatusTypeDef MPU6050_CalibrateGyro(void);
/* Startup only: bracket the production padded transaction with independent low-byte reads. */
typedef struct { uint8_t lo_before, burst_hi, burst_lo, lo_after; } MPU6050_GZProbe;
HAL_StatusTypeDef MPU6050_ReadGZProbe(MPU6050_GZProbe *out);
HAL_StatusTypeDef MPU6050_Init(void);
const char *MPU6050_ModelName(void);
HAL_StatusTypeDef MPU6050_ReadData(void);
MPU6050_ControlSample MPU6050_GetControlSample(void);
MPU6050_StartupDiagnostic MPU6050_GetStartupDiagnostic(void);

#endif
