#include "mpu6050.h"
#include "main.h"
#include <math.h>

#define MPU6050_I2C_TIMEOUT 100U
#define RAD_TO_DEG 57.29577951308232f

/* 启动校准的初始判据，实际噪声较大时应根据静止测量结果调整。 */
#define CALIBRATION_ATTEMPTS 1000U
#define CALIBRATION_MIN_SAMPLES 900U
#define CALIBRATION_GYRO_STDDEV_DPS 0.25f
#define CALIBRATION_ACCEL_STDDEV_G 0.02f
#define CALIBRATION_MAX_BIAS_DPS 25.0f

/* Pitch is most exposed to drive acceleration. Keep roll tuning unchanged. */
static const float pitch_tau_s = 0.750f;
static const float roll_tau_s = 0.245f;
static const float pitch_innovation_limit_deg = 4.0f;

MPU6050_Data MyData = {0};
static volatile MPU6050_ControlSample control_sample = { .fault = MPU6050_SAMPLE_NOT_READY };

static MPU6050_StartupDiagnostic startup_diagnostic = {
  .reason = "not_started", .who_am_i = 0xFF, .axis = '-'
};

MPU6050_StartupDiagnostic MPU6050_GetStartupDiagnostic(void)
{
  return startup_diagnostic;
}

const char *MPU6050_ModelName(void)
{
  switch (startup_diagnostic.who_am_i)
  {
    case MPU6050_WHO_AM_I: return "MPU6050";
    case MPU6500_WHO_AM_I: return "MPU6500";
    default: return "IMU";
  }
}

static void MPU6050_RecordI2CFailure(uint8_t reg, HAL_StatusTypeDef status)
{
  startup_diagnostic.reg = reg;
  startup_diagnostic.hal_status = status;
  startup_diagnostic.i2c_error = HAL_I2C_GetError(&hi2c1);
}

static HAL_StatusTypeDef MPU6050_WriteInitRegister(uint8_t reg, uint8_t data)
{
  HAL_StatusTypeDef status = HAL_I2C_Mem_Write(
      &hi2c1, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &data, 1,
      MPU6050_I2C_TIMEOUT);
  if (status != HAL_OK)
  {
    startup_diagnostic.reason = "register_write";
    MPU6050_RecordI2CFailure(reg, status);
  }
  return status;
}

static void MPU6050_PublishControlSample(const MPU6050_ControlSample *next)
{
  uint32_t saved_mask = __get_PRIMASK();
  __disable_irq();
  control_sample = *next;
  __set_PRIMASK(saved_mask);
}

static void MPU6050_InvalidateControlSample(MPU6050_SampleFault_t fault, float fault_accel_norm_g, const MPU6050_Raw6 *raw)
{
  uint32_t saved_mask = __get_PRIMASK();
  __disable_irq();
  control_sample.raw6 = raw ? *raw : (MPU6050_Raw6){0};
  control_sample.valid = 0;
  control_sample.fault = fault;
  control_sample.accel_norm_g = (fault == MPU6050_SAMPLE_ACCEL_NORM || fault == MPU6050_SAMPLE_ACCEL_Z)
                                ? fault_accel_norm_g : -1.0f;
  if (control_sample.accel_norm_g >= 0.0f) {
    control_sample.ax_g = MyData.Accel_X; control_sample.ay_g = MyData.Accel_Y; control_sample.az_g = MyData.Accel_Z;
  } else {
    control_sample.ax_g = control_sample.ay_g = control_sample.az_g = 0.0f;
  }
  control_sample.fault_accel_norm_g = fault_accel_norm_g;
  __set_PRIMASK(saved_mask);
}

MPU6050_ControlSample MPU6050_GetControlSample(void)
{
  MPU6050_ControlSample snapshot;
  uint32_t saved_mask = __get_PRIMASK();
  __disable_irq();
  snapshot = control_sample;
  __set_PRIMASK(saved_mask);
  return snapshot;
}

/* 0x3B..0x48 carry the six axes and temperature. On this board the last
 * byte of a 14-byte read mirrored the preceding byte. Clock one extra byte
 * (read-only EXT_SENS_DATA_00, 0x49) and ignore
 * it, keeping all six meaningful axes in a single coherent transaction. */
enum { MPU_GZ_LOW_REG = 0x48U, MPU_FRAME_BYTES = MPU_GZ_LOW_REG - ACCEL_XOUT_H_REG + 2U };
static HAL_StatusTypeDef MPU6050_ReadFrame(uint8_t frame[MPU_FRAME_BYTES])
{
  return HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, ACCEL_XOUT_H_REG,
                          I2C_MEMADD_SIZE_8BIT, frame, MPU_FRAME_BYTES, MPU6050_I2C_TIMEOUT);
}

HAL_StatusTypeDef MPU6050_ReadGZProbe(MPU6050_GZProbe *out)
{
  uint8_t block[MPU_FRAME_BYTES];
  MPU6050_GZProbe probe = {0};
  HAL_StatusTypeDef s = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU_GZ_LOW_REG,
      I2C_MEMADD_SIZE_8BIT, &probe.lo_before, 1, MPU6050_I2C_TIMEOUT);
  if (s != HAL_OK) return s;
  s = MPU6050_ReadFrame(block);
  if (s != HAL_OK) return s;
  probe.burst_hi = block[12]; probe.burst_lo = block[13];
  s = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU_GZ_LOW_REG,
      I2C_MEMADD_SIZE_8BIT, &probe.lo_after, 1, MPU6050_I2C_TIMEOUT);
  if (s == HAL_OK) *out = probe;
  return s;
}

HAL_StatusTypeDef MPU6050_Init(void)
{
  uint8_t who_am_i = 0xFF;
  HAL_StatusTypeDef status;
  startup_diagnostic = (MPU6050_StartupDiagnostic){
    .reason = "ok", .who_am_i = 0xFF, .axis = '-'
  };

  /* Allow the MPU-6500's cold-start register interface to become ready. */
  HAL_Delay(100U);
  status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, WHO_AM_I_REG,
                            I2C_MEMADD_SIZE_8BIT, &who_am_i, 1,
                            MPU6050_I2C_TIMEOUT);
  if (status != HAL_OK)
  {
    startup_diagnostic.reason = "who_am_i_read";
    MPU6050_RecordI2CFailure(WHO_AM_I_REG, status);
    return HAL_ERROR;
  }
  startup_diagnostic.who_am_i = who_am_i;
  if (who_am_i != MPU6050_WHO_AM_I && who_am_i != MPU6500_WHO_AM_I)
  {
    startup_diagnostic.reason = "who_am_i_mismatch";
    startup_diagnostic.reg = WHO_AM_I_REG;
    return HAL_ERROR;
  }

  status = MPU6050_WriteInitRegister(PWR_MGMT_1_REG, 0x01);
  if (status != HAL_OK)
  {
    return status;
  }

  if (who_am_i == MPU6500_WHO_AM_I)
  {
    /* Enable all six axes, including after an MCU-only reset. */
    status = MPU6050_WriteInitRegister(PWR_MGMT_2_REG, 0x00);
    if (status != HAL_OK) return status;
    /* On the 6500 the accelerometer has a separate DLPF (mode 2, 92 Hz). */
    status = MPU6050_WriteInitRegister(MPU6500_ACCEL_CONFIG2_REG, 0x02);
    if (status != HAL_OK) return status;
  }

  /* Gyro DLPF mode 2 uses a 1 kHz base on both chips; divide by 2. */
  status = MPU6050_WriteInitRegister(MPU6050_CONFIG_REG, 0x02);
  if (status != HAL_OK)
  {
    return status;
  }

  status = MPU6050_WriteInitRegister(SMPLRT_DIV_REG, 0x01);
  if (status != HAL_OK)
  {
    return status;
  }

  /* 0x00 selects +/-2g, matching the 16384 LSB/g conversion below. */
  status = MPU6050_WriteInitRegister(ACCEL_CONFIG_REG, 0x00);
  if (status != HAL_OK)
  {
    return status;
  }

  return MPU6050_WriteInitRegister(GYRO_CONFIG_REG, 0x00);
}

float pitch = 0.0f;
float roll = 0.0f;
uint32_t prev_tick = 0;
static uint8_t filter_initialized = 0;
/* Count consecutive out-of-range accel norm frames (0.5g..1.5g) while running.
 * Short wheel-kick/floor vibrations skip accelerometer fusion and integrate gyro only;
 * sustained abnormal norm still faults and brakes. */
#define ACCEL_NORM_BAD_STREAK_LIMIT 10U
static uint8_t bad_accel_norm_streak = 0;
/* A rejected acceleration invalidates attitude immediately. Never re-seed from
 * the first nominal-magnitude frame of the same transient. Main context only. */
static uint8_t recovery_pending, quiet_started;
static uint32_t quiet_since, quiet_last;
static float quiet_x, quiet_y, quiet_z;
static uint8_t RecoveryQuiet(uint32_t now, float norm_sq)
{
  if (norm_sq < 0.92f*0.92f || norm_sq > 1.08f*1.08f ||
      fabsf(MyData.Gyro_X-gyro_bias[0]) > 3.0f || fabsf(MyData.Gyro_Y-gyro_bias[1]) > 3.0f ||
      fabsf(MyData.Gyro_Z-gyro_bias[2]) > 3.0f) {
    quiet_started = 0;
    return 0;
  }
  if (!quiet_started || now-quiet_last > 20U || fabsf(MyData.Accel_X-quiet_x) > 0.03f ||
      fabsf(MyData.Accel_Y-quiet_y) > 0.03f || fabsf(MyData.Accel_Z-quiet_z) > 0.03f) {
    quiet_since = now;
    quiet_x = MyData.Accel_X; quiet_y = MyData.Accel_Y; quiet_z = MyData.Accel_Z;
    quiet_started = 1;
  }
  quiet_last = now;
  return now-quiet_since >= 200U;
}

static int16_t MPU6050_Signed16(const uint8_t *bytes)
{
  return (int16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
}

static float MPU6050_DecodeAxis(const uint8_t *bytes, float scale)
{
  return MPU6050_Signed16(bytes) / scale;
}

HAL_StatusTypeDef MPU6050_ReadData(void)
{
  uint8_t buffer[MPU_FRAME_BYTES];
  HAL_StatusTypeDef status;

    status = MPU6050_ReadFrame(buffer);
  if (status != HAL_OK)
  {
    MPU6050_InvalidateControlSample(MPU6050_SAMPLE_I2C, 0.0f, NULL);
    quiet_started = 0;
    filter_initialized = 0;
    bad_accel_norm_streak = 0;
    return status;
  }

  const MPU6050_Raw6 raw = {
    .tick_ms=HAL_GetTick(), .present=1,
    .ax=MPU6050_Signed16(buffer), .ay=MPU6050_Signed16(buffer+2), .az=MPU6050_Signed16(buffer+4),
    .gx=MPU6050_Signed16(buffer+8), .gy=MPU6050_Signed16(buffer+10), .gz=MPU6050_Signed16(buffer+12)
  };
  MyData.Accel_X = raw.ax / 16384.0f;
  MyData.Accel_Y = raw.ay / 16384.0f;
  MyData.Accel_Z = raw.az / 16384.0f;
  int16_t raw_temp = MPU6050_Signed16(buffer + 6);
  MyData.Temp = startup_diagnostic.who_am_i == MPU6500_WHO_AM_I
                ? raw_temp / 333.87f + 21.0f
                : raw_temp / 340.0f + 36.53f;
  MyData.Gyro_X = raw.gx / 131.0f;
  MyData.Gyro_Y = raw.gy / 131.0f;
  MyData.Gyro_Z = raw.gz / 131.0f;

        float accel_norm_sq = MyData.Accel_X * MyData.Accel_X +
                          MyData.Accel_Y * MyData.Accel_Y +
                          MyData.Accel_Z * MyData.Accel_Z;
    /* 当前安装约定：直立时传感器 Z 轴读数为正。
       不把倒置、非有限值或持续异常的加速度发布为有效控制姿态；
       已初始化后的短时高/低 g 震动（< ACCEL_NORM_BAD_STREAK_LIMIT 帧）跳过加速度融合，仅用陀螺积分。 */
    const uint8_t norm_nonfinite = !isfinite(accel_norm_sq);
    const uint8_t norm_oob = norm_nonfinite || accel_norm_sq < 0.25f || accel_norm_sq > 2.25f;
    const uint8_t az_inverted = MyData.Accel_Z <= 0.0f;
    uint8_t skip_accel_fusion = 0;

    if (norm_nonfinite || az_inverted || (!filter_initialized && norm_oob))
    {
      const float norm_g = norm_nonfinite ? -1.0f : sqrtf(accel_norm_sq);
      MPU6050_InvalidateControlSample(norm_oob ? MPU6050_SAMPLE_ACCEL_NORM
                                               : MPU6050_SAMPLE_ACCEL_Z, norm_g, &raw);
      recovery_pending = 1;
      quiet_started = 0;
      filter_initialized = 0;
      bad_accel_norm_streak = 0;
      return HAL_ERROR;
    }

    if (norm_oob)
    {
      if (++bad_accel_norm_streak >= ACCEL_NORM_BAD_STREAK_LIMIT)
      {
        const float norm_g = sqrtf(accel_norm_sq);
        MPU6050_InvalidateControlSample(MPU6050_SAMPLE_ACCEL_NORM, norm_g, &raw);
        recovery_pending = 1;
        quiet_started = 0;
        filter_initialized = 0;
        bad_accel_norm_streak = 0;
        return HAL_ERROR;
      }
      skip_accel_fusion = 1;
    }
    else
    {
      bad_accel_norm_streak = 0;
    }

    /* 实车左侧放倒时 +Y 对着重力反方向：Y 是侧向，不是前后向。
       俯仰用 -Accel_X 与 +Gyro_Y；侧倾用 +Accel_Y 与 +Gyro_X。
       每一对加速度、角速度保持同号的角度变化约定。 */
    const float ax = MyData.Accel_X;
    const float ay = MyData.Accel_Y;
    const float az = MyData.Accel_Z;
        const float pitch_rate_dps = MyData.Gyro_Y - gyro_bias[1];
    const float roll_rate_dps = MyData.Gyro_X - gyro_bias[0];
    const float yaw_rate_dps = MyData.Gyro_Z - gyro_bias[2];
    const float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
    const float accRoll = atan2f(ay, sqrtf(ax * ax + az * az)) * RAD_TO_DEG;

    // 3. 实际 dt
    uint32_t now = HAL_GetTick();
    if (recovery_pending) {
      if (!RecoveryQuiet(now, accel_norm_sq)) return HAL_BUSY; /* Still invalid; no PWM re-arm. */
      recovery_pending = quiet_started = 0;
    }
    if (!filter_initialized)
    {
      // 首次有效采样用实测角度初始化，不能把初始 0 度当作测量值。
      pitch = accPitch;
      roll = accRoll;
      filter_initialized = 1;
    }
    else
    {
      float dt = (now - prev_tick) / 1000.0f;
      if (dt <= 0.0f || dt > 0.1f)
      {
        MPU6050_InvalidateControlSample(MPU6050_SAMPLE_DT, 0.0f, &raw);
        filter_initialized = 0;
        bad_accel_norm_streak = 0;
        return HAL_ERROR;
      }
      const float pitch_pred_deg = pitch + pitch_rate_dps * dt;
      if (skip_accel_fusion)
      {
        pitch = pitch_pred_deg;
        roll = roll + roll_rate_dps * dt;
      }
      else
      {
        float pitch_innovation_deg = accPitch - pitch_pred_deg;
        /* Linear acceleration can skew accPitch even when the norm is near 1g.
           Bound only its correction, never the gyro prediction or final angle. */
        if (pitch_innovation_deg > pitch_innovation_limit_deg)
          pitch_innovation_deg = pitch_innovation_limit_deg;
        else if (pitch_innovation_deg < -pitch_innovation_limit_deg)
          pitch_innovation_deg = -pitch_innovation_limit_deg;
        pitch = pitch_pred_deg + dt / (pitch_tau_s + dt) * pitch_innovation_deg;

        const float roll_alpha = roll_tau_s / (roll_tau_s + dt);
        roll = roll_alpha * (roll + roll_rate_dps * dt) + (1.0f - roll_alpha) * accRoll;
      }
    }
    prev_tick = now;

    // I2C 和滤波均完成后，才在短临界区内发布同一轮控制输入。
    MPU6050_ControlSample next = {
      .pitch_deg = pitch,
      .accel_pitch_deg = accPitch,
      .raw6 = raw, .accel_norm_g = sqrtf(accel_norm_sq), .ax_g=ax, .ay_g=ay, .az_g=az,
            .roll_deg = roll,
      .gyro_dps = pitch_rate_dps,
      .yaw_gyro_dps = yaw_rate_dps,
      .sample_tick = now,
      .valid = 1,
      .fault = MPU6050_SAMPLE_OK
    };
    MPU6050_PublishControlSample(&next);
  return HAL_OK;
}

float gyro_bias[3] = {0.0f, 0.0f, 0.0f};

HAL_StatusTypeDef MPU6050_CalibrateGyro(void)
{
  uint8_t buffer[MPU_FRAME_BYTES];
  uint32_t sample_count = 0;
  float gyro_mean[3] = {0};
  float gyro_m2[3] = {0};
  float accel_mean[3] = {0};
  float accel_m2[3] = {0};
  uint8_t accel_invalid = 0;
  uint32_t start_tick = HAL_GetTick();
  startup_diagnostic = (MPU6050_StartupDiagnostic){
    .reason = "ok", .who_am_i = startup_diagnostic.who_am_i, .axis = '-'
  };
    MPU6050_InvalidateControlSample(MPU6050_SAMPLE_NOT_READY, 0.0f, NULL);
  filter_initialized = recovery_pending = quiet_started = bad_accel_norm_streak = 0;
  HAL_Delay(50); /* 等待唤醒后的陀螺仪稳定，电机此时尚未使能。 */
  for (uint32_t attempt = 0; attempt < CALIBRATION_ATTEMPTS; attempt++)
  {
    startup_diagnostic.attempts = attempt + 1U;
    HAL_StatusTypeDef status = MPU6050_ReadFrame(buffer);
    HAL_Delay(1);
    if (status != HAL_OK)
    {
      startup_diagnostic.read_failures++;
      MPU6050_RecordI2CFailure(ACCEL_XOUT_H_REG, status);
      continue;
    }

    float accel[3];
    float gyro[3];
    float norm_sq = 0.0f;
    for (int axis = 0; axis < 3; axis++)
    {
      accel[axis] = MPU6050_DecodeAxis(&buffer[axis * 2], 16384.0f);
      gyro[axis] = MPU6050_DecodeAxis(&buffer[8 + axis * 2], 131.0f);
      startup_diagnostic.last_accel_g[axis] = accel[axis];
      norm_sq += accel[axis] * accel[axis];
    }
    if (norm_sq < 0.64f || norm_sq > 1.44f)
    {
      startup_diagnostic.reason = "accel_norm_g";
      startup_diagnostic.value = sqrtf(norm_sq);
      startup_diagnostic.limit = norm_sq < 0.64f ? 0.8f : 1.2f;
      accel_invalid = 1;
      break; /* 静止时合加速度应接近 1g。 */
    }

    sample_count++;
    for (int axis = 0; axis < 3; axis++)
    {
      /* Welford 算法：逐步计算均值和波动，保留负数与小数精度。 */
      float delta = gyro[axis] - gyro_mean[axis];
      gyro_mean[axis] += delta / (float)sample_count;
      gyro_m2[axis] += delta * (gyro[axis] - gyro_mean[axis]);
      delta = accel[axis] - accel_mean[axis];
      accel_mean[axis] += delta / (float)sample_count;
      accel_m2[axis] += delta * (accel[axis] - accel_mean[axis]);
    }
  }
  startup_diagnostic.sample_count = sample_count;
  startup_diagnostic.elapsed_ms = (uint32_t)(HAL_GetTick() - start_tick);
  for (int axis = 0; axis < 3; axis++)
  {
    startup_diagnostic.last_accel_norm_g +=
        startup_diagnostic.last_accel_g[axis] * startup_diagnostic.last_accel_g[axis];
    startup_diagnostic.gyro_mean_dps[axis] = gyro_mean[axis];
    if (sample_count >= 2U)
    {
      startup_diagnostic.gyro_stddev_dps[axis] =
          sqrtf(gyro_m2[axis] / (float)(sample_count - 1U));
      startup_diagnostic.accel_stddev_g[axis] =
          sqrtf(accel_m2[axis] / (float)(sample_count - 1U));
    }
  }
  startup_diagnostic.last_accel_norm_g = sqrtf(startup_diagnostic.last_accel_norm_g);
  if (accel_invalid)
  {
    return HAL_ERROR;
  }
  if (sample_count < CALIBRATION_MIN_SAMPLES)
  {
    startup_diagnostic.reason = "too_few_samples";
    startup_diagnostic.value = (float)sample_count;
    startup_diagnostic.limit = (float)CALIBRATION_MIN_SAMPLES;
    return HAL_ERROR;
  }

  for (int axis = 0; axis < 3; axis++)
  {
    float gyro_variance = gyro_m2[axis] / (float)(sample_count - 1U);
    float accel_variance = accel_m2[axis] / (float)(sample_count - 1U);
    if (fabsf(gyro_mean[axis]) > CALIBRATION_MAX_BIAS_DPS)
    {
      startup_diagnostic.reason = "gyro_bias_dps";
      startup_diagnostic.axis = "XYZ"[axis];
      startup_diagnostic.value = gyro_mean[axis];
      startup_diagnostic.limit = CALIBRATION_MAX_BIAS_DPS;
      return HAL_ERROR;
    }
    if (gyro_variance > CALIBRATION_GYRO_STDDEV_DPS * CALIBRATION_GYRO_STDDEV_DPS)
    {
      startup_diagnostic.reason = "gyro_stddev_dps";
      startup_diagnostic.axis = "XYZ"[axis];
      startup_diagnostic.value = startup_diagnostic.gyro_stddev_dps[axis];
      startup_diagnostic.limit = CALIBRATION_GYRO_STDDEV_DPS;
      return HAL_ERROR;
    }
    if (accel_variance > CALIBRATION_ACCEL_STDDEV_G * CALIBRATION_ACCEL_STDDEV_G)
    {
      startup_diagnostic.reason = "accel_stddev_g";
      startup_diagnostic.axis = "XYZ"[axis];
      startup_diagnostic.value = startup_diagnostic.accel_stddev_g[axis];
      startup_diagnostic.limit = CALIBRATION_ACCEL_STDDEV_G;
      return HAL_ERROR;
    }
  }
  /* 整次校准通过后才提交，失败时保留原零偏。 */
  for (int axis = 0; axis < 3; axis++)
  {
    gyro_bias[axis] = gyro_mean[axis];
  }
  return HAL_OK;
}
                                                                   
