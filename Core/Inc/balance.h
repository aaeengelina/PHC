#ifndef __BALANCE_H

#define __BALANCE_H
#include <stdint.h>
#include "mpu6050.h"
#define PWM_MAX 7200 /* 与 TIM1 的 ARR+1 一致 */
#define BALANCE_DRIVE_MAX (PWM_MAX * 95 / 100)
#define ANGLE_TRIM_DEG 12.4f /* 机械中值：实测42s自主平衡均值约12.4° */
#define BALANCE_TILT_LIMIT_DEG 25.0f /* 前后俯仰与左右侧倾独立保护 */
#define BALANCE_START_PITCH_WINDOW_DEG 3.0f
#define BALANCE_START_MAX_PITCH_RATE_DPS 5.0f
#define BALANCE_START_HOLD_MS 200U

/* 地面 A/B 对照：直立增益不变，只切换速度外环是否修正目标角。 */
#define BALANCE_UPRIGHT_KP_DEFAULT 50.0f
#define BALANCE_UPRIGHT_KD_DEFAULT 0.75f
#define BALANCE_SPEED_FC_HZ 2.5f

/* Shared polarity from the upright PD output to both motor commands. */
#define BALANCE_DRIVE_SIGN (-1)

/* 1：应用速度环修正；0：旁路修正，但保留同样的轮速滤波与日志。 */
#define BALANCE_APPLY_SPEED_REF 1
#if BALANCE_APPLY_SPEED_REF
#define BALANCE_SPEED_MODE "cps1"
#else
#define BALANCE_SPEED_MODE "bypass"
#endif

/* 转向同步与偏航阻尼环：抑制单轮静摩擦差与撞障绕轮转圈。 */
#define BALANCE_YAW_VEL_GAIN   10.0f  /* PWM per 1000 cps of (L_cps + R_cps) */
#define BALANCE_YAW_GYRO_GAIN  6.0f   /* PWM per deg/s of Gyro_Z */
#define BALANCE_YAW_MAX_PWM    600    /* 差速限幅，留足直立环主控余量 */

typedef enum {
 BALANCE_STOP_NONE = 0,
 BALANCE_STOP_DISABLED,
 BALANCE_STOP_IMU_INVALID,
 BALANCE_STOP_IMU_TIMEOUT,
 BALANCE_STOP_ANGLE,
 BALANCE_STOP_SIDE_TILT
} BalanceStopReason_t;

/* First stop, plus the preceding driven control interval, if one exists. */
typedef struct {
 uint32_t tick_ms;
 int32_t prev_pwm_cmd;
 int16_t left_delta;
 int16_t right_delta;
 uint16_t window_ms; /* Nominal encoder period; zero means no prior drive frame. */
} BalanceTripDrive_t;

/* 与实际控制链对应：内环用角速度做 D；外环的 I 项和限幅单位都是度。 */
typedef struct {
 float kp, kd;
 uint8_t flag; /* 运行许可；保护锁存后清零 */
} UprightPD_t;

typedef struct {
 float kp, ki, integral, integral_max, output_max;
 uint8_t flag; /* 速度估算已启用，与是否把结果送进内环是两回事 */
} SpeedPI_t;

typedef struct {
 UprightPD_t upright;
 SpeedPI_t speed;
 float theta_ref; /* 直立环目标 = 机械中值 + 速度环修正 */
 int16_t assist; /* Signed common PWM addition at near-rest. */
 int16_t match_add; /* signed extra command on the slower wheel */
 int16_t wheel_trim; /* positive: reduce left magnitude; negative: reduce right */
 float u_theta; /* 直立环输出（PWM 计数） */
 float p_term;  /* 限幅前的 P 项（PWM 计数） */
 float d_term;  /* 限幅前的 D 项（PWM 计数） */
 float v_filtered_cps; /* 左右统一方向后的平均计数/s，未标定为 m/s */
 BalanceStopReason_t stop_reason;
 float stop_pitch_deg;
 float stop_roll_deg;
 uint32_t stop_sample_age_ms;
 MPU6050_SampleFault_t stop_imu_fault;
 float stop_accel_norm_g;
 BalanceTripDrive_t trip_drive;
} Balance_t;

/* TIM4 实际使用的输入与它产生的输出，始终属于同一次控制执行。 */
typedef struct {
 float pitch_deg;
 float accel_pitch_deg;
 float roll_deg;
 float gyro_dps;
 float theta_ref, v_filtered_cps;
 int16_t assist;
 float pwm_cmd;
 float p_term;
 float d_term;
 MPU6050_Raw6 raw6;
 uint32_t sample_tick, ctrl_age_ms;
 uint8_t valid;
 uint8_t run;
 BalanceStopReason_t stop_reason;
 float stop_pitch_deg;
 float stop_roll_deg;
 uint32_t stop_sample_age_ms;
 MPU6050_SampleFault_t stop_imu_fault;
 float stop_accel_norm_g;
 BalanceTripDrive_t trip_drive;
} BalanceTelemetry_t;

/* One row per TIM4 decision, including the first brake. */
#define BALANCE_TRACE_CAPACITY 21U
typedef struct {
 MPU6050_Raw6 raw6;
 uint32_t tick_ms, sample_tick;
 float pitch_deg, accel_pitch_deg, gyro_dps, accel_norm_g, ax_g, ay_g, az_g;
 int16_t assist;
 float theta_ref, v_filtered_cps;
 int32_t pwm_cmd;
 int16_t wheel_trim, match_add;
 int16_t left_delta, right_delta; /* Counts over the interval ending at tick_ms. */
 uint8_t valid;
 MPU6050_SampleFault_t fault;
 BalanceStopReason_t stop;
} BalanceTraceRow;
void Balance_TraceRecord(const MPU6050_ControlSample *sample, uint32_t tick, int16_t left_delta, int16_t right_delta);
unsigned Balance_TraceRead(unsigned index, BalanceTraceRow *out);

typedef struct { int sign; unsigned ticks; } BalanceAssist;
typedef struct {
 uint32_t first_tick, last_tick;
 uint8_t tracking;
} BalanceStartHold;

/* Startup only: HAL_BUSY while positioning, HAL_OK when ready, HAL_ERROR on a fault. */
HAL_StatusTypeDef Balance_CheckStartPose(BalanceStartHold *hold, const MPU6050_ControlSample *sample,
                                        uint32_t now, float target_deg);
int Balance_AssistStep(BalanceAssist *s, int enabled, int cmd, float offset, float rate, int dl, int dr);
extern Balance_t g_bal;
void Balance_SpeedInit(void); /* 启动时调用一次，不在中断内计算指数 */
void Balance_SpeedReset(void);
float Balance_SpeedStep(int16_t dl, int16_t dr); /* TIM4 每拍调用，返回目标倾角修正（度） */
int Balance_YawStep(int16_t dl, int16_t dr, float yaw_gyro_dps); /* 返回差速 PWM：left=cmd+turn, right=cmd-turn */
int32_t Balance_Upright_Update(float theta_deg, float gyro_dps, float theta_ref);
void Balance_PublishTelemetry(const MPU6050_ControlSample *sample, uint32_t control_tick);
BalanceTelemetry_t Balance_GetTelemetry(void);
const char *Balance_StopReasonName(BalanceStopReason_t reason);
#endif /* __BALANCE_H */
