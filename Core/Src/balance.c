#include "balance.h"
#include "encoder.h"
#include <math.h>
#include "main.h"
#define DEG_TO_PWM_GAIN 11.0f /* °→PWM 的换算，原因见下方 */
Balance_t g_bal;
static volatile BalanceTelemetry_t control_telemetry = {0};

HAL_StatusTypeDef Balance_CheckStartPose(BalanceStartHold *hold, const MPU6050_ControlSample *sample,
                                        uint32_t now, float target_deg)
{
 if (!sample->valid || now - sample->sample_tick > MPU6050_CONTROL_TIMEOUT_MS ||
     !(fabsf(sample->pitch_deg) <= BALANCE_TILT_LIMIT_DEG && fabsf(sample->roll_deg) <= BALANCE_TILT_LIMIT_DEG)) {
   hold->tracking = 0;
   return HAL_ERROR;
 }
 if (!(fabsf(sample->pitch_deg - target_deg) <= BALANCE_START_PITCH_WINDOW_DEG &&
       fabsf(sample->gyro_dps) <= BALANCE_START_MAX_PITCH_RATE_DPS)) {
   hold->tracking = 0;
   return HAL_BUSY;
 }
 /* Measure a continuous hold in fresh IMU samples, including across tick wrap. */
 uint32_t tick = sample->sample_tick;
 if (!hold->tracking || tick - hold->last_tick > 2U * (1000U / ENCODER_SAMPLE_HZ)) {
   hold->first_tick = tick;
   hold->tracking = 1;
 }
 hold->last_tick = tick;
 return tick - hold->first_tick >= BALANCE_START_HOLD_MS ? HAL_OK : HAL_BUSY;
}

/* Single ISR writer. Once frozen, rows are immutable until reboot. */
static BalanceTraceRow trace[BALANCE_TRACE_CAPACITY];
static unsigned trace_next, trace_count;
static volatile uint8_t trace_frozen;

void Balance_TraceRecord(const MPU6050_ControlSample *s, uint32_t tick, int16_t left_delta, int16_t right_delta)
{
 if (trace_frozen) return;
 trace[trace_next] = (BalanceTraceRow){.tick_ms=tick, .sample_tick=s->sample_tick,
   .pitch_deg=s->pitch_deg, .accel_pitch_deg=s->accel_pitch_deg, .gyro_dps=s->gyro_dps,
   .assist=g_bal.assist, .wheel_trim=g_bal.wheel_trim, .match_add=g_bal.match_add, .theta_ref=g_bal.theta_ref, .v_filtered_cps=g_bal.v_filtered_cps, .left_delta=left_delta, .right_delta=right_delta,
   .raw6=s->raw6, .ax_g=s->ax_g, .ay_g=s->ay_g, .az_g=s->az_g,
   .accel_norm_g=s->accel_norm_g, .pwm_cmd=(int32_t)g_bal.u_theta,
   .valid=s->valid, .fault=s->fault, .stop=g_bal.stop_reason};
 trace_next = (trace_next + 1U) % BALANCE_TRACE_CAPACITY;
 if (trace_count < BALANCE_TRACE_CAPACITY) ++trace_count;
 if (g_bal.stop_reason != BALANCE_STOP_NONE) trace_frozen = 1U;
}

/* Return total frozen rows, or zero if the requested row is unavailable. */
unsigned Balance_TraceRead(unsigned index, BalanceTraceRow *out)
{
 if (!trace_frozen || index >= trace_count) return 0;
 *out = trace[(trace_next + BALANCE_TRACE_CAPACITY - trace_count + index) % BALANCE_TRACE_CAPACITY];
 return trace_count;
}

const char *Balance_StopReasonName(BalanceStopReason_t reason)
{
 switch (reason)
 {
  case BALANCE_STOP_NONE: return "none";
  case BALANCE_STOP_DISABLED: return "disabled";
  case BALANCE_STOP_IMU_INVALID: return "imu_invalid";
  case BALANCE_STOP_IMU_TIMEOUT: return "imu_timeout";
  case BALANCE_STOP_ANGLE: return "angle";
  case BALANCE_STOP_SIDE_TILT: return "side_tilt";
  default: return "unknown";
 }
}

/* 由 TIM4 在完成控制或执行刹车后调用。 */
void Balance_PublishTelemetry(const MPU6050_ControlSample *sample, uint32_t control_tick)
{
 BalanceTelemetry_t next = {
  .pitch_deg = sample->pitch_deg,
  .accel_pitch_deg = sample->accel_pitch_deg,
  .roll_deg = sample->roll_deg,
  .gyro_dps = sample->gyro_dps,
  .theta_ref = g_bal.theta_ref, .v_filtered_cps = g_bal.v_filtered_cps,
  .assist = g_bal.assist, .pwm_cmd = g_bal.u_theta,
  .p_term = g_bal.p_term,
  .d_term = g_bal.d_term,
  .sample_tick = sample->sample_tick,
  .raw6 = sample->raw6,
  .ctrl_age_ms = control_tick - sample->sample_tick,
  .valid = sample->valid,
  .run = g_bal.upright.flag,
  .stop_reason = g_bal.stop_reason,
  .stop_pitch_deg = g_bal.stop_pitch_deg,
  .stop_roll_deg = g_bal.stop_roll_deg,
  .stop_sample_age_ms = g_bal.stop_sample_age_ms,
  .stop_imu_fault = g_bal.stop_imu_fault,
  .stop_accel_norm_g = g_bal.stop_accel_norm_g,
  .trip_drive = g_bal.trip_drive
 };
 uint32_t saved_mask = __get_PRIMASK();
 __disable_irq();
 control_telemetry = next;
 __set_PRIMASK(saved_mask);
}

BalanceTelemetry_t Balance_GetTelemetry(void)
{
 BalanceTelemetry_t snapshot;
 uint32_t saved_mask = __get_PRIMASK();
 __disable_irq();
 snapshot = control_telemetry;
 __set_PRIMASK(saved_mask);
 return snapshot;
}

/* 零速外环：只调直立环的目标角，不直接调 PWM。两轮每转计数未标定，
 * 误差用 1 万 counts/s 为单位。Kp 的单位是度/单位误差，Ki 再除以秒。
 * 这些是本车试运行起点，不是教程中基于 m/s 的增益。 */
#define SPEED_UNIT_CPS 10000.0f
#define SPEED_FC_HZ BALANCE_SPEED_FC_HZ
static float speed_alpha;

void Balance_SpeedReset(void)
{
 g_bal.speed.integral = 0.0f; /* 存的是已换算成度的 I 项，不是速度 */
 g_bal.v_filtered_cps = 0.0f;
 g_bal.theta_ref = ANGLE_TRIM_DEG;
}

void Balance_SpeedInit(void)
{
 /* tau=1/(2*pi*fc)；alpha 随实际配置的采样频率计算，不在 100 Hz ISR 里调用 expf。 */
 speed_alpha = 1.0f - expf(-6.283185307f * SPEED_FC_HZ / ENCODER_SAMPLE_HZ);
 g_bal.speed = (SpeedPI_t){.kp=0.75f, .ki=0.05f, .integral_max=1.5f, .output_max=6.5f, .flag=1};
 Balance_SpeedReset();
}

static float SpeedClamp(float x, float limit)
{
 return x > limit ? limit : (x < -limit ? -limit : x);
}

float Balance_SpeedStep(int16_t dl, int16_t dr)
{
 /* 正向直行时 TIM2 增、TIM3 减。保留符号求平均；原地转向不应被当作前进。 */
 const float raw = ((int32_t)dl - (int32_t)dr) * (0.5f * ENCODER_SAMPLE_HZ);
 g_bal.v_filtered_cps += speed_alpha * (raw - g_bal.v_filtered_cps);
 const float error = -g_bal.v_filtered_cps / SPEED_UNIT_CPS; /* 目标车速 = 0 */
 const float p = g_bal.speed.kp * error;
 const float di = g_bal.speed.ki * error / ENCODER_SAMPLE_HZ;
 const float candidate = SpeedClamp(g_bal.speed.integral + di, g_bal.speed.integral_max);
 /* 若将来启用 I：输出饱和时不向饱和方向继续积累，但允许反向退饱和。 */
 if (g_bal.speed.ki == 0.0f) g_bal.speed.integral = 0.0f;
 else if (!((di > 0 && p+candidate > g_bal.speed.output_max) ||
            (di < 0 && p+candidate < -g_bal.speed.output_max)))
  g_bal.speed.integral = candidate;
 return SpeedClamp(p + g_bal.speed.integral, g_bal.speed.output_max);
}

/* 转向同步与偏航阻尼：
 * 正向直行时 L_cps > 0, R_cps < 0；当右轮比左轮快（左转）时 L_cps + R_cps < 0 且 Gyro_Z < 0。
 * 返回正的 turn 时 left = cmd + turn 增大、right = cmd - turn 减小，自动纠正偏航并推开卡滞轮。 */
int Balance_YawStep(int16_t dl, int16_t dr, float yaw_gyro_dps)
{
 const float yaw_vel_kcps = ((int32_t)dl + (int32_t)dr) * (ENCODER_SAMPLE_HZ / 1000.0f);
 float turn = -BALANCE_YAW_VEL_GAIN * yaw_vel_kcps - BALANCE_YAW_GYRO_GAIN * yaw_gyro_dps;
 if (turn > (float)BALANCE_YAW_MAX_PWM) turn = (float)BALANCE_YAW_MAX_PWM;
 else if (turn < -(float)BALANCE_YAW_MAX_PWM) turn = -(float)BALANCE_YAW_MAX_PWM;
 return (int)turn;
}

/* Near-rest trial, 100 Hz. No stored torque across motion, reversal or a brake. */
int Balance_AssistStep(BalanceAssist *s, int enabled, int cmd, float offset, float rate, int dl, int dr)
{
 int sign = cmd < 0 ? -1 : 1;
 int power = sign * cmd;
 if (!enabled || power < 240 || power > 800 || !(offset*sign >= 0.30f && offset*sign <= 1.0f) ||
     !(rate >= -3.0f && rate <= 3.0f) || dl < -2 || dl > 2 || dr < -2 || dr > 2) {
  *s = (BalanceAssist){0}; return 0;
 }
 if (s->sign != sign) { s->sign = sign; s->ticks = 0; }
 if (s->ticks < 14U) ++s->ticks;
 return s->ticks <= 4U ? 0 : sign * 12 * (int)(s->ticks-4U);
}

/* 内环：用融合俯仰和陀螺角速度追目标角，返回双轮共用的有符号 PWM。 */
int32_t Balance_Upright_Update(float theta_deg, float gyro_dps, float theta_ref)
{
 float e = theta_ref - theta_deg; /* 角度误差，° */
 /* P：根据姿态误差出力；轮胎须朝车身倒下的方向追，符号需实车验证。 */
 float p = g_bal.upright.kp * DEG_TO_PWM_GAIN * e;
 /* D：直接用角速度，见 4.2.2 */
 float d = -g_bal.upright.kd * DEG_TO_PWM_GAIN * gyro_dps;
 g_bal.p_term = p;
 g_bal.d_term = d;
 float u = BALANCE_DRIVE_SIGN * (p + d);
 /* 输出限幅：留 5% 余量给转向环，见第 1 章 1.4 节 */
 const float UMAX = BALANCE_DRIVE_MAX;
 if (u > UMAX) u = UMAX;
 if (u < -UMAX) u = -UMAX;
 g_bal.u_theta = (int32_t)u;
 return u;
}
