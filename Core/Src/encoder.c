#include <encoder.h>

#include "deadzone.h"
#include "wheel_match.h"
#include<stdint.h>
#include "main.h"
#include "mpu6050.h"
#include "balance.h"
#include "tb6612.h"
volatile EncoderStartCounts encoder_left_start, encoder_right_start;
volatile uint32_t encoder_start_rest_rearms;
volatile uint32_t tim4_callback_count = 0;
volatile uint32_t encoder_left_total_count = 0;
volatile uint32_t encoder_right_total_count = 0;
volatile int16_t encoder_left_delta = 0;
volatile int16_t encoder_right_delta = 0;
volatile int32_t encoder_left_speed_cps = 0;
volatile int32_t encoder_right_speed_cps = 0;

static uint16_t last_left_counter = 0;
static uint16_t last_right_counter = 0;
static uint8_t previous_drive_valid;
static unsigned startup_drive_steps;
static WheelMatch match;
static WheelStartAssist wheel_start;
static BalanceAssist assist;

#ifdef PHC_BENCH_A
/* One pass, with a full brake interval between independent starts. */
static int MotorBench_Command(uint32_t frame)
{
    static const int16_t steps[] = {450, 700, 1000, 1400, -450, -700, -1000, -1400};
    const unsigned settle = 2U * ENCODER_SAMPLE_HZ;
    const unsigned on = ENCODER_SAMPLE_HZ / 2U;
    const unsigned period = on + ENCODER_SAMPLE_HZ;
    if (frame < settle) return 0;
    const uint32_t elapsed = frame - settle;
    const uint32_t stage = elapsed / period;
    if (stage >= sizeof(steps) / sizeof(steps[0])) {
        g_bal.upright.flag = 0; /* Next tick records the normal disabled stop. */
        return 0;
    }
    return elapsed % period < on ? steps[stage] : 0;
}
#else
/* Limit magnitude only; the PD can still command zero or reverse immediately. */
static int32_t Startup_LimitCommand(int32_t cmd)
{
    if (startup_drive_steps >= START_RAMP_STEPS) return cmd;
    ++startup_drive_steps;
    const int32_t limit = (int32_t)(BALANCE_DRIVE_MAX * startup_drive_steps / START_RAMP_STEPS);
    return cmd > limit ? limit : (cmd < -limit ? -limit : cmd);
}

#endif

void Encoder_Speed_Init(void)
{
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);

    last_left_counter = 0;
    last_right_counter = 0;
    previous_drive_valid = 0;
    startup_drive_steps = 0;
    if (g_bal.speed.flag) Balance_SpeedReset();
    assist = (BalanceAssist){0};
    g_bal.assist = 0;
    match = (WheelMatch){0};
    wheel_start = (WheelStartAssist){0};
    g_bal.match_add = g_bal.wheel_trim = 0;
    encoder_start_rest_rearms = 0;
    encoder_left_start = (EncoderStartCounts){0};
    encoder_right_start = (EncoderStartCounts){0};
    tim4_callback_count = 0;
    encoder_left_total_count = 0;
    encoder_right_total_count = 0;
    encoder_left_delta = 0;
    encoder_right_delta = 0;
    encoder_left_speed_cps = 0;
    encoder_right_speed_cps = 0;
}

/* Main context only. Read I2C outside the ISR, once per timer period.
   If rollover interrupts the snapshot, retry on the next main loop. */
uint8_t Encoder_ClaimIMUSlot(uint32_t *last_period)
{
    uint32_t period = tim4_callback_count;
    uint32_t phase = __HAL_TIM_GET_COUNTER(&htim4);
    if (period != tim4_callback_count || period == *last_period || phase < IMU_READ_PHASE_COUNT)
        return 0;
    *last_period = period;
    return 1;
}

static int16_t Encoder_CounterDelta(uint16_t current, uint16_t previous)
{
    /* Signed subtraction also handles one 16-bit counter wrap-around. */
    return (int16_t)(current - previous);
}


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    uint16_t current_left;
    uint16_t current_right;

    if (htim->Instance != TIM4)
    {
        return;
    }
    tim4_callback_count++;
    
    current_left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    current_right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);

    encoder_left_delta = Encoder_CounterDelta(current_left, last_left_counter);
    encoder_right_delta = Encoder_CounterDelta(current_right, last_right_counter);

    last_left_counter = current_left;
    last_right_counter = current_right;

    encoder_left_total_count += (uint32_t)(int32_t)encoder_left_delta;
    encoder_right_total_count += (uint32_t)(int32_t)encoder_right_delta;

    /* One delta is the count in 10 ms; multiply by 100 to get counts/s. */
    encoder_left_speed_cps = (int32_t)encoder_left_delta * ENCODER_SAMPLE_HZ;
    encoder_right_speed_cps = (int32_t)encoder_right_delta * ENCODER_SAMPLE_HZ;
    
    // PD 和角度保护都只使用这一份快照，不再分别读取全局姿态。
    MPU6050_ControlSample sample = MPU6050_GetControlSample();
    uint32_t control_tick = HAL_GetTick();
    uint32_t sample_age = control_tick - sample.sample_tick;
    const uint8_t pitch_over_limit = sample.pitch_deg > BALANCE_TILT_LIMIT_DEG ||
                                     sample.pitch_deg < -BALANCE_TILT_LIMIT_DEG;
    const uint8_t roll_over_limit = sample.roll_deg > BALANCE_TILT_LIMIT_DEG ||
                                    sample.roll_deg < -BALANCE_TILT_LIMIT_DEG;
    if (!g_bal.upright.flag || !sample.valid ||
        sample_age > MPU6050_CONTROL_TIMEOUT_MS || pitch_over_limit || roll_over_limit)
    {
        /* Preserve the first cause even when later samples recover. */
        if (g_bal.stop_reason == BALANCE_STOP_NONE)
        {
            if (!g_bal.upright.flag)
                g_bal.stop_reason = BALANCE_STOP_DISABLED;
            else if (!sample.valid)
                g_bal.stop_reason = BALANCE_STOP_IMU_INVALID;
            else if (sample_age > MPU6050_CONTROL_TIMEOUT_MS)
                g_bal.stop_reason = BALANCE_STOP_IMU_TIMEOUT;
            else if (pitch_over_limit)
                g_bal.stop_reason = BALANCE_STOP_ANGLE;
            else
                g_bal.stop_reason = BALANCE_STOP_SIDE_TILT;
            g_bal.stop_imu_fault = (g_bal.stop_reason == BALANCE_STOP_IMU_INVALID)
                                       ? sample.fault : MPU6050_SAMPLE_OK;
            g_bal.stop_accel_norm_g = (g_bal.stop_imu_fault == MPU6050_SAMPLE_ACCEL_NORM ||
                                       g_bal.stop_imu_fault == MPU6050_SAMPLE_ACCEL_Z)
                                          ? sample.fault_accel_norm_g : 0.0f;
            g_bal.stop_pitch_deg = sample.pitch_deg;
            g_bal.stop_roll_deg = sample.roll_deg;
            g_bal.stop_sample_age_ms = sample_age;
            g_bal.trip_drive = (BalanceTripDrive_t){.tick_ms = control_tick};
            if (previous_drive_valid)
            {
                /* Deltas end just before this brake; the previous command drove that window. */
                g_bal.trip_drive.prev_pwm_cmd = (int32_t)g_bal.u_theta;
                g_bal.trip_drive.left_delta = encoder_left_delta;
                g_bal.trip_drive.right_delta = encoder_right_delta;
                g_bal.trip_drive.window_ms = 1000U / ENCODER_SAMPLE_HZ;
            }
        }
        if (g_bal.speed.flag) Balance_SpeedReset();
        previous_drive_valid = 0;
        match = (WheelMatch){0};
        wheel_start = (WheelStartAssist){0};
        g_bal.match_add = g_bal.wheel_trim = 0;
        assist = (BalanceAssist){0};
        g_bal.assist = 0;
        g_bal.u_theta = 0;
        g_bal.p_term = 0;
        g_bal.d_term = 0;
        // 故障停止后保持禁止输出，重启并校准后才重新允许运行。
        g_bal.upright.flag = 0;
        TB6612_Stop(&g_tb6612, TB6612_MOTOR_A, TB6612_BRAKE);
        TB6612_Stop(&g_tb6612, TB6612_MOTOR_B, TB6612_BRAKE);
        Balance_TraceRecord(&sample, control_tick, encoder_left_delta, encoder_right_delta);
        Balance_PublishTelemetry(&sample, control_tick);
        return;
    }

#ifdef PHC_BENCH_A
    const int left = MotorBench_Command(tim4_callback_count - 1U);
    const int right = 0;
    g_bal.u_theta = left;
#else
    const int previous = (int)g_bal.u_theta;
    const int allow_trim = previous_drive_valid && startup_drive_steps >= START_RAMP_STEPS;
    /* 首 200 ms 留给原起步斜坡；有效性和绝对倾角检查均已在上方通过。 */
    if (g_bal.speed.flag) {
        const float speed_offset = allow_trim ? Balance_SpeedStep(encoder_left_delta, encoder_right_delta) : 0.0f;
        g_bal.theta_ref = ANGLE_TRIM_DEG + (BALANCE_APPLY_SPEED_REF ? speed_offset : 0.0f);
    }
        g_bal.u_theta = Startup_LimitCommand(Balance_Upright_Update(sample.pitch_deg, sample.gyro_dps,
                                                               g_bal.theta_ref));
#if DEADZONE_ENABLE
    g_bal.assist = 0;
    g_bal.match_add = 0;
    const int cmd = (int)g_bal.u_theta;
    const int turn = allow_trim ? Balance_YawStep(encoder_left_delta, encoder_right_delta, sample.yaw_gyro_dps) : 0;
    g_bal.wheel_trim = (int16_t)turn;
    const DeadzoneConfig dz = Deadzone_DefaultConfig((int16_t)BALANCE_DRIVE_MAX);
    const int left = Deadzone_ApplyWheel(cmd + turn, dz.left_pos, dz.left_neg, dz.knee, dz.max_pwm);
    const int right = Deadzone_ApplyWheel(cmd - turn, dz.right_pos, dz.right_neg, dz.knee, dz.max_pwm);
    (void)previous;
#else
    g_bal.assist = (int16_t)Balance_AssistStep(&assist, allow_trim, (int)g_bal.u_theta,
                         sample.pitch_deg-g_bal.theta_ref, sample.gyro_dps, encoder_left_delta, encoder_right_delta);
    g_bal.u_theta += g_bal.assist;
    const int cmd = (int)g_bal.u_theta;
    const int trim = allow_trim ? WheelMatch_Update(&match, previous, cmd, encoder_left_delta, encoder_right_delta) : 0;
    g_bal.wheel_trim = (int16_t)trim;
    int left, right;
    WheelMatch_Mix(cmd, trim, match.both_ticks, &left, &right);
    g_bal.match_add = (int16_t)(trim > 0 ? (right-cmd) : (left-cmd));
    if (allow_trim) {
        const int boost = WheelStartAssist_Apply(&wheel_start, previous, cmd,
                              encoder_left_delta, encoder_right_delta, &left, &right);
        g_bal.match_add += boost;
        if (wheel_start.rearmed_at_rest) ++encoder_start_rest_rearms;
        volatile EncoderStartCounts *counts = wheel_start.wheel == WHEEL_START_LEFT
                                             ? &encoder_left_start : &encoder_right_start;
        if (boost != 0) ++counts->applied_ticks;
        else if (wheel_start.budget_limited) ++counts->budget_limited_ticks;
        else if (wheel_start.reserve_held) ++counts->reserve_held_ticks;
    }
#endif
#endif
    TB6612_SetSpeed(&g_tb6612, TB6612_MOTOR_A, left);
    TB6612_SetSpeed(&g_tb6612, TB6612_MOTOR_B, right);
    TB6612_Enable(&g_tb6612, 1);
    previous_drive_valid = 1;
    Balance_TraceRecord(&sample, control_tick, encoder_left_delta, encoder_right_delta);
    Balance_PublishTelemetry(&sample, control_tick);
}



/* Wheel speed comes only from the TIM2/TIM3 hardware encoders (TI12, x4).
   The legacy EXTI software decoder was removed; nothing configured those pins as interrupts. */
