#ifndef ENCODER_H
#define ENCODER_H

#include <main.h>

/* TIM4 is configured for 100 Hz, so each sample period is 10 ms. */
#define ENCODER_SAMPLE_HZ 100U
#define START_RAMP_STEPS 20U

/* Cumulative 10 ms control ticks since Encoder_Speed_Init, retained on brake. */
typedef struct {
    uint32_t applied_ticks;
    uint32_t budget_limited_ticks;
    uint32_t reserve_held_ticks;
} EncoderStartCounts;
extern volatile EncoderStartCounts encoder_left_start, encoder_right_start;
extern volatile uint32_t encoder_start_rest_rearms;
extern volatile uint32_t tim4_callback_count;
/* Raw signed motion accumulated modulo 2^32; unsigned storage allows wrap. */
extern volatile uint32_t encoder_left_total_count;
extern volatile uint32_t encoder_right_total_count;
extern volatile int16_t encoder_left_delta;
extern volatile int16_t encoder_right_delta;
extern volatile int32_t encoder_left_speed_cps;
extern volatile int32_t encoder_right_speed_cps;

/* TIM4: 100 counts per period, one count = 0.1 ms. */
#define IMU_READ_PHASE_COUNT 70U
uint8_t Encoder_ClaimIMUSlot(uint32_t *last_period);
void Encoder_Speed_Init(void);
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);

#endif
