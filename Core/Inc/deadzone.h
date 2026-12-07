#ifndef DEADZONE_H
#define DEADZONE_H

#include <stdint.h>

/* Per-wheel directional feedforward deadzone compensation (dz1).
 *
 * Measured on-bench via D153B_SWEEP (2026-12-03, COM15_2026_12_03.20.21.03.446.txt):
 *   dir=+ : L_up=580, R_up=460, L_dn=240, R_dn=300
 *   dir=- : L_up=470, R_up=470, L_dn=280, R_dn=250
 *
 * Mapping for a wheel with offset `bias` and knee `knee`:
 *   |cmd| == 0      -> 0
 *   |cmd| <  knee   -> linear ramp from 0 to (bias + knee) so small PD commands
 *                      stay continuous across zero without chattering.
 *   |cmd| >= knee   -> sign(cmd) * (bias + |cmd|), clamped to [-max_pwm, +max_pwm].
 */

#ifndef DEADZONE_ENABLE
#define DEADZONE_ENABLE 1
#endif

#define DEADZONE_KNEE_PWM       300
#define DEADZONE_LEFT_POS_PWM   340
#define DEADZONE_LEFT_NEG_PWM   330
#define DEADZONE_RIGHT_POS_PWM  240
#define DEADZONE_RIGHT_NEG_PWM  240

typedef struct {
    int16_t left_pos;
    int16_t left_neg;
    int16_t right_pos;
    int16_t right_neg;
    int16_t knee;
    int16_t max_pwm;
} DeadzoneConfig;

DeadzoneConfig Deadzone_DefaultConfig(int16_t max_pwm);
int Deadzone_ApplyWheel(int cmd, int16_t pos_bias, int16_t neg_bias, int16_t knee, int16_t max_pwm);
void Deadzone_Apply(const DeadzoneConfig *cfg, int cmd, int *left_out, int *right_out);

#endif /* DEADZONE_H */
