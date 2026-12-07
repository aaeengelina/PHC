#include "deadzone.h"

DeadzoneConfig Deadzone_DefaultConfig(int16_t max_pwm)
{
    return (DeadzoneConfig){
        .left_pos = DEADZONE_LEFT_POS_PWM,
        .left_neg = DEADZONE_LEFT_NEG_PWM,
        .right_pos = DEADZONE_RIGHT_POS_PWM,
        .right_neg = DEADZONE_RIGHT_NEG_PWM,
        .knee = DEADZONE_KNEE_PWM,
        .max_pwm = max_pwm,
    };
}

int Deadzone_ApplyWheel(int cmd, int16_t pos_bias, int16_t neg_bias, int16_t knee, int16_t max_pwm)
{
    if (cmd == 0) return 0;
    const int sign = cmd < 0 ? -1 : 1;
    const int mag = cmd < 0 ? -cmd : cmd;
    const int bias = sign > 0 ? (int)pos_bias : (int)neg_bias;
    int out;
    if (knee > 0 && mag < (int)knee) {
        /* Continuous ramp from 0 to (bias + knee) over [0, knee]. */
        out = (mag * (bias + (int)knee) + (int)knee / 2) / (int)knee;
    } else {
        out = bias + mag;
    }
    if (max_pwm > 0 && out > (int)max_pwm) out = (int)max_pwm;
    return sign * out;
}

void Deadzone_Apply(const DeadzoneConfig *cfg, int cmd, int *left_out, int *right_out)
{
    if (!cfg) {
        *left_out = cmd;
        *right_out = cmd;
        return;
    }
    *left_out = Deadzone_ApplyWheel(cmd, cfg->left_pos, cfg->left_neg, cfg->knee, cfg->max_pwm);
    *right_out = Deadzone_ApplyWheel(cmd, cfg->right_pos, cfg->right_neg, cfg->knee, cfg->max_pwm);
}
