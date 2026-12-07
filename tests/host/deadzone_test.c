#include "deadzone.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    DeadzoneConfig cfg = Deadzone_DefaultConfig(6840);
    int l = 999, r = 999;

    /* Zero command stays zero. */
    Deadzone_Apply(&cfg, 0, &l, &r);
    assert(l == 0 && r == 0);

    /* Monotonicity and continuity across the knee in both directions. */
    int prev_l = 0, prev_r = 0;
    for (int cmd = 1; cmd <= 300; ++cmd) {
        Deadzone_Apply(&cfg, cmd, &l, &r);
        assert(l >= prev_l && r >= prev_r);
        prev_l = l;
        prev_r = r;
    }
    assert(prev_l == 300 + DEADZONE_LEFT_POS_PWM);
    assert(prev_r == 300 + DEADZONE_RIGHT_POS_PWM);

    prev_l = 0;
    prev_r = 0;
    for (int cmd = -1; cmd >= -300; --cmd) {
        Deadzone_Apply(&cfg, cmd, &l, &r);
        assert(l <= prev_l && r <= prev_r);
        prev_l = l;
        prev_r = r;
    }
    assert(prev_l == -(300 + DEADZONE_LEFT_NEG_PWM));
    assert(prev_r == -(300 + DEADZONE_RIGHT_NEG_PWM));

    /* Exact knee boundary matches bias + knee. */
    Deadzone_Apply(&cfg, DEADZONE_KNEE_PWM, &l, &r);
    assert(l == DEADZONE_LEFT_POS_PWM + DEADZONE_KNEE_PWM);
    assert(r == DEADZONE_RIGHT_POS_PWM + DEADZONE_KNEE_PWM);

    /* Clamping at max_pwm. */
    Deadzone_Apply(&cfg, 6840, &l, &r);
    assert(l == 6840 && r == 6840);
    Deadzone_Apply(&cfg, -6840, &l, &r);
    assert(l == -6840 && r == -6840);

    /* NULL config falls back to passthrough. */
    Deadzone_Apply(NULL, 500, &l, &r);
    assert(l == 500 && r == 500);

    printf("deadzone_test PASS\n");
    return 0;
}
