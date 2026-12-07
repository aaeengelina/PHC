#include "wheel_match.h"

static int magnitude(int x) { return x < 0 ? -x : x; }

int WheelMatch_Update(WheelMatch *s, int prev_cmd, int cmd, int16_t dl, int16_t dr)
{
    const int sign = cmd < 0 ? -1 : 1, power = magnitude(cmd);
    const int l = sign * (int)dl, r = -sign * (int)dr;
    const int fast = l > r ? l : r, gap = magnitude(l-r);
    const int side = l > r ? 1 : -1;
    /* Dead band = 5% of faster wheel. Keep the same
       four-tick confirmation, absolute noise floor and PWM caps. */
    const int excess = 20*gap - fast;
    /* Reject reversals, coasting against command, near-rest noise and high effort. */
    if (power < 300 || power >= 4000 || sign*prev_cmd < 300 || sign*prev_cmd >= 4000 ||
        l < 0 || r < 0 || fast < 12 || gap < 4 || excess <= 0) {
        *s = (WheelMatch){0}; return 0;
    }
    if (s->side != side) { *s = (WheelMatch){.side=side}; }
    if (l < 4 || r < 4) s->both_ticks = 0;
    else if (s->both_ticks < 4) ++s->both_ticks;
    if (s->ticks < 4) ++s->ticks;
    if (s->ticks < 4) return 0;
    int cap = power * 8 / 100;
    if (cap > 120) cap = 120;
    if (power > 2500) cap = cap * (4000-power) / 1500;
    /* Full trim at a 25% gap after both wheels turn for four ticks (35% otherwise). */
    const int divisor = s->both_ticks >= 4 ? 4 : 6;
    int trim = cap * excess / (divisor * fast);
    return side * (trim < cap ? trim : cap);
}

/* trim is signed by fast side, not by direction of travel. At low effort
   the slow side receives the amount removed from the fast side. Fade the
   additional output from 2000 to 2500; keep wm1 reduction above that. */
void WheelMatch_Mix(int cmd, int trim, unsigned both_ticks, int *left, int *right)
{
    int sign = cmd < 0 ? -1 : 1, power = magnitude(cmd);
    int back = both_ticks >= 4 && power < 2500 ? magnitude(trim) : 0;
    if (back && power > 2000) back = back * (2500-power) / 500;
    *left = cmd + sign * (trim > 0 ? -trim : back);
    *right = cmd + sign * (trim < 0 ? trim : back);
}

enum {
    START_MIN_PWM = 300, START_MAX_PWM = 1800,
    START_QUIET_COUNTS = 2, START_MOVING_COUNTS = 12,
    START_CONFIRM_TICKS = 4, START_PULSE_TICKS = 16, START_REARM_REST_TICKS = 30,
    START_LOW_EFFORT_TICKS = 8, START_RESERVE_PWM = 550,
    START_PWM_STEP = 40, START_PWM_CAP = 200
};

int WheelStartAssist_Apply(WheelStartAssist *s, int prev_cmd, int cmd, int16_t dl, int16_t dr,
                          int *left, int *right)
{
    const int sign = cmd < 0 ? -1 : 1;
    const int l = sign * (int)dl, r = -sign * (int)dr;
    s->budget_limited = 0;
    s->reserve_held = 0;
    s->rearmed_at_rest = 0;
    if (cmd == 0 || sign * prev_cmd <= 0) {
        *s = (WheelStartAssist){0};
        return 0;
    }

    /* A sustained low command with both wheels quiet ends a physical start attempt,
       even if the next command is in the same direction. A brief dip keeps its budget. */
    if (s->used_ticks && magnitude(prev_cmd) < START_MIN_PWM && magnitude(cmd) < START_MIN_PWM &&
        magnitude(l) <= START_QUIET_COUNTS && magnitude(r) <= START_QUIET_COUNTS) {
        s->qualifying_ticks = 0;
        if (++s->rest_ticks == START_REARM_REST_TICKS) {
            *s = (WheelStartAssist){.rearmed_at_rest = 1};
        }
        return 0;
    }
    s->rest_ticks = 0;

    if ((s->wheel == WHEEL_START_LEFT && l >= START_MOVING_COUNTS) ||
        (s->wheel == WHEEL_START_RIGHT && r >= START_MOVING_COUNTS)) {
        *s = (WheelStartAssist){0};
    }
    const int left_still = magnitude(l) <= START_QUIET_COUNTS && r >= START_MOVING_COUNTS;
    const int right_still = magnitude(r) <= START_QUIET_COUNTS && l >= START_MOVING_COUNTS;
    if (magnitude(cmd) < START_MIN_PWM || magnitude(cmd) > START_MAX_PWM ||
        magnitude(prev_cmd) < START_MIN_PWM || magnitude(prev_cmd) > START_MAX_PWM ||
        (!left_still && !right_still)) {
        s->qualifying_ticks = 0;
        return 0;
    }
    s->wheel = left_still ? WHEEL_START_LEFT : WHEEL_START_RIGHT;
    if (s->used_ticks >= START_PULSE_TICKS) {
        s->budget_limited = 1;
        return 0;
    }
    /* Save the remaining ticks for a higher command if low effort failed to start the wheel. */
    if (s->used_ticks >= START_LOW_EFFORT_TICKS &&
        (magnitude(cmd) < START_RESERVE_PWM || magnitude(prev_cmd) < START_RESERVE_PWM)) {
        s->qualifying_ticks = 0;
        s->reserve_held = 1;
        return 0;
    }
    ++s->qualifying_ticks;
    if (s->qualifying_ticks < START_CONFIRM_TICKS) return 0;

    ++s->used_ticks;
    int boost = ((int)s->qualifying_ticks - START_CONFIRM_TICKS + 1) * START_PWM_STEP;
    if (boost > START_PWM_CAP) boost = START_PWM_CAP;
    int *output = left_still ? left : right;
    *output += sign * boost;
    return sign * boost;
}
