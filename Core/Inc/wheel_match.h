#ifndef WHEEL_MATCH_H
#define WHEEL_MATCH_H
#include <stdint.h>
/* At 100 Hz: signed trim magnitude, positive trims left, negative trims right.
 * Encoder deltas belong to prev_cmd, not cmd. Allow matched redistribution only with sustained motion on BOTH wheels. */
typedef struct { int side; unsigned ticks, both_ticks; } WheelMatch;
int WheelMatch_Update(WheelMatch *s, int prev_cmd, int cmd, int16_t dl, int16_t dr);
void WheelMatch_Mix(int cmd, int trim, unsigned both_ticks, int *left, int *right);

typedef struct {
    enum { WHEEL_START_IDLE, WHEEL_START_LEFT, WHEEL_START_RIGHT } wheel;
    unsigned qualifying_ticks, used_ticks, rest_ticks;
    uint8_t budget_limited; /* Latest eligible sample hit the full pulse budget. */
    uint8_t reserve_held;   /* Low command held back the unused pulse reserve. */
    uint8_t rearmed_at_rest; /* Pulse budget renewed on this tick at confirmed rest. */
} WheelStartAssist;

/* Called once per 10 ms, after wheel matching. Returns the signed PWM added. */
int WheelStartAssist_Apply(WheelStartAssist *s, int prev_cmd, int cmd, int16_t dl, int16_t dr,
                          int *left, int *right);
#endif
