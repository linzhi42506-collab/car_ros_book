#ifndef FY_MOTION_GUARD_H
#define FY_MOTION_GUARD_H
/* One source at a time: UART4 or PS2. One TIM6 update = nominally 1 ms.
 * Task calls must be serialized with the TIM6 ISR by OS_ENTER_CRITICAL.
 * Zero-initialized memory starts inhibited. No automatic reset of a fault. */
typedef struct {
    unsigned short command_left;
    unsigned short control_left;
    unsigned char armed;
    unsigned char demand;
    unsigned char applied;
    unsigned char fault; /* 1 serial, 2 control, 3 ultrasound, 4 IR, 5 PS2 */
    unsigned char manual_key;
    unsigned char neutral_polls;
    unsigned char candidate;
} MotionGuard;
extern volatile MotionGuard motion_guard;

static void guard_trip(volatile MotionGuard *g, unsigned char reason)
{
    if (!g->fault) g->fault = reason;
    g->manual_key = g->candidate = g->neutral_polls = 0;
    g->armed = g->demand = g->applied = 0;
}

static int guard_command(volatile MotionGuard *g, int moving)
{
    /* UART never inherits the manual grant. Require its own zero frame. */
    g->neutral_polls = g->candidate = 0;
    if (g->manual_key) {
        g->manual_key = g->armed = g->demand = g->applied = 0;
    }
    if (g->fault || (!g->armed && moving)) return 0;
    g->armed = 1;
    g->command_left = 250;
    if (!moving) g->applied = 0;
    if (moving && !g->demand) g->control_left = 80;
    g->demand = moving ? 1 : 0;
    return 1;
}

static void guard_applied(volatile MotionGuard *g)
{
    if (!g->fault && g->armed && g->demand) {
        g->control_left = 80;
        g->applied = 1;
    }
}

static int guard_tick(volatile MotionGuard *g)
{
    if (!g->armed || g->fault) return 0;
    if (!g->command_left || --g->command_left == 0) {
        if (g->demand) guard_trip(g, g->manual_key ? 5 : 1);
        else g->armed = 0;
        return 0;
    }
    if (!g->demand) return 0;
    if (!g->control_left || --g->control_left == 0) {
        guard_trip(g, 2);
        return 0;
    }
    return g->applied;
}
#endif
