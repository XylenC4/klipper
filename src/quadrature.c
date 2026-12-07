// Quadrature (A/B) encoder decoding by polling two GPIO input pins
//
// The pins are sampled from a timer every poll_ticks; each valid
// Gray-code step adds +1 or -1 to a signed position. A sample where
// both channels changed at once (the encoder moved faster than the
// poll rate) cannot be decoded and is counted as an error instead.
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // struct gpio_in
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_read_time
#include "command.h" // DECL_COMMAND
#include "sched.h" // DECL_TASK

struct quadrature {
    struct timer timer;
    uint32_t poll_ticks;
    uint32_t sample_ticks, next_sample_time;
    int32_t position;
    uint32_t errors, last_change_time;
    uint8_t state, flags;
    struct gpio_in pin_a, pin_b;
};

enum {
    QF_PENDING = 1,
};

// Position change for a transition from state (old << 2 | new),
// state = (A << 1) | B.  Forward sequence: 00 -> 01 -> 11 -> 10 -> 00.
// 0 = no change, 2 = invalid (both channels changed)
static const int8_t quad_table[16] = {
     0, +1, -1,  2,
    -1,  0,  2, +1,
    +1,  2,  0, -1,
     2, -1, +1,  0,
};

static struct task_wake quadrature_wake;

static inline uint8_t
quadrature_read(struct quadrature *q)
{
    return (gpio_in_read(q->pin_a) ? 2 : 0) | (gpio_in_read(q->pin_b) ? 1 : 0);
}

static uint_fast8_t
quadrature_event(struct timer *timer)
{
    struct quadrature *q = container_of(timer, struct quadrature, timer);

    uint32_t time = q->timer.waketime;
    uint8_t state = quadrature_read(q);
    if (state != q->state) {
        int8_t step = quad_table[(q->state << 2) | state];
        if (step == 2)
            q->errors++;
        else
            q->position += step;
        q->state = state;
        q->last_change_time = time;
    }

    if (timer_is_before(q->next_sample_time, time)) {
        q->flags |= QF_PENDING;
        q->next_sample_time = time + q->sample_ticks;
        sched_wake_task(&quadrature_wake);
    }

    q->timer.waketime += q->poll_ticks;
    return SF_RESCHEDULE;
}

void
command_config_quadrature(uint32_t *args)
{
    struct quadrature *q = oid_alloc(
        args[0], command_config_quadrature, sizeof(*q));
    q->pin_a = gpio_in_setup(args[1], args[3]);
    q->pin_b = gpio_in_setup(args[2], args[3]);
    q->state = quadrature_read(q);
    q->timer.func = quadrature_event;
}
DECL_COMMAND(command_config_quadrature,
             "config_quadrature oid=%c a_pin=%u b_pin=%u pull_up=%c");

void
command_query_quadrature(uint32_t *args)
{
    struct quadrature *q = oid_lookup(args[0], command_config_quadrature);
    sched_del_timer(&q->timer);
    q->timer.waketime = args[1];
    q->poll_ticks = args[2];
    q->sample_ticks = args[3];
    q->next_sample_time = q->timer.waketime; // report immediately
    q->state = quadrature_read(q);
    sched_add_timer(&q->timer);
}
DECL_COMMAND(command_query_quadrature,
             "query_quadrature oid=%c clock=%u poll_ticks=%u sample_ticks=%u");

void
quadrature_task(void)
{
    if (!sched_check_wake(&quadrature_wake))
        return;

    uint8_t oid;
    struct quadrature *q;
    foreach_oid(oid, q, command_config_quadrature) {
        if (!(q->flags & QF_PENDING))
            continue;
        irq_disable();
        uint32_t waketime = q->timer.waketime;
        int32_t position = q->position;
        uint32_t errors = q->errors;
        uint32_t change_time = q->last_change_time;
        q->flags &= ~QF_PENDING;
        irq_enable();
        sendf("quadrature_state oid=%c next_clock=%u position=%i"
              " errors=%u change_clock=%u",
              oid, waketime, position, errors, change_time);
    }
}
DECL_TASK(quadrature_task);
