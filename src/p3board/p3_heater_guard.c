// Hard safety limits for the P3 splice heater (PA15, TIM2_CH1 hardware PWM), enforced on the MCU.
//
// Splice heating is open loop (no thermistor), and a hardware PWM keeps running if the firmware hangs. This guard
// watches the real output every 10 ms, whatever the host configured, and calls Klipper's shutdown()
// (which forces all PWM outputs to their default, i.e. heater off) when
//   - the duty cycle is above CONFIG_P3_HEATER_MAX_PWM_PERMILLE (or PA15 is a plain GPIO output driven high),
//   - one activation lasts longer than CONFIG_P3_HEATER_MAX_ON_MS,
//   - it is switched on again less than CONFIG_P3_HEATER_MIN_OFF_MS after it went off,
//   - the total on-time within the last CONFIG_P3_HEATER_WINDOW_MS exceeds CONFIG_P3_HEATER_BUDGET_MS.
// The limits are compile-time (Kconfig), so printer.cfg cannot raise them; they are exported as constants
// so the host module (klippy/extras/p3_heater.py) can check that its own, lower limits fit. After an MCU
// reset the guard assumes the heater was just switched off (the minimum off time applies again).
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_P3_HEATER_*
#include "board/internal.h" // TIM2, GPIOA
#include "board/irq.h" // irq_save
#include "board/misc.h" // timer_read_time
#include "command.h" // shutdown, DECL_CONSTANT
#include "sched.h" // sched_add_timer

#define SAMPLE_US 10000
#define NHIST 32            // on-intervals kept for the budget window (min off time bounds the count)

DECL_CONSTANT("P3_HEATER_MAX_PWM_PERMILLE", CONFIG_P3_HEATER_MAX_PWM_PERMILLE);
DECL_CONSTANT("P3_HEATER_MAX_ON_MS", CONFIG_P3_HEATER_MAX_ON_MS);
DECL_CONSTANT("P3_HEATER_MIN_OFF_MS", CONFIG_P3_HEATER_MIN_OFF_MS);
DECL_CONSTANT("P3_HEATER_BUDGET_MS", CONFIG_P3_HEATER_BUDGET_MS);
DECL_CONSTANT("P3_HEATER_WINDOW_MS", CONFIG_P3_HEATER_WINDOW_MS);

static struct {
    struct timer timer;
    uint32_t last_ticks, ticks_rem, ms;      // own millisecond clock (does not wrap like the 96 MHz timer)
    uint32_t on_since, off_since;
    uint32_t hist_start[NHIST], hist_end[NHIST];
    uint8_t hist_pos, hist_n, on;
} hg;

// current heater duty in permille: hardware PWM on PA15 (AF1 = TIM2_CH1), or PA15 as a plain output
static uint32_t
heater_permille(void)
{
    uint32_t mode = (GPIOA->MODER >> (15 * 2)) & 3;
    if (mode == 1)                                     // GPIO output: on = 100 %
        return (GPIOA->ODR & (1 << 15)) ? 1000 : 0;
    if (mode != 2 || ((GPIOA->AFR[1] >> ((15 - 8) * 4)) & 0xf) != 1 || !(TIM2->CR1 & TIM_CR1_CEN))
        return 0;
    uint32_t top = (uint32_t)TIM2->ARR + 1, ccr = TIM2->CCR1;
    if (ccr >= top)
        return 1000;
    return ccr * 1000 / top;
}

static uint32_t
on_ms_in_window(void)
{
    uint32_t from = hg.ms - CONFIG_P3_HEATER_WINDOW_MS, sum = 0, i;
    for (i = 0; i < hg.hist_n; i++) {
        uint32_t s = hg.hist_start[i], e = hg.hist_end[i];
        if ((int32_t)(e - from) <= 0)
            continue;
        if ((int32_t)(s - from) < 0)
            s = from;
        sum += e - s;
    }
    if (hg.on)
        sum += hg.ms - ((int32_t)(hg.on_since - from) < 0 ? from : hg.on_since);
    return sum;
}

static uint_fast8_t
heater_guard_event(struct timer *t)
{
    uint32_t now = timer_read_time(), dt = now - hg.last_ticks + hg.ticks_rem;
    uint32_t per_ms = CONFIG_CLOCK_FREQ / 1000;
    hg.last_ticks = now;
    hg.ms += dt / per_ms;
    hg.ticks_rem = dt % per_ms;

    uint32_t pm = heater_permille();
    if (pm > CONFIG_P3_HEATER_MAX_PWM_PERMILLE)
        shutdown("P3 heater: power above the MCU limit");
    if (pm && !hg.on) {
        if (hg.ms - hg.off_since < CONFIG_P3_HEATER_MIN_OFF_MS)
            shutdown("P3 heater: switched on again too soon");
        hg.on = 1;
        hg.on_since = hg.ms;
    } else if (!pm && hg.on) {
        hg.on = 0;
        hg.off_since = hg.ms;
        hg.hist_start[hg.hist_pos] = hg.on_since;
        hg.hist_end[hg.hist_pos] = hg.ms;
        hg.hist_pos = (hg.hist_pos + 1) % NHIST;
        if (hg.hist_n < NHIST)
            hg.hist_n++;
    }
    if (hg.on && hg.ms - hg.on_since > CONFIG_P3_HEATER_MAX_ON_MS)
        shutdown("P3 heater: on longer than the MCU limit");
    if (hg.on && on_ms_in_window() > CONFIG_P3_HEATER_BUDGET_MS)
        shutdown("P3 heater: on-time budget exceeded");

    t->waketime += timer_from_us(SAMPLE_US);
    return SF_RESCHEDULE;
}

static void
heater_guard_start(void)
{
    hg.last_ticks = timer_read_time();
    hg.ticks_rem = 0;
    hg.ms = hg.off_since = 0;              // after a reset: as if the heater had just gone off
    hg.on = hg.hist_n = hg.hist_pos = 0;
    hg.timer.func = heater_guard_event;
    hg.timer.waketime = hg.last_ticks + timer_from_us(SAMPLE_US);
    sched_add_timer(&hg.timer);
}

// Started from the first task call, not from a DECL_INIT: Klipper's timer_init (also a DECL_INIT, in no
// fixed order) resets the cycle counter and would leave a timer added before it out of order in the timer
// list (later PWM events would never run).
void
p3_heater_guard_task(void)
{
    static uint8_t started;
    if (started)
        return;
    started = 1;
    irqstatus_t flag = irq_save();
    heater_guard_start();
    irq_restore(flag);
}
DECL_TASK(p3_heater_guard_task);

// Klipper's shutdown clears all timers; PWM outputs are forced to their default (off) and cannot be
// commanded until the host restarts the MCU, which runs the init above again.
