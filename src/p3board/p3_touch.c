// 4-wire resistive touch panel on PA0, PA1, PA2, PA3, read Adafruit-style:
//   plate A = pin_a1 / pin_a2, plate B = pin_b1 / pin_b2
//   read A: a1 high, a2 low, b2 floating, ADC on b1     (position along plate A, the 800 px axis)
//   read B: b1 high, b2 low, a2 floating, ADC on a1     (position along plate B, the 480 px axis)
//   pressure: b1 high, a2 low, ADC on a1 (z1) and b2 (z2): (z2 / z1 - 1) * A * 2.5 / 65536
// Each sample: 3 x (read A, read B), mean of the two closest of three per axis; if A < min_a or
// B < min_b there is no touch (pressure 2000), else the pressure is measured.
// Both plates are briefly driven low before each read and the floating pin has
// a pull-down: on the real panel an untouched floating plate otherwise reads 1500-3300 of 4095 (phantom
// touches); with this an untouched panel reads ~0.
// Values are scaled to 16 bit (12-bit ADC << 4 | >> 8), so the thresholds
// apply unchanged. The MCU only measures; thresholds, scaling and gestures are done on the host.
// Reports "resistive_touch_state" while the panel may be touched and once after it is released.
//
// Copyright (C) 2026  P3 port contributors
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "basecmd.h" // oid_alloc
#include "board/gpio.h" // gpio_adc_setup
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_read_time
#include "command.h" // DECL_COMMAND
#include "generic/armcm_timer.h" // udelay
#include "sched.h" // struct timer

#define SETTLE_US 20            // wait after switching the plates
#define DISCHARGE_US 5          // both plates low before each read
#define NO_TOUCH 2000           // pressure value when the position check fails

struct resistive_touch {
    struct timer timer;
    uint32_t rest_ticks;
    uint32_t pin_a1, pin_a2, pin_b1, pin_b2;
    uint16_t min_a, min_b;
    uint8_t flags;
};

enum { RT_ACTIVE = 1 << 0, RT_REPORTED = 1 << 1 };

static struct task_wake touch_wake;

static uint_fast8_t
touch_event(struct timer *t)
{
    sched_wake_task(&touch_wake);
    t->waketime += container_of(t, struct resistive_touch, timer)->rest_ticks;
    return SF_RESCHEDULE;
}

void
command_config_resistive_touch(uint32_t *args)
{
    struct resistive_touch *rt = oid_alloc(args[0], command_config_resistive_touch
                                           , sizeof(*rt));
    rt->pin_a1 = args[1];
    rt->pin_a2 = args[2];
    rt->pin_b1 = args[3];
    rt->pin_b2 = args[4];
    rt->min_a = args[5];
    rt->min_b = args[6];
    rt->timer.func = touch_event;
    // check the pins once (shuts down on an invalid ADC pin)
    gpio_adc_setup(rt->pin_a1);
    gpio_adc_setup(rt->pin_b1);
    gpio_adc_setup(rt->pin_b2);
    gpio_in_setup(rt->pin_a1, -1);
    gpio_in_setup(rt->pin_a2, -1);
    gpio_in_setup(rt->pin_b1, -1);
    gpio_in_setup(rt->pin_b2, -1);
}
DECL_COMMAND(command_config_resistive_touch,
             "config_resistive_touch oid=%c a1_pin=%u a2_pin=%u b1_pin=%u b2_pin=%u"
             " min_a=%hu min_b=%hu");

void
command_resistive_touch_start(uint32_t *args)
{
    struct resistive_touch *rt = oid_lookup(args[0], command_config_resistive_touch);
    sched_del_timer(&rt->timer);
    rt->timer.waketime = args[1];
    rt->rest_ticks = args[2];
    rt->flags = RT_ACTIVE;
    sched_add_timer(&rt->timer);
}
DECL_COMMAND(command_resistive_touch_start,
             "resistive_touch_start oid=%c clock=%u rest_ticks=%u");

static uint16_t
adc_read16(uint32_t pin)
{
    struct gpio_adc g = gpio_adc_setup(pin);
    while (gpio_adc_sample(g))
        ;
    uint16_t v = gpio_adc_read(g);          // 12 bit
    return (v << 4) | (v >> 8);             // 12 -> 16 bit
}

// Both plates low for a moment: an untouched plate floats and keeps charge from the previous step or
// picks it up from the other plate (measured on the P3: 1500-3300 of 4095 instead of ~0).
static void
plates_discharge(struct resistive_touch *rt)
{
    gpio_out_setup(rt->pin_a1, 0);
    gpio_out_setup(rt->pin_a2, 0);
    gpio_out_setup(rt->pin_b1, 0);
    gpio_out_setup(rt->pin_b2, 0);
    udelay(DISCHARGE_US);
}

// drive pin `hi` high and `lo` low, `fl` input with pull-down (keeps an untouched plate at 0), read `rd`
static uint16_t
plate_read(struct resistive_touch *rt, uint32_t hi, uint32_t lo, uint32_t rd, uint32_t fl)
{
    plates_discharge(rt);
    gpio_in_setup(fl, -1);
    gpio_adc_setup(rd);
    gpio_out_setup(hi, 1);
    udelay(SETTLE_US);
    return adc_read16(rd);
}

static uint16_t
mean_closest(uint16_t *v)
{
    // mean of the two closest of three
    int32_t d01 = v[0] - v[1], d12 = v[1] - v[2], d20 = v[2] - v[0];
    if (d01 < 0) d01 = -d01;
    if (d12 < 0) d12 = -d12;
    if (d20 < 0) d20 = -d20;
    if (d01 < d12 && d01 < d20)
        return (v[0] + v[1]) / 2;
    if (d12 < d20)
        return (v[1] + v[2]) / 2;
    return (v[0] + v[2]) / 2;
}

static void
touch_release_pins(struct resistive_touch *rt)
{
    // inputs with pull-down between samples: the plates stay discharged
    gpio_in_setup(rt->pin_a1, -1);
    gpio_in_setup(rt->pin_a2, -1);
    gpio_in_setup(rt->pin_b1, -1);
    gpio_in_setup(rt->pin_b2, -1);
}

static void
touch_sample(uint8_t oid, struct resistive_touch *rt)
{
    uint16_t a[3], b[3];
    uint_fast8_t i;
    for (i = 0; i < 3; i++) {
        a[i] = plate_read(rt, rt->pin_a1, rt->pin_a2, rt->pin_b1, rt->pin_b2);
        b[i] = plate_read(rt, rt->pin_b1, rt->pin_b2, rt->pin_a1, rt->pin_a2);
    }
    uint16_t pa = mean_closest(a), pb = mean_closest(b);
    uint32_t z = NO_TOUCH;
    if (pa >= rt->min_a && pb >= rt->min_b) {
        // pressure: a fresh read A, then b1 high, a2 low, ADC on a1 and b2
        uint32_t xa = plate_read(rt, rt->pin_a1, rt->pin_a2, rt->pin_b1, rt->pin_b2);
        plates_discharge(rt);
        gpio_adc_setup(rt->pin_a1);
        gpio_adc_setup(rt->pin_b2);
        gpio_out_setup(rt->pin_b1, 1);
        udelay(SETTLE_US);
        uint32_t z1 = adc_read16(rt->pin_a1);
        uint32_t z2 = adc_read16(rt->pin_b2);
        if (z1 < 1)
            z1 = 1;
        if (xa < 1)
            xa = 1;
        // (z2 / z1 - 1) * xa * 2.5 / 65536, negative -> 0, clamp 65535 (integer math)
        if (z2 <= z1) {
            z = 0;
        } else {
            uint64_t num = (uint64_t)(z2 - z1) * xa * 5;
            uint64_t den = (uint64_t)z1 * 131072;
            uint64_t r = (num + den / 2) / den;
            z = r > 65535 ? 65535 : r;
        }
    }
    touch_release_pins(rt);
    uint8_t candidate = z < NO_TOUCH;
    if (candidate || rt->flags & RT_REPORTED) {
        sendf("resistive_touch_state oid=%c a=%hu b=%hu z=%hu", oid, pa, pb, (uint16_t)z);
        if (candidate)
            rt->flags |= RT_REPORTED;
        else
            rt->flags &= ~RT_REPORTED;
    }
}

void
resistive_touch_task(void)
{
    if (!sched_check_wake(&touch_wake))
        return;
    uint8_t oid;
    struct resistive_touch *rt;
    foreach_oid(oid, rt, command_config_resistive_touch) {
        if (rt->flags & RT_ACTIVE)
            touch_sample(oid, rt);
    }
}
DECL_TASK(resistive_touch_task);

void
resistive_touch_shutdown(void)
{
    uint8_t oid;
    struct resistive_touch *rt;
    foreach_oid(oid, rt, command_config_resistive_touch) {
        rt->flags = 0;
        touch_release_pins(rt);
    }
}
DECL_SHUTDOWN(resistive_touch_shutdown);
