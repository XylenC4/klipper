// Board support for the P3 control board (STM32F411): power enables, power-button LED, LCD controller
// init and the CM3 flash (USB boot) mode. Runs on its own from MCU reset, before the host connects, and
// keeps running in Klipper's shutdown state (tasks are woken at least every 100 ms).
//
// Pins used here must not be configured in printer.cfg:
//   PB7, PE12          power enables (PB7 at once, PE12 staged 0.5 s later)
//   PB4 / PB5          power-button LED green / red
//   PE2                rpi_alive input (the CM3 drives it high once it runs)
//   PB8                CM3 USB-boot line: reads the button under the splice core; driven low otherwise
//   PD2, PD4, PD3, PB6 LCD controller (ILI9806E) 3-wire 9-bit SPI: CS, SCL, SDA; PB6 panel enable
//   PD1                LCD controller data out (input, not used)
// The power button (PC12) is left to the host (e.g. [gcode_button]).
//
// ROM bootloader entry that keeps the CM3 powered (p3board_rom_bootloader, used by bootloader_request):
// PB7 is the CM3 supply enable. After a reset, or in the ROM bootloader, nobody drives it and the CM3
// supply sags (eMMC errors on the CM3 while flashing). So the pin configuration of PB6/PB7 is locked
// (GPIO LCKR, holds until the next reset), everything else is put back to its reset state, and the MCU
// jumps into the ROM bootloader without a reset. SysTick LOAD/VAL must be cleared too, otherwise the
// bootloader's baud-rate detection fails (measured on the unit).
//
// Copyright (C) 2026  P3 port contributors
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "board/gpio.h" // gpio_out_setup
#include "board/internal.h" // GPIO
#include "board/irq.h" // irq_disable
#include "board/misc.h" // timer_read_time
#include "compiler.h" // ARRAY_SIZE
#include "generic/armcm_timer.h" // udelay
#include "command.h" // DECL_CONSTANT
#include "sched.h" // DECL_INIT

#define PIN_PWR_MAIN   GPIO('B', 7)
#define PIN_PWR_AUX    GPIO('E', 12)
#define PIN_LED_GREEN  GPIO('B', 4)
#define PIN_LED_RED    GPIO('B', 5)
#define PIN_RPI_ALIVE  GPIO('E', 2)
#define PIN_USB_BOOT   GPIO('B', 8)
#define PIN_LCD_CS     GPIO('D', 2)
#define PIN_LCD_SCL    GPIO('D', 4)
#define PIN_LCD_SDA    GPIO('D', 3)
#define PIN_LCD_EN     GPIO('B', 6)

#define AUX_DELAY_US    500000  // PE12 0.5 s after PB7
#define LCD_DELAY_US     50000  // panel supply settle before the init sequence
#define LCD_SLEEPOUT_US 120000  // after "sleep out" (0x11)
#define FLASH_BLINK_US  250000

// ILI9806E init sequence for the panel:
// LCD_CMD(c) starts a command, the following bytes are its parameters.
#define LCD_CMD 0x100
static const uint16_t lcd_init_seq[] = {
    LCD_CMD|0xff, 0xff, 0x98, 0x06, 0x04, 0x01,                      // page 1
    LCD_CMD|0x08, 0x10, LCD_CMD|0x21, 0x01, LCD_CMD|0x30, 0x02,
    LCD_CMD|0x31, 0x02, LCD_CMD|0x50, 0x78, LCD_CMD|0x51, 0x78,
    LCD_CMD|0x60, 0x05, LCD_CMD|0x61, 0x00, LCD_CMD|0x62, 0x06,
    LCD_CMD|0x63, 0x03, LCD_CMD|0x40, 0x10, LCD_CMD|0x41, 0x22,
    LCD_CMD|0x42, 0x03, LCD_CMD|0x43, 0x09, LCD_CMD|0x44, 0x06,
    LCD_CMD|0xff, 0xff, 0x98, 0x06, 0x04, 0x01,                      // gamma
    LCD_CMD|0xa0, 0x00, LCD_CMD|0xa1, 0x05, LCD_CMD|0xa2, 0x0b,
    LCD_CMD|0xa3, 0x10, LCD_CMD|0xa4, 0x07, LCD_CMD|0xa5, 0x1e,
    LCD_CMD|0xa6, 0x0a, LCD_CMD|0xa7, 0x09, LCD_CMD|0xa8, 0x02,
    LCD_CMD|0xa9, 0x09, LCD_CMD|0xaa, 0x02, LCD_CMD|0xab, 0x06,
    LCD_CMD|0xac, 0x0d, LCD_CMD|0xad, 0x35, LCD_CMD|0xae, 0x31,
    LCD_CMD|0xaf, 0x00,
    LCD_CMD|0xc0, 0x00, LCD_CMD|0xc1, 0x03, LCD_CMD|0xc2, 0x0a,
    LCD_CMD|0xc3, 0x0f, LCD_CMD|0xc4, 0x08, LCD_CMD|0xc5, 0x18,
    LCD_CMD|0xc6, 0x0a, LCD_CMD|0xc7, 0x09, LCD_CMD|0xc8, 0x05,
    LCD_CMD|0xc9, 0x09, LCD_CMD|0xca, 0x06, LCD_CMD|0xcb, 0x06,
    LCD_CMD|0xcc, 0x0c, LCD_CMD|0xcd, 0x28, LCD_CMD|0xce, 0x24,
    LCD_CMD|0xcf, 0x00,
    LCD_CMD|0xff, 0xff, 0x98, 0x06, 0x04, 0x06,                      // page 6: GIP timing
    LCD_CMD|0x00, 0x3c, LCD_CMD|0x01, 0x06, LCD_CMD|0x02, 0x00,
    LCD_CMD|0x03, 0x00, LCD_CMD|0x04, 0x0d, LCD_CMD|0x05, 0x0d,
    LCD_CMD|0x06, 0x80, LCD_CMD|0x07, 0x04, LCD_CMD|0x08, 0x03,
    LCD_CMD|0x09, 0x00, LCD_CMD|0x0a, 0x00, LCD_CMD|0x0b, 0x00,
    LCD_CMD|0x0c, 0x0d, LCD_CMD|0x0d, 0x0d, LCD_CMD|0x0e, 0x00,
    LCD_CMD|0x0f, 0x00, LCD_CMD|0x10, 0x50, LCD_CMD|0x11, 0xd0,
    LCD_CMD|0x12, 0x00, LCD_CMD|0x13, 0x00, LCD_CMD|0x14, 0x00,
    LCD_CMD|0x15, 0xc0, LCD_CMD|0x16, 0x08, LCD_CMD|0x17, 0x00,
    LCD_CMD|0x18, 0x00, LCD_CMD|0x19, 0x00, LCD_CMD|0x1a, 0x00,
    LCD_CMD|0x1b, 0x00, LCD_CMD|0x1c, 0x48, LCD_CMD|0x1d, 0x00,
    LCD_CMD|0x20, 0x01, LCD_CMD|0x21, 0x23, LCD_CMD|0x22, 0x45,
    LCD_CMD|0x23, 0x67, LCD_CMD|0x24, 0x01, LCD_CMD|0x25, 0x23,
    LCD_CMD|0x26, 0x45, LCD_CMD|0x27, 0x67,
    LCD_CMD|0x30, 0x13, LCD_CMD|0x31, 0x22, LCD_CMD|0x32, 0xdd,
    LCD_CMD|0x33, 0xcc, LCD_CMD|0x34, 0xbb, LCD_CMD|0x35, 0xaa,
    LCD_CMD|0x36, 0x22, LCD_CMD|0x37, 0x26, LCD_CMD|0x38, 0x72,
    LCD_CMD|0x39, 0xff, LCD_CMD|0x3a, 0x22, LCD_CMD|0x3b, 0xee,
    LCD_CMD|0x3c, 0x22, LCD_CMD|0x3d, 0x22, LCD_CMD|0x3e, 0x22,
    LCD_CMD|0x3f, 0x22, LCD_CMD|0x40, 0x22,
    LCD_CMD|0xff, 0xff, 0x98, 0x06, 0x04, 0x01,
    LCD_CMD|0x52, 0x00, LCD_CMD|0x53, 0x61,
    LCD_CMD|0xff, 0xff, 0x98, 0x06, 0x04, 0x00,                      // page 0
    LCD_CMD|0x11, 0x00,                                              // sleep out
};
static const uint16_t lcd_on_seq[] = { LCD_CMD|0x29, 0x00 };         // display on

enum { LCD_WAIT_POWER, LCD_INIT, LCD_SLEEPOUT, LCD_DONE };

static struct {
    struct gpio_out pwr_main, pwr_aux, led_green, led_red, usb_boot;
    struct gpio_out lcd_cs, lcd_scl, lcd_sda, lcd_en;
    struct gpio_in rpi_alive, usb_in;
    uint32_t t0, t_lcd, t_blink, t_sample;
    uint16_t lcd_pos;
    uint8_t started, usb_samples, usb_high, flash_mode, aux_on, lcd_state, blink;
} p3;

// One 9-bit transfer: flag bit (0 = command, 1 = data), then 8 bits MSB first; SDA changes while SCL
// is low, the controller samples on the rising edge. 25 us half periods work; 5 us
// (100 kHz) is still far below the controller's limit and keeps each task call short.
static void
lcd_xfer(uint16_t w)
{
    uint32_t bits = ((w & LCD_CMD) ? 0 : 0x100) | (w & 0xff), m;
    gpio_out_write(p3.lcd_cs, 0);
    gpio_out_write(p3.lcd_scl, 0);
    udelay(10);
    for (m = 0x100; m; m >>= 1) {
        gpio_out_write(p3.lcd_scl, 0);
        gpio_out_write(p3.lcd_sda, !!(bits & m));
        udelay(5);
        gpio_out_write(p3.lcd_scl, 1);
        udelay(5);
    }
    gpio_out_write(p3.lcd_scl, 0);
    gpio_out_write(p3.lcd_sda, 0);
    gpio_out_write(p3.lcd_cs, 1);
}

// Init functions only set pins: Klipper's own timer_init (also a DECL_INIT, in no fixed order) resets the
// cycle counter, so timer_read_time() and udelay() must not be used here. Everything timed starts with
// the first task call, which runs after all init functions.
void
p3board_init(void)
{
    // CM3 flash mode: the button under the splice core pulls the CM3's USB-boot line high (seen on PB8).
    // Keep PB8 an input until the task has sampled it.
    p3.usb_in = gpio_in_setup(PIN_USB_BOOT, -1);
    p3.led_red = gpio_out_setup(PIN_LED_RED, 1);
    p3.led_green = gpio_out_setup(PIN_LED_GREEN, 0);
    p3.rpi_alive = gpio_in_setup(PIN_RPI_ALIVE, -1);
    p3.lcd_cs = gpio_out_setup(PIN_LCD_CS, 1);
    p3.lcd_scl = gpio_out_setup(PIN_LCD_SCL, 0);
    p3.lcd_sda = gpio_out_setup(PIN_LCD_SDA, 0);
    p3.lcd_en = gpio_out_setup(PIN_LCD_EN, 0);
    p3.pwr_main = gpio_out_setup(PIN_PWR_MAIN, 1);       // CM3 and board supply: on at once
    p3.pwr_aux = gpio_out_setup(PIN_PWR_AUX, 0);
    p3.lcd_state = LCD_WAIT_POWER;
}
DECL_INIT(p3board_init);

void
p3board_task(void)
{
    uint32_t now = timer_read_time();
    if (!p3.started) {
        p3.started = 1;
        p3.t0 = p3.t_blink = p3.t_sample = now;
    }

    // sample PB8 eight times, 0.5 ms apart (high on at least 6 = button held), then decide once
    if (p3.usb_samples < 8 && !timer_is_before(now, p3.t_sample + timer_from_us(500))) {
        p3.t_sample = now;
        p3.usb_high += gpio_in_read(p3.usb_in);
        if (++p3.usb_samples == 8) {
            p3.flash_mode = p3.usb_high >= 6;
            if (!p3.flash_mode)
                p3.usb_boot = gpio_out_setup(PIN_USB_BOOT, 0);   // normal eMMC boot
        }
    }

    if (!p3.aux_on && !timer_is_before(now, p3.t0 + timer_from_us(AUX_DELAY_US))) {
        gpio_out_write(p3.pwr_aux, 1);
        p3.aux_on = 1;
    }

    switch (p3.lcd_state) {
    case LCD_WAIT_POWER:
        if (!timer_is_before(now, p3.t0 + timer_from_us(LCD_DELAY_US)))
            p3.lcd_state = LCD_INIT;
        break;
    case LCD_INIT: {
        // a few transfers per call (~0.1 ms each): Klipper's command handling runs in the same task
        // loop, so a task must never block for long
        uint8_t n = 4;
        while (n-- && p3.lcd_pos < ARRAY_SIZE(lcd_init_seq))
            lcd_xfer(lcd_init_seq[p3.lcd_pos++]);
        if (p3.lcd_pos >= ARRAY_SIZE(lcd_init_seq)) {
            p3.t_lcd = timer_read_time();
            p3.lcd_state = LCD_SLEEPOUT;
        }
        break;
    }
    case LCD_SLEEPOUT:
        if (!timer_is_before(now, p3.t_lcd + timer_from_us(LCD_SLEEPOUT_US))) {
            uint8_t k;
            for (k = 0; k < ARRAY_SIZE(lcd_on_seq); k++)
                lcd_xfer(lcd_on_seq[k]);
            gpio_out_write(p3.lcd_en, 1);
            p3.lcd_state = LCD_DONE;
        }
        break;
    }

    // until the start-up work is done (about 0.6 s), run again right away instead of on the next
    // 100 ms periodic wake-up
    if (p3.lcd_state != LCD_DONE || !p3.aux_on || p3.usb_samples < 8)
        sched_wake_tasks();

    if (p3.usb_samples < 8)
        return;                                          // LED stays red until flash mode is decided
    if (p3.flash_mode) {
        // flash mode: red and green alternate
        if (!timer_is_before(now, p3.t_blink + timer_from_us(FLASH_BLINK_US))) {
            p3.t_blink = now;
            p3.blink = !p3.blink;
            gpio_out_write(p3.led_red, p3.blink);
            gpio_out_write(p3.led_green, !p3.blink);
        }
        return;
    }
    // power LED: red until the CM3 runs (rpi_alive high), then green
    uint8_t up = gpio_in_read(p3.rpi_alive);
    gpio_out_write(p3.led_green, up);
    gpio_out_write(p3.led_red, !up);
}
DECL_TASK(p3board_task);

// Tells the host (and p3-mcu, through Moonraker's mcu_constants) that a serial bootloader request
// keeps the CM3 powered; without it a request would reset into the bootloader with PB7 floating.
DECL_CONSTANT("P3_ROM_BOOTLOADER", 1);

// Enter the STM32 ROM bootloader (system memory) without a reset, keeping PB6/PB7 driven high.
void
p3board_rom_bootloader(void)
{
    irq_disable();
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL = 0;
    uint32_t i;
    for (i = 0; i < ARRAY_SIZE(NVIC->ICER); i++) {
        NVIC->ICER[i] = 0xffffffff;
        NVIC->ICPR[i] = 0xffffffff;
    }
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;

    // PB7 (CM3 supply) and PB6 (panel enable): output high, then lock their configuration
    uint32_t keep = (1 << 6) | (1 << 7);
    GPIOB->BSRR = keep;
    GPIOB->MODER = (GPIOB->MODER & ~(0xf << 12)) | (0x5 << 12);
    GPIOB->LCKR = GPIO_LCKR_LCKK | keep;
    GPIOB->LCKR = keep;
    GPIOB->LCKR = GPIO_LCKR_LCKK | keep;
    (void)GPIOB->LCKR;
    (void)GPIOB->LCKR;

    // clocks back to reset state: SYSCLK from HSI, PLL off and reset
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY))
        ;
    RCC->CFGR = 0;
    while (RCC->CFGR & RCC_CFGR_SWS)
        ;
    RCC->CR &= ~RCC_CR_PLLON;
    RCC->PLLCFGR = 0x24003010;
    RCC->CIR = 0;

    // peripherals and GPIO ports to reset state; port B by hand (the locked pins keep their mode)
    RCC->APB1RSTR = 0xffffffff;
    RCC->APB1RSTR = 0;
    RCC->APB2RSTR = 0xffffffff;
    RCC->APB2RSTR = 0;
    uint32_t ports = (RCC_AHB1RSTR_GPIOARST | RCC_AHB1RSTR_GPIOCRST | RCC_AHB1RSTR_GPIODRST
                      | RCC_AHB1RSTR_GPIOERST | RCC_AHB1RSTR_GPIOHRST);
    RCC->AHB1RSTR = ports;
    RCC->AHB1RSTR = 0;
    GPIOB->MODER = 0x00000280;
    GPIOB->OTYPER = 0;
    GPIOB->PUPDR = 0x00000100;
    GPIOB->ODR = keep;

    // system memory at 0, bootloader vector table, jump
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    SYSCFG->MEMRMP = 1;
    SCB->VTOR = 0x1fff0000;
    uint32_t sp = *(volatile uint32_t *)0x1fff0000;
    uint32_t pc = *(volatile uint32_t *)0x1fff0004;
    asm volatile("msr control, %0\n"
                 "isb\n"
                 "msr msp, %1\n"
                 "cpsie i\n"
                 "bx %2\n"
                 : : "r"(0), "r"(sp), "r"(pc) : "memory");
    for (;;)
        ;
}
