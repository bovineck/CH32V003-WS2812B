/*
  ==============================
  CH32V003 WOPR SOLAR LIGHT (Part 2)
  ==============================
  Target Device : CH32V003F4P6 (20-pin dev board)
  Framework     : ch32v003fun (https://github.com/cnlohr/ch32fun)
  Datasheet     : https://www.wch-ic.com/downloads/CH32V003DS0_PDF.html
  Ref Manual    : https://www.wch-ic.com/downloads/CH32V003RM_PDF.html
  
  Simulates the 1983 WarGames WOPR console with periodic Cylon scans,
  gated by a solar panel voltage divider on PA2 and an AO3401 high-side
  P-MOSFET on PC1. Sleeps in ~12 uA STOP mode during the day, waking
  every 2 minutes to check PA2 (requiring 5 consecutive dusk/dawn
  readings = 10 minutes before switching state).

  Pin Assignments:
  - PA2 : Solar panel voltage divider midpoint (100k / 100k before 1N5819 diode)
  - PC1 : AO3401 P-MOSFET Gate via 1k resistor (LOW = Strip ON, HIGH = Strip OFF)
  - PC4 : WS2812B Strip Data Out
  =============================================================================
*/

#define WS2812BSIMPLE_IMPLEMENTATION
#include "ch32fun.h"
#include "ws2812b_simple.h"
#include <string.h>

#define NUM_LEDS            48      // Matches the diffuser length
#define LED_PORT            GPIOC
#define LED_PIN             4       // PC4 -> WS2812B DIN
#define PWR_PIN             1       // PC1 -> AO3401 Gate (Active LOW!)

#define TICK_MS             25      // Heartbeat: 25 ms per tick (40 ticks/sec)
#define FADE_STEPS          5       // 5 steps x 25 ms = 125 ms smooth cross-fade

// Solar Day/Night Thresholds (assuming 100k/100k divider and 5.0V VDD)
// ADC = (V_panel / 2) / 5.0V * 1023  =>  1.0V panel = 0.5V ADC = ~102 counts
#define SOLAR_DUSK_ADC      102     // Below ~1.0V on solar panel -> Night candidate
#define SOLAR_DAWN_ADC      164     // Above ~1.6V on solar panel -> Day candidate (hysteresis!)

// Solar Polling & Confirmation Tuning
// AWU max hardware sleep is ~30s; 4 chunks = ~2 minutes between checks
// 5 consecutive checks x 2 min = 10 minutes confirmation window
#define SOLAR_CHECK_SEC     120     // Nighttime check interval in seconds (2 minutes)
#define DAY_SLEEP_CHUNKS    4       // Daytime AWU ~30s sleep chunks (4 x 30s = ~2 minutes)
#define SOLAR_CONFIRM_COUNT 5       // 5 consecutive dusk/dawn readings (5 x 2 min = 10 min)

// Dawn Shutdown / Dusk Startup Heartbeat Countdown Tuning
#define HEARTBEAT_GAP_MS    2000    // 2-second pitch-black dramatic pause at dusk & dawn

// WOPR panel density and timing knobs
#define DARK_CHANCE_PCT     75      // 75% chance an LED goes dark
#define LIT_MIN_TICKS       10      // 0.25 s shortest lit blip
#define LIT_MAX_TICKS       100     // 2.50 s longest lit hold
#define DARK_MIN_TICKS      10      // 0.25 s shortest dark pause
#define DARK_MAX_TICKS      100     // 2.50 s longest dark pause

// Periodic full-strip WOPR blackout tuning (40 ticks = 1.0 s)
#define BLACKOUT_MIN_WAIT   480     // 12 s minimum between blackouts
#define BLACKOUT_MAX_WAIT   2400    // 60 s maximum between blackouts
#define BLACKOUT_MIN_DUR    20      // 0.5 s minimum blackout
#define BLACKOUT_MAX_DUR    100     // 2.5 s maximum blackout

// Periodic Cylon eye sequence tuning
#define CYLON_MIN_WAIT       4800   // 120 s (2 minutes) minimum between scans
#define CYLON_MAX_WAIT       12000  // 300 s (5 minutes) maximum between scans
#define CYLON_BLACKOUT_TICKS 120    // 3.0 s pitch-black suspense before the eye wakes
#define CYLON_STEP_TICKS     1      // 25 ms per pixel step
#define CYLON_PASSES         5      // 5 full back-and-forth sweeps

#define MAX_BRIGHT          64      // Cap per-channel brightness to save battery

typedef enum {
    MODE_WOPR = 0,
    MODE_BLACKOUT,
    MODE_CYLON_PAUSE,
    MODE_CYLON_SCAN
} display_mode_t;

typedef struct {
    uint8_t cur_r, cur_g, cur_b;
    uint8_t start_r, start_g, start_b;
    uint8_t target_r, target_g, target_b;
    uint8_t fade_rem;
    uint8_t hold_ticks;
} led_state_t;

led_state_t leds[NUM_LEDS];
uint8_t led_buffer[NUM_LEDS * 3];

const uint8_t palette[][3] = {
    {MAX_BRIGHT,         MAX_BRIGHT / 3,     0},               // Warm Tungsten Amber
    {MAX_BRIGHT,         MAX_BRIGHT / 2,     MAX_BRIGHT / 12}, // Incandescent Panel Glow
    {MAX_BRIGHT,         MAX_BRIGHT / 5,     0},               // Deep Neon Orange
    {MAX_BRIGHT,         0,                  0},               // Alert / DEFCON Red
    {MAX_BRIGHT * 3 / 4, 0,                  0},               // Dim Status Red
    {0,                  MAX_BRIGHT * 3 / 4, MAX_BRIGHT / 8}   // Phosphor Indicator Green
};
#define PALETTE_SIZE (sizeof(palette) / sizeof(palette[0]))

// -----------------------------------------------------------------------------
// Xoshiro128** PRNG Engine
// -----------------------------------------------------------------------------
static uint32_t xos_s[4] = { 0x29012026, 0x10141400, 0xDEADBEEF, 0xCAFEBABE };

static inline uint32_t rotl(const uint32_t x, int k) {
    return (x << k) | (x >> (32 - k));
}

uint32_t xos_next(void) {
    const uint32_t result = rotl(xos_s[1] * 5, 7) * 9;
    const uint32_t t = xos_s[1] << 9;

    xos_s[2] ^= xos_s[0];
    xos_s[3] ^= xos_s[1];
    xos_s[1] ^= xos_s[2];
    xos_s[0] ^= xos_s[3];

    xos_s[2] ^= t;
    xos_s[3] = rotl(xos_s[3], 11);

    return result;
}

uint16_t gimmerand(uint16_t small, uint16_t big) {
    if (small >= big) return small;
    uint32_t result = xos_next();
    uint16_t range = big - small + 1;
    return small + (uint16_t)(result % range);
}

// -----------------------------------------------------------------------------
// ADC1 Setup & Solar Voltage Reader on PA2 (Channel A0)
// -----------------------------------------------------------------------------
void adc_init_pa2(void) {
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1;

    RCC->CFGR0 &= ~(0x1F << 11);
    RCC->CFGR0 |= RCC_ADCPRE_DIV8;    // 48 MHz / 8 = 6 MHz ADC clock

    // Configure PA2 (Channel 0) as analog input (CNF=00, MODE=00)
    GPIOA->CFGLR &= ~(0xF << (2 * 4));

    ADC1->CTLR2 = ADC_ADON | ADC_EXTSEL | ADC_EXTTRIG;
    ADC1->RSQR1 = 0;                  // 1 conversion in sequence
    ADC1->RSQR3 = 0;                  // Channel 0 (PA2)
    ADC1->SAMPTR2 = 0x07;             // 241.5-cycle sample time (handles 100k divider impedance cleanly)

    ADC1->CTLR2 |= ADC_RSTCAL;
    while (ADC1->CTLR2 & ADC_RSTCAL);
    ADC1->CTLR2 |= ADC_CAL;
    while (ADC1->CTLR2 & ADC_CAL);
}

uint16_t read_solar_adc(void) {
    ADC1->CTLR2 |= ADC_SWSTART;
    while (!(ADC1->STATR & ADC_EOC));
    return ADC1->RDATAR;
}

void seed_rng_from_adc(void) {
    for (uint8_t i = 0; i < 16; i++) {
        uint16_t sample = read_solar_adc();
        xos_s[i & 0x03] ^= ((uint32_t)(sample & 0x03) << (i * 2)) ^ (sample << 7);
    }

    if ((xos_s[0] | xos_s[1] | xos_s[2] | xos_s[3]) == 0) {
        xos_s[0] = 0x29012026;
        xos_s[1] = 0x10141400;
        xos_s[2] = 0xDEADBEEF;
        xos_s[3] = 0xCAFEBABE;
    }

    for (uint8_t i = 0; i < 8; i++) {
        xos_next();
    }
}

// -----------------------------------------------------------------------------
// Daytime Deep Sleep (~12 uA) via Auto-Wakeup Unit (AWU) + STOP Mode
// AWU max single window is ~30s (61440 * 62 / 128kHz); loops DAY_SLEEP_CHUNKS
// times (~2 minutes) before re-locking 48 MHz PLL and powering up ADC1.
// -----------------------------------------------------------------------------
void sleep_day_cycle_awu(void) {
    // 1. Power down ADC1 so it draws zero current while asleep
    ADC1->CTLR2 &= ~ADC_ADON;

    // 2. Enable PWR peripheral and 128 kHz LSI oscillator
    RCC->APB1PCENR |= RCC_APB1Periph_PWR;
    RCC->RSTSCKR |= RCC_LSION;
    while (!(RCC->RSTSCKR & RCC_LSIRDY));

    // 3. Route EXTI Line 9 (AWU) as an Event wakeup (no ISR needed)
    EXTI->EVENR |= (1 << 9);
    EXTI->FTENR |= (1 << 9);

    // 4. Configure STOP mode with low-power voltage regulator
    PWR->CTLR &= ~PWR_CTLR_PDDS;

    for (uint8_t chunk = 0; chunk < DAY_SLEEP_CHUNKS; chunk++) {
        PWR->AWUPSC = PWR_AWU_Prescaler_61440;
        PWR->AWUWR  = 62;           // ~29.8 seconds per chunk (max 6-bit value is 63)
        PWR->AWUCSR |= (1 << 1);    // AWUEN: arm auto-wakeup timer

        NVIC->SCTLR |= (1 << 2);    // Set SLEEPDEEP
        __WFE();                    // Sleep here until AWU event fires
        NVIC->SCTLR &= ~(1 << 2);

        PWR->AWUCSR &= ~(1 << 1);   // Disarm AWU between chunks
    }

    // 5. Restore 48 MHz PLL clock (required for exact WS2812B timing at dusk)
    SystemInit();

    // 6. Re-enable ADC1 so read_solar_adc() is ready
    ADC1->CTLR2 |= ADC_ADON;
    Delay_Us(10);
}

// -----------------------------------------------------------------------------
// AO3401 P-MOSFET Strip Power Switching (PC1)
// -----------------------------------------------------------------------------
void strip_power_init(void) {
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOC;
    // Set PC1 as Push-Pull Output (2 MHz: MODE=10, CNF=00 -> 0x2)
    GPIOC->CFGLR &= ~(0xF << (PWR_PIN * 4));
    GPIOC->CFGLR |=  (0x2 << (PWR_PIN * 4));
    // Default HIGH = AO3401 OFF
    GPIOC->BSHR = (1 << PWR_PIN);
}

void strip_power_on(void) {
    // Drive PC1 LOW -> pulls AO3401 Gate to 0V -> strip gets 5V
    GPIOC->BSHR = (1 << (PWR_PIN + 16));
    Delay_Ms(10); // Give the WS2812B decoupling caps 10 ms to charge before sending data
}

void strip_power_off(void) {
    // 1. Blank LEDs first while power is still applied
    memset(led_buffer, 0, sizeof(led_buffer));
    WS2812BSimpleSend(LED_PORT, LED_PIN, led_buffer, sizeof(led_buffer));

    // 2. Float PC4 (data pin) so it cannot phantom-power the strip through DIN
    GPIOC->CFGLR &= ~(0xF << (LED_PIN * 4));
    GPIOC->CFGLR |=  (0x4 << (LED_PIN * 4)); // Floating input (CNF=01, MODE=00)

    // 3. Drive PC1 HIGH -> VGS = 0V -> AO3401 cuts 5V to the strip
    GPIOC->BSHR = (1 << PWR_PIN);
}

// -----------------------------------------------------------------------------
// WOPR LED Transition & Strip Drivers
// -----------------------------------------------------------------------------
uint8_t start_led_transition(uint8_t idx) {
    uint8_t roll = (uint8_t)gimmerand(0, 99);

    if (roll < DARK_CHANCE_PCT) {
        leds[idx].target_r   = 0;
        leds[idx].target_g   = 0;
        leds[idx].target_b   = 0;
        leds[idx].hold_ticks = (uint8_t)gimmerand(DARK_MIN_TICKS, DARK_MAX_TICKS);
    } else {
        uint8_t c = (uint8_t)gimmerand(0, PALETTE_SIZE - 1);
        leds[idx].target_r   = palette[c][0];
        leds[idx].target_g   = palette[c][1];
        leds[idx].target_b   = palette[c][2];
        leds[idx].hold_ticks = (uint8_t)gimmerand(LIT_MIN_TICKS, LIT_MAX_TICKS);
    }

    if (gimmerand(0, 1)) {
        leds[idx].start_r  = leds[idx].cur_r;
        leds[idx].start_g  = leds[idx].cur_g;
        leds[idx].start_b  = leds[idx].cur_b;
        leds[idx].fade_rem = FADE_STEPS;
        return 0;
    } else {
        leds[idx].cur_r    = leds[idx].target_r;
        leds[idx].cur_g    = leds[idx].target_g;
        leds[idx].cur_b    = leds[idx].target_b;
        leds[idx].fade_rem = 0;
        return 1;
    }
}

void push_leds(void) {
    for (int i = 0; i < NUM_LEDS; i++) {
        led_buffer[i * 3 + 0] = leds[i].cur_g;
        led_buffer[i * 3 + 1] = leds[i].cur_r;
        led_buffer[i * 3 + 2] = leds[i].cur_b;
    }
    WS2812BSimpleSend(LED_PORT, LED_PIN, led_buffer, sizeof(led_buffer));
}

void clear_strip_now(void) {
    memset(led_buffer, 0, sizeof(led_buffer));
    WS2812BSimpleSend(LED_PORT, LED_PIN, led_buffer, sizeof(led_buffer));
}

void init_wopr_leds(void) {
    for (uint8_t i = 0; i < NUM_LEDS; i++) {
        leds[i].cur_r = 0;
        leds[i].cur_g = 0;
        leds[i].cur_b = 0;
        start_led_transition(i);
    }
    push_leds();
}

// -----------------------------------------------------------------------------
// Organic Heartbeat Bookends (Dusk Build-Up & Dawn Countdown)
// -----------------------------------------------------------------------------
static void set_red_bar(uint8_t count, uint8_t red_val) {
    memset(led_buffer, 0, sizeof(led_buffer));
    for (uint8_t i = 0; i < count; i++) {
        led_buffer[i * 3 + 1] = red_val; // Red channel (GRB byte 1)
    }
    WS2812BSimpleSend(LED_PORT, LED_PIN, led_buffer, sizeof(led_buffer));
}

void play_dusk_heartbeat_startup(void) {
    const uint8_t ember_bright = MAX_BRIGHT / 6; // Resting glow between beats (~10)

    for (uint8_t active = 1; active <= NUM_LEDS; active++) {
        uint8_t start_bright = (active == 1) ? 0 : ember_bright;

        // 1. Swell up (6 steps x 20 ms = 120 ms)
        for (uint8_t s = 1; s <= 6; s++) {
            uint8_t val = start_bright + ((uint16_t)(MAX_BRIGHT - start_bright) * s) / 6;
            set_red_bar(active, val);
            Delay_Ms(20);
        }

        // 2. Peak pulse hold (60 ms)
        Delay_Ms(60);

        // 3. Fade down (11 steps x 20 ms = 220 ms)
        uint8_t floor_bright = (active == NUM_LEDS) ? 0 : ember_bright;
        for (uint8_t s = 1; s <= 11; s++) {
            uint8_t val = MAX_BRIGHT - ((uint16_t)(MAX_BRIGHT - floor_bright) * s) / 11;
            set_red_bar(active, val);
            Delay_Ms(20);
        }

        // 4. Resting pause before adding the next LED
        if (active < NUM_LEDS) {
            Delay_Ms(600);
        }
    }

    // 2-second pitch-black suspense beat before WOPR wakes up
    clear_strip_now();
    Delay_Ms(HEARTBEAT_GAP_MS);

    init_wopr_leds();
}

void play_dawn_heartbeat_shutdown(void) {
    const uint8_t ember_bright = MAX_BRIGHT / 6; // Resting glow between beats (~10)

    // Cut WOPR immediately and hold a 2-second pitch-black pause before the countdown begins
    clear_strip_now();
    Delay_Ms(HEARTBEAT_GAP_MS);

    // Brief 150 ms warm-up into the initial red bar
    for (uint8_t s = 1; s <= 5; s++) {
        set_red_bar(NUM_LEDS, (ember_bright * s) / 5);
        Delay_Ms(30);
    }

    for (uint8_t remaining = NUM_LEDS; remaining > 0; remaining--) {
        // 1. Swell up (6 steps x 20 ms = 120 ms)
        for (uint8_t s = 1; s <= 6; s++) {
            uint8_t val = ember_bright + ((uint16_t)(MAX_BRIGHT - ember_bright) * s) / 6;
            set_red_bar(remaining, val);
            Delay_Ms(20);
        }

        // 2. Peak pulse hold (60 ms)
        Delay_Ms(60);

        // 3. Fade down (11 steps x 20 ms = 220 ms)
        uint8_t floor_bright = (remaining == 1) ? 0 : ember_bright;
        for (uint8_t s = 1; s <= 11; s++) {
            uint8_t val = MAX_BRIGHT - ((uint16_t)(MAX_BRIGHT - floor_bright) * s) / 11;
            set_red_bar(remaining, val);
            Delay_Ms(20);
        }

        // 4. Resting pause before the next LED drops off
        if (remaining > 1) {
            Delay_Ms(600);
        }
    }

    // Final flatline: blank strip, float PC4, and cut AO3401 high-side power
    strip_power_off();
}

// =============================================================================
// Main Loop
// =============================================================================
int main(void) {
    SystemInit();
    Delay_Ms(2000);         // 2s awake window at boot so minichlink can attach easily
    adc_init_pa2();
    seed_rng_from_adc();
    strip_power_init();

    // Check initial solar level at boot so bench testing at night starts right away
    uint8_t  is_night           = (read_solar_adc() < SOLAR_DUSK_ADC) ? 1 : 0;
    uint8_t  solar_streak_count = 0;
    uint16_t night_check_ticks  = 0;

    display_mode_t mode           = MODE_WOPR;
    uint16_t       blackout_timer = gimmerand(BLACKOUT_MIN_WAIT, BLACKOUT_MAX_WAIT);
    uint16_t       cylon_timer    = gimmerand(CYLON_MIN_WAIT, CYLON_MAX_WAIT);

    uint8_t cylon_step_tick = 0;
    int8_t  cylon_pos       = 0;
    int8_t  cylon_dir       = 1;
    uint8_t cylon_passes    = 0;

    if (is_night) {
        strip_power_on();
        play_dusk_heartbeat_startup();
    } else {
        strip_power_off();
    }

    while (1) {
        // ---------------------------------------------------------------------
        // Daytime: Deep sleep ~2 minutes, then check PA2 (5 strikes = dusk!)
        // ---------------------------------------------------------------------
        if (!is_night) {
            sleep_day_cycle_awu();
            uint16_t solar_adc = read_solar_adc();

            if (solar_adc < SOLAR_DUSK_ADC) {
                if (++solar_streak_count >= SOLAR_CONFIRM_COUNT) {
                    is_night           = 1;
                    solar_streak_count = 0;
                    night_check_ticks  = 0;
                    mode               = MODE_WOPR;
                    blackout_timer     = gimmerand(BLACKOUT_MIN_WAIT, BLACKOUT_MAX_WAIT);
                    cylon_timer        = gimmerand(CYLON_MIN_WAIT, CYLON_MAX_WAIT);
                    strip_power_on();
                    play_dusk_heartbeat_startup();
                }
            } else {
                solar_streak_count = 0;
            }
            continue;
        }

        // ---------------------------------------------------------------------
        // Nighttime: Active 25 ms WOPR & Cylon engine, poll PA2 every 2 minutes
        // ---------------------------------------------------------------------
        Delay_Ms(TICK_MS);

        if (++night_check_ticks >= ((uint16_t)SOLAR_CHECK_SEC * (1000 / TICK_MS))) {
            night_check_ticks = 0;
            uint16_t solar_adc = read_solar_adc();

            if (solar_adc > SOLAR_DAWN_ADC) {
                if (++solar_streak_count >= SOLAR_CONFIRM_COUNT) {
                    is_night           = 0;
                    solar_streak_count = 0;
                    play_dawn_heartbeat_shutdown();
                    continue;
                }
            } else {
                solar_streak_count = 0;
            }
        }

        if (mode == MODE_BLACKOUT) {
            if (--blackout_timer == 0) {
                mode           = MODE_WOPR;
                blackout_timer = gimmerand(BLACKOUT_MIN_WAIT, BLACKOUT_MAX_WAIT);
                init_wopr_leds();
            }
            continue;
        }

        if (mode == MODE_CYLON_PAUSE) {
            if (--cylon_timer == 0) {
                mode            = MODE_CYLON_SCAN;
                cylon_step_tick = 1;
                cylon_pos       = 0;
                cylon_dir       = 1;
                cylon_passes    = 0;
                memset(led_buffer, 0, sizeof(led_buffer));
            }
            continue;
        }

        if (mode == MODE_CYLON_SCAN) {
            if (--cylon_step_tick == 0) {
                cylon_step_tick = CYLON_STEP_TICKS;

                for (uint8_t i = 0; i < NUM_LEDS; i++) {
                    led_buffer[i * 3 + 0] = 0;
                    led_buffer[i * 3 + 1] = led_buffer[i * 3 + 1] >> 1;
                    led_buffer[i * 3 + 2] = 0;
                }

                led_buffer[cylon_pos * 3 + 1] = MAX_BRIGHT;
                WS2812BSimpleSend(LED_PORT, LED_PIN, led_buffer, sizeof(led_buffer));

                cylon_pos += cylon_dir;
                if (cylon_pos >= (NUM_LEDS - 1)) {
                    cylon_pos = NUM_LEDS - 1;
                    cylon_dir = -1;
                } else if (cylon_pos <= 0) {
                    cylon_pos = 0;
                    cylon_dir = 1;
                    cylon_passes++;
                    if (cylon_passes >= CYLON_PASSES) {
                        mode           = MODE_WOPR;
                        cylon_timer    = gimmerand(CYLON_MIN_WAIT, CYLON_MAX_WAIT);
                        blackout_timer = gimmerand(BLACKOUT_MIN_WAIT, BLACKOUT_MAX_WAIT);
                        init_wopr_leds();
                    }
                }
            }
            continue;
        }

        if (--cylon_timer == 0) {
            mode        = MODE_CYLON_PAUSE;
            cylon_timer = CYLON_BLACKOUT_TICKS;
            clear_strip_now();
            continue;
        }

        if (--blackout_timer == 0) {
            mode           = MODE_BLACKOUT;
            blackout_timer = gimmerand(BLACKOUT_MIN_DUR, BLACKOUT_MAX_DUR);
            clear_strip_now();
            continue;
        }

        uint8_t moved = 0;
        for (uint8_t i = 0; i < NUM_LEDS; i++) {
            if (leds[i].fade_rem > 0) {
                leds[i].fade_rem--;
                uint8_t step = FADE_STEPS - leds[i].fade_rem;

                leds[i].cur_r = leds[i].start_r + ((int16_t)(leds[i].target_r - leds[i].start_r) * step) / FADE_STEPS;
                leds[i].cur_g = leds[i].start_g + ((int16_t)(leds[i].target_g - leds[i].start_g) * step) / FADE_STEPS;
                leds[i].cur_b = leds[i].start_b + ((int16_t)(leds[i].target_b - leds[i].start_b) * step) / FADE_STEPS;
                moved = 1;
            } else {
                if (leds[i].hold_ticks > 0) {
                    leds[i].hold_ticks--;
                }
                if (leds[i].hold_ticks == 0) {
                    moved |= start_led_transition(i);
                }
            }
        }

        if (moved) {
            push_leds();
        }
    }
}
