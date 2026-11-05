#ifndef MAX30100_H
#define MAX30100_H

#include "i2c_bus.h"
#include "instrumentation.h"
#include <stddef.h>
#include <stdint.h>

#define MAX30100_I2C_ADDRESS 0x57
#define MAX30100_FIFO_CAPACITY 16

/*
 * ---------------------------------------------------------------------
 * PPG sample rate configuration (single source of truth)
 * ---------------------------------------------------------------------
 * Set PPG_SAMPLE_RATE_SPS to one of the values from the MAX30100
 * datasheet "SpO2 Sample Rate Control" table (Table 4): 50, 100, 167,
 * 200, 400, 600, 800 or 1000. Every sample-rate-dependent constant is
 * then derived automatically at build time:
 *   - drivers/src/max30100.c builds the SPO2_CONFIG register value
 *     (SPO2_SR bits + LED pulse width bits) from this one setting.
 *   - processing/src/signal_processing.c derives its analysis window
 *     size, minimum peak distance and noise-filter cutoff from
 *     PPG_SAMPLE_RATE_HZ below, so it keeps working correctly at
 *     whatever rate is configured here.
 *
 * Can be overridden from the build system, e.g. -DPPG_SAMPLE_RATE_SPS=400.
 */
#ifndef PPG_SAMPLE_RATE_SPS
#define PPG_SAMPLE_RATE_SPS 100
#endif

/*
 * SPO2_SR[2:0] (SPO2_CONFIG bits 4:2), per MAX30100 datasheet Table 4.
 */
#if   PPG_SAMPLE_RATE_SPS == 50
#  define MAX30100_SPO2_SR_BITS   0x0U
#elif PPG_SAMPLE_RATE_SPS == 100
#  define MAX30100_SPO2_SR_BITS   0x1U
#elif PPG_SAMPLE_RATE_SPS == 167
#  define MAX30100_SPO2_SR_BITS   0x2U
#elif PPG_SAMPLE_RATE_SPS == 200
#  define MAX30100_SPO2_SR_BITS   0x3U
#elif PPG_SAMPLE_RATE_SPS == 400
#  define MAX30100_SPO2_SR_BITS   0x4U
#elif PPG_SAMPLE_RATE_SPS == 600
#  define MAX30100_SPO2_SR_BITS   0x5U
#elif PPG_SAMPLE_RATE_SPS == 800
#  define MAX30100_SPO2_SR_BITS   0x6U
#elif PPG_SAMPLE_RATE_SPS == 1000
#  define MAX30100_SPO2_SR_BITS   0x7U
#else
#  error "PPG_SAMPLE_RATE_SPS must be one of: 50, 100, 167, 200, 400, 600, 800, 1000"
#endif

/*
 * LED_PW[1:0] (SPO2_CONFIG bits 1:0): LED pulse width / ADC resolution.
 * A longer pulse width gives more ADC bits but takes longer to convert,
 * which puts an upper bound on the sample rate it can sustain. Pick the
 * highest-resolution pulse width that is still valid for the selected
 * sample rate (standard MAX30100 pulse-width/sample-rate compatibility):
 *   00 = 200 us  / 13-bit  (valid up to 1000 SPS)
 *   01 = 400 us  / 14-bit  (valid up to  800 SPS)
 *   10 = 800 us  / 15-bit  (valid up to  400 SPS)
 *   11 = 1600 us / 16-bit  (valid up to  200 SPS)
 *
 * NOTE: only Table 4 (sample rate list) was directly confirmed against
 * the datasheet excerpt available when this was written; double-check
 * this pulse-width breakpoint table against the full MAX30100 datasheet
 * if you change PPG_SAMPLE_RATE_SPS.
 */
#define MAX30100_LED_PULSE_WIDTH_US 1600

#if MAX30100_LED_PULSE_WIDTH_US == 200
#  define MAX30100_LED_PW_BITS    0x00U /* 1600 us, 16-bit */
#elif MAX30100_LED_PULSE_WIDTH_US == 400
#  define MAX30100_LED_PW_BITS    0x1U /* 800 us, 15-bit */
#elif MAX30100_LED_PULSE_WIDTH_US == 800
#  define MAX30100_LED_PW_BITS    0x2U /* 400 us, 14-bit */
#elif MAX30100_LED_PULSE_WIDTH_US == 1600
#  define MAX30100_LED_PW_BITS    0x3U /* 200 us, 13-bit */
#else
#  error "MAX30100_LED_PULSE_WIDTH_US must be one of: 200, 400, 800, 1600"
#endif

/* SPO2_HI_RES_EN (bit 6): datasheet says to always set this bit high. */
#define MAX30100_SPO2_HI_RES_EN_BIT   0x40U

#define MAX30100_SPO2_CONFIG_VALUE \
    (uint8_t)(MAX30100_SPO2_HI_RES_EN_BIT | \
              (uint8_t)(MAX30100_SPO2_SR_BITS << 2) | \
              MAX30100_LED_PW_BITS)

/* Effective PPG sample rate in Hz, consumed by signal_processing.c. */
#define PPG_SAMPLE_RATE_HZ ((unsigned)(PPG_SAMPLE_RATE_SPS))

/*
 * FIFO data is left-justified in the 16-bit register regardless of the
 * configured LED_PW. The actual ADC resolution is (13 + LED_PW_BITS)
 * bits, so the raw word must be right-shifted by (3 - LED_PW_BITS) to
 * recover the right-justified sample value. Used by
 * max30100_read_fifo_sample() in max30100.c; must stay in sync with
 * whatever LED_PW the selected PPG_SAMPLE_RATE_SPS maps to above.
 */
#define MAX30100_FIFO_SAMPLE_SHIFT ((unsigned)(3U - MAX30100_LED_PW_BITS))

typedef struct {
    uint16_t ir;
    uint16_t red;
} max30100_sample_t;

typedef struct {
    max30100_sample_t samples[MAX30100_FIFO_CAPACITY];
    size_t sample_count;
#if INSTRUMENTATION_ENABLED
    /*
     * Value of the FIFO Overflow Counter (OVF_COUNTER) register read
     * during this call, i.e. how many samples were lost since the
     * last time the FIFO was fully drained. Only populated when
     * INSTRUMENTATION_ENABLED is set.
     */
    uint8_t fifo_overflow_counter;
#endif
} max30100_data_t;

typedef struct {
    i2c_bus_t *bus;
    uint8_t address;
    int started;
} max30100_t;

int max30100_init(max30100_t *sensor, i2c_bus_t *bus);
int max30100_start(max30100_t *sensor);
int max30100_read_fifo(max30100_t *sensor, max30100_data_t *data);
void max30100_deinit(max30100_t *sensor);

#endif
