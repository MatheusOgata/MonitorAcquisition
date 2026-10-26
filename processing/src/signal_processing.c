
#define _POSIX_C_SOURCE 200809L

#include "signal_processing.h"

#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <time.h>

/* Adjust this value to match the MAX30100 configuration. */
#define PPG_SAMPLE_RATE_HZ             100U
#define PPG_WINDOW_SECONDS             4U
#define PPG_WINDOW_SIZE                (PPG_SAMPLE_RATE_HZ * PPG_WINDOW_SECONDS)

#define PPG_MIN_HEART_RATE_BPM         40
#define PPG_MAX_HEART_RATE_BPM         200
#define PPG_MIN_PEAK_DISTANCE_SAMPLES  (PPG_SAMPLE_RATE_HZ * 60U / PPG_MAX_HEART_RATE_BPM)
#define PPG_MIN_AC_AMPLITUDE           5.0
#define PPG_MIN_DC_LEVEL               100.0
#define PPG_MIN_SPO2_PERCENT           70.0f
#define PPG_MAX_SPO2_PERCENT           100.0f

#define SIGNAL_PROCESSING_PRINT_INTERVAL_NS (2ULL * 1000000000ULL)

/*
 * Experimental PPG processing.
 *
 * Assumptions:
 * - MAX30100 is configured for 100 samples/s.
 * - FIFO samples contain 15-bit IR and RED values.
 * - SpO2 equation is an empirical approximation, not a calibrated
 *   medical measurement.
 */

typedef struct {
    float temperature_c;
    int temperature_valid;

    int heart_rate_bpm;
    int heart_rate_valid;

    float spo2_percent;
    int spo2_valid;

    ecg_sample_t latest_ecg;
    int ecg_valid;

    uint64_t last_print_ns;

    uint16_t ir_buffer[PPG_WINDOW_SIZE];
    uint16_t red_buffer[PPG_WINDOW_SIZE];
    size_t write_index;
    size_t sample_count;
} signal_processing_state_t;

static signal_processing_state_t state;

static uint64_t signal_processing_get_time_ns(void)
{
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return 0;

    return ((uint64_t)ts.tv_sec * 1000000000ULL) +
           (uint64_t)ts.tv_nsec;
}

static void signal_processing_print_status(void)
{
    uint64_t now = signal_processing_get_time_ns();

    if (now == 0)
        return;

    if (state.last_print_ns == 0) {
        state.last_print_ns = now;
        return;
    }

    if ((now - state.last_print_ns) <
        SIGNAL_PROCESSING_PRINT_INTERVAL_NS)
        return;

    state.last_print_ns = now;

    printf("\n========== Monitor ==========\n");

    if (state.temperature_valid)
        printf("Temperatura : %.2f C (sensor)\n",
               state.temperature_c);
    else
        printf("Temperatura : N/A\n");

    if (state.heart_rate_valid)
        printf("Frequencia  : %d bpm (estimativa)\n",
               state.heart_rate_bpm);
    else
        printf("Frequencia  : N/A\n");

    if (state.spo2_valid)
        printf("SpO2        : %.1f %% (estimativa)\n",
               state.spo2_percent);
    else
        printf("SpO2        : N/A\n");

    if (state.ecg_valid) {
        printf("ECG         : raw=%d, tensao=%.6f V\n",
               state.latest_ecg.raw,
               state.latest_ecg.voltage_v);
    } else {
        printf("ECG         : N/A\n");
    }

    printf("=============================\n");
    fflush(stdout);
}

static void signal_processing_calculate_ppg(void)
{
    double ir_mean = 0.0;
    double red_mean = 0.0;
    double ir_min = 65535.0;
    double ir_max = 0.0;
    double ir_ac_squared_sum = 0.0;
    double red_ac_squared_sum = 0.0;

    uint16_t ir[PPG_WINDOW_SIZE];
    uint16_t red[PPG_WINDOW_SIZE];

    size_t count = state.sample_count;
    size_t start;

    if (count < PPG_WINDOW_SIZE)
        return;

    /*
     * Reconstruct the ring buffer in chronological order.
     * write_index points to the next position to be written.
     */
    start = state.write_index;

    for (size_t i = 0; i < PPG_WINDOW_SIZE; ++i) {
        size_t index = (start + i) % PPG_WINDOW_SIZE;
        ir[i] = state.ir_buffer[index];
        red[i] = state.red_buffer[index];

        ir_mean += ir[i];
        red_mean += red[i];

        if ((double)ir[i] < ir_min)
            ir_min = ir[i];

        if ((double)ir[i] > ir_max)
            ir_max = ir[i];
    }

    ir_mean /= (double)PPG_WINDOW_SIZE;
    red_mean /= (double)PPG_WINDOW_SIZE;

    if (ir_mean < PPG_MIN_DC_LEVEL ||
        red_mean < PPG_MIN_DC_LEVEL) {
        state.heart_rate_valid = 0;
        state.spo2_valid = 0;
        return;
    }

    /*
     * AC components: RMS of the signal after removing its DC level.
     * This is a simple approximation for an educational implementation.
     */
    for (size_t i = 0; i < PPG_WINDOW_SIZE; ++i) {
        double ir_ac = (double)ir[i] - ir_mean;
        double red_ac = (double)red[i] - red_mean;

        ir_ac_squared_sum += ir_ac * ir_ac;
        red_ac_squared_sum += red_ac * red_ac;
    }

    {
        double ir_ac_rms =
            sqrt(ir_ac_squared_sum / (double)PPG_WINDOW_SIZE);
        double red_ac_rms =
            sqrt(red_ac_squared_sum / (double)PPG_WINDOW_SIZE);

        /*
         * Heart-rate estimation from local IR maxima.
         * The threshold is adaptive to the signal amplitude.
         */
        if ((ir_max - ir_min) >= PPG_MIN_AC_AMPLITUDE) {
            double threshold =
                ir_mean + 0.20 * (ir_max - ir_min);
            size_t peaks[PPG_WINDOW_SIZE / 2U];
            size_t peak_count = 0;
            size_t last_peak = 0;
            int have_last_peak = 0;

            for (size_t i = 1; i + 1U < PPG_WINDOW_SIZE; ++i) {
                if ((double)ir[i] < threshold)
                    continue;

                if (ir[i] < ir[i - 1U] ||
                    ir[i] <= ir[i + 1U])
                    continue;

                if (have_last_peak &&
                    (i - last_peak) <
                    PPG_MIN_PEAK_DISTANCE_SAMPLES)
                    continue;

                if (peak_count <
                    sizeof(peaks) / sizeof(peaks[0])) {
                    peaks[peak_count++] = i;
                    last_peak = i;
                    have_last_peak = 1;
                }
            }

            if (peak_count >= 2U) {
                double interval_sum = 0.0;
                size_t interval_count = 0;

                for (size_t i = 1; i < peak_count; ++i) {
                    size_t interval =
                        peaks[i] - peaks[i - 1U];

                    double bpm =
                        60.0 * (double)PPG_SAMPLE_RATE_HZ /
                        (double)interval;

                    if (bpm >= PPG_MIN_HEART_RATE_BPM &&
                        bpm <= PPG_MAX_HEART_RATE_BPM) {
                        interval_sum += (double)interval;
                        ++interval_count;
                    }
                }

                if (interval_count > 0U) {
                    double mean_interval =
                        interval_sum / (double)interval_count;

                    state.heart_rate_bpm =
                        (int)(60.0 *
                              (double)PPG_SAMPLE_RATE_HZ /
                              mean_interval + 0.5);
                    state.heart_rate_valid = 1;
                } else {
                    state.heart_rate_valid = 0;
                }
            } else {
                state.heart_rate_valid = 0;
            }
        } else {
            state.heart_rate_valid = 0;
        }

        /*
         * Ratio-of-ratios SpO2 approximation:
         *
         * R = (RED_AC / RED_DC) / (IR_AC / IR_DC)
         * SpO2 ~= 110 - 25 * R
         *
         * This equation is empirical and must not be treated as
         * a calibrated or clinically validated measurement.
         */
        if (ir_ac_rms >= PPG_MIN_AC_AMPLITUDE &&
            red_ac_rms >= PPG_MIN_AC_AMPLITUDE) {
            double ratio =
                (red_ac_rms / red_mean) /
                (ir_ac_rms / ir_mean);

            double spo2 = 110.0 - (25.0 * ratio);

            if (spo2 >= PPG_MIN_SPO2_PERCENT &&
                spo2 <= PPG_MAX_SPO2_PERCENT) {
                state.spo2_percent = (float)spo2;
                state.spo2_valid = 1;
            } else {
                state.spo2_valid = 0;
            }
        } else {
            state.spo2_valid = 0;
        }
    }
}

void signal_processing_init(void)
{
    memset(&state, 0, sizeof(state));
}

void signal_processing_process_ppg(const max30100_data_t *data)
{
    if (data == NULL)
        return;

    if (data->temperature_valid) {
        state.temperature_c = data->temperature_c;
        state.temperature_valid = 1;
    }

    for (size_t i = 0; i < data->sample_count; ++i) {
        state.ir_buffer[state.write_index] = data->samples[i].ir;
        state.red_buffer[state.write_index] = data->samples[i].red;

        state.write_index =
            (state.write_index + 1U) % PPG_WINDOW_SIZE;

        if (state.sample_count < PPG_WINDOW_SIZE)
            ++state.sample_count;
    }

    signal_processing_calculate_ppg();
    signal_processing_print_status();
}

void signal_processing_process_ecg(const ecg_sample_t *sample)
{
    if (sample == NULL)
        return;

    state.latest_ecg = *sample;
    state.ecg_valid = 1;

    signal_processing_print_status();
}

void signal_processing_deinit(void)
{
    memset(&state, 0, sizeof(state));
}
