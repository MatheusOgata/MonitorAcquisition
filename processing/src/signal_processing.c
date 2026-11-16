#define _POSIX_C_SOURCE 200809L

#include "signal_processing.h"
#include "sample_rate_monitor.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

/*
 * PPG_SAMPLE_RATE_HZ is defined in max30100.h, derived from
 * PPG_SAMPLE_RATE_SPS -- the single source of truth for the sample
 * rate the MAX30100 is configured for (see max30100.h). Every
 * sample-rate-dependent constant below is expressed in terms of it,
 * so changing PPG_SAMPLE_RATE_SPS keeps this file correct.
 */
#define PPG_WINDOW_SECONDS             4U
#define PPG_WINDOW_SIZE                (PPG_SAMPLE_RATE_HZ * PPG_WINDOW_SECONDS)

#define PPG_MIN_HEART_RATE_BPM         40
#define PPG_MAX_HEART_RATE_BPM         200
#define PPG_MIN_PEAK_DISTANCE_SAMPLES  (PPG_SAMPLE_RATE_HZ * 60U / PPG_MAX_HEART_RATE_BPM)
#define PPG_MIN_AC_AMPLITUDE           5.0
#define PPG_MIN_DC_LEVEL               100.0
#define PPG_MIN_SPO2_PERCENT           70.0f
#define PPG_MAX_SPO2_PERCENT           100.0f

/*
 * Single-pole low-pass filter applied to every raw IR/RED sample before
 * it is stored and before it is sent to the UI. Rather than a fixed
 * alpha tuned for one sample rate, a target cutoff frequency is fixed
 * and alpha is derived from it (alpha = 1 - exp(-2*pi*fc/fs)) so the
 * filter keeps the same frequency response regardless of
 * PPG_SAMPLE_RATE_SPS. This removes sensor/motion high-frequency noise
 * while still passing the pulse waveform and its low-order harmonics,
 * both cleaning up the displayed PPG trace and making peak detection
 * far less noise-sensitive. The actual alpha is computed once in
 * signal_processing_init().
 */
#define PPG_FILTER_CUTOFF_HZ           2.0

/* Avoid relying on glibc's M_PI, which is gated behind feature-test
 * macros that -std=c11 -Wpedantic does not enable. */
#define PPG_PI                         3.14159265358979323846

/*
 * The raw per-window HR/SpO2 estimate is noisy because each 4 s window
 * is evaluated independently. Smooth the reported values with an
 * exponential moving average, rate-limit how much they can move per
 * update, and briefly hold the last good value across a short gap in
 * valid detections instead of flickering to "--".
 */
#define PPG_HR_EMA_ALPHA               0.25
#define PPG_HR_MAX_STEP_BPM            4.0
#define PPG_HR_HOLD_STREAK_LIMIT       6U   /* ~2 s of missing peaks before reporting invalid */

#define PPG_SPO2_EMA_ALPHA             0.20
#define PPG_SPO2_MAX_STEP_PERCENT      1.0
#define PPG_SPO2_HOLD_STREAK_LIMIT     6U

/*
 * ECG detector timing uses the measured acquisition rate observed on
 * the target (about 209.7 SPS), not the ADS1115 configured rate.
 * The raw ECG samples sent to the UI are never modified.
 */
#define ECG_SAMPLE_RATE_HZ             209.0
#define ECG_MIN_RR_SAMPLES             63U   /* 210 SPS / 200 BPM */
#define ECG_MAX_RR_SAMPLES             315U  /* 210 SPS / 40 BPM */
#define ECG_REFRACTORY_SAMPLES          53U   /* approximately 250 ms */
#define ECG_BASELINE_WINDOW_SAMPLES     38U   /* approximately 180 ms */
#define ECG_MIN_PEAK_PROMINENCE         40.0
#define ECG_THRESHOLD_RATIO             0.30
#define ECG_PEAK_AMPLITUDE_EMA_ALPHA    0.20
#define ECG_HR_HOLD_SAMPLES             ((size_t)(ECG_SAMPLE_RATE_HZ * 3.0))
#define ECG_RR_HISTORY_LENGTH           5U


/*
 * Processamento experimental de PPG.
 *
 * - MAX30100 configurado para 50 amostras/s.
 * - Cada amostra contém valores IR e RED de 15 bits.
 * - A estimativa de SpO2 é aproximada e não é uma medição clínica.
 */

typedef struct {
    int heart_rate_bpm;
    int heart_rate_valid;

    float spo2_percent;
    int spo2_valid;


    uint16_t ir_buffer[PPG_WINDOW_SIZE];
    uint16_t red_buffer[PPG_WINDOW_SIZE];
    size_t write_index;
    size_t sample_count;

    /* Low-pass filter state; alpha is computed once in
     * signal_processing_init() from PPG_FILTER_CUTOFF_HZ and the
     * configured PPG_SAMPLE_RATE_HZ. */
    double ir_filt;
    double red_filt;
    double filter_alpha;
    int filter_initialized;

    /* Output smoothing/hold-over state for the reported HR. */
    double heart_rate_ema;
    int heart_rate_ema_initialized;
    unsigned int heart_rate_invalid_streak;

    /* Output smoothing/hold-over state for the reported SpO2. */
    double spo2_ema;
    int spo2_ema_initialized;
    unsigned int spo2_invalid_streak;
} signal_processing_state_t;

static signal_processing_state_t state;

/*
 * Running sample-rate estimators for the PPG (MAX30100) and ECG
 * (ADS1115) acquisition paths. See sample_rate_monitor.h; these are
 * no-ops unless INSTRUMENTATION_ENABLED is set.
 */
static sample_rate_monitor_t ppg_rate_monitor;
static sample_rate_monitor_t ecg_rate_monitor;

typedef struct {
    /* Detector-only history: raw samples are not altered or replaced. */
    int detector_initialized;
    double previous_raw;
    double previous_previous_raw;
    double recent_min[ECG_BASELINE_WINDOW_SAMPLES];
    size_t min_index;
    size_t samples_seen;
    size_t samples_since_peak;
    size_t last_peak_sample;
    int have_peak;

    double peak_prominence_ema;
    int peak_prominence_initialized;
    double rr_ema_seconds;
    int rr_ema_initialized;
    size_t rr_samples[ECG_RR_HISTORY_LENGTH];
    size_t rr_write_index;
    size_t rr_count;

    int heart_rate_bpm;
    int heart_rate_valid;
    size_t samples_since_valid_peak;
} ecg_processing_state_t;

static ecg_processing_state_t ecg_state;

/*
 * Smooth, rate-limit and hold-over the reported heart rate so a single
 * noisy 4 s window cannot make the on-screen value jump or flicker to
 * "--". `instant_valid` reflects what the current window alone detected.
 */
static void signal_processing_update_heart_rate(int instant_bpm, int instant_valid)
{
    if (instant_valid) {
        double candidate = (double)instant_bpm;

        if (state.heart_rate_ema_initialized) {
            double lo = state.heart_rate_ema - PPG_HR_MAX_STEP_BPM;
            double hi = state.heart_rate_ema + PPG_HR_MAX_STEP_BPM;
            if (candidate < lo) candidate = lo;
            if (candidate > hi) candidate = hi;
            state.heart_rate_ema += PPG_HR_EMA_ALPHA * (candidate - state.heart_rate_ema);
        } else {
            state.heart_rate_ema = candidate;
            state.heart_rate_ema_initialized = 1;
        }

        state.heart_rate_invalid_streak = 0;
        state.heart_rate_bpm = (int)(state.heart_rate_ema + 0.5);
        state.heart_rate_valid = 1;
        return;
    }

    if (state.heart_rate_ema_initialized &&
        state.heart_rate_invalid_streak < PPG_HR_HOLD_STREAK_LIMIT) {
        ++state.heart_rate_invalid_streak;
        state.heart_rate_bpm = (int)(state.heart_rate_ema + 0.5);
        state.heart_rate_valid = 1;
        return;
    }

    state.heart_rate_ema_initialized = 0;
    state.heart_rate_invalid_streak = 0;
    state.heart_rate_valid = 0;
}

/* Same smoothing/hold-over strategy as above, applied to SpO2. */
static void signal_processing_update_spo2(double instant_spo2, int instant_valid)
{
    if (instant_valid) {
        double candidate = instant_spo2;

        if (state.spo2_ema_initialized) {
            double lo = state.spo2_ema - PPG_SPO2_MAX_STEP_PERCENT;
            double hi = state.spo2_ema + PPG_SPO2_MAX_STEP_PERCENT;
            if (candidate < lo) candidate = lo;
            if (candidate > hi) candidate = hi;
            state.spo2_ema += PPG_SPO2_EMA_ALPHA * (candidate - state.spo2_ema);
        } else {
            state.spo2_ema = candidate;
            state.spo2_ema_initialized = 1;
        }

        state.spo2_invalid_streak = 0;
        state.spo2_percent = (float)state.spo2_ema;
        state.spo2_valid = 1;
        return;
    }

    if (state.spo2_ema_initialized &&
        state.spo2_invalid_streak < PPG_SPO2_HOLD_STREAK_LIMIT) {
        ++state.spo2_invalid_streak;
        state.spo2_percent = (float)state.spo2_ema;
        state.spo2_valid = 1;
        return;
    }

    state.spo2_ema_initialized = 0;
    state.spo2_invalid_streak = 0;
    state.spo2_valid = 0;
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

    if (state.sample_count < PPG_WINDOW_SIZE)
        return;

    /*
     * Reconstrói o buffer circular em ordem cronológica.
     * write_index aponta para a próxima posição a ser escrita.
     */
    for (size_t i = 0; i < PPG_WINDOW_SIZE; ++i) {
        size_t index = (state.write_index + i) % PPG_WINDOW_SIZE;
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
        signal_processing_update_heart_rate(0, 0);
        signal_processing_update_spo2(0.0, 0);
        return;
    }

    /* RMS do sinal AC após a remoção do nível DC. */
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
        int instant_hr_valid = 0;
        int instant_bpm = 0;
        int instant_spo2_valid = 0;
        double instant_spo2 = 0.0;

        /* Estimativa da frequência cardíaca por máximos locais no IR. */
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

                if (peak_count < sizeof(peaks) / sizeof(peaks[0])) {
                    peaks[peak_count++] = i;
                    last_peak = i;
                    have_last_peak = 1;
                }
            }

            if (peak_count >= 2U) {
                double interval_sum = 0.0;
                size_t interval_count = 0;

                for (size_t i = 1; i < peak_count; ++i) {
                    size_t interval = peaks[i] - peaks[i - 1U];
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

                    instant_bpm =
                        (int)(60.0 * (double)PPG_SAMPLE_RATE_HZ /
                              mean_interval + 0.5);
                    instant_hr_valid = 1;
                }
            }
        }

        signal_processing_update_heart_rate(instant_bpm, instant_hr_valid);

        /*
         * R = (RED_AC / RED_DC) / (IR_AC / IR_DC)
         * SpO2 ~= 110 - 25 * R
         * Aproximação empírica, não calibrada clinicamente.
         */
        if (ir_ac_rms >= PPG_MIN_AC_AMPLITUDE &&
            red_ac_rms >= PPG_MIN_AC_AMPLITUDE) {
            double ratio =
                (red_ac_rms / red_mean) /
                (ir_ac_rms / ir_mean);
            double spo2 = 110.0 - (25.0 * ratio);

            if (spo2 >= PPG_MIN_SPO2_PERCENT &&
                spo2 <= PPG_MAX_SPO2_PERCENT) {
                instant_spo2 = spo2;
                instant_spo2_valid = 1;
            }
        }

        signal_processing_update_spo2(instant_spo2, instant_spo2_valid);
    }
}

void signal_processing_init(void)
{
    memset(&state, 0, sizeof(state));
    memset(&ecg_state, 0, sizeof(ecg_state));
    /* alpha = 1 - exp(-2*pi*fc/fs); see PPG_FILTER_CUTOFF_HZ above. */
    state.filter_alpha =
        1.0 - exp(-2.0 * PPG_PI * PPG_FILTER_CUTOFF_HZ / (double)PPG_SAMPLE_RATE_HZ);

    sample_rate_monitor_start(&ppg_rate_monitor, "PPG");
    sample_rate_monitor_start(&ecg_rate_monitor, "ECG");
}

void signal_processing_process_ppg(const max30100_data_t *data,
                                   signal_processing_ppg_result_t *result)
{
    if (!result) return;
    memset(result, 0, sizeof(*result));
    if (data) {
        size_t count = data->sample_count;
        if (count > SIGNAL_PROCESSING_PPG_BUFFER_SIZE)
            count = SIGNAL_PROCESSING_PPG_BUFFER_SIZE;
        for (size_t i = 0; i < count; ++i) {
            const double ir_raw = (double)data->samples[i].ir;
            const double red_raw = (double)data->samples[i].red;

            if (!state.filter_initialized) {
                state.ir_filt = ir_raw;
                state.red_filt = red_raw;
                state.filter_initialized = 1;
            } else {
                state.ir_filt += state.filter_alpha * (ir_raw - state.ir_filt);
                state.red_filt += state.filter_alpha * (red_raw - state.red_filt);
            }

            const uint16_t ir_filtered = (uint16_t)(state.ir_filt + 0.5);
            const uint16_t red_filtered = (uint16_t)(state.red_filt + 0.5);

            state.ir_buffer[state.write_index] = ir_filtered;
            state.red_buffer[state.write_index] = red_filtered;
            state.write_index = (state.write_index + 1U) % PPG_WINDOW_SIZE;
            if (state.sample_count < PPG_WINDOW_SIZE) ++state.sample_count;
// #define FILTER_BYPASS 1
#ifndef FILTER_BYPASS           
            /* Send the filtered sample to the UI for a cleaner waveform. */
            result->samples[i].ir = ir_filtered;
            result->samples[i].red = red_filtered;
#else
            /* Send the raw sample to the UI if filtering is bypassed. */
            result->samples[i].ir = (uint16_t)ir_raw;
            result->samples[i].red = (uint16_t)red_raw;
#endif            
        }
        result->sample_count = count;
        sample_rate_monitor_feed(&ppg_rate_monitor, count);
    }
    signal_processing_calculate_ppg();
    result->heart_rate_bpm = state.heart_rate_bpm;
    result->heart_rate_valid = state.heart_rate_valid;
    result->spo2_percent = state.spo2_percent;
    result->spo2_valid = state.spo2_valid;
}

static void signal_processing_process_ecg_sample(const ecg_sample_t *sample)
{
    /*
     * Peak detector operating on the original ADC values.
     * No baseline subtraction, filtering, scaling or modification is
     * applied to sample->raw or to result->samples.
     *
     * A candidate positive R peak is accepted when it is a local maximum
     * and its prominence above the minimum observed in the preceding
     * ~180 ms exceeds an adaptive threshold. The recent minimum is used
     * only as a reference for detection; it is never written to the ECG
     * stream or displayed waveform.
     */
    const double raw = (double)sample->raw;
    double recent_min = raw;
    double prominence;
    double threshold;

    if (!ecg_state.detector_initialized) {
        for (size_t i = 0; i < ECG_BASELINE_WINDOW_SAMPLES; ++i)
            ecg_state.recent_min[i] = raw;
        ecg_state.previous_raw = raw;
        ecg_state.previous_previous_raw = raw;
        ecg_state.detector_initialized = 1;
    }

    ecg_state.recent_min[ecg_state.min_index] = raw;
    ecg_state.min_index = (ecg_state.min_index + 1U) % ECG_BASELINE_WINDOW_SAMPLES;

    for (size_t i = 0; i < ECG_BASELINE_WINDOW_SAMPLES; ++i) {
        if (ecg_state.recent_min[i] < recent_min)
            recent_min = ecg_state.recent_min[i];
    }

    ++ecg_state.samples_seen;
    ++ecg_state.samples_since_valid_peak;
    ++ecg_state.samples_since_peak;

    /* Confirm previous sample as a local maximum (one-sample delay). */
    if (ecg_state.samples_seen >= 3U &&
        ecg_state.previous_raw >= ecg_state.previous_previous_raw &&
        ecg_state.previous_raw > raw &&
        ecg_state.samples_since_peak >= ECG_REFRACTORY_SAMPLES) {

        /* The current rolling minimum is a local reference, not DC removal. */
        prominence = ecg_state.previous_raw - recent_min;
        threshold = ECG_MIN_PEAK_PROMINENCE;
        if (ecg_state.peak_prominence_initialized) {
            const double adaptive =
                ecg_state.peak_prominence_ema * ECG_THRESHOLD_RATIO;
            if (adaptive > threshold)
                threshold = adaptive;
        }

        if (prominence >= threshold) {
            const size_t peak_sample = ecg_state.samples_seen - 2U;

            /* Learn typical QRS prominence slowly to tolerate amplitude drift. */
            if (ecg_state.peak_prominence_initialized) {
                ecg_state.peak_prominence_ema +=
                    ECG_PEAK_AMPLITUDE_EMA_ALPHA *
                    (prominence - ecg_state.peak_prominence_ema);
            } else {
                ecg_state.peak_prominence_ema = prominence;
                ecg_state.peak_prominence_initialized = 1;
            }

            if (ecg_state.have_peak) {
                const size_t rr_samples = peak_sample - ecg_state.last_peak_sample;

                if (rr_samples >= ECG_MIN_RR_SAMPLES &&
                    rr_samples <= ECG_MAX_RR_SAMPLES) {
                    ecg_state.rr_samples[ecg_state.rr_write_index] = rr_samples;
                    ecg_state.rr_write_index =
                        (ecg_state.rr_write_index + 1U) % ECG_RR_HISTORY_LENGTH;
                    if (ecg_state.rr_count < ECG_RR_HISTORY_LENGTH)
                        ++ecg_state.rr_count;

                    /* Average the last valid RR intervals for a stable BPM. */
                    {
                        double rr_sum = 0.0;
                        for (size_t i = 0; i < ecg_state.rr_count; ++i)
                            rr_sum += (double)ecg_state.rr_samples[i];

                        if (ecg_state.rr_count > 0U) {
                            const double mean_rr_samples =
                                rr_sum / (double)ecg_state.rr_count;
                            const double instant_bpm =
                                60.0 * ECG_SAMPLE_RATE_HZ / mean_rr_samples;
                            ecg_state.heart_rate_bpm = (int)(instant_bpm + 0.5);
                            ecg_state.heart_rate_valid = 1;
                            ecg_state.samples_since_valid_peak = 0U;
                        }
                    }
                } else if (rr_samples > ECG_MAX_RR_SAMPLES) {
                    /* A long gap: restart RR history with the new beat. */
                    ecg_state.rr_count = 0U;
                    ecg_state.rr_write_index = 0U;
                }
            }

            ecg_state.last_peak_sample = peak_sample;
            ecg_state.have_peak = 1;
            ecg_state.samples_since_peak = 0U;
        }
    }

    if (ecg_state.samples_since_valid_peak > ECG_HR_HOLD_SAMPLES) {
        ecg_state.heart_rate_valid = 0;
        ecg_state.have_peak = 0;
        ecg_state.rr_count = 0U;
        ecg_state.rr_write_index = 0U;
    }

    ecg_state.previous_previous_raw = ecg_state.previous_raw;
    ecg_state.previous_raw = raw;
}

void signal_processing_process_ecg(const ecg_sample_t *sample,
                                   signal_processing_ecg_result_t *result)
{
    if (!result) return;
    memset(result, 0, sizeof(*result));
    if (sample) {
        result->samples[0] = *sample;
        result->sample_count = 1U;
        sample_rate_monitor_feed(&ecg_rate_monitor, 1U);
        signal_processing_process_ecg_sample(sample);
    }

    result->heart_rate_bpm = ecg_state.heart_rate_bpm;
    result->heart_rate_valid = ecg_state.heart_rate_valid;
}

void signal_processing_deinit(void)
{
    memset(&state, 0, sizeof(state));
    memset(&ecg_state, 0, sizeof(ecg_state));
}
