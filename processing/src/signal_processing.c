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
 * ECG R-peak detector (Pan-Tompkins style). It runs on a private copy of
 * the signal; the raw ECG samples sent to the UI are never modified.
 *
 *   raw -> band-pass (HP + 2x LP) -> derivative -> square
 *       -> moving-window integration -> adaptive threshold
 *
 * The integration window merges the Q, R and S slopes of one QRS complex
 * into a single hump, so a complex cannot be counted twice, and the band-pass
 * suppresses baseline wander, mains hum and muscle noise. RR intervals are
 * measured with the sample timestamps (not by counting samples), because
 * the real acquisition rate is below the ADS1115 configured rate.
 *
 * ECG_SAMPLE_RATE_HZ is only used to derive the filter coefficients and
 * window lengths; it is the measured average rate on the target.
 */
#define ECG_SAMPLE_RATE_HZ             250.0
#define ECG_HP_CUTOFF_HZ               5.0
#define ECG_LP_CUTOFF_HZ               20.0   /* applied twice (2 poles) */
#define ECG_MWI_SAMPLES                31U    /* approximately 150 ms */
#define ECG_LEARN_SAMPLES              ((size_t)(ECG_SAMPLE_RATE_HZ * 2.0))
#define ECG_MIN_QRS_AMPLITUDE          30.0   /* band-passed ADC counts */
#define ECG_THRESHOLD_RATIO            0.25
#define ECG_PEAK_EMA_ALPHA             0.125
#define ECG_MIN_RR_SECONDS             0.30   /* 200 BPM: refractory period */
#define ECG_MAX_RR_SECONDS             1.60   /* ~40 BPM */
#define ECG_T_WAVE_WINDOW_SECONDS      0.36
#define ECG_T_WAVE_PEAK_RATIO          0.50
#define ECG_HR_HOLD_SECONDS            3.0
#define ECG_RR_HISTORY_LENGTH          7U
#define ECG_RR_MIN_FOR_HR              3U
#define ECG_RR_OUTLIER_LOW_RATIO       0.65
#define ECG_RR_OUTLIER_HIGH_RATIO      1.50
#define ECG_RR_REJECT_LIMIT            3U
#define ECG_HR_EMA_ALPHA               0.25
#define ECG_HR_MAX_STEP_BPM            3.0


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
    /* Detector-only filter chain: raw samples are not altered. */
    int detector_initialized;
    double hp_alpha;
    double lp_alpha;
    double hp_prev_in;
    double hp_out;
    double lp1;
    double lp2;
    double bp_hist[ECG_MWI_SAMPLES];   /* band-passed signal history */
    double sq_hist[ECG_MWI_SAMPLES];   /* squared derivative history */
    size_t hist_index;
    size_t samples_seen;

    /* Integrated signal peak picking (one-sample confirmation delay). */
    double mwi_prev;
    double mwi_prev_prev;
    double prev_time;

    /* Adaptive thresholds. */
    size_t learn_count;
    double learn_max;
    int thresholds_ready;
    double spki;                       /* running QRS peak level */
    double npki;                       /* running noise peak level */

    /* Beat / RR tracking (times in seconds). */
    int have_beat;
    double last_beat_time;
    double last_beat_peak;
    double last_event_time;            /* learning end or last accepted beat */
    double rr_seconds[ECG_RR_HISTORY_LENGTH];
    size_t rr_write_index;
    size_t rr_count;
    unsigned int rr_reject_streak;

    double heart_rate_ema;
    int heart_rate_ema_initialized;
    int heart_rate_bpm;
    int heart_rate_valid;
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

    ecg_state.hp_alpha = 1.0 / (1.0 + 2.0 * PPG_PI * ECG_HP_CUTOFF_HZ / ECG_SAMPLE_RATE_HZ);
    ecg_state.lp_alpha = 1.0 - exp(-2.0 * PPG_PI * ECG_LP_CUTOFF_HZ / ECG_SAMPLE_RATE_HZ);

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

/*
 * Return the median of the populated RR history. The history is deliberately
 * small and fixed-size, so insertion sorting a local copy is inexpensive and
 * avoids dynamic allocation.
 */
static double ecg_get_median_rr(void)
{
    double values[ECG_RR_HISTORY_LENGTH];
    size_t count = ecg_state.rr_count;

    for (size_t i = 0; i < count; ++i)
        values[i] = ecg_state.rr_seconds[i];

    for (size_t i = 1; i < count; ++i) {
        const double value = values[i];
        size_t j = i;

        while (j > 0U && values[j - 1U] > value) {
            values[j] = values[j - 1U];
            --j;
        }
        values[j] = value;
    }

    if (count == 0U)
        return 0.0;

    if ((count % 2U) != 0U)
        return values[count / 2U];

    return (values[(count / 2U) - 1U] + values[count / 2U]) * 0.5;
}

/* Time of a sample in seconds, from its acquisition timestamp when available. */
static double ecg_sample_time(const ecg_sample_t *sample)
{
    if (sample->timestamp_ns != 0U)
        return (double)sample->timestamp_ns * 1e-9;

    return (double)ecg_state.samples_seen / ECG_SAMPLE_RATE_HZ;
}

/* Band-passed sample `lag` samples before the most recent one. */
static double ecg_bp_lag(size_t lag)
{
    return ecg_state.bp_hist[(ecg_state.hist_index + ECG_MWI_SAMPLES - 1U - lag) %
                             ECG_MWI_SAMPLES];
}

/* Drop the detector's learned thresholds and beat history (filters kept). */
static void ecg_reset_detector(void)
{
    ecg_state.learn_count = 0U;
    ecg_state.learn_max = 0.0;
    ecg_state.thresholds_ready = 0;
    ecg_state.spki = 0.0;
    ecg_state.npki = 0.0;
    ecg_state.have_beat = 0;
    ecg_state.last_beat_peak = 0.0;
    ecg_state.rr_count = 0U;
    ecg_state.rr_write_index = 0U;
    ecg_state.rr_reject_streak = 0U;
    ecg_state.heart_rate_ema_initialized = 0;
    ecg_state.heart_rate_valid = 0;
}

/* The rhythm changed abruptly: forget the RR history, keep the thresholds. */
static void ecg_restart_rhythm(void)
{
    ecg_state.rr_count = 0U;
    ecg_state.rr_write_index = 0U;
    ecg_state.rr_reject_streak = 0U;
    ecg_state.heart_rate_ema_initialized = 0;
}

static void ecg_update_noise_level(double peak)
{
    ecg_state.npki += ECG_PEAK_EMA_ALPHA * (peak - ecg_state.npki);
}

/* Publish the heart rate from the median RR interval, smoothed and step-limited. */
static void ecg_publish_heart_rate(void)
{
    const double median_rr = ecg_get_median_rr();
    double target_bpm;

    if (median_rr <= 0.0)
        return;

    target_bpm = 60.0 / median_rr;

    if (!ecg_state.heart_rate_ema_initialized) {
        ecg_state.heart_rate_ema = target_bpm;
        ecg_state.heart_rate_ema_initialized = 1;
    } else {
        const double lo = ecg_state.heart_rate_ema - ECG_HR_MAX_STEP_BPM;
        const double hi = ecg_state.heart_rate_ema + ECG_HR_MAX_STEP_BPM;
        double candidate = target_bpm;

        if (candidate < lo) candidate = lo;
        if (candidate > hi) candidate = hi;
        ecg_state.heart_rate_ema +=
            ECG_HR_EMA_ALPHA * (candidate - ecg_state.heart_rate_ema);
    }

    ecg_state.heart_rate_bpm = (int)(ecg_state.heart_rate_ema + 0.5);
    ecg_state.heart_rate_valid = 1;
}

/*
 * Decide whether a peak of the integrated signal is a QRS complex and, if so,
 * use it to update the RR history and heart rate. `t` is the peak time (s).
 */
static void ecg_handle_candidate(double peak, double t)
{
    double threshold =
        ecg_state.npki + ECG_THRESHOLD_RATIO * (ecg_state.spki - ecg_state.npki);
    double amplitude = 0.0;
    int have_prior = ecg_state.have_beat;
    int store_interval = 1;
    double rr = 0.0;

    /* Peak-to-baseline amplitude of the band-passed signal in the window. */
    for (size_t i = 0; i < ECG_MWI_SAMPLES; ++i) {
        const double a = fabs(ecg_state.bp_hist[i]);
        if (a > amplitude)
            amplitude = a;
    }

    /* Search-back: a beat was probably missed, so be more permissive. */
    if (have_prior && ecg_state.rr_count >= 2U &&
        (t - ecg_state.last_beat_time) > 1.66 * ecg_get_median_rr())
        threshold *= 0.5;

    if (peak < threshold || amplitude < ECG_MIN_QRS_AMPLITUDE) {
        ecg_update_noise_level(peak);
        return;
    }

    /* A much weaker hump soon after a beat is a T wave, not a QRS. */
    if (have_prior &&
        (t - ecg_state.last_beat_time) < ECG_T_WAVE_WINDOW_SECONDS &&
        peak < ECG_T_WAVE_PEAK_RATIO * ecg_state.last_beat_peak) {
        ecg_update_noise_level(peak);
        return;
    }

    ecg_state.have_beat = 1;

    if (have_prior) {
        rr = t - ecg_state.last_beat_time;

        if (rr > ECG_MAX_RR_SECONDS) {
            /* Long pause: restart the RR history at this beat. */
            ecg_restart_rhythm();
            store_interval = 0;
        } else if (ecg_state.rr_count >= ECG_RR_MIN_FOR_HR) {
            const double median_rr = ecg_get_median_rr();

            if (rr < median_rr * ECG_RR_OUTLIER_LOW_RATIO ||
                rr > median_rr * ECG_RR_OUTLIER_HIGH_RATIO) {
                if (++ecg_state.rr_reject_streak >= ECG_RR_REJECT_LIMIT) {
                    /* Consistently different: the rhythm really changed. */
                    ecg_restart_rhythm();
                    store_interval = 0;
                } else if (rr > median_rr) {
                    /* Missed beat: re-anchor on this one, store no interval. */
                    store_interval = 0;
                } else {
                    /* Extra detection: ignore it, keep the previous reference. */
                    return;
                }
            } else {
                ecg_state.rr_reject_streak = 0U;
            }
        }
    }

    ecg_state.spki += ECG_PEAK_EMA_ALPHA * (peak - ecg_state.spki);
    ecg_state.last_beat_peak = peak;
    ecg_state.last_beat_time = t;
    ecg_state.last_event_time = t;

    if (have_prior && store_interval) {
        ecg_state.rr_seconds[ecg_state.rr_write_index] = rr;
        ecg_state.rr_write_index =
            (ecg_state.rr_write_index + 1U) % ECG_RR_HISTORY_LENGTH;
        if (ecg_state.rr_count < ECG_RR_HISTORY_LENGTH)
            ++ecg_state.rr_count;

        /* Require several consecutive RR intervals before publishing a BPM. */
        if (ecg_state.rr_count >= ECG_RR_MIN_FOR_HR)
            ecg_publish_heart_rate();
    }
}

static void signal_processing_process_ecg_sample(const ecg_sample_t *sample)
{
    ecg_processing_state_t *s = &ecg_state;
    const double raw = (double)sample->raw;
    const double now = ecg_sample_time(sample);
    double bp;
    double deriv;
    double sq_sum = 0.0;
    double mwi;

    if (!s->detector_initialized) {
        s->hp_prev_in = raw;      /* avoid a start-up step in the high-pass */
        s->prev_time = now;
        s->detector_initialized = 1;
    }

    ++s->samples_seen;

    /* Band-pass: one-pole high-pass followed by two one-pole low-passes. */
    s->hp_out = s->hp_alpha * (s->hp_out + raw - s->hp_prev_in);
    s->hp_prev_in = raw;
    s->lp1 += s->lp_alpha * (s->hp_out - s->lp1);
    s->lp2 += s->lp_alpha * (s->lp1 - s->lp2);
    bp = s->lp2;

    s->bp_hist[s->hist_index] = bp;
    s->hist_index = (s->hist_index + 1U) % ECG_MWI_SAMPLES;

    /* Five-point derivative (Pan-Tompkins), squared, then moving average. */
    deriv = 2.0 * ecg_bp_lag(0U) + ecg_bp_lag(1U) -
            ecg_bp_lag(3U) - 2.0 * ecg_bp_lag(4U);
    s->sq_hist[(s->hist_index + ECG_MWI_SAMPLES - 1U) % ECG_MWI_SAMPLES] =
        deriv * deriv;

    for (size_t i = 0; i < ECG_MWI_SAMPLES; ++i)
        sq_sum += s->sq_hist[i];
    mwi = sq_sum / (double)ECG_MWI_SAMPLES;

    if (!s->thresholds_ready) {
        /* Learning phase: initialise the thresholds from the first seconds. */
        if (mwi > s->learn_max)
            s->learn_max = mwi;

        if (++s->learn_count >= ECG_LEARN_SAMPLES) {
            s->spki = 0.5 * s->learn_max;
            s->npki = 0.1 * s->learn_max;
            s->thresholds_ready = 1;
            s->last_event_time = now;
        }
    } else {
        /* Confirm the previous integrated sample as a local maximum. */
        const int is_peak = s->mwi_prev > s->mwi_prev_prev &&
                            s->mwi_prev >= mwi;

        /* Refractory period: ignore anything closer than the minimum RR. */
        if (is_peak &&
            (!s->have_beat ||
             (s->prev_time - s->last_beat_time) >= ECG_MIN_RR_SECONDS))
            ecg_handle_candidate(s->mwi_prev, s->prev_time);

        /* No beat for too long: lose the lock and learn the signal again. */
        if ((now - s->last_event_time) > ECG_HR_HOLD_SECONDS)
            ecg_reset_detector();
    }

    s->mwi_prev_prev = s->mwi_prev;
    s->mwi_prev = mwi;
    s->prev_time = now;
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
