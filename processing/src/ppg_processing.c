#define _POSIX_C_SOURCE 200809L

#include "ppg_processing.h"
#include "sample_rate_monitor.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/*
 * Avoid relying on glibc's M_PI, which is gated behind feature-test
 * macros that -std=c11 -Wpedantic does not enable.
 */
#define PROCESSING_PI 3.14159265358979323846

/*
 * PPG_SAMPLE_RATE_HZ is defined in max30100.h, derived from
 * PPG_SAMPLE_RATE_SPS -- the single source of truth for the sample
 * rate the MAX30100 is configured for (see max30100.h). Every
 * sample-rate-dependent constant below is expressed in terms of it,
 * so changing PPG_SAMPLE_RATE_SPS keeps this file correct.
 */
#define PPG_WINDOW_SECONDS             6U
#define PPG_WINDOW_SIZE                (PPG_SAMPLE_RATE_HZ * PPG_WINDOW_SECONDS)

#define PPG_MIN_HEART_RATE_BPM         40U
#define PPG_MAX_HEART_RATE_BPM         200U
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
 * ppgProcessingInit().
 */
#define PPG_FILTER_CUTOFF_HZ           2.0

/*
 * The raw per-window HR/SpO2 estimate is noisy because each 4 s window
 * is evaluated independently. Smooth the reported values with an
 * exponential moving average, rate-limit how much they can move per
 * update, and briefly hold the last good value across a short gap in
 * valid detections instead of flickering to "--".
 *
 * The heart rate is estimated from the periodicity of the pulse waveform
 * (normalised autocorrelation of the baseline-removed IR window) rather
 * than from individual peaks, which is far less sensitive to noise and to
 * a single missed/extra peak. It is re-evaluated only once every
 * PPG_HR_UPDATE_SAMPLES new samples (1 s), not on every FIFO read, and the
 * raw estimates go through a median-of-3 filter before the EMA.
 */
#define PPG_HR_UPDATE_SAMPLES          (PPG_SAMPLE_RATE_HZ)   /* 1 s */
#define PPG_HR_DETREND_HALF_SAMPLES    (PPG_SAMPLE_RATE_HZ / 2U) /* 1 s boxcar baseline */
#define PPG_HR_SIGNAL_LEN              (PPG_WINDOW_SIZE - 2U * PPG_HR_DETREND_HALF_SAMPLES)
#define PPG_HR_MIN_LAG                 ((PPG_SAMPLE_RATE_HZ * 60U + PPG_MAX_HEART_RATE_BPM - 1U) / \
                                        PPG_MAX_HEART_RATE_BPM)
#define PPG_HR_MAX_LAG                 (PPG_SAMPLE_RATE_HZ * 60U / PPG_MIN_HEART_RATE_BPM)
#define PPG_HR_CLIP_MAD_FACTOR         4.5   /* clip |x| above this many median(|x|) (motion spikes) */
#define PPG_HR_MAX_CLIPPED_FRACTION    0.10  /* window rejected if more of it is clipped */
#define PPG_HR_MIN_AUTOCORR            0.35  /* minimum periodicity to trust an estimate */
#define PPG_HR_SUBHARMONIC_RATIO       0.75  /* prefer the half lag if its peak is this strong */
#define PPG_HR_MEDIAN_LENGTH           3U
#define PPG_HR_EMA_ALPHA               0.30
#define PPG_HR_MAX_STEP_BPM            5.0
#define PPG_HR_HOLD_STREAK_LIMIT       3U   /* ~3 s without a valid estimate before reporting invalid */

#define PPG_SPO2_EMA_ALPHA             0.20
#define PPG_SPO2_MAX_STEP_PERCENT      1.0
#define PPG_SPO2_HOLD_STREAK_LIMIT     6U

/*
 * Experimental PPG processing.
 *
 * - MAX30100 configured for 50 samples/s.
 * - Each sample holds 15-bit IR and RED values.
 * - The SpO2 estimate is approximate and not a clinical measurement.
 */

typedef struct {
    int heartRateBpm;
    int heartRateValid;

    float spo2Percent;
    int spo2Valid;

    uint16_t irBuffer[PPG_WINDOW_SIZE];
    uint16_t redBuffer[PPG_WINDOW_SIZE];
    size_t writeIndex;
    size_t sampleCount;
    size_t samplesSinceHrUpdate;

    /* Low-pass filter state; alpha is computed once in
     * ppgProcessingInit() from PPG_FILTER_CUTOFF_HZ and the
     * configured PPG_SAMPLE_RATE_HZ. */
    double irFilt;
    double redFilt;
    double filterAlpha;
    int filterInitialized;

    /* Output smoothing/hold-over state for the reported HR. */
    double heartRateEma;
    int heartRateEmaInitialized;
    unsigned int heartRateInvalidStreak;
    double heartRateHistory[PPG_HR_MEDIAN_LENGTH];
    size_t heartRateHistoryCount;
    size_t heartRateHistoryIndex;

    /* Output smoothing/hold-over state for the reported SpO2. */
    double spo2Ema;
    int spo2EmaInitialized;
    unsigned int spo2InvalidStreak;
    } ppg_processing_state_t;

static ppg_processing_state_t ppgState;

/*
 * Running sample-rate estimator for the PPG (MAX30100) acquisition path.
 * See sample_rate_monitor.h; a no-op unless INSTRUMENTATION_ENABLED is set.
 */
static sample_rate_monitor_t ppgRateMonitor;

/**
 * @brief Median of the stored raw heart-rate estimates.
 *
 * @return Median of ppgState.heartRateHistory (insertion sort of a local copy).
 *
 * @note The history holds at least one entry when this is called.
 */
static double
ppgMedianOfHistory (
    void
    )
{
    double v[PPG_HR_MEDIAN_LENGTH];
    size_t n = ppgState.heartRateHistoryCount;

    for (size_t i = 0; i < n; ++i)
        v[i] = ppgState.heartRateHistory[i];

    for (size_t i = 1; i < n; ++i) {
        const double value = v[i];
        size_t j = i;

        while (j > 0U && v[j - 1U] > value) {
            v[j] = v[j - 1U];
            --j;
        }
        v[j] = value;
    }

    if ((n % 2U) != 0U)
        return v[n / 2U];

    return (v[(n / 2U) - 1U] + v[n / 2U]) * 0.5;
}

/**
 * @brief Smooths, rate-limits and holds over the reported heart rate.
 *
 * A single noisy window cannot make the on-screen value jump or flicker to
 * "--".
 *
 * @param[in] instantBpm   Estimate of the current window.
 * @param[in] instantValid Non-zero if the current window alone detected a
 *                         valid heart rate.
 *
 * @note Updates ppgState.heartRateBpm and ppgState.heartRateValid.
 */
static void
ppgUpdateHeartRate (
    double instantBpm,
    int instantValid
    )
{
    if (instantValid) {
        double candidate;

        ppgState.heartRateHistory[ppgState.heartRateHistoryIndex] = instantBpm;
        ppgState.heartRateHistoryIndex =
            (ppgState.heartRateHistoryIndex + 1U) % PPG_HR_MEDIAN_LENGTH;
        if (ppgState.heartRateHistoryCount < PPG_HR_MEDIAN_LENGTH)
            ++ppgState.heartRateHistoryCount;
        candidate = ppgMedianOfHistory();

        if (ppgState.heartRateEmaInitialized) {
            double lo = ppgState.heartRateEma - PPG_HR_MAX_STEP_BPM;
            double hi = ppgState.heartRateEma + PPG_HR_MAX_STEP_BPM;
            if (candidate < lo)
                candidate = lo;
            if (candidate > hi)
                candidate = hi;
            ppgState.heartRateEma += PPG_HR_EMA_ALPHA * (candidate - ppgState.heartRateEma);
        } else {
            ppgState.heartRateEma = candidate;
            ppgState.heartRateEmaInitialized = 1;
        }

        ppgState.heartRateInvalidStreak = 0;
        ppgState.heartRateBpm = (int)(ppgState.heartRateEma + 0.5);
        ppgState.heartRateValid = 1;
        return;
    }

    if (ppgState.heartRateEmaInitialized &&
        ppgState.heartRateInvalidStreak < PPG_HR_HOLD_STREAK_LIMIT) {
        ++ppgState.heartRateInvalidStreak;
        ppgState.heartRateBpm = (int)(ppgState.heartRateEma + 0.5);
        ppgState.heartRateValid = 1;
        return;
    }

    ppgState.heartRateEmaInitialized = 0;
    ppgState.heartRateInvalidStreak = 0;
    ppgState.heartRateHistoryCount = 0;
    ppgState.heartRateHistoryIndex = 0;
    ppgState.heartRateValid = 0;
}

/**
 * @brief qsort() comparator for doubles in ascending order.
 *
 * @param[in] a Pointer to the first double.
 * @param[in] b Pointer to the second double.
 *
 * @retval -1 *a is smaller than *b.
 * @retval 0  They are equal.
 * @retval 1  *a is greater than *b.
 */
static int
ppgCompareDouble (
    const void *a,
    const void *b
    )
{
    const double da = *(const double *)a;
    const double db = *(const double *)b;

    return (da > db) - (da < db);
}

/**
 * @brief Estimates the heart rate from the periodicity of the IR window.
 *
 * Uses the lag of the strongest autocorrelation peak of the chronologically
 * ordered, baseline-removed and clipped IR window.
 *
 * @param[in]  ir  IR window of PPG_WINDOW_SIZE samples in chronological order.
 * @param[out] bpm Receives the estimate in beats per minute.
 *
 * @retval 1 The waveform is periodic enough and the estimate is in range.
 * @retval 0 No usable estimate.
 *
 * @note Uses static work buffers, so it is not reentrant.
 */
static int
ppgEstimateHr (
    const uint16_t *ir,
    double *bpm
    )
{
    static double x[PPG_HR_SIGNAL_LEN];
    static double energy[PPG_HR_SIGNAL_LEN + 1U];   /* prefix sums of x^2 */
    static double acf[PPG_HR_MAX_LAG + 2U];

    const size_t half = PPG_HR_DETREND_HALF_SAMPLES;
    const size_t len = PPG_HR_SIGNAL_LEN;
    const size_t minLag = PPG_HR_MIN_LAG;
    const size_t maxLag = PPG_HR_MAX_LAG;
    double windowSum = 0.0;
    double mean = 0.0;
    size_t bestLag = 0;
    double bestR = 0.0;

    if (maxLag + 2U >= len || minLag < 2U)
        return 0;

    /* Remove the slow baseline with a centred boxcar (1 s) average. */
    for (size_t i = 0; i < 2U * half + 1U; ++i)
        windowSum += ir[i];

    for (size_t i = 0; i < len; ++i) {
        x[i] = (double)ir[i + half] - windowSum / (double)(2U * half + 1U);
        mean += x[i];
        if (i + 1U < len)
            windowSum += (double)ir[i + 2U * half + 1U] - (double)ir[i];
    }

    mean /= (double)len;

    /*
     * Motion artifacts are much larger than the pulse and would dominate the
     * autocorrelation. Clip to a multiple of the median |x| (robust to the
     * spikes themselves) and give up on windows that are mostly artifact.
     */
    {
        static double magnitude[PPG_HR_SIGNAL_LEN];
        double clip;
        size_t clipped = 0;

        for (size_t i = 0; i < len; ++i) {
            x[i] -= mean;
            magnitude[i] = fabs(x[i]);
        }
        qsort(magnitude, len, sizeof(magnitude[0]), ppgCompareDouble);
        clip = PPG_HR_CLIP_MAD_FACTOR * magnitude[len / 2U];
        if (clip <= 0.0)
            return 0;

        for (size_t i = 0; i < len; ++i) {
            if (x[i] > clip) {
                x[i] = clip;
                ++clipped;
            } else if (x[i] < -clip) {
                x[i] = -clip;
                ++clipped;
            }
        }

        if ((double)clipped > PPG_HR_MAX_CLIPPED_FRACTION * (double)len)
            return 0;
    }

    energy[0] = 0.0;
    for (size_t i = 0; i < len; ++i)
        energy[i + 1U] = energy[i] + x[i] * x[i];

    /* Normalised autocorrelation over the lags of interest (+/-1 for peak picking). */
    for (size_t lag = minLag - 1U; lag <= maxLag + 1U; ++lag) {
        double num = 0.0;
        const double e1 = energy[len - lag] - energy[0];
        const double e2 = energy[len] - energy[lag];

        for (size_t i = 0; i + lag < len; ++i)
            num += x[i] * x[i + lag];

        acf[lag] = (e1 > 0.0 && e2 > 0.0) ? num / sqrt(e1 * e2) : 0.0;
    }

    for (size_t lag = minLag; lag <= maxLag; ++lag) {
        if (acf[lag] > acf[lag - 1U] && acf[lag] >= acf[lag + 1U] &&
            acf[lag] > bestR) {
            bestR = acf[lag];
            bestLag = lag;
        }
    }

    if (bestLag == 0U || bestR < PPG_HR_MIN_AUTOCORR)
        return 0;

    /* The strongest peak may be a multiple of the beat period; check the half lag. */
    {
        const size_t centre = (bestLag + 1U) / 2U;
        size_t lo = centre > 2U ? centre - 2U : 0U;
        size_t hi = centre + 2U;
        size_t halfLag = 0;
        double halfR = 0.0;

        if (lo < minLag)
            lo = minLag;
        if (hi > maxLag)
            hi = maxLag;

        for (size_t lag = lo; lag <= hi; ++lag) {
            if (acf[lag] > acf[lag - 1U] && acf[lag] >= acf[lag + 1U] &&
                acf[lag] > halfR) {
                halfR = acf[lag];
                halfLag = lag;
            }
        }

        if (halfLag != 0U && halfR >= PPG_HR_SUBHARMONIC_RATIO * bestR &&
            halfR >= PPG_HR_MIN_AUTOCORR)
            bestLag = halfLag;
    }

    /* Parabolic interpolation for sub-sample lag resolution. */
    {
        const double y0 = acf[bestLag - 1U];
        const double y1 = acf[bestLag];
        const double y2 = acf[bestLag + 1U];
        const double denom = y0 - 2.0 * y1 + y2;
        double lag = (double)bestLag;

        if (denom < 0.0)
            lag += 0.5 * (y0 - y2) / denom;

        *bpm = 60.0 * (double)PPG_SAMPLE_RATE_HZ / lag;
    }

    return *bpm >= (double)PPG_MIN_HEART_RATE_BPM &&
           *bpm <= (double)PPG_MAX_HEART_RATE_BPM;
}

/**
 * @brief Smooths, rate-limits and holds over the reported SpO2.
 *
 * Same strategy as ppgUpdateHeartRate().
 *
 * @param[in] instantSpo2  Estimate of the current window in percent.
 * @param[in] instantValid Non-zero if the current window alone produced a
 *                         valid estimate.
 *
 * @note Updates ppgState.spo2Percent and ppgState.spo2Valid.
 */
static void
ppgUpdateSpo2 (
    double instantSpo2,
    int instantValid
    )
{
    if (instantValid) {
        double candidate = instantSpo2;

        if (ppgState.spo2EmaInitialized) {
            double lo = ppgState.spo2Ema - PPG_SPO2_MAX_STEP_PERCENT;
            double hi = ppgState.spo2Ema + PPG_SPO2_MAX_STEP_PERCENT;
            if (candidate < lo)
                candidate = lo;
            if (candidate > hi)
                candidate = hi;
            ppgState.spo2Ema += PPG_SPO2_EMA_ALPHA * (candidate - ppgState.spo2Ema);
        } else {
            ppgState.spo2Ema = candidate;
            ppgState.spo2EmaInitialized = 1;
        }

        ppgState.spo2InvalidStreak = 0;
        ppgState.spo2Percent = (float)ppgState.spo2Ema;
        ppgState.spo2Valid = 1;
        return;
    }

    if (ppgState.spo2EmaInitialized &&
        ppgState.spo2InvalidStreak < PPG_SPO2_HOLD_STREAK_LIMIT) {
        ++ppgState.spo2InvalidStreak;
        ppgState.spo2Percent = (float)ppgState.spo2Ema;
        ppgState.spo2Valid = 1;
        return;
    }

    ppgState.spo2EmaInitialized = 0;
    ppgState.spo2InvalidStreak = 0;
    ppgState.spo2Valid = 0;
}

/**
 * @brief Evaluates the current PPG window for heart rate and SpO2.
 *
 * Does nothing until a full window has been collected. The heart rate is
 * re-evaluated once per PPG_HR_UPDATE_SAMPLES new samples; SpO2 on every call.
 *
 * @note Updates the reported values held in ppgState.
 */
static void
ppgCalculate (
    void
    )
{
    double irMean = 0.0;
    double redMean = 0.0;
    double irMin = 65535.0;
    double irMax = 0.0;
    double irAcSquaredSum = 0.0;
    double redAcSquaredSum = 0.0;

    uint16_t ir[PPG_WINDOW_SIZE];
    uint16_t red[PPG_WINDOW_SIZE];

    int hrDue;

    if (ppgState.sampleCount < PPG_WINDOW_SIZE)
        return;

    hrDue = ppgState.samplesSinceHrUpdate >= PPG_HR_UPDATE_SAMPLES;
    if (hrDue)
        ppgState.samplesSinceHrUpdate = 0;

    /*
     * Rebuilds the circular buffer in chronological order.
     * writeIndex points to the next position to be written.
     */
    for (size_t i = 0; i < PPG_WINDOW_SIZE; ++i) {
        size_t index = (ppgState.writeIndex + i) % PPG_WINDOW_SIZE;
        ir[i] = ppgState.irBuffer[index];
        red[i] = ppgState.redBuffer[index];

        irMean += ir[i];
        redMean += red[i];

        if ((double)ir[i] < irMin)
            irMin = ir[i];

        if ((double)ir[i] > irMax)
            irMax = ir[i];
    }

    irMean /= (double)PPG_WINDOW_SIZE;
    redMean /= (double)PPG_WINDOW_SIZE;

    if (irMean < PPG_MIN_DC_LEVEL ||
        redMean < PPG_MIN_DC_LEVEL) {
        if (hrDue)
            ppgUpdateHeartRate(0.0, 0);
        ppgUpdateSpo2(0.0, 0);
        return;
    }

    /* RMS of the AC signal after removing the DC level. */
    for (size_t i = 0; i < PPG_WINDOW_SIZE; ++i) {
        double irAc = (double)ir[i] - irMean;
        double redAc = (double)red[i] - redMean;

        irAcSquaredSum += irAc * irAc;
        redAcSquaredSum += redAc * redAc;
    }

    {
        double irAcRms =
            sqrt(irAcSquaredSum / (double)PPG_WINDOW_SIZE);
        double redAcRms =
            sqrt(redAcSquaredSum / (double)PPG_WINDOW_SIZE);
        int instantSpo2Valid = 0;
        double instantSpo2 = 0.0;

        /* Heart rate: re-evaluated once per PPG_HR_UPDATE_SAMPLES new samples. */
        if (hrDue) {
            double instantBpm = 0.0;
            int instantHrValid = 0;

            if ((irMax - irMin) >= PPG_MIN_AC_AMPLITUDE)
                instantHrValid = ppgEstimateHr(ir, &instantBpm);

            ppgUpdateHeartRate(instantBpm, instantHrValid);
        }

        /*
         * R = (RED_AC / RED_DC) / (IR_AC / IR_DC)
         * SpO2 ~= 110 - 25 * R
         * Empirical approximation, not clinically calibrated.
         */
        if (irAcRms >= PPG_MIN_AC_AMPLITUDE &&
            redAcRms >= PPG_MIN_AC_AMPLITUDE) {
            double ratio =
                (redAcRms / redMean) /
                (irAcRms / irMean);
            double spo2 = 110.0 - (25.0 * ratio);

            if (spo2 >= PPG_MIN_SPO2_PERCENT &&
                spo2 <= PPG_MAX_SPO2_PERCENT) {
                instantSpo2 = spo2;
                instantSpo2Valid = 1;
            }
        }

        ppgUpdateSpo2(instantSpo2, instantSpo2Valid);
    }
}

/**
 * @brief Resets the PPG processing state and starts its rate monitor.
 *
 * @note The low-pass alpha is derived once here:
 *       alpha = 1 - exp(-2*pi*fc/fs), see PPG_FILTER_CUTOFF_HZ.
 */
void
ppgProcessingInit (
    void
    )
{
    memset(&ppgState, 0, sizeof(ppgState));
    ppgState.filterAlpha =
        1.0 - exp(-2.0 * PROCESSING_PI * PPG_FILTER_CUTOFF_HZ / (double)PPG_SAMPLE_RATE_HZ);

    sampleRateMonitorStart(&ppgRateMonitor, "PPG");
}

/**
 * @brief Filters a MAX30100 batch and updates heart rate and SpO2.
 *
 * Every sample is low-pass filtered; the filtered samples are stored in the
 * analysis window and returned in @p result so the UI shows a cleaner
 * waveform.
 *
 * @param[in]  data   Batch read from the MAX30100 FIFO; may be NULL (only the
 *                    reported values are refreshed).
 * @param[out] result Receives the filtered samples, heart rate and SpO2; the
 *                    function does nothing if it is NULL.
 *
 * @note At most PPG_PROCESSING_BUFFER_SIZE samples of @p data are used.
 */
void
ppgProcessingProcess (
    const max30100_data_t *data,
    ppg_processing_result_t *result
    )
{
    if (!result)
        return;
    memset(result, 0, sizeof(*result));
    if (data) {
        size_t count = data->sampleCount;
        if (count > PPG_PROCESSING_BUFFER_SIZE)
            count = PPG_PROCESSING_BUFFER_SIZE;
        for (size_t i = 0; i < count; ++i) {
            const double irRaw = (double)data->samples[i].ir;
            const double redRaw = (double)data->samples[i].red;

            if (!ppgState.filterInitialized) {
                ppgState.irFilt = irRaw;
                ppgState.redFilt = redRaw;
                ppgState.filterInitialized = 1;
            } else {
                ppgState.irFilt += ppgState.filterAlpha * (irRaw - ppgState.irFilt);
                ppgState.redFilt += ppgState.filterAlpha * (redRaw - ppgState.redFilt);
            }

            const uint16_t irFiltered = (uint16_t)(ppgState.irFilt + 0.5);
            const uint16_t redFiltered = (uint16_t)(ppgState.redFilt + 0.5);

            ppgState.irBuffer[ppgState.writeIndex] = irFiltered;
            ppgState.redBuffer[ppgState.writeIndex] = redFiltered;
            ppgState.writeIndex = (ppgState.writeIndex + 1U) % PPG_WINDOW_SIZE;
            if (ppgState.sampleCount < PPG_WINDOW_SIZE)
                ++ppgState.sampleCount;
            ++ppgState.samplesSinceHrUpdate;

            /* Send the filtered sample to the UI for a cleaner waveform. */
            result->samples[i].ir = irFiltered;
            result->samples[i].red = redFiltered;
        }
        result->sampleCount = count;
        sampleRateMonitorFeed(&ppgRateMonitor, count);
    }
    ppgCalculate();
    result->heartRateBpm = ppgState.heartRateBpm;
    result->heartRateValid = ppgState.heartRateValid;
    result->spo2Percent = ppgState.spo2Percent;
    result->spo2Valid = ppgState.spo2Valid;
}

/**
 * @brief Clears the PPG processing state.
 */
void
ppgProcessingDeinit (
    void
    )
{
    memset(&ppgState, 0, sizeof(ppgState));
}
