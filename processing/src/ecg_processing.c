#define _POSIX_C_SOURCE 200809L

#include "ecg_processing.h"
#include "sample_rate_monitor.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

/*
 * Avoid relying on glibc's M_PI, which is gated behind feature-test
 * macros that -std=c11 -Wpedantic does not enable.
 */
#define PROCESSING_PI 3.14159265358979323846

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

typedef struct {
    /* Detector-only filter chain: raw samples are not altered. */
    int detectorInitialized;
    double hpAlpha;
    double lpAlpha;
    double hpPrevIn;
    double hpOut;
    double lp1;
    double lp2;
    double bpHist[ECG_MWI_SAMPLES];    /* band-passed signal history */
    double sqHist[ECG_MWI_SAMPLES];    /* squared derivative history */
    size_t histIndex;
    size_t samplesSeen;

    /* Integrated signal peak picking (one-sample confirmation delay). */
    double mwiPrev;
    double mwiPrevPrev;
    double prevTime;

    /* Adaptive thresholds. */
    size_t learnCount;
    double learnMax;
    int thresholdsReady;
    double spki;                       /* running QRS peak level */
    double npki;                       /* running noise peak level */

    /* Beat / RR tracking (times in seconds). */
    int haveBeat;
    double lastBeatTime;
    double lastBeatPeak;
    double lastEventTime;              /* learning end or last accepted beat */
    double rrSeconds[ECG_RR_HISTORY_LENGTH];
    size_t rrWriteIndex;
    size_t rrCount;
    unsigned int rrRejectStreak;

    double heartRateEma;
    int heartRateEmaInitialized;
    int heartRateBpm;
    int heartRateValid;
    } ecg_processing_state_t;

static ecg_processing_state_t ecgState;

/*
 * Running sample-rate estimator for the ECG (ADS1115) acquisition path.
 * See sample_rate_monitor.h; a no-op unless INSTRUMENTATION_ENABLED is set.
 */
static sample_rate_monitor_t ecgRateMonitor;

/**
 * @brief Median of the populated RR history.
 *
 * The history is deliberately small and fixed-size, so insertion sorting a
 * local copy is inexpensive and avoids dynamic allocation.
 *
 * @return Median RR interval in seconds, or 0.0 if the history is empty.
 */
static double
ecgGetMedianRr (
    void
    )
{
    double values[ECG_RR_HISTORY_LENGTH];
    size_t count = ecgState.rrCount;

    for (size_t i = 0; i < count; ++i)
        values[i] = ecgState.rrSeconds[i];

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

/**
 * @brief Time of a sample in seconds.
 *
 * @param[in] sample Sample to time.
 *
 * @return The acquisition timestamp when available, otherwise the sample
 *         count divided by ECG_SAMPLE_RATE_HZ.
 */
static double
ecgSampleTime (
    const ecg_sample_t *sample
    )
{
    if (sample->timestampNs != 0U)
        return (double)sample->timestampNs * 1e-9;

    return (double)ecgState.samplesSeen / ECG_SAMPLE_RATE_HZ;
}

/**
 * @brief Band-passed sample @p lag samples before the most recent one.
 *
 * @param[in] lag Age of the sample (0 is the most recent).
 *
 * @return Band-passed value from the history ring.
 */
static double
ecgBpLag (
    size_t lag
    )
{
    return ecgState.bpHist[(ecgState.histIndex + ECG_MWI_SAMPLES - 1U - lag) %
                           ECG_MWI_SAMPLES];
}

/**
 * @brief Drops the detector's learned thresholds and beat history.
 *
 * @note The filter state is kept.
 */
static void
ecgResetDetector (
    void
    )
{
    ecgState.learnCount = 0U;
    ecgState.learnMax = 0.0;
    ecgState.thresholdsReady = 0;
    ecgState.spki = 0.0;
    ecgState.npki = 0.0;
    ecgState.haveBeat = 0;
    ecgState.lastBeatPeak = 0.0;
    ecgState.rrCount = 0U;
    ecgState.rrWriteIndex = 0U;
    ecgState.rrRejectStreak = 0U;
    ecgState.heartRateEmaInitialized = 0;
    ecgState.heartRateValid = 0;
}

/**
 * @brief Forgets the RR history after an abrupt rhythm change.
 *
 * @note The learned thresholds are kept.
 */
static void
ecgRestartRhythm (
    void
    )
{
    ecgState.rrCount = 0U;
    ecgState.rrWriteIndex = 0U;
    ecgState.rrRejectStreak = 0U;
    ecgState.heartRateEmaInitialized = 0;
}

/**
 * @brief Updates the running noise peak level.
 *
 * @param[in] peak Rejected peak of the integrated signal.
 */
static void
ecgUpdateNoiseLevel (
    double peak
    )
{
    ecgState.npki += ECG_PEAK_EMA_ALPHA * (peak - ecgState.npki);
}

/**
 * @brief Publishes the heart rate from the median RR interval.
 *
 * The value is smoothed and step-limited.
 *
 * @note Does nothing if the median RR interval is not positive.
 */
static void
ecgPublishHeartRate (
    void
    )
{
    const double medianRr = ecgGetMedianRr();
    double targetBpm;

    if (medianRr <= 0.0)
        return;

    targetBpm = 60.0 / medianRr;

    if (!ecgState.heartRateEmaInitialized) {
        ecgState.heartRateEma = targetBpm;
        ecgState.heartRateEmaInitialized = 1;
    } else {
        const double lo = ecgState.heartRateEma - ECG_HR_MAX_STEP_BPM;
        const double hi = ecgState.heartRateEma + ECG_HR_MAX_STEP_BPM;
        double candidate = targetBpm;

        if (candidate < lo)
            candidate = lo;
        if (candidate > hi)
            candidate = hi;
        ecgState.heartRateEma +=
            ECG_HR_EMA_ALPHA * (candidate - ecgState.heartRateEma);
    }

    ecgState.heartRateBpm = (int)(ecgState.heartRateEma + 0.5);
    ecgState.heartRateValid = 1;
}

/**
 * @brief Decides whether an integrated-signal peak is a QRS complex.
 *
 * If it is, the peak updates the RR history and the heart rate; otherwise it
 * feeds the noise level.
 *
 * @param[in] peak Peak value of the integrated signal.
 * @param[in] t    Peak time in seconds.
 */
static void
ecgHandleCandidate (
    double peak,
    double t
    )
{
    double threshold =
        ecgState.npki + ECG_THRESHOLD_RATIO * (ecgState.spki - ecgState.npki);
    double amplitude = 0.0;
    int havePrior = ecgState.haveBeat;
    int storeInterval = 1;
    double rr = 0.0;

    /* Peak-to-baseline amplitude of the band-passed signal in the window. */
    for (size_t i = 0; i < ECG_MWI_SAMPLES; ++i) {
        const double a = fabs(ecgState.bpHist[i]);
        if (a > amplitude)
            amplitude = a;
    }

    /* Search-back: a beat was probably missed, so be more permissive. */
    if (havePrior && ecgState.rrCount >= 2U &&
        (t - ecgState.lastBeatTime) > 1.66 * ecgGetMedianRr())
        threshold *= 0.5;

    if (peak < threshold || amplitude < ECG_MIN_QRS_AMPLITUDE) {
        ecgUpdateNoiseLevel(peak);
        return;
    }

    /* A much weaker hump soon after a beat is a T wave, not a QRS. */
    if (havePrior &&
        (t - ecgState.lastBeatTime) < ECG_T_WAVE_WINDOW_SECONDS &&
        peak < ECG_T_WAVE_PEAK_RATIO * ecgState.lastBeatPeak) {
        ecgUpdateNoiseLevel(peak);
        return;
    }

    ecgState.haveBeat = 1;

    if (havePrior) {
        rr = t - ecgState.lastBeatTime;

        if (rr > ECG_MAX_RR_SECONDS) {
            /* Long pause: restart the RR history at this beat. */
            ecgRestartRhythm();
            storeInterval = 0;
        } else if (ecgState.rrCount >= ECG_RR_MIN_FOR_HR) {
            const double medianRr = ecgGetMedianRr();

            if (rr < medianRr * ECG_RR_OUTLIER_LOW_RATIO ||
                rr > medianRr * ECG_RR_OUTLIER_HIGH_RATIO) {
                if (++ecgState.rrRejectStreak >= ECG_RR_REJECT_LIMIT) {
                    /* Consistently different: the rhythm really changed. */
                    ecgRestartRhythm();
                    storeInterval = 0;
                } else if (rr > medianRr) {
                    /* Missed beat: re-anchor on this one, store no interval. */
                    storeInterval = 0;
                } else {
                    /* Extra detection: ignore it, keep the previous reference. */
                    return;
                }
            } else {
                ecgState.rrRejectStreak = 0U;
            }
        }
    }

    ecgState.spki += ECG_PEAK_EMA_ALPHA * (peak - ecgState.spki);
    ecgState.lastBeatPeak = peak;
    ecgState.lastBeatTime = t;
    ecgState.lastEventTime = t;

    if (havePrior && storeInterval) {
        ecgState.rrSeconds[ecgState.rrWriteIndex] = rr;
        ecgState.rrWriteIndex =
            (ecgState.rrWriteIndex + 1U) % ECG_RR_HISTORY_LENGTH;
        if (ecgState.rrCount < ECG_RR_HISTORY_LENGTH)
            ++ecgState.rrCount;

        /* Require several consecutive RR intervals before publishing a BPM. */
        if (ecgState.rrCount >= ECG_RR_MIN_FOR_HR)
            ecgPublishHeartRate();
    }
}

/**
 * @brief Runs one sample through the R-peak detector.
 *
 * Band-pass, five-point derivative, squaring, moving-window integration and
 * adaptive-threshold peak picking (see the Pan-Tompkins notes above).
 *
 * @param[in] sample ECG sample; must not be NULL.
 *
 * @note Updates ecgState, including the reported heart rate.
 */
static void
ecgProcessSample (
    const ecg_sample_t *sample
    )
{
    ecg_processing_state_t *s = &ecgState;
    const double raw = (double)sample->raw;
    const double now = ecgSampleTime(sample);
    double bp;
    double deriv;
    double sqSum = 0.0;
    double mwi;

    if (!s->detectorInitialized) {
        s->hpPrevIn = raw;      /* avoid a start-up step in the high-pass */
        s->prevTime = now;
        s->detectorInitialized = 1;
    }

    ++s->samplesSeen;

    /* Band-pass: one-pole high-pass followed by two one-pole low-passes. */
    s->hpOut = s->hpAlpha * (s->hpOut + raw - s->hpPrevIn);
    s->hpPrevIn = raw;
    s->lp1 += s->lpAlpha * (s->hpOut - s->lp1);
    s->lp2 += s->lpAlpha * (s->lp1 - s->lp2);
    bp = s->lp2;

    s->bpHist[s->histIndex] = bp;
    s->histIndex = (s->histIndex + 1U) % ECG_MWI_SAMPLES;

    /* Five-point derivative (Pan-Tompkins), squared, then moving average. */
    deriv = 2.0 * ecgBpLag(0U) + ecgBpLag(1U) -
            ecgBpLag(3U) - 2.0 * ecgBpLag(4U);
    s->sqHist[(s->histIndex + ECG_MWI_SAMPLES - 1U) % ECG_MWI_SAMPLES] =
        deriv * deriv;

    for (size_t i = 0; i < ECG_MWI_SAMPLES; ++i)
        sqSum += s->sqHist[i];
    mwi = sqSum / (double)ECG_MWI_SAMPLES;

    if (!s->thresholdsReady) {
        /* Learning phase: initialise the thresholds from the first seconds. */
        if (mwi > s->learnMax)
            s->learnMax = mwi;

        if (++s->learnCount >= ECG_LEARN_SAMPLES) {
            s->spki = 0.5 * s->learnMax;
            s->npki = 0.1 * s->learnMax;
            s->thresholdsReady = 1;
            s->lastEventTime = now;
        }
    } else {
        /* Confirm the previous integrated sample as a local maximum. */
        const int isPeak = s->mwiPrev > s->mwiPrevPrev &&
                           s->mwiPrev >= mwi;

        /* Refractory period: ignore anything closer than the minimum RR. */
        if (isPeak &&
            (!s->haveBeat ||
             (s->prevTime - s->lastBeatTime) >= ECG_MIN_RR_SECONDS))
            ecgHandleCandidate(s->mwiPrev, s->prevTime);

        /* No beat for too long: lose the lock and learn the signal again. */
        if ((now - s->lastEventTime) > ECG_HR_HOLD_SECONDS)
            ecgResetDetector();
    }

    s->mwiPrevPrev = s->mwiPrev;
    s->mwiPrev = mwi;
    s->prevTime = now;
}

/**
 * @brief Resets the ECG detector, computes its filter coefficients and starts
 *        its rate monitor.
 */
void
ecgProcessingInit (
    void
    )
{
    memset(&ecgState, 0, sizeof(ecgState));

    ecgState.hpAlpha = 1.0 / (1.0 + 2.0 * PROCESSING_PI * ECG_HP_CUTOFF_HZ / ECG_SAMPLE_RATE_HZ);
    ecgState.lpAlpha = 1.0 - exp(-2.0 * PROCESSING_PI * ECG_LP_CUTOFF_HZ / ECG_SAMPLE_RATE_HZ);

    sampleRateMonitorStart(&ecgRateMonitor, "ECG");
}

/**
 * @brief Feeds one ADS1115 sample to the R-peak detector and reports the
 *        current heart rate.
 *
 * @param[in]  sample ECG sample; may be NULL (only the reported heart rate is
 *                    returned).
 * @param[out] result Receives the unmodified sample and the heart rate; the
 *                    function does nothing if it is NULL.
 */
void
ecgProcessingProcess (
    const ecg_sample_t *sample,
    ecg_processing_result_t *result
    )
{
    if (!result)
        return;
    memset(result, 0, sizeof(*result));
    if (sample) {
        result->samples[0] = *sample;
        result->sampleCount = 1U;
        sampleRateMonitorFeed(&ecgRateMonitor, 1U);
        ecgProcessSample(sample);
    }

    result->heartRateBpm = ecgState.heartRateBpm;
    result->heartRateValid = ecgState.heartRateValid;
}

/**
 * @brief Clears the ECG detector state.
 */
void
ecgProcessingDeinit (
    void
    )
{
    memset(&ecgState, 0, sizeof(ecgState));
}
