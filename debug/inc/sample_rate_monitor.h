#ifndef SAMPLE_RATE_MONITOR_H
#define SAMPLE_RATE_MONITOR_H

/*
 * Small reusable helper to estimate the effective sample rate of a
 * data-acquisition source (MAX30100 PPG, ADS1115 ECG, etc.) for
 * instrumentation/diagnostics purposes.
 *
 * Usage:
 *   - Call sampleRateMonitorStart() once, as close as possible to
 *     when the underlying sensor/acquisition starts producing data.
 *   - Call sampleRateMonitorFeed() every time new samples are
 *     collected, passing how many samples were just accumulated.
 *
 * The timer and the running sample count are never reset: the
 * reported rate is always "total samples / total elapsed time since
 * start", so short-term jitter is smoothed out and the estimate keeps
 * getting more stable the longer the acquisition runs.
 *
 * All of this compiles down to a no-op unless INSTRUMENTATION_ENABLED
 * is set to 1 (see instrumentation.h).
 */

#include <stddef.h>
#include <time.h>

/**
 * @brief Sample-rate measurement state.
 */
typedef struct {
    const char *label;                  /**< Source name used in the reports. */
    struct timespec startTime;          /**< CLOCK_MONOTONIC time of the start. */
    unsigned long long sampleCount;     /**< Samples accumulated since start. */
    int started;                        /**< Non-zero once started. */
    } sample_rate_monitor_t;

/**
 * @brief Starts (or restarts) the timer and resets the sample count.
 *
 * `label` identifies the source in the printed reports (e.g. "PPG",
 * "ECG") and must outlive the monitor.
 */
void
sampleRateMonitorStart (
    sample_rate_monitor_t *monitor,
    const char *label
    );

/**
 * @brief Accumulates `newSamples` and prints the average rate once enough
 *        samples have built up.
 */
void
sampleRateMonitorFeed (
    sample_rate_monitor_t *monitor,
    size_t newSamples
    );

#endif /* SAMPLE_RATE_MONITOR_H */
