#ifndef SAMPLE_RATE_MONITOR_H
#define SAMPLE_RATE_MONITOR_H

/*
 * Small reusable helper to estimate the effective sample rate of a
 * data-acquisition source (MAX30100 PPG, ADS1115 ECG, etc.) for
 * instrumentation/diagnostics purposes.
 *
 * Usage:
 *   - Call sample_rate_monitor_start() once, as close as possible to
 *     when the underlying sensor/acquisition starts producing data.
 *   - Call sample_rate_monitor_feed() every time new samples are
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

typedef struct {
    const char *label;
    struct timespec start_time;
    unsigned long long sample_count;
    int started;
} sample_rate_monitor_t;

/*
 * Starts (or restarts) the monitor's timer and resets its sample
 * count. `label` is used to identify the source in the printed
 * reports (e.g. "PPG", "ECG") and must outlive the monitor.
 */
void sample_rate_monitor_start(sample_rate_monitor_t *monitor, const char *label);

/*
 * Accumulates `new_samples` collected since the last call and, once
 * enough samples have built up, prints the current average sample
 * rate for this monitor.
 */
void sample_rate_monitor_feed(sample_rate_monitor_t *monitor, size_t new_samples);

#endif /* SAMPLE_RATE_MONITOR_H */
