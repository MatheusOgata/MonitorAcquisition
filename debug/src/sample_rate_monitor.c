#define _POSIX_C_SOURCE 200809L

#include "sample_rate_monitor.h"
#include "instrumentation.h"

#if INSTRUMENTATION_ENABLED
#include <stdio.h>

/* Report every this many accumulated samples. */
#define SAMPLE_RATE_MONITOR_REPORT_INTERVAL 500ULL

/**
 * @brief Returns the seconds elapsed since @p start on CLOCK_MONOTONIC.
 *
 * @param[in] start Start time captured with CLOCK_MONOTONIC.
 *
 * @return Elapsed time in seconds.
 */
static double
sampleRateMonitorElapsedSeconds (
    const struct timespec *start
    )
{
    struct timespec now;

    clock_gettime(CLOCK_MONOTONIC, &now);

    return (double)(now.tv_sec - start->tv_sec) +
           (double)(now.tv_nsec - start->tv_nsec) / 1e9;
}
#endif

/**
 * @brief Starts (or restarts) the monitor's timer and resets its sample count.
 *
 * @param[out] monitor Monitor to start.
 * @param[in]  label   Source name used in the reports; must outlive the monitor.
 *
 * @note No-op unless INSTRUMENTATION_ENABLED is set.
 */
void
sampleRateMonitorStart (
    sample_rate_monitor_t *monitor,
    const char *label
    )
{
#if INSTRUMENTATION_ENABLED
    if (!monitor)
        return;

    monitor->label = label;
    monitor->sampleCount = 0ULL;
    clock_gettime(CLOCK_MONOTONIC, &monitor->startTime);
    monitor->started = 1;
#else
    (void)monitor;
    (void)label;
#endif
}

/**
 * @brief Accumulates new samples and reports the average rate periodically.
 *
 * @param[in,out] monitor    Started monitor.
 * @param[in]     newSamples Samples collected since the last call.
 *
 * @note A report is printed to stderr each time the total crosses a
 *       multiple of SAMPLE_RATE_MONITOR_REPORT_INTERVAL.
 * @note No-op unless INSTRUMENTATION_ENABLED is set.
 */
void
sampleRateMonitorFeed (
    sample_rate_monitor_t *monitor,
    size_t newSamples
    )
{
#if INSTRUMENTATION_ENABLED
    unsigned long long previousMilestone;
    unsigned long long currentMilestone;

    if (!monitor || !monitor->started || newSamples == 0U)
        return;

    previousMilestone =
        monitor->sampleCount / SAMPLE_RATE_MONITOR_REPORT_INTERVAL;
    monitor->sampleCount += (unsigned long long)newSamples;
    currentMilestone =
        monitor->sampleCount / SAMPLE_RATE_MONITOR_REPORT_INTERVAL;

    if (currentMilestone > previousMilestone) {
        double elapsed = sampleRateMonitorElapsedSeconds(&monitor->startTime);

        if (elapsed > 0.0) {
            double rate = (double)monitor->sampleCount / elapsed;

            fprintf(stderr,
                    "[INSTRUMENTATION] %s sample rate: %.2f samples/s "
                    "(%llu samples over %.2f s)\n",
                    monitor->label ? monitor->label : "unknown",
                    rate, monitor->sampleCount, elapsed);
        }
    }
#else
    (void)monitor;
    (void)newSamples;
#endif
}
