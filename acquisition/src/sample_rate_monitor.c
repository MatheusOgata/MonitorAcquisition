#define _POSIX_C_SOURCE 200809L

#include "sample_rate_monitor.h"
#include "instrumentation.h"

#if INSTRUMENTATION_ENABLED
#include <stdio.h>

/* Report every this many accumulated samples. */
#define SAMPLE_RATE_MONITOR_REPORT_INTERVAL 500ULL

static double sample_rate_monitor_elapsed_seconds(const struct timespec *start)
{
    struct timespec now;

    clock_gettime(CLOCK_MONOTONIC, &now);

    return (double)(now.tv_sec - start->tv_sec) +
           (double)(now.tv_nsec - start->tv_nsec) / 1e9;
}
#endif

void sample_rate_monitor_start(sample_rate_monitor_t *monitor, const char *label)
{
#if INSTRUMENTATION_ENABLED
    if (!monitor)
        return;

    monitor->label = label;
    monitor->sample_count = 0ULL;
    clock_gettime(CLOCK_MONOTONIC, &monitor->start_time);
    monitor->started = 1;
#else
    (void)monitor;
    (void)label;
#endif
}

void sample_rate_monitor_feed(sample_rate_monitor_t *monitor, size_t new_samples)
{
#if INSTRUMENTATION_ENABLED
    unsigned long long previous_milestone;
    unsigned long long current_milestone;

    if (!monitor || !monitor->started || new_samples == 0U)
        return;

    previous_milestone =
        monitor->sample_count / SAMPLE_RATE_MONITOR_REPORT_INTERVAL;
    monitor->sample_count += (unsigned long long)new_samples;
    current_milestone =
        monitor->sample_count / SAMPLE_RATE_MONITOR_REPORT_INTERVAL;

    if (current_milestone > previous_milestone) {
        double elapsed = sample_rate_monitor_elapsed_seconds(&monitor->start_time);

        if (elapsed > 0.0) {
            double rate = (double)monitor->sample_count / elapsed;

            fprintf(stderr,
                    "[INSTRUMENTATION] %s sample rate: %.2f samples/s "
                    "(%llu samples over %.2f s)\n",
                    monitor->label ? monitor->label : "unknown",
                    rate, monitor->sample_count, elapsed);
        }
    }
#else
    (void)monitor;
    (void)new_samples;
#endif
}
