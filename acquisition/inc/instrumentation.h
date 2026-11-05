#ifndef INSTRUMENTATION_H
#define INSTRUMENTATION_H

/*
 * Global switch for all acquisition/driver/processing instrumentation
 * and diagnostics code (FIFO overflow reporting, sample-rate
 * measurement, etc.). Disabled by default so normal builds carry no
 * instrumentation overhead.
 *
 * Enable at build time, e.g.:
 *   make CPPFLAGS=-DINSTRUMENTATION_ENABLED=1
 */
#ifndef INSTRUMENTATION_ENABLED
#define INSTRUMENTATION_ENABLED 1
#endif

#endif /* INSTRUMENTATION_H */
