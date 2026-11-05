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

/*
 * Dumps every raw (unfiltered) IR sample read from the MAX30100 FIFO
 * to /tmp/ppg_raw_ir_samples.csv (see ppg_raw_ir_logger.h), for
 * offline plotting in a spreadsheet. Disabled by default; independent
 * of INSTRUMENTATION_ENABLED so it can be turned on/off on its own.
 */
#ifndef INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED
#define INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED 1
#endif

#endif /* INSTRUMENTATION_H */
