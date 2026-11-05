#ifndef PPG_RAW_IR_LOGGER_H
#define PPG_RAW_IR_LOGGER_H

#include "max30100.h"
#include <stddef.h>
#include <stdio.h>

/*
 * Dumps a stream of IR samples to a plain CSV file in /tmp, so it can
 * be opened in a spreadsheet for plotting/analysis. The same, generic
 * logger can be used for both the unfiltered samples read straight
 * from the MAX30100 FIFO (max30100_data_t::samples) and the filtered
 * samples produced by signal_processing (signal_processing_ppg_result_t::
 * samples) -- just point each at its own instance and output path.
 *
 * Enabled independently of the general INSTRUMENTATION_ENABLED switch
 * via INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED (see instrumentation.h);
 * a no-op otherwise.
 *
 * Usage:
 *   - Call ppg_raw_ir_logger_init() once per instance, before the
 *     first samples are logged, with the path to write to.
 *   - Call ppg_raw_ir_logger_log() with each batch of samples as soon
 *     as it is available.
 *   - Call ppg_raw_ir_logger_deinit() on shutdown.
 */

typedef struct {
    FILE *file;
    unsigned long long sample_index;
} ppg_raw_ir_logger_t;

void ppg_raw_ir_logger_init(ppg_raw_ir_logger_t *logger, const char *path);
void ppg_raw_ir_logger_log(ppg_raw_ir_logger_t *logger,
                            const max30100_sample_t *samples,
                            size_t sample_count);
void ppg_raw_ir_logger_deinit(ppg_raw_ir_logger_t *logger);

#endif /* PPG_RAW_IR_LOGGER_H */

