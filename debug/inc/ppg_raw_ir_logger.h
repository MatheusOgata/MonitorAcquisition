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
 * samples produced by ppg_processing (ppg_processing_result_t::
 * samples) -- just point each at its own instance and output path.
 *
 * Enabled independently of the general INSTRUMENTATION_ENABLED switch
 * via INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED (see instrumentation.h);
 * a no-op otherwise.
 *
 * Usage:
 *   - Call ppgRawIrLoggerInit() once per instance, before the
 *     first samples are logged, with the path to write to.
 *   - Call ppgRawIrLoggerLog() with each batch of samples as soon
 *     as it is available.
 *   - Call ppgRawIrLoggerDeinit() on shutdown.
 */

/**
 * @brief CSV logger state.
 */
typedef struct {
    FILE *file;                         /**< Output file, NULL when closed. */
    unsigned long long sampleIndex;     /**< Index of the next row. */
    } ppg_raw_ir_logger_t;

/** @brief Opens @p path and writes the CSV header. */
void
ppgRawIrLoggerInit (
    ppg_raw_ir_logger_t *logger,
    const char *path
    );

/** @brief Appends one CSV row per sample. */
void
ppgRawIrLoggerLog (
    ppg_raw_ir_logger_t *logger,
    const max30100_sample_t *samples,
    size_t sampleCount
    );

/** @brief Closes the CSV file. */
void
ppgRawIrLoggerDeinit (
    ppg_raw_ir_logger_t *logger
    );

#endif /* PPG_RAW_IR_LOGGER_H */
