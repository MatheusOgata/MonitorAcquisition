#define _POSIX_C_SOURCE 200809L

#include "ppg_raw_ir_logger.h"
#include "instrumentation.h"

#if INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED
#include <stddef.h>
#include <stdio.h>
#endif

/**
 * @brief Opens the CSV file and writes its header line.
 *
 * @param[out] logger Logger to initialise.
 * @param[in]  path   CSV file path (truncated if it already exists).
 *
 * @note If the file cannot be opened a message is printed to stderr and
 *       the logger stays disabled (later calls become no-ops).
 * @note No-op unless INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED is set.
 */
void
ppgRawIrLoggerInit (
    ppg_raw_ir_logger_t *logger,
    const char *path
    )
{
#if INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED
    if (!logger)
        return;

    logger->sampleIndex = 0ULL;
    logger->file = fopen(path, "w");

    if (logger->file) {
        fprintf(logger->file, "sample_index,ir\n");
        fflush(logger->file);
    } else {
        fprintf(stderr,
                "[INSTRUMENTATION] Failed to open %s for IR logging\n",
                path);
    }
#else
    (void)logger;
    (void)path;
#endif
}

/**
 * @brief Appends the IR value of each sample as a CSV row.
 *
 * @param[in,out] logger      Initialised logger.
 * @param[in]     samples     Samples to log.
 * @param[in]     sampleCount Number of entries in @p samples.
 *
 * @note The file is flushed after every batch.
 * @note No-op unless INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED is set.
 */
void
ppgRawIrLoggerLog (
    ppg_raw_ir_logger_t *logger,
    const max30100_sample_t *samples,
    size_t sampleCount
    )
{
#if INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED
    if (!logger || !logger->file || !samples)
        return;

    for (size_t i = 0; i < sampleCount; ++i) {
        fprintf(logger->file, "%llu,%u\n",
                logger->sampleIndex, (unsigned)samples[i].ir);
        ++logger->sampleIndex;
    }

    fflush(logger->file);
#else
    (void)logger;
    (void)samples;
    (void)sampleCount;
#endif
}

/**
 * @brief Closes the CSV file.
 *
 * @param[in,out] logger Logger; may be NULL or never initialised.
 *
 * @note No-op unless INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED is set.
 */
void
ppgRawIrLoggerDeinit (
    ppg_raw_ir_logger_t *logger
    )
{
#if INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED
    if (logger && logger->file) {
        fclose(logger->file);
        logger->file = NULL;
    }
#else
    (void)logger;
#endif
}
