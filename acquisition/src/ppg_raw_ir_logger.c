#define _POSIX_C_SOURCE 200809L

#include "ppg_raw_ir_logger.h"
#include "instrumentation.h"

#if INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED
#include <stddef.h>
#include <stdio.h>
#endif

void ppg_raw_ir_logger_init(ppg_raw_ir_logger_t *logger, const char *path)
{
#if INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED
    if (!logger)
        return;

    logger->sample_index = 0ULL;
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

void ppg_raw_ir_logger_log(ppg_raw_ir_logger_t *logger,
                            const max30100_sample_t *samples,
                            size_t sample_count)
{
#if INSTRUMENTATION_PPG_RAW_IR_LOG_ENABLED
    if (!logger || !logger->file || !samples)
        return;

    for (size_t i = 0; i < sample_count; ++i) {
        fprintf(logger->file, "%llu,%u\n",
                logger->sample_index, (unsigned)samples[i].ir);
        ++logger->sample_index;
    }

    fflush(logger->file);
#else
    (void)logger;
    (void)samples;
    (void)sample_count;
#endif
}

void ppg_raw_ir_logger_deinit(ppg_raw_ir_logger_t *logger)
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

