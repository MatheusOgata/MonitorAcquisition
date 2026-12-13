#ifndef ECG_PROCESSING_H
#define ECG_PROCESSING_H

#include <stddef.h>
#include <stdint.h>
#include "ads1115.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ECG_PROCESSING_BUFFER_SIZE 32U

/**
 * @brief Result of processing one ECG sample.
 */
typedef struct {
    ecg_sample_t samples[ECG_PROCESSING_BUFFER_SIZE];   /**< Samples of the batch (raw, unmodified). */
    size_t sampleCount;                                 /**< Valid entries in samples. */
    int heartRateBpm;                                   /**< Heart rate in bpm. */
    int heartRateValid;                                 /**< Non-zero if heartRateBpm is valid. */
    } ecg_processing_result_t;

/** @brief Resets the ECG detector state, computes its filters and starts its rate monitor. */
void
ecgProcessingInit (
    void
    );

/** @brief Feeds one ADS1115 sample to the R-peak detector and reports the heart rate. */
void
ecgProcessingProcess (
    const ecg_sample_t *sample,
    ecg_processing_result_t *result
    );

/** @brief Clears the ECG detector state. */
void
ecgProcessingDeinit (
    void
    );

#ifdef __cplusplus
}
#endif
#endif
