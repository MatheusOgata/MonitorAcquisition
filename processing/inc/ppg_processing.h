#ifndef PPG_PROCESSING_H
#define PPG_PROCESSING_H

#include <stddef.h>
#include <stdint.h>
#include "max30100.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PPG_PROCESSING_BUFFER_SIZE 16U

/**
 * @brief Result of processing one batch of PPG samples.
 */
typedef struct {
    max30100_sample_t samples[PPG_PROCESSING_BUFFER_SIZE];  /**< Filtered samples of the batch. */
    size_t sampleCount;                                     /**< Valid entries in samples. */
    int heartRateBpm;                                       /**< Heart rate in bpm. */
    int heartRateValid;                                     /**< Non-zero if heartRateBpm is valid. */
    float spo2Percent;                                      /**< SpO2 in percent. */
    int spo2Valid;                                          /**< Non-zero if spo2Percent is valid. */
    } ppg_processing_result_t;

/** @brief Resets the PPG processing state and starts its rate monitor. */
void
ppgProcessingInit (
    void
    );

/** @brief Filters a MAX30100 batch and updates heart rate and SpO2. */
void
ppgProcessingProcess (
    const max30100_data_t *data,
    ppg_processing_result_t *result
    );

/** @brief Clears the PPG processing state. */
void
ppgProcessingDeinit (
    void
    );

#ifdef __cplusplus
}
#endif
#endif
