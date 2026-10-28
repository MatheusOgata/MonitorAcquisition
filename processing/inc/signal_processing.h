#ifndef SIGNAL_PROCESSING_H
#define SIGNAL_PROCESSING_H
#include <stddef.h>
#include <stdint.h>
#include "max30100.h"
#include "ads1115.h"
#ifdef __cplusplus
extern "C" {
#endif
#define SIGNAL_PROCESSING_ECG_BUFFER_SIZE 32U
#define SIGNAL_PROCESSING_PPG_BUFFER_SIZE 16U

typedef struct {
    ecg_sample_t samples[SIGNAL_PROCESSING_ECG_BUFFER_SIZE];
    size_t sample_count;
    int heart_rate_bpm;
    int heart_rate_valid;
} signal_processing_ecg_result_t;

typedef struct {
    max30100_sample_t samples[SIGNAL_PROCESSING_PPG_BUFFER_SIZE];
    size_t sample_count;
    int heart_rate_bpm;
    int heart_rate_valid;
    float spo2_percent;
    int spo2_valid;
} signal_processing_ppg_result_t;

void signal_processing_init(void);
void signal_processing_process_ppg(const max30100_data_t *data,
                                   signal_processing_ppg_result_t *result);
void signal_processing_process_ecg(const ecg_sample_t *sample,
                                   signal_processing_ecg_result_t *result);
void signal_processing_deinit(void);
#ifdef __cplusplus
}
#endif
#endif
