#include "signal_processing.h"
#include <stdio.h>

/* Placeholder only: no SpO2/heart-rate or ECG filtering algorithm yet. */
void signal_processing_init(void) {}
void signal_processing_process_ppg(const max30100_data_t *data)
{
    if (!data) return;
    for (size_t i = 0; i < data->sample_count; ++i)
        printf("PPG IR=%u RED=%u\n", data->samples[i].ir, data->samples[i].red);
}
void signal_processing_process_ecg(const ecg_sample_t *sample)
{
    if (sample) printf("ECG raw=%d voltage=%.6f V t=%llu ns\n",
                       sample->raw, sample->voltage_v,
                       (unsigned long long)sample->timestamp_ns);
}
void signal_processing_deinit(void) {}