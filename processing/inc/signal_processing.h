#ifndef SIGNAL_PROCESSING_H
#define SIGNAL_PROCESSING_H

#include "max30100.h"
#include "ads1115.h"

void signal_processing_init(void);
void signal_processing_process_ppg(const max30100_data_t *data);
void signal_processing_process_ecg(const ecg_sample_t *sample);
void signal_processing_deinit(void);

#endif
