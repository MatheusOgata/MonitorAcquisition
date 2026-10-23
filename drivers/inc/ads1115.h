#ifndef ADS1115_ECG_H
#define ADS1115_ECG_H

#include "i2c_bus.h"
#include <stdint.h>

#define ADS1115_I2C_ADDRESS 0x48

typedef struct {
    int16_t raw;
    float voltage_v;
    uint64_t timestamp_ns;
} ecg_sample_t;

typedef struct {
    i2c_bus_t *bus;
    int started;
    float lsb_volts;
} ads1115_ecg_t;

int ads1115_ecg_init(ads1115_ecg_t *adc, i2c_bus_t *bus);
int ads1115_ecg_start(ads1115_ecg_t *adc);
int ads1115_ecg_read_conversion(ads1115_ecg_t *adc, ecg_sample_t *sample);
void ads1115_ecg_deinit(ads1115_ecg_t *adc);

#endif