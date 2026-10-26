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
    uint8_t address;
    int started;
    float lsb_volts;
} ads1115_ecg_t;

/* Initialize the driver using an already-open I2C bus. */
int ads1115_ecg_init(ads1115_ecg_t *adc, i2c_bus_t *bus);

/* Configure AIN0, +/-4.096 V FSR, continuous mode, 250 SPS,
 * and ALERT/RDY conversion-ready signaling.
 */
int ads1115_ecg_start(ads1115_ecg_t *adc);

/* Read the latest conversion result.
 * Call after the ALERT/RDY event has been detected.
 */
int ads1115_ecg_read_conversion(
    ads1115_ecg_t *adc,
    ecg_sample_t *sample);

/* Clear driver state. Does not close the shared I2C bus. */
void ads1115_ecg_deinit(ads1115_ecg_t *adc);

#endif /* ADS1115_ECG_H */