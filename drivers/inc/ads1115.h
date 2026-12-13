#ifndef ADS1115_ECG_H
#define ADS1115_ECG_H

#include "i2c_bus.h"
#include <stdint.h>

/**
 * @brief One ECG sample.
 */
typedef struct {
    int16_t raw;            /**< Signed 16-bit conversion result. */
    float voltageV;         /**< Sample converted to volts. */
    uint64_t timestampNs;   /**< CLOCK_MONOTONIC time of the read, in ns. */
    } ecg_sample_t;

/**
 * @brief ADS1115 ECG driver state.
 */
typedef struct {
    i2c_bus_t *bus;         /**< Shared I2C bus (not owned). */
    uint8_t address;        /**< 7-bit device address. */
    int started;            /**< Non-zero once ads1115EcgStart() succeeded. */
    float lsbVolts;         /**< Volts per ADC count. */
    } ads1115_ecg_t;

/** @brief Initializes the driver using an already-open I2C bus and the device's 7-bit address. */
int
ads1115EcgInit (
    ads1115_ecg_t *adc,
    i2c_bus_t *bus,
    uint8_t address
    );

/**
 * @brief Configures AIN0, +/-4.096 V FSR, continuous mode, 250 SPS and
 *        ALERT/RDY conversion-ready signaling.
 */
int
ads1115EcgStart (
    ads1115_ecg_t *adc
    );

/**
 * @brief Reads the latest conversion result.
 *
 * Call after the ALERT/RDY event has been detected.
 */
int
ads1115EcgReadConversion (
    ads1115_ecg_t *adc,
    ecg_sample_t *sample
    );

/** @brief Clears the driver state. Does not close the shared I2C bus. */
void
ads1115EcgDeinit (
    ads1115_ecg_t *adc
    );

#endif /* ADS1115_ECG_H */
