#define _POSIX_C_SOURCE 200809L

#include "ads1115.h"

#include <errno.h>
#include <string.h>
#include <time.h>

/* ADS1115 register addresses */
#define ADS1115_REG_CONVERSION  0x00
#define ADS1115_REG_CONFIG      0x01
#define ADS1115_REG_LO_THRESH   0x02
#define ADS1115_REG_HI_THRESH   0x03

/*
 * Config register:
 * OS        = 1     Start conversion
 * MUX       = 100   AIN0 relative to GND
 * PGA       = 001   FSR +/-4.096 V
 * MODE      = 0     Continuous conversion
 * DR        = 101   250 SPS
 * COMP_MODE = 0     Traditional comparator
 * COMP_POL  = 0     ALERT/RDY active low
 * COMP_LAT  = 0     Non-latching comparator
 * COMP_QUE  = 00    Comparator enabled
 *
 * 0x42A0
 */
#define ADS1115_CONFIG_ECG      0x42A0  //0x42A0

/*
 * Conversion-ready configuration:
 * Lo_thresh MSB = 0
 * Hi_thresh MSB = 1
 */
#define ADS1115_LO_THRESH_VALUE  0x0000
#define ADS1115_HI_THRESH_VALUE  0x8000

/* +/-4.096 V FSR: 4.096 / 32768 = 125 uV per LSB */
#define ADS1115_LSB_VOLTS        (4.096f / 32768.0f)

/**
 * @brief Writes a 16-bit register (big-endian on the wire).
 *
 * @param[in] adc   Driver state.
 * @param[in] reg   Register address.
 * @param[in] value Value to write.
 *
 * @retval 0       Success.
 * @retval -EINVAL The driver has no bus.
 * @retval <0      Negative errno from i2cBusWriteRegBuf().
 */
static int
ads1115WriteRegister (
    ads1115_ecg_t *adc,
    uint8_t reg,
    uint16_t value
    )
{
    uint8_t data[2] = {
        (uint8_t)(value >> 8),
        (uint8_t)(value & 0xFF)
    };

    if (!adc || !adc->bus)
        return -EINVAL;

    return i2cBusWriteRegBuf(
        adc->bus,
        adc->address,
        reg,
        data,
        sizeof(data));
}

/**
 * @brief Reads a 16-bit register (big-endian on the wire).
 *
 * @param[in]  adc   Driver state.
 * @param[in]  reg   Register address.
 * @param[out] value Receives the register value.
 *
 * @retval 0       Success.
 * @retval -EINVAL A pointer is NULL or the driver has no bus.
 * @retval <0      Negative errno from i2cBusReadReg().
 */
static int
ads1115ReadRegister (
    ads1115_ecg_t *adc,
    uint8_t reg,
    uint16_t *value
    )
{
    uint8_t data[2];
    int ret;

    if (!adc || !adc->bus || !value)
        return -EINVAL;

    ret = i2cBusReadReg(
        adc->bus,
        adc->address,
        reg,
        data,
        sizeof(data));

    if (ret < 0)
        return ret;

    *value = ((uint16_t)data[0] << 8) | data[1];

    return 0;
}

/**
 * @brief Returns the current CLOCK_MONOTONIC time in nanoseconds.
 *
 * @return Time in ns, or 0 if the clock could not be read.
 */
static uint64_t
ads1115TimestampNs (
    void
    )
{
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return 0;

    return ((uint64_t)ts.tv_sec * 1000000000ULL)
         + (uint64_t)ts.tv_nsec;
}

/**
 * @brief Initializes the driver using an already-open I2C bus.
 *
 * @param[out] adc     Driver state to initialise.
 * @param[in]  bus     Open I2C bus shared with other devices.
 * @param[in]  address 7-bit I2C address of the device (set by the ADDR pin wiring).
 *
 * @retval 0       Success.
 * @retval -EINVAL A pointer is NULL or the bus is closed.
 *
 * @note No I2C traffic happens here; see ads1115EcgStart().
 */
int
ads1115EcgInit (
    ads1115_ecg_t *adc,
    i2c_bus_t *bus,
    uint8_t address
    )
{
    if (!adc || !bus || bus->fd < 0)
        return -EINVAL;

    memset(adc, 0, sizeof(*adc));

    adc->bus = bus;
    adc->address = address;
    adc->lsbVolts = ADS1115_LSB_VOLTS;

    return 0;
}

/**
 * @brief Starts continuous conversion.
 *
 * Configures AIN0, +/-4.096 V FSR, continuous mode, 250 SPS and
 * ALERT/RDY conversion-ready signaling (threshold registers first, then
 * the config register).
 *
 * @param[in,out] adc Initialised driver state.
 *
 * @retval 0       Success; the driver is started.
 * @retval -EINVAL The driver was not initialised.
 * @retval <0      Negative errno from the failing register write.
 */
int
ads1115EcgStart (
    ads1115_ecg_t *adc
    )
{
    int ret;

    if (!adc || !adc->bus)
        return -EINVAL;

    /* Configure lower threshold first. */
    ret = ads1115WriteRegister(
        adc,
        ADS1115_REG_LO_THRESH,
        ADS1115_LO_THRESH_VALUE);

    if (ret < 0)
        return ret;

    /* Configure upper threshold. */
    ret = ads1115WriteRegister(
        adc,
        ADS1115_REG_HI_THRESH,
        ADS1115_HI_THRESH_VALUE);

    if (ret < 0)
        return ret;

    /* Start continuous conversion with the selected configuration. */
    ret = ads1115WriteRegister(
        adc,
        ADS1115_REG_CONFIG,
        ADS1115_CONFIG_ECG);

    if (ret < 0)
        return ret;

    adc->started = 1;

    return 0;
}

/**
 * @brief Reads the latest conversion result.
 *
 * @param[in]  adc    Started driver state.
 * @param[out] sample Receives the raw count, voltage and timestamp.
 *
 * @retval 0       Success.
 * @retval -EINVAL A pointer is NULL or the driver is not started.
 * @retval <0      Negative errno from the register read.
 *
 * @note Call after the ALERT/RDY event has been detected.
 */
int
ads1115EcgReadConversion (
    ads1115_ecg_t *adc,
    ecg_sample_t *sample
    )
{
    uint16_t raw;
    int ret;

    if (!adc || !adc->bus || !sample || !adc->started)
        return -EINVAL;

    ret = ads1115ReadRegister(
        adc, ADS1115_REG_CONVERSION, &raw);

    if (ret < 0)
        return ret;

    /* Conversion result is a signed 16-bit two's-complement value. */
    sample->raw = (int16_t)raw;
    sample->voltageV = (float)sample->raw * adc->lsbVolts;
    sample->timestampNs = ads1115TimestampNs();

    return 0;
}

/**
 * @brief Clears the driver state. Does not close the shared I2C bus.
 *
 * @param[in,out] adc Driver state; may be NULL.
 */
void
ads1115EcgDeinit (
    ads1115_ecg_t *adc
    )
{
    if (adc)
        memset(adc, 0, sizeof(*adc));
}
