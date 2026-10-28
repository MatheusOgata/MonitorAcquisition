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

static int ads1115_write_register(
    ads1115_ecg_t *adc,
    uint8_t reg,
    uint16_t value)
{
    uint8_t data[2] = {
        (uint8_t)(value >> 8),
        (uint8_t)(value & 0xFF)
    };

    if (!adc || !adc->bus)
        return -EINVAL;

    return i2c_bus_write_reg_buf(
        adc->bus,
        adc->address,
        reg,
        data,
        sizeof(data));
}

static int ads1115_read_register(
    ads1115_ecg_t *adc,
    uint8_t reg,
    uint16_t *value)
{
    uint8_t data[2];
    int ret;

    if (!adc || !adc->bus || !value)
        return -EINVAL;

    ret = i2c_bus_read_reg(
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

static uint64_t ads1115_timestamp_ns(void)
{
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return 0;

    return ((uint64_t)ts.tv_sec * 1000000000ULL)
         + (uint64_t)ts.tv_nsec;
}

int ads1115_ecg_init(ads1115_ecg_t *adc, i2c_bus_t *bus)
{
    if (!adc || !bus || bus->fd < 0)
        return -EINVAL;

    memset(adc, 0, sizeof(*adc));

    adc->bus = bus;
    adc->address = ADS1115_I2C_ADDRESS;
    adc->lsb_volts = ADS1115_LSB_VOLTS;

    return 0;
}

int ads1115_ecg_start(ads1115_ecg_t *adc)
{
    int ret;

    if (!adc || !adc->bus)
        return -EINVAL;

    /* Configure lower threshold first. */
    ret = ads1115_write_register(
        adc,
        ADS1115_REG_LO_THRESH,
        ADS1115_LO_THRESH_VALUE);

    if (ret < 0)
        return ret;

    /* Configure upper threshold. */
    ret = ads1115_write_register(
        adc,
        ADS1115_REG_HI_THRESH,
        ADS1115_HI_THRESH_VALUE);

    if (ret < 0)
        return ret;

    /* Start continuous conversion with the selected configuration. */
    ret = ads1115_write_register(
        adc,
        ADS1115_REG_CONFIG,
        ADS1115_CONFIG_ECG);

    if (ret < 0)
        return ret;

    adc->started = 1;

    return 0;
}

int ads1115_ecg_read_conversion(
    ads1115_ecg_t *adc,
    ecg_sample_t *sample)
{
    uint16_t raw;
    int ret;

    if (!adc || !adc->bus || !sample || !adc->started)
        return -EINVAL;

    ret = ads1115_read_register(
        adc, ADS1115_REG_CONVERSION, &raw);

    if (ret < 0)
        return ret;

    /* Conversion result is a signed 16-bit two's-complement value. */
    sample->raw = (int16_t)(raw*0.001);
    sample->voltage_v = (float)sample->raw * adc->lsb_volts *0.2;
    sample->timestamp_ns = ads1115_timestamp_ns();

    return 0;
}

void ads1115_ecg_deinit(ads1115_ecg_t *adc)
{
    if (adc)
        memset(adc, 0, sizeof(*adc));
}
