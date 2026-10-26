#define _POSIX_C_SOURCE 200809L

#include "max30100.h"

#include <errno.h>
#include <string.h>
#include <time.h>
#include <stdio.h>

/* Register map */
#define MAX30100_REG_INT_STATUS       0x00
#define MAX30100_REG_INT_ENABLE       0x01
#define MAX30100_REG_FIFO_WR_PTR      0x02
#define MAX30100_REG_OVF_COUNTER      0x03
#define MAX30100_REG_FIFO_RD_PTR      0x04
#define MAX30100_REG_FIFO_DATA        0x05
#define MAX30100_REG_MODE_CONFIG      0x06
#define MAX30100_REG_SPO2_CONFIG      0x07
#define MAX30100_REG_LED_CONFIG       0x09
#define MAX30100_REG_TEMP_INTEGER     0x16
#define MAX30100_REG_TEMP_FRACTION    0x17

/* Interrupt enable: A_FULL only (bit 7). */
#define MAX30100_INT_ENABLE_A_FULL    0x80

/* MODE_CONFIG */
#define MAX30100_MODE_SPO2            0x03
#define MAX30100_MODE_TEMP_EN         0x08
#define MAX30100_MODE_RESET           0x40

/* 50 SPS, 800 us pulse width, 15-bit ADC. */
#define MAX30100_SPO2_CONFIG_VALUE    0x02

/* RED and IR LED current: 30.6 mA each. */
#define MAX30100_LED_CONFIG_VALUE     0x99

#define MAX30100_TEMP_POLL_INTERVAL_NS 1000000L
#define MAX30100_TEMP_TIMEOUT_NS      100000000L

static int max30100_read_u8(
    max30100_t *sensor,
    uint8_t reg,
    uint8_t *value)
{
    return i2c_bus_read_reg(
        sensor->bus,
        sensor->address,
        reg,
        value,
        1);
}

static int max30100_write_u8(
    max30100_t *sensor,
    uint8_t reg,
    uint8_t value)
{
    return i2c_bus_write_reg(
        sensor->bus,
        sensor->address,
        reg,
        value);
}

static int max30100_clear_fifo(max30100_t *sensor)
{
    int ret;

    ret = max30100_write_u8(sensor, MAX30100_REG_FIFO_WR_PTR, 0);
    if (ret < 0)
        return ret;

    ret = max30100_write_u8(sensor, MAX30100_REG_OVF_COUNTER, 0);
    if (ret < 0)
        return ret;

    return max30100_write_u8(
        sensor, MAX30100_REG_FIFO_RD_PTR, 0);
}

static int max30100_read_fifo_pointers(
    max30100_t *sensor,
    uint8_t *write_ptr,
    uint8_t *read_ptr)
{
    int ret;

    ret = max30100_read_u8(
        sensor, MAX30100_REG_FIFO_WR_PTR, write_ptr);
    if (ret < 0)
        return ret;

    return max30100_read_u8(
        sensor, MAX30100_REG_FIFO_RD_PTR, read_ptr);
}

static size_t max30100_fifo_count(
    uint8_t write_ptr,
    uint8_t read_ptr)
{
    return (size_t)((write_ptr - read_ptr) & 0x0F);
}

static int max30100_read_fifo_sample(
    max30100_t *sensor,
    max30100_sample_t *sample)
{
    uint8_t bytes[4];

    int ret = i2c_bus_read_reg(
        sensor->bus,
        sensor->address,
        MAX30100_REG_FIFO_DATA,
        bytes,
        sizeof(bytes));

    if (ret < 0)
        return ret;

    /*
     * FIFO data is left-justified. With 800 us pulse width,
     * the ADC resolution is 15 bits.
     */
    sample->ir = (uint16_t)(
        (((uint16_t)bytes[0] << 8) | bytes[1]) >> 1);

    sample->red = (uint16_t)(
        (((uint16_t)bytes[2] << 8) | bytes[3]) >> 1);

    return 0;
}

static int max30100_drain_fifo(
    max30100_t *sensor,
    max30100_data_t *data)
{
    uint8_t write_ptr;
    uint8_t read_ptr;
    size_t available;
    int ret;

    ret = max30100_read_fifo_pointers(
        sensor, &write_ptr, &read_ptr);
    if (ret < 0)
        return ret;

    available = max30100_fifo_count(write_ptr, read_ptr);

    if (available > MAX30100_FIFO_CAPACITY)
        available = MAX30100_FIFO_CAPACITY;

    if (data->sample_count >= MAX30100_FIFO_CAPACITY)
        return 0;

    size_t remaining =
        MAX30100_FIFO_CAPACITY - data->sample_count;

    if (available > remaining)
        available = remaining;

    for (size_t i = 0; i < available; ++i)
    {
        ret = max30100_read_fifo_sample(
            sensor, &data->samples[data->sample_count]);

        if (ret < 0)
            return ret;

        ++data->sample_count;
    }

    return 0;
}

static int max30100_read_temperature(
    max30100_t *sensor,
    float *temperature_c)
{
    const struct timespec delay = {
        .tv_sec = 0,
        .tv_nsec = MAX30100_TEMP_POLL_INTERVAL_NS
    };

    uint64_t elapsed_ns = 0;
    uint8_t mode;
    uint8_t integer_raw;
    uint8_t fraction_raw;
    int ret;

    ret = max30100_read_u8(
        sensor, MAX30100_REG_MODE_CONFIG, &mode);
    if (ret < 0)
        return ret;

    ret = max30100_write_u8(
        sensor,
        MAX30100_REG_MODE_CONFIG,
        (uint8_t)(mode | MAX30100_MODE_TEMP_EN));
    if (ret < 0)
        return ret;

    do
    {
        while (nanosleep(&delay, NULL) < 0)
        {
            if (errno != EINTR)
                return -errno;
        }

        elapsed_ns += MAX30100_TEMP_POLL_INTERVAL_NS;

        ret = max30100_read_u8(
            sensor, MAX30100_REG_MODE_CONFIG, &mode);
        if (ret < 0)
            return ret;

        if ((mode & MAX30100_MODE_TEMP_EN) == 0)
            break;

    } while (elapsed_ns < MAX30100_TEMP_TIMEOUT_NS);

    if (mode & MAX30100_MODE_TEMP_EN)
        return -ETIMEDOUT;

    ret = max30100_read_u8(
        sensor, MAX30100_REG_TEMP_INTEGER, &integer_raw);
    if (ret < 0)
        return ret;

    ret = max30100_read_u8(
        sensor, MAX30100_REG_TEMP_FRACTION, &fraction_raw);
    if (ret < 0)
        return ret;

    *temperature_c =
        (float)(int8_t)integer_raw
        + (float)(fraction_raw & 0x0F) * 0.0625f;

    return 0;
}

int max30100_init(max30100_t *sensor, i2c_bus_t *bus)
{
    uint8_t status;
    int ret;

    if (!sensor || !bus || bus->fd < 0)
        return -EINVAL;

    memset(sensor, 0, sizeof(*sensor));

    sensor->bus = bus;
    sensor->address = MAX30100_I2C_ADDRESS;

    ret = max30100_read_u8(
        sensor, MAX30100_REG_INT_STATUS, &status);
    if (ret < 0)
        return ret;

    return 0;
}

int max30100_start(max30100_t *sensor)
{
    int ret;
    uint8_t mode;
    uint8_t status;

    if (!sensor || !sensor->bus)
        return -EINVAL;

    fprintf(stderr, "[MAX30100] Iniciando configuracao...\n");

    fprintf(stderr, "[MAX30100] Desabilitando interrupcoes...\n");
    ret = max30100_write_u8(
        sensor, MAX30100_REG_INT_ENABLE, 0x00);
    if (ret < 0)
        goto fail_int_enable;

    fprintf(stderr, "[MAX30100] Solicitando reset...\n");
    ret = max30100_write_u8(
        sensor, MAX30100_REG_MODE_CONFIG, MAX30100_MODE_RESET);
    if (ret < 0)
        goto fail_reset;

    /*
     * Wait for RESET to clear before accessing configuration registers.
     */
    for (unsigned int i = 0; i < 100; ++i)
    {
        ret = max30100_read_u8(
            sensor, MAX30100_REG_MODE_CONFIG, &mode);
        if (ret < 0)
            goto fail_reset_check;

        if ((mode & MAX30100_MODE_RESET) == 0)
            break;

        if (i == 99)
        {
            ret = -ETIMEDOUT;
            goto fail_reset_check;
        }

        const struct timespec delay = {
            .tv_sec = 0,
            .tv_nsec = MAX30100_TEMP_POLL_INTERVAL_NS
        };

        while (nanosleep(&delay, NULL) < 0)
        {
            if (errno != EINTR)
            {
                ret = -errno;
                goto fail_reset_check;
            }
        }
    }

    fprintf(stderr, "[MAX30100] Limpando FIFO...\n");
    ret = max30100_clear_fifo(sensor);
    if (ret < 0)
        goto fail_fifo;

    fprintf(stderr, "[MAX30100] Configurando SPO2_CONFIG...\n");
    ret = max30100_write_u8(
        sensor,
        MAX30100_REG_SPO2_CONFIG,
        MAX30100_SPO2_CONFIG_VALUE);
    if (ret < 0)
        goto fail_spo2;

    fprintf(stderr, "[MAX30100] Configurando LED_CONFIG...\n");
    ret = max30100_write_u8(
        sensor,
        MAX30100_REG_LED_CONFIG,
        MAX30100_LED_CONFIG_VALUE);
    if (ret < 0)
        goto fail_led;

    fprintf(stderr, "[MAX30100] Ativando modo SPO2...\n");
    ret = max30100_write_u8(
        sensor,
        MAX30100_REG_MODE_CONFIG,
        MAX30100_MODE_SPO2);
    if (ret < 0)
        goto fail_mode;

    ret = max30100_read_u8(
        sensor, MAX30100_REG_INT_STATUS, &status);
    if (ret < 0)
        goto fail_status;

    fprintf(stderr, "[MAX30100] Habilitando A_FULL...\n");
    ret = max30100_write_u8(
        sensor,
        MAX30100_REG_INT_ENABLE,
        MAX30100_INT_ENABLE_A_FULL);
    if (ret < 0)
        goto fail_int_enable_final;

    sensor->started = 1;

    fprintf(stderr, "[MAX30100] Inicializacao concluida.\n");
    return 0;

fail_int_enable:
    fprintf(stderr, "[MAX30100] Falha ao desabilitar interrupcoes: %d\n", ret);
    return ret;

fail_reset:
    fprintf(stderr, "[MAX30100] Falha ao solicitar reset: %d\n", ret);
    return ret;

fail_reset_check:
    fprintf(stderr, "[MAX30100] Falha aguardando reset: %d\n", ret);
    return ret;

fail_fifo:
    fprintf(stderr, "[MAX30100] Falha ao limpar FIFO: %d\n", ret);
    return ret;

fail_spo2:
    fprintf(stderr, "[MAX30100] Falha ao configurar SPO2_CONFIG: %d\n", ret);
    return ret;

fail_led:
    fprintf(stderr, "[MAX30100] Falha ao configurar LED_CONFIG: %d\n", ret);
    return ret;

fail_mode:
    fprintf(stderr, "[MAX30100] Falha ao ativar modo SPO2: %d\n", ret);
    return ret;

fail_status:
    fprintf(stderr, "[MAX30100] Falha ao ler INT_STATUS: %d\n", ret);
    return ret;

fail_int_enable_final:
    fprintf(stderr, "[MAX30100] Falha ao habilitar A_FULL: %d\n", ret);
    return ret;
}

int max30100_read_fifo(
    max30100_t *sensor,
    max30100_data_t *data)
{
    uint8_t status;
    int ret;

    if (!sensor || !sensor->bus || !data || !sensor->started)
        return -EINVAL;

    memset(data, 0, sizeof(*data));

    ret = max30100_read_u8(
        sensor, MAX30100_REG_INT_STATUS, &status);
    if (ret < 0)
        return ret;

    ret = max30100_drain_fifo(sensor, data);
    if (ret < 0)
        return ret;

    if (data->sample_count > 0)
    {
        ret = max30100_read_temperature(
            sensor, &data->temperature_c);

        if (ret == 0)
        {
            data->temperature_valid = 1;

            ret = max30100_drain_fifo(sensor, data);
            if (ret < 0)
                return ret;
        }
        else
        {
            data->temperature_valid = 0;
        }
    }

    return 0;
}

void max30100_deinit(max30100_t *sensor)
{
    if (sensor)
        memset(sensor, 0, sizeof(*sensor));
}
