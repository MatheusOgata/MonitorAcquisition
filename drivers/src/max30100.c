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

/* Interrupt enable: A_FULL only (bit 7). */
#define MAX30100_INT_ENABLE_A_FULL    0x80

/* MODE_CONFIG */
#define MAX30100_MODE_SPO2            0x03
#define MAX30100_MODE_RESET           0x40

/*
 * SPO2_CONFIG value (SPO2_HI_RES_EN + SPO2_SR + LED_PW) is derived from
 * PPG_SAMPLE_RATE_SPS in max30100.h, which is the single source of
 * truth for the configured PPG sample rate shared with
 * processing/src/ppg_processing.c.
 */
#define MAX30100_RESET_POLL_INTERVAL_NS 1000000L
#define MAX30100_RESET_POLL_COUNT     100U

/* RED and IR LED current: 30.6 mA each. */
#define MAX30100_LED_CONFIG_VALUE     0x33

/**
 * @brief Reads one register of the sensor.
 *
 * @param[in]  sensor Driver state.
 * @param[in]  reg    Register address.
 * @param[out] value  Receives the register value.
 *
 * @return 0 on success, negative errno on failure (see i2cBusReadReg()).
 */
static int
max30100ReadU8 (
    max30100_t *sensor,
    uint8_t reg,
    uint8_t *value
    )
{
    return i2cBusReadReg(
        sensor->bus,
        sensor->address,
        reg,
        value,
        1);
}

/**
 * @brief Writes one register of the sensor.
 *
 * @param[in] sensor Driver state.
 * @param[in] reg    Register address.
 * @param[in] value  Value to write.
 *
 * @return 0 on success, negative errno on failure (see i2cBusWriteReg()).
 */
static int
max30100WriteU8 (
    max30100_t *sensor,
    uint8_t reg,
    uint8_t value
    )
{
    return i2cBusWriteReg(
        sensor->bus,
        sensor->address,
        reg,
        value);
}

/**
 * @brief Resets the FIFO write pointer, overflow counter and read pointer.
 *
 * @param[in] sensor Driver state.
 *
 * @return 0 on success, negative errno on the first failing write.
 */
static int
max30100ClearFifo (
    max30100_t *sensor
    )
{
    int ret;

    ret = max30100WriteU8(sensor, MAX30100_REG_FIFO_WR_PTR, 0);
    if (ret < 0)
        return ret;

    ret = max30100WriteU8(sensor, MAX30100_REG_OVF_COUNTER, 0);
    if (ret < 0)
        return ret;

    return max30100WriteU8(
        sensor, MAX30100_REG_FIFO_RD_PTR, 0);
}

/**
 * @brief Reads the FIFO write/read pointers (and the overflow counter when
 *        INSTRUMENTATION_ENABLED is set).
 *
 * @param[in]  sensor          Driver state.
 * @param[out] writePtr        FIFO write pointer.
 * @param[out] readPtr         FIFO read pointer.
 * @param[out] overflowCounter OVF_COUNTER value (only with INSTRUMENTATION_ENABLED).
 *
 * @return 0 on success, negative errno on the first failing read.
 */
static int
max30100ReadFifoPointers (
    max30100_t *sensor,
    uint8_t *writePtr,
    uint8_t *readPtr
#if INSTRUMENTATION_ENABLED
    , uint8_t *overflowCounter
#endif
    )
{
    int ret;

    ret = max30100ReadU8(
        sensor, MAX30100_REG_FIFO_WR_PTR, writePtr);
    if (ret < 0)
        return ret;

    ret = max30100ReadU8(
        sensor, MAX30100_REG_FIFO_RD_PTR, readPtr);
    if (ret < 0)
        return ret;

#if INSTRUMENTATION_ENABLED
    return max30100ReadU8(
        sensor, MAX30100_REG_OVF_COUNTER, overflowCounter);
#else
    return 0;
#endif
}

/**
 * @brief Computes how many samples are waiting in the 16-entry FIFO.
 *
 * @param[in] writePtr FIFO write pointer.
 * @param[in] readPtr  FIFO read pointer.
 *
 * @return Number of unread samples (pointer difference modulo 16).
 */
static size_t
max30100FifoCount (
    uint8_t writePtr,
    uint8_t readPtr
    )
{
    return (size_t)((writePtr - readPtr) & 0x0F);
}

/**
 * @brief Reads one IR/RED sample from the FIFO data register.
 *
 * @param[in]  sensor Driver state.
 * @param[out] sample Receives the right-justified IR and RED values.
 *
 * @return 0 on success, negative errno on failure.
 *
 * @note FIFO data is left-justified; MAX30100_FIFO_SAMPLE_SHIFT recovers the
 *       right-justified value for the configured ADC resolution.
 */
static int
max30100ReadFifoSample (
    max30100_t *sensor,
    max30100_sample_t *sample
    )
{
    uint8_t bytes[4];

    int ret = i2cBusReadReg(
        sensor->bus,
        sensor->address,
        MAX30100_REG_FIFO_DATA,
        bytes,
        sizeof(bytes));

    if (ret < 0)
        return ret;

    /*
     * FIFO data is left-justified; MAX30100_FIFO_SAMPLE_SHIFT (derived
     * from the configured LED_PW/ADC resolution in max30100.h) recovers
     * the right-justified sample value for whatever PPG_SAMPLE_RATE_SPS
     * is selected.
     */
    sample->ir = (uint16_t)(
        (((uint16_t)bytes[0] << 8) | bytes[1]) >> MAX30100_FIFO_SAMPLE_SHIFT);

    sample->red = (uint16_t)(
        (((uint16_t)bytes[2] << 8) | bytes[3]) >> MAX30100_FIFO_SAMPLE_SHIFT);

    return 0;
}

/**
 * @brief Reads every available FIFO sample into @p data.
 *
 * @param[in]     sensor Driver state.
 * @param[in,out] data   Receives the samples; sampleCount is incremented.
 *
 * @return 0 on success, negative errno on failure.
 *
 * @note With INSTRUMENTATION_ENABLED a FIFO overflow is reported on stderr
 *       and stored in data->fifoOverflowCounter.
 * @note At most MAX30100_FIFO_CAPACITY samples are stored in total.
 */
static int
max30100DrainFifo (
    max30100_t *sensor,
    max30100_data_t *data
    )
{
    uint8_t writePtr;
    uint8_t readPtr;
    size_t available;
    int ret;
#if INSTRUMENTATION_ENABLED
    uint8_t overflowCounter = 0;

    ret = max30100ReadFifoPointers(
        sensor, &writePtr, &readPtr, &overflowCounter);
    if (ret < 0)
        return ret;

    data->fifoOverflowCounter = overflowCounter;
    if (overflowCounter != 0)
        fprintf(stderr,
                "[MAX30100][INSTRUMENTATION] FIFO overflow detected: "
                "%u sample(s) lost\n",
                (unsigned)overflowCounter);
#else
    ret = max30100ReadFifoPointers(
        sensor, &writePtr, &readPtr);
    if (ret < 0)
        return ret;
#endif

    available = max30100FifoCount(writePtr, readPtr);

    if (available > MAX30100_FIFO_CAPACITY)
        available = MAX30100_FIFO_CAPACITY;

    if (data->sampleCount >= MAX30100_FIFO_CAPACITY)
        return 0;

    size_t remaining =
        MAX30100_FIFO_CAPACITY - data->sampleCount;

    if (available > remaining)
        available = remaining;

    for (size_t i = 0; i < available; ++i) {
        ret = max30100ReadFifoSample(
            sensor, &data->samples[data->sampleCount]);

        if (ret < 0)
            return ret;

        ++data->sampleCount;
    }

    return 0;
}

/**
 * @brief Binds the driver to an open I2C bus and probes the chip.
 *
 * @param[out] sensor  Driver state to initialise.
 * @param[in]  bus     Open I2C bus shared with other devices.
 * @param[in]  address 7-bit I2C address of the device.
 *
 * @retval 0       Success (INT_STATUS could be read).
 * @retval -EINVAL A pointer is NULL or the bus is closed.
 * @retval <0      Negative errno from the probe read.
 *
 * @note Reading INT_STATUS also clears its flags (read-to-clear).
 */
int
max30100Init (
    max30100_t *sensor,
    i2c_bus_t *bus,
    uint8_t address
    )
{
    uint8_t status;
    int ret;

    if (!sensor || !bus || bus->fd < 0)
        return -EINVAL;

    memset(sensor, 0, sizeof(*sensor));

    sensor->bus = bus;
    sensor->address = address;

    ret = max30100ReadU8(
        sensor, MAX30100_REG_INT_STATUS, &status);
    if (ret < 0)
        return ret;

    return 0;
}

/**
 * @brief Logs a start-up failure on stderr and passes the result through.
 *
 * @param[in] message Description of the step that failed.
 * @param[in] ret     Result of the step (0 or negative errno).
 *
 * @return @p ret, unchanged.
 */
static int
reportFailure (
    const char *message,
    int ret
    )
{
    if (ret < 0)
        fprintf(stderr, "[MAX30100] %s: %d\n", message, ret);
    return ret;
}

/**
 * @brief Waits for the RESET bit of MODE_CONFIG to clear.
 *
 * @param[in] sensor Driver state.
 *
 * @retval 0          RESET cleared.
 * @retval -ETIMEDOUT RESET still set after MAX30100_RESET_POLL_COUNT polls.
 * @retval <0         Negative errno from the I2C read or from nanosleep().
 *
 * @note Polls every MAX30100_RESET_POLL_INTERVAL_NS; there is no wait after
 *       the last poll.
 */
static int
waitResetCleared (
    max30100_t *sensor
    )
{
    const struct timespec delay = {
        .tv_sec = 0,
        .tv_nsec = MAX30100_RESET_POLL_INTERVAL_NS
    };
    uint8_t mode;
    int ret;

    for (unsigned int i = 0; i < MAX30100_RESET_POLL_COUNT; ++i) {
        ret = max30100ReadU8(
            sensor, MAX30100_REG_MODE_CONFIG, &mode);
        if (ret < 0)
            return ret;

        if ((mode & MAX30100_MODE_RESET) == 0)
            return 0;

        if (i == MAX30100_RESET_POLL_COUNT - 1)
            break;

        while (nanosleep(&delay, NULL) < 0) {
            if (errno != EINTR)
                return -errno;
        }
    }

    return -ETIMEDOUT;
}

/**
 * @brief Resets the sensor and configures it for SpO2 sampling.
 *
 * Sequence: disable interrupts, reset (polled until the bit clears), clear
 * FIFO, write SPO2_CONFIG and LED_CONFIG, enter SpO2 mode, clear INT_STATUS
 * and enable the A_FULL interrupt.
 *
 * @param[in,out] sensor Initialised driver state.
 *
 * @retval 0          Success; the sensor is started.
 * @retval -EINVAL    The driver was not initialised.
 * @retval -ETIMEDOUT The reset bit did not clear within 100 polls (1 ms each).
 * @retval <0         Negative errno from the failing I2C access.
 *
 * @note Progress and failures are logged on stderr.
 */
int
max30100Start (
    max30100_t *sensor
    )
{
    int ret;
    uint8_t status;

    if (!sensor || !sensor->bus)
        return -EINVAL;

    fprintf(stderr, "[MAX30100] Starting configuration...\n");

    fprintf(stderr, "[MAX30100] Disabling interrupts...\n");
    ret = reportFailure(
        "Failed to disable interrupts",
        max30100WriteU8(sensor, MAX30100_REG_INT_ENABLE, 0x00));
    if (ret < 0)
        return ret;

    fprintf(stderr, "[MAX30100] Requesting reset...\n");
    ret = reportFailure(
        "Failed to request reset",
        max30100WriteU8(sensor, MAX30100_REG_MODE_CONFIG, MAX30100_MODE_RESET));
    if (ret < 0)
        return ret;

    ret = reportFailure("Failed while waiting for reset", waitResetCleared(sensor));
    if (ret < 0)
        return ret;

    fprintf(stderr, "[MAX30100] Clearing FIFO...\n");
    ret = reportFailure("Failed to clear FIFO", max30100ClearFifo(sensor));
    if (ret < 0)
        return ret;

    fprintf(stderr, "[MAX30100] Configuring SPO2_CONFIG...\n");
    ret = reportFailure(
        "Failed to configure SPO2_CONFIG",
        max30100WriteU8(sensor, MAX30100_REG_SPO2_CONFIG, MAX30100_SPO2_CONFIG_VALUE));
    if (ret < 0)
        return ret;

    fprintf(stderr, "[MAX30100] Configuring LED_CONFIG...\n");
    ret = reportFailure(
        "Failed to configure LED_CONFIG",
        max30100WriteU8(sensor, MAX30100_REG_LED_CONFIG, MAX30100_LED_CONFIG_VALUE));
    if (ret < 0)
        return ret;

    fprintf(stderr, "[MAX30100] Enabling SPO2 mode...\n");
    ret = reportFailure(
        "Failed to enable SPO2 mode",
        max30100WriteU8(sensor, MAX30100_REG_MODE_CONFIG, MAX30100_MODE_SPO2));
    if (ret < 0)
        return ret;

    ret = reportFailure(
        "Failed to read INT_STATUS",
        max30100ReadU8(sensor, MAX30100_REG_INT_STATUS, &status));
    if (ret < 0)
        return ret;

    fprintf(stderr, "[MAX30100] Enabling A_FULL...\n");
    ret = reportFailure(
        "Failed to enable A_FULL",
        max30100WriteU8(sensor, MAX30100_REG_INT_ENABLE, MAX30100_INT_ENABLE_A_FULL));
    if (ret < 0)
        return ret;

    sensor->started = 1;

    fprintf(stderr, "[MAX30100] Initialisation complete.\n");
    return 0;
}

/**
 * @brief Reads all samples currently stored in the FIFO.
 *
 * @param[in]  sensor Started driver state.
 * @param[out] data   Receives the samples; cleared before reading.
 *
 * @retval 0       Success (sampleCount may be 0).
 * @retval -EINVAL A pointer is NULL or the sensor is not started.
 * @retval <0      Negative errno from the failing I2C access.
 *
 * @note INT_STATUS is read first because it is read-to-clear; this clears
 *       the interrupt flags.
 */
int
max30100ReadFifo (
    max30100_t *sensor,
    max30100_data_t *data
    )
{
    uint8_t status;
    int ret;

    if (!sensor || !sensor->bus || !data || !sensor->started)
        return -EINVAL;

    memset(data, 0, sizeof(*data));

    /* INT_STATUS is read-to-clear; reading it also clears the flags. */
    ret = max30100ReadU8(
        sensor, MAX30100_REG_INT_STATUS, &status);
    if (ret < 0)
        return ret;

    return max30100DrainFifo(sensor, data);
}

/**
 * @brief Clears the driver state. Does not close the shared I2C bus.
 *
 * @param[in,out] sensor Driver state; may be NULL.
 */
void
max30100Deinit (
    max30100_t *sensor
    )
{
    if (sensor)
        memset(sensor, 0, sizeof(*sensor));
}
