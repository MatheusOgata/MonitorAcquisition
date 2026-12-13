#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stddef.h>
#include <stdint.h>

/**
 * @brief I2C bus handle.
 */
typedef struct {
    int fd;                     /**< Open file descriptor, -1 when closed. */
    const char *devicePath;     /**< Device node used to open the bus. */
    } i2c_bus_t;

/** @brief Opens the I2C device node. */
int
i2cBusOpen (
    i2c_bus_t *bus,
    const char *devicePath
    );

/** @brief Reads @p len bytes starting at register @p reg of device @p address. */
int
i2cBusReadReg (
    i2c_bus_t *bus,
    uint8_t address,
    uint8_t reg,
    uint8_t *data,
    size_t len
    );

/** @brief Writes a single byte to register @p reg of device @p address. */
int
i2cBusWriteReg (
    i2c_bus_t *bus,
    uint8_t address,
    uint8_t reg,
    uint8_t value
    );

/** @brief Writes @p len bytes starting at register @p reg of device @p address. */
int
i2cBusWriteRegBuf (
    i2c_bus_t *bus,
    uint8_t address,
    uint8_t reg,
    const uint8_t *data,
    size_t len
    );

/** @brief Closes the I2C device node. */
void
i2cBusClose (
    i2c_bus_t *bus
    );

#endif
