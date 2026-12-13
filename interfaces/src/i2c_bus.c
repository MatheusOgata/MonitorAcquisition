#define _POSIX_C_SOURCE 200809L

#include "i2c_bus.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <stdint.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <unistd.h>

#define I2C_BUS_MAX_ADDRESS       0x7FU
#define I2C_BUS_MAX_MESSAGE_SIZE  8192U

/**
 * @brief Validates a bus handle and a 7-bit device address.
 *
 * @param[in] bus     Bus handle to check.
 * @param[in] address 7-bit device address to check.
 *
 * @retval 0       The handle is open and the address is valid.
 * @retval -EINVAL The handle is NULL/closed or the address exceeds 0x7F.
 */
static int
i2cBusValidate (
    const i2c_bus_t *bus,
    uint8_t address
    )
{
    if (bus == NULL || bus->fd < 0)
        return -EINVAL;

    if (address > I2C_BUS_MAX_ADDRESS)
        return -EINVAL;

    return 0;
}

/**
 * @brief Opens an I2C device node for read/write access.
 *
 * @param[out] bus        Bus handle to initialise.
 * @param[in]  devicePath Device node path (e.g. an i2c-dev node).
 *
 * @retval 0       Success.
 * @retval -EINVAL A pointer argument is NULL.
 * @retval <0      Negative errno reported by open().
 *
 * @note @p devicePath is stored, not copied, so it must outlive the handle.
 */
int
i2cBusOpen (
    i2c_bus_t *bus,
    const char *devicePath
    )
{
    if (bus == NULL || devicePath == NULL)
        return -EINVAL;

    bus->fd = -1;
    bus->devicePath = NULL;

    int fd = open(devicePath, O_RDWR | O_CLOEXEC);
    if (fd < 0)
        return -errno;

    bus->fd = fd;
    bus->devicePath = devicePath;

    return 0;
}

/**
 * @brief Reads a block of registers using a write-then-read transaction.
 *
 * @param[in]  bus     Open bus handle.
 * @param[in]  address 7-bit device address.
 * @param[in]  reg     First register to read.
 * @param[out] data    Destination buffer.
 * @param[in]  len     Number of bytes to read (1..8192).
 *
 * @retval 0       Success.
 * @retval -EINVAL Invalid handle, address, buffer or length.
 * @retval -EIO    The kernel did not complete both messages.
 * @retval <0      Negative errno reported by ioctl().
 */
int
i2cBusReadReg (
    i2c_bus_t *bus,
    uint8_t address,
    uint8_t reg,
    uint8_t *data,
    size_t len
    )
{
    int ret = i2cBusValidate(bus, address);
    if (ret < 0)
        return ret;

    if (data == NULL ||
        len == 0 ||
        len > I2C_BUS_MAX_MESSAGE_SIZE ||
        len > UINT16_MAX)
        return -EINVAL;

    struct i2c_msg msgs[2] = {
        {
            .addr = address,
            .flags = 0,
            .len = 1,
            .buf = &reg
        },
        {
            .addr = address,
            .flags = I2C_M_RD,
            .len = (uint16_t)len,
            .buf = data
        }
    };

    struct i2c_rdwr_ioctl_data txn = {
        .msgs = msgs,
        .nmsgs = 2
    };

    int result = ioctl(bus->fd, I2C_RDWR, &txn);

    if (result < 0)
        return -errno;

    if (result != 2)
        return -EIO;

    return 0;
}

/**
 * @brief Writes a single byte to a device register.
 *
 * @param[in] bus     Open bus handle.
 * @param[in] address 7-bit device address.
 * @param[in] reg     Register to write.
 * @param[in] value   Value to write.
 *
 * @return Same as i2cBusWriteRegBuf().
 */
int
i2cBusWriteReg (
    i2c_bus_t *bus,
    uint8_t address,
    uint8_t reg,
    uint8_t value
    )
{
    return i2cBusWriteRegBuf(
        bus, address, reg, &value, 1);
}

/**
 * @brief Writes a block of bytes starting at a device register.
 *
 * @param[in] bus     Open bus handle.
 * @param[in] address 7-bit device address.
 * @param[in] reg     First register to write.
 * @param[in] data    Bytes to write (may be NULL only when @p len is 0).
 * @param[in] len     Number of bytes in @p data.
 *
 * @retval 0       Success.
 * @retval -EINVAL Invalid handle, address, buffer or length.
 * @retval -ENOMEM The temporary transfer buffer could not be allocated.
 * @retval -EIO    The kernel did not complete the message.
 * @retval <0      Negative errno reported by ioctl().
 *
 * @note The register byte and the payload are sent in one I2C message.
 */
int
i2cBusWriteRegBuf (
    i2c_bus_t *bus,
    uint8_t address,
    uint8_t reg,
    const uint8_t *data,
    size_t len
    )
{
    int ret = i2cBusValidate(bus, address);
    if (ret < 0)
        return ret;

    if (data == NULL && len != 0)
        return -EINVAL;

    if (len >= I2C_BUS_MAX_MESSAGE_SIZE ||
        len + 1U > UINT16_MAX)
        return -EINVAL;

    size_t totalLen = len + 1U;
    uint8_t *buffer = malloc(totalLen);

    if (buffer == NULL)
        return -ENOMEM;

    buffer[0] = reg;

    for (size_t i = 0; i < len; ++i)
        buffer[i + 1U] = data[i];

    struct i2c_msg msg = {
        .addr = address,
        .flags = 0,
        .len = (uint16_t)totalLen,
        .buf = buffer
    };

    struct i2c_rdwr_ioctl_data txn = {
        .msgs = &msg,
        .nmsgs = 1
    };

    int result = ioctl(bus->fd, I2C_RDWR, &txn);
    int savedErrno = errno;

    free(buffer);

    if (result < 0)
        return -savedErrno;

    if (result != 1)
        return -EIO;

    return 0;
}

/**
 * @brief Closes the bus handle.
 *
 * @param[in,out] bus Bus handle; may be NULL. It is left in the closed state.
 */
void
i2cBusClose (
    i2c_bus_t *bus
    )
{
    if (bus == NULL)
        return;

    if (bus->fd >= 0)
        (void)close(bus->fd);

    bus->fd = -1;
    bus->devicePath = NULL;
}
