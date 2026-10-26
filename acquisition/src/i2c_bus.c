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

static int i2c_bus_validate(
    const i2c_bus_t *bus,
    uint8_t address)
{
    if (bus == NULL || bus->fd < 0)
        return -EINVAL;

    if (address > I2C_BUS_MAX_ADDRESS)
        return -EINVAL;

    return 0;
}

int i2c_bus_open(i2c_bus_t *bus, const char *device_path)
{
    if (bus == NULL || device_path == NULL)
        return -EINVAL;

    bus->fd = -1;
    bus->device_path = NULL;

    int fd = open(device_path, O_RDWR | O_CLOEXEC);
    if (fd < 0)
        return -errno;

    bus->fd = fd;
    bus->device_path = device_path;

    return 0;
}

int i2c_bus_read_reg(
    i2c_bus_t *bus,
    uint8_t address,
    uint8_t reg,
    uint8_t *data,
    size_t len)
{
    int ret = i2c_bus_validate(bus, address);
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

int i2c_bus_write_reg(
    i2c_bus_t *bus,
    uint8_t address,
    uint8_t reg,
    uint8_t value)
{
    return i2c_bus_write_reg_buf(
        bus, address, reg, &value, 1);
}

int i2c_bus_write_reg_buf(
    i2c_bus_t *bus,
    uint8_t address,
    uint8_t reg,
    const uint8_t *data,
    size_t len)
{
    int ret = i2c_bus_validate(bus, address);
    if (ret < 0)
        return ret;

    if (data == NULL && len != 0)
        return -EINVAL;

    if (len >= I2C_BUS_MAX_MESSAGE_SIZE ||
        len + 1U > UINT16_MAX)
        return -EINVAL;

    size_t total_len = len + 1U;
    uint8_t *buffer = malloc(total_len);

    if (buffer == NULL)
        return -ENOMEM;

    buffer[0] = reg;

    for (size_t i = 0; i < len; ++i)
        buffer[i + 1U] = data[i];

    struct i2c_msg msg = {
        .addr = address,
        .flags = 0,
        .len = (uint16_t)total_len,
        .buf = buffer
    };

    struct i2c_rdwr_ioctl_data txn = {
        .msgs = &msg,
        .nmsgs = 1
    };

    int result = ioctl(bus->fd, I2C_RDWR, &txn);
    int saved_errno = errno;

    free(buffer);

    if (result < 0)
        return -saved_errno;

    if (result != 1)
        return -EIO;

    return 0;
}

void i2c_bus_close(i2c_bus_t *bus)
{
    if (bus == NULL)
        return;

    if (bus->fd >= 0)
        (void)close(bus->fd);

    bus->fd = -1;
    bus->device_path = NULL;
}
