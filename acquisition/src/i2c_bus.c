#include "i2c_bus.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <stdint.h>
#include <sys/ioctl.h>
#include <unistd.h>

int i2c_bus_open(i2c_bus_t *bus, const char *device_path)
{
    if (!bus || !device_path) return -EINVAL;
    bus->fd = open(device_path, O_RDWR | O_CLOEXEC);
    if (bus->fd < 0) return -errno;
    bus->address = -1;
    bus->device_path = device_path;
    return 0;
}

int i2c_bus_select_address(i2c_bus_t *bus, uint8_t address)
{
    if (!bus || bus->fd < 0) return -EINVAL;
    if (ioctl(bus->fd, I2C_SLAVE, address) < 0) return -errno;
    bus->address = address;
    return 0;
}

/* Uses a combined I2C transaction: write register pointer, then repeated-start read. */
int i2c_bus_read_reg(i2c_bus_t *bus, uint8_t reg, uint8_t *data, size_t len)
{
    if (!bus || bus->fd < 0 || bus->address < 0 || !data || len == 0) return -EINVAL;
    struct i2c_msg msgs[2] = {
        { .addr = (uint16_t)bus->address, .flags = 0, .len = 1, .buf = &reg },
        { .addr = (uint16_t)bus->address, .flags = I2C_M_RD, .len = (uint16_t)len, .buf = data }
    };
    struct i2c_rdwr_ioctl_data txn = { .msgs = msgs, .nmsgs = 2 };
    if (ioctl(bus->fd, I2C_RDWR, &txn) < 0) return -errno;
    return 0;
}

int i2c_bus_write_reg(i2c_bus_t *bus, uint8_t reg, uint8_t value)
{
    if (!bus || bus->fd < 0 || bus->address < 0) return -EINVAL;
    uint8_t buf[2] = { reg, value };
    if (write(bus->fd, buf, sizeof(buf)) != (ssize_t)sizeof(buf)) return (errno ? -errno : -EIO);
    return 0;
}

void i2c_bus_close(i2c_bus_t *bus)
{
    if (bus && bus->fd >= 0) {
        close(bus->fd);
        bus->fd = -1;
        bus->address = -1;
    }
}