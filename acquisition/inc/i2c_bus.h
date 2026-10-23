#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    int fd;
    int address;
    const char *device_path;
} i2c_bus_t;

int i2c_bus_open(i2c_bus_t *bus, const char *device_path);
int i2c_bus_select_address(i2c_bus_t *bus, uint8_t address);
int i2c_bus_read_reg(i2c_bus_t *bus, uint8_t reg, uint8_t *data, size_t len);
int i2c_bus_write_reg(i2c_bus_t *bus, uint8_t reg, uint8_t value);
void i2c_bus_close(i2c_bus_t *bus);

#endif