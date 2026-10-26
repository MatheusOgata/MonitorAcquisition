#ifndef MAX30100_H
#define MAX30100_H

#include "i2c_bus.h"
#include <stddef.h>
#include <stdint.h>

#define MAX30100_I2C_ADDRESS 0x57
#define MAX30100_FIFO_CAPACITY 16

typedef struct {
    uint16_t ir;
    uint16_t red;
} max30100_sample_t;

typedef struct {
    max30100_sample_t samples[MAX30100_FIFO_CAPACITY];
    size_t sample_count;
    float temperature_c;
    int temperature_valid;
} max30100_data_t;

typedef struct {
    i2c_bus_t *bus;
    uint8_t address;
    int started;
} max30100_t;

int max30100_init(max30100_t *sensor, i2c_bus_t *bus);
int max30100_start(max30100_t *sensor);
int max30100_read_fifo(max30100_t *sensor, max30100_data_t *data);
void max30100_deinit(max30100_t *sensor);

#endif