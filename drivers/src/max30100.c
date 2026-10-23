#include "max30100.h"
#include <errno.h>
#include <string.h>

/*
 * TODO: Implement from the exact MAX30100 datasheet:
 * - reset and wait for reset to clear
 * - clear FIFO pointers/counter
 * - configure SpO2 mode, sample rate, pulse width, LED currents
 * - enable only SPO2_RDY interrupt (per project decision)
 * - read/clear interrupt status correctly
 * - read available FIFO samples (4 bytes per SpO2 sample)
 * Do not assume one GPIO event == one FIFO sample.
 */
int max30100_init(max30100_t *sensor, i2c_bus_t *bus)
{
    if (!sensor || !bus || bus->fd < 0) return -EINVAL;
    memset(sensor, 0, sizeof(*sensor));
    sensor->bus = bus;
    int ret = i2c_bus_select_address(bus, MAX30100_I2C_ADDRESS);
    if (ret < 0) return ret;
    return -ENOSYS; /* Deliberately not pretending sensor configuration is implemented. */
}

int max30100_start(max30100_t *sensor)
{
    if (!sensor || !sensor->bus) return -EINVAL;
    return -ENOSYS;
}

int max30100_read_fifo(max30100_t *sensor, max30100_data_t *data)
{
    if (!sensor || !data || !sensor->bus) return -EINVAL;
    data->sample_count = 0;
    return -ENOSYS;
}

void max30100_deinit(max30100_t *sensor)
{
    if (sensor) memset(sensor, 0, sizeof(*sensor));
}