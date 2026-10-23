#include "ads1115.h"
#include <errno.h>
#include <string.h>

/*
 * TODO: Implement ADS1115 config:
 * - choose AIN0 single-ended (AD8232 OUT -> AIN0)
 * - select PGA range compatible with expected OUT voltage and VDD
 * - select data rate
 * - configure continuous conversion mode
 * - configure ALERT/RDY as conversion-ready output (COMP_MODE/COMP_POL/
 *   COMP_LAT/COMP_QUE and MSB of Lo_thresh as described by TI datasheet)
 * - read conversion register and convert raw code using selected FSR/LSB.
 *
 * ADS1115 does not have a sample FIFO. If conversions happen faster than
 * software reads them, older conversion results can be overwritten.
 */
int ads1115_ecg_init(ads1115_ecg_t *adc, i2c_bus_t *bus)
{
    if (!adc || !bus || bus->fd < 0) return -EINVAL;
    memset(adc, 0, sizeof(*adc));
    adc->bus = bus;
    int ret = i2c_bus_select_address(bus, ADS1115_I2C_ADDRESS);
    if (ret < 0) return ret;
    return -ENOSYS;
}

int ads1115_ecg_start(ads1115_ecg_t *adc)
{
    if (!adc || !adc->bus) return -EINVAL;
    return -ENOSYS;
}

int ads1115_ecg_read_conversion(ads1115_ecg_t *adc, ecg_sample_t *sample)
{
    if (!adc || !sample || !adc->bus) return -EINVAL;
    return -ENOSYS;
}

void ads1115_ecg_deinit(ads1115_ecg_t *adc)
{
    if (adc) memset(adc, 0, sizeof(*adc));
}