#include "acquisition_handler.h"
#include "i2c_bus.h"
#include "gpio_events.h"
#include "max30100.h"
#include "ads1115.h"
#include "signal_processing.h"

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>

#define ACQUISITION_EVENT_BUFFER_SIZE 32U


static volatile sig_atomic_t g_running = 1;
static void stop_handler(int signo) { (void)signo; g_running = 0; }

int acquisition_handler_run(void)
{
    int ret = 0;
    i2c_bus_t bus = { .fd = -1, .device_path = NULL };
    gpio_events_t gpio = {0};
    max30100_t max = {0};
    ads1115_ecg_t ads = {0};
    int max_initialized = 0, ads_initialized = 0, gpio_initialized = 0;
    gpio_event_t event_buffer[ACQUISITION_EVENT_BUFFER_SIZE];

    signal(SIGINT, stop_handler);
    signal(SIGTERM, stop_handler);

    ret = i2c_bus_open(&bus, "/dev/i2c-5");
    if (ret < 0) { fprintf(stderr, "I2C open failed: %s\n", strerror(-ret)); goto cleanup; }

    const unsigned int gpio_offsets[] = {16, 20};

    ret = gpio_events_init(
        &gpio,
        "/dev/gpiochip0",
        gpio_offsets,
        sizeof(gpio_offsets) / sizeof(gpio_offsets[0]),
        "monitor-acquisition");

    if (ret < 0) {
        fprintf(stderr, "GPIO event init failed: %s\n",
                strerror(-ret));
        goto cleanup;
    }

    gpio_initialized = 1;

    ret = max30100_init(&max, &bus);
    if (ret < 0) { fprintf(stderr, "MAX30100 init not implemented/failed: %s\n", strerror(-ret)); goto cleanup; }
    max_initialized = 1;

    ret = ads1115_ecg_init(&ads, &bus);
    if (ret < 0) { fprintf(stderr, "ADS1115 init not implemented/failed: %s\n", strerror(-ret)); goto cleanup; }
    ads_initialized = 1;

    ret = max30100_start(&max);
    if (ret < 0) { fprintf(stderr, "MAX30100 start failed: %s\n", strerror(-ret)); goto cleanup; }
    ret = ads1115_ecg_start(&ads);
    if (ret < 0) { fprintf(stderr, "ADS1115 start failed: %s\n", strerror(-ret)); goto cleanup; }

    signal_processing_init();

    while (g_running) {
        ret = gpio_events_wait(
            &gpio, -1,
            event_buffer,
            ACQUISITION_EVENT_BUFFER_SIZE);

        if (ret == -EINTR)
            continue;

        if (ret < 0) {
            fprintf(stderr, "GPIO wait failed: %s\n",
                    strerror(-ret));
            break;
        }

        if (ret == 0)
            continue;

        /*
         * Process every event returned by the GPIO abstraction.
         * The meaning of each line index is defined here, not in gpio_events.c.
         */
        for (int i = 0; i < ret; ++i) {
            const gpio_event_t *event = &event_buffer[i];

            if (event->line_index == 0U) {
                max30100_data_t data;
                memset(&data, 0, sizeof(data));

                int sensor_ret = max30100_read_fifo(&max, &data);

                if (sensor_ret < 0) {
                    fprintf(stderr, "MAX30100 FIFO read failed: %s\n",
                            strerror(-sensor_ret));
                } else {
                    signal_processing_process_ppg(&data);
                }
            } else if (event->line_index == 1U) {
                ecg_sample_t sample;

                int sensor_ret =
                    ads1115_ecg_read_conversion(&ads, &sample);

                if (sensor_ret < 0) {
                    fprintf(stderr, "ADS1115 read failed: %s\n",
                            strerror(-sensor_ret));
                } else {
                    signal_processing_process_ecg(&sample);
                }
            }
        }
    }

    signal_processing_deinit();

cleanup:
    if (ads_initialized) ads1115_ecg_deinit(&ads);
    if (max_initialized) max30100_deinit(&max);
    if (gpio_initialized) gpio_events_close(&gpio);
    i2c_bus_close(&bus);
    return ret < 0 ? 1 : 0;
}