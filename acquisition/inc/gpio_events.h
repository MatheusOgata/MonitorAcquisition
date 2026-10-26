#ifndef GPIO_EVENTS_H
#define GPIO_EVENTS_H

#include <poll.h>
#include <gpiod.h>

typedef struct {
    struct gpiod_chip *chip;
    struct gpiod_line_request *max_request;
    struct gpiod_line_request *ads_request;
    int max_event_fd;
    int ads_event_fd;
    int prefer_ads_next;
    struct pollfd poll_fds[2];
} gpio_events_t;

enum gpio_sensor_event {
    GPIO_SENSOR_NONE = 0,
    GPIO_SENSOR_MAX30100,
    GPIO_SENSOR_ADS1115
};

int gpio_events_init(gpio_events_t *events, const char *chip_path,
                     unsigned int max_line_offset, unsigned int ads_line_offset);
int gpio_events_wait(gpio_events_t *events, int timeout_ms,
                     enum gpio_sensor_event *which);
void gpio_events_close(gpio_events_t *events);

#endif