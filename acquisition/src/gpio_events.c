#include "gpio_events.h"

#include <errno.h>
#include <string.h>
#include <unistd.h>

static int request_falling_edge(struct gpiod_chip *chip, unsigned int offset,
                                const char *consumer,
                                struct gpiod_line_request **out)
{
    struct gpiod_line_settings *settings = gpiod_line_settings_new();
    struct gpiod_line_config *line_config = gpiod_line_config_new();
    struct gpiod_request_config *req_config = gpiod_request_config_new();
    if (!settings || !line_config || !req_config) {
        gpiod_line_settings_free(settings);
        gpiod_line_config_free(line_config);
        gpiod_request_config_free(req_config);
        return -ENOMEM;
    }

    int ret = gpiod_line_settings_set_direction(settings, GPIOD_LINE_DIRECTION_INPUT);
    if (ret == 0) ret = gpiod_line_settings_set_edge_detection(settings, GPIOD_LINE_EDGE_FALLING);
    /* Leave bias as-is: the board/module should provide the appropriate electrical pull-up. */
    if (ret == 0) ret = gpiod_line_config_add_line_settings(line_config, &offset, 1, settings);
    if (ret == 0) {
        gpiod_request_config_set_consumer(req_config, consumer);
        *out = gpiod_chip_request_lines(chip, req_config, line_config);
        if (!*out) ret = -errno;
    }

    gpiod_line_settings_free(settings);
    gpiod_line_config_free(line_config);
    gpiod_request_config_free(req_config);
    return ret;
}

int gpio_events_init(gpio_events_t *events, const char *chip_path,
                     unsigned int max_line_offset, unsigned int ads_line_offset)
{
    if (!events || !chip_path) return -EINVAL;
    memset(events, 0, sizeof(*events));
    events->max_event_fd = -1;
    events->ads_event_fd = -1;

    events->chip = gpiod_chip_open(chip_path);
    if (!events->chip) return -errno;

    int ret = request_falling_edge(events->chip, max_line_offset,
                                   "max30100-int", &events->max_request);
    if (ret < 0) goto fail;

    ret = request_falling_edge(events->chip, ads_line_offset,
                               "ads1115-rdy", &events->ads_request);
    if (ret < 0) goto fail;

    events->max_event_fd = gpiod_line_request_get_fd(events->max_request);
    events->ads_event_fd = gpiod_line_request_get_fd(events->ads_request);
    if (events->max_event_fd < 0 || events->ads_event_fd < 0) {
        ret = -errno;
        goto fail;
    }

    events->poll_fds[0] = (struct pollfd){ .fd = events->max_event_fd, .events = POLLIN };
    events->poll_fds[1] = (struct pollfd){ .fd = events->ads_event_fd, .events = POLLIN };
    return 0;

fail:
    gpio_events_close(events);
    return ret;
}

int gpio_events_wait(gpio_events_t *events, int timeout_ms,
                     enum gpio_sensor_event *which)
{
    if (!events || !which) return -EINVAL;
    *which = GPIO_SENSOR_NONE;

    int ret = poll(events->poll_fds, 2, timeout_ms);
    if (ret < 0) return -errno;
    if (ret == 0) return 0;

    /* Drain one event per ready request. The handler may call wait again for queued events. */
    if (events->poll_fds[0].revents & POLLIN) {
        struct gpiod_edge_event_buffer *buf = gpiod_edge_event_buffer_new(4);
        if (!buf) return -ENOMEM;
        int n = gpiod_line_request_read_edge_events(events->max_request, buf, 4);
        gpiod_edge_event_buffer_free(buf);
        if (n < 0) return -errno;
        *which = GPIO_SENSOR_MAX30100;
    }

    if (events->poll_fds[1].revents & POLLIN) {
        struct gpiod_edge_event_buffer *buf = gpiod_edge_event_buffer_new(4);
        if (!buf) return -ENOMEM;
        int n = gpiod_line_request_read_edge_events(events->ads_request, buf, 4);
        gpiod_edge_event_buffer_free(buf);
        if (n < 0) return -errno;
        if (*which == GPIO_SENSOR_NONE) *which = GPIO_SENSOR_ADS1115;
        /* If both are ready, caller should service both; see gpio_events_is_ready(). */
    }

    events->poll_fds[0].revents = 0;
    events->poll_fds[1].revents = 0;
    return 1;
}

void gpio_events_close(gpio_events_t *events)
{
    if (!events) return;
    if (events->max_request) gpiod_line_request_release(events->max_request);
    if (events->ads_request) gpiod_line_request_release(events->ads_request);
    if (events->chip) gpiod_chip_close(events->chip);
    memset(events, 0, sizeof(*events));
    events->max_event_fd = -1;
    events->ads_event_fd = -1;
}