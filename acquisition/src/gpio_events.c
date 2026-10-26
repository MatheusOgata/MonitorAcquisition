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
    events->prefer_ads_next = 0;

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
    if (!events || !which)
        return -EINVAL;

    *which = GPIO_SENSOR_NONE;

    int ret = poll(events->poll_fds, 2, timeout_ms);

    if (ret < 0) {
        if (errno == EINTR)
            return -EINTR;
        return -errno;
    }

    if (ret == 0)
        return 0;

    short max_events = events->poll_fds[0].revents;
    short ads_events = events->poll_fds[1].revents;

    if ((max_events | ads_events) & (POLLERR | POLLHUP | POLLNVAL))
        return -EIO;

    int max_ready = (max_events & POLLIN) != 0;
    int ads_ready = (ads_events & POLLIN) != 0;

    if (!max_ready && !ads_ready)
        return 0;

    /*
     * If both are ready, alternate the selected sensor.
     * Only consume the selected request's event queue.
     */
    int select_ads;

    if (max_ready && ads_ready) {
        select_ads = events->prefer_ads_next;
        events->prefer_ads_next = !events->prefer_ads_next;
    } else {
        select_ads = ads_ready;
    }

    struct gpiod_line_request *request;
    enum gpio_sensor_event selected_event;

    if (select_ads) {
        request = events->ads_request;
        selected_event = GPIO_SENSOR_ADS1115;
    } else {
        request = events->max_request;
        selected_event = GPIO_SENSOR_MAX30100;
    }

    struct gpiod_edge_event_buffer *buf =
        gpiod_edge_event_buffer_new(4);

    if (!buf)
        return -ENOMEM;

    int n = gpiod_line_request_read_edge_events(
        request, buf, 4);

    gpiod_edge_event_buffer_free(buf);

    if (n < 0)
        return -errno;

    if (n == 0)
        return 0;

    *which = selected_event;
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