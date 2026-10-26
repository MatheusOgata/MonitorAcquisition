
#define _POSIX_C_SOURCE 200809L

#include "gpio_events.h"

#include <errno.h>
#include <limits.h>
#include <string.h>

static int request_falling_edge(
    struct gpiod_chip *chip,
    unsigned int offset,
    const char *consumer,
    struct gpiod_line_request **out)
{
    struct gpiod_line_settings *settings = NULL;
    struct gpiod_line_config *line_config = NULL;
    struct gpiod_request_config *req_config = NULL;
    int ret = 0;

    settings = gpiod_line_settings_new();
    line_config = gpiod_line_config_new();
    req_config = gpiod_request_config_new();

    if (!settings || !line_config || !req_config) {
        ret = -ENOMEM;
        goto cleanup;
    }

    ret = gpiod_line_settings_set_direction(
        settings, GPIOD_LINE_DIRECTION_INPUT);
    if (ret < 0)
        goto cleanup;

    ret = gpiod_line_settings_set_edge_detection(
        settings, GPIOD_LINE_EDGE_FALLING);
    if (ret < 0)
        goto cleanup;

    ret = gpiod_line_config_add_line_settings(
        line_config, &offset, 1, settings);
    if (ret < 0)
        goto cleanup;

    gpiod_request_config_set_consumer(req_config, consumer);

    *out = gpiod_chip_request_lines(
        chip, req_config, line_config);

    if (!*out)
        ret = -errno;

cleanup:
    gpiod_line_settings_free(settings);
    gpiod_line_config_free(line_config);
    gpiod_request_config_free(req_config);

    return ret;
}

int gpio_events_init(
    gpio_events_t *events,
    const char *chip_path,
    const unsigned int *line_offsets,
    size_t line_count,
    const char *consumer)
{
    int ret;

    if (!events || !chip_path || !line_offsets || !consumer ||
        line_count == 0 || line_count > GPIO_EVENTS_MAX_LINES)
        return -EINVAL;

    memset(events, 0, sizeof(*events));

    for (size_t i = 0; i < GPIO_EVENTS_MAX_LINES; ++i)
        events->poll_fds[i].fd = -1;

    events->chip = gpiod_chip_open(chip_path);
    if (!events->chip)
        return -errno;

    for (size_t i = 0; i < line_count; ++i) {
        events->line_offsets[i] = line_offsets[i];

        ret = request_falling_edge(
            events->chip,
            line_offsets[i],
            consumer,
            &events->requests[i]);

        if (ret < 0)
            goto fail;

        int fd = gpiod_line_request_get_fd(events->requests[i]);
        if (fd < 0) {
            ret = -errno;
            goto fail;
        }

        events->poll_fds[i].fd = fd;
        events->poll_fds[i].events = POLLIN;
    }

    events->line_count = line_count;
    return 0;

fail:
    gpio_events_close(events);
    return ret;
}

int gpio_events_wait(
    gpio_events_t *events,
    int timeout_ms,
    gpio_event_t *event_buffer,
    size_t buffer_capacity)
{
    if (!events || !events->chip ||
        !event_buffer || buffer_capacity == 0 ||
        events->line_count == 0)
        return -EINVAL;

    int ret = poll(events->poll_fds,
                   (nfds_t)events->line_count,
                   timeout_ms);

    if (ret < 0)
        return -errno;

    if (ret == 0)
        return 0;

    size_t total_events = 0;

    /*
     * Visit every ready line. Do not assume a particular sensor
     * or give any line priority.
     */
    for (size_t i = 0;
         i < events->line_count && total_events < buffer_capacity;
         ++i) {

        short revents = events->poll_fds[i].revents;

        if (revents & (POLLERR | POLLHUP | POLLNVAL))
            return -EIO;

        if (!(revents & POLLIN))
            continue;

        size_t remaining = buffer_capacity - total_events;

        /*
         * Each request has its own edge-event queue. Read only as
         * many events as the caller's remaining buffer can hold.
         */
        size_t read_capacity = remaining;
        if (read_capacity > (size_t)INT_MAX)
            read_capacity = (size_t)INT_MAX;

        struct gpiod_edge_event_buffer *buf =
            gpiod_edge_event_buffer_new(read_capacity);

        if (!buf)
            return total_events > 0
                ? (int)total_events : -ENOMEM;

        int n = gpiod_line_request_read_edge_events(
            events->requests[i], buf, read_capacity);

        if (n < 0) {
            int err = errno;
            gpiod_edge_event_buffer_free(buf);
            return total_events > 0
                ? (int)total_events : -err;
        }

        for (int j = 0; j < n; ++j) {
            struct gpiod_edge_event *edge =
                gpiod_edge_event_buffer_get_event(buf, (unsigned long)j);

            if (!edge)
                continue;

            event_buffer[total_events].line_index = i;
            event_buffer[total_events].line_offset =
                gpiod_edge_event_get_line_offset(edge);
            event_buffer[total_events].event_type =
                gpiod_edge_event_get_event_type(edge);
            event_buffer[total_events].timestamp_ns =
                gpiod_edge_event_get_timestamp_ns(edge);

            ++total_events;
        }

        gpiod_edge_event_buffer_free(buf);
    }

    return (int)total_events;
}

void gpio_events_close(gpio_events_t *events)
{
    if (!events)
        return;

    for (size_t i = 0; i < GPIO_EVENTS_MAX_LINES; ++i) {
        if (events->requests[i])
            gpiod_line_request_release(events->requests[i]);
    }

    if (events->chip)
        gpiod_chip_close(events->chip);

    memset(events, 0, sizeof(*events));

    for (size_t i = 0; i < GPIO_EVENTS_MAX_LINES; ++i)
        events->poll_fds[i].fd = -1;
}
