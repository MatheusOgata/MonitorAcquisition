
#ifndef GPIO_EVENTS_H
#define GPIO_EVENTS_H

#include <gpiod.h>
#include <poll.h>
#include <stddef.h>
#include <stdint.h>

#define GPIO_EVENTS_MAX_LINES 8U

typedef struct {
    size_t line_index;
    unsigned int line_offset;
    enum gpiod_edge_event_type event_type;
    uint64_t timestamp_ns;
} gpio_event_t;

typedef struct {
    struct gpiod_chip *chip;

    struct gpiod_line_request *requests[GPIO_EVENTS_MAX_LINES];
    struct pollfd poll_fds[GPIO_EVENTS_MAX_LINES];

    unsigned int line_offsets[GPIO_EVENTS_MAX_LINES];
    size_t line_count;
} gpio_events_t;

/*
 * Requests falling-edge detection on each configured GPIO line.
 *
 * Returns 0 on success or a negative errno value on failure.
 */
int gpio_events_init(
    gpio_events_t *events,
    const char *chip_path,
    const unsigned int *line_offsets,
    size_t line_count,
    const char *consumer);

/*
 * Waits for GPIO events and fills the caller-provided buffer.
 *
 * Returns:
 *   > 0 : number of events written to the buffer
 *     0 : timeout
 *   < 0 : negative errno value
 */
int gpio_events_wait(
    gpio_events_t *events,
    int timeout_ms,
    gpio_event_t *event_buffer,
    size_t buffer_capacity);

void gpio_events_close(gpio_events_t *events);

#endif
