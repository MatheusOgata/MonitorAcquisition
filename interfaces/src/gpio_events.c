
#define _POSIX_C_SOURCE 200809L

#include "gpio_events.h"

#include <errno.h>
#include <limits.h>
#include <string.h>

/*
 * Only place that ties a line index (position in the request array) to the
 * meaning of its events. Order matters: index 0 is PPG, index 1 is ECG.
 */
static const gpio_event_id_t gLineEventIds[] = {
    GPIO_EVENT_PPG_DATA_READY,
    GPIO_EVENT_ECG_DATA_READY
};

#define GPIO_EVENTS_LINE_COUNT (sizeof(gLineEventIds) / sizeof(gLineEventIds[0]))

/**
 * @brief Configures the request objects for one input line with falling-edge
 *        detection.
 *
 * @param[in]  settings   Line settings to fill.
 * @param[in]  lineConfig Line configuration to fill.
 * @param[in]  reqConfig  Request configuration to fill.
 * @param[in]  offset     Line offset on the chip.
 * @param[in]  consumer   Consumer label shown by the kernel.
 *
 * @retval 0  Success.
 * @retval <0 Negative errno reported by libgpiod.
 */
static int
configureFallingEdge (
    struct gpiod_line_settings *settings,
    struct gpiod_line_config *lineConfig,
    struct gpiod_request_config *reqConfig,
    unsigned int offset,
    const char *consumer
    )
{
    int ret;

    ret = gpiod_line_settings_set_direction(
        settings, GPIOD_LINE_DIRECTION_INPUT);
    if (ret < 0)
        return ret;

    ret = gpiod_line_settings_set_edge_detection(
        settings, GPIOD_LINE_EDGE_FALLING);
    if (ret < 0)
        return ret;

    ret = gpiod_line_config_add_line_settings(
        lineConfig, &offset, 1, settings);
    if (ret < 0)
        return ret;

    gpiod_request_config_set_consumer(reqConfig, consumer);
    return 0;
}

/**
 * @brief Requests a single GPIO line as input with falling-edge detection.
 *
 * @param[in]  chip     Opened GPIO chip.
 * @param[in]  offset   Line offset on the chip.
 * @param[in]  consumer Consumer label shown by the kernel.
 * @param[out] out      Receives the line request on success.
 *
 * @retval 0       Success.
 * @retval -ENOMEM A libgpiod configuration object could not be allocated.
 * @retval <0      Negative errno reported by libgpiod.
 *
 * @note All temporary configuration objects are freed before returning.
 */
static int
requestFallingEdge (
    struct gpiod_chip *chip,
    unsigned int offset,
    const char *consumer,
    struct gpiod_line_request **out
    )
{
    struct gpiod_line_settings *settings = NULL;
    struct gpiod_line_config *lineConfig = NULL;
    struct gpiod_request_config *reqConfig = NULL;
    int ret = 0;

    settings = gpiod_line_settings_new();
    lineConfig = gpiod_line_config_new();
    reqConfig = gpiod_request_config_new();

    ret = (!settings || !lineConfig || !reqConfig)
        ? -ENOMEM
        : configureFallingEdge(settings, lineConfig, reqConfig, offset, consumer);

    if (ret == 0) {
        *out = gpiod_chip_request_lines(
            chip, reqConfig, lineConfig);
        if (!*out)
            ret = -errno;
    }

    gpiod_line_settings_free(settings);
    gpiod_line_config_free(lineConfig);
    gpiod_request_config_free(reqConfig);

    return ret;
}

/**
 * @brief Requests one monitored line and registers it for polling.
 *
 * @param[in,out] events   Listener state with an opened chip.
 * @param[in]     index    Slot of the line in the listener state.
 * @param[in]     offset   Line offset on the chip.
 * @param[in]     consumer Consumer label shown by the kernel.
 *
 * @retval 0  Success.
 * @retval <0 Negative errno from the line request or from fetching its fd.
 *
 * @note On failure the slot may be partly filled; gpioEventsClose() releases it.
 */
static int
requestEventLine (
    gpio_events_t *events,
    size_t index,
    unsigned int offset,
    const char *consumer
    )
{
    int ret;
    int fd;

    events->lineOffsets[index] = offset;

    ret = requestFallingEdge(
        events->chip,
        offset,
        consumer,
        &events->requests[index]);
    if (ret < 0)
        return ret;

    fd = gpiod_line_request_get_fd(events->requests[index]);
    if (fd < 0)
        return -errno;

    events->pollFds[index].fd = fd;
    events->pollFds[index].events = POLLIN;
    return 0;
}

/**
 * @brief Opens a GPIO chip and requests falling-edge detection on the
 *        PPG and ECG data-ready lines.
 *
 * @param[out] events         Listener state to initialise.
 * @param[in]  chipPath       GPIO chip device node.
 * @param[in]  ppgLineOffset  Line offset signalling PPG data ready.
 * @param[in]  ecgLineOffset  Line offset signalling ECG data ready.
 * @param[in]  consumer       Consumer label shown by the kernel.
 *
 * @retval 0       Success.
 * @retval -EINVAL Invalid argument.
 * @retval <0      Negative errno reported by libgpiod.
 *
 * @note Lines are requested in the order of gLineEventIds (PPG, then ECG).
 * @note On failure everything acquired so far is released.
 */
int
gpioEventsInit (
    gpio_events_t *events,
    const char *chipPath,
    unsigned int ppgLineOffset,
    unsigned int ecgLineOffset,
    const char *consumer
    )
{
    unsigned int lineOffsets[GPIO_EVENTS_LINE_COUNT];
    size_t lineCount = GPIO_EVENTS_LINE_COUNT;
    int ret;

    if (!events || !chipPath || !consumer ||
        lineCount > GPIO_EVENTS_MAX_LINES)
        return -EINVAL;

    for (size_t i = 0; i < lineCount; ++i)
        lineOffsets[i] = (gLineEventIds[i] == GPIO_EVENT_PPG_DATA_READY)
            ? ppgLineOffset : ecgLineOffset;

    memset(events, 0, sizeof(*events));

    for (size_t i = 0; i < GPIO_EVENTS_MAX_LINES; ++i)
        events->pollFds[i].fd = -1;

    events->chip = gpiod_chip_open(chipPath);
    if (!events->chip)
        return -errno;

    for (size_t i = 0; i < lineCount; ++i) {
        ret = requestEventLine(events, i, lineOffsets[i], consumer);
        if (ret < 0) {
            gpioEventsClose(events);
            return ret;
        }
    }

    events->lineCount = lineCount;
    return 0;
}

/**
 * @brief Waits for edge events on any monitored line.
 *
 * @param[in,out] events         Initialised listener state.
 * @param[in]     timeoutMs      Poll timeout in ms (-1 blocks forever).
 * @param[out]    eventBuffer    Receives the decoded events.
 * @param[in]     bufferCapacity Capacity of @p eventBuffer in events.
 *
 * @retval >0      Number of events written to @p eventBuffer.
 * @retval 0       Timeout.
 * @retval -EINVAL Invalid argument.
 * @retval -EIO    A line reported an error condition.
 * @retval <0      Negative errno reported by poll()/libgpiod.
 *
 * @note Every ready line is visited in index order; no line has priority.
 */
int
gpioEventsWait (
    gpio_events_t *events,
    int timeoutMs,
    gpio_event_t *eventBuffer,
    size_t bufferCapacity
    )
{
    if (!events || !events->chip ||
        !eventBuffer || bufferCapacity == 0 ||
        events->lineCount == 0)
        return -EINVAL;

    int ret = poll(events->pollFds,
                   (nfds_t)events->lineCount,
                   timeoutMs);

    if (ret < 0)
        return -errno;

    if (ret == 0)
        return 0;

    size_t totalEvents = 0;

    /*
     * Visit every ready line. Do not assume a particular sensor
     * or give any line priority.
     */
    for (size_t i = 0;
         i < events->lineCount && totalEvents < bufferCapacity;
         ++i) {

        short revents = events->pollFds[i].revents;

        if (revents & (POLLERR | POLLHUP | POLLNVAL))
            return -EIO;

        if (!(revents & POLLIN))
            continue;

        size_t remaining = bufferCapacity - totalEvents;

        /*
         * Each request has its own edge-event queue. Read only as
         * many events as the caller's remaining buffer can hold.
         */
        size_t readCapacity = remaining;
        if (readCapacity > (size_t)INT_MAX)
            readCapacity = (size_t)INT_MAX;

        struct gpiod_edge_event_buffer *buf =
            gpiod_edge_event_buffer_new(readCapacity);

        if (!buf)
            return totalEvents > 0
                ? (int)totalEvents : -ENOMEM;

        int n = gpiod_line_request_read_edge_events(
            events->requests[i], buf, readCapacity);

        if (n < 0) {
            int err = errno;
            gpiod_edge_event_buffer_free(buf);
            return totalEvents > 0
                ? (int)totalEvents : -err;
        }

        for (int j = 0; j < n; ++j) {
            struct gpiod_edge_event *edge =
                gpiod_edge_event_buffer_get_event(buf, (unsigned long)j);

            if (!edge)
                continue;

            eventBuffer[totalEvents].lineIndex = i;
            eventBuffer[totalEvents].lineOffset =
                gpiod_edge_event_get_line_offset(edge);
            eventBuffer[totalEvents].eventType =
                gpiod_edge_event_get_event_type(edge);
            eventBuffer[totalEvents].timestampNs =
                gpiod_edge_event_get_timestamp_ns(edge);

            ++totalEvents;
        }

        gpiod_edge_event_buffer_free(buf);
    }

    return (int)totalEvents;
}

/**
 * @brief Translates a decoded GPIO event into its meaning.
 *
 * @param[in] event Event returned by gpioEventsWait().
 *
 * @return The event identifier, or GPIO_EVENT_UNKNOWN if @p event is NULL or
 *         its line is not mapped.
 */
gpio_event_id_t
gpioEventsGetId (
    const gpio_event_t *event
    )
{
    if (!event || event->lineIndex >= GPIO_EVENTS_LINE_COUNT)
        return GPIO_EVENT_UNKNOWN;

    return gLineEventIds[event->lineIndex];
}

/**
 * @brief Releases all requested lines and closes the chip.
 *
 * @param[in,out] events Listener state; may be NULL. It is zeroed afterwards.
 */
void
gpioEventsClose (
    gpio_events_t *events
    )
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
        events->pollFds[i].fd = -1;
}
