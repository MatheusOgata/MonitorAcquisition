
#ifndef GPIO_EVENTS_H
#define GPIO_EVENTS_H

#include <gpiod.h>
#include <poll.h>
#include <stddef.h>
#include <stdint.h>

#define GPIO_EVENTS_MAX_LINES 8U

/**
 * @brief Meaning of a GPIO event, independent of the line it arrived on.
 */
typedef enum {
    GPIO_EVENT_UNKNOWN = 0,         /**< Line not mapped to a known event. */
    GPIO_EVENT_PPG_DATA_READY,      /**< MAX30100 (PPG) has data available. */
    GPIO_EVENT_ECG_DATA_READY       /**< ADS1115 (ECG) conversion is ready. */
    } gpio_event_id_t;

/**
 * @brief A single GPIO edge event.
 */
typedef struct {
    size_t lineIndex;                       /**< Index in the configured line array. */
    unsigned int lineOffset;                /**< GPIO line offset on the chip. */
    enum gpiod_edge_event_type eventType;   /**< Edge type reported by libgpiod. */
    uint64_t timestampNs;                   /**< Kernel event timestamp in ns. */
    } gpio_event_t;

/**
 * @brief GPIO edge-event listener state.
 */
typedef struct {
    struct gpiod_chip *chip;                                    /**< Opened GPIO chip. */

    struct gpiod_line_request *requests[GPIO_EVENTS_MAX_LINES]; /**< One request per line. */
    struct pollfd pollFds[GPIO_EVENTS_MAX_LINES];               /**< One poll fd per line. */

    unsigned int lineOffsets[GPIO_EVENTS_MAX_LINES];            /**< Configured line offsets. */
    size_t lineCount;                                           /**< Number of configured lines. */
    } gpio_events_t;

/** @brief Requests falling-edge detection on the PPG and ECG data-ready lines. */
int
gpioEventsInit (
    gpio_events_t *events,
    const char *chipPath,
    unsigned int ppgLineOffset,
    unsigned int ecgLineOffset,
    const char *consumer
    );

/** @brief Translates a decoded GPIO event into its meaning. */
gpio_event_id_t
gpioEventsGetId (
    const gpio_event_t *event
    );

/** @brief Waits for GPIO events and fills the caller-provided buffer. */
int
gpioEventsWait (
    gpio_events_t *events,
    int timeoutMs,
    gpio_event_t *eventBuffer,
    size_t bufferCapacity
    );

/** @brief Releases all requested lines and closes the chip. */
void
gpioEventsClose (
    gpio_events_t *events
    );

#endif
