#ifndef MONITOR_INTERFACE_H
#define MONITOR_INTERFACE_H
#include "monitor_protocol.h"
#include "ecg_processing.h"
#include "ppg_processing.h"
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Local socket server used to stream samples to the Qt client.
 */
typedef struct {
    int serverFd;                   /**< Listening socket, -1 when closed. */
    int clientFd;                   /**< Connected client, -1 when none. */
    uint32_t sequence;              /**< Next message sequence number. */
    char path[108];                 /**< Socket path, unlinked on close. */
    monitor_ecg_message_t ecgBatch; /**< ECG batch being accumulated. */
    size_t ecgBatchCount;           /**< Samples stored in ecgBatch. */
    } monitor_interface_t;

/** @brief Creates the local server without blocking while waiting for Qt. */
int
monitorInterfaceInit (
    monitor_interface_t *iface,
    const char *socketPath
    );

/** @brief Accepts a pending connection without blocking: 1 connected, 0 waiting, <0 error. */
int
monitorInterfacePoll (
    monitor_interface_t *iface
    );

/**
 * @brief Accumulates ECG samples and sends the batch once it is full.
 *
 * Returns 0 when nothing was sent (no samples, or batch not full yet) and
 * -ENOTCONN if a full batch was dropped because Qt is not connected.
 */
int
monitorInterfaceSendEcg (
    monitor_interface_t *iface,
    const ecg_processing_result_t *result
    );

/** @brief Sends the pending partial ECG batch; 0 without sending if there is none. */
int
monitorInterfaceFlushEcg (
    monitor_interface_t *iface
    );

/** @brief Builds and sends a PPG message; 0 without sending if the result has no samples. */
int
monitorInterfaceSendPpg (
    monitor_interface_t *iface,
    const ppg_processing_result_t *result
    );

/** @brief Closes client and server sockets and removes the socket path. */
void
monitorInterfaceClose (
    monitor_interface_t *iface
    );

#ifdef __cplusplus
}
#endif
#endif
