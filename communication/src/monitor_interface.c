#define _POSIX_C_SOURCE 200809L
#include "monitor_interface.h"
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/stat.h>

/**
 * @brief Sends a whole buffer, retrying on partial writes and EINTR.
 *
 * @param[in] fd   Connected socket.
 * @param[in] data Bytes to send.
 * @param[in] size Number of bytes in @p data.
 *
 * @retval 0     All bytes were sent.
 * @retval -EPIPE The peer closed the connection.
 * @retval <0    Negative errno reported by send().
 *
 * @note The socket is non-blocking, so a full buffer yields -EAGAIN.
 */
static int
sendAll (
    int fd,
    const void *data,
    size_t size
    )
{
    const unsigned char *p = (const unsigned char *)data;
    size_t done = 0;
    while (done < size) {
        ssize_t n = send(fd, p + done, size - done, MSG_NOSIGNAL);
        if (n > 0) {
            done += (size_t)n;
            continue;
        }
        if (n < 0 && errno == EINTR)
            continue;
        return n == 0 ? -EPIPE : -errno;
    }
    return 0;
}

/**
 * @brief Creates the non-blocking listening socket.
 *
 * @param[out] iface      Interface state to initialise.
 * @param[in]  socketPath Filesystem path of the AF_UNIX socket.
 *
 * @retval 0             Success.
 * @retval -EINVAL       A pointer argument is NULL.
 * @retval -ENAMETOOLONG @p socketPath does not fit in sockaddr_un.
 * @retval <0            Negative errno from socket/bind/listen.
 *
 * @note A stale socket file at @p socketPath is removed first and the
 *       new one is restricted to the owner (0600).
 */
int
monitorInterfaceInit (
    monitor_interface_t *iface,
    const char *socketPath
    )
{
    struct sockaddr_un addr;
    int flags;
    if (!iface || !socketPath)
        return -EINVAL;
    if (strlen(socketPath) >= sizeof(addr.sun_path))
        return -ENAMETOOLONG;
    memset(iface, 0, sizeof(*iface));
    iface->serverFd = iface->clientFd = -1;
    snprintf(iface->path, sizeof(iface->path), "%s", socketPath);
    iface->serverFd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (iface->serverFd < 0)
        return -errno;
    flags = fcntl(iface->serverFd, F_GETFL, 0);
    if (flags < 0 || fcntl(iface->serverFd, F_SETFL, flags | O_NONBLOCK) < 0) {
        int e = errno;
        monitorInterfaceClose(iface);
        return -e;
    }
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", socketPath);
    (void)unlink(socketPath);
    if (bind(iface->serverFd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        int e = errno;
        monitorInterfaceClose(iface);
        return -e;
    }
    if (chmod(socketPath, S_IRUSR | S_IWUSR) < 0 || listen(iface->serverFd, 1) < 0) {
        int e = errno;
        monitorInterfaceClose(iface);
        return -e;
    }
    iface->sequence = 1U;
    return 0;
}

/**
 * @brief Accepts a pending client connection without blocking.
 *
 * @param[in,out] iface Initialised interface.
 *
 * @retval 1       A client is connected.
 * @retval 0       No client yet.
 * @retval -EINVAL Interface not initialised.
 * @retval <0      Negative errno from accept()/fcntl().
 *
 * @note accept() does not inherit O_NONBLOCK from the listening socket, so
 *       the client socket is made non-blocking explicitly (see inline comment).
 */
int
monitorInterfacePoll (
    monitor_interface_t *iface
    )
{
    int fd, flags;
    if (!iface || iface->serverFd < 0)
        return -EINVAL;
    if (iface->clientFd >= 0)
        return 1;
    fd = accept(iface->serverFd, NULL, NULL);
    if (fd < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
            return 0;
        return -errno;
    }
    /*
     * accept() does not inherit O_NONBLOCK from the listening socket.
     * Without this, a slow/stalled Qt consumer (e.g. busy repainting)
     * can fill the socket buffer and make send() block indefinitely,
     * stalling the whole single-threaded acquisition loop (GPIO/I2C
     * reads included). Keep the client socket non-blocking so a full
     * buffer instead yields -EAGAIN, handled below as a dropped packet
     * or a forced disconnect/reconnect.
     */
    flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        int e = errno;
        close(fd);
        return -e;
    }
    iface->clientFd = fd;
    return 1;
}

/**
 * @brief Fills the message header and sends the message to the client.
 *
 * @param[in,out] iface       Initialised interface.
 * @param[in,out] msg         Message; its header is overwritten.
 * @param[in]     size        Total message size in bytes.
 * @param[in]     type        monitor_message_type_t value.
 * @param[in]     payloadSize Message size without the header.
 *
 * @retval 0         Sent.
 * @retval -ENOTCONN No client connected.
 * @retval -EINVAL   A pointer argument is NULL.
 * @retval <0        Send failure; the client is disconnected.
 *
 * @note The sequence number is consumed even when the send fails.
 */
static int
sendPacket (
    monitor_interface_t *iface,
    void *msg,
    size_t size,
    uint32_t type,
    uint32_t payloadSize
    )
{
    int ret;
    monitor_message_header_t *header;
    if (!iface || !msg)
        return -EINVAL;
    ret = monitorInterfacePoll(iface);
    if (ret < 0)
        return ret;
    if (ret == 0)
        return -ENOTCONN;
    header = (monitor_message_header_t *)msg;
    header->version = MONITOR_PROTOCOL_VERSION;
    header->type = type;
    header->payloadSize = payloadSize;
    header->sequence = iface->sequence++;
    ret = sendAll(iface->clientFd, msg, size);
    if (ret < 0) {
        close(iface->clientFd);
        iface->clientFd = -1;
    }
    return ret;
}

/**
 * @brief Sends the accumulated ECG batch and empties it.
 *
 * @param[in,out] iface Initialised interface holding the batch.
 *
 * @retval 0         Sent.
 * @retval -ENOTCONN No client connected.
 * @retval <0        Send failure.
 *
 * @note The batch is emptied even when the send fails (it is dropped).
 */
static int
sendEcgBatch (
    monitor_interface_t *iface
    )
{
    monitor_ecg_message_t *msg = &iface->ecgBatch;
    int ret;

    msg->sampleCount = (uint32_t)iface->ecgBatchCount;
    ret = sendPacket(iface, msg, sizeof(*msg), MONITOR_MSG_ECG,
                     (uint32_t)(sizeof(*msg) - sizeof(msg->header)));
    iface->ecgBatchCount = 0U;
    return ret;
}

/**
 * @brief Accumulates ECG samples and sends the batch once it is full.
 *
 * @param[in,out] iface  Initialised interface.
 * @param[in]     result Freshly processed ECG result to append.
 *
 * @retval 0         Nothing to send yet, or the batch was sent.
 * @retval -ENOTCONN The batch was full but no client is connected.
 * @retval -EINVAL   NULL argument.
 * @retval <0        Send failure.
 *
 * @note A batch is sent only when it holds MONITOR_ECG_BATCH_CAPACITY
 *       samples; the heart rate of the result that completes it is sent.
 */
int
monitorInterfaceSendEcg (
    monitor_interface_t *iface,
    const ecg_processing_result_t *result
    )
{
    if (!iface || !result)
        return -EINVAL;
    if (result->sampleCount == 0U)
        return 0;
    for (size_t i = 0; i < result->sampleCount; ++i) {
        if (iface->ecgBatchCount >= MONITOR_ECG_BATCH_CAPACITY)
            break;
        iface->ecgBatch.samples[iface->ecgBatchCount].raw = result->samples[i].raw;
        iface->ecgBatch.samples[iface->ecgBatchCount].voltageV = result->samples[i].voltageV;
        ++iface->ecgBatchCount;
    }
    if (iface->ecgBatchCount < MONITOR_ECG_BATCH_CAPACITY)
        return 0;
    iface->ecgBatch.heartRateBpm = result->heartRateBpm;
    iface->ecgBatch.heartRateValid = (uint32_t)result->heartRateValid;
    return sendEcgBatch(iface);
}

/**
 * @brief Sends the pending partial ECG batch.
 *
 * @param[in,out] iface Initialised interface.
 *
 * @retval 0         Sent, or no samples pending.
 * @retval -ENOTCONN No client connected.
 * @retval -EINVAL   NULL interface.
 * @retval <0        Send failure.
 *
 * @note Meant for shutdown; the heart rate is reported as invalid.
 */
int
monitorInterfaceFlushEcg (
    monitor_interface_t *iface
    )
{
    if (!iface)
        return -EINVAL;
    if (iface->ecgBatchCount == 0U)
        return 0;
    iface->ecgBatch.heartRateBpm = 0;
    iface->ecgBatch.heartRateValid = 0U;
    return sendEcgBatch(iface);
}

/**
 * @brief Builds a PPG message from a processing result and sends it.
 *
 * @param[in,out] iface  Initialised interface.
 * @param[in]     result Processed PPG batch to send.
 *
 * @retval 0         Sent, or nothing to send (result has no samples).
 * @retval -ENOTCONN No client connected.
 * @retval -EINVAL   NULL argument or sampleCount above the batch capacity.
 * @retval <0        Send failure.
 */
int
monitorInterfaceSendPpg (
    monitor_interface_t *iface,
    const ppg_processing_result_t *result
    )
{
    monitor_ppg_message_t msg;

    if (!result || result->sampleCount > MONITOR_PPG_BATCH_CAPACITY)
        return -EINVAL;
    if (result->sampleCount == 0U)
        return 0;

    memset(&msg, 0, sizeof(msg));
    msg.sampleCount = (uint32_t)result->sampleCount;
    msg.heartRateBpm = result->heartRateBpm;
    msg.heartRateValid = (uint32_t)result->heartRateValid;
    msg.spo2Percent = result->spo2Percent;
    msg.spo2Valid = (uint32_t)result->spo2Valid;
    for (size_t i = 0; i < result->sampleCount; ++i) {
        msg.samples[i].ir = result->samples[i].ir;
        msg.samples[i].red = result->samples[i].red;
    }

    return sendPacket(iface, &msg, sizeof(msg), MONITOR_MSG_PPG,
                      (uint32_t)(sizeof(msg) - sizeof(msg.header)));
}

/**
 * @brief Closes both sockets and removes the socket file.
 *
 * @param[in,out] iface Interface; may be NULL.
 */
void
monitorInterfaceClose (
    monitor_interface_t *iface
    )
{
    if (!iface)
        return;
    if (iface->clientFd >= 0)
        close(iface->clientFd);
    if (iface->serverFd >= 0)
        close(iface->serverFd);
    if (iface->path[0])
        (void)unlink(iface->path);
    iface->clientFd = iface->serverFd = -1;
}
