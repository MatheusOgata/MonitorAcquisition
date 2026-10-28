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

static int send_all(int fd, const void *data, size_t size)
{
    const unsigned char *p = (const unsigned char *)data;
    size_t done = 0;
    while (done < size) {
        ssize_t n = send(fd, p + done, size - done, MSG_NOSIGNAL);
        if (n > 0) { done += (size_t)n; continue; }
        if (n < 0 && errno == EINTR) continue;
        return n == 0 ? -EPIPE : -errno;
    }
    return 0;
}

int monitor_interface_init(monitor_interface_t *iface, const char *path)
{
    struct sockaddr_un addr;
    int flags;
    if (!iface || !path) return -EINVAL;
    if (strlen(path) >= sizeof(addr.sun_path)) return -ENAMETOOLONG;
    memset(iface, 0, sizeof(*iface));
    iface->server_fd = iface->client_fd = -1;
    snprintf(iface->path, sizeof(iface->path), "%s", path);
    iface->server_fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (iface->server_fd < 0) return -errno;
    flags = fcntl(iface->server_fd, F_GETFL, 0);
    if (flags < 0 || fcntl(iface->server_fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        int e = errno; monitor_interface_close(iface); return -e;
    }
    memset(&addr, 0, sizeof(addr)); addr.sun_family = AF_UNIX;
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path);
    (void)unlink(path);
    if (bind(iface->server_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        int e = errno; monitor_interface_close(iface); return -e;
    }
    if (chmod(path, S_IRUSR | S_IWUSR) < 0 || listen(iface->server_fd, 1) < 0) {
        int e = errno; monitor_interface_close(iface); return -e;
    }
    iface->sequence = 1U;
    return 0;
}

int monitor_interface_poll(monitor_interface_t *iface)
{
    int fd, flags;
    if (!iface || iface->server_fd < 0) return -EINVAL;
    if (iface->client_fd >= 0) return 1;
    fd = accept(iface->server_fd, NULL, NULL);
    if (fd < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return 0;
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
        int e = errno; close(fd); return -e;
    }
    iface->client_fd = fd;
    return 1;
}

static int send_packet(monitor_interface_t *iface, void *msg, size_t size,
                       uint32_t type, uint32_t payload_size)
{
    int ret;
    monitor_message_header_t *header;
    if (!iface || !msg) return -EINVAL;
    ret = monitor_interface_poll(iface);
    if (ret < 0) return ret;
    if (ret == 0) return -ENOTCONN;
    header = (monitor_message_header_t *)msg;
    header->version = MONITOR_PROTOCOL_VERSION;
    header->type = type;
    header->payload_size = payload_size;
    header->sequence = iface->sequence++;
    ret = send_all(iface->client_fd, msg, size);
    if (ret < 0) {
        close(iface->client_fd); iface->client_fd = -1;
    }
    return ret;
}

int monitor_interface_send_ecg(monitor_interface_t *iface, monitor_ecg_message_t *msg)
{
    if (!msg || msg->sample_count > MONITOR_ECG_BATCH_CAPACITY) return -EINVAL;
    return send_packet(iface, msg, sizeof(*msg), MONITOR_MSG_ECG,
                       (uint32_t)(sizeof(*msg) - sizeof(msg->header)));
}
int monitor_interface_send_ppg(monitor_interface_t *iface, monitor_ppg_message_t *msg)
{
    if (!msg || msg->sample_count > MONITOR_PPG_BATCH_CAPACITY) return -EINVAL;
    return send_packet(iface, msg, sizeof(*msg), MONITOR_MSG_PPG,
                       (uint32_t)(sizeof(*msg) - sizeof(msg->header)));
}
void monitor_interface_close(monitor_interface_t *iface)
{
    if (!iface) return;
    if (iface->client_fd >= 0) close(iface->client_fd);
    if (iface->server_fd >= 0) close(iface->server_fd);
    if (iface->path[0]) (void)unlink(iface->path);
    iface->client_fd = iface->server_fd = -1;
}
