#ifndef MONITOR_INTERFACE_H
#define MONITOR_INTERFACE_H
#include "monitor_protocol.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    int server_fd;
    int client_fd;
    uint32_t sequence;
    char path[108];
} monitor_interface_t;
/* Cria o servidor local sem bloquear aguardando o Qt. */
int monitor_interface_init(monitor_interface_t *iface, const char *socket_path);
/* Aceita conexão pendente sem bloquear: 1 conectado, 0 aguardando, <0 erro. */
int monitor_interface_poll(monitor_interface_t *iface);
/* Retorna 0 em sucesso; -ENOTCONN se o Qt ainda não conectou. */
int monitor_interface_send_ecg(monitor_interface_t *iface, monitor_ecg_message_t *msg);
int monitor_interface_send_ppg(monitor_interface_t *iface, monitor_ppg_message_t *msg);
void monitor_interface_close(monitor_interface_t *iface);
#ifdef __cplusplus
}
#endif
#endif
