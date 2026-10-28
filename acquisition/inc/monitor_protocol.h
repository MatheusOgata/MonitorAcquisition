#ifndef MONITOR_PROTOCOL_H
#define MONITOR_PROTOCOL_H

/* Protocolo binário compartilhado entre aquisição C e cliente Qt/C++.
 * AF_UNIX/SOCK_STREAM: cada mensagem começa com header e payload_size.
 * O cliente deve acumular bytes até receber a mensagem completa.
 * Os dois lados devem usar a mesma versão/ABI; para outra arquitetura,
 * serializar os campos explicitamente em vez de transmitir structs cruas.
 */
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define MONITOR_PROTOCOL_VERSION 1U
#define MONITOR_SOCKET_PATH "/tmp/monitor-acquisition.sock"
#define MONITOR_ECG_BATCH_CAPACITY 32U
#define MONITOR_PPG_BATCH_CAPACITY 16U

typedef enum { MONITOR_MSG_ECG = 1, MONITOR_MSG_PPG = 2 } monitor_message_type_t;
typedef struct {
    uint32_t version;
    uint32_t type;
    uint32_t payload_size;
    uint32_t sequence;
} monitor_message_header_t;
typedef struct { int32_t raw; float voltage_v; } monitor_ecg_sample_t;
typedef struct { uint16_t ir; uint16_t red; } monitor_ppg_sample_t;
typedef struct {
    monitor_message_header_t header;
    uint32_t sample_count;
    int32_t heart_rate_bpm;
    uint32_t heart_rate_valid;
    monitor_ecg_sample_t samples[MONITOR_ECG_BATCH_CAPACITY];
} monitor_ecg_message_t;
typedef struct {
    monitor_message_header_t header;
    uint32_t sample_count;
    int32_t heart_rate_bpm;
    uint32_t heart_rate_valid;
    float spo2_percent;
    uint32_t spo2_valid;
    monitor_ppg_sample_t samples[MONITOR_PPG_BATCH_CAPACITY];
} monitor_ppg_message_t;
#ifdef __cplusplus
}
#endif
#endif
