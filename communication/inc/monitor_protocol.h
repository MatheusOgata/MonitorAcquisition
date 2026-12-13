#ifndef MONITOR_PROTOCOL_H
#define MONITOR_PROTOCOL_H

/* Binary protocol shared between the C acquisition and the Qt/C++ client.
 * AF_UNIX/SOCK_STREAM: every message starts with a header and payloadSize.
 * The client must accumulate bytes until the whole message is received.
 * Both sides must use the same version/ABI; for another architecture,
 * serialise the fields explicitly instead of sending raw structs.
 */
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define MONITOR_PROTOCOL_VERSION 1U
#define MONITOR_ECG_BATCH_CAPACITY 32U
#define MONITOR_PPG_BATCH_CAPACITY 16U

/**
 * @brief Message types carried in monitor_message_header_t::type.
 */
typedef enum {
    MONITOR_MSG_ECG = 1,
    MONITOR_MSG_PPG = 2
    } monitor_message_type_t;

/**
 * @brief Header placed at the start of every message.
 */
typedef struct {
    uint32_t version;       /**< MONITOR_PROTOCOL_VERSION. */
    uint32_t type;          /**< One of monitor_message_type_t. */
    uint32_t payloadSize;   /**< Message size in bytes, header excluded. */
    uint32_t sequence;      /**< Per-connection message counter. */
    } monitor_message_header_t;

/**
 * @brief One ECG sample.
 */
typedef struct {
    int32_t raw;            /**< Raw ADC counts. */
    float voltageV;         /**< Sample converted to volts. */
    } monitor_ecg_sample_t;

/**
 * @brief One PPG sample.
 */
typedef struct {
    uint16_t ir;            /**< Infrared channel. */
    uint16_t red;           /**< Red channel. */
    } monitor_ppg_sample_t;

/**
 * @brief ECG batch message.
 */
typedef struct {
    monitor_message_header_t header;                            /**< Message header. */
    uint32_t sampleCount;                                       /**< Valid entries in samples. */
    int32_t heartRateBpm;                                       /**< Heart rate in bpm. */
    uint32_t heartRateValid;                                    /**< Non-zero if heartRateBpm is valid. */
    monitor_ecg_sample_t samples[MONITOR_ECG_BATCH_CAPACITY];   /**< ECG samples. */
    } monitor_ecg_message_t;

/**
 * @brief PPG batch message.
 */
typedef struct {
    monitor_message_header_t header;                            /**< Message header. */
    uint32_t sampleCount;                                       /**< Valid entries in samples. */
    int32_t heartRateBpm;                                       /**< Heart rate in bpm. */
    uint32_t heartRateValid;                                    /**< Non-zero if heartRateBpm is valid. */
    float spo2Percent;                                          /**< SpO2 in percent. */
    uint32_t spo2Valid;                                         /**< Non-zero if spo2Percent is valid. */
    monitor_ppg_sample_t samples[MONITOR_PPG_BATCH_CAPACITY];   /**< PPG samples. */
    } monitor_ppg_message_t;
#ifdef __cplusplus
}
#endif
#endif
