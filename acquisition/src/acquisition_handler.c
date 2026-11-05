#include "acquisition_handler.h"
#include "i2c_bus.h"
#include "gpio_events.h"
#include "max30100.h"
#include "ads1115.h"
#include "signal_processing.h"
#include "monitor_interface.h"
#include "ppg_raw_ir_logger.h"

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>

#define ACQUISITION_EVENT_BUFFER_SIZE 32U

static volatile sig_atomic_t g_running = 1;
static void stop_handler(int signo) { (void)signo; g_running = 0; }

static void send_ecg_batch(monitor_interface_t *iface,
                           monitor_ecg_message_t *message,
                           size_t *count,
                           const signal_processing_ecg_result_t *result)
{
    if (result->sample_count == 0U) return;
    for (size_t i = 0; i < result->sample_count; ++i) {
        if (*count >= MONITOR_ECG_BATCH_CAPACITY) break;
        message->samples[*count].raw = result->samples[i].raw;
        message->samples[*count].voltage_v = result->samples[i].voltage_v;
        ++(*count);
    }
    if (*count == MONITOR_ECG_BATCH_CAPACITY) {
        message->sample_count = (uint32_t)*count;
        message->heart_rate_bpm = result->heart_rate_bpm;
        message->heart_rate_valid = (uint32_t)result->heart_rate_valid;
        int tx = monitor_interface_send_ecg(iface, message);
        if (tx < 0 && tx != -ENOTCONN)
            fprintf(stderr, "Socket ECG send failed: %s\n", strerror(-tx));
        *count = 0U;
    }
}

int acquisition_handler_run(void)
{
    int ret = 0;
    i2c_bus_t bus = { .fd = -1, .device_path = NULL };
    gpio_events_t gpio = {0};
    max30100_t max = {0};
    ads1115_ecg_t ads = {0};
    monitor_interface_t iface = { .server_fd = -1, .client_fd = -1 };
    int max_initialized = 0, ads_initialized = 0, gpio_initialized = 0;
    int signal_processing_initialized = 0;
    ppg_raw_ir_logger_t raw_ir_logger = {0};
    ppg_raw_ir_logger_t filtered_ir_logger = {0};
    gpio_event_t event_buffer[ACQUISITION_EVENT_BUFFER_SIZE];
    monitor_ecg_message_t ecg_message;
    size_t ecg_batch_count = 0U;
    memset(&ecg_message, 0, sizeof(ecg_message));

    signal(SIGINT, stop_handler);
    signal(SIGTERM, stop_handler);

    ret = monitor_interface_init(&iface, MONITOR_SOCKET_PATH);
    if (ret < 0) { fprintf(stderr, "Socket init failed: %s\n", strerror(-ret)); goto cleanup; }

    ret = i2c_bus_open(&bus, "/dev/i2c-5");
    if (ret < 0) { fprintf(stderr, "I2C open failed: %s\n", strerror(-ret)); goto cleanup; }

    const unsigned int gpio_offsets[] = {16, 20};
    ret = gpio_events_init(&gpio, "/dev/gpiochip0", gpio_offsets,
                           sizeof(gpio_offsets) / sizeof(gpio_offsets[0]),
                           "monitor-acquisition");
    if (ret < 0) { fprintf(stderr, "GPIO event init failed: %s\n", strerror(-ret)); goto cleanup; }
    gpio_initialized = 1;

    ret = max30100_init(&max, &bus);
    if (ret < 0) { fprintf(stderr, "MAX30100 init failed: %s\n", strerror(-ret)); goto cleanup; }
    max_initialized = 1;
    ret = ads1115_ecg_init(&ads, &bus);
    if (ret < 0) { fprintf(stderr, "ADS1115 init failed: %s\n", strerror(-ret)); goto cleanup; }
    ads_initialized = 1;

    ret = max30100_start(&max);
    if (ret < 0) { fprintf(stderr, "MAX30100 start failed: %s\n", strerror(-ret)); goto cleanup; }
    ret = ads1115_ecg_start(&ads);
    if (ret < 0) { fprintf(stderr, "ADS1115 start failed: %s\n", strerror(-ret)); goto cleanup; }

    signal_processing_init();
    signal_processing_initialized = 1;
    ppg_raw_ir_logger_init(&raw_ir_logger, "/tmp/ppg_raw_ir_samples.csv");
    ppg_raw_ir_logger_init(&filtered_ir_logger, "/tmp/ppg_filtered_ir_samples.csv");
    fprintf(stderr, "IPC Unix socket listening at %s\n", MONITOR_SOCKET_PATH);

    uint32_t ecgPrintCount = 0;
    uint32_t ppgPrintCount = 0;
    while (g_running) {
        /* Aceita o Qt quando ele conectar; não bloqueia a aquisição. */
        int client_ret = monitor_interface_poll(&iface);
        if (client_ret < 0)
            fprintf(stderr, "Socket accept failed: %s\n", strerror(-client_ret));

        ret = gpio_events_wait(&gpio, -1, event_buffer,
                               ACQUISITION_EVENT_BUFFER_SIZE);
        if (ret == -EINTR) continue;
        if (ret < 0) { fprintf(stderr, "GPIO wait failed: %s\n", strerror(-ret)); break; }
        if (ret == 0) continue;


        for (int i = 0; i < ret; ++i) {
            const gpio_event_t *event = &event_buffer[i];
            if (event->line_index == 0U) {
                max30100_data_t data;
                signal_processing_ppg_result_t result;
                memset(&data, 0, sizeof(data));
                int sensor_ret = max30100_read_fifo(&max, &data);
                if (sensor_ret < 0) {
                    fprintf(stderr, "MAX30100 FIFO read failed: %s\n", strerror(-sensor_ret));
                    continue;
                }
                ppg_raw_ir_logger_log(&raw_ir_logger, data.samples, data.sample_count);
                signal_processing_process_ppg(&data, &result);
                ppg_raw_ir_logger_log(&filtered_ir_logger, result.samples, result.sample_count);
                if (result.sample_count > 0U) {
                    monitor_ppg_message_t message;
                    memset(&message, 0, sizeof(message));
                    message.sample_count = (uint32_t)result.sample_count;
                    message.heart_rate_bpm = result.heart_rate_bpm;
                    message.heart_rate_valid = (uint32_t)result.heart_rate_valid;
                    message.spo2_percent = result.spo2_percent;
                    message.spo2_valid = (uint32_t)result.spo2_valid;
                    for (size_t j = 0; j < result.sample_count; ++j) {
                        message.samples[j].ir = result.samples[j].ir;
                        message.samples[j].red = result.samples[j].red;
                    }
                    int tx = monitor_interface_send_ppg(&iface, &message);
                    if (tx < 0 && tx != -ENOTCONN)
                        fprintf(stderr, "Socket PPG send failed: %s\n", strerror(-tx));

                    if (ppgPrintCount++ % 8 == 0) {
                        printf("SpO2: %f%%  Heart Rate: %d bpm\n", result.spo2_percent, result.heart_rate_bpm);
                    }
                }
                
            } else if (event->line_index == 1U) {
                ecg_sample_t sample;
                signal_processing_ecg_result_t result;
                int sensor_ret = ads1115_ecg_read_conversion(&ads, &sample);
                if (sensor_ret < 0) {
                    fprintf(stderr, "ADS1115 read failed: %s\n", strerror(-sensor_ret));
                    continue;
                }
                signal_processing_process_ecg(&sample, &result);
                send_ecg_batch(&iface, &ecg_message, &ecg_batch_count, &result);
                
                if (ecgPrintCount++ % 512 == 0) {
                    printf("ECG voltage: %fv\n", sample.voltage_v);
                }
            }
        }
    }

    /* Envia o lote final, mesmo que tenha menos de 32 amostras. */
    if (ecg_batch_count > 0U) {
        ecg_message.sample_count = (uint32_t)ecg_batch_count;
        ecg_message.heart_rate_bpm = 0;
        ecg_message.heart_rate_valid = 0U;
        int tx = monitor_interface_send_ecg(&iface, &ecg_message);
        if (tx < 0 && tx != -ENOTCONN)
            fprintf(stderr, "Socket ECG final send failed: %s\n", strerror(-tx));
    }

cleanup:
    ppg_raw_ir_logger_deinit(&raw_ir_logger);
    ppg_raw_ir_logger_deinit(&filtered_ir_logger);
    if (signal_processing_initialized) signal_processing_deinit();
    if (ads_initialized) ads1115_ecg_deinit(&ads);
    if (max_initialized) max30100_deinit(&max);
    if (gpio_initialized) gpio_events_close(&gpio);
    i2c_bus_close(&bus);
    monitor_interface_close(&iface);
    return ret < 0 ? 1 : 0;
}
