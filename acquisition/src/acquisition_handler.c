#include "acquisition_handler.h"
#include "i2c_bus.h"
#include "gpio_events.h"
#include "max30100.h"
#include "ads1115.h"
#include "ppg_processing.h"
#include "ecg_processing.h"
#include "monitor_interface.h"
#include "ppg_raw_ir_logger.h"

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>

#define ACQUISITION_EVENT_BUFFER_SIZE 32U

/* Label under which this program requests the GPIO lines (shown by gpioinfo). */
#define ACQUISITION_GPIO_CONSUMER "monitor-acquisition"

/**
 * @brief Everything the acquisition owns: devices, sockets, loggers and the
 *        flags telling which of them must be released on shutdown.
 */
typedef struct {
    i2c_bus_t bus;
    gpio_events_t gpio;
    max30100_t max;
    ads1115_ecg_t ads;
    monitor_interface_t iface;
    ppg_raw_ir_logger_t rawIrLogger;
    ppg_raw_ir_logger_t filteredIrLogger;
    int maxInitialized;
    int adsInitialized;
    int gpioInitialized;
    int processingInitialized;
    uint32_t ecgPrintCount;
    uint32_t ppgPrintCount;
    } acquisition_context_t;

static volatile sig_atomic_t gRunning = 1;

/**
 * @brief SIGINT/SIGTERM handler that requests the main loop to stop.
 *
 * @param[in] signo Received signal number (unused).
 *
 * @note Only touches a sig_atomic_t flag, so it is async-signal-safe.
 */
static void
stopHandler (
    int signo
    )
{
    (void)signo;
    gRunning = 0;
}

/**
 * @brief Reports a failed step on stderr and passes the result through.
 *
 * @param[in] step Short description of the step, e.g. "I2C open".
 * @param[in] ret  Result of the step (0 or negative errno).
 *
 * @return @p ret, unchanged.
 */
static int
reportFailure (
    const char *step,
    int ret
    )
{
    if (ret < 0)
        fprintf(stderr, "%s failed: %s\n", step, strerror(-ret));
    return ret;
}

/**
 * @brief Opens the socket, I2C bus and GPIO lines, then starts the sensors
 *        and the processing.
 *
 * @param[in,out] ctx    Context to fill; must be zero/-1 initialised.
 * @param[in]     config Validated configuration.
 *
 * @retval 0  Everything is running.
 * @retval <0 Negative errno of the step that failed.
 *
 * @note Stops at the first failure. Whatever was acquired up to then is
 *       recorded in @p ctx, so acquisitionStop() can always be called.
 */
static int
acquisitionStart (
    acquisition_context_t *ctx,
    const app_config_t *config
    )
{
    int ret;

    ret = reportFailure("Socket init",
                        monitorInterfaceInit(&ctx->iface, config->socketPath));
    if (ret < 0)
        return ret;

    ret = reportFailure("I2C open",
                        i2cBusOpen(&ctx->bus, config->i2cDevicePath));
    if (ret < 0)
        return ret;

    ret = reportFailure("GPIO event init",
                        gpioEventsInit(&ctx->gpio, config->gpioChipPath,
                                       config->gpioPpgLineOffset,
                                       config->gpioEcgLineOffset,
                                       ACQUISITION_GPIO_CONSUMER));
    if (ret < 0)
        return ret;
    ctx->gpioInitialized = 1;

    ret = reportFailure("MAX30100 init",
                        max30100Init(&ctx->max, &ctx->bus, config->ppgI2cAddress));
    if (ret < 0)
        return ret;
    ctx->maxInitialized = 1;

    ret = reportFailure("ADS1115 init",
                        ads1115EcgInit(&ctx->ads, &ctx->bus, config->ecgI2cAddress));
    if (ret < 0)
        return ret;
    ctx->adsInitialized = 1;

    ret = reportFailure("MAX30100 start", max30100Start(&ctx->max));
    if (ret < 0)
        return ret;

    ret = reportFailure("ADS1115 start", ads1115EcgStart(&ctx->ads));
    if (ret < 0)
        return ret;

    ppgProcessingInit();
    ecgProcessingInit();
    ctx->processingInitialized = 1;
    if (config->ppgRawLogPath[0] != '\0')
        ppgRawIrLoggerInit(&ctx->rawIrLogger, config->ppgRawLogPath);
    if (config->ppgFilteredLogPath[0] != '\0')
        ppgRawIrLoggerInit(&ctx->filteredIrLogger, config->ppgFilteredLogPath);
    fprintf(stderr, "IPC Unix socket listening at %s\n", config->socketPath);
    return 0;
}

/**
 * @brief Releases everything recorded in the context.
 *
 * @param[in,out] ctx Context filled by acquisitionStart().
 *
 * @note Safe after a partial start and safe to call more than once.
 */
static void
acquisitionStop (
    acquisition_context_t *ctx
    )
{
    ppgRawIrLoggerDeinit(&ctx->rawIrLogger);
    ppgRawIrLoggerDeinit(&ctx->filteredIrLogger);
    if (ctx->processingInitialized) {
        ppgProcessingDeinit();
        ecgProcessingDeinit();
        ctx->processingInitialized = 0;
    }
    if (ctx->adsInitialized) {
        ads1115EcgDeinit(&ctx->ads);
        ctx->adsInitialized = 0;
    }
    if (ctx->maxInitialized) {
        max30100Deinit(&ctx->max);
        ctx->maxInitialized = 0;
    }
    if (ctx->gpioInitialized) {
        gpioEventsClose(&ctx->gpio);
        ctx->gpioInitialized = 0;
    }
    i2cBusClose(&ctx->bus);
    monitorInterfaceClose(&ctx->iface);
}

/**
 * @brief Handles a PPG data-ready event: reads the MAX30100 FIFO, processes
 *        the samples, logs them and streams them to the client.
 *
 * @param[in,out] ctx Running context.
 *
 * @note A failed FIFO read is reported on stderr and the event is dropped.
 */
static void
handlePpgEvent (
    acquisition_context_t *ctx
    )
{
    max30100_data_t data;
    ppg_processing_result_t result;
    int ret;

    memset(&data, 0, sizeof(data));
    ret = max30100ReadFifo(&ctx->max, &data);
    if (ret < 0) {
        fprintf(stderr, "MAX30100 FIFO read failed: %s\n", strerror(-ret));
        return;
    }
    ppgRawIrLoggerLog(&ctx->rawIrLogger, data.samples, data.sampleCount);
    ppgProcessingProcess(&data, &result);
    ppgRawIrLoggerLog(&ctx->filteredIrLogger, result.samples, result.sampleCount);
    if (result.sampleCount == 0U)
        return;

    ret = monitorInterfaceSendPpg(&ctx->iface, &result);
    if (ret < 0 && ret != -ENOTCONN)
        fprintf(stderr, "Socket PPG send failed: %s\n", strerror(-ret));

    if (ctx->ppgPrintCount++ % 8 == 0)
        printf("SpO2: %f%%  Heart Rate: %d bpm\n", result.spo2Percent, result.heartRateBpm);
}

/**
 * @brief Handles an ECG data-ready event: reads the ADS1115 conversion,
 *        processes it and streams it to the client in batches.
 *
 * @param[in,out] ctx Running context.
 *
 * @note A failed read is reported on stderr and the event is dropped.
 */
static void
handleEcgEvent (
    acquisition_context_t *ctx
    )
{
    ecg_sample_t sample;
    ecg_processing_result_t result;
    int ret;

    ret = ads1115EcgReadConversion(&ctx->ads, &sample);
    if (ret < 0) {
        fprintf(stderr, "ADS1115 read failed: %s\n", strerror(-ret));
        return;
    }
    ecgProcessingProcess(&sample, &result);
    ret = monitorInterfaceSendEcg(&ctx->iface, &result);
    if (ret < 0 && ret != -ENOTCONN)
        fprintf(stderr, "Socket ECG send failed: %s\n", strerror(-ret));

    if (ctx->ecgPrintCount++ % 512 == 0)
        printf("ECG voltage: %fv\n", sample.voltageV);
}

/**
 * @brief Serves GPIO data-ready events until stopped or a fatal error.
 *
 * @param[in,out] ctx Context started by acquisitionStart().
 *
 * @return Result of the last GPIO wait: negative errno on error, otherwise
 *         0 or more.
 *
 * @note The Qt client is accepted when it connects; this never blocks the
 *       acquisition.
 * @note The final partial ECG batch is sent before returning, even if it
 *       holds fewer samples than a full batch.
 */
static int
acquisitionLoop (
    acquisition_context_t *ctx
    )
{
    gpio_event_t eventBuffer[ACQUISITION_EVENT_BUFFER_SIZE];
    int ret = 0;
    int tx;

    while (gRunning) {
        int clientRet = monitorInterfacePoll(&ctx->iface);
        if (clientRet < 0)
            fprintf(stderr, "Socket accept failed: %s\n", strerror(-clientRet));

        ret = gpioEventsWait(&ctx->gpio, -1, eventBuffer,
                             ACQUISITION_EVENT_BUFFER_SIZE);
        if (ret == -EINTR)
            continue;
        if (ret < 0) {
            fprintf(stderr, "GPIO wait failed: %s\n", strerror(-ret));
            break;
        }

        for (int i = 0; i < ret; ++i) {
            switch (gpioEventsGetId(&eventBuffer[i])) {
            case GPIO_EVENT_PPG_DATA_READY:
                handlePpgEvent(ctx);
                break;
            case GPIO_EVENT_ECG_DATA_READY:
                handleEcgEvent(ctx);
                break;
            default:
                break;
            }
        }
    }

    tx = monitorInterfaceFlushEcg(&ctx->iface);
    if (tx < 0 && tx != -ENOTCONN)
        fprintf(stderr, "Socket ECG final send failed: %s\n", strerror(-tx));
    return ret;
}

/**
 * @brief Runs the acquisition: initialises the hardware, then serves
 *        GPIO data-ready events until stopped.
 *
 * Flow: open socket, I2C bus and GPIO lines; start the MAX30100 (PPG) and
 * ADS1115 (ECG); on each GPIO event read the sensor, process the samples and
 * stream them to the Qt client. Everything is released on exit.
 *
 * @param[in] config Validated configuration (devices, GPIO lines, socket and
 *                   log paths).
 *
 * @retval 0 Clean shutdown.
 * @retval 1 Initialisation or runtime error.
 *
 * @note GPIO events are dispatched by gpioEventsGetId(): PPG data ready is the
 *       MAX30100 and ECG data ready is the ADS1115.
 * @note A log whose configured path is empty is not created.
 */
int
acquisitionHandlerRun (
    const app_config_t *config
    )
{
    acquisition_context_t ctx = {
        .bus = { .fd = -1, .devicePath = NULL },
        .iface = { .serverFd = -1, .clientFd = -1 }
    };
    int ret;

    signal(SIGINT, stopHandler);
    signal(SIGTERM, stopHandler);

    ret = acquisitionStart(&ctx, config);
    if (ret == 0)
        ret = acquisitionLoop(&ctx);
    acquisitionStop(&ctx);
    return ret < 0 ? 1 : 0;
}
