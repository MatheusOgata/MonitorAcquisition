#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>
#include <stdio.h>

/*
 * Runtime configuration of the hardware interfaces and log outputs.
 *
 * The program has no built-in knowledge of the board it runs on: the I2C bus,
 * GPIO chip, data-ready lines, sensor I2C addresses and the IPC socket path
 * must be supplied, as a configuration file and/or command-line options.
 *
 * Precedence (lowest to highest):
 *   1. defaults: none for the required settings; log files are disabled;
 *   2. the configuration file given as the positional argument
 *      (key = value lines, '#' starts a comment line);
 *   3. command-line options.
 *
 * Every setting has the same name as a command-line option and as a
 * configuration file key (the file key has no leading dashes), e.g.
 *   --i2c-device /dev/i2c-1      <->      i2c-device = /dev/i2c-1
 */

#define APP_CONFIG_PATH_SIZE        256U
#define APP_CONFIG_SOCKET_PATH_SIZE 108U    /* sizeof(sockaddr_un.sun_path) */

/** Marks a GPIO line offset that was not provided. */
#define APP_CONFIG_UNSET_LINE       (~0U)

/** Marks an I2C address that was not provided (valid 7-bit addresses are 0x00-0x7F). */
#define APP_CONFIG_UNSET_I2C_ADDRESS 0xFFU

/** Returned by appConfigParseArgs() when --help was requested. */
#define APP_CONFIG_HELP 1

/**
 * @brief Hardware interfaces and log outputs used by the acquisition.
 */
typedef struct {
    char i2cDevicePath[APP_CONFIG_PATH_SIZE];                   /**< I2C bus device node (required). */
    uint8_t ppgI2cAddress;                                      /**< 7-bit I2C address of the PPG sensor (required). */
    uint8_t ecgI2cAddress;                                      /**< 7-bit I2C address of the ECG converter (required). */
    char gpioChipPath[APP_CONFIG_PATH_SIZE];                    /**< GPIO chip device node (required). */
    unsigned int gpioPpgLineOffset;                             /**< Line signalling PPG data ready (required). */
    unsigned int gpioEcgLineOffset;                             /**< Line signalling ECG data ready (required). */
    char socketPath[APP_CONFIG_SOCKET_PATH_SIZE];               /**< AF_UNIX socket path for the Qt client (required). */
    char ppgRawLogPath[APP_CONFIG_PATH_SIZE];                   /**< Raw IR CSV log; empty disables it. */
    char ppgFilteredLogPath[APP_CONFIG_PATH_SIZE];              /**< Filtered IR CSV log; empty disables it. */
    } app_config_t;

/** @brief Fills @p config with the neutral defaults; hardware settings are left unset. */
void
appConfigSetDefaults (
    app_config_t *config
    );

/** @brief Loads settings from a key = value file over the current values. */
int
appConfigLoadFile (
    app_config_t *config,
    const char *path
    );

/** @brief Applies the configuration file argument and the command-line options to @p config. */
int
appConfigParseArgs (
    app_config_t *config,
    int argc,
    char *argv[]
    );

/** @brief Checks that every required setting was provided and that the configuration is usable. */
int
appConfigValidate (
    const app_config_t *config
    );

/** @brief Prints the supported options and the configuration file argument. */
void
appConfigPrintUsage (
    FILE *out,
    const char *program
    );

#endif
