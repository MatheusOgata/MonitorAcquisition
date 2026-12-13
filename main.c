#include <acquisition_handler.h>
#include <app_config.h>

/**
 * @brief Program entry point.
 *
 * Builds the configuration (neutral defaults, then the configuration file
 * given as argument, then command-line options), validates it and runs the
 * acquisition.
 *
 * @param[in] argc Argument count.
 * @param[in] argv Argument vector (see appConfigPrintUsage() for the options).
 *
 * @retval 0 Clean shutdown or --help.
 * @retval 1 Missing or invalid configuration, or acquisition failure.
 */
int
main (
    int argc,
    char *argv[]
    )
{
    app_config_t config;
    int ret;

    appConfigSetDefaults(&config);

    ret = appConfigParseArgs(&config, argc, argv);
    if (ret == APP_CONFIG_HELP)
        return 0;
    if (ret < 0)
        return 1;

    if (appConfigValidate(&config) < 0) {
        appConfigPrintUsage(stderr, argv[0]);
        return 1;
    }

    return acquisitionHandlerRun(&config);
}
