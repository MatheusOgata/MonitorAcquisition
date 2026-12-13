#ifndef ACQUISITION_HANDLER_H
#define ACQUISITION_HANDLER_H

#include "app_config.h"

/** @brief Runs the acquisition loop until SIGINT/SIGTERM or a fatal error. */
int
acquisitionHandlerRun (
    const app_config_t *config
    );

#endif
