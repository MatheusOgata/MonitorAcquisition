#define _POSIX_C_SOURCE 200809L

#include "app_config.h"

#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>

#define APP_CONFIG_LINE_SIZE        512U
#define APP_CONFIG_OPTION_NAME_SIZE 32U
#define APP_CONFIG_MAX_I2C_ADDRESS  0x7FU

/** Returned internally by nextOption() for an argument that is not an option. */
#define APP_CONFIG_POSITIONAL       2

/**
 * @brief Copies a string into a fixed-size buffer, rejecting truncation.
 *
 * @param[out] dest     Destination buffer.
 * @param[in]  destSize Size of @p dest in bytes.
 * @param[in]  src      NUL-terminated source string.
 *
 * @retval 0             Copied.
 * @retval -ENAMETOOLONG @p src does not fit in @p dest.
 */
static int
copyString (
    char *dest,
    size_t destSize,
    const char *src
    )
{
    size_t length = strlen(src);

    if (length >= destSize)
        return -ENAMETOOLONG;

    memcpy(dest, src, length + 1U);
    return 0;
}

/**
 * @brief Parses an unsigned number, decimal or hexadecimal ("0x" prefix).
 *
 * @param[out] dest     Receives the parsed value.
 * @param[in]  text     NUL-terminated text.
 * @param[in]  maxValue Largest accepted value.
 *
 * @retval 0       Parsed.
 * @retval -EINVAL Empty text, trailing characters, sign or value above @p maxValue.
 *
 * @note A leading zero without "x" is still decimal ("010" is ten).
 */
static int
parseUnsigned (
    unsigned int *dest,
    const char *text,
    unsigned int maxValue
    )
{
    char *end = NULL;
    unsigned long value;
    int base = 10;

    if (!isdigit((unsigned char)text[0]))
        return -EINVAL;

    if (text[0] == '0' && (text[1] == 'x' || text[1] == 'X'))
        base = 16;

    errno = 0;
    value = strtoul(text, &end, base);
    if (errno != 0 || *end != '\0' || value > maxValue)
        return -EINVAL;

    *dest = (unsigned int)value;
    return 0;
}

/**
 * @brief Parses a 7-bit I2C address.
 *
 * @param[out] dest Receives the address.
 * @param[in]  text NUL-terminated decimal or "0x" hexadecimal text.
 *
 * @retval 0       Parsed.
 * @retval -EINVAL Malformed text or address above 0x7F.
 */
static int
parseI2cAddress (
    uint8_t *dest,
    const char *text
    )
{
    unsigned int value;
    int ret = parseUnsigned(&value, text, APP_CONFIG_MAX_I2C_ADDRESS);

    if (ret < 0)
        return ret;

    *dest = (uint8_t)value;
    return 0;
}

/**
 * @brief Parses a GPIO line offset.
 *
 * @param[out] dest Receives the offset.
 * @param[in]  text NUL-terminated decimal or "0x" hexadecimal text.
 *
 * @retval 0       Parsed.
 * @retval -EINVAL Malformed text or a value reserved for "unset".
 */
static int
parseLineOffset (
    unsigned int *dest,
    const char *text
    )
{
    return parseUnsigned(dest, text, APP_CONFIG_UNSET_LINE - 1U);
}

/**
 * @brief Removes leading and trailing whitespace in place.
 *
 * @param[in,out] text Mutable NUL-terminated string.
 *
 * @return Pointer to the first non-blank character inside @p text.
 */
static char *
trim (
    char *text
    )
{
    char *end;

    while (isspace((unsigned char)*text))
        ++text;

    end = text + strlen(text);
    while (end > text && isspace((unsigned char)end[-1]))
        --end;
    *end = '\0';

    return text;
}

/**
 * @brief Applies one setting, shared by the file and command-line parsers.
 *
 * @param[in,out] config Configuration to update.
 * @param[in]     key    Setting name without leading dashes.
 * @param[in]     value  New value.
 *
 * @retval 0             Applied.
 * @retval -ENOENT       Unknown key.
 * @retval -EINVAL       Malformed value.
 * @retval -ENAMETOOLONG The value does not fit in its field.
 */
static int
appConfigSetValue (
    app_config_t *config,
    const char *key,
    const char *value
    )
{
    if (strcmp(key, "i2c-device") == 0)
        return copyString(config->i2cDevicePath, sizeof(config->i2cDevicePath), value);
    if (strcmp(key, "ppg-i2c-address") == 0)
        return parseI2cAddress(&config->ppgI2cAddress, value);
    if (strcmp(key, "ecg-i2c-address") == 0)
        return parseI2cAddress(&config->ecgI2cAddress, value);
    if (strcmp(key, "gpio-chip") == 0)
        return copyString(config->gpioChipPath, sizeof(config->gpioChipPath), value);
    if (strcmp(key, "gpio-ppg-line") == 0)
        return parseLineOffset(&config->gpioPpgLineOffset, value);
    if (strcmp(key, "gpio-ecg-line") == 0)
        return parseLineOffset(&config->gpioEcgLineOffset, value);
    if (strcmp(key, "socket") == 0)
        return copyString(config->socketPath, sizeof(config->socketPath), value);
    if (strcmp(key, "ppg-raw-log") == 0)
        return copyString(config->ppgRawLogPath, sizeof(config->ppgRawLogPath), value);
    if (strcmp(key, "ppg-filtered-log") == 0)
        return copyString(config->ppgFilteredLogPath, sizeof(config->ppgFilteredLogPath), value);

    return -ENOENT;
}

/**
 * @brief Extracts the next argument from the argument vector.
 *
 * Accepts "--name value" and "--name=value". "--help"/"-h" take no value. An
 * argument that does not start with a dash is the configuration file.
 *
 * @param[in]     argc     Argument count.
 * @param[in]     argv     Argument vector.
 * @param[in,out] index    Index of the argument to read; advanced past its value.
 * @param[out]    name     Receives the option name without leading dashes.
 * @param[in]     nameSize Size of @p name in bytes.
 * @param[out]    value    Receives a pointer into @p argv (NULL for --help).
 *
 * @retval 0                    Option read.
 * @retval APP_CONFIG_HELP      --help/-h found.
 * @retval APP_CONFIG_POSITIONAL Positional argument; @p value is that argument.
 * @retval -EINVAL              Malformed option, name too long or value missing.
 */
static int
nextOption (
    int argc,
    char *argv[],
    int *index,
    char *name,
    size_t nameSize,
    const char **value
    )
{
    const char *arg = argv[*index];
    const char *equals;
    size_t nameLength;

    if (strcmp(arg, "--help") == 0 || strcmp(arg, "-h") == 0) {
        *value = NULL;
        return APP_CONFIG_HELP;
    }

    if (arg[0] != '-') {
        *value = arg;
        return APP_CONFIG_POSITIONAL;
    }

    if (strncmp(arg, "--", 2) != 0) {
        fprintf(stderr, "Invalid option '%s'\n", arg);
        return -EINVAL;
    }

    arg += 2;
    equals = strchr(arg, '=');
    nameLength = equals ? (size_t)(equals - arg) : strlen(arg);

    if (nameLength == 0U || nameLength >= nameSize) {
        fprintf(stderr, "Invalid option '%s'\n", argv[*index]);
        return -EINVAL;
    }

    memcpy(name, arg, nameLength);
    name[nameLength] = '\0';

    if (equals) {
        *value = equals + 1;
        return 0;
    }

    if (*index + 1 >= argc) {
        fprintf(stderr, "Option '--%s' requires a value\n", name);
        return -EINVAL;
    }

    ++(*index);
    *value = argv[*index];
    return 0;
}

/**
 * @brief Prints a missing-setting error.
 *
 * @param[in] key Setting name without leading dashes.
 *
 * @return 1, so callers can add it to a counter.
 */
static int
reportMissing (
    const char *key
    )
{
    fprintf(stderr, "Missing required setting '%s'\n", key);
    return 1;
}

/**
 * @brief Fills @p config with the neutral defaults.
 *
 * Hardware and IPC settings (I2C bus and addresses, GPIO chip and lines,
 * socket path) are left unset and must be provided. Log files are disabled.
 *
 * @param[out] config Configuration to initialise.
 */
void
appConfigSetDefaults (
    app_config_t *config
    )
{
    memset(config, 0, sizeof(*config));

    config->ppgI2cAddress = APP_CONFIG_UNSET_I2C_ADDRESS;
    config->ecgI2cAddress = APP_CONFIG_UNSET_I2C_ADDRESS;
    config->gpioPpgLineOffset = APP_CONFIG_UNSET_LINE;
    config->gpioEcgLineOffset = APP_CONFIG_UNSET_LINE;
}

/**
 * @brief Loads settings from a "key = value" file.
 *
 * Blank lines and lines starting with '#' are ignored. Only the settings
 * present in the file are changed.
 *
 * @param[in,out] config Configuration to update.
 * @param[in]     path   Configuration file path.
 *
 * @retval 0       Loaded.
 * @retval -EINVAL Syntax error, unknown key or malformed value.
 * @retval <0      Negative errno from fopen().
 *
 * @note Errors are reported on stderr with the file name and line number.
 */
int
appConfigLoadFile (
    app_config_t *config,
    const char *path
    )
{
    char line[APP_CONFIG_LINE_SIZE];
    unsigned int lineNumber = 0U;
    FILE *file = fopen(path, "r");

    if (!file) {
        int err = errno;
        fprintf(stderr, "Cannot open config file '%s': %s\n", path, strerror(err));
        return -err;
    }

    while (fgets(line, sizeof(line), file)) {
        char *key;
        char *value;
        char *equals;
        int ret;

        ++lineNumber;

        if (strchr(line, '\n') == NULL && !feof(file)) {
            fprintf(stderr, "%s:%u: line too long\n", path, lineNumber);
            fclose(file);
            return -EINVAL;
        }

        key = trim(line);
        if (key[0] == '\0' || key[0] == '#')
            continue;

        equals = strchr(key, '=');
        if (!equals) {
            fprintf(stderr, "%s:%u: expected 'key = value'\n", path, lineNumber);
            fclose(file);
            return -EINVAL;
        }

        *equals = '\0';
        value = trim(equals + 1);
        key = trim(key);

        ret = appConfigSetValue(config, key, value);
        if (ret < 0) {
            fprintf(stderr, "%s:%u: invalid setting '%s'\n", path, lineNumber, key);
            fclose(file);
            return -EINVAL;
        }
    }

    fclose(file);
    return 0;
}

/**
 * @brief Applies the configuration file and the command-line options.
 *
 * The configuration file (the only positional argument) is loaded first so
 * that every option overrides it, regardless of the order on the command line.
 *
 * @param[in,out] config Configuration to update (already holding defaults).
 * @param[in]     argc   Argument count from main().
 * @param[in]     argv   Argument vector from main().
 *
 * @retval 0               Parsed.
 * @retval APP_CONFIG_HELP --help was requested; the usage was printed.
 * @retval <0              Negative errno; the problem was reported on stderr.
 */
int
appConfigParseArgs (
    app_config_t *config,
    int argc,
    char *argv[]
    )
{
    char name[APP_CONFIG_OPTION_NAME_SIZE];
    const char *value;
    const char *configFile = NULL;
    int ret;

    /* Pass 1: help and the configuration file, so the file never overrides the command line. */
    for (int i = 1; i < argc; ++i) {
        ret = nextOption(argc, argv, &i, name, sizeof(name), &value);
        if (ret == APP_CONFIG_HELP) {
            appConfigPrintUsage(stdout, argv[0]);
            return APP_CONFIG_HELP;
        }
        if (ret < 0)
            return ret;

        if (ret == APP_CONFIG_POSITIONAL) {
            if (configFile) {
                fprintf(stderr, "Only one configuration file may be given\n");
                return -EINVAL;
            }
            configFile = value;
        }
    }

    if (configFile) {
        ret = appConfigLoadFile(config, configFile);
        if (ret < 0)
            return ret;
    }

    /* Pass 2: every option overrides defaults and file values. */
    for (int i = 1; i < argc; ++i) {
        ret = nextOption(argc, argv, &i, name, sizeof(name), &value);
        if (ret < 0)
            return ret;

        if (ret == APP_CONFIG_POSITIONAL)
            continue;

        ret = appConfigSetValue(config, name, value);
        if (ret == -ENOENT) {
            fprintf(stderr, "Unknown option '--%s'\n", name);
            appConfigPrintUsage(stderr, argv[0]);
            return -EINVAL;
        }
        if (ret < 0) {
            fprintf(stderr, "Invalid value '%s' for option '--%s'\n", value, name);
            return -EINVAL;
        }
    }

    return 0;
}

/**
 * @brief Checks that the configuration is complete and usable.
 *
 * @param[in] config Configuration to check.
 *
 * @retval 0       Valid.
 * @retval -EINVAL A required setting is missing or empty, or the PPG and ECG
 *                 roles share a GPIO line or an I2C address.
 *
 * @note Every problem is reported on stderr. Log paths may be empty: that
 *       disables the corresponding log.
 */
int
appConfigValidate (
    const app_config_t *config
    )
{
    int errors = 0;

    if (config->i2cDevicePath[0] == '\0')
        errors += reportMissing("i2c-device");
    if (config->ppgI2cAddress == APP_CONFIG_UNSET_I2C_ADDRESS)
        errors += reportMissing("ppg-i2c-address");
    if (config->ecgI2cAddress == APP_CONFIG_UNSET_I2C_ADDRESS)
        errors += reportMissing("ecg-i2c-address");
    if (config->gpioChipPath[0] == '\0')
        errors += reportMissing("gpio-chip");
    if (config->gpioPpgLineOffset == APP_CONFIG_UNSET_LINE)
        errors += reportMissing("gpio-ppg-line");
    if (config->gpioEcgLineOffset == APP_CONFIG_UNSET_LINE)
        errors += reportMissing("gpio-ecg-line");
    if (config->socketPath[0] == '\0')
        errors += reportMissing("socket");

    if (errors > 0)
        return -EINVAL;

    if (config->gpioPpgLineOffset == config->gpioEcgLineOffset) {
        fprintf(stderr, "gpio-ppg-line and gpio-ecg-line must be different\n");
        return -EINVAL;
    }

    if (config->ppgI2cAddress == config->ecgI2cAddress) {
        fprintf(stderr, "ppg-i2c-address and ecg-i2c-address must be different\n");
        return -EINVAL;
    }

    return 0;
}

/**
 * @brief Prints the supported options and the configuration file argument.
 *
 * @param[in] out     Stream to print to.
 * @param[in] program Program name shown in the usage line.
 */
void
appConfigPrintUsage (
    FILE *out,
    const char *program
    )
{
    fprintf(out,
            "Usage: %s [options] [CONFIG_FILE]\n"
            "\n"
            "CONFIG_FILE holds 'key = value' lines ('#' starts a comment) using the\n"
            "option names below without the dashes. Options override the file.\n"
            "\n"
            "Required settings (no built-in value):\n"
            "  --i2c-device PATH        I2C bus device\n"
            "  --ppg-i2c-address ADDR   PPG sensor 7-bit I2C address (decimal or 0x..)\n"
            "  --ecg-i2c-address ADDR   ECG converter 7-bit I2C address (decimal or 0x..)\n"
            "  --gpio-chip PATH         GPIO chip device\n"
            "  --gpio-ppg-line N        PPG data-ready line offset\n"
            "  --gpio-ecg-line N        ECG data-ready line offset\n"
            "  --socket PATH            AF_UNIX socket path the Qt client connects to\n"
            "\n"
            "Optional settings:\n"
            "  --ppg-raw-log PATH       Raw IR CSV log         (default: disabled)\n"
            "  --ppg-filtered-log PATH  Filtered IR CSV log    (default: disabled)\n"
            "  -h, --help               Show this help\n",
            program);
}
