#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>

#include <errno.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>

namespace
{

constexpr bool is_digit(char c)
{
	return c >= '0' && c <= '9';
}

constexpr int parse_pin(const char *&text)
{
	if (!is_digit(*text)) {
		return -1;
	}

	int pin = 0;

	while (is_digit(*text)) {
		pin = pin * 10 + (*text++ - '0');

		if (pin > 15) {
			return -1;
		}
	}

	return pin;
}

constexpr uint16_t parse_pins(const char *text)
{
	uint16_t pins = 0;

	do {
		const int first = parse_pin(text);
		const int last = *text == '-' ? parse_pin(++text) : first;

		if (first < 0 || last < first) {
			return 0;
		}

		for (int pin = first; pin <= last; ++pin) {
			pins |= 1u << pin;
		}

		if (*text == '\0') {
			return pins;
		}
	} while (*text++ == ',');

	return 0;
}

static_assert(parse_pins("7") == 0x0080 && parse_pins("1,2,5") == 0x0026);
static_assert(parse_pins("0-11,15") == 0x8fff && parse_pins("0-15") == 0xffff);
static_assert(parse_pins("1,1-2") == 0x0006);
static_assert(parse_pins("") == 0 && parse_pins("1,") == 0 && parse_pins("1,,2") == 0);
static_assert(parse_pins("2-1") == 0 && parse_pins("15-16") == 0 && parse_pins("7x") == 0);

int parse_number(const char *text, int min, int max, bool allow_hex = false)
{
	if (!is_digit(*text)) {
		return -1;
	}

	const bool hex = allow_hex && text[0] == '0' && (text[1] == 'x' || text[1] == 'X');
	char *end = nullptr;
	errno = 0;
	const long value = strtol(text, &end, hex ? 16 : 10);
	return errno == 0 && *end == '\0' && value >= min && value <= max ? static_cast<int>(value) : -1;
}

int usage(const char *reason)
{
	if (reason) {
		PX4_ERR("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		"Read pin levels or write a pin's output latch on a board-managed IO expander.\n"
		"Saluki Pro: I2C2 at 0x74; DR board: I2C5 at 0x74, 0x75 and 0x76.\n"
		"Writes leave pin direction unchanged; a pin configured as input is not driven.\n"
		"Use writes only on a bench from a local console. Verify pin routing before writing.");
	PRINT_MODULE_USAGE_NAME("ioexp", "command");
	PRINT_MODULE_USAGE_COMMAND_DESCR("read", "Read selected pin levels and directions");
	PRINT_MODULE_USAGE_COMMAND_DESCR("write", "Set a pin's output latch to 0 or 1");
	PRINT_MODULE_USAGE_PARAM_INT('b', 0, 1, INT_MAX, "I2C bus number", false);
	PRINT_MODULE_USAGE_PARAM_STRING('a', nullptr, nullptr, "7-bit I2C address (decimal or hex)", false);
	PRINT_MODULE_USAGE_PARAM_INT('s', 400, 1, INT_MAX, "Expected bus speed in kHz; does not change it", true);
	PRINT_MODULE_USAGE_PARAM_STRING('p', "0-15", nullptr, "Read: pins/ranges (e.g. 0-11,15); write: one pin", true);
	PRINT_MODULE_USAGE_ARG("<0|1>", "Required for write only; specify after the options", true);
	return reason ? 1 : 0;
}

} // namespace

extern "C" __EXPORT int ioexp_main(int argc, char *argv[])
{
	if (argc == 2 && (!strcmp(argv[1], "-h") || !strcmp(argv[1], "help"))) {
		return usage(nullptr);
	}

	const bool write = argc > 1 && !strcmp(argv[1], "write");

	if (!write && (argc < 2 || strcmp(argv[1], "read"))) {
		return usage("expected read or write");
	}

	const int options_end = argc - (write ? 1 : 0);

	if (options_end < 2 || options_end % 2 != 0) {
		return usage("expected option/value pairs and a final 0 or 1 for write");
	}

	int bus = -1;
	int address = -1;
	int speed = 400;
	const char *pin_arg = nullptr;

	for (int i = 2; i < options_end; i += 2) {
		const char *arg = argv[i + 1];

		if (!strcmp(argv[i], "-b")) {
			bus = parse_number(arg, 1, INT_MAX);

			if (bus < 0) {
				return usage("invalid I2C bus number");
			}

		} else if (!strcmp(argv[i], "-a")) {
			address = parse_number(arg, 0x08, 0x77, true);

			if (address < 0) {
				return usage("invalid 7-bit I2C address");
			}

		} else if (!strcmp(argv[i], "-s")) {
			speed = parse_number(arg, 1, INT_MAX);

			if (speed < 0) {
				return usage("invalid I2C speed in kHz");
			}

		} else if (!strcmp(argv[i], "-p")) {
			pin_arg = arg;

		} else {
			return usage("unknown option");
		}
	}

	if (bus < 0 || address < 0) {
		return usage("-b and -a are required");
	}

	int ret;

	if (write) {
		const int pin = pin_arg ? parse_pin(pin_arg) : -1;
		const char *value = argv[options_end];

		if (pin < 0 || *pin_arg != '\0' || (strcmp(value, "0") && strcmp(value, "1"))) {
			return usage("write requires one pin (0-15) and a value of 0 or 1");
		}

		ret = board_ioexp_write(bus, address, speed, pin, *value == '1');

	} else {
		const uint16_t pins = pin_arg ? parse_pins(pin_arg) : 0xffff;

		if (!pins) {
			return usage("invalid pin list");
		}

		uint16_t levels;
		uint16_t inputs;
		ret = board_ioexp_read(bus, address, speed, pins, &levels, &inputs);

		if (ret == 0) {
			for (int pin = 0; pin < 16; ++pin) {
				if (pins & (1u << pin)) {
					PX4_INFO_RAW("%d=%d (%s)\n", pin, (levels >> pin) & 1,
						     (inputs & (1u << pin)) ? "input" : "output");
				}
			}
		}
	}

	if (ret < 0) {
		PX4_ERR("%s I2C%d 0x%02x at %d kHz failed: %s (%d)",
			argv[1], bus, address, speed, strerror(-ret), -ret);
		return 1;
	}

	return 0;
}
