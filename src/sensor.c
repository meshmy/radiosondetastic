// SPDX-License-Identifier: MIT

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/time_units.h>

#include "drivers/adc.h"
#include "drivers/leds.h"
#include "sensor.h"
#include "console_cmd.h"

LOG_MODULE_REGISTER(sensor);

/* T1/T2, 20k/332k refs, and a humidity sensor multiplex onto one bus into LMV761 (U9) -IN. Prior
 * edge-capture/sweep diagnostics came back negative. */
static const struct gpio_dt_spec sensor_u2 =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), sensor_u2_gpios);
static const struct gpio_dt_spec sensor_u3 =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), sensor_u3_gpios);
static const struct gpio_dt_spec sensor_u4 =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), sensor_u4_gpios);
static const struct gpio_dt_spec sensor_u5 =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), sensor_u5_gpios);
static const struct gpio_dt_spec sensor_u7 =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), sensor_u7_gpios);
static const struct gpio_dt_spec sensor_u8_a =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), sensor_u8_a_gpios);
static const struct gpio_dt_spec sensor_u6_a0 =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), sensor_u6_a0_gpios);
static const struct gpio_dt_spec sensor_u9_out =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), sensor_u9_out_gpios);
static const struct gpio_dt_spec sensor_pb15 =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), sensor_pb15_gpios);

/* All 7 switch-control lines are driven push-pull, not floating -- CMOS inputs where a float risks
 * an indeterminate throw. Used unconditionally by sensor_init()'s safety-park loop. */
static const struct gpio_dt_spec *const sensor_output_pins[] = {
	&sensor_u2, &sensor_u3, &sensor_u4, &sensor_u5, &sensor_u7, &sensor_u8_a, &sensor_u6_a0,
};

#if defined(CONFIG_APP_SENSOR_DEBUG)

/* Every element drives exactly one of U2/U3/U4/U5/U7 high, rest low, with u8_a/u6_a0 both 0;
 * u6_a0 held low defensively in case a prior humidity selection left it mid-transition */
struct sensor_element {
	const char *name;
	const struct gpio_dt_spec *select;
};

static const struct gpio_dt_spec *const sensor_select_pins[] = {
	&sensor_u2, &sensor_u3, &sensor_u4, &sensor_u5, &sensor_u7,
};

static const struct sensor_element sensor_elements[] = {
	{"t2", &sensor_u2},   {"20k", &sensor_u3}, {"t1", &sensor_u4},
	{"332k", &sensor_u5}, {"hum", &sensor_u7},
};

/* Every independently-driveable switch line, one bit each (bits 0-3 = u2/u3/u4/u5, bit4 = u7,
 * bit5 = u8_a, bit6 = u6_a0); drives a single element (or none, for `park`) at a time */
static void sensor_drive_mask(uint8_t mask)
{
	for (size_t i = 0; i < ARRAY_SIZE(sensor_select_pins); i++) {
		gpio_pin_set_dt(sensor_select_pins[i], (mask >> i) & 1);
	}
	gpio_pin_set_dt(&sensor_u8_a, (mask >> 5) & 1);
	gpio_pin_set_dt(&sensor_u6_a0, (mask >> 6) & 1);
}

static void sensor_drive_selects(const struct gpio_dt_spec *selected)
{
	uint8_t mask = 0;

	for (size_t i = 0; i < ARRAY_SIZE(sensor_select_pins); i++) {
		if (sensor_select_pins[i] == selected) {
			mask |= BIT(i);
		}
	}
	sensor_drive_mask(mask);
}

static void sensor_select_element(const struct sensor_element *el)
{
	sensor_drive_selects(el->select);
}

static void sensor_park(void)
{
	sensor_drive_selects(NULL);
}

/* Floating-pin check: an ADC/GPIO reading alone can't distinguish floating from driven. Pulling
 * PA12 up then down and comparing settles it -- same level either way means actively driven. */
static void sensor_cmd_float(void)
{
	int up, down;

	gpio_pin_configure_dt(&sensor_u9_out, GPIO_INPUT | GPIO_PULL_UP);
	k_busy_wait(1000);
	up = gpio_pin_get_dt(&sensor_u9_out);

	gpio_pin_configure_dt(&sensor_u9_out, GPIO_INPUT | GPIO_PULL_DOWN);
	k_busy_wait(1000);
	down = gpio_pin_get_dt(&sensor_u9_out);

	gpio_pin_configure_dt(&sensor_u9_out, GPIO_INPUT);

	LOG_INF("pa12 (u9 out): pull-up reads %d, pull-down reads %d -- %s", up, down,
		(up == down) ? "DC-driven by the IC" : "FLOATING (AC-coupled or NC)");
}

/* PA12/PB15 share one passive off U9 pin 4 (OUT), not a direct short -- current-limited, so
 * briefly driving them as outputs to time recovery against OUT's own driver is safe. */
#define SENSOR_EXCITE_PULSE_US  5
#define SENSOR_EXCITE_WINDOW_US 2000
#define SENSOR_EXCITE_SETTLE_US 2000

static void sensor_excite_pin(const struct gpio_dt_spec *pin, const char *label)
{
	uint32_t start, max_cycles, elapsed;
	int baseline, drive_level;

	gpio_pin_configure_dt(pin, GPIO_INPUT);
	k_busy_wait(50);
	baseline = gpio_pin_get_dt(pin);
	drive_level = !baseline;

	gpio_pin_configure_dt(pin, GPIO_OUTPUT);
	gpio_pin_set_dt(pin, drive_level);
	k_busy_wait(SENSOR_EXCITE_PULSE_US);
	gpio_pin_configure_dt(pin, GPIO_INPUT);

	start = k_cycle_get_32();
	max_cycles = k_us_to_cyc_ceil32(SENSOR_EXCITE_WINDOW_US);
	while ((elapsed = k_cycle_get_32() - start) < max_cycles) {
		if (gpio_pin_get_dt(pin) == baseline) {
			LOG_INF("  %s: baseline=%d pulse->%d recovered in %u us", label, baseline,
				drive_level, k_cyc_to_us_floor32(elapsed));
			return;
		}
	}
	LOG_INF("  %s: baseline=%d pulse->%d NOT recovered within %d us (final=%d)", label,
		baseline, drive_level, SENSOR_EXCITE_WINDOW_US, gpio_pin_get_dt(pin));
}

static void sensor_excite_state(const char *state_name)
{
	k_busy_wait(SENSOR_EXCITE_SETTLE_US);
	LOG_INF("-- %s --", state_name);
	sensor_excite_pin(&sensor_u9_out, "pa12");
	sensor_excite_pin(&sensor_pb15, "pb15");
}

/* Drives PA12/PB15 against U9's OUT and times recovery, per element -- varying recovery would
 * be new evidence of coupling into OUT; constant fast recovery confirms OUT simply wins. */
static void sensor_cmd_excite(void)
{
	sensor_park();
	sensor_excite_state("park");

	for (size_t i = 0; i < ARRAY_SIZE(sensor_elements); i++) {
		const struct sensor_element *el = &sensor_elements[i];

		sensor_select_element(el);
		sensor_excite_state(el->name);
	}

	sensor_park();
}

static void sensor_cmd_list(void)
{
	LOG_INF("elements (plan Sec.4c steps 13-14):");
	for (size_t i = 0; i < ARRAY_SIZE(sensor_elements); i++) {
		const struct sensor_element *el = &sensor_elements[i];

		LOG_INF("  %-4s -> select port=%s pin=%d high, rest low", el->name,
			el->select->port->name, el->select->pin);
	}
	LOG_INF("  ('hum' sequencing is derived from the trace worksheet, not physically "
		"verified -- treat as experimental)");
}

static int sensor_cmd(const char *args)
{
	char buf[32];
	char *saveptr;
	char *sub;

	args = console_args_trim(args);

	strncpy(buf, args, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';

	sub = strtok_r(buf, " ", &saveptr);

	if (sub == NULL || strcmp(sub, "list") == 0) {
		sensor_cmd_list();
	} else if (strcmp(sub, "float") == 0) {
		sensor_cmd_float();
	} else if (strcmp(sub, "excite") == 0) {
		sensor_cmd_excite();
	} else if (strcmp(sub, "park") == 0) {
		sensor_park();
		LOG_INF("all elements deselected");
	} else {
		LOG_WRN("usage: sensor list | float | excite | park");
		return -EINVAL;
	}
	return 0;
}

CONSOLE_CMD_REGISTER(sensor, sensor_cmd, "list | float | excite | park");

#endif /* CONFIG_APP_SENSOR_DEBUG */

void sensor_init(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(sensor_output_pins); i++) {
		if (!gpio_is_ready_dt(sensor_output_pins[i])) {
			LOG_ERR("GPIO not ready (port=%s pin=%d)",
				sensor_output_pins[i]->port->name, sensor_output_pins[i]->pin);
			leds_report_boot_error();
			continue;
		}
		gpio_pin_configure_dt(sensor_output_pins[i], GPIO_OUTPUT_INACTIVE);
	}

	if (!gpio_is_ready_dt(&sensor_u9_out)) {
		LOG_ERR("comparator output GPIO not ready");
		leds_report_boot_error();
	} else {
		gpio_pin_configure_dt(&sensor_u9_out, GPIO_INPUT);
	}

	if (!gpio_is_ready_dt(&sensor_pb15)) {
		LOG_ERR("PB15 GPIO not ready");
		leds_report_boot_error();
	} else {
		gpio_pin_configure_dt(&sensor_pb15, GPIO_INPUT);
	}

#if defined(CONFIG_APP_SENSOR_DEBUG)
	LOG_INF("sensor front-end ready -- 'sensor list' for elements, 'sensor float' to check "
		"PA12, 'sensor excite' to probe PA12/PB15 recovery, 'sensor park' to deselect");
#else
	LOG_DBG("sensor front-end GPIOs parked (CONFIG_APP_SENSOR_DEBUG=n, no console command)");
#endif
}
