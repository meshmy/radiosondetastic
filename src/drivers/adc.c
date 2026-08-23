// SPDX-License-Identifier: MIT

#include <inttypes.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>

#include "adc.h"
#include "leds.h"

LOG_MODULE_REGISTER(adc);

/* ADC test (plan §4 step 6): PA0 = battery voltage, PB1 = current sense (order matches
 * zephyr,user's io-channels). Polled via k_timer/workqueue, avoiding a second thread stack. */
#define DT_SPEC_AND_COMMA(node_id, prop, idx) ADC_DT_SPEC_GET_BY_IDX(node_id, idx),

static const struct adc_dt_spec adc_channels[] = {
	DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), io_channels, DT_SPEC_AND_COMMA)};

/* PA1 and PB0 are NOT free pins -- confirmed shorted to PA11 (sensor.c's u6_a0) on the PCB.
 * Reading them here is fine (high-impedance), but never drive either as a GPIO output. */
static const char *const adc_names[] = {
	"battery voltage (PA0)",
	"battery current sense (PB1)",
	"PA1 (in1, == PA11/u6_a0)",
	"PB0 (in8, == PA11/u6_a0)",
	"PC1 (in11)",
	"PC2 (in12)",
	"PC4 (in14)",
	"PC5 (in15)",
};

BUILD_ASSERT(ARRAY_SIZE(adc_channels) == ARRAY_SIZE(adc_names));
BUILD_ASSERT(ARRAY_SIZE(adc_channels) >= ADC_KNOWN_CHANNELS);

// Probe channels (plan Sec.4 step 5) -- read on demand, never polled
size_t adc_probe_count(void)
{
	return ARRAY_SIZE(adc_channels) - ADC_KNOWN_CHANNELS;
}

const char *adc_probe_name(size_t idx)
{
	if (idx >= adc_probe_count()) {
		return NULL;
	}
	return adc_names[ADC_KNOWN_CHANNELS + idx];
}

/* Shared by adc_probe_mv()/adc_known_mv() -- both are a single blocking adc_read_dt() plus the
 * same raw-to-millivolts fallback, just against a different index */
static int adc_read_mv(const struct adc_dt_spec *spec, int32_t *out_mv)
{
	uint16_t raw;
	struct adc_sequence sequence = {
		.buffer = &raw,
		.buffer_size = sizeof(raw),
	};
	int err;

	(void)adc_sequence_init_dt(spec, &sequence);
	err = adc_read_dt(spec, &sequence);
	if (err < 0) {
		return err;
	}

	*out_mv = raw;
	if (adc_raw_to_millivolts_dt(spec, out_mv) < 0) {
		*out_mv = raw;
	}
	return 0;
}

int adc_probe_mv(size_t idx, int32_t *out_mv)
{
	if (idx >= adc_probe_count()) {
		return -EINVAL;
	}
	return adc_read_mv(&adc_channels[ADC_KNOWN_CHANNELS + idx], out_mv);
}

int adc_known_mv(size_t idx, int32_t *out_mv)
{
	if (idx >= ADC_KNOWN_CHANNELS) {
		return -EINVAL;
	}
	return adc_read_mv(&adc_channels[idx], out_mv);
}

static void adc_poll_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	uint16_t raw;
	struct adc_sequence sequence = {
		.buffer = &raw,
		.buffer_size = sizeof(raw),
	};

	for (size_t i = 0; i < ADC_KNOWN_CHANNELS; i++) {
		int err;
		int32_t val_mv;

		(void)adc_sequence_init_dt(&adc_channels[i], &sequence);

		err = adc_read_dt(&adc_channels[i], &sequence);
		if (err < 0) {
			/* Background/deferred producer (2s poll timer) -- AGENTS.md's console
			 * protocol prefixes every such line with '#' */
			printk("#");
			LOG_ERR("%s: read failed (%d)", adc_names[i], err);
			continue;
		}

		val_mv = raw;
		err = adc_raw_to_millivolts_dt(&adc_channels[i], &val_mv);
		// No '#' prefix: both branches are LOG_DBG, compiled out at the default log level
		if (err < 0) {
			LOG_DBG("%s: raw=%u", adc_names[i], raw);
		} else {
			LOG_DBG("%s: raw=%u, %" PRId32 " mV", adc_names[i], raw, val_mv);
		}
	}
}

static K_WORK_DEFINE(adc_poll_work, adc_poll_work_handler);

static void adc_poll_timer_handler(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	k_work_submit(&adc_poll_work);
}

static K_TIMER_DEFINE(adc_poll_timer, adc_poll_timer_handler, NULL);

void adc_init(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(adc_channels); i++) {
		if (!adc_is_ready_dt(&adc_channels[i])) {
			LOG_ERR("%s: ADC not ready", adc_names[i]);
			leds_report_boot_error();
			return;
		}
		if (adc_channel_setup_dt(&adc_channels[i]) < 0) {
			LOG_ERR("%s: channel setup failed", adc_names[i]);
			leds_report_boot_error();
			return;
		}
	}

	LOG_INF("ADC ready, polling every 2s");
	k_timer_start(&adc_poll_timer, K_SECONDS(2), K_SECONDS(2));
}
