// SPDX-License-Identifier: MIT

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <soc.h>
#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>

#include "gps.h"
#include "gpsdo.h"
#include "../link/aprs.h"
#include "../console_cmd.h"

LOG_MODULE_REGISTER(gps);

// MAX-M8C GPS: reset, USART2 NMEA, and 1PPS in one file (plan §4 steps 7,10,11)
static const struct gpio_dt_spec gps_reset =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), gps_reset_gpios);
static const struct device *const gps_uart = DEVICE_DT_GET(DT_NODELABEL(usart2));

/* True on every board this firmware targets -- GRAW confirmed PC14->RESET_N is DNP by design.
 * Read via DT_PROP so a future revision with the passive populated just clears this property. */
#define GPS_SOFT_RESET_ONLY DT_PROP(DT_PATH(zephyr_user), graw_gps_soft_reset_only)

/* ISR only accumulates bytes and hands lines to the workqueue -- logging directly would block
 * it for UART TX time every sentence. A line still being logged is dropped, not queued. */
#define NMEA_LINE_MAX 96

static char nmea_rx_line[NMEA_LINE_MAX];
static size_t nmea_rx_len;

/* nmea_line_count makes a working reset observable (output flatlines during it). nmea_echo/pps_echo
 * promote the DBG lines below to INF at runtime -- an operator action, not autonomous output. */
static volatile uint32_t nmea_line_count;
static bool nmea_echo;

/* GGA/RMC lat-lon are ASCII degrees-minutes, same layout APRS uses -- reformatted by text
 * truncation, never parsed to a number. gps_fix_state: workqueue-only, no locking needed. */
static struct gps_fix gps_fix_state;

/* Splits *cursor at the next comma/'*'/end, NUL-terminating in place; returns the field start or
 * NULL once exhausted. Mutates the line buffer -- safe, this is its last use. */
static char *nmea_field(char **cursor)
{
	char *start;
	char *comma;
	char *star;

	if (*cursor == NULL) {
		return NULL;
	}

	start = *cursor;
	comma = strchr(start, ',');
	if (comma != NULL) {
		*comma = '\0';
		*cursor = comma + 1;
		return start;
	}

	star = strchr(start, '*');

	if (star != NULL) {
		*star = '\0';
	}
	*cursor = NULL;
	return start;
}

/* Reformats an NMEA ddmm.mmmm.../dddmm.mmmm... field into out as APRS's fixed "dd(d)mm.mm" width,
 * truncating (not rounding) the fraction. out needs int_digits+4 bytes; false if malformed. */
static bool nmea_format_degmin(const char *field, int int_digits, char *out)
{
	int i;
	const char *frac;

	if (field == NULL || (int)strlen(field) < int_digits) {
		return false;
	}

	for (i = 0; i < int_digits; i++) {
		if (field[i] < '0' || field[i] > '9') {
			return false;
		}
		out[i] = field[i];
	}

	out[i++] = '.';

	frac = (field[int_digits] == '.') ? &field[int_digits + 1] : "";

	out[i++] = (frac[0] >= '0' && frac[0] <= '9') ? frac[0] : '0';
	out[i++] = (frac[0] != '\0' && frac[1] >= '0' && frac[1] <= '9') ? frac[1] : '0';
	out[i] = '\0';
	return true;
}

/* Parses leading hhmmss(.ss) into seconds-since-midnight (0-86399), integer only. False if
 * malformed. Known limitation: a day rollover is not tracked across sentences (see gps.h). */
static bool nmea_parse_utc_time(const char *field, uint32_t *out_sec_of_day)
{
	uint8_t hh, mm, ss;

	if (field == NULL || strlen(field) < 6) {
		return false;
	}
	for (int i = 0; i < 6; i++) {
		if (field[i] < '0' || field[i] > '9') {
			return false;
		}
	}

	hh = (uint8_t)((field[0] - '0') * 10 + (field[1] - '0'));
	mm = (uint8_t)((field[2] - '0') * 10 + (field[3] - '0'));
	ss = (uint8_t)((field[4] - '0') * 10 + (field[5] - '0'));

	if (hh > 23 || mm > 59 || ss > 59) {
		return false;
	}

	*out_sec_of_day = (uint32_t)hh * 3600U + (uint32_t)mm * 60U + ss;
	return true;
}

// $--GGA,time,lat,N/S,lon,E/W,fixquality,numSV,HDOP,alt,M,...
static void nmea_parse_gga(char *cursor)
{
	char *time_f, *lat_f, *ns_f, *lon_f, *ew_f, *fq_f, *alt_f;
	int fix_quality;

	time_f = nmea_field(&cursor); // hhmmss.ss -- feeds the step-26 tx scheduler
	lat_f = nmea_field(&cursor);
	ns_f = nmea_field(&cursor);
	lon_f = nmea_field(&cursor);
	ew_f = nmea_field(&cursor);
	fq_f = nmea_field(&cursor);
	(void)nmea_field(&cursor); // numSV -- unused
	(void)nmea_field(&cursor); // HDOP -- unused
	alt_f = nmea_field(&cursor);

	fix_quality = (fq_f != NULL) ? atoi(fq_f) : 0;

	if (fix_quality > 0 && ns_f != NULL && ns_f[0] != '\0' && ew_f != NULL && ew_f[0] != '\0' &&
	    nmea_format_degmin(lat_f, 4, gps_fix_state.lat) &&
	    nmea_format_degmin(lon_f, 5, gps_fix_state.lon)) {
		gps_fix_state.lat_hemi = ns_f[0];
		gps_fix_state.lon_hemi = ew_f[0];
		gps_fix_state.pos_valid = true;
	} else {
		gps_fix_state.pos_valid = false;
	}

	if (alt_f != NULL && alt_f[0] != '\0') {
		gps_fix_state.alt_m = (int32_t)atoi(alt_f);
		gps_fix_state.alt_valid = true;
	} else {
		gps_fix_state.alt_valid = false;
	}

	gps_fix_state.utc_valid = nmea_parse_utc_time(time_f, &gps_fix_state.utc_sec_of_day);
}

// $--RMC,time,status,lat,N/S,lon,E/W,speed(knots),course(deg),date,...
static void nmea_parse_rmc(char *cursor)
{
	char *status_f, *speed_f, *course_f;

	(void)nmea_field(&cursor); // time -- unused
	status_f = nmea_field(&cursor);
	(void)nmea_field(&cursor); // lat -- GGA's copy is used instead
	(void)nmea_field(&cursor); // N/S
	(void)nmea_field(&cursor); // lon
	(void)nmea_field(&cursor); // E/W
	speed_f = nmea_field(&cursor);
	course_f = nmea_field(&cursor);

	if (status_f != NULL && status_f[0] == 'A' && speed_f != NULL && speed_f[0] != '\0' &&
	    course_f != NULL && course_f[0] != '\0') {
		/* atoi() truncates at the decimal point -- whole knots/degrees
		 * only, plenty for a telemetry comment */
		gps_fix_state.speed_knots = (uint16_t)atoi(speed_f);
		gps_fix_state.course_deg = (uint16_t)(atoi(course_f) % 360);
		gps_fix_state.course_speed_valid = true;
	} else {
		gps_fix_state.course_speed_valid = false;
	}
}

/* Dispatches a raw NMEA line to the matching parser above; mutates line in place (safe, last use).
 * Anything but GGA/RMC is ignored -- not a general NMEA parser. */
static void nmea_parse(char *line)
{
	char *cursor;

	if (line[0] != '$' || strlen(line) < 6) {
		return;
	}

	cursor = strchr(line, ',');
	if (cursor == NULL) {
		return;
	}
	cursor++;

	if (memcmp(&line[3], "GGA", 3) == 0) {
		nmea_parse_gga(cursor);
	} else if (memcmp(&line[3], "RMC", 3) == 0) {
		nmea_parse_rmc(cursor);
	}
}

const struct gps_fix *gps_get_fix(void)
{
	return &gps_fix_state;
}

struct nmea_work_item {
	struct k_work work;
	char line[NMEA_LINE_MAX];
};

static void nmea_work_handler(struct k_work *work)
{
	struct nmea_work_item *item = CONTAINER_OF(work, struct nmea_work_item, work);

	/* Background producer (§2.9): '#'-prefix only the LOG_INF branch -- LOG_DBG is compiled
	 * out at this project's default INFO log level, so prefixing it prints a bare '#'. */
	if (nmea_echo) {
		printk("#");
		LOG_INF("NMEA: %s", item->line);
	} else {
		LOG_DBG("NMEA: %s", item->line);
	}

	nmea_parse(item->line);

	/* Drives the GPS-time-aligned tx scheduler (plan §7 step 26); fires at most once per GGA
	 * sentence, aprs_gps_second_tick() de-dupes per utc_sec_of_day */
	if (gps_fix_state.utc_valid) {
		aprs_gps_second_tick(gps_fix_state.utc_sec_of_day);
	}
}

static struct nmea_work_item nmea_work = {
	.work = Z_WORK_INITIALIZER(nmea_work_handler),
};

static void gps_uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	if (!uart_irq_update(dev) || !uart_irq_rx_ready(dev)) {
		return;
	}

	uint8_t c;

	while (uart_fifo_read(dev, &c, 1) == 1) {
		if (c == '\r') {
			continue;
		}

		if (c == '\n' || nmea_rx_len >= NMEA_LINE_MAX - 1) {
			if (nmea_rx_len > 0) {
				nmea_rx_line[nmea_rx_len] = '\0';
				nmea_line_count++;
				if (!k_work_is_pending(&nmea_work.work)) {
					memcpy(nmea_work.line, nmea_rx_line, nmea_rx_len + 1);
					k_work_submit(&nmea_work.work);
				}
				nmea_rx_len = 0;
			}
		} else {
			nmea_rx_line[nmea_rx_len++] = c;
		}
	}
}

/* PPS via TIM4 channel 3 input capture (plan §2.3/§5 step 10) -- neither the PWM-capture nor
 * counter driver bound to st,stm32-timers fits, so TIM4's registers are driven directly */

/* TIM4CLK = 2 x PCLK1 = 24MHz (RM0041: APB timer clock doubles when prescaler > 1); PSC=23 gives
 * a 1us tick, valid both before and after the step-7 clock handover (both land on 24MHz SYSCLK) */
#define TIM4_PSC_1US 23

/* Sanity window (plan §2.3/§5 step 10): rejects multi-second dropouts and sub-second spurious
 * edges rather than reporting them as a real 1PPS interval */
#define PPS_DELTA_MIN_US 950000
#define PPS_DELTA_MAX_US 1050000

PINCTRL_DT_DEFINE(DT_CHILD(DT_NODELABEL(timers4), pwm));
static const struct pinctrl_dev_config *const tim4_pcfg =
	PINCTRL_DT_DEV_CONFIG_GET(DT_CHILD(DT_NODELABEL(timers4), pwm));

/* tim4_ovf_count: ISR-only, no volatile needed. Fields below: volatile, read concurrently from
 * gps_cmd_pps() (workqueue) while tim4_isr() writes them -- same pattern the old EXTI code used. */
static uint32_t tim4_ovf_count;
static volatile bool pps_have_prev;
static volatile uint32_t pps_last_ts_us;
static volatile uint32_t pps_capture_count;
static volatile uint32_t pps_reject_count;
static volatile int32_t pps_last_delta_us;
static bool pps_echo;

/* Set from pps_work_handler() purely for gps_cmd_pps()'s display; the actual delta comes from the
 * timer capture, not this ms-resolution uptime */
static int64_t pps_last_uptime;

struct pps_work_item {
	struct k_work work;
	int32_t delta_us;
	bool first;
	bool accepted;
};

static void pps_work_handler(struct k_work *work)
{
	struct pps_work_item *item = CONTAINER_OF(work, struct pps_work_item, work);

	/* Workqueue context, not ISR -- k_uptime_get() and LOG_* are both
	 * fine here, same as every other deferred handler in this file */
	pps_last_uptime = k_uptime_get();

	/* Background producer (§2.9): '#'-prefix only the LOG_INF branches -- LOG_DBG is compiled
	 * out at this project's default INFO log level, so prefixing it prints a bare '#'. */
	if (item->first) {
		if (pps_echo) {
			printk("#");
			LOG_INF("PPS capture (first, no delta yet)");
		} else {
			LOG_DBG("PPS capture (first, no delta yet)");
		}
	} else if (item->accepted) {
		if (pps_echo) {
			printk("#");
			LOG_INF("PPS capture, delta=%dus", item->delta_us);
		} else {
			LOG_DBG("PPS capture, delta=%dus", item->delta_us);
		}

		/* Hands every accepted delta to the P&O loop (plan §2.3/§5 step 11); workqueue
		 * context only, since gpsdo_on_pps_capture() may block on SPI */
		gpsdo_on_pps_capture(item->delta_us);
	} else {
		/* Still per-pulse, still autonomous -- AGENTS.md's DBG rule
		 * applies here too, not just to the accepted case */
		LOG_DBG("PPS capture rejected, delta=%dus outside [%u,%u]us window", item->delta_us,
			(unsigned int)PPS_DELTA_MIN_US, (unsigned int)PPS_DELTA_MAX_US);
	}
}

static struct pps_work_item pps_work = {
	.work = Z_WORK_INITIALIZER(pps_work_handler),
};

/* TIM4 ISR: CC3IF (PB8 edge) and UIF (CNT wrap) can both be pending at once; CCR3 near 0xFFFF
 * means capture preceded the wrap (use pre-wrap epoch then advance), near 0 means the reverse */
static void tim4_isr(void)
{
	uint32_t sr = TIM4->SR;
	bool cc3 = (sr & TIM_SR_CC3IF) != 0;
	bool uif = (sr & TIM_SR_UIF) != 0;
	uint16_t ccr3 = 0;

	if (cc3) {
		// RM0041: CCxIF for an input-capture channel is cleared by reading CCRx
		ccr3 = (uint16_t)TIM4->CCR3;
	}
	if (uif) {
		/* SR is rc_w0 -- write back everything except UIF so a CC3IF arriving between
		 * the read above and this write is left pending rather than dropped */
		TIM4->SR = (uint32_t)~TIM_SR_UIF;
	}

	if (!cc3) {
		if (uif) {
			tim4_ovf_count++;
		}
		return;
	}

	uint32_t ovf = tim4_ovf_count;

	if (uif) {
		if (ccr3 >= 0x8000) {
			/* Capture-then-wrap: use the pre-wrap epoch, then
			 * advance it for the wrap that also fired here */
			tim4_ovf_count = ovf + 1;
		} else {
			/* Wrap-then-capture: advance first, then use the
			 * post-wrap epoch */
			ovf = ovf + 1;
			tim4_ovf_count = ovf;
		}
	}

	uint32_t ts = (ovf << 16) | ccr3;

	pps_capture_count++;

	if (!pps_have_prev) {
		pps_have_prev = true;
		pps_last_ts_us = ts;
		if (!k_work_is_pending(&pps_work.work)) {
			pps_work.first = true;
			k_work_submit(&pps_work.work);
		}
		return;
	}

	/* Unsigned wraparound is correct here (elapsed time under 2^32us at 1Hz); confirmed
	 * deliberately since this is the one spot signed/wider-type promotion would break */
	uint32_t delta = ts - pps_last_ts_us;

	pps_last_ts_us = ts;

	bool accepted = (delta >= PPS_DELTA_MIN_US && delta <= PPS_DELTA_MAX_US);

	if (!accepted) {
		pps_reject_count++;
	}

	/* delta always fits int32_t (PPS ~1Hz); cast explicitly so logging avoids the 64-bit
	 * conversion support CBPRINTF_REDUCED_INTEGRAL drops */
	pps_last_delta_us = (int32_t)delta;

	if (!k_work_is_pending(&pps_work.work)) {
		pps_work.first = false;
		pps_work.accepted = accepted;
		pps_work.delta_us = (int32_t)delta;
		k_work_submit(&pps_work.work);
	}
}

static void tim4_pps_capture_init(void)
{
	int rc;

	rc = pinctrl_apply_state(tim4_pcfg, PINCTRL_STATE_DEFAULT);
	if (rc != 0) {
		LOG_ERR("GPS PPS: TIM4_CH3 pinctrl apply failed (%d)", rc);
		return;
	}

	RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;
	/* RM0041: a peripheral's registers must not be touched the cycle after enabling its
	 * clock (write buffering); the dummy read below is the standard ST HAL workaround */
	(void)RCC->APB1ENR;

	TIM4->CR1 = 0;
	TIM4->PSC = TIM4_PSC_1US;
	TIM4->ARR = 0xFFFF;
	/* CC3S=01: IC3<-TI3, this channel's own pin (PB8), not the cross-mapped alternative.
	 * IC3F/prescaler left 0: no filtering, every rising edge captures. */
	TIM4->CCMR2 = TIM_CCMR2_CC3S_0;
	/* CC3P=0 (reset value) selects rising edge, matching the EXTI config this replaces;
	 * CC3E arms the channel */
	TIM4->CCER = TIM_CCER_CC3E;
	/* Forces PSC/ARR (buffered regs) to take effect immediately and resets CNT; also sets UIF,
	 * cleared by SR=0 below before DIER is touched so this doesn't fire a bogus overflow */
	TIM4->EGR = TIM_EGR_UG;
	TIM4->SR = 0;
	TIM4->DIER = TIM_DIER_CC3IE | TIM_DIER_UIE;
	TIM4->CR1 = TIM_CR1_CEN;

	// Priority 1, not 0 -- must not delay afsk.c's TIM3 ISR (also priority 0)
	IRQ_CONNECT(TIM4_IRQn, 1, tim4_isr, NULL, 0);
	irq_enable(TIM4_IRQn);

	LOG_DBG("GPS PPS: TIM4_CH3 input capture armed (PSC=%u, 1us tick)",
		(unsigned int)TIM4_PSC_1US);
}

/* Console commands (plan Sec.4 step 3), run on the system workqueue via console_cmd.c --
 * k_sleep()/LOG_INF() both fine here */
#define GPS_RESET_MS_DEFAULT    5000
#define GPS_RESET_MS_MAX        30000
#define GPS_WATCH_SLICE_MS      500
#define GPS_WATCH_SLICES_BEFORE 2
#define GPS_WATCH_SLICES_AFTER  8

/* Logs NMEA sentences-per-slice for `slices` half-second slices. A working
 * PC14 reset shows up as a run of zeroes here that recovers on its own. */
static void gps_watch_nmea(const char *tag, unsigned int slices)
{
	for (unsigned int i = 0; i < slices; i++) {
		uint32_t before = nmea_line_count;

		k_msleep(GPS_WATCH_SLICE_MS);
		LOG_INF("%s +%ums: %u sentence(s)", tag,
			(unsigned int)((i + 1) * GPS_WATCH_SLICE_MS),
			(unsigned int)(nmea_line_count - before));
	}
}

// UBX-CFG-RST (0x06/0x04): navBbrMask=0x0000 hot start, resetMode=0x01 controlled software reset
static const uint8_t ubx_cfg_rst_soft[] = {
	0xB5, 0x62, 0x06, 0x04, 0x04, 0x00, 0x00, 0x00, 0x01, 0x00, 0x0F, 0x66,
};

static void gps_ubx_soft_reset(void)
{
	LOG_INF("GPS reset: sending UBX-CFG-RST (%zu bytes), controlled software "
		"reset, hot start",
		sizeof(ubx_cfg_rst_soft));

	for (size_t i = 0; i < sizeof(ubx_cfg_rst_soft); i++) {
		uart_poll_out(gps_uart, ubx_cfg_rst_soft[i]);
	}
}

/* Pulses PC14 to `level`; polarity is under test too (nothing confirms the sense), so both
 * directions are reachable. Live only when GPS_SOFT_RESET_ONLY is clear -- see gps_init(). */
static void gps_cmd_reset(int level, uint32_t pulse_ms)
{
	const char *name = level ? "reset" : "nreset";

	if (GPS_SOFT_RESET_ONLY) {
		LOG_INF("gps %s: graw,gps-soft-reset-only set -- PC14 not driven, "
			"using UBX-CFG-RST instead",
			name);

		LOG_INF("gps %s: baseline before UBX-CFG-RST", name);
		gps_watch_nmea("baseline", GPS_WATCH_SLICES_BEFORE);

		gps_ubx_soft_reset();

		/* No "held" segment here -- a software reset is near-instantaneous, so any
		 * effect shows as a dip-and-recover in the "after" window, not a flatline */
		gps_watch_nmea("after", GPS_WATCH_SLICES_AFTER);
		LOG_INF("gps %s: done (a working UBX-CFG-RST shows a brief dip in the "
			"'after' slices that recovers on its own, not a sustained "
			"run of zeroes -- there is no 'held' segment for a software "
			"reset)",
			name);
		return;
	}

	if (!gpio_is_ready_dt(&gps_reset)) {
		LOG_ERR("GPS reset: GPIO not ready");
		return;
	}
	if (pulse_ms == 0 || pulse_ms > GPS_RESET_MS_MAX) {
		pulse_ms = GPS_RESET_MS_DEFAULT;
	}

	LOG_INF("gps %s: graw,gps-soft-reset-only not set -- using PC14 hardware pulse", name);
	LOG_INF("gps %s: baseline before pulse", name);
	gps_watch_nmea("baseline", GPS_WATCH_SLICES_BEFORE);

	LOG_INF("gps %s: driving PC14 %s, holding %ums", name, level ? "high" : "low",
		(unsigned int)pulse_ms);
	gpio_pin_set_dt(&gps_reset, level);

	/* Samples while still asserted -- watching only after release proves little, since the
	 * module keeps ephemeris and reacquires fast enough that a short pulse looks like none */
	gps_watch_nmea("held", pulse_ms / GPS_WATCH_SLICE_MS);

	gpio_pin_set_dt(&gps_reset, level ? 0 : 1);
	LOG_INF("gps %s: released to %s", name, level ? "low" : "high");

	gps_watch_nmea("after", GPS_WATCH_SLICES_AFTER);
	LOG_INF("gps %s: done (a working reset shows zero sentences in every 'held' "
		"slice, then recovery after release)",
		name);
}

/* Independent TIM4-free cross-check via GPIOB->IDR (still valid for an alt-function input pin
 * on STM32F1). Busy-spins since a 100ms pulse at 1Hz needs finer-than-tick sampling. */
#define GPS_PPSPOLL_MS_DEFAULT 3000
#define GPS_PPSPOLL_MS_MAX     10000

static inline int pb8_level(void)
{
	return (GPIOB->IDR & GPIO_IDR_IDR8) ? 1 : 0;
}

static void gps_cmd_ppspoll(uint32_t window_ms)
{
	uint32_t cycles_per_us = CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC / 1000000;
	uint32_t start, last_rise = 0, last_edge;
	unsigned int rises = 0, falls = 0;
	int prev;

	if (window_ms == 0 || window_ms > GPS_PPSPOLL_MS_MAX) {
		window_ms = GPS_PPSPOLL_MS_DEFAULT;
	}

	LOG_INF("ppspoll: sampling PB8 for %ums", (unsigned int)window_ms);

	start = k_cycle_get_32();
	last_edge = start;
	prev = pb8_level();

	while ((k_cycle_get_32() - start) / cycles_per_us < window_ms * 1000U) {
		int now = pb8_level();

		if (now == prev) {
			continue;
		}

		uint32_t t = k_cycle_get_32();

		if (now == 1) {
			rises++;
			if (last_rise != 0) {
				LOG_INF("ppspoll: rise #%u, period=%uus", rises,
					(unsigned int)((t - last_rise) / cycles_per_us));
			} else {
				LOG_INF("ppspoll: rise #%u (first)", rises);
			}
			last_rise = t;
		} else {
			falls++;
			LOG_INF("ppspoll: fall #%u, high for %uus", falls,
				(unsigned int)((t - last_edge) / cycles_per_us));
		}
		last_edge = t;
		prev = now;
	}

	LOG_INF("ppspoll: %u rise(s), %u fall(s) in %ums", rises, falls, (unsigned int)window_ms);
}

/* UBX-CFG-TP5 force (plan §5 step 10, bring-up only): forces a real ~1Hz PB8 edge pre-fix to
 * exercise the TIM4_CH3 path end-to-end. RAM-only; bytes generated/checksummed by script. */
static const uint8_t ubx_cfg_tp5_force[] = {
	0xB5, 0x62, 0x06, 0x31, 0x20, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x40, 0x42, 0x0F, 0x00, 0x40, 0x42, 0x0F, 0x00, 0xA0, 0x86, 0x01, 0x00, 0xA0, 0x86,
	0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x51, 0x00, 0x00, 0x00, 0x19, 0x8E,
};

static void gps_cmd_ubx_force_tp5(void)
{
	LOG_INF("gps ubxforce: sending UBX-CFG-TP5 (%zu bytes) to force PB8 active "
		"pre-fix (RAM-only, not saved to NVM)",
		sizeof(ubx_cfg_tp5_force));

	for (size_t i = 0; i < sizeof(ubx_cfg_tp5_force); i++) {
		uart_poll_out(gps_uart, ubx_cfg_tp5_force[i]);
	}

	LOG_INF("gps ubxforce: sent -- check `gps ppspoll` or `gps pps` for a PB8 edge");
}

/* Neither `gps reset` polarity perturbs NMEA -- ambiguous between "not the reset line" and "never
 * moved" (PC13-15 are backup-domain pins). Reading the pin back after driving it disambiguates. */
static void gps_cmd_rstpin(void)
{
	int hi, lo, up, down;

	gpio_pin_configure_dt(&gps_reset, GPIO_OUTPUT);

	gpio_pin_set_dt(&gps_reset, 1);
	k_busy_wait(1000);
	hi = gpio_pin_get_dt(&gps_reset);

	gpio_pin_set_dt(&gps_reset, 0);
	k_busy_wait(1000);
	lo = gpio_pin_get_dt(&gps_reset);

	LOG_INF("rstpin: driven high reads %d, driven low reads %d -- %s", hi, lo,
		(hi == 1 && lo == 0) ? "PC14 drives correctly"
				     : "PC14 is NOT following its output register");

	gpio_pin_configure_dt(&gps_reset, GPIO_INPUT | GPIO_PULL_UP);
	k_busy_wait(1000);
	up = gpio_pin_get_dt(&gps_reset);
	gpio_pin_configure_dt(&gps_reset, GPIO_INPUT | GPIO_PULL_DOWN);
	k_busy_wait(1000);
	down = gpio_pin_get_dt(&gps_reset);

	LOG_INF("rstpin: released, pull-up reads %d, pull-down reads %d -- %s", up, down,
		(up == down) ? "something else drives this net" : "floating (nothing drives it)");

	// leave it where gps_init() leaves it: driven, inactive
	gpio_pin_configure_dt(&gps_reset, GPIO_OUTPUT_INACTIVE);
}

static void gps_cmd_pps(void)
{
	uint32_t count = pps_capture_count;
	uint32_t rejects = pps_reject_count;
	int32_t delta = pps_last_delta_us;
	int64_t last = pps_last_uptime;
	int32_t since = (last != 0) ? (int32_t)(k_uptime_get() - last) : -1;

	LOG_INF("pps: %u capture(s) (%u rejected), last delta=%dus, %dms since last "
		"(-1 = never seen)",
		(unsigned int)count, (unsigned int)rejects, delta, since);
	LOG_INF("pps: level now=%d (PB8, read via GPIOB->IDR)", pb8_level());
}

static int gps_cmd(const char *args)
{
	char buf[32];
	char *saveptr;
	char *sub;
	char *arg1;

	args = console_args_trim(args);

	strncpy(buf, args, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';

	sub = strtok_r(buf, " ", &saveptr);
	arg1 = strtok_r(NULL, " ", &saveptr);

	if (sub == NULL || strcmp(sub, "stat") == 0) {
		LOG_INF("%u NMEA sentence(s) since boot, nmea echo %s, pps echo %s",
			(unsigned int)nmea_line_count, nmea_echo ? "on" : "off",
			pps_echo ? "on" : "off");
		gps_cmd_pps();
	} else if (strcmp(sub, "ppspoll") == 0) {
		gps_cmd_ppspoll(arg1 ? (uint32_t)strtoul(arg1, NULL, 10) : 0);
	} else if (strcmp(sub, "rstpin") == 0) {
		gps_cmd_rstpin();
	} else if (strcmp(sub, "pps") == 0) {
		gps_cmd_pps();
	} else if (strcmp(sub, "nmea") == 0) {
		nmea_echo = (arg1 != NULL && strcmp(arg1, "on") == 0);
		LOG_INF("NMEA echo %s", nmea_echo ? "on" : "off");
	} else if (strcmp(sub, "ppsecho") == 0) {
		pps_echo = (arg1 != NULL && strcmp(arg1, "on") == 0);
		LOG_INF("PPS echo %s", pps_echo ? "on" : "off");
	} else if (strcmp(sub, "reset") == 0) {
		gps_cmd_reset(1, arg1 ? (uint32_t)strtoul(arg1, NULL, 10) : 0);
	} else if (strcmp(sub, "nreset") == 0) {
		gps_cmd_reset(0, arg1 ? (uint32_t)strtoul(arg1, NULL, 10) : 0);
	} else if (strcmp(sub, "ubxforce") == 0) {
		gps_cmd_ubx_force_tp5();
	} else {
		LOG_WRN("usage: gps stat | pps | ppspoll [ms] | rstpin | nmea on|off | "
			"ppsecho on|off | reset [ms] | nreset [ms] | ubxforce");
		return -EINVAL;
	}
	return 0;
}

CONSOLE_CMD_REGISTER(gps, gps_cmd,
		     "stat | pps | ppspoll [ms] | rstpin | nmea on|off | ppsecho on|off | "
		     "reset [ms] | nreset [ms] | ubxforce");

void gps_init(void)
{
	/* Set here because GRAW confirmed PC14->RESET_N is DNP on production units (`gps rstpin`
	 * confirms it); PC14 stays undriven, gps_ubx_soft_reset() is used instead */
	bool uart_ready = device_is_ready(gps_uart);

	if (!uart_ready) {
		LOG_ERR("GPS UART (usart2) not ready");
	}

	if (GPS_SOFT_RESET_ONLY) {
		LOG_INF("GPS reset: graw,gps-soft-reset-only set -- PC14 not driven at "
			"boot, using UBX-CFG-RST instead");
		if (uart_ready) {
			gps_ubx_soft_reset();
		} else {
			LOG_ERR("GPS reset: UBX-CFG-RST not sent, GPS UART not ready");
		}
	} else {
		if (!gpio_is_ready_dt(&gps_reset)) {
			LOG_ERR("GPS reset: GPIO not ready");
		} else {
			gpio_pin_configure_dt(&gps_reset, GPIO_OUTPUT_ACTIVE);
			LOG_DBG("GPS reset asserted");
			k_msleep(10);
			gpio_pin_set_dt(&gps_reset, 0);
			LOG_DBG("GPS reset released");
		}
		LOG_INF("GPS reset: graw,gps-soft-reset-only not set -- used PC14 "
			"hardware pulse at boot");
	}

	/* TIM4_CH3 capture, not EXTI (plan §5 step 10) -- no longer contends for EXTI line 8 with
	 * the button (dfm17.dts polling-mode) as a side effect */
	tim4_pps_capture_init();

	if (!uart_ready) {
		return;
	}

	uart_irq_callback_set(gps_uart, gps_uart_isr);
	uart_irq_rx_enable(gps_uart);
	LOG_INF("GPS UART ready, listening for NMEA sentences");
}
