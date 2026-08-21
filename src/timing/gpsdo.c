// SPDX-License-Identifier: MIT

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>

#include "gpsdo.h"
#include "../drivers/si4063.h"
#include "../codeplug.h"
#include "../console_cmd.h"

LOG_MODULE_REGISTER(gpsdo);

/* Every log call below, up to gpsdo_cmd(), is background-only (§2.9) -- call before
 * LOG_INF/LOG_ERR, never before LOG_DBG (compiled out at this project's default INFO level). */
static inline void gpsdo_bg_log_prefix(void)
{
	printk("#");
}

/* Perturb & Observe loop for GLOBAL_XO_TUNE (non-monotonic, rules out a simple integrator) plus
 * a continuous adaptive quadratic temperature model -- plan §2.3, §5 step 12 */

#define GPSDO_EXPECTED_DELTA_US 1000000

#define GPSDO_XO_TUNE_DEFAULT 0x62
#define GPSDO_XO_TUNE_MIN     0
#define GPSDO_XO_TUNE_MAX     127
#define GPSDO_STEP_SIZE       1

#define GPSDO_SETTLE_PULSES  3
#define GPSDO_OBSERVE_PULSES 4

/* Bench testing found adjacent XO_TUNE codes ~5-6us apart near the optimum, too fine for a 1us
 * deadband to resolve into LOCKED */
#define GPSDO_DEADBAND_US 20

#define GPSDO_LOCK_STREAK           3
#define GPSDO_LOCKED_RECHECK_PULSES 8

/* Signed step range around the model's baseline (not the absolute register) -- half the
 * register's full span, comfortably above the ~2-count delta seen in bench testing */
#define GPSDO_PO_OFFSET_MIN (-32)
#define GPSDO_PO_OFFSET_MAX 32

/* Fallback temperature if the first read at init fails -- picks room temperature rather than a
 * range extreme, since this board is normally bench-tested indoors */
#define GPSDO_MODEL_FALLBACK_C 20

/* Quadratic temperature model (plan §5 step 12): target = a + b*(T-T_REF) + c*(T-T_REF)^2,
 * evaluated by Horner's rule. Coefficients are fixed-point Q8.8 (scale 256): a/b/c in register
 * counts, counts/degC and counts/degC^2 respectively. Replaces step 11's discrete bucket LUT --
 * the model's output moves continuously with T, so there is no bucket boundary to detect or
 * react to, and an as-yet-unvisited temperature still gets a sensible extrapolated trim instead
 * of restarting from zero. */
#define GPSDO_MODEL_FRAC_BITS 8
#define GPSDO_MODEL_SCALE     (1 << GPSDO_MODEL_FRAC_BITS) // 256

// Reference point the quadratic is expanded around -- matches GPSDO_MODEL_FALLBACK_C
#define GPSDO_MODEL_T_REF_C100 (GPSDO_MODEL_FALLBACK_C * 100)

/* Minimum temperature movement between two LOCKED rechecks before the slope/curvature (b/c)
 * terms are updated. The Kalata non-uniform-interval update divides by the temperature delta
 * since the last update; below this floor that division amplifies noise instead of learning
 * curvature. The position term (a) always updates regardless. */
#define GPSDO_MODEL_MIN_DT_C100 50

/* Growing-memory gain schedule (Brookner, Table 6.3-1, 3rd-order/N>=3 case), evaluated directly
 * rather than tabled -- Cortex-M3's mandatory hardware SDIV/UDIV makes this free at an 8-second
 * update cadence. N starts high-gain (few, heavily-trusted samples) at a genuine cold start and
 * saturates at N_MAX, past which the gains are effectively the steady-state ones; an ordinary
 * LOCKED->STARTUP drift recheck does not reset N (see gpsdo_on_pps_capture()), only a genuine
 * cold start with no persisted model does (see gpsdo_init()). N_MAX follows Brookner's own
 * variance-crossover worked example for a comparably-smoothed 3-state filter (N~=75), not a
 * derived-per-noise-figure cutoff. */
#define GPSDO_MODEL_N_START 3
#define GPSDO_MODEL_N_MAX   75

enum gpsdo_state {
	GPSDO_STATE_STARTUP = 0,
	GPSDO_STATE_SETTLING,
	GPSDO_STATE_OBSERVING,
	GPSDO_STATE_LOCKED,
};

static const char *state_name(enum gpsdo_state s)
{
	switch (s) {
	case GPSDO_STATE_STARTUP:
		return "STARTUP";
	case GPSDO_STATE_SETTLING:
		return "SETTLING";
	case GPSDO_STATE_OBSERVING:
		return "OBSERVING";
	case GPSDO_STATE_LOCKED:
		return "LOCKED";
	default:
		return "?";
	}
}

/* Touched only from workqueue context (gpsdo_init(), gpsdo_on_pps_capture() from gps.c) -- no
 * locking needed; gpsdo_set_tx_active() is the exception, see below */
static enum gpsdo_state state = GPSDO_STATE_STARTUP;
static uint8_t current_xo_tune = GPSDO_XO_TUNE_DEFAULT;
static int8_t step_direction = 1;

static uint32_t obs_count;
static uint32_t obs_abs_error_sum;
static uint32_t baseline_abs_error;
static uint32_t lock_streak;
static uint32_t settle_countdown;

static int32_t last_error_us;
static uint32_t last_avg_error_us;

/* Model coefficients (Q8.8) and po_offset combine in compute_target_xo_tune(); po_offset is what
 * the P&O loop steps between model updates */
static int32_t model_a_q8;
static int32_t model_b_q8;
static int32_t model_c_q8;
static int32_t model_last_update_t_c100;
static bool model_has_last_update;
static uint32_t model_n;

static int8_t po_offset;

static int32_t last_temp_c100;
static bool last_temp_read_ok;

static uint32_t pulse_count;
static uint32_t step_count;
static uint32_t reversal_count;
static uint32_t discarded_tx_count;

/* volatile: gpsdo_set_tx_active() may eventually run outside the system workqueue (future TX
 * code) while gpsdo_on_pps_capture() reads it from workqueue context; unused today */
static volatile bool gpsdo_tx_active;
static bool gpsdo_last_tx_active;

static void apply_xo_tune(uint8_t value)
{
	int ret = si4063_set_xo_tune(value);

	if (ret < 0) {
		gpsdo_bg_log_prefix();
		LOG_ERR("SET_PROPERTY GLOBAL_XO_TUNE=%u failed (%d)", (unsigned int)value, ret);
		return;
	}
	current_xo_tune = value;
}

// Q8.8 multiply with 64-bit intermediate and round-to-nearest
static int32_t q8_mul(int32_t x, int32_t y)
{
	int64_t p = (int64_t)x * (int64_t)y;

	if (p >= 0) {
		p += GPSDO_MODEL_SCALE / 2;
	} else {
		p -= GPSDO_MODEL_SCALE / 2;
	}
	return (int32_t)(p >> GPSDO_MODEL_FRAC_BITS);
}

/* Q8.8 divide, truncating -- used only inside update_model()'s small per-recheck perturbation
 * terms, refined every LOCKED recheck, so exact rounding isn't worth the extra complexity */
static int32_t q8_div(int32_t num, int32_t den)
{
	int64_t scaled = (int64_t)num * GPSDO_MODEL_SCALE;

	return (int32_t)(scaled / den);
}

static int32_t q8_round_to_int(int32_t q8)
{
	if (q8 >= 0) {
		return (q8 + GPSDO_MODEL_SCALE / 2) / GPSDO_MODEL_SCALE;
	}
	return -((-q8 + GPSDO_MODEL_SCALE / 2) / GPSDO_MODEL_SCALE);
}

/* Evaluates the quadratic model at temp_c100 via Horner's rule: a + dT*(b + dT*c), dT in whole
 * degrees C (Q8.8) from GPSDO_MODEL_T_REF_C100. Two multiplies, no division. */
static int32_t model_eval_q8(int32_t temp_c100)
{
	int32_t dt_q8 = ((temp_c100 - GPSDO_MODEL_T_REF_C100) * GPSDO_MODEL_SCALE) / 100;
	int32_t acc = model_c_q8;

	acc = q8_mul(acc, dt_q8) + model_b_q8;
	acc = q8_mul(acc, dt_q8) + model_a_q8;
	return acc;
}

static void compute_gains(uint32_t n, int32_t *alpha_q8, int32_t *beta_q8, int32_t *gamma_q8)
{
	int64_t nn = n;
	int64_t denom = nn * (nn + 1) * (nn + 2);

	*alpha_q8 = (int32_t)((3 * (3 * nn * nn - 3 * nn + 2) * GPSDO_MODEL_SCALE) / denom);
	*beta_q8 = (int32_t)((18 * (2 * nn - 1) * GPSDO_MODEL_SCALE) / denom);
	*gamma_q8 = (int32_t)((30 * GPSDO_MODEL_SCALE) / denom);
}

/* Combines the model's current output at the last-read temperature and the P&O offset into the
 * clamped register value to write -- every XO_TUNE write goes through this */
static uint8_t compute_target_xo_tune(void)
{
	int32_t model_counts = q8_round_to_int(model_eval_q8(last_temp_c100));
	int target = (int)GPSDO_XO_TUNE_DEFAULT + (int)model_counts + (int)po_offset;

	if (target < GPSDO_XO_TUNE_MIN) {
		target = GPSDO_XO_TUNE_MIN;
	} else if (target > GPSDO_XO_TUNE_MAX) {
		target = GPSDO_XO_TUNE_MAX;
	}
	return (uint8_t)target;
}

/* Steps po_offset by direction*GPSDO_STEP_SIZE, clamped; flips step_direction if the clamp
 * absorbed the step so the next one moves back into range */
static void step_xo_tune(int8_t direction)
{
	int new_offset = (int)po_offset + (int)direction * GPSDO_STEP_SIZE;

	if (new_offset < GPSDO_PO_OFFSET_MIN) {
		new_offset = GPSDO_PO_OFFSET_MIN;
		step_direction = -step_direction;
	} else if (new_offset > GPSDO_PO_OFFSET_MAX) {
		new_offset = GPSDO_PO_OFFSET_MAX;
		step_direction = -step_direction;
	}

	po_offset = (int8_t)new_offset;
	apply_xo_tune(compute_target_xo_tune());
	step_count++;
}

/* Reads the Si4063 temperature ADC and updates last_temp_c100. No bucket/transition concept
 * anymore -- the model is evaluated fresh at whatever temperature is read, every pulse. */
static void read_and_update_temperature(void)
{
	int32_t temp_c100;
	int ret = si4063_read_temperature_c100(&temp_c100);

	if (ret < 0) {
		if (last_temp_read_ok) {
			gpsdo_bg_log_prefix();
			LOG_ERR("GET_ADC_READING (temperature) failed (%d), keeping last "
				"reading %d (1/100 C)",
				ret, (int)last_temp_c100);
		}
		last_temp_read_ok = false;
		return;
	}
	last_temp_read_ok = true;
	last_temp_c100 = temp_c100;

	// Per-pulse output -- see the DBG rationale at the pulse-log line in gpsdo_on_pps_capture()
	LOG_DBG("temp=%d (1/100 C)", (int)temp_c100);
}

/* LOCKED-state learning (plan §5 step 12): a 3-state alpha-beta-gamma (Kalata 1984) update of
 * the quadratic model from the P&O offset re-confirmed at LOCKED, using the temperature moved
 * since the last update as the non-uniform "sample interval" the growing-memory gain schedule
 * assumes. Folds part of po_offset into the model and shrinks po_offset by the same amount,
 * gradually shifting trim from P&O to the model -- same behavior step 11's learn_lut_bucket()
 * had for its LUT bucket. */
static void update_model(void)
{
	if (po_offset == 0) {
		return;
	}

	int32_t alpha_q8, beta_q8, gamma_q8;

	compute_gains(model_n, &alpha_q8, &beta_q8, &gamma_q8);

	int32_t residual_q8 = (int32_t)po_offset * GPSDO_MODEL_SCALE;
	int32_t da_q8 = q8_mul(alpha_q8, residual_q8);

	model_a_q8 += da_q8;

	int32_t dt_c100 = model_has_last_update ? (last_temp_c100 - model_last_update_t_c100) : 0;

	if (dt_c100 >= GPSDO_MODEL_MIN_DT_C100 || dt_c100 <= -GPSDO_MODEL_MIN_DT_C100) {
		int32_t dt_q8 = (dt_c100 * GPSDO_MODEL_SCALE) / 100;
		int32_t db_q8 = q8_div(q8_mul(beta_q8, residual_q8), dt_q8);
		int32_t dc_q8 = q8_div(q8_div(q8_mul(gamma_q8, residual_q8), dt_q8), dt_q8);

		model_b_q8 += db_q8;
		model_c_q8 += dc_q8;
	}

	int32_t da_counts = q8_round_to_int(da_q8);

	if (da_counts == 0) {
		/* Rounds to zero at a small |po_offset|*alpha -- fold the remainder in now
		 * rather than looping forever at a delta that always rounds to zero */
		da_counts = (po_offset > 0) ? 1 : -1;
	}
	po_offset = (int8_t)(po_offset - da_counts);

	model_last_update_t_c100 = last_temp_c100;
	model_has_last_update = true;
	if (model_n < GPSDO_MODEL_N_MAX) {
		model_n++;
	}

	gpsdo_bg_log_prefix();
	LOG_INF("model update (N=%u/%u): a_q8=%d b_q8=%d c_q8=%d, po_offset now %d",
		(unsigned int)model_n, (unsigned int)GPSDO_MODEL_N_MAX, (int)model_a_q8,
		(int)model_b_q8, (int)model_c_q8, (int)po_offset);

	apply_xo_tune(compute_target_xo_tune());
}

static void reset_observation_window(void)
{
	obs_count = 0;
	obs_abs_error_sum = 0;
}

/* Discards any in-progress window and restarts the settle countdown if mid-SETTLING -- shared by
 * the TX/idle hook below */
static void invalidate_observation_window(void)
{
	reset_observation_window();
	if (state == GPSDO_STATE_SETTLING) {
		settle_countdown = GPSDO_SETTLE_PULSES;
	}
}

/* Accumulates abs_error; once GPSDO_OBSERVE_PULSES samples are in, writes the average to *avg_out
 * and returns true. Shared by STARTUP and OBSERVING accumulation. */
static bool accumulate_observation(uint32_t abs_error, uint32_t *avg_out)
{
	obs_abs_error_sum += abs_error;
	obs_count++;
	if (obs_count < GPSDO_OBSERVE_PULSES) {
		return false;
	}
	*avg_out = obs_abs_error_sum / obs_count;
	reset_observation_window();
	return true;
}

static void enter_locked(void)
{
	state = GPSDO_STATE_LOCKED;
	settle_countdown = GPSDO_LOCKED_RECHECK_PULSES;
	lock_streak = 0;
	reset_observation_window();
	gpsdo_bg_log_prefix();
	LOG_INF("-> LOCKED (xo_tune=%u, avg|error|=%uus)", (unsigned int)current_xo_tune,
		(unsigned int)last_avg_error_us);
}

void gpsdo_set_tx_active(bool active)
{
	gpsdo_tx_active = active;
}

void gpsdo_on_pps_capture(int32_t delta_us)
{
	pulse_count++;

	int32_t error = delta_us - GPSDO_EXPECTED_DELTA_US;

	last_error_us = error;

	uint32_t abs_error = (error >= 0) ? (uint32_t)error : (uint32_t)(-error);

	// Per-pulse output at ~1Hz PPS rate -- DBG per AGENTS.md's autonomous-output rule
	LOG_DBG("pulse #%u state=%s error=%dus xo_tune=%u", (unsigned int)pulse_count,
		state_name(state), error, (unsigned int)current_xo_tune);

	// TX/idle hook: afsk.c reports transitions here (gpsdo_set_tx_active())
	if (gpsdo_tx_active != gpsdo_last_tx_active) {
		gpsdo_last_tx_active = gpsdo_tx_active;
		discarded_tx_count++;
		invalidate_observation_window();
		LOG_DBG("TX/idle transition, observation window reset (discarded=%u)",
			(unsigned int)discarded_tx_count);
	}

	/* GLOBAL_XO_TUNE writes retune the Si4063 TCXO that TIM2/TIM3 run from (clock_handover.c)
	 * -- skip while transmitting so a retune never lands mid-tone */
	if (gpsdo_tx_active) {
		return;
	}

	/* Temperature update, once per PPS pulse. The model's output moves continuously with T, so
	 * unlike step 11's bucket LUT there is no discrete transition to detect -- just re-apply
	 * whenever the rounded combined register value has actually moved (plan §5 step 12). */
	read_and_update_temperature();

	uint8_t retuned = compute_target_xo_tune();

	if (retuned != current_xo_tune) {
		apply_xo_tune(retuned);
		LOG_DBG("xo_tune retuned to %u following temperature model (temp=%d 1/100 C)",
			(unsigned int)current_xo_tune, (int)last_temp_c100);
	}

	switch (state) {
	case GPSDO_STATE_STARTUP:
		/* Collect a baseline avg(|error|) before perturbing anything,
		 * so the first step has something to compare against */
		if (accumulate_observation(abs_error, &baseline_abs_error)) {
			last_avg_error_us = baseline_abs_error;

			if (baseline_abs_error <= GPSDO_DEADBAND_US) {
				enter_locked();
			} else {
				step_xo_tune(step_direction);
				settle_countdown = GPSDO_SETTLE_PULSES;
				state = GPSDO_STATE_SETTLING;
				gpsdo_bg_log_prefix();
				LOG_INF("STARTUP -> SETTLING (baseline avg|error|=%uus, "
					"xo_tune=%u)",
					(unsigned int)baseline_abs_error,
					(unsigned int)current_xo_tune);
			}
		}
		break;

	case GPSDO_STATE_SETTLING:
		/* Let the step already applied to the chip take effect before
		 * trusting any more error samples */
		if (--settle_countdown == 0) {
			reset_observation_window();
			state = GPSDO_STATE_OBSERVING;
			gpsdo_bg_log_prefix();
			LOG_INF("SETTLING -> OBSERVING (xo_tune=%u)",
				(unsigned int)current_xo_tune);
		}
		break;

	case GPSDO_STATE_OBSERVING: {
		uint32_t avg;

		if (accumulate_observation(abs_error, &avg)) {
			last_avg_error_us = avg;

			if (avg <= GPSDO_DEADBAND_US) {
				baseline_abs_error = avg;
				lock_streak++;
				if (lock_streak >= GPSDO_LOCK_STREAK) {
					enter_locked();
				} else {
					/* Still in deadband but not enough consecutive windows yet
					 * -- gather another window */
					gpsdo_bg_log_prefix();
					LOG_INF("OBSERVING in deadband (%u/%u, "
						"avg|error|=%uus, xo_tune=%u)",
						(unsigned int)lock_streak,
						(unsigned int)GPSDO_LOCK_STREAK, (unsigned int)avg,
						(unsigned int)current_xo_tune);
				}
			} else if (avg < baseline_abs_error) {
				// This step helped -- keep going the same way
				lock_streak = 0;
				baseline_abs_error = avg;
				step_xo_tune(step_direction);
				settle_countdown = GPSDO_SETTLE_PULSES;
				state = GPSDO_STATE_SETTLING;
				gpsdo_bg_log_prefix();
				LOG_INF("OBSERVING -> SETTLING (step improved, "
					"avg|error|=%uus, xo_tune=%u)",
					(unsigned int)avg, (unsigned int)current_xo_tune);
			} else {
				/* Step hurt or made no difference -- reverse direction. A single
				 * reversed step lands back exactly on this window's midpoint. */
				lock_streak = 0;

				step_direction = (int8_t)-step_direction;
				step_xo_tune(step_direction);
				reversal_count++;

				baseline_abs_error = avg;
				settle_countdown = GPSDO_SETTLE_PULSES;
				state = GPSDO_STATE_SETTLING;
				gpsdo_bg_log_prefix();
				LOG_INF("OBSERVING -> SETTLING (step worsened, "
					"reversed direction, avg|error|=%uus, xo_tune=%u)",
					(unsigned int)avg, (unsigned int)current_xo_tune);
			}
		}
		break;
	}

	case GPSDO_STATE_LOCKED:
		/* LOCKED is not terminal -- every recheck interval, check the latest error and
		 * fall back to STARTUP if outside the deadband instead of staying frozen. This is
		 * an ordinary drift recheck, not a "the model knows nothing" event, so model_n is
		 * left untouched (plan §5 step 12) -- only the P&O observation state resets. */
		if (--settle_countdown == 0) {
			if (abs_error > GPSDO_DEADBAND_US) {
				gpsdo_bg_log_prefix();
				LOG_INF("LOCKED -> STARTUP (drift re-check: "
					"|error|=%uus exceeds deadband)",
					(unsigned int)abs_error);
				state = GPSDO_STATE_STARTUP;
				reset_observation_window();
			} else {
				/* Re-confirmed locked -- fold part of po_offset into the model */
				update_model();

				/* codeplug_update_xo_tune() rate-limits internally, so safe to call
				 * every LOCKED recheck */
				codeplug_update_xo_tune(po_offset, last_temp_c100,
							(int16_t)model_a_q8, (int16_t)model_b_q8,
							(int16_t)model_c_q8);

				settle_countdown = GPSDO_LOCKED_RECHECK_PULSES;
			}
		}
		break;
	}
}

static int gpsdo_cmd(const char *args)
{
	char buf[16];
	char *saveptr;
	char *sub;

	args = console_args_trim(args);

	strncpy(buf, args, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';

	sub = strtok_r(buf, " ", &saveptr);

	if (sub == NULL || strcmp(sub, "stat") == 0) {
		LOG_INF("state=%s xo_tune=%u last_error=%dus avg_error=%uus", state_name(state),
			(unsigned int)current_xo_tune, last_error_us,
			(unsigned int)last_avg_error_us);
		LOG_INF("pulses=%u steps=%u reversals=%u lock_streak=%u/%u "
			"discarded_tx=%u tx_active=%s",
			(unsigned int)pulse_count, (unsigned int)step_count,
			(unsigned int)reversal_count, (unsigned int)lock_streak,
			(unsigned int)GPSDO_LOCK_STREAK, (unsigned int)discarded_tx_count,
			gpsdo_tx_active ? "yes" : "no");
		/* Model/P&O breakdown (plan §5 step 12): shown separately from the combined
		 * xo_tune above so it's visible which of the two is doing the work */
		LOG_INF("temp=%d (1/100 C, %s) model_counts=%d po_offset=%d (default=%u) "
			"N=%u/%u",
			(int)last_temp_c100, last_temp_read_ok ? "ok" : "stale/never read",
			(int)q8_round_to_int(model_eval_q8(last_temp_c100)), (int)po_offset,
			(unsigned int)GPSDO_XO_TUNE_DEFAULT, (unsigned int)model_n,
			(unsigned int)GPSDO_MODEL_N_MAX);
	} else if (strcmp(sub, "model") == 0) {
		LOG_INF("quadratic model (Q8.8 fixed point, scale=%u): a=%d b=%d c=%d, "
			"T_REF=%d (1/100 C)",
			(unsigned int)GPSDO_MODEL_SCALE, (int)model_a_q8, (int)model_b_q8,
			(int)model_c_q8, GPSDO_MODEL_T_REF_C100);
		LOG_INF("target = default + a + (T-T_REF)*(b + (T-T_REF)*c)/scale + po_offset "
			"-- growing-memory N=%u/%u",
			(unsigned int)model_n, (unsigned int)GPSDO_MODEL_N_MAX);
	} else {
		LOG_WRN("usage: gpsdo | gpsdo stat | gpsdo model");
		return -EINVAL;
	}
	return 0;
}

CONSOLE_CMD_REGISTER(gpsdo, gpsdo_cmd, "(no args) | stat | model");

void gpsdo_init(void)
{
	state = GPSDO_STATE_STARTUP;
	current_xo_tune = GPSDO_XO_TUNE_DEFAULT;
	step_direction = 1;
	obs_count = 0;
	obs_abs_error_sum = 0;
	baseline_abs_error = 0;
	lock_streak = 0;
	settle_countdown = 0;
	last_error_us = 0;
	last_avg_error_us = 0;
	pulse_count = 0;
	step_count = 0;
	reversal_count = 0;
	discarded_tx_count = 0;
	gpsdo_tx_active = false;
	gpsdo_last_tx_active = false;

	// Flat/neutral model; explicit even though static storage already zeroes it, for
	// consistency
	model_a_q8 = 0;
	model_b_q8 = 0;
	model_c_q8 = 0;
	model_last_update_t_c100 = 0;
	model_has_last_update = false;
	model_n = GPSDO_MODEL_N_START;
	po_offset = 0;
	last_temp_c100 = 0;
	last_temp_read_ok = false;

	/* Seed last_temp_c100 from a real reading before the first PPS pulse, rather than 0C as an
	 * init-order artifact. si4063/TCXO handover have already run (main.c). */
	int32_t initial_temp_c100;
	int temp_ret = si4063_read_temperature_c100(&initial_temp_c100);

	if (temp_ret < 0) {
		LOG_WRN("initial GET_ADC_READING (temperature) failed (%d), seeding from a "
			"fallback %dC instead of a real reading",
			temp_ret, GPSDO_MODEL_FALLBACK_C);
		last_temp_c100 = GPSDO_MODEL_FALLBACK_C * 100;
	} else {
		last_temp_c100 = initial_temp_c100;
		last_temp_read_ok = true;
		LOG_INF("initial temperature=%d (1/100 C)", (int)initial_temp_c100);
	}

	/* Seed po_offset and the model from the last persisted calibration (plan §6 step 19) so a
	 * cold start behaves like a warm one. A persisted model is not a genuine cold start, so
	 * growing-memory N starts at its saturated value instead of re-injecting high gain into an
	 * already-trustworthy model (plan §5 step 12). */
	int8_t persisted_po_offset;
	int16_t persisted_temp_c100;
	int16_t persisted_a_q8, persisted_b_q8, persisted_c_q8;

	if (codeplug_get_xo_tune(&persisted_po_offset, &persisted_temp_c100, &persisted_a_q8,
				 &persisted_b_q8, &persisted_c_q8)) {
		if (persisted_po_offset < GPSDO_PO_OFFSET_MIN) {
			persisted_po_offset = GPSDO_PO_OFFSET_MIN;
		} else if (persisted_po_offset > GPSDO_PO_OFFSET_MAX) {
			persisted_po_offset = GPSDO_PO_OFFSET_MAX;
		}
		po_offset = persisted_po_offset;
		model_a_q8 = persisted_a_q8;
		model_b_q8 = persisted_b_q8;
		model_c_q8 = persisted_c_q8;
		model_n = GPSDO_MODEL_N_MAX;
		LOG_INF("seeding po_offset=%d, model a_q8=%d b_q8=%d c_q8=%d from persisted "
			"calibration (converged at %d, 1/100 C)",
			(int)po_offset, (int)model_a_q8, (int)model_b_q8, (int)model_c_q8,
			(int)persisted_temp_c100);
	} else {
		LOG_INF("no persisted calibration, starting flat model (a=b=c=0), po_offset=0");
	}

	int ret = si4063_set_xo_tune(compute_target_xo_tune());

	if (ret < 0) {
		LOG_ERR("initial SET_PROPERTY GLOBAL_XO_TUNE failed (%d) -- P&O loop "
			"will keep running and retry the write on its next step, but the chip "
			"is not confirmed at the intended starting trim yet",
			ret);
	} else {
		current_xo_tune = compute_target_xo_tune();
		LOG_INF("XO_TUNE initialized to 0x%02x (default=0x%02x, po_offset=%d), "
			"P&O loop starting in STARTUP",
			(unsigned int)current_xo_tune, (unsigned int)GPSDO_XO_TUNE_DEFAULT,
			(int)po_offset);
	}
}
