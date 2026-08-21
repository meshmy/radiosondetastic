// SPDX-License-Identifier: MIT

#include <string.h>
#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>

#include "si4063.h"
#include "../codeplug.h"
#include "../console_cmd.h"
#include "../hex.h"

LOG_MODULE_REGISTER(si4063);

/* Command/property encodings cross-referenced against Silicon Labs AN633 (EZRadioPRO API);
 * board-specific constants are hardware facts about this exact board */

// Set at the end of a successful si4063_init(); see si4063_tcxo_ready() in si4063.h
static bool si4063_tcxo_confirmed;

bool si4063_tcxo_ready(void)
{
	return si4063_tcxo_confirmed;
}

/* Raw SPI1 bring-up -- no Zephyr si446x driver exists upstream. Protocol is Si446x's CTS-polling
 * scheme (AN633). SDN/GPIO2/GPIO3 are plain zephyr,user GPIOs, not part of &spi1. */
#define SI4063_CMD_POWER_UP        0x02
#define SI4063_CMD_PART_INFO       0x01
#define SI4063_CMD_FUNC_INFO       0x10
#define SI4063_CMD_READ_CMD_BUFF   0x44
#define SI4063_CMD_SET_PROPERTY    0x11
#define SI4063_CMD_GPIO_PIN_CFG    0x13
#define SI4063_CMD_GET_ADC_READING 0x14
/* START_TX is not used -- it's the packet-handler entry point; this project drives TX directly
 * via GPIO3, with no packet framing */
#define SI4063_CMD_CHANGE_STATE    0x34
#define SI4063_STATE_READY         0x03
#define SI4063_STATE_TX            0x07

// SET_PROPERTY addresses (GROUP,NUMBER) pairs; GLOBAL_CLK_CFG is group 0x00 prop 0x01
#define SI4063_PROP_GROUP_GLOBAL                0x00
#define SI4063_PROP_GLOBAL_CLK_CFG              0x01
// DIV_CLK_EN=1, DIV_CLK_SEL=001 selects TCXO/2 (plan §2.1)
#define SI4063_GLOBAL_CLK_CFG_DIV_CLK_TCXO_DIV2 0x48

/* GLOBAL_XO_TUNE (plan §2.3/§5 step 11, gpsdo.c): group 0x00 prop 0x00, the crystal/TCXO trim
 * register the GPSDO loop steers */
#define SI4063_PROP_GLOBAL_XO_TUNE 0x00

// GLOBAL_CLK_CFG alone doesn't route DIV_CLK to a pin -- GPIO_PIN_CFG (0x13) is also needed
#define SI4063_GPIO_PIN_CFG_DO_NOTHING         0x00
#define SI4063_GPIO_PIN_CFG_GPIO2_DIV_CLK      0x07
// CMOS input for direct-mode TX data (PA4 here, plan §2.2)
#define SI4063_GPIO_PIN_CFG_GPIO3_CMOS_INPUT   0x04
#define SI4063_GPIO_PIN_CFG_SDO_OUTPUT         11
#define SI4063_GPIO_PIN_CFG_DRIVE_STRENGTH_LOW 0x03

// GET_ADC_READING (0x14, plan §5 step 12): raw*568/256-2970 converts to deci-C
#define SI4063_ADC_EN_TEMPERATURE 0x10

#define SI4063_CMD_GET_PROPERTY 0x12

#define SI4063_PROP_GROUP_MODEM        0x20
#define SI4063_PROP_GROUP_PA           0x22
#define SI4063_PROP_GROUP_FREQ_CONTROL 0x40

#define SI4063_PROP_MODEM_MOD_TYPE    0x00
#define SI4063_PROP_MODEM_FREQ_DEV    0x0A
#define SI4063_PROP_MODEM_CLKGEN_BAND 0x51
#define SI4063_PROP_PA_PWR_LVL        0x01
#define SI4063_PROP_FREQ_CONTROL_INTE 0x00

/* Direct async FSK from GPIO3 -- PA4 has no timer AF on STM32F1, so direct mode is the only
 * option */
#define SI4063_MODEM_MOD_TYPE_ASYNC_FSK_GPIO3 0xEA

/* Target AFSK/FSK deviation, plan §7 step 20 -- fixed, not user-configurable
 * (unlike frequency/power), so it lives here rather than in codeplug.c */
#define SI4063_TX_DEVIATION_HZ 2600UL

#define SI4063_CTS_READY         0xFF
#define SI4063_CTS_POLL_TRIES    5000
#define SI4063_CTS_POLL_DELAY_US 200

/* External 25.6MHz TCXO, not internal crystal. POWER_UP must be the first command after
 * POR/SDN release -- CTS won't assert for anything else first. */
#define SI4063_TCXO_HZ 25600000UL

static const struct gpio_dt_spec si4063_sdn =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), si4063_sdn_gpios);
static const struct gpio_dt_spec si4063_gpio2 =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), si4063_gpio2_gpios);
static const struct gpio_dt_spec si4063_gpio3 =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), si4063_gpio3_gpios);

static const struct spi_dt_spec si4063_spi = SPI_DT_SPEC_GET(
	DT_NODELABEL(si4063), SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_MASTER);

/* Same bus/CS as si4063_spi but SPI_HOLD_ON_CS|SPI_LOCK_ON, for the CTS-poll-then-response half
 * of si4063_cmd() so NSEL stays asserted; spi_release() forces it back up */
static const struct spi_dt_spec si4063_spi_hold = SPI_DT_SPEC_GET(
	DT_NODELABEL(si4063),
	SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_MASTER | SPI_HOLD_ON_CS | SPI_LOCK_ON);

static void si4063_hex(const uint8_t *data, size_t len, char *out, size_t out_size)
{
	for (size_t i = 0; i < len && 2 * i + 2 < out_size; i++) {
		byte_to_hex(data[i], &out[2 * i]);
	}
	out[MIN(2 * len, out_size - 1)] = '\0';
}

/* si4063_cmd() runs only sequentially, so its SPI buffers are static, not stack locals -- a prior
 * stack-local version corrupted a saved return address under main()'s 640-byte stack */
#define SI4063_CMD_MAX_ARGS 9
#define SI4063_CMD_MAX_RESP 8

static uint8_t si4063_cmd_tx[1 + SI4063_CMD_MAX_ARGS];
static struct spi_buf si4063_cmd_tx_buf = {.buf = si4063_cmd_tx};
static struct spi_buf_set si4063_cmd_tx_set = {.buffers = &si4063_cmd_tx_buf, .count = 1};

static uint8_t si4063_cts_tx[2] = {SI4063_CMD_READ_CMD_BUFF, 0x00};
static uint8_t si4063_cts_rx[2];
static struct spi_buf si4063_cts_tx_buf = {.buf = si4063_cts_tx, .len = sizeof(si4063_cts_tx)};
static struct spi_buf_set si4063_cts_tx_set = {.buffers = &si4063_cts_tx_buf, .count = 1};
static struct spi_buf si4063_cts_rx_buf = {.buf = si4063_cts_rx, .len = sizeof(si4063_cts_rx)};
static struct spi_buf_set si4063_cts_rx_set = {.buffers = &si4063_cts_rx_buf, .count = 1};

/* Dummy TX / response RX for the response-clock-out step -- no leading READ_CMD_BUFF byte here,
 * see si4063_cmd()'s comment on why */
static uint8_t si4063_resp_tx[SI4063_CMD_MAX_RESP];
static struct spi_buf si4063_resp_tx_buf = {.buf = si4063_resp_tx};
static struct spi_buf_set si4063_resp_tx_set = {.buffers = &si4063_resp_tx_buf, .count = 1};
static struct spi_buf si4063_resp_rx_buf;
static struct spi_buf_set si4063_resp_rx_set = {.buffers = &si4063_resp_rx_buf, .count = 1};

/* Issues cmd(+args), polls READ_CMD_BUFF for CTS=0xFF, then clocks the response inside ONE
 * continuous NSEL-low transaction (AN633 §7.3). CTS is byte [1], not [0]. */
static int si4063_cmd(uint8_t cmd, const uint8_t *args, size_t args_len, uint8_t *resp,
		      size_t resp_len)
{
	if (args_len > SI4063_CMD_MAX_ARGS || resp_len > SI4063_CMD_MAX_RESP) {
		return -EINVAL;
	}

	si4063_cmd_tx[0] = cmd;
	if (args_len) {
		memcpy(&si4063_cmd_tx[1], args, args_len);
	}
	si4063_cmd_tx_buf.len = 1 + args_len;

	int ret = spi_write_dt(&si4063_spi, &si4063_cmd_tx_set);

	if (ret < 0) {
		return ret;
	}

	/* Poll with a minimal 2-byte exchange; a failed attempt releases CS before retrying (AN633
	 * Fig 6). CTS is byte [1], arriving a byte-time after the opcode. */
	bool cts_ready = false;

	for (int tries = 0; tries < SI4063_CTS_POLL_TRIES; tries++) {
		ret = spi_transceive_dt(&si4063_spi_hold, &si4063_cts_tx_set, &si4063_cts_rx_set);
		if (ret < 0) {
			spi_release(si4063_spi_hold.bus, &si4063_spi_hold.config);
			return ret;
		}
		if (si4063_cts_rx[1] == SI4063_CTS_READY) {
			cts_ready = true;
			break;
		}
		spi_release(si4063_spi_hold.bus, &si4063_spi_hold.config);
		k_busy_wait(SI4063_CTS_POLL_DELAY_US);
	}

	if (!cts_ready) {
		spi_release(si4063_spi_hold.bus, &si4063_spi_hold.config);
		return -ETIMEDOUT;
	}

	if (!resp || !resp_len) {
		spi_release(si4063_spi_hold.bus, &si4063_spi_hold.config);
		return 0;
	}

	/* CS still held low from the successful CTS check -- continue clocking resp_len more bytes
	 * on the same transaction, no re-assert/re-send */
	si4063_resp_tx_buf.len = resp_len;
	si4063_resp_rx_buf.buf = resp;
	si4063_resp_rx_buf.len = resp_len;

	ret = spi_transceive_dt(&si4063_spi_hold, &si4063_resp_tx_set, &si4063_resp_rx_set);
	spi_release(si4063_spi_hold.bus, &si4063_spi_hold.config);

	return ret < 0 ? ret : 0;
}

void si4063_init(void)
{
	if (!gpio_is_ready_dt(&si4063_sdn)) {
		LOG_ERR("Si4063 SDN: GPIO not ready");
		return;
	}
	gpio_pin_configure_dt(&si4063_sdn, GPIO_OUTPUT_ACTIVE);
	LOG_DBG("Si4063: SDN asserted (shutdown)");
	k_msleep(1);
	gpio_pin_set_dt(&si4063_sdn, 0);
	LOG_DBG("Si4063: SDN released, waiting for POR");
	k_msleep(20);

	/* SDN is double-toggled before POWER_UP -- a single release got CTS responding but
	 * PART_INFO/FUNC_INFO decoded implausibly, consistent with an unclean POR */
	gpio_pin_set_dt(&si4063_sdn, 1);
	k_msleep(1);
	gpio_pin_set_dt(&si4063_sdn, 0);
	LOG_DBG("Si4063: SDN double-toggled, waiting for POR again");
	k_msleep(20);

	if (gpio_is_ready_dt(&si4063_gpio2)) {
		gpio_pin_configure_dt(&si4063_gpio2, GPIO_INPUT);
	} else {
		LOG_WRN("Si4063 GPIO2: GPIO not ready");
	}
	if (gpio_is_ready_dt(&si4063_gpio3)) {
		gpio_pin_configure_dt(&si4063_gpio3, GPIO_INPUT);
	} else {
		LOG_WRN("Si4063 GPIO3: GPIO not ready");
	}

	if (!spi_is_ready_dt(&si4063_spi)) {
		LOG_ERR("Si4063: SPI1 not ready");
		return;
	}

	uint8_t power_up_args[6] = {
		0x01, // FUNC = power up into EZRadioPRO functional mode
		0x01, // XTAL_OPTS = reference signal from external TCXO
		(SI4063_TCXO_HZ >> 24) & 0xFF,
		(SI4063_TCXO_HZ >> 16) & 0xFF,
		(SI4063_TCXO_HZ >> 8) & 0xFF,
		SI4063_TCXO_HZ & 0xFF,
	};

	int ret = si4063_cmd(SI4063_CMD_POWER_UP, power_up_args, sizeof(power_up_args), NULL, 0);
	if (ret < 0) {
		LOG_ERR("Si4063: POWER_UP failed (%d)", ret);
		return;
	}
	LOG_INF("Si4063: POWER_UP complete (TCXO %u Hz)", (unsigned int)SI4063_TCXO_HZ);

	static uint8_t part_info[8];

	ret = si4063_cmd(SI4063_CMD_PART_INFO, NULL, 0, part_info, sizeof(part_info));

	if (ret < 0) {
		LOG_ERR("Si4063: PART_INFO failed (%d)", ret);
		return;
	}
	static char hex[17];

	si4063_hex(part_info, sizeof(part_info), hex, sizeof(hex));
	LOG_INF("Si4063: PART_INFO raw=0x%s (chiprev,part[2],pbuild,...)", hex);

	static uint8_t func_info[6];

	ret = si4063_cmd(SI4063_CMD_FUNC_INFO, NULL, 0, func_info, sizeof(func_info));
	if (ret < 0) {
		LOG_ERR("Si4063: FUNC_INFO failed (%d)", ret);
		return;
	}
	si4063_hex(func_info, sizeof(func_info), hex, sizeof(hex));
	LOG_INF("Si4063: FUNC_INFO raw=0x%s (revext,revbranch,revint,patch[2],func)", hex);

	/* SET_PROPERTY has no response payload -- same resp=NULL shape as POWER_UP. Args: GROUP,
	 * NUM_PROPS, START_PROP, then NUM_PROPS value bytes. */
	uint8_t set_prop_args[4] = {
		SI4063_PROP_GROUP_GLOBAL,
		0x01, // NUM_PROPS
		SI4063_PROP_GLOBAL_CLK_CFG,
		SI4063_GLOBAL_CLK_CFG_DIV_CLK_TCXO_DIV2,
	};

	ret = si4063_cmd(SI4063_CMD_SET_PROPERTY, set_prop_args, sizeof(set_prop_args), NULL, 0);
	if (ret < 0) {
		LOG_ERR("Si4063: GLOBAL_CLK_CFG SET_PROPERTY failed (%d)", ret);
		return;
	}
	LOG_INF("Si4063: GLOBAL_CLK_CFG set (DIV_CLK enabled, expect 12.8MHz on PD0)");

	// Routes GPIO2's pin function to DIV_CLK output -- GLOBAL_CLK_CFG alone doesn't reach PD0
	uint8_t gpio_pin_cfg_args[7] = {
		SI4063_GPIO_PIN_CFG_DO_NOTHING,       // GPIO0
		SI4063_GPIO_PIN_CFG_DO_NOTHING,       // GPIO1
		SI4063_GPIO_PIN_CFG_GPIO2_DIV_CLK,    // GPIO2 -> PD0
		SI4063_GPIO_PIN_CFG_GPIO3_CMOS_INPUT, // GPIO3 -> PA4
		SI4063_GPIO_PIN_CFG_DO_NOTHING,       // NIRQ
		SI4063_GPIO_PIN_CFG_SDO_OUTPUT,       // SDO
		SI4063_GPIO_PIN_CFG_DRIVE_STRENGTH_LOW,
	};

	ret = si4063_cmd(SI4063_CMD_GPIO_PIN_CFG, gpio_pin_cfg_args, sizeof(gpio_pin_cfg_args),
			 NULL, 0);
	if (ret < 0) {
		LOG_ERR("Si4063: GPIO_PIN_CFG failed (%d)", ret);
		return;
	}
	LOG_INF("Si4063: GPIO_PIN_CFG set (GPIO2 routed to DIV_CLK output)");

	si4063_tcxo_confirmed = true;
}

int si4063_set_xo_tune(uint8_t value)
{
	uint8_t set_prop_args[4] = {
		SI4063_PROP_GROUP_GLOBAL,
		0x01, // NUM_PROPS
		SI4063_PROP_GLOBAL_XO_TUNE,
		value,
	};

	return si4063_cmd(SI4063_CMD_SET_PROPERTY, set_prop_args, sizeof(set_prop_args), NULL, 0);
}

int si4063_read_temperature_c100(int32_t *out_c100)
{
	uint8_t adc_args[2] = {
		SI4063_ADC_EN_TEMPERATURE,
		0x00, // reserved/GPIO-select, unused for a temperature-only reading
	};
	uint8_t resp[6];

	int ret = si4063_cmd(SI4063_CMD_GET_ADC_READING, adc_args, sizeof(adc_args), resp,
			     sizeof(resp));

	if (ret < 0) {
		return ret;
	}

	/* TEMP_ADC is the third 16-bit field -- see SI4063_ADC_EN_TEMPERATURE for
	 * layout/confidence */
	int32_t raw = (int32_t)(((uint32_t)resp[4] << 8) | resp[5]);
	int32_t deci_c = raw * 568 / 256 - 2970;

	*out_c100 = deci_c * 10;
	return 0;
}

// Output divider/band selection for the PLL frequency math (plan §7 step 20)
static void si4063_freq_band(uint32_t freq_hz, uint8_t *outdiv, uint8_t *band)
{
	if (freq_hz < 177000000UL) {
		*outdiv = 24;
		*band = 5;
	} else if (freq_hz < 239000000UL) {
		*outdiv = 16;
		*band = 4;
	} else if (freq_hz < 353000000UL) {
		*outdiv = 12;
		*band = 3;
	} else if (freq_hz < 525000000UL) {
		*outdiv = 8;
		*band = 2;
	} else if (freq_hz < 705000000UL) {
		*outdiv = 6;
		*band = 1;
	} else {
		*outdiv = 4;
		*band = 0;
	}
}

/* Direct-mode async FSK TX config (plan §7 step 20): MOD_TYPE, CLKGEN_BAND+FREQ_CONTROL, FREQ_DEV,
 * PA_PWR_LVL, then PA4 to GPIO output; integer-only PLL math (no FPU on this target) */
int si4063_configure_tx(uint32_t freq_hz, uint8_t power)
{
	uint8_t outdiv, band;
	int ret;
	const char *stage;

	uint8_t mod_type_args[4] = {
		SI4063_PROP_GROUP_MODEM,
		0x01, // NUM_PROPS
		SI4063_PROP_MODEM_MOD_TYPE,
		SI4063_MODEM_MOD_TYPE_ASYNC_FSK_GPIO3,
	};

	stage = "MOD_TYPE";
	ret = si4063_cmd(SI4063_CMD_SET_PROPERTY, mod_type_args, sizeof(mod_type_args), NULL, 0);
	if (ret < 0) {
		goto fail;
	}

	si4063_freq_band(freq_hz, &outdiv, &band);

	uint8_t clkgen_args[4] = {
		SI4063_PROP_GROUP_MODEM,
		0x01, // NUM_PROPS
		SI4063_PROP_MODEM_CLKGEN_BAND,
		(uint8_t)(0x08 + band), // 0x08 = SY_SEL high-performance mode
	};

	stage = "CLKGEN_BAND";
	ret = si4063_cmd(SI4063_CMD_SET_PROPERTY, clkgen_args, sizeof(clkgen_args), NULL, 0);
	if (ret < 0) {
		goto fail;
	}

	uint32_t f_pfd = 2 * SI4063_TCXO_HZ / outdiv;
	uint32_t div = freq_hz / f_pfd;
	uint32_t n = div - 1;
	uint32_t r = freq_hz % f_pfd; // < f_pfd
	uint32_t m = (uint32_t)(((uint64_t)r << 19) / f_pfd) + (1UL << 19);

	uint8_t freq_args[9] = {
		SI4063_PROP_GROUP_FREQ_CONTROL,
		0x06, // NUM_PROPS: INTE, 3x FRAC, 2x CHANNEL_STEP_SIZE
		SI4063_PROP_FREQ_CONTROL_INTE,
		(uint8_t)n,
		(uint8_t)((m >> 16) & 0xFF),
		(uint8_t)((m >> 8) & 0xFF),
		(uint8_t)(m & 0xFF),
		0x00, // CHANNEL_STEP_SIZE hi -- unused, EZ-hopping not used here
		0x02, // CHANNEL_STEP_SIZE lo
	};

	stage = "FREQ_CONTROL";
	ret = si4063_cmd(SI4063_CMD_SET_PROPERTY, freq_args, sizeof(freq_args), NULL, 0);
	if (ret < 0) {
		goto fail;
	}

	uint32_t deviation = (uint32_t)(((uint64_t)SI4063_TX_DEVIATION_HZ << 19) / f_pfd);

	uint8_t dev_args[6] = {
		SI4063_PROP_GROUP_MODEM,
		0x03, // NUM_PROPS
		SI4063_PROP_MODEM_FREQ_DEV,
		(uint8_t)((deviation >> 16) & 0xFF),
		(uint8_t)((deviation >> 8) & 0xFF),
		(uint8_t)(deviation & 0xFF),
	};

	stage = "FREQ_DEV";
	ret = si4063_cmd(SI4063_CMD_SET_PROPERTY, dev_args, sizeof(dev_args), NULL, 0);
	if (ret < 0) {
		goto fail;
	}

	uint8_t pa_args[4] = {
		SI4063_PROP_GROUP_PA,
		0x01, // NUM_PROPS
		SI4063_PROP_PA_PWR_LVL,
		(uint8_t)(power & 0x7F),
	};

	stage = "PA_PWR_LVL";
	ret = si4063_cmd(SI4063_CMD_SET_PROPERTY, pa_args, sizeof(pa_args), NULL, 0);
	if (ret < 0) {
		goto fail;
	}

	if (gpio_is_ready_dt(&si4063_gpio3)) {
		gpio_pin_configure_dt(&si4063_gpio3, GPIO_OUTPUT_INACTIVE);
	} else {
		// Shared with afsk.c's background TX path (§2.9)
		if (console_cmd_is_background()) {
			printk("#");
		}
		LOG_WRN("Si4063 GPIO3/PA4: GPIO not ready, cannot configure as output");
	}

	return 0;

fail:
	if (console_cmd_is_background()) {
		printk("#");
	}
	LOG_ERR("Si4063: %s SET_PROPERTY failed (%d)", stage, ret);
	return ret;
}

/* Fields, in order: MODEM_MOD_TYPE, MODEM_CLKGEN_BAND, FREQ_CONTROL_INTE,
 * FREQ_CONTROL_FRAC[3], MODEM_FREQ_DEV[3], PA_PWR_LVL */
#define SI4063_TX_READBACK_LEN 10

/* Reads back every SET_PROPERTY write si4063_configure_tx() made, via GET_PROPERTY -- console-only
 * verification aid (plan §7 step 20). out needs SI4063_TX_READBACK_LEN bytes. */
int si4063_read_tx_config(uint8_t *out)
{
	uint8_t args[3];
	int ret;

	args[0] = SI4063_PROP_GROUP_MODEM;
	args[1] = 0x01;
	args[2] = SI4063_PROP_MODEM_MOD_TYPE;
	ret = si4063_cmd(SI4063_CMD_GET_PROPERTY, args, sizeof(args), &out[0], 1);
	if (ret < 0) {
		return ret;
	}

	args[2] = SI4063_PROP_MODEM_CLKGEN_BAND;
	ret = si4063_cmd(SI4063_CMD_GET_PROPERTY, args, sizeof(args), &out[1], 1);
	if (ret < 0) {
		return ret;
	}

	args[0] = SI4063_PROP_GROUP_FREQ_CONTROL;
	args[1] = 0x04;
	args[2] = SI4063_PROP_FREQ_CONTROL_INTE;
	ret = si4063_cmd(SI4063_CMD_GET_PROPERTY, args, sizeof(args), &out[2], 4);
	if (ret < 0) {
		return ret;
	}

	args[0] = SI4063_PROP_GROUP_MODEM;
	args[1] = 0x03;
	args[2] = SI4063_PROP_MODEM_FREQ_DEV;
	ret = si4063_cmd(SI4063_CMD_GET_PROPERTY, args, sizeof(args), &out[6], 3);
	if (ret < 0) {
		return ret;
	}

	args[0] = SI4063_PROP_GROUP_PA;
	args[1] = 0x01;
	args[2] = SI4063_PROP_PA_PWR_LVL;
	return si4063_cmd(SI4063_CMD_GET_PROPERTY, args, sizeof(args), &out[9], 1);
}

/* Keys the PA into TX (plan §7 step 23) -- must follow si4063_configure_tx(), and GPIO3 should
 * already be toggling before this runs or a brief unmodulated carrier radiates.
 *
 * No extra MCU-side settle delay belongs here: per the Si4063 datasheet §3.3.7 ("TX State")
 * and Table 2, this blocking CHANGE_STATE command's CTS wait already brackets the chip's own
 * PLL-lock (tLOCK, 50us typ, includes VCO calibration) and PA ramp-up (Table 13, 1.25-20us
 * depending on TC[3:0]) -- CTS only asserts once both are complete. That's tens of
 * microseconds, already fully absorbed by si4063_cmd()'s CTS poll. The multi-hundred-
 * millisecond settle a real receiver's AGC/squelch/bit-sync needs is not a property of this
 * chip at all; it's supplied on the air by ax25.c's AX25_PREAMBLE_FLAGS leading-flag run. */
int si4063_enter_tx_state(void)
{
	uint8_t args[1] = {SI4063_STATE_TX};

	return si4063_cmd(SI4063_CMD_CHANGE_STATE, args, sizeof(args), NULL, 0);
}

/* Returns to READY/idle -- idempotent, callers don't need to track state. Blocking; afsk.c defers
 * this to the workqueue when ending TX from its TIM3 ISR. */
int si4063_enter_ready_state(void)
{
	uint8_t args[1] = {SI4063_STATE_READY};

	return si4063_cmd(SI4063_CMD_CHANGE_STATE, args, sizeof(args), NULL, 0);
}

// --- console command ("si4063 ...") ------------------------------------

static int cmd_tx(void)
{
	const struct codeplug_settings *cfg = codeplug_get();
	int ret = si4063_configure_tx(cfg->tx_freq_hz, cfg->tx_power);

	if (ret < 0) {
		LOG_WRN("si4063: tx configuration failed (%d)", ret);
		return ret;
	}

	static uint8_t readback[SI4063_TX_READBACK_LEN];

	ret = si4063_read_tx_config(readback);
	if (ret < 0) {
		LOG_WRN("si4063: tx readback failed (%d)", ret);
		return ret;
	}

	static char hex[2 * SI4063_TX_READBACK_LEN + 1];

	si4063_hex(readback, sizeof(readback), hex, sizeof(hex));
	LOG_INF("si4063: tx applied freq=%u power=%u", (unsigned int)cfg->tx_freq_hz,
		(unsigned int)cfg->tx_power);
	LOG_INF("si4063: readback raw=0x%s "
		"(mod_type,clkgen_band,freq_inte,freq_frac[3],dev[3],pa_pwr_lvl)",
		hex);
	return 0;
}

static int si4063_tx_cmd(const char *args)
{
	args = console_args_trim(args);

	if (args == NULL || *args == '\0' || strcmp(args, "tx") == 0) {
		return cmd_tx();
	}
	LOG_WRN("usage: si4063 tx");
	return -EINVAL;
}

CONSOLE_CMD_REGISTER(si4063, si4063_tx_cmd, "tx");
