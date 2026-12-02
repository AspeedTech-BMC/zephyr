/*
 * Copyright (c) 2026 ASPEED Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT aspeed_ast10x0_g2_spis

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/misc/aspeed/spis_aspeed.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(spis_aspeed, CONFIG_SPI_LOG_LEVEL);

#define SPIS_CTRL			0x000
#define SPIS_CTRL_EN			BIT(0)

#define SPIS_INIT_ADR			0x010
#define SPIS_INIT_ADR_DONE		BIT(0)

#define SPIS_CONFIG			0x014
#define SPIS_CONFIG_CKDLY		GENMASK(17, 16)
#define SPIS_CONFIG_4B_MODE_SW		BIT(13)
#define SPIS_CONFIG_4B_MODE		BIT(12)

#define SPIS_INFO_CTRL			0x018
#define SPIS_INFO_CTRL_WP		BIT(31)
#define SPIS_INFO_CTRL_RP		BIT(30)
#define SPIS_INFO_CTRL_SEL		BIT(16)
#define SPIS_INFO_CTRL_OFFSET		GENMASK(7, 2)

#define SPIS_STATUS			0x01c
#define SPIS_STATUS_MASK		GENMASK(7, 0)

#define SPIS_DC_CNT			0x020
#define SPIS_DC_CNT_FIELDS		7
#define SPIS_DC_CNT_SHIFT(i)		((i) * 4)

#define SPIS_WP				0x0fc

#define SPIS_INFO(n)			(0x100 + ((n) * 4))
#define SPIS_INFO_WORDS			(SPIS_ASPEED_INFO_SIZE / 4)

#define SPIS_LOAD_TIMEOUT_US		10000

/* aspeed,addr-mode enum indexes */
#define SPIS_ADDR_MODE_HOST		0
#define SPIS_ADDR_MODE_3BYTE		1
#define SPIS_ADDR_MODE_4BYTE		2

struct spis_aspeed_config {
	mm_reg_t base;
	const struct pinctrl_dev_config *pcfg;
	struct reset_dt_spec reset;
	const struct device *clk_dev;
	clock_control_subsys_t clk_id;
	uint8_t ckdly;
	uint8_t addr_mode;
	uint8_t status_byte;
	uint8_t dummy_cycles[SPIS_DC_CNT_FIELDS];
	const uint8_t *jedec_id;
	uint16_t jedec_id_len;
};

struct spis_aspeed_data {
	struct k_mutex lock;
	/* Mirror of the Info RAM; its write port has no byte enables. */
	uint8_t info[SPIS_ASPEED_INFO_SIZE] __aligned(4);
	/* INFO_CTRL.INFO_OFFSET as written, in bytes. */
	uint32_t sfdp_offset;
};

static inline uint32_t spis_read(const struct spis_aspeed_config *cfg, uint32_t reg)
{
	return sys_read32(cfg->base + reg);
}

static inline void spis_write(const struct spis_aspeed_config *cfg, uint32_t val, uint32_t reg)
{
	sys_write32(val, cfg->base + reg);
}

static bool spis_wp_set(const struct spis_aspeed_config *cfg, uint32_t bit)
{
	return (spis_read(cfg, SPIS_WP) & bit) != 0U;
}

static bool spis_range_valid(uint32_t offset, size_t len)
{
	return offset < SPIS_ASPEED_INFO_SIZE && len <= SPIS_ASPEED_INFO_SIZE - offset;
}

/* Write the Info RAM words that cover [offset, offset + len) from the mirror. */
static void spis_info_flush(const struct device *dev, uint32_t offset, size_t len)
{
	const struct spis_aspeed_config *cfg = dev->config;
	struct spis_aspeed_data *data = dev->data;
	uint32_t first = offset / 4;
	uint32_t last = (offset + len - 1) / 4;

	for (uint32_t w = first; w <= last; w++) {
		spis_write(cfg, sys_get_le32(&data->info[w * 4]), SPIS_INFO(w));
	}
}

int spis_aspeed_enable(const struct device *dev, bool enable)
{
	const struct spis_aspeed_config *cfg = dev->config;

	if (spis_wp_set(cfg, SPIS_ASPEED_WP_CTRL)) {
		return -EACCES;
	}

	spis_write(cfg, enable ? SPIS_CTRL_EN : 0U, SPIS_CTRL);

	return 0;
}

int spis_aspeed_load(const struct device *dev, uint32_t addr)
{
	const struct spis_aspeed_config *cfg = dev->config;
	struct spis_aspeed_data *data = dev->data;
	bool done;
	int ret = 0;

	if ((addr % SPIS_ASPEED_LOAD_ALIGN) != 0U) {
		return -EINVAL;
	}

	/*
	 * A protected write is dropped and would leave INIT_DONE set from
	 * the previous load, so refuse instead of reporting success.
	 */
	if (spis_wp_set(cfg, SPIS_ASPEED_WP_INIT_ADR)) {
		return -EACCES;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	spis_write(cfg, addr, SPIS_INIT_ADR);
	done = WAIT_FOR((spis_read(cfg, SPIS_INIT_ADR) & SPIS_INIT_ADR_DONE) != 0U,
			SPIS_LOAD_TIMEOUT_US, k_busy_wait(1));
	if (!done) {
		LOG_ERR("%s: INIT_DONE not set for 0x%08x", dev->name, addr);
		ret = -ETIMEDOUT;
	}

	k_mutex_unlock(&data->lock);

	return ret;
}

int spis_aspeed_info_write(const struct device *dev, uint32_t offset, const uint8_t *buf,
			   size_t len)
{
	const struct spis_aspeed_config *cfg = dev->config;
	struct spis_aspeed_data *data = dev->data;

	if (len == 0U) {
		return 0;
	}

	if (buf == NULL || !spis_range_valid(offset, len)) {
		return -EINVAL;
	}

	if ((spis_read(cfg, SPIS_INFO_CTRL) & SPIS_INFO_CTRL_WP) != 0U) {
		return -EACCES;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	memcpy(&data->info[offset], buf, len);
	spis_info_flush(dev, offset, len);
	k_mutex_unlock(&data->lock);

	return 0;
}

int spis_aspeed_info_read(const struct device *dev, uint32_t offset, uint8_t *buf, size_t len)
{
	const struct spis_aspeed_config *cfg = dev->config;
	struct spis_aspeed_data *data = dev->data;
	uint32_t off_field;
	uint32_t first;
	uint32_t last;

	if (len == 0U) {
		return 0;
	}

	if (buf == NULL || !spis_range_valid(offset, len)) {
		return -EINVAL;
	}

	/* INFO_SEL switches the Info RAM read clock; only safe while idle. */
	if ((spis_read(cfg, SPIS_CTRL) & SPIS_CTRL_EN) != 0U) {
		return -EBUSY;
	}

	if (spis_wp_set(cfg, SPIS_ASPEED_WP_INFO_CTRL) ||
	    (spis_read(cfg, SPIS_INFO_CTRL) & SPIS_INFO_CTRL_RP) != 0U) {
		return -EACCES;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	off_field = data->sfdp_offset & SPIS_INFO_CTRL_OFFSET;
	first = offset / 4;
	last = (offset + len - 1) / 4;

	spis_write(cfg, SPIS_INFO_CTRL_SEL | off_field, SPIS_INFO_CTRL);

	for (uint32_t w = first; w <= last; w++) {
		uint8_t word[4];

		sys_put_le32(spis_read(cfg, SPIS_INFO(w)), word);
		for (uint32_t i = 0; i < 4; i++) {
			uint32_t pos = w * 4 + i;

			if (pos >= offset && pos < offset + len) {
				buf[pos - offset] = word[i];
			}
		}
	}

	spis_write(cfg, off_field, SPIS_INFO_CTRL);

	k_mutex_unlock(&data->lock);

	return 0;
}

int spis_aspeed_set_sfdp_offset(const struct device *dev, uint32_t offset)
{
	const struct spis_aspeed_config *cfg = dev->config;
	struct spis_aspeed_data *data = dev->data;

	if ((offset % 4) != 0U || offset >= SPIS_ASPEED_INFO_SIZE) {
		return -EINVAL;
	}

	if (spis_wp_set(cfg, SPIS_ASPEED_WP_INFO_CTRL)) {
		return -EACCES;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	data->sfdp_offset = offset;
	spis_write(cfg, offset & SPIS_INFO_CTRL_OFFSET, SPIS_INFO_CTRL);
	k_mutex_unlock(&data->lock);

	return 0;
}

int spis_aspeed_info_protect(const struct device *dev, bool write_protect, bool read_protect)
{
	const struct spis_aspeed_config *cfg = dev->config;
	struct spis_aspeed_data *data = dev->data;
	uint32_t val;

	if (spis_wp_set(cfg, SPIS_ASPEED_WP_INFO_CTRL)) {
		return -EACCES;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	/* WP and RP are write-1-to-set; each write also rewrites SEL and OFFSET. */
	val = data->sfdp_offset & SPIS_INFO_CTRL_OFFSET;
	if (write_protect) {
		val |= SPIS_INFO_CTRL_WP;
	}
	if (read_protect) {
		val |= SPIS_INFO_CTRL_RP;
	}
	spis_write(cfg, val, SPIS_INFO_CTRL);

	k_mutex_unlock(&data->lock);

	return 0;
}

int spis_aspeed_protect(const struct device *dev, uint32_t mask)
{
	const struct spis_aspeed_config *cfg = dev->config;

	if ((mask & ~SPIS_ASPEED_WP_ALL) != 0U) {
		return -EINVAL;
	}

	if (spis_wp_set(cfg, SPIS_ASPEED_WP_LOCK)) {
		return -EACCES;
	}

	spis_write(cfg, mask, SPIS_WP);

	return 0;
}

int spis_aspeed_is_4byte(const struct device *dev, bool *is_4byte)
{
	const struct spis_aspeed_config *cfg = dev->config;
	uint32_t prev;
	uint32_t cur = spis_read(cfg, SPIS_CONFIG);

	/* The live mode bit is not synchronized to PCLK; read until stable. */
	for (int i = 0; i < 4; i++) {
		prev = cur;
		cur = spis_read(cfg, SPIS_CONFIG);
		if (((prev ^ cur) & SPIS_CONFIG_4B_MODE) == 0U) {
			break;
		}
	}

	*is_4byte = (cur & SPIS_CONFIG_4B_MODE) != 0U;

	return 0;
}

int spis_aspeed_read_regs(const struct device *dev, struct spis_aspeed_regs *regs)
{
	const struct spis_aspeed_config *cfg = dev->config;

	regs->ctrl = spis_read(cfg, SPIS_CTRL);
	regs->init_adr = spis_read(cfg, SPIS_INIT_ADR);
	regs->config = spis_read(cfg, SPIS_CONFIG);
	regs->info_ctrl = spis_read(cfg, SPIS_INFO_CTRL);
	regs->status = spis_read(cfg, SPIS_STATUS);
	regs->dc_cnt = spis_read(cfg, SPIS_DC_CNT);
	regs->wp = spis_read(cfg, SPIS_WP);

	return 0;
}

static int spis_aspeed_build_dc_cnt(const struct device *dev, uint32_t *dc_cnt)
{
	const struct spis_aspeed_config *cfg = dev->config;
	uint32_t val = 0;

	for (int i = 0; i < SPIS_DC_CNT_FIELDS; i++) {
		uint8_t clocks = cfg->dummy_cycles[i];

		if (clocks < 1U || clocks > 8U) {
			LOG_ERR("%s: aspeed,dummy-cycles[%d] = %u, must be 1 to 8", dev->name, i,
				clocks);
			return -EINVAL;
		}
		val |= (uint32_t)(clocks - 1U) << SPIS_DC_CNT_SHIFT(i);
	}

	*dc_cnt = val;

	return 0;
}

static int spis_aspeed_init(const struct device *dev)
{
	const struct spis_aspeed_config *cfg = dev->config;
	struct spis_aspeed_data *data = dev->data;
	uint32_t config_val;
	uint32_t dc_cnt;
	uint32_t status;
	uint32_t rate;
	uint32_t wp;
	int ret;

	k_mutex_init(&data->lock);

	if (!device_is_ready(cfg->clk_dev)) {
		LOG_ERR("%s: clock controller not ready", dev->name);
		return -ENODEV;
	}

	/*
	 * The SPI engine does not run while this clock is stopped. Registers
	 * and the buffer fill still work, so the init checks below pass.
	 */
	ret = clock_control_on(cfg->clk_dev, cfg->clk_id);
	if (ret != 0) {
		LOG_ERR("%s: clock enable failed: %d", dev->name, ret);
		return ret;
	}

	if (!device_is_ready(cfg->reset.dev)) {
		LOG_ERR("%s: reset controller not ready", dev->name);
		return -ENODEV;
	}

	/* Deassert only: an assert would clear WP/lock set by an earlier boot stage. */
	ret = reset_line_deassert_dt(&cfg->reset);
	if (ret != 0) {
		LOG_ERR("%s: reset deassert failed: %d", dev->name, ret);
		return ret;
	}

	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret != 0) {
		LOG_ERR("%s: pinctrl failed: %d", dev->name, ret);
		return ret;
	}

	ret = spis_aspeed_build_dc_cnt(dev, &dc_cnt);
	if (ret != 0) {
		return ret;
	}

	wp = spis_read(cfg, SPIS_WP);
	if (wp != 0U) {
		LOG_WRN("%s: registers are write-protected (WP 0x%08x) until reset", dev->name,
			wp);
	}

	spis_write(cfg, 0, SPIS_CTRL);

	config_val = FIELD_PREP(SPIS_CONFIG_CKDLY, cfg->ckdly);
	if (cfg->addr_mode == SPIS_ADDR_MODE_3BYTE) {
		config_val |= SPIS_CONFIG_4B_MODE_SW;
	} else if (cfg->addr_mode == SPIS_ADDR_MODE_4BYTE) {
		config_val |= SPIS_CONFIG_4B_MODE_SW | SPIS_CONFIG_4B_MODE;
	}
	spis_write(cfg, config_val, SPIS_CONFIG);
	spis_write(cfg, dc_cnt, SPIS_DC_CNT);
	spis_write(cfg, cfg->status_byte, SPIS_STATUS);

	/*
	 * Check that the registers respond. Without its reset deasserted,
	 * every read returns the PRData idle value 0x53495053.
	 * Skipped when an earlier stage write-protected STATUS.
	 */
	if ((wp & SPIS_ASPEED_WP_STATUS) == 0U) {
		status = spis_read(cfg, SPIS_STATUS);
		if (status != cfg->status_byte) {
			LOG_ERR("%s: STATUS reads 0x%08x after writing 0x%02x", dev->name, status,
				cfg->status_byte);
			return -EIO;
		}
	}

	/* SEL = 0 gives the Info RAM read port to the SPI engine. */
	data->sfdp_offset = 0;
	spis_write(cfg, 0, SPIS_INFO_CTRL);

	/* The Info RAM is not initialized by reset. */
	memset(data->info, 0, sizeof(data->info));
	if (cfg->jedec_id_len != 0U) {
		memcpy(data->info, cfg->jedec_id, cfg->jedec_id_len);
	}
	spis_info_flush(dev, 0, SPIS_ASPEED_INFO_SIZE);

	if (clock_control_get_rate(cfg->clk_dev, cfg->clk_id, &rate) == 0) {
		LOG_DBG("%s: clock %u Hz", dev->name, rate);
	}

	return 0;
}

#define SPIS_ASPEED_JEDEC_ID(n)                                                                    \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, jedec_id),                                            \
		    (spis_aspeed_jedec_id_##n), (NULL))

#define SPIS_ASPEED_JEDEC_ID_DEFINE(n)                                                             \
	IF_ENABLED(DT_INST_NODE_HAS_PROP(n, jedec_id),                                             \
		   (BUILD_ASSERT(DT_INST_PROP_LEN(n, jedec_id) <= SPIS_ASPEED_INFO_SIZE,           \
				 "jedec-id does not fit in the Info RAM");                         \
		    static const uint8_t spis_aspeed_jedec_id_##n[] = DT_INST_PROP(n, jedec_id);))

#define SPIS_ASPEED_INIT(n)                                                                        \
	BUILD_ASSERT(DT_INST_PROP_LEN(n, aspeed_dummy_cycles) == SPIS_DC_CNT_FIELDS,               \
		     "aspeed,dummy-cycles needs 7 entries");                                       \
	BUILD_ASSERT(DT_INST_PROP(n, aspeed_status_byte) <= SPIS_STATUS_MASK,                      \
		     "aspeed,status-byte must fit in 8 bits");                                     \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	SPIS_ASPEED_JEDEC_ID_DEFINE(n)                                                             \
	static const struct spis_aspeed_config spis_aspeed_config_##n = {                          \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.reset = RESET_DT_SPEC_INST_GET(n),                                                \
		.clk_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                  \
		.clk_id = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, clk_id),                  \
		.ckdly = DT_INST_PROP(n, aspeed_ckdly),                                            \
		.addr_mode = DT_INST_ENUM_IDX(n, aspeed_addr_mode),                                \
		.status_byte = DT_INST_PROP(n, aspeed_status_byte),                                \
		.dummy_cycles = DT_INST_PROP(n, aspeed_dummy_cycles),                              \
		.jedec_id = SPIS_ASPEED_JEDEC_ID(n),                                               \
		.jedec_id_len = DT_INST_PROP_LEN_OR(n, jedec_id, 0),                               \
	};                                                                                         \
	static struct spis_aspeed_data spis_aspeed_data_##n;                                       \
	DEVICE_DT_INST_DEFINE(n, spis_aspeed_init, NULL, &spis_aspeed_data_##n,                    \
			      &spis_aspeed_config_##n, POST_KERNEL,                                \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, NULL);

DT_INST_FOREACH_STATUS_OKAY(SPIS_ASPEED_INIT)
