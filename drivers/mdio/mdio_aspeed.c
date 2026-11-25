/*
 * Copyright (c) 2026 ASPEED Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT aspeed_ast1040_mdio

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/drivers/mdio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(mdio_aspeed, CONFIG_MDIO_LOG_LEVEL);

#define ASPEED_MDIO_CTRL		0x0
#define   ASPEED_MDIO_CTRL_FIRE		BIT(31)
#define   ASPEED_MDIO_CTRL_ST		BIT(28)
#define   ASPEED_MDIO_CTRL_OP		GENMASK(27, 26)
#define   ASPEED_MDIO_CTRL_PHYAD	GENMASK(25, 21)
#define   ASPEED_MDIO_CTRL_REGAD	GENMASK(20, 16)
#define   ASPEED_MDIO_CTRL_MIIWDATA	GENMASK(15, 0)

#define ASPEED_MDIO_DATA		0x4
#define   ASPEED_MDIO_DATA_IDLE		BIT(16)
#define   ASPEED_MDIO_DATA_MIIRDATA	GENMASK(15, 0)

#define ASPEED_MDIO_ST_C45		0
#define ASPEED_MDIO_ST_C22		1
#define ASPEED_MDIO_OP_C22_WRITE	1
#define ASPEED_MDIO_OP_C22_READ		2
#define ASPEED_MDIO_OP_C45_ADDR		0
#define ASPEED_MDIO_OP_C45_WRITE	1
#define ASPEED_MDIO_OP_C45_READ		3

#define ASPEED_MDIO_POLL_US		10
#define ASPEED_MDIO_TIMEOUT_US		1000

struct mdio_aspeed_config {
	mm_reg_t base;
	const struct pinctrl_dev_config *pcfg;
	struct reset_dt_spec reset;
};

struct mdio_aspeed_data {
	struct k_mutex lock;
};

/*
 * Send one MDIO frame and wait until the controller has finished it.
 * Caller must hold data->lock.
 */
static int mdio_aspeed_op(const struct device *dev, uint8_t st, uint8_t op,
			  uint8_t prtad, uint8_t regad, uint16_t wdata)
{
	const struct mdio_aspeed_config *cfg = dev->config;
	uint32_t ctrl;

	if (!WAIT_FOR(!(sys_read32(cfg->base + ASPEED_MDIO_CTRL) & ASPEED_MDIO_CTRL_FIRE),
		      ASPEED_MDIO_TIMEOUT_US, k_busy_wait(ASPEED_MDIO_POLL_US))) {
		LOG_ERR("busy before xfer");
		return -ETIMEDOUT;
	}

	ctrl = ASPEED_MDIO_CTRL_FIRE |
	       FIELD_PREP(ASPEED_MDIO_CTRL_ST, st) |
	       FIELD_PREP(ASPEED_MDIO_CTRL_OP, op) |
	       FIELD_PREP(ASPEED_MDIO_CTRL_PHYAD, prtad) |
	       FIELD_PREP(ASPEED_MDIO_CTRL_REGAD, regad) |
	       FIELD_PREP(ASPEED_MDIO_CTRL_MIIWDATA, wdata);

	sys_write32(ctrl, cfg->base + ASPEED_MDIO_CTRL);
	(void)sys_read32(cfg->base + ASPEED_MDIO_CTRL);	/* dummy read */

	if (!WAIT_FOR(!(sys_read32(cfg->base + ASPEED_MDIO_CTRL) & ASPEED_MDIO_CTRL_FIRE),
		      ASPEED_MDIO_TIMEOUT_US, k_busy_wait(ASPEED_MDIO_POLL_US))) {
		LOG_ERR("xfer timeout (st %u op %u phy %u reg %u)", st, op, prtad, regad);
		return -ETIMEDOUT;
	}

	return 0;
}

/* Fetch the data of the last read frame. Caller must hold data->lock. */
static int mdio_aspeed_get_data(const struct device *dev, uint16_t *rdata)
{
	const struct mdio_aspeed_config *cfg = dev->config;

	if (!WAIT_FOR(sys_read32(cfg->base + ASPEED_MDIO_DATA) & ASPEED_MDIO_DATA_IDLE,
		      ASPEED_MDIO_TIMEOUT_US, k_busy_wait(ASPEED_MDIO_POLL_US))) {
		LOG_ERR("read data not ready");
		return -ETIMEDOUT;
	}

	*rdata = FIELD_GET(ASPEED_MDIO_DATA_MIIRDATA,
			   sys_read32(cfg->base + ASPEED_MDIO_DATA));

	return 0;
}

static int mdio_aspeed_read(const struct device *dev, uint8_t prtad,
			    uint8_t regad, uint16_t *data)
{
	struct mdio_aspeed_data *priv = dev->data;
	int ret;

	if (prtad > 31 || regad > 31) {
		return -EINVAL;
	}

	k_mutex_lock(&priv->lock, K_FOREVER);
	ret = mdio_aspeed_op(dev, ASPEED_MDIO_ST_C22, ASPEED_MDIO_OP_C22_READ,
			     prtad, regad, 0);
	if (ret == 0) {
		ret = mdio_aspeed_get_data(dev, data);
	}
	k_mutex_unlock(&priv->lock);

	return ret;
}

static int mdio_aspeed_write(const struct device *dev, uint8_t prtad,
			     uint8_t regad, uint16_t data)
{
	struct mdio_aspeed_data *priv = dev->data;
	int ret;

	if (prtad > 31 || regad > 31) {
		return -EINVAL;
	}

	k_mutex_lock(&priv->lock, K_FOREVER);
	ret = mdio_aspeed_op(dev, ASPEED_MDIO_ST_C22, ASPEED_MDIO_OP_C22_WRITE,
			     prtad, regad, data);
	k_mutex_unlock(&priv->lock);

	return ret;
}

/*
 * Clause 45 uses two frames: an address frame, then a read / write frame.
 * The lock is held across both so no other access can change the MMD
 * address in between.
 */
static int mdio_aspeed_read_c45(const struct device *dev, uint8_t prtad,
				uint8_t devad, uint16_t regad, uint16_t *data)
{
	struct mdio_aspeed_data *priv = dev->data;
	int ret;

	if (prtad > 31 || devad > 31) {
		return -EINVAL;
	}

	k_mutex_lock(&priv->lock, K_FOREVER);
	ret = mdio_aspeed_op(dev, ASPEED_MDIO_ST_C45, ASPEED_MDIO_OP_C45_ADDR,
			     prtad, devad, regad);
	if (ret == 0) {
		ret = mdio_aspeed_op(dev, ASPEED_MDIO_ST_C45, ASPEED_MDIO_OP_C45_READ,
				     prtad, devad, 0);
	}
	if (ret == 0) {
		ret = mdio_aspeed_get_data(dev, data);
	}
	k_mutex_unlock(&priv->lock);

	return ret;
}

static int mdio_aspeed_write_c45(const struct device *dev, uint8_t prtad,
				 uint8_t devad, uint16_t regad, uint16_t data)
{
	struct mdio_aspeed_data *priv = dev->data;
	int ret;

	if (prtad > 31 || devad > 31) {
		return -EINVAL;
	}

	k_mutex_lock(&priv->lock, K_FOREVER);
	ret = mdio_aspeed_op(dev, ASPEED_MDIO_ST_C45, ASPEED_MDIO_OP_C45_ADDR,
			     prtad, devad, regad);
	if (ret == 0) {
		ret = mdio_aspeed_op(dev, ASPEED_MDIO_ST_C45, ASPEED_MDIO_OP_C45_WRITE,
				     prtad, devad, data);
	}
	k_mutex_unlock(&priv->lock);

	return ret;
}

static int mdio_aspeed_init(const struct device *dev)
{
	const struct mdio_aspeed_config *cfg = dev->config;
	struct mdio_aspeed_data *data = dev->data;
	int ret;

	k_mutex_init(&data->lock);

	ret = reset_line_deassert_dt(&cfg->reset);
	if (ret < 0) {
		LOG_ERR("reset deassert failed (%d)", ret);
		return ret;
	}

	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("pinctrl apply failed (%d)", ret);
		return ret;
	}

	return 0;
}

static const struct mdio_driver_api mdio_aspeed_api = {
	.read = mdio_aspeed_read,
	.write = mdio_aspeed_write,
	.read_c45 = mdio_aspeed_read_c45,
	.write_c45 = mdio_aspeed_write_c45,
};

#define MDIO_ASPEED_INIT(n)							\
	PINCTRL_DT_INST_DEFINE(n);						\
										\
	static const struct mdio_aspeed_config mdio_aspeed_config_##n = {	\
		.base = DT_INST_REG_ADDR(n),					\
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),			\
		.reset = RESET_DT_SPEC_INST_GET(n),				\
	};									\
										\
	static struct mdio_aspeed_data mdio_aspeed_data_##n;			\
										\
	DEVICE_DT_INST_DEFINE(n, mdio_aspeed_init, NULL,			\
			      &mdio_aspeed_data_##n, &mdio_aspeed_config_##n,	\
			      POST_KERNEL, CONFIG_MDIO_INIT_PRIORITY,		\
			      &mdio_aspeed_api);

DT_INST_FOREACH_STATUS_OKAY(MDIO_ASPEED_INIT)
