/*
 * Copyright (c) 2026 ASPEED Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT lattice_sspi_fpga

#include <errno.h>
#include <limits.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/fpga.h>
/* Used by the spi_nor_ops in spi.h, which does not declare it. */
struct spi_nor_op_info;
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "fpga_lattice_sspi.h"
#include "lattice_sspiem/SSPIEm.h"
#include "lattice_sspiem/core.h"
#include "lattice_sspiem/hardware.h"
#include "lattice_sspiem/intrface.h"

LOG_MODULE_REGISTER(fpga_lattice_sspi);

/* The SSPI Embedded library keeps its state in globals. */
BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1,
	     "only one lattice,sspi-fpga instance is supported");

/*
 * With CONFIG_SPI_ASYNC, spi_context_release() drops the lock after a
 * synchronous call even with SPI_LOCK_ON, so lattice_sspi_lock() would
 * not keep the controllers locked.
 */
BUILD_ASSERT(!IS_ENABLED(CONFIG_SPI_ASYNC),
	     "CONFIG_SPI_ASYNC is not supported");

/* Accept any algorithm ID in the .sea header. */
#define SSPI_ALGO_ID_ANY 0xFFFFFFFFU

/* Controllers locked during a run, the FPGA's own controller first. */
enum {
	LATTICE_SSPI_CTRL_BUS,
	LATTICE_SSPI_CTRL_ALGO,
	LATTICE_SSPI_CTRL_DATA,
	LATTICE_SSPI_NUM_CTRLS,
};

struct lattice_sspi_config {
	const struct device *ctrls[LATTICE_SSPI_NUM_CTRLS];
	const struct device *flashes[2];
	mm_reg_t ctrl_base;
	mm_reg_t cs_window;
	uint8_t cs;
	struct lattice_sspi_image algo;
	struct lattice_sspi_image data;
};

struct lattice_sspi_data {
	struct k_mutex lock;
	bool has_run;
	int last_ret;
};

/*
 * spi_transceive() with no buffers only takes the controller lock, and
 * SPI_LOCK_ON keeps it until spi_release().
 */
static const struct spi_config lattice_sspi_lock_cfg = {
	/* Unused, but spi_context_wait_for_completion() divides by it. */
	.frequency = 1000000,
	.operation = SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_LOCK_ON,
	.slave = 0,
};

/* A controller listed twice is locked once, so it is released once. */
static bool lattice_sspi_ctrl_listed_before(const struct lattice_sspi_config *cfg,
					    size_t i)
{
	for (size_t j = 0; j < i; j++) {
		if (cfg->ctrls[j] == cfg->ctrls[i]) {
			return true;
		}
	}

	return false;
}

static void lattice_sspi_unlock(const struct lattice_sspi_config *cfg, size_t count)
{
	while (count-- > 0) {
		if (!lattice_sspi_ctrl_listed_before(cfg, count)) {
			spi_release(cfg->ctrls[count], &lattice_sspi_lock_cfg);
		}
	}
}

/*
 * Keep the SPI and flash drivers off the first @count controllers while
 * the CE control register is overridden and the images are read through
 * the memory-mapped window.
 */
static int lattice_sspi_lock(const struct lattice_sspi_config *cfg, size_t count)
{
	for (size_t i = 0; i < count; i++) {
		int ret = spi_transceive(cfg->ctrls[i], &lattice_sspi_lock_cfg,
					 NULL, NULL);

		if (ret != 0) {
			/* SPI_LOCK_ON keeps the lock when the call fails too. */
			lattice_sspi_unlock(cfg, i + 1);
			return ret;
		}
	}

	return 0;
}

static void lattice_sspi_select(const struct device *dev)
{
	const struct lattice_sspi_config *cfg = dev->config;

	sspi_hw_set_target(cfg->ctrl_base, cfg->cs, cfg->cs_window);
}

int lattice_sspi_program(const struct device *dev)
{
	const struct lattice_sspi_config *cfg = dev->config;
	struct lattice_sspi_data *data = dev->data;
	int64_t start;
	uint32_t elapsed;
	int sspiem_ret;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);

	ret = lattice_sspi_lock(cfg, LATTICE_SSPI_NUM_CTRLS);
	if (ret != 0) {
		LOG_ERR("cannot lock the SPI controllers (%d)", ret);
		goto unlock;
	}

	LOG_INF("programming: algo %p (%zu bytes), data %p (%zu bytes)",
		(void *)cfg->algo.addr, cfg->algo.size,
		(void *)cfg->data.addr, cfg->data.size);

	lattice_sspi_select(dev);
	sspiem_load_buffers(cfg->algo.addr, cfg->algo.size,
			    cfg->data.addr, cfg->data.size);

	start = k_uptime_get();
	sspiem_ret = SSPIEm(SSPI_ALGO_ID_ANY);
	/* SSPIEm() skips SPI_final() if it fails before processing starts. */
	SPI_final();
	/* 32 bits, so that CBPRINTF_NANO can print it. */
	elapsed = (uint32_t)k_uptime_delta(&start);

	lattice_sspi_unlock(cfg, LATTICE_SSPI_NUM_CTRLS);

	data->has_run = true;
	data->last_ret = sspiem_ret;

	if (sspiem_ret == PROC_OVER) {
		LOG_INF("programming done (%u ms)", elapsed);
	} else {
		LOG_ERR("programming failed: SSPIEm ret = %d (%u ms)", sspiem_ret,
			elapsed);
		ret = -EIO;
	}

unlock:
	k_mutex_unlock(&data->lock);
	return ret;
}

void lattice_sspi_get_images(const struct device *dev,
			     struct lattice_sspi_image *algo,
			     struct lattice_sspi_image *data)
{
	const struct lattice_sspi_config *cfg = dev->config;

	*algo = cfg->algo;
	*data = cfg->data;
}

int lattice_sspi_get_last_result(const struct device *dev, int *sspiem_ret)
{
	struct lattice_sspi_data *data = dev->data;
	int ret = 0;

	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->has_run) {
		*sspiem_ret = data->last_ret;
	} else {
		ret = -ENODATA;
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

int lattice_sspi_raw_xfer(const struct device *dev, uint8_t *tx, size_t tx_len,
			  uint8_t *rx, size_t rx_len)
{
	const struct lattice_sspi_config *cfg = dev->config;
	struct lattice_sspi_data *data = dev->data;
	int ret;

	/* The hardware layer takes the length in bits as an int. */
	if ((tx_len > 0 && tx == NULL) || (rx_len > 0 && rx == NULL) ||
	    tx_len > INT_MAX / 8 || rx_len > INT_MAX / 8) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	ret = lattice_sspi_lock(cfg, 1);
	if (ret != 0) {
		goto unlock;
	}

	lattice_sspi_select(dev);
	if (SPI_init()) {
		TRANS_starttranx(0);
		if (tx_len > 0) {
			TRANS_transmitBytes(tx, (int)tx_len * 8);
		}
		if (rx_len > 0) {
			TRANS_receiveBytes(rx, (int)rx_len * 8);
		}
		TRANS_endtranx();
		SPI_final();
	} else {
		ret = -EIO;
	}

	lattice_sspi_unlock(cfg, 1);

unlock:
	k_mutex_unlock(&data->lock);
	return ret;
}

/* Reports the result of the last run; the FPGA itself is not queried. */
static enum FPGA_status lattice_sspi_get_status(const struct device *dev)
{
	int sspiem_ret;

	if (lattice_sspi_get_last_result(dev, &sspiem_ret) == 0 &&
	    sspiem_ret == PROC_OVER) {
		return FPGA_STATUS_ACTIVE;
	}

	return FPGA_STATUS_INACTIVE;
}

/*
 * load() is not implemented: it takes a single image, while SSPI Embedded
 * needs both the algorithm and the data file. Use lattice_sspi_program().
 */
static const struct fpga_driver_api lattice_sspi_api = {
	.get_status = lattice_sspi_get_status,
};

static int lattice_sspi_check_ready(const struct device *const *devs,
				    size_t count)
{
	for (size_t i = 0; i < count; i++) {
		if (!device_is_ready(devs[i])) {
			LOG_ERR("%s not ready", devs[i]->name);
			return -ENODEV;
		}
	}

	return 0;
}

static int lattice_sspi_init(const struct device *dev)
{
	const struct lattice_sspi_config *cfg = dev->config;
	struct lattice_sspi_data *data = dev->data;
	int ret;

	k_mutex_init(&data->lock);

	/* The flash drivers set up reads through the memory-mapped window. */
	ret = lattice_sspi_check_ready(cfg->ctrls, ARRAY_SIZE(cfg->ctrls));
	if (ret == 0) {
		ret = lattice_sspi_check_ready(cfg->flashes,
					       ARRAY_SIZE(cfg->flashes));
	}
	if (ret != 0) {
		return ret;
	}

	if (!IS_ENABLED(CONFIG_FPGA_LATTICE_SSPI_PROGRAM_ON_BOOT)) {
		return 0;
	}

	if (lattice_sspi_program(dev) != 0) {
		/* Stay ready so that the flow can be run again. */
		LOG_ERR("FPGA not programmed at boot");
	}

	return 0;
}

/*
 * The images are read through the memory-mapped window of the flash
 * controller, and the FPGA is accessed through the window of its own
 * controller. Both use the window base, which is only valid for CS0.
 */
#define LATTICE_SSPI_PART(n, prop) DT_INST_PHANDLE(n, prop)
#define LATTICE_SSPI_PART_FLASH(n, prop)                                       \
	DT_MTD_FROM_FIXED_PARTITION(LATTICE_SSPI_PART(n, prop))
#define LATTICE_SSPI_PART_CTRL(n, prop) DT_PARENT(LATTICE_SSPI_PART_FLASH(n, prop))

#define LATTICE_SSPI_PART_FITS(n, prop)                                        \
	(DT_REG_ADDR(LATTICE_SSPI_PART(n, prop)) +                             \
	 DT_REG_SIZE(LATTICE_SSPI_PART(n, prop)) <=                            \
	 DT_REG_SIZE_BY_NAME(LATTICE_SSPI_PART_CTRL(n, prop), spi_mmap))

#define LATTICE_SSPI_IMAGE(n, prop)                                            \
	{                                                                      \
		.addr = (const uint8_t *)(DT_REG_ADDR_BY_NAME(                 \
				LATTICE_SSPI_PART_CTRL(n, prop), spi_mmap) +   \
			DT_REG_ADDR(LATTICE_SSPI_PART(n, prop))),              \
		.size = DT_REG_SIZE(LATTICE_SSPI_PART(n, prop)),               \
	}

#define LATTICE_SSPI_INIT(n)                                                   \
	BUILD_ASSERT(DT_INST_NODE_HAS_PROP(n, algo_partition) &&               \
		     DT_INST_NODE_HAS_PROP(n, data_partition),                 \
		     "algo-partition and data-partition are required");        \
	BUILD_ASSERT(DT_INST_REG_ADDR(n) == 0,                                 \
		     "the FPGA must be on chip select 0");                     \
	BUILD_ASSERT(DT_REG_ADDR(LATTICE_SSPI_PART_FLASH(n, algo_partition)) == 0 && \
		     DT_REG_ADDR(LATTICE_SSPI_PART_FLASH(n, data_partition)) == 0, \
		     "algo/data partitions must be on a chip select 0 flash"); \
	BUILD_ASSERT(LATTICE_SSPI_PART_FITS(n, algo_partition) &&              \
		     LATTICE_SSPI_PART_FITS(n, data_partition),                \
		     "algo/data partitions must be inside the spi_mmap window"); \
                                                                               \
	static const struct lattice_sspi_config lattice_sspi_config_##n = {    \
		.ctrls = {                                                     \
			DEVICE_DT_GET(DT_INST_BUS(n)),                         \
			DEVICE_DT_GET(LATTICE_SSPI_PART_CTRL(n, algo_partition)), \
			DEVICE_DT_GET(LATTICE_SSPI_PART_CTRL(n, data_partition)), \
		},                                                             \
		.flashes = {                                                   \
			DEVICE_DT_GET(LATTICE_SSPI_PART_FLASH(n, algo_partition)), \
			DEVICE_DT_GET(LATTICE_SSPI_PART_FLASH(n, data_partition)), \
		},                                                             \
		.ctrl_base = DT_REG_ADDR_BY_NAME(DT_INST_BUS(n), ctrl_reg),    \
		.cs_window = DT_REG_ADDR_BY_NAME(DT_INST_BUS(n), spi_mmap),    \
		.cs = DT_INST_REG_ADDR(n),                                     \
		.algo = LATTICE_SSPI_IMAGE(n, algo_partition),                 \
		.data = LATTICE_SSPI_IMAGE(n, data_partition),                 \
	};                                                                     \
                                                                               \
	static struct lattice_sspi_data lattice_sspi_data_##n;                 \
                                                                               \
	DEVICE_DT_INST_DEFINE(n, lattice_sspi_init, NULL,                      \
			      &lattice_sspi_data_##n, &lattice_sspi_config_##n, \
			      POST_KERNEL, CONFIG_FPGA_LATTICE_SSPI_INIT_PRIORITY, \
			      &lattice_sspi_api);

DT_INST_FOREACH_STATUS_OKAY(LATTICE_SSPI_INIT)
