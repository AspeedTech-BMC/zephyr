/*
 * Copyright (c) 2026 ASPEED Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/shell/shell.h>

#include "fpga_lattice_sspi.h"

#define SSPI_HEAD_LEN 32

static const struct device *const sspi_dev =
	DEVICE_DT_GET(DT_INST(0, lattice_sspi_fpga));

static int sspi_dev_check(const struct shell *sh)
{
	if (!device_is_ready(sspi_dev)) {
		shell_error(sh, "%s not ready", sspi_dev->name);
		return -ENODEV;
	}

	return 0;
}

static void dump_bytes(const struct shell *sh, const char *tag,
		       const struct lattice_sspi_image *img)
{
	size_t len = MIN(img->size, SSPI_HEAD_LEN);

	shell_print(sh, "%s @ %p (%zu bytes):", tag, (void *)img->addr, img->size);
	for (size_t i = 0; i < len; i++) {
		shell_fprintf(sh, SHELL_NORMAL, " %02x", img->addr[i]);
	}
	shell_print(sh, "");
}

static int cmd_sspi_head(const struct shell *sh, size_t argc, char **argv)
{
	struct lattice_sspi_image algo;
	struct lattice_sspi_image data;
	int ret;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	ret = sspi_dev_check(sh);
	if (ret != 0) {
		return ret;
	}

	lattice_sspi_get_images(sspi_dev, &algo, &data);
	dump_bytes(sh, "SEA head", &algo);
	dump_bytes(sh, "SED head", &data);

	return 0;
}

static int cmd_sspi_run(const struct shell *sh, size_t argc, char **argv)
{
	int sspiem_ret;
	int ret;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	ret = sspi_dev_check(sh);
	if (ret != 0) {
		return ret;
	}

	shell_print(sh, "running SSPIEm...");
	ret = lattice_sspi_program(sspi_dev);
	lattice_sspi_get_last_result(sspi_dev, &sspiem_ret);
	shell_print(sh, "SSPIEm ret = %d (%s)", sspiem_ret, ret == 0 ? "pass" : "fail");

	return ret;
}

static int cmd_sspi_status(const struct shell *sh, size_t argc, char **argv)
{
	int sspiem_ret;
	int ret;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	ret = sspi_dev_check(sh);
	if (ret != 0) {
		return ret;
	}

	if (lattice_sspi_get_last_result(sspi_dev, &sspiem_ret) != 0) {
		shell_print(sh, "not run yet");
		return 0;
	}

	shell_print(sh, "last SSPIEm ret = %d", sspiem_ret);

	return 0;
}

static int cmd_sspi_spi_test(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t tx[4] = {0xE0, 0, 0, 0};
	uint8_t rx[4] = {0};
	int ret;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	ret = sspi_dev_check(sh);
	if (ret != 0) {
		return ret;
	}

	shell_print(sh, "manual SPI test start");
	ret = lattice_sspi_raw_xfer(sspi_dev, tx, sizeof(tx), rx, sizeof(rx));
	if (ret != 0) {
		shell_error(sh, "SPI transfer failed (%d)", ret);
		return ret;
	}

	shell_print(sh, "RX: %02x %02x %02x %02x", rx[0], rx[1], rx[2], rx[3]);

	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_sspi,
	SHELL_CMD(head, NULL, "Dump SEA/SED first 32 bytes", cmd_sspi_head),
	SHELL_CMD(run, NULL, "Run full SSPIEm flow", cmd_sspi_run),
	SHELL_CMD(status, NULL, "Show result of the last SSPIEm run", cmd_sspi_status),
	SHELL_CMD(spi_test, NULL, "Manual SPI tx/rx test", cmd_sspi_spi_test),
	SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(sspi, &sub_sspi, "Lattice FPGA SSPI commands", NULL);
