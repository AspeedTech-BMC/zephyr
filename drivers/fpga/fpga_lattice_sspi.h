/*
 * Copyright (c) 2026 ASPEED Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_FPGA_FPGA_LATTICE_SSPI_H_
#define ZEPHYR_DRIVERS_FPGA_FPGA_LATTICE_SSPI_H_

#include <stddef.h>
#include <stdint.h>
#include <zephyr/device.h>

struct lattice_sspi_image {
	const uint8_t *addr;
	size_t size;
};

/*
 * Run the SSPI Embedded flow with the algo/data images from devicetree.
 * The FPGA's SPI controller and the flash controllers stay locked until
 * the flow ends.
 */
int lattice_sspi_program(const struct device *dev);

void lattice_sspi_get_images(const struct device *dev,
			     struct lattice_sspi_image *algo,
			     struct lattice_sspi_image *data);

/*
 * Get the raw SSPIEm() return value of the last run.
 * Returns -ENODATA if the flow has not run yet.
 */
int lattice_sspi_get_last_result(const struct device *dev, int *sspiem_ret);

/*
 * Send @tx then read @rx within one chip select assertion. Returns
 * -EINVAL if a buffer is NULL with a non-zero length, or a length is
 * larger than INT_MAX / 8 bytes.
 */
int lattice_sspi_raw_xfer(const struct device *dev, uint8_t *tx, size_t tx_len,
			  uint8_t *rx, size_t rx_len);

#endif /* ZEPHYR_DRIVERS_FPGA_FPGA_LATTICE_SSPI_H_ */
