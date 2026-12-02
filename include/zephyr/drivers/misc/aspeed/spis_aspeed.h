/*
 * Copyright (c) 2026 ASPEED Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_MISC_ASPEED_SPIS_ASPEED_H_
#define ZEPHYR_INCLUDE_DRIVERS_MISC_ASPEED_SPIS_ASPEED_H_

/**
 * @brief ASPEED SPI slave (SPIS) flash-emulation controller API.
 *
 * SPIS makes a region of system memory look like a read-only SPI NOR flash
 * to an external SPI host. Firmware does not exchange data with the host:
 * it fills the Info RAM (JEDEC ID and SFDP), points the prefetch buffer at
 * the image with spis_aspeed_load() and enables the engine.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Size of the Info RAM (JEDEC ID and SFDP) in bytes. */
#define SPIS_ASPEED_INFO_SIZE		256U

/** Required alignment of the address given to spis_aspeed_load(). */
#define SPIS_ASPEED_LOAD_ALIGN		2048U

/**
 * @name Bits of the WP register (0x0FC) for spis_aspeed_protect().
 * Each bit blocks APB writes to one register until the controller is reset.
 * @{
 */
#define SPIS_ASPEED_WP_CTRL		BIT(0)
#define SPIS_ASPEED_WP_INIT_ADR		BIT(4)
#define SPIS_ASPEED_WP_CONFIG		BIT(5)
#define SPIS_ASPEED_WP_INFO_CTRL	BIT(6)
#define SPIS_ASPEED_WP_STATUS		BIT(7)
#define SPIS_ASPEED_WP_DC_CNT		BIT(8)
#define SPIS_ASPEED_WP_LOCK		BIT(31)
#define SPIS_ASPEED_WP_ALL                                                                         \
	(SPIS_ASPEED_WP_CTRL | SPIS_ASPEED_WP_INIT_ADR | SPIS_ASPEED_WP_CONFIG |                  \
	 SPIS_ASPEED_WP_INFO_CTRL | SPIS_ASPEED_WP_STATUS | SPIS_ASPEED_WP_DC_CNT |               \
	 SPIS_ASPEED_WP_LOCK)
/** @} */

/** Raw register values, as read by spis_aspeed_read_regs(). */
struct spis_aspeed_regs {
	uint32_t ctrl;
	uint32_t init_adr;
	uint32_t config;
	uint32_t info_ctrl;
	uint32_t status;
	uint32_t dc_cnt;
	uint32_t wp;
};

/**
 * @brief Enable or disable the SPI engine.
 *
 * The engine samples the enable bit only while CS# is high, so the change
 * takes effect at the next transaction.
 *
 * @retval 0 on success.
 * @retval -EACCES if CTRL is write-protected.
 */
int spis_aspeed_enable(const struct device *dev, bool enable);

/**
 * @brief Prefetch the first 2 KB of an image into the data buffer.
 *
 * Writes INIT_ADR and waits for INIT_DONE. The host must be idle.
 *
 * @param addr Image address as seen by the SPIS M-bus master, 2 KB aligned.
 *	       The caller must make the data visible to the M-bus first,
 *	       for example by flushing the data cache.
 *
 * @retval 0 on success.
 * @retval -EINVAL if @p addr is not 2 KB aligned.
 * @retval -EACCES if INIT_ADR is write-protected.
 * @retval -ETIMEDOUT if INIT_DONE does not set.
 */
int spis_aspeed_load(const struct device *dev, uint32_t addr);

/**
 * @brief Write bytes into the Info RAM.
 *
 * Byte 0 of the Info RAM is the first byte returned for RDID (9Fh).
 *
 * @retval 0 on success.
 * @retval -EINVAL if the range does not fit in the Info RAM.
 * @retval -EACCES if Info RAM writes are protected.
 */
int spis_aspeed_info_write(const struct device *dev, uint32_t offset, const uint8_t *buf,
			   size_t len);

/**
 * @brief Read bytes back from the Info RAM.
 *
 * Hands the Info RAM read port to APB for the duration of the call, so the
 * engine must be disabled and the host idle.
 *
 * @retval 0 on success.
 * @retval -EINVAL if the range does not fit in the Info RAM.
 * @retval -EBUSY if the engine is enabled.
 * @retval -EACCES if INFO_CTRL is write-protected or Info RAM reads are
 *	   protected.
 */
int spis_aspeed_info_read(const struct device *dev, uint32_t offset, uint8_t *buf, size_t len);

/**
 * @brief Set the Info RAM byte offset of SFDP address 0.
 *
 * @param offset Byte offset, 4-byte aligned, below SPIS_ASPEED_INFO_SIZE.
 *
 * @retval 0 on success.
 * @retval -EINVAL if @p offset is invalid.
 * @retval -EACCES if INFO_CTRL is write-protected.
 */
int spis_aspeed_set_sfdp_offset(const struct device *dev, uint32_t offset);

/**
 * @brief Block APB writes and/or reads of the Info RAM until reset.
 *
 * @retval 0 on success.
 * @retval -EACCES if INFO_CTRL is write-protected.
 */
int spis_aspeed_info_protect(const struct device *dev, bool write_protect, bool read_protect);

/**
 * @brief Write-protect registers until reset.
 *
 * @param mask SPIS_ASPEED_WP_* bits.
 *
 * @retval 0 on success.
 * @retval -EINVAL if @p mask contains other bits.
 * @retval -EACCES if WP itself is locked.
 */
int spis_aspeed_protect(const struct device *dev, uint32_t mask);

/**
 * @brief Report whether the engine is in 4-byte address mode.
 *
 * @retval 0 on success.
 */
int spis_aspeed_is_4byte(const struct device *dev, bool *is_4byte);

/**
 * @brief Read the raw register values.
 *
 * @retval 0 on success.
 */
int spis_aspeed_read_regs(const struct device *dev, struct spis_aspeed_regs *regs);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_MISC_ASPEED_SPIS_ASPEED_H_ */
