/*
 * Copyright 2023 Lattice Semiconductor Corp. / ASPEED Technology Inc.
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Zephyr / ASPEED SPI hardware layer for SSPI Embedded.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>
#include "hardware.h"
#include "intrface.h"
#include "debug.h"

LOG_MODULE_REGISTER(lattice_sspiem);

#define SPI10_CE0_CTRL           0x0010
/*
 * CE control value used while SSPI owns the chip select, unchanged from
 * the bring-up code: user mode (bits [1:0] = 3), and bit 9 falls in the
 * SPI_CTRL_FREQ_MASK field of drivers/spi/spi_aspeed.c.
 */
#define ASPEED_SPI_USER          0x00000203
#define ASPEED_SPI_USER_INACTIVE BIT(2)

unsigned int a_uiCheckFailedRow;
unsigned int a_uiRowCount;
static unsigned char dataBuffer[1024];

/* Set from devicetree by sspi_hw_set_target() before each run. */
static mm_reg_t ce_ctrl_reg;
static mm_reg_t cs_window;

static uint32_t spi_controller_original_mode;
static bool spi_active;

void sspi_hw_set_target(mm_reg_t ctrl_base, unsigned int cs, mm_reg_t window)
{
	ce_ctrl_reg = ctrl_base + SPI10_CE0_CTRL + cs * 4;
	cs_window = window;
}

int dbgu_init(void)
{
	return 1;
}

void dbgu_putint(int debugCode, int debugCode2)
{
	LOG_INF("DBG %d %d", debugCode, debugCode2);
}

void dbgu_putbyte(const char *label, unsigned char actual, unsigned char expected)
{
	LOG_INF("%s: got 0x%02x, expected 0x%02x", label, actual, expected);
}

void dbgu_puttrans(unsigned char opcode, unsigned char channel, int procReturn)
{
	LOG_WRN("TRANX_FAIL: opcode=0x%02x (%s) channel=%u procReturn=%d",
		opcode, opcode == 0x12 ? "TRANSOUT" : "TRANSIN", channel, procReturn);
}

void dbgu_putcompare(unsigned int index, unsigned char actual, unsigned char expected)
{
	LOG_WRN("TRANSIN compare[%u]: rx=0x%02x expect=0x%02x", index, actual, expected);
}

void dbgu_putmismatch(unsigned int count)
{
	LOG_WRN("ENDTRAN: %u byte(s) mismatched", count);
}

int SPI_init(void)
{
	LOG_DBG("%s", __func__);
	if (ce_ctrl_reg == 0 || cs_window == 0)
		return 0;

	spi_controller_original_mode = sys_read32(ce_ctrl_reg);
	sys_write32(ASPEED_SPI_USER | ASPEED_SPI_USER_INACTIVE, ce_ctrl_reg);
	spi_active = true;
	LOG_DBG("SPI original mode: 0x%08x", spi_controller_original_mode);
	return 1;
}

/*
 * Safe to call more than once: SSPIEm() returns without calling it when
 * it fails before processing starts, so the driver calls it again after
 * every run to make sure the CE control register is restored.
 */
int SPI_final(void)
{
	LOG_DBG("%s", __func__);
	if (!spi_active)
		return 1;

	sys_write32(ASPEED_SPI_USER | ASPEED_SPI_USER_INACTIVE, ce_ctrl_reg);
	sys_write32(spi_controller_original_mode, ce_ctrl_reg);
	spi_active = false;
	return 1;
}

int TRANS_wait(int ms)
{
	k_msleep(ms);
	return 1;
}

/* CS low = active, CS high = inactive */
static int TRANS_cstoggle(bool low)
{
	uint32_t reg = sys_read32(ce_ctrl_reg);

	if (low)
		sys_write32(reg & ~ASPEED_SPI_USER_INACTIVE, ce_ctrl_reg);
	else
		sys_write32(reg | ASPEED_SPI_USER_INACTIVE, ce_ctrl_reg);
	return 1;
}

int TRANS_starttranx(unsigned char channel)
{
	ARG_UNUSED(channel);
	return TRANS_cstoggle(true);
}

int TRANS_endtranx(void)
{
	return TRANS_cstoggle(false);
}

int TRANS_trsttoggle(unsigned char toggle)
{
	ARG_UNUSED(toggle);
	return 1;
}

int TRANS_runClk(int clk)
{
	ARG_UNUSED(clk);
	return 1;
}

int TRANS_transmitBytes(unsigned char *trBuffer, int trCount)
{
	size_t len = (trCount + 7) / 8;
	int i;

	LOG_DBG("TX %d bits (%u bytes)", trCount, (unsigned int)len);

	for (i = 0; (size_t)(i + 4) <= len; i += 4) {
		uint32_t dword = trBuffer[i] |
				 ((uint32_t)trBuffer[i + 1] << 8) |
				 ((uint32_t)trBuffer[i + 2] << 16) |
				 ((uint32_t)trBuffer[i + 3] << 24);
		sys_write32(dword, cs_window);
	}
	for (; (size_t)i < len; i++)
		sys_write8(trBuffer[i], cs_window);

	return 1;
}

int TRANS_receiveBytes(unsigned char *rcBuffer, int rcCount)
{
	size_t len = (rcCount + 7) / 8;
	int i = 0;

	LOG_DBG("RX %d bits (%u bytes)", rcCount, (unsigned int)len);

	if (((uintptr_t)rcBuffer & 0x3) == 0) {
		uint32_t *p = (uint32_t *)rcBuffer;

		for (; (size_t)(i + 4) <= len; i += 4)
			*p++ = sys_read32(cs_window);
	}

	for (; (size_t)i < len;) {
		uint32_t dword = sys_read32(cs_window);

		if ((size_t)i < len)
			rcBuffer[i++] = dword & 0xff;
		if ((size_t)i < len)
			rcBuffer[i++] = (dword >> 8) & 0xff;
		if ((size_t)i < len)
			rcBuffer[i++] = (dword >> 16) & 0xff;
		if ((size_t)i < len)
			rcBuffer[i++] = (dword >> 24) & 0xff;
	}

	return 1;
}

#define NO_DATA    0
#define BUFFER_TX  1
#define BUFFER_RX  2
#define DATA_TX    3
#define DATA_RX    4

/* DATA_TX and DATA_RX frames go through dataBuffer. */
static bool data_frame_fits(int bits)
{
	if (bits >= 0 && bits <= (int)sizeof(dataBuffer) * 8)
		return true;

	LOG_ERR("data frame of %d bits does not fit in %u bytes", bits,
		(unsigned int)sizeof(dataBuffer));
	return false;
}

int TRANS_transceive_stream(int trCount, unsigned char *trBuffer,
			    int trCount2, int flag, unsigned char *trBuffer2,
			    int mask_flag, unsigned char *maskBuffer)
{
	int i = 0;
	unsigned short int tranxByte = 0;
	unsigned char trByte = 0;
	unsigned char dataByte = 0;
	int mismatch = 0;
	unsigned char dataID = 0;

	if (trCount > 0) {
		tranxByte = (unsigned short)(trCount / 8);
		if (trCount % 8 != 0) {
			tranxByte++;
			trCount += (8 - (trCount % 8));
		}
		if (!TRANS_transmitBytes(trBuffer, trCount))
			return ERROR_PROC_HARDWARE;
	}

	switch (flag) {
	case NO_DATA:
		return 1;

	case BUFFER_TX:
		tranxByte = (unsigned short)(trCount2 / 8);
		if (trCount2 % 8 != 0) {
			tranxByte++;
			trCount2 += (8 - (trCount2 % 8));
		}
		if (!TRANS_transmitBytes(trBuffer2, trCount2))
			return ERROR_PROC_HARDWARE;
		return 1;

	case BUFFER_RX:
		tranxByte = (unsigned short)(trCount2 / 8);
		if (trCount2 % 8 != 0) {
			tranxByte++;
			trCount2 += (8 - (trCount2 % 8));
		}
		if (!TRANS_receiveBytes(trBuffer2, trCount2))
			return ERROR_PROC_HARDWARE;
		return 1;

	case DATA_TX:
		if (!data_frame_fits(trCount2))
			return ERROR_PROC_ALGO;
		tranxByte = (unsigned short)((trCount2 + 7) / 8);
		trByte = (trCount2 % 8 != 0) ? (unsigned char)(0xFF << (trCount2 % 8)) : 0;
		dataID = trBuffer2 ? *trBuffer2 : 0x04;

		/*
		 * Batch-fetch all tranxByte bytes in one cross-file call
		 * instead of one HLDataGetByte() call per byte (this loop
		 * used to pay that call's overhead ~1000x per chunk). The
		 * bit-shift pass below reads dataByte before overwriting
		 * dataBuffer[i] in place, same as the original interleaved
		 * loop - just split into fetch-then-shift instead of
		 * fetch-and-shift-together.
		 */
		if (!HLDataGetBytes(dataID, dataBuffer, tranxByte, trCount2))
			return ERROR_INIT_DATA;

		for (i = 0; i < tranxByte; i++) {
			dataByte = dataBuffer[i];
			if (trCount2 % 8 != 0) {
				trByte += (unsigned char)(dataByte >> (8 - (trCount2 % 8)));
			} else {
				trByte = dataByte;
			}
			dataBuffer[i] = trByte;
			if (trCount2 % 8 != 0)
				trByte = (unsigned char)(dataByte << (trCount2 % 8));
		}
		if (trCount2 % 8 != 0)
			trCount2 += (8 - (trCount2 % 8));
		if (!TRANS_transmitBytes(dataBuffer, trCount2))
			return ERROR_PROC_HARDWARE;
		return 1;

	case DATA_RX:
		if (!data_frame_fits(trCount2))
			return ERROR_PROC_ALGO;
		tranxByte = (unsigned short)(trCount2 / 8);
		if (trCount2 % 8 != 0)
			tranxByte++;
		dataID = trBuffer2 ? *trBuffer2 : 0x04;

		if (!TRANS_receiveBytes(dataBuffer, tranxByte * 8))
			return ERROR_PROC_HARDWARE;

		for (i = 0; i < tranxByte; i++) {
			if (!HLDataGetByte(dataID, &dataByte, i == 0 ? trCount2 : 0))
				return ERROR_INIT_DATA;
			trByte = dataBuffer[i];
			if (mask_flag) {
				trByte    &= maskBuffer[i];
				dataByte  &= maskBuffer[i];
			}
			if (i == tranxByte - 1 && trCount2 % 8 != 0)
				trByte = (unsigned char)(trByte ^ dataByte) &
					 (unsigned char)(0xFF << (8 - (trCount2 % 8)));
			else
				trByte = (unsigned char)(trByte ^ dataByte);
			if (trByte)
				mismatch++;
		}

		if (mismatch == 0) {
			if (a_uiCheckFailedRow)
				a_uiRowCount++;
			return 1;
		}
		LOG_WRN("DATA_RX mismatch: dataID=0x%02x tranxByte=%u mismatch=%d rowCount=%u",
			dataID, (unsigned int)tranxByte, mismatch, a_uiRowCount);
		LOG_HEXDUMP_WRN(dataBuffer, tranxByte, "RX bytes");
		if (dataID == 0x01 && a_uiRowCount == 0)
			return ERROR_IDCODE;
		if (dataID == 0x05)
			return ERROR_USERCODE;
		if (dataID == 0x06)
			return ERROR_SED;
		if (dataID == 0x07)
			return ERROR_TAG;
		return ERROR_VERIFICATION;

	default:
		return ERROR_INIT_ALGO;
	}
}
